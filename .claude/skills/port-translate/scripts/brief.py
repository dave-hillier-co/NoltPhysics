#!/usr/bin/env python3
"""Translation stage of a C/C++ port: assembles the complete brief each translator works from.

Subcommands:
  kinds          Decide struct or class for every type in the source and write the table.
  brief <unit>   Write the brief for one unit and print its path.
  level <n>      Write briefs for every translate unit of a level (and the tests that gate there)
                 and print the dispatch table.
  wave [a] [b]   The same for levels a to b (default: all levels) in one table, and write the
                 dispatch manifest. --missing lists only units with no staged or promoted file.
  status [n]     Show which targets are staged or promoted and how many markers each contains.
                 Stamps each new staged file with the brief it was translated under.
  stale          List staged units whose brief has changed since they were translated.
                 --affects REGEX selects units by source text when the conventions changed;
                 --drop deletes the listed staged files so that `wave --missing` re-dispatches them.
                 --accept keeps them and restamps them, for a change of wording only.

Translators write into the staging directory, never into the build tree. The gate promotes one
level at a time from staging. All paths in the config are relative to the config file's directory.
"""
import argparse
import collections
import hashlib
import json
import os
import re
import sys

COMMENT_OR_STRING = re.compile(
    r'//[^\n]*|/\*.*?\*/|"(?:\\.|[^"\\\n])*"|\'(?:\\.|[^\'\\\n])*\'', re.S)
IDENT = re.compile(r'[A-Za-z_]\w*')
STD_NAME = re.compile(r'\bstd::\w+')
TYPE_HEAD = re.compile(
    r'(?<!enum )\b(class|struct|union)\s+'
    r'(?:(?:\[\[\w+\]\]|alignas\s*\((?:[^()]|\([^()]*\))*\)|[A-Z][A-Z0-9_]*)\s+)*((?:\w+::)*\w+)'
    r'\s*(final\s*)?(:(?!:)[^;{()]*)?\{')
ALIAS = re.compile(r'\busing\s+(\w+)\s*=\s*([^;]+);')
ENUM_HEAD = re.compile(r'\benum\s+(?:class\s+|struct\s+)?(\w+)\s*(?::\s*[\w:]+\s*)?\{')
MARKER = re.compile(r'PORT-TODO\((\w+)\)')
SKILL_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def load_config(path):
    with open(path) as f:
        cfg = json.load(f)
    cfg["_base"] = os.path.dirname(os.path.abspath(path))
    return cfg


def resolve(cfg, rel):
    return os.path.normpath(os.path.join(cfg["_base"], rel))


def read_json(path, default=None):
    if not os.path.exists(path):
        if default is None:
            sys.exit(f"{path} missing")
        return default
    with open(path) as f:
        return json.load(f)


def strip_comments(text):
    def repl(m):
        s = m.group(0)
        if s.startswith("/*"):
            return "\n" * s.count("\n")
        return "" if s.startswith("//") else '""'
    return COMMENT_OR_STRING.sub(repl, text)


def staging_root(cfg):
    return resolve(cfg, cfg.get("staging") or cfg["target_root"])


def digest(text):
    return hashlib.sha256(text.encode()).hexdigest()[:16]


def brief_hashes(text):
    """The unit-specific part of a brief and each conventions section, hashed separately."""
    core, _, conventions = text.partition("\n---\n")
    sections = {}
    for part in re.split(r'^(?=## )', conventions, flags=re.M):
        title = part.strip().split("\n", 1)[0].lstrip("# ").strip()
        if title:
            sections[title] = digest(part.strip())
    return {"core": digest(core.strip()), "conventions": sections}


def load_graph(cfg):
    return read_json(resolve(cfg, cfg["graph"]["output"]))


def unit_text(cfg, unit):
    stripped = resolve(cfg, cfg["stripped"])
    out = []
    for rel in unit["files"]:
        with open(os.path.join(stripped, rel), errors="replace") as f:
            out.append(f.read())
    return "\n".join(out)


def lookup_macro(rules, name):
    rule = rules.get("macros", {}).get(name)
    if rule:
        return rule
    for p in rules.get("patterns", []):
        if re.search(p["match"], name):
            return p
    return None


# ---------------------------------------------------------------- kinds

def body_of(text, open_brace):
    depth = 0
    for i in range(open_brace, len(text)):
        c = text[i]
        if c == "{":
            depth += 1
        elif c == "}":
            depth -= 1
            if depth == 0:
                return text[open_brace:i]
    return text[open_brace:]


STRUCT_CANDIDATE = "NonCopyable, only held by value: struct candidate if plain data (review)"


def decide_kind(keyword, bases, body, virtual_markers, name=None, container_field=None, held_by_reference=None):
    if keyword == "union":
        return "struct", "union"
    if re.search(r'\bvirtual\b', body) or virtual_markers.search(body):
        return "class", "has virtual members"
    # A field (not a parameter, not a static) that points to the type itself: a linked structure.
    if name and re.search(r'(?m)^[ \t]*(?:const[ \t]+)?' + re.escape(name)
                          + r'[ \t]*\*[ \t]*\w+[ \t]*(?:=[^;()]*)?;', body):
        return "class", "holds a pointer to its own type"
    if name and re.search(r'(?m)^[ \t]*static[ \t]+(?:inline[ \t]+)?' + re.escape(name) + r'[ \t]*\*[ \t]*\w+', body):
        return "class", "has a static instance pointer (a singleton)"
    if container_field and container_field.search(body):
        return "class", "owns a container: a struct copy would share it"
    bases = (bases or "").lstrip(":").strip()
    # NonCopyable only forbids copying: it adds no members and no polymorphism. It stays a class by default, because C# cannot
    # forbid copying a struct and a copy of a type that owns storage would share it. A NonCopyable type the source only ever
    # holds by value (never through a pointer, a reference, new or Ref) is flagged: if it is plain data, a copy is correct and
    # it should be a struct (an override), as GJKClosestPoint is; a scope guard is a ref struct by the conventions.
    kept = [b for b in (x.strip() for x in bases.split(","))
            if b and not re.fullmatch(r'(?:public|protected|private)?\s*(?:\w+::)*NonCopyable', b)]
    if bases and not kept:
        if held_by_reference is not None and name and not held_by_reference(name):
            return "class", STRUCT_CANDIDATE
        return "class", "NonCopyable and held by reference"
    if bases:
        return "class", "has a base: " + re.sub(r'\s+', ' ', bases)
    return "struct", "no base, no virtual members"


def cmd_kinds(cfg, args):
    graph = load_graph(cfg)
    kcfg = cfg["kinds"]
    overrides = read_json(resolve(cfg, kcfg["overrides"]), {"overrides": {}})["overrides"]
    virtual_markers = re.compile(kcfg.get("virtual_marker", r'(?!x)x'))
    container_field = re.compile(kcfg["container_field"], re.M) if kcfg.get("container_field") else None
    kinds = collections.defaultdict(list)
    aliases = {}
    global_aliases, alias_templates = {}, {}
    all_text = "\n".join(strip_comments(unit_text(cfg, u)) for u in graph["units"].values()
                         if u["disposition"] not in ("exclude", "map"))
    by_reference = {}

    def held_by_reference(name):
        # A pointer or reference to the type anywhere (parameters included), new, or a reference-counting holder
        if name not in by_reference:
            n = re.escape(name)
            by_reference[name] = re.search(r'\b' + n + r'\b[ \t]*(?:const[ \t]*)?[*&]|\bnew[ \t]+' + n + r'\b|\bRef(?:Const)?[ \t]*<[ \t]*' + n + r'\b', all_text) is not None
        return by_reference[name]

    for uid, u in graph["units"].items():
        if u["disposition"] in ("exclude", "map"):
            continue
        text = strip_comments(unit_text(cfg, u))
        depth_at = []
        d = 0
        for ch in text:
            depth_at.append(d)
            if ch == "{":
                d += 1
            elif ch == "}":
                d -= 1
        spans = []
        for m in TYPE_HEAD.finditer(text):
            body = body_of(text, m.end() - 1)
            spans.append((m.end() - 1, m.end() - 1 + len(body), m.group(2).split("::")[-1]))
            kind, reason = decide_kind(m.group(1), m.group(4), body, virtual_markers, m.group(2).split('::')[-1], container_field, held_by_reference)
            qualified = m.group(2)
            base_names = []
            for base in re.sub(r'<[^<>]*>', '', (m.group(4) or "").lstrip(":")).split(","):
                words = [w for w in IDENT.findall(base) if w not in ("public", "private", "protected", "virtual")]
                if words:
                    base_names.append(words[-1])
            nested = depth_at[m.start()] > 0 or "::" in qualified
            entry = {"unit": uid, "kind": kind, "reason": reason, "nested": nested}
            if base_names:
                entry["bases"] = base_names
            kinds[qualified.split("::")[-1]].append(entry)
        for m in ENUM_HEAD.finditer(text):
            kinds[m.group(1)].append({"unit": uid, "kind": "enum", "reason": "enum",
                                      "nested": depth_at[m.start()] > 0})
        for m in ALIAS.finditer(text):
            owners = [s for s in spans if s[0] < m.start() < s[1]]
            target = re.sub(r'\s+', ' ', m.group(2).strip())
            if owners:
                owner = max(owners, key=lambda s: s[0])[2]
                aliases[f"{owner}::{m.group(1)}"] = target
            elif depth_at[m.start()] <= 1:
                head = re.search(r'template\s*<([^;{}]*)>\s*$', text[:m.start()])
                if head:
                    alias_templates[m.group(1)] = {"parameters": re.sub(r'\s+', ' ', head.group(1)), "target": target, "unit": uid}
                else:
                    global_aliases[m.group(1)] = {"target": target, "unit": uid}
    # Inheritance between value types. A C# struct cannot be inherited from, so:
    #  1. a plain base with a derived type that must be a class (virtual members, or an override)
    #     is itself a class;
    #  2. otherwise a derived type whose bases are all plain structs stays a struct and repeats the
    #     base's members ("flattens" it), which keeps the source's value semantics.
    def is_hard(name):
        return overrides.get(name) == "class" or any(e.get("hard") for e in kinds.get(name, []))

    derived_entries = [(n, e) for n, es in kinds.items() for e in es if e.get("bases")]
    for name, es in kinds.items():
        for e in es:
            # A class for its own reasons: virtual members, or a base that is not a source type
            # translated here (a mapped or removed type).
            e["hard"] = e["kind"] == "class" and (
                not e.get("bases") or e["reason"] == "has virtual members"
                or any(b not in kinds and overrides.get(b) != "struct" for b in e["bases"]))
    changed = True
    while changed:
        changed = False
        for name, e in derived_entries:
            if not e["hard"] and (overrides.get(name) == "class" or any(is_hard(b) for b in e["bases"])):
                e["hard"] = changed = True
            if e["hard"] or overrides.get(name) == "class":
                for b in e["bases"]:
                    for be in kinds.get(b, []):
                        if not be["hard"] and overrides.get(b) != "struct":
                            be["hard"] = changed = True
                            if be["kind"] == "struct":
                                be["kind"], be["reason"] = "class", f"is a base of the class {name}"
    for name, e in derived_entries:
        if not e["hard"] and e["kind"] == "class" and name not in overrides:
            e["kind"], e["reason"], e["flatten"] = "struct", "flattens " + ", ".join(e["bases"]), e["bases"]
    for es in kinds.values():
        for e in es:
            del e["hard"]
    out = {}
    conflicts = []
    for name in sorted(kinds):
        entries = kinds[name]
        if name in overrides:
            out[name] = {"kind": overrides[name], "reason": "override", "units": sorted({e["unit"] for e in entries})}
            continue
        distinct = {e["kind"] for e in entries}
        top = {e["kind"] for e in entries if not e["nested"]}
        if len(distinct) > 1:
            if len(top) > 1:
                conflicts.append(name)
            out[name] = {"kind": "mixed", "reason": "defined with different kinds", "defs": entries}
        else:
            out[name] = {"kind": entries[0]["kind"], "reason": entries[0]["reason"],
                         "units": sorted({e["unit"] for e in entries})}
            if entries[0].get("flatten"):
                out[name]["flatten"] = entries[0]["flatten"]
    for name in overrides:
        if name not in kinds:
            sys.exit(f"kind override for unknown type {name}")
    path = resolve(cfg, kcfg["output"])
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        json.dump({"types": out, "aliases": dict(sorted(aliases.items())),
                   "global_aliases": dict(sorted(global_aliases.items())),
                   "alias_templates": dict(sorted(alias_templates.items()))}, f, indent=1)
        f.write("\n")
    print(f"{len(aliases)} class-scope aliases, {len(global_aliases)} namespace-scope aliases, "
          f"{len(alias_templates)} alias templates")
    by = collections.Counter(v["kind"] for v in out.values())
    print(f"{len(out)} types -> {path}: " + ", ".join(f"{k} {v}" for k, v in sorted(by.items())))
    flat = sum(1 for es in kinds.values() for e in es if e.get("flatten"))
    print(f"{flat} struct definitions flatten a base")
    candidates = sorted(n for n, v in out.items() if v.get("reason") == STRUCT_CANDIDATE and n not in overrides)
    if candidates:
        print(f"{len(candidates)} NonCopyable types only held by value (struct if plain data, ref struct if a scope guard; "
              f"record the decision in the overrides): " + ", ".join(candidates))
    for name in conflicts:
        defs = ", ".join(f"{e['kind']} in {e['unit']}" for e in out[name]["defs"])
        print(f"mixed: {name}: {defs}")


# ---------------------------------------------------------------- briefs

def section(title, lines):
    return [f"## {title}", ""] + (lines or ["None."]) + [""]


def macro_section(cfg, text, macro_rules):
    inventory = read_json(resolve(cfg, cfg["inventory"]))
    known = {e["name"] for e in inventory}
    tokens = set(IDENT.findall(strip_comments(text))) & known
    lines = []
    for name in sorted(tokens):
        rule = lookup_macro(macro_rules, name)
        if not rule:
            continue
        if rule["strategy"] == "pin":
            # A pinned macro that still occurs in the stripped source is used as a value.
            value = rule.get("define")
            if isinstance(value, str) and value not in ("", "true", "false"):
                lines.append(f"- `{name}`: a configuration constant with the value `{value}`; write the value.")
            continue
        s = rule["strategy"]
        if s == "carry":
            lines.append(f"- `{name}`: conditional symbol. `#ifdef {name}` becomes `#if {rule['symbol']}`.")
        elif s == "dispatch":
            lines.append(f"- `{name}`: runtime dispatch. The branch condition is `{rule['target']}`.")
        elif s == "rewrite":
            lines.append(f"- `{name}`: {rule['rule']}")
        else:
            lines.append(f"- `{name}`: designed by hand. {rule.get('note', '')} "
                         f"Apply the design if the brief includes it, otherwise `PORT-TODO(macro)`.")
    return lines


def type_sections(cfg, text):
    tm = read_json(resolve(cfg, cfg["types"]))
    code = strip_comments(text)
    lines = []
    for name, t in tm["types"].items():
        if not re.search(t.get("match", re.escape(name)), code):
            continue
        lines.append(f"### {name}")
        lines.append("")
        lines.append(f"Becomes: {t['target']}")
        lines.append("")
        if t["members"]:
            lines.append("| Source member | C# |")
            lines.append("|---|---|")
            lines += [f"| `{k}` | {v} |" for k, v in t["members"].items()]
            lines.append("")
        for r in t["rules"]:
            lines.append(f"- {r}")
        for h in t["hazards"]:
            lines.append(f"- Watch for: {h}")
        sites = t.get("sites")
        if sites:
            lines.append("")
            lines.append("Per-site targets:")
            lines += [f"- `{k}`: {v['target']}" + (f" ({v['note']})" if v.get("note") else "")
                      for k, v in sites.items()]
        lines.append("")
    std_lines = []
    for name in sorted(set(STD_NAME.findall(code))):
        std_lines.append(f"- `{name}`: {tm['std'].get(name, 'not in the type map: PORT-TODO(type)')}")
    for name, rule in tm.get("names", {}).items():
        if re.search(r'\b' + re.escape(name) + r'\b', code):
            std_lines.append(f"- `{name}`: {rule}")
    other = {k: v for k, v in tm.get("other_members", {}).items()
             if re.search(r'(?:\.|->)\s*' + re.escape(k) + r'\s*\(', code)}
    return lines, std_lines, other


def contracts_section(cfg, uid, text):
    path = resolve(cfg, cfg.get("contracts", "contracts.json"))
    table = read_json(path, {"contracts": {}, "parameters": {}})
    code = strip_comments(text)
    lines, pending = [], False
    for key, name in table["parameters"].items():
        unit, rest = key.split("::", 1)
        function, param = rest[:-1].split("<")
        defined_here = unit == uid
        owner = os.path.basename(unit)
        if not defined_here and not (re.search(r'\b' + re.escape(function) + r'\s*[<(]', code)
                                     and re.search(r'\b' + re.escape(owner) + r'\b', code)):
            continue
        c = table["contracts"][name]
        where = "defined in this unit" if defined_here else f"defined in {unit}; this unit may call it"
        lines.append(f"### `{function}<{param}>` ({where})")
        lines.append("")
        if not c.get("declaration"):
            pending = pending or defined_here
            lines.append(f"Contract `{name}` is not designed yet. Translate the surrounding code and "
                         "mark every use `PORT-TODO(template)`.")
        elif c["kind"] == "interface":
            lines.append(f"`{param}` stays a generic parameter constrained by `{name}`: "
                         f"`{c['where'].replace('{P}', param)}`. The parameter is passed by `ref`.")
            lines.append(f"The contract, declared elsewhere by hand: `{c['declaration']}`")
            lines.append("A type passed for this parameter implements the contract. A struct declared "
                         "inside a function for this purpose is hoisted to a private nested type of the "
                         "enclosing type, named `<Function>_<StructName>`, and is a `ref struct` if it "
                         "holds a span or a LocalList.")
        elif c["kind"] == "delegate":
            lines.append(f"The template parameter `{param}` is removed; the argument's type is {c['declaration']}.")
        else:
            lines.append(f"The template parameter `{param}` is removed: {c['declaration']}.")
        if c.get("note"):
            lines.append(c["note"])
        lines.append("")
    return lines, pending


def kinds_section(cfg, uid, text):
    table = read_json(resolve(cfg, cfg["kinds"]["output"]))
    kinds = table["types"]
    code = strip_comments(text)
    tokens = set(IDENT.findall(code))
    lines = []
    for name in sorted(tokens & set(kinds)):
        k = kinds[name]
        if k["kind"] == "mixed":
            parts = [f"{d['kind']} where nested in this unit" for d in k["defs"]
                     if d["unit"] == uid and d["nested"]]
            parts += sorted({f"{d['kind']} for the top-level type in {d['unit']}"
                             for d in k["defs"] if not d["nested"]})
            if not parts:
                parts = sorted({f"{d['kind']} where nested in {d['unit']}" for d in k["defs"]})
            lines.append(f"- `{name}`: " + "; ".join(parts))
        else:
            lines.append(f"- `{name}`: {k['kind']}")
    flatten = {}
    for name in tokens & set(kinds):
        k = kinds[name]
        defs = k.get("defs") or [dict(k, unit=u) for u in k.get("units", [])]
        for d in defs:
            if d.get("unit") == uid and d.get("flatten"):
                flatten[name] = d["flatten"]
    alias_lines = []
    for qualified in sorted(set(re.findall(r'\b\w+::\w+\b', code)) & set(table["aliases"])):
        alias_lines.append(f"- `{qualified}` is `{table['aliases'][qualified]}`")
    # Only aliases in the project's alias table are declared globally; the inventory in the kinds
    # table also lists aliases local to a function or a test suite, which are substituted.
    declared = read_json(resolve(cfg, cfg["aliases"]["table"]), {}) if cfg.get("aliases") else {}
    for name in sorted(tokens & set(declared)):
        src = table.get("global_aliases", {}).get(name, {})
        alias_lines.append(f"- `{name}` is a project-wide alias" + (f" of `{src['target']}`" if src else "")
                           + f": keep the name `{name}` as written"
                           + ("; its declaration in this unit becomes a comment" if declared[name].get("unit") == uid else ""))
    for name in sorted(tokens & set(table.get("alias_templates", {}))):
        a = table["alias_templates"][name]
        alias_lines.append(f"- `{name}<...>` is the alias template `template <{a['parameters']}> using {name} = "
                           f"{a['target']}`: write the aliased type, translated by the type map, at every use")
    return lines, alias_lines, flatten, kinds


def flatten_section(cfg, graph, uid, flatten, kinds):
    """Bases a struct of this unit repeats, with the files that define them."""
    if not flatten:
        return []
    stripped = resolve(cfg, cfg["stripped"])
    lines = ["These types of this unit are structs that derive from another struct in the source. "
             "A C# struct has no base, so each repeats its base's members: see \"Struct or class\" "
             "in the conventions. Read the base's definition in the files named here.", ""]
    for name, bases in sorted(flatten.items()):
        for base in bases:
            k = kinds.get(base, {})
            units = k.get("units") or sorted({d["unit"] for d in k.get("defs", [])})
            files = [os.path.join(stripped, f) for u in units if u != uid
                     for f in graph["units"][u]["files"] if not f.endswith(".cpp")]
            where = ", ".join(f"`{f}`" for f in files) if files else "defined in this unit"
            more = k.get("flatten")
            lines.append(f"- `{name}` repeats the members of `{base}` ({where})"
                         + (f", which itself repeats `{', '.join(more)}`" if more else ""))
    return lines


def render_brief(cfg, graph, uid, warn=True):
    units = graph["units"]
    if uid not in units:
        sys.exit(f"unknown unit {uid}")
    u = units[uid]
    if u["disposition"] != "translate":
        sys.exit(f"{uid} is {u['disposition']}, not translate")
    stripped = resolve(cfg, cfg["stripped"])
    target_root = staging_root(cfg)
    text = unit_text(cfg, u)
    template = "translate-test.md" if u["kind"] in ("test", "test-support") else "translate-unit.md"
    with open(os.path.join(SKILL_DIR, "prompts", template)) as f:
        prompt = f.read()
    with open(resolve(cfg, cfg["conventions"])) as f:
        conventions = f.read()
    macro_rules = read_json(resolve(cfg, cfg["macros"]))
    type_lines, std_lines, other = type_sections(cfg, text)

    order = {".h": 0, ".inl": 1, ".cpp": 2}
    files = sorted(u["files"], key=lambda p: order.get(os.path.splitext(p)[1], 3))
    out = [f"# Translation brief: {uid}", "", prompt.strip(), ""]
    out += section("Source files", ["Read every file completely, in this order:", ""] +
                   [f"- `{os.path.join(stripped, p)}`" for p in files])
    out += section("Target file", [f"`{os.path.join(target_root, u['target'])}`"])
    if u.get("note"):
        out += section("Notes for this unit", ["The port's decisions for this unit, from the dispositions. They take "
                                               "precedence over the general rules below where the two differ.", "",
                                               u["note"]])
    if u.get("cluster"):
        mates = [m for m in graph["clusters"][u["cluster"]] if m != uid]
        out += section("Cycle", ["This unit depends cyclically on the units below. They are being "
                                 "translated at the same time by the same rules; refer to their "
                                 "types by the same names.", ""] + [f"- {m}" for m in mates])
    if u["kind"] != "library":
        suite = re.compile(cfg["gate"]["suite_pattern"])
        mine = suite.findall(text)
        owners = collections.defaultdict(list)
        for test_uid, ou in units.items():
            if ou["kind"] != "library" and ou["disposition"] == "translate":
                for name in set(suite.findall(unit_text(cfg, ou))):
                    owners[name].append(test_uid)
        renamed = [f"- suite `{name}` becomes `public class {name}_{os.path.basename(uid)}`: the suite name is also "
                   f"used by {', '.join(o for o in sorted(owners[name]) if o != uid)}"
                   for name in sorted(set(mine)) if len(owners[name]) > 1 and sorted(owners[name])[0] != uid]
        if renamed:
            out += section("Test class names", renamed)
    out += section("Macros and conditional symbols in this unit", macro_section(cfg, text, macro_rules))
    kind_lines, alias_lines, flatten, kinds = kinds_section(cfg, uid, text)
    out += section("Struct or class", kind_lines)
    flat_lines = flatten_section(cfg, graph, uid, flatten, kinds)
    if flat_lines:
        out += section("Flattened bases", flat_lines)
    if alias_lines:
        out += section("Type aliases", [
            "For an `Owner::Alias`, write the aliased type; translate it by the type map if it is a "
            "mapped type.", ""] + alias_lines)
    contract_lines, pending = contracts_section(cfg, uid, text)
    if contract_lines:
        out += section("Template contracts", contract_lines)
    if pending and warn:
        print(f"warning: {uid} defines a template whose contract is not designed yet", file=sys.stderr)
    out += section("Type map entries for this unit", type_lines)
    out += section("Standard library and C names in this unit", std_lines)
    if other:
        out += section("Other foreign-style members", [f"- `{k}`: {v}" for k, v in other.items()])
    out += ["---", "", conventions.strip(), ""]
    return "\n".join(out)


def brief_path(cfg, uid):
    return os.path.join(resolve(cfg, cfg["briefs"]), uid + ".md")


def write_brief(cfg, graph, uid):
    text = render_brief(cfg, graph, uid)
    path = brief_path(cfg, uid)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        f.write(text)
    return path


def unit_level(u):
    return u.get("level", u.get("gate_level"))


def unit_model(cfg, u):
    tier = u.get("tier", "cheap" if u["lines"] <= cfg["graph"]["large_unit_lines"] else "capable")
    return cfg["models"][tier]


def paths_of(cfg, u):
    return os.path.join(staging_root(cfg), u["target"]), os.path.join(resolve(cfg, cfg["target_root"]), u["target"])


def stamps_path(cfg):
    return os.path.join(staging_root(cfg), ".stamps.json")


def cmd_brief(cfg, args):
    print(write_brief(cfg, load_graph(cfg), args.unit))


def level_units(graph, n):
    lib, tests = [], []
    for uid, u in graph["units"].items():
        if u["disposition"] != "translate":
            continue
        if u["kind"] == "library" and u.get("level") == n:
            lib.append(uid)
        elif u["kind"] != "library" and u.get("gate_level") == n:
            tests.append(uid)
    return lib, tests


def cmd_level(cfg, args):
    graph = load_graph(cfg)
    lib, tests = level_units(graph, args.n)
    hand = [uid for uid, u in graph["units"].items()
            if u["disposition"] == "hand" and unit_level(u) == args.n]
    for uid in hand:
        print(f"hand\t-\t{uid}\t{graph['units'][uid].get('target')}")
    for uid in lib + tests:
        u = graph["units"][uid]
        print(f"{u['kind']}\t{unit_model(cfg, u)}\t{uid}\t{write_brief(cfg, graph, uid)}")


def cmd_wave(cfg, args):
    graph = load_graph(cfg)
    rows, hand = [], 0
    for uid, u in graph["units"].items():
        lv = unit_level(u)
        if lv is None or not (args.first <= lv <= (args.last if args.last is not None else 10 ** 6)):
            continue
        if u["disposition"] == "hand":
            hand += 1
            continue
        if u["disposition"] != "translate":
            continue
        staged, promoted = paths_of(cfg, u)
        if args.missing and (os.path.exists(staged) or os.path.exists(promoted)):
            continue
        rows.append({"unit": uid, "level": lv, "kind": u["kind"], "model": unit_model(cfg, u),
                     "lines": u["lines"], "brief": write_brief(cfg, graph, uid), "target": staged})
    rows.sort(key=lambda r: (r["level"], r["unit"]))
    for r in rows:
        print(f"L{r['level']}\t{r['kind']}\t{r['model']}\t{r['unit']}\t{r['brief']}")
    manifest = os.path.join(resolve(cfg, cfg["briefs"]), "wave.json")
    os.makedirs(os.path.dirname(manifest), exist_ok=True)
    with open(manifest, "w") as f:
        json.dump(rows, f, indent=1)
    by = collections.Counter(r["model"] for r in rows)
    print(f"{len(rows)} units to dispatch (" + ", ".join(f"{m} {c}" for m, c in sorted(by.items()))
          + f"), {hand} hand-written units in range; manifest {manifest}")


def cmd_status(cfg, args):
    graph = load_graph(cfg)
    stamps = read_json(stamps_path(cfg), {})
    counts = collections.Counter()
    markers = collections.Counter()
    for uid, u in sorted(graph["units"].items(), key=lambda kv: (unit_level(kv[1]) or 0, kv[0])):
        if u["disposition"] not in ("translate", "hand"):
            continue
        lv = unit_level(u)
        if args.n is not None and lv != args.n:
            continue
        staged, promoted = paths_of(cfg, u)
        where = "promoted" if os.path.exists(promoted) and promoted != staged else \
            "staged" if os.path.exists(staged) else "missing"
        counts[where] += 1
        if where == "missing":
            print(f"missing\tL{lv}\t{u['disposition']}\t{uid}")
            continue
        if os.path.exists(staged) and u["disposition"] == "translate":
            at = os.path.getmtime(staged)
            brief = brief_path(cfg, uid)
            if stamps.get(uid, {}).get("at") != at and os.path.exists(brief):
                with open(brief) as f:
                    stamps[uid] = dict(brief_hashes(f.read()), at=at)
        with open(promoted if where == "promoted" else staged, errors="replace") as f:
            found = MARKER.findall(f.read())
        markers.update(found)
        if found:
            cats = ", ".join(f"{k} {v}" for k, v in sorted(collections.Counter(found).items()))
            print(f"markers\tL{lv}\t{where}\t{uid}\t{cats}")
    if stamps:
        os.makedirs(staging_root(cfg), exist_ok=True)
        with open(stamps_path(cfg), "w") as f:
            json.dump(stamps, f, indent=1, sort_keys=True)
    print(", ".join(f"{counts[k]} {k}" for k in ("staged", "promoted", "missing"))
          + f", {sum(markers.values())} markers"
          + (": " + ", ".join(f"{k} {v}" for k, v in markers.most_common()) if markers else ""))


def cmd_stale(cfg, args):
    graph = load_graph(cfg)
    stamps = read_json(stamps_path(cfg), {})
    affects = re.compile(args.affects) if args.affects else None
    changed_sections = collections.Counter()
    rows = []
    for uid, stamp in sorted(stamps.items()):
        u = graph["units"].get(uid)
        if not u or u["disposition"] != "translate":
            continue
        staged, promoted = paths_of(cfg, u)
        if not os.path.exists(staged):
            continue
        now = brief_hashes(render_brief(cfg, graph, uid, warn=False))
        sections = sorted(t for t in set(now["conventions"]) | set(stamp["conventions"])
                          if now["conventions"].get(t) != stamp["conventions"].get(t))
        changed_sections.update(sections)
        reason = []
        if now["core"] != stamp["core"]:
            reason.append("its macro rules, kinds, contracts or type map entries changed")
        if sections and affects and affects.search(unit_text(cfg, u)):
            reason.append("source matches --affects")
        if reason:
            where = "promoted" if os.path.exists(promoted) and promoted != staged else "staged"
            rows.append((where, f"L{unit_level(u)}", unit_model(cfg, u), uid, "; ".join(reason)))
    for row in rows:
        print("\t".join(row))
        if args.accept:
            u = graph["units"][row[3]]
            stamps[row[3]] = dict(brief_hashes(render_brief(cfg, graph, row[3], warn=False)),
                                  at=os.path.getmtime(paths_of(cfg, u)[0]))
        elif args.drop and row[0] == "staged":
            os.remove(paths_of(cfg, graph["units"][row[3]])[0])
            del stamps[row[3]]
    if args.drop or args.accept:
        with open(stamps_path(cfg), "w") as f:
            json.dump(stamps, f, indent=1, sort_keys=True)
    if changed_sections:
        print("conventions sections changed since some units were translated: "
              + "; ".join(f"{t} ({c} units)" for t, c in changed_sections.most_common()))
        if not affects:
            print("  pass --affects REGEX to select the units whose source the changed rule applies to")
    promoted_n = sum(1 for r in rows if r[0] == "promoted")
    print(f"{len(rows)} stale units" + (f", {promoted_n} already promoted: the gate decides those" if promoted_n else "")
          + (", staged files dropped" if args.drop and rows else ""))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default="port/port.json")
    ap.add_argument("--target-root", help="write targets under this directory instead of the "
                    "configured one; use a scratch directory for trial runs")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("kinds")
    b = sub.add_parser("brief")
    b.add_argument("unit")
    lv = sub.add_parser("level")
    lv.add_argument("n", type=int)
    wv = sub.add_parser("wave")
    wv.add_argument("first", type=int, nargs="?", default=0)
    wv.add_argument("last", type=int, nargs="?")
    wv.add_argument("--missing", action="store_true")
    st = sub.add_parser("status")
    st.add_argument("n", type=int, nargs="?")
    sl = sub.add_parser("stale")
    sl.add_argument("--affects")
    sl.add_argument("--drop", action="store_true")
    sl.add_argument("--accept", action="store_true",
                    help="keep the listed staged files: the change to their briefs does not alter what a translator would write")
    args = ap.parse_args()
    cfg = load_config(args.config)
    if args.target_root:
        cfg["target_root"] = os.path.abspath(args.target_root)
        cfg["briefs"] = os.path.join(cfg["target_root"], "briefs")
        cfg["staging"] = None
    {"kinds": cmd_kinds, "brief": cmd_brief, "level": cmd_level, "wave": cmd_wave,
     "status": cmd_status, "stale": cmd_stale}[args.cmd](cfg, args)


if __name__ == "__main__":
    main()
