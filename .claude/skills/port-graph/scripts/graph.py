#!/usr/bin/env python3
"""Dependency graph stage of a C/C++ port.

Reads the stripped source tree produced by port-preprocess and writes the leveled graph.

Subcommands:
  build   Write the graph and print a summary. Exits non-zero on unresolved problems.
  level   Print the units and newly runnable tests of one level.
  unit    Print everything known about one unit.

All paths in the config are relative to the config file's directory.
"""
import argparse
import collections
import fnmatch
import json
import os
import re
import sys

DISPOSITIONS = {"translate", "hand", "exclude"}

COMMENT_OR_STRING = re.compile(
    r'//[^\n]*|/\*.*?\*/|"(?:\\.|[^"\\\n])*"|\'(?:\\.|[^\'\\\n])*\'', re.S)
INCLUDE = re.compile(r'^[ \t]*#[ \t]*include[ \t]*[<"]([^>"]+)[>"]', re.M)
DIRECTIVE_LINE = re.compile(r'^[ \t]*#.*$', re.M)
CONDITIONAL = re.compile(r'^[ \t]*#[ \t]*(?:if|ifdef|ifndef|elif)\b(.*)$', re.M)
IDENT = re.compile(r'[A-Za-z_]\w*')
TYPE_DEF = re.compile(
    r'\b(?:class|struct)\s+(?:(?:\[\[\w+\]\]|alignas\s*\([^)]*\)|[A-Z][A-Z0-9_]*)\s+)*(\w+)'
    r'\s*(?:final\s*)?(?::[^;{()]*)?\{')
FORWARD_DECL = re.compile(r'(?<!friend )\b(?:class|struct)\s+(\w+)\s*;')


def load_config(path):
    with open(path) as f:
        cfg = json.load(f)
    cfg["_base"] = os.path.dirname(os.path.abspath(path))
    return cfg


def resolve(cfg, rel):
    return os.path.normpath(os.path.join(cfg["_base"], rel))


def load_json(cfg, key, default):
    path = resolve(cfg, cfg[key])
    if not os.path.exists(path):
        return default
    with open(path) as f:
        return json.load(f)


def strip_comments(text, keep_includes=True):
    def repl(m):
        s = m.group(0)
        if s.startswith("/*"):
            return "\n" * s.count("\n")
        if s.startswith("//"):
            return ""
        return s if keep_includes else '""'
    return COMMENT_OR_STRING.sub(repl, text)


def lookup(rules, name, key):
    rule = rules.get(key, {}).get(name)
    if rule:
        return rule
    for p in rules.get("patterns", []):
        if re.search(p["match"], name):
            return p
    return None


def target_path(cfg, unit):
    for t in cfg["graph"]["targets"]:
        if unit.startswith(t["from"]):
            return t["to"] + unit[len(t["from"]):] + cfg["graph"]["target_extension"]
    return None


def read_units(cfg):
    """Group stripped files by path stem into units."""
    stripped = resolve(cfg, cfg["stripped"])
    if not os.path.isdir(stripped):
        sys.exit(f"{stripped} missing: run port-preprocess strip first")
    exts = tuple(cfg["source"]["extensions"])
    test_dirs = tuple(d.rstrip("/") + "/" for d in cfg["graph"]["test_dirs"])
    marker = re.compile(cfg["graph"]["test_marker"])
    app_dirs = tuple(d.rstrip("/") + "/" for d in cfg["graph"].get("app_dirs", []))
    units, file_unit = {}, {}
    for dirpath, _, names in os.walk(stripped):
        for n in sorted(names):
            if not n.endswith(exts):
                continue
            rel = os.path.relpath(os.path.join(dirpath, n), stripped)
            uid = os.path.splitext(rel)[0]
            u = units.setdefault(uid, {"id": uid, "files": [], "text": ""})
            u["files"].append(rel)
            file_unit[rel] = uid
            with open(os.path.join(stripped, rel), errors="replace") as f:
                u["text"] += f.read() + "\n"
    for uid, u in units.items():
        u["files"].sort()
        if uid.startswith(app_dirs):
            u["kind"] = "app"        # a program built on the library: gated like a test, translated like a unit
        elif uid.startswith(test_dirs):
            u["kind"] = "test" if marker.search(u["text"]) else "test-support"
        else:
            u["kind"] = "library"
    return units, file_unit


def include_edges(cfg, units, file_unit):
    """Return (deps, excluded_includes): unit -> units it includes, and includes of files
    that exist in the original source but were left out of the port."""
    stripped = resolve(cfg, cfg["stripped"])
    source_root = resolve(cfg, cfg["source"]["root"])
    roots = cfg["graph"]["include_roots"]
    exclude = cfg["source"].get("exclude", [])
    deps = collections.defaultdict(set)
    excluded = collections.defaultdict(set)
    for uid, u in units.items():
        for rel in u["files"]:
            with open(os.path.join(stripped, rel), errors="replace") as f:
                text = strip_comments(f.read())
            here = os.path.dirname(rel)
            for inc in INCLUDE.findall(text):
                candidates = [os.path.normpath(os.path.join(r, inc)) for r in roots + [here]]
                hit = next((c for c in candidates if c in file_unit), None)
                if hit:
                    if file_unit[hit] != uid:
                        deps[uid].add(file_unit[hit])
                    continue
                for c in candidates:
                    if os.path.isfile(os.path.join(source_root, c)) and any(
                            fnmatch.fnmatch(c, g) for g in exclude):
                        excluded[uid].add(c)
    return deps, excluded


def forward_edges(units):
    """A type that is only forward-declared in C++ must still exist for the target
    language to compile, so a used forward declaration is a dependency."""
    code = {uid: strip_comments(u["text"], keep_includes=False) for uid, u in units.items()}
    defined = collections.defaultdict(set)
    for uid, text in code.items():
        if units[uid]["kind"] != "library":
            continue
        for name in TYPE_DEF.findall(text):
            defined[name].add(uid)
    edges = collections.defaultdict(set)
    for uid, text in code.items():
        counts = collections.Counter(IDENT.findall(text))
        for name in set(FORWARD_DECL.findall(text)):
            owners = defined.get(name, ())
            if len(owners) == 1 and counts[name] > 1:
                owner = next(iter(owners))
                if owner != uid:
                    edges[uid].add(owner)
    return edges


def flags_for(cfg, u, macro_rules, known_macros):
    text = strip_comments(u["text"], keep_includes=False)
    body = DIRECTIVE_LINE.sub("", text)
    flags = []
    lines = u["text"].count("\n")
    if lines > cfg["graph"]["large_unit_lines"]:
        flags.append("large")
    cond_names = set()
    for expr in CONDITIONAL.findall(text):
        cond_names.update(IDENT.findall(expr))
    tokens = set(IDENT.findall(body))
    design = set()
    dispatch = False
    for name in (cond_names | tokens) & known_macros:
        rule = lookup(macro_rules, name, "macros")
        if not rule:
            continue
        if rule["strategy"] == "dispatch" and name in cond_names:
            dispatch = True
        if rule["strategy"] == "design":
            design.add(name)
    if ";" not in body and "{" not in body and not design:
        flags.append("empty")
    if dispatch:
        flags.append("dispatch")
    if design:
        flags.append("design-macros")
    return flags, lines, sorted(design)


def strongly_connected(nodes, deps):
    """Tarjan, iterative. Components come out dependencies-first."""
    index, low, on, stack, out = {}, {}, set(), [], []
    counter = 0
    for root in nodes:
        if root in index:
            continue
        work = [(root, iter(sorted(deps[root])))]
        index[root] = low[root] = counter
        counter += 1
        stack.append(root)
        on.add(root)
        while work:
            v, it = work[-1]
            advanced = False
            for w in it:
                if w not in index:
                    index[w] = low[w] = counter
                    counter += 1
                    stack.append(w)
                    on.add(w)
                    work.append((w, iter(sorted(deps[w]))))
                    advanced = True
                    break
                if w in on:
                    low[v] = min(low[v], index[w])
            if advanced:
                continue
            work.pop()
            if work:
                low[work[-1][0]] = min(low[work[-1][0]], low[v])
            if low[v] == index[v]:
                comp = []
                while True:
                    w = stack.pop()
                    on.discard(w)
                    comp.append(w)
                    if w == v:
                        break
                out.append(sorted(comp))
    return out


def usage_edges(cfg, units):
    """A unit that names a type needs the unit that defines it, whether or not it includes it:
    C++ sources lean on a precompiled header and on forward declarations, and the target language
    has neither. Only names defined by exactly one unit count, so a common nested name (Node,
    Edge) never creates an edge. Project-wide aliases count as uses of the types they stand for."""
    code = {uid: strip_comments(u["text"], keep_includes=False) for uid, u in units.items()}
    defined = collections.defaultdict(set)
    for uid, text in code.items():
        if units[uid]["kind"] != "library":
            continue
        for name in TYPE_DEF.findall(text):
            defined[name].add(uid)
    owner = {name: next(iter(o)) for name, o in defined.items() if len(o) == 1}
    # A name defined several times still has one owner when only one definition is top-level
    # (class Body, against helper structs named Body nested in other units). The kinds table
    # knows which definitions are nested.
    kcfg = cfg.get("kinds", {})
    kpath = resolve(cfg, kcfg["output"]) if kcfg.get("output") else None
    if kpath and os.path.exists(kpath):
        with open(kpath) as f:
            for name, k in json.load(f)["types"].items():
                if name in owner:
                    continue
                defs = k.get("defs") or [{"unit": u} for u in k.get("units", [])]
                top = {d["unit"] for d in defs if not d.get("nested") and d["unit"] in units
                       and units[d["unit"]]["kind"] == "library"}
                if len(top) == 1:
                    owner[name] = next(iter(top))
    alias_owner = collections.defaultdict(set)
    acfg = cfg.get("aliases")
    if acfg and os.path.exists(resolve(cfg, acfg["table"])):
        with open(resolve(cfg, acfg["table"])) as f:
            for name, a in json.load(f).items():
                for field in ("type", "type_double"):
                    for target in re.findall(r'\bNolt\.(\w+)', a.get(field, "")):
                        if target in owner:
                            alias_owner[name].add(owner[target])
    edges = collections.defaultdict(set)
    for uid, text in code.items():
        for name in set(IDENT.findall(text)):
            if name in owner and owner[name] != uid:
                edges[uid].add(owner[name])
            for o in alias_owner.get(name, ()):
                if o != uid:
                    edges[uid].add(o)
    return edges


def build(cfg):
    units, file_unit = read_units(cfg)
    macro_rules = load_json(cfg, "macros", {"macros": {}, "patterns": []})
    disp_rules = load_json(cfg, "dispositions", {"units": {}, "patterns": []})
    inc, excluded_includes = include_edges(cfg, units, file_unit)
    fwd = forward_edges(units) if cfg["graph"].get("forward_declarations", True) else {}
    if cfg["graph"].get("usage_dependencies", False):
        for uid, extra in usage_edges(cfg, units).items():
            fwd.setdefault(uid, set()).update(extra)
    inventory = load_json(cfg, "inventory", None)
    if inventory is None:
        sys.exit("macro inventory missing: run port-preprocess inventory first")
    known_macros = {e["name"] for e in inventory}
    capable_flags = set(cfg["graph"]["capable_flags"])
    type_map = load_json(cfg, "types", {"types": {}})
    mapped = {}
    for type_name, t in type_map["types"].items():
        for src in t["source"]:
            mapped.setdefault(src, []).append(type_name)
    problems = []

    for uid, u in units.items():
        u["flags"], u["lines"], u["design_macros"] = flags_for(cfg, u, macro_rules, known_macros)
        rule = lookup(disp_rules, uid, "units")
        if uid in mapped:
            if rule:
                problems.append(f"{uid} is replaced by the type map and also has a disposition: remove one")
            u["disposition"] = "map"
            u["note"] = "type map: " + "; ".join(mapped[uid])
            u["drop_deps"] = set()
        elif rule:
            if rule.get("disposition") not in DISPOSITIONS:
                sys.exit(f"dispositions: {uid}: disposition must be one of {sorted(DISPOSITIONS)}")
            u["disposition"] = rule["disposition"]
            u["note"] = rule.get("note", "")
            u["drop_deps"] = set(rule.get("drop_deps", []))
            u["add_deps"] = set(rule.get("add_deps", []))
            unknown = u["add_deps"] - set(units)
            if unknown:
                sys.exit(f"dispositions: {uid}: add_deps names unknown units {sorted(unknown)}")
        else:
            u["disposition"] = "exclude" if "empty" in u["flags"] else "translate"
            u["note"] = "empty after stripping" if "empty" in u["flags"] else ""
            u["drop_deps"] = set()

    live = {uid for uid, u in units.items() if u["disposition"] in ("translate", "hand")}
    deps = {uid: set() for uid in live}
    forward_only = {uid: set() for uid in live}
    blocked = collections.defaultdict(set)
    for uid in live:
        u = units[uid]
        for d in (inc.get(uid, set()) | fwd.get(uid, set()) | u.get("add_deps", set())) - u["drop_deps"]:
            dd = units[d]["disposition"]
            if dd in ("translate", "hand"):
                deps[uid].add(d)
                if d not in inc.get(uid, set()):
                    forward_only[uid].add(d)
            elif dd == "exclude" and d in inc.get(uid, set()) and "empty" not in units[d]["flags"]:
                blocked[uid].add(d)
        for f in excluded_includes.get(uid, set()) - u["drop_deps"]:
            blocked[uid].add(f)

    for uid in sorted(blocked):
        what = ", ".join(sorted(blocked[uid]))
        problems.append(f"{uid} ({units[uid]['kind']}) depends on excluded: {what}")

    comps = strongly_connected(sorted(live), deps)
    comp_of = {u: i for i, c in enumerate(comps) for u in c}
    level = {}
    for i, comp in enumerate(comps):
        lv = 0
        for u in comp:
            for d in deps[u]:
                if comp_of[d] != i:
                    lv = max(lv, level[comp_of[d]] + 1)
        level[i] = lv

    # Tests gate at the highest library level they reach, not at their own depth.
    gate_memo = {}

    def gate(uid):
        if uid in gate_memo:
            return gate_memo[uid]
        gate_memo[uid] = -1
        g = -1
        for d in deps[uid]:
            g = max(g, level[comp_of[d]] if units[d]["kind"] == "library" else gate(d))
        gate_memo[uid] = g
        return g

    lib_names = collections.defaultdict(list)
    for uid in units:
        if units[uid]["kind"] == "library":
            lib_names[os.path.basename(uid).lower()].append(uid)
    tested_by = collections.defaultdict(set)
    for uid in live:
        if units[uid]["kind"] != "test":
            continue
        for d in deps[uid]:
            if units[d]["kind"] == "library":
                tested_by[d].add(uid)
        stem = re.sub(r'tests?$', '', os.path.basename(uid).lower())
        for target in lib_names.get(stem, []):
            if target in live:
                tested_by[target].add(uid)
            elif units[target]["disposition"] in ("map", "exclude") and units[uid]["disposition"] == "translate":
                problems.append(f"{uid} tests {target}, which is {units[target]['disposition']}: "
                                "give the test a disposition")

    out_units = {}
    for uid in sorted(units):
        u = units[uid]
        rec = {
            "kind": u["kind"], "files": u["files"], "lines": u["lines"],
            "disposition": u["disposition"], "flags": u["flags"],
        }
        if u["note"]:
            rec["note"] = u["note"]
        if u["design_macros"]:
            rec["design_macros"] = u["design_macros"]
        if uid in live:
            c = comp_of[uid]
            rec["target"] = target_path(cfg, uid)
            rec["deps"] = sorted(deps[uid])
            if forward_only[uid]:
                rec["forward_deps"] = sorted(forward_only[uid])
            rec["cluster"] = comps[c][0] if len(comps[c]) > 1 else None
            if u["kind"] == "library":
                rec["level"] = level[c]
                rec["tests"] = sorted(tested_by.get(uid, ()))
                if u["disposition"] == "translate":
                    capable = capable_flags & set(u["flags"])
                    rec["tier"] = "capable" if capable else "cheap"
            else:
                rec["gate_level"] = gate(uid)
        out_units[uid] = rec

    clusters = {c[0]: c for c in comps if len(c) > 1}
    graph = {"units": out_units, "clusters": clusters, "problems": problems}
    path = resolve(cfg, cfg["graph"]["output"])
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        json.dump(graph, f, indent=1)
        f.write("\n")
    return graph, path


def cmd_build(cfg, args):
    graph, path = build(cfg)
    units = graph["units"]
    lib = {k: v for k, v in units.items() if v["kind"] == "library"}
    tests = {k: v for k, v in units.items() if v["kind"] == "test"}
    print(f"{len(units)} units -> {path}")
    by = collections.Counter((v["kind"], v["disposition"]) for v in units.values())
    for (kind, disp), n in sorted(by.items()):
        print(f"  {kind:13} {disp:10} {n}")
    live = {k: v for k, v in lib.items() if "level" in v}
    levels = sorted({v["level"] for v in live.values()})
    print(f"{len(levels)} levels, {len(graph['clusters'])} clusters "
          f"(sizes {sorted((len(c) for c in graph['clusters'].values()), reverse=True)})")
    print("level  units  lines  cheap  capable  hand  untested  new-tests")
    for lv in levels:
        us = [v for v in live.values() if v["level"] == lv]
        new_tests = [t for t in tests.values() if t.get("gate_level") == lv]
        print(f"{lv:5}  {len(us):5}  {sum(u['lines'] for u in us):5}  "
              f"{sum(u.get('tier') == 'cheap' for u in us):5}  "
              f"{sum(u.get('tier') == 'capable' for u in us):7}  "
              f"{sum(u['disposition'] == 'hand' for u in us):4}  "
              f"{sum(not u['tests'] for u in us):8}  {len(new_tests):9}")
    for p in graph["problems"]:
        print(f"problem: {p}")
    if graph["problems"]:
        sys.exit(f"{len(graph['problems'])} problems: resolve in the dispositions file")


def load_graph(cfg):
    path = resolve(cfg, cfg["graph"]["output"])
    if not os.path.exists(path):
        sys.exit(f"{path} missing: run build first")
    with open(path) as f:
        return json.load(f)


def cmd_level(cfg, args):
    units = load_graph(cfg)["units"]
    for uid, u in units.items():
        if u.get("level") == args.n:
            extra = u.get("tier") or u["disposition"]
            cluster = f" cluster={u['cluster']}" if u["cluster"] else ""
            print(f"unit  {uid}  {u['lines']} lines  {extra}  "
                  f"[{' '.join(u['flags'])}]{cluster}  tests={len(u['tests'])}")
    for uid, u in units.items():
        if u.get("gate_level") == args.n:
            print(f"{u['kind']}  {uid}  {u['lines']} lines")


def cmd_unit(cfg, args):
    units = load_graph(cfg)["units"]
    if args.id not in units:
        sys.exit(f"unknown unit {args.id}")
    print(json.dumps(units[args.id], indent=1))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default="port/port.json")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("build")
    lv = sub.add_parser("level")
    lv.add_argument("n", type=int)
    un = sub.add_parser("unit")
    un.add_argument("id")
    args = ap.parse_args()
    cfg = load_config(args.config)
    {"build": cmd_build, "level": cmd_level, "unit": cmd_unit}[args.cmd](cfg, args)


if __name__ == "__main__":
    main()
