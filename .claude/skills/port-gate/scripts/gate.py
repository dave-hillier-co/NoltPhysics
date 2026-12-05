#!/usr/bin/env python3
"""Gate stage of a C/C++ port: decides whether a translated level is green.

Subcommands (n is the level being gated):
  promote <n>    Copy the level's staged translations into the build tree. Files already there
                 are left alone, so it is safe to repeat; --force overwrites them.
  preflight <n>  Check every target of levels <= n exists.
  build <n>      Build, bucket diagnostics by unit, write fix briefs, print the dispatch table.
  test <n>       Run the tests, bucket failures, write fix briefs, print the dispatch table.
  parity <n>     Report source identifiers missing from each translated file of the level.
  defaults <n>   Report fields of the level declared without an initialiser whose type is a struct
                 with a non-trivial parameterless constructor (the field starts zeroed, the source
                 member starts in that constructor's state).
  review <n>     Write fidelity-review briefs for units no test targets; print the dispatch table.
  log <n>        Summarise the change log of the level by category.
  accept <n>     Mark the level's open needs, blocked and finding entries as read and settled.
  green <n>      Verify build, tests and markers, then record the level as green.

parity, defaults and review take --staged to read the staging directory instead of the build tree, so
they can run on any level as soon as it is translated, long before it is gated.

All paths in the config are relative to the config file's directory.
"""
import argparse
import collections
import datetime
import json
import os
import re
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

COMMENT_OR_STRING = re.compile(
    r'//[^\n]*|/\*.*?\*/|"(?:\\.|[^"\\\n])*"|\'(?:\\.|[^\'\\\n])*\'', re.S)
IDENT = re.compile(r'[A-Za-z_]\w*')
MARKER = re.compile(r'PORT-TODO\((\w+)\)[^\n]*')
SKILL_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CATEGORIES = ["call-site", "cast", "convention-violation", "convention-gap", "type-map", "marker",
              "library-bug", "test-translation", "deviation", "needs", "blocked", "finding"]
CPP_WORDS = set("""alignas alignof and auto bool break case catch char class const constexpr
const_cast continue decltype default delete do double dynamic_cast else enum explicit extern false
final float for friend goto if inline int long mutable namespace new noexcept not nullptr operator
or override private protected public register reinterpret_cast return short signed sizeof static
static_assert static_cast struct switch template this throw true try typedef typeid typename union
unsigned using virtual void volatile while include pragma once define ifdef ifndef endif elif
defined std nodiscard maybe_unused fallthrough""".split())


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


class Port:
    def __init__(self, cfg):
        self.cfg = cfg
        self.gate = cfg["gate"]
        self.units = read_json(resolve(cfg, cfg["graph"]["output"]))["units"]
        self.target_root = resolve(cfg, cfg["target_root"])
        self.staging = resolve(cfg, cfg.get("staging") or cfg["target_root"])
        self.staged = False
        self.stripped = resolve(cfg, cfg["stripped"])
        self.by_target = {os.path.normpath(os.path.join(self.target_root, u["target"])): uid
                          for uid, u in self.units.items() if u.get("target")}

    def level_of(self, uid):
        u = self.units[uid]
        return u.get("level", u.get("gate_level"))

    def live(self, n, exact=False):
        for uid, u in self.units.items():
            if u["disposition"] not in ("translate", "hand"):
                continue
            lv = self.level_of(uid)
            if lv is not None and (lv == n if exact else lv <= n):
                yield uid

    def target(self, uid):
        root = self.staging if self.staged else self.target_root
        return os.path.join(root, self.units[uid]["target"])

    def staged_target(self, uid):
        return os.path.join(self.staging, self.units[uid]["target"])

    def sources(self, uid):
        order = {".h": 0, ".inl": 1, ".cpp": 2}
        files = sorted(self.units[uid]["files"], key=lambda p: order.get(os.path.splitext(p)[1], 3))
        return [os.path.join(self.stripped, p) for p in files]

    def source_text(self, uid):
        out = []
        for p in self.sources(uid):
            with open(p, errors="replace") as f:
                out.append(f.read())
        return "\n".join(out)

    def brief(self, uid):
        return os.path.join(resolve(self.cfg, self.cfg["briefs"]), uid + ".md")

    def gate_dir(self, n, *parts):
        d = os.path.join(resolve(self.cfg, self.gate["output"]), f"L{n:02d}", *parts)
        os.makedirs(d, exist_ok=True)
        return d

    def log_path(self, n, uid, suffix="jsonl"):
        path = os.path.join(resolve(self.cfg, self.gate["log"]), f"L{n:02d}", f"{uid}.{suffix}")
        os.makedirs(os.path.dirname(path), exist_ok=True)
        return path

    def model(self, role):
        return self.cfg["models"][self.gate["models"][role]]

    def markers(self, uid):
        path = self.target(uid)
        if not os.path.exists(path):
            return []
        found = []
        with open(path, errors="replace") as f:
            for i, line in enumerate(f, 1):
                m = MARKER.search(line)
                if m:
                    found.append((i, m.group(0).strip()))
        return found

    def prompt(self, name):
        with open(os.path.join(SKILL_DIR, "prompts", name)) as f:
            return f.read().strip()


def missing_targets(port, n):
    return [uid for uid in port.live(n) if not os.path.exists(port.target(uid))]


def write_aliases(port, n):
    """Namespace-scope aliases of the source become global using aliases, declared once per
    project. Only aliases whose defining unit is at or below the level are emitted, because an
    alias of a type that does not exist yet does not compile."""
    acfg = port.cfg.get("aliases")
    if not acfg:
        return
    table = read_json(resolve(port.cfg, acfg["table"]), {})
    lines = ["// Generated by the port gate from port/aliases.json. Do not edit.", ""]
    count = 0
    kinds = read_json(resolve(port.cfg, port.cfg["kinds"]["output"]), {"types": {}})["types"]

    def exists(type_name):
        """True when the unit defining a type of the port is at or below the level."""
        k = kinds.get(type_name.split(".")[0].split("<")[0])
        if not k:
            return True     # a hand-written or generated type: present from the start
        units = k.get("units") or [d["unit"] for d in k.get("defs", []) if not d.get("nested")]
        levels = [port.level_of(u) for u in units if u in port.units]
        return any(lv is not None and lv <= n for lv in levels)

    per_output = {out: list(lines) for out in acfg["outputs"]}
    for name, a in sorted(table.items()):
        # Kept by translators, replaced by the type afterwards (port/idioms.md): projects with new translation declare
        # these themselves in TranslationAliases.cs, and the renamed projects no longer use them.
        if a.get("translation_only"):
            continue
        used = re.findall(r'\bNolt\.([\w.]+)', a["type"] + " " + a.get("type_double", ""))
        if all(exists(t) for t in used):
            if a.get("type_double"):
                entry = ["#if JPH_DOUBLE_PRECISION", f"global using {name} = {a['type_double']};",
                         "#else", f"global using {name} = {a['type']};", "#endif"]
            else:
                entry = [f"global using {name} = {a['type']};"]
            # An alias of a type outside the library is emitted only into the projects that can see the type
            for out in a.get("outputs", acfg["outputs"]):
                per_output[out] += entry
            count += 1
    for out in acfg["outputs"]:
        path = os.path.join(port.target_root, out)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as f:
            f.write("\n".join(per_output[out]) + "\n")
    print(f"{count} of {len(table)} global aliases emitted for levels up to {n}")


def write_symbols(port, n):
    """Hand-written code that mentions types of a later level sits behind a symbol. A symbol is
    defined once every unit it names is at or below the level."""
    scfg = port.cfg.get("symbols")
    if not scfg:
        return
    table = read_json(resolve(port.cfg, scfg["table"]), {})
    on = [name for name, units in sorted(table.items())
          if all(u in port.units and port.level_of(u) is not None and port.level_of(u) <= n for u in units)]
    path = os.path.join(port.target_root, scfg["output"])
    with open(path, "w") as f:
        f.write("<!-- Generated by the port gate from port/symbols.json. Do not edit. -->\n<Project>\n"
                "\t<PropertyGroup>\n\t\t<DefineConstants>$(DefineConstants)"
                + "".join(";" + name for name in on) + "</DefineConstants>\n\t</PropertyGroup>\n</Project>\n")
    print(f"{len(on)} of {len(table)} guard symbols defined for levels up to {n}")


def held_path(port, uid):
    return os.path.join(resolve(port.cfg, port.cfg.get("held", "held")), port.units[uid]["target"])


def cmd_promote(port, args):
    copied = kept = 0
    missing = []
    # A change to the graph can move a unit above the level being gated after it was promoted.
    # Its file, with any fixes already made, is held aside and comes back when its level does.
    held = 0
    only = re.compile(args.units) if getattr(args, "units", None) else None
    for uid, u in sorted(port.units.items()):
        if only:
            break
        lv = port.level_of(uid)
        if u["disposition"] == "translate" and lv is not None and lv > args.n \
                and port.staging != port.target_root and os.path.exists(port.target(uid)):
            dst = held_path(port, uid)
            os.makedirs(os.path.dirname(dst), exist_ok=True)
            shutil.move(port.target(uid), dst)
            held += 1
    if held:
        print(f"{held} files of higher levels moved out of the build tree and held")
    for uid in sorted(port.live(args.n, exact=only is None)):
        if port.units[uid]["disposition"] != "translate":
            continue
        if only and not only.search(uid):
            continue
        src, dst = port.staged_target(uid), port.target(uid)
        if src == dst:
            continue
        if os.path.exists(dst) and not args.force:
            kept += 1
        elif os.path.exists(held_path(port, uid)):
            os.makedirs(os.path.dirname(dst), exist_ok=True)
            shutil.move(held_path(port, uid), dst)
            copied += 1
        elif not os.path.exists(src):
            missing.append(uid)
        else:
            os.makedirs(os.path.dirname(dst), exist_ok=True)
            shutil.copyfile(src, dst)
            copied += 1
    for uid in missing:
        print(f"not staged\t{uid}")
    write_aliases(port, args.n)
    write_symbols(port, args.n)
    print(f"level {args.n}: {copied} promoted, {kept} already in the tree, {len(missing)} not staged")
    if missing:
        sys.exit(1)


def cmd_preflight(port, args):
    missing = missing_targets(port, args.n)
    for uid in missing:
        u = port.units[uid]
        print(f"missing\tL{port.level_of(uid)}\t{u['disposition']}\t{uid}\t{u['target']}")
    for name, h in read_json(resolve(port.cfg, port.cfg["types"]), {}).get("helpers", {}).items():
        if not os.path.exists(os.path.join(port.target_root, h["target"])):
            missing.append(name)
            print(f"missing\thelper\thand\t{name}\t{h['target']}")
    if missing:
        sys.exit(f"{len(missing)} targets missing: the level cannot be gated")
    print("all targets present")


def log_section(port, n, uid):
    return [
        "## Change log", "",
        f"Append one JSON object per line to `{port.log_path(n, uid)}` for every change you make "
        "and every problem you leave. Create the file if it does not exist. Fields:", "",
        '- `"category"`: one of ' + ", ".join(f"`{c}`" for c in CATEGORIES if c != "finding"),
        '- `"line"`: line number in the target file',
        '- `"change"`: what you changed, in one sentence',
        '- `"why"`: the compiler error, test failure or source difference that required it',
        '- `"rule"`: only for `convention-gap`: the rule that would have prevented this, worded so it '
        'could be added to the conventions',
        '- `"other"`: only for `needs`: the unit or file that has to change', "",
        "Changes of the same category with the same cause on several lines may share one entry "
        'with `"line"` as a list.', "",
    ]


def context_section(port, uid):
    lines = ["## Files", "", f"Target file, the only file you may edit: `{port.target(uid)}`", "",
             "C++ source of this unit, the reference for what the code must do:", ""]
    lines += [f"- `{p}`" for p in port.sources(uid)]
    lines += ["", "The translation brief for this unit, which contains the conventions, the macro "
              f"rules and the type map it was translated under: `{port.brief(uid)}`", ""]
    return lines


# ---------------------------------------------------------------- build

def run_build(port):
    proc = subprocess.run(port.gate["build_command"], cwd=port.target_root,
                          capture_output=True, text=True)
    pattern = re.compile(port.gate["diagnostic_pattern"], re.M)
    seen, diags = set(), []
    for m in pattern.finditer(proc.stdout + "\n" + proc.stderr):
        d = m.groupdict()
        path = d["file"].strip()
        if not os.path.isabs(path):
            path = os.path.join(port.target_root, path)
        key = (os.path.normpath(path), int(d["line"]), d["code"], d["message"])
        if d["severity"] != "error" or key in seen:
            continue
        seen.add(key)
        diags.append({"file": key[0], "line": key[1], "code": key[2], "message": key[3]})
    return proc.returncode, diags, proc.stdout + proc.stderr


def cmd_build(port, args):
    n = args.n
    missing = missing_targets(port, n)
    if missing and not args.partial:
        sys.exit(f"{len(missing)} targets missing: run preflight")
    code, diags, raw = run_build(port)
    rounds = port.gate_dir(n, "build")
    k = len([d for d in os.listdir(rounds) if d.startswith("round-")]) + 1
    rdir = os.path.join(rounds, f"round-{k:02d}")
    os.makedirs(rdir)
    with open(os.path.join(rdir, "output.txt"), "w") as f:
        f.write(raw)

    by_unit, other = collections.defaultdict(list), []
    for d in diags:
        uid = port.by_target.get(d["file"])
        (by_unit[uid] if uid else other).append(d)
    history_path = os.path.join(rounds, "history.json")
    history = read_json(history_path, {})
    marked = {uid for uid in port.live(n, exact=True)
              if port.units[uid]["disposition"] == "translate" and port.markers(uid)}
    # Requests other fixers logged against a unit are delivered in that unit's next brief.
    requests = collections.defaultdict(list)
    unrouted = []
    done_path = os.path.join(rounds, "delivered.json")
    delivered = set(read_json(done_path, []))
    for e in read_log(port, n)[0]:
        key = f"{e['unit']}|{e.get('line')}|{e.get('other')}|{e.get('why')}"
        if e["category"] != "needs" or key in delivered:
            continue
        named = str(e.get("other", ""))
        match = [uid for uid in port.units if port.units[uid].get("target")
                 and (named == uid or named.endswith(port.units[uid]["target"])
                      or os.path.basename(uid) == os.path.splitext(os.path.basename(named))[0])]
        if len(match) != 1:
            # Fixers often add words after the unit ("Jolt/X/Y (add a constructor)"): take the
            # longest unit id or target path that the text contains.
            inside = [uid for uid in port.units if port.units[uid].get("target")
                      and (uid in named or port.units[uid]["target"] in named)]
            if inside:
                best = max(inside, key=len)
                match = [best] if all(uid in best for uid in inside) else match
        if len(match) == 1 and (port.level_of(match[0]) or 0) > n \
                and port.units[match[0]]["disposition"] == "translate":
            # The unit is gated later: carry the request to its level, where its fixer gets it.
            later = port.log_path(port.level_of(match[0]), e["unit"] + ".forwarded")
            with open(later, "a") as f:
                f.write(json.dumps({k: v for k, v in e.items() if k != "unit"}) + "\n")
            delivered.add(key)
            print(f"  request from {e['unit']} forwarded to level {port.level_of(match[0])}: {match[0]}")
        elif len(match) == 1:
            requests[match[0]].append((key, e))
        else:
            unrouted.append(f"  unrouted request from {e['unit']}: {named!r}: {e.get('why', '')}")

    findings = collections.defaultdict(list)
    for e in open_findings(port, n):
        key = f"finding|{e['unit']}|{e.get('line')}|{e.get('what')}"
        if key not in delivered and e["unit"] in port.units:
            findings[e["unit"]].append((key, e))

    print(f"round {k}: build exit {code}, {len(diags)} errors in {len(by_unit)} units"
          + (f", {len(other)} outside any unit" if other else ""))
    codes = collections.Counter(d["code"] for d in diags)
    if codes:
        print("  " + ", ".join(f"{c} {v}" for c, v in codes.most_common(8)))
    if code != 0 and not diags:
        print(f"  build failed with no parsed diagnostics: read {os.path.join(rdir, 'output.txt')}")
    for d in other[:10]:
        print(f"  outside units: {d['file']}({d['line']}): {d['code']}: {d['message']}")
    for line in unrouted:
        print(line)

    cap = port.gate["max_errors_in_brief"]
    rows = []
    for uid in sorted(set(by_unit) | marked | set(requests) | set(findings)):
        errs = sorted(by_unit.get(uid, []), key=lambda d: d["line"])
        u = port.units[uid]
        past = history.setdefault(uid, [])
        past.append(len(errs))
        asks = "; ".join(f"{e['unit']}: {e.get('why', '')}" for _, e in requests.get(uid, []))
        if u["disposition"] == "hand":
            rows.append(("hand", "coordinator", uid, f"{len(errs)} errors", asks))
            continue
        if port.level_of(uid) is None or port.level_of(uid) > n:
            rows.append(("higher-level", "coordinator", uid, f"{len(errs)} errors",
                         asks or "a unit above this level is involved: the graph is missing a dependency"))
            continue
        lower = port.level_of(uid) < n
        if lower and not errs and not requests.get(uid):
            continue
        # A unit of a lower level with errors was broken by a change this level made to something
        # it uses (a base class signature, most often). Its fixer, on the capable tier, brings it
        # back in line; the change is logged at the unit's own level and every level is retested.
        # A request against a unit of a lower level that still compiles goes to that unit's
        # fixer on the capable tier, and is logged at the unit's own level: a member the level
        # above needs and the source has is a gap in the green unit, fixed at its source.
        log_level = port.level_of(uid) if lower else n
        stuck = lower or len(past) >= 2 and past[-1] >= past[-2] and past[-1] > 0
        role = "build_escalated" if stuck or len(past) > port.gate["cheap_rounds"] else "build"
        out = [f"# Build fix brief: {uid} (level {n}, round {k})", "", port.prompt("fix-build.md"), ""]
        out += context_section(port, uid)
        out += ["## Compiler errors in the target file", ""]
        if errs:
            out += [f"- line {d['line']}: {d['code']}: {d['message']}" for d in errs[:cap]]
            if len(errs) > cap:
                out += ["", f"{len(errs) - cap} further errors are not listed. Many errors share a "
                        "cause; fix the listed ones and the rest are reported next round."]
        else:
            out += ["None. This file is here for its markers only."]
        out += ["", "## Markers in the target file", ""]
        marks = port.markers(uid)
        out += [f"- line {ln}: {text}" for ln, text in marks] or ["None."]
        out += ["", "## Requests from other units", ""]
        if requests.get(uid):
            out += ["Fixers of other files traced a problem to this file. Check each against the "
                    "C++ source of this unit; if this file does differ from its source or from the "
                    "conventions, fix it here and log the change. If the request is mistaken, log "
                    "`blocked` saying why.", ""]
            out += [f"- from {e['unit']}: {e.get('why', '')} {e.get('change', '')}".rstrip()
                    for _, e in requests[uid]]
            delivered.update(key for key, _ in requests[uid])
        else:
            out += ["None."]
        out += ["", "## Review findings", ""]
        if findings.get(uid):
            out += ["A reviewer compared this file with its C++ source and reported the differences "
                    "below. Check each against the source. If it is real, fix it and log the change "
                    'as `library-bug` with an extra field `"finding"` set to the finding\'s line '
                    "number as given here. If the finding is mistaken, log `blocked` with the same "
                    '`"finding"` field and say why.', ""]
            out += [f"- finding {e.get('line', '?')} ({e.get('severity', '?')}, source "
                    f"{e.get('source', '?')}): {e.get('what', '')}" for _, e in findings[uid]]
            delivered.update(key for key, _ in findings[uid])
        else:
            out += ["None."]
        out += [""] + log_section(port, log_level, uid)
        path = os.path.join(rdir, uid + ".md")
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as f:
            f.write("\n".join(out))
        rows.append(("lower-level" if lower else u["kind"], port.model(role), uid,
                     f"{len(errs)} errors, {len(marks)} markers, {len(requests.get(uid, []))} requests, "
                     f"{len(findings.get(uid, []))} findings", path))
    with open(history_path, "w") as f:
        json.dump(history, f, indent=1)
    with open(done_path, "w") as f:
        json.dump(sorted(delivered), f, indent=1)
    for row in rows:
        print("\t".join(row))
    # Requests against hand-written or out-of-level units are the coordinator's; they are listed
    # above every round but do not keep the build loop going.
    if not diags and code == 0 and not [r for r in rows if r[1] != "coordinator"]:
        print("build clean")


# ---------------------------------------------------------------- tests

def suites_by_class(port, n):
    pattern = re.compile(port.gate["suite_pattern"])
    out = {}
    for uid in port.live(n):
        if port.units[uid]["kind"] == "test":
            for name in pattern.findall(port.source_text(uid)):
                out[name] = uid
    return out


def run_tests(port, n):
    rdir = port.gate_dir(n, "test")
    k = len([d for d in os.listdir(rdir) if d.startswith("round-")]) + 1
    rdir = os.path.join(rdir, f"round-{k:02d}")
    os.makedirs(rdir)
    cmd = [a.replace("{dir}", rdir).replace("{trx}", "results.trx") for a in port.gate["test_command"]]
    proc = subprocess.run(cmd, cwd=port.target_root, capture_output=True, text=True)
    with open(os.path.join(rdir, "output.txt"), "w") as f:
        f.write(proc.stdout + proc.stderr)
    trx = os.path.join(rdir, "results.trx")
    results = []
    if os.path.exists(trx):
        for el in ET.parse(trx).getroot().iter():
            if not el.tag.endswith("}UnitTestResult"):
                continue
            message = stack = ""
            for sub in el.iter():
                if sub.tag.endswith("}Message"):
                    message = (sub.text or "").strip()
                elif sub.tag.endswith("}StackTrace"):
                    stack = (sub.text or "").strip()
            results.append({"name": el.get("testName"), "outcome": el.get("outcome"),
                            "message": message, "stack": stack})
    return k, rdir, proc.returncode, results


def cmd_test(port, args):
    n = args.n
    k, rdir, code, results = run_tests(port, n)
    by_class = suites_by_class(port, n)
    passed = [r for r in results if r["outcome"] == "Passed"]
    failed = [r for r in results if r["outcome"] not in ("Passed", "NotExecuted")]
    skipped = [r for r in results if r["outcome"] == "NotExecuted"]
    print(f"round {k}: test exit {code}, {len(passed)} passed, {len(failed)} failed, {len(skipped)} skipped")
    if not results:
        print(f"  no results parsed: read {os.path.join(rdir, 'output.txt')}")
    if skipped:
        print("  skipped tests are not allowed: " + ", ".join(r["name"] for r in skipped[:5]))

    failing = collections.defaultdict(list)
    for r in failed:
        parts = r["name"].split(".")
        cls = parts[-2] if len(parts) >= 2 else parts[0]
        failing[by_class.get(cls, f"unknown test class {cls}")].append(r)

    # A test fixer may edit its test file and the translated units that test targets. Tests that
    # share an editable unit are merged into one fixer so no two fixers edit the same file.
    editable = {}
    for tuid in failing:
        if tuid not in port.units:
            continue
        editable[tuid] = {uid for uid, u in port.units.items()
                          if tuid in u.get("tests", ()) and u["disposition"] == "translate"
                          and u.get("level", 10 ** 9) <= n}
    groups = []
    for tuid, libs in editable.items():
        merged = {"tests": {tuid}, "libs": set(libs)}
        for g in [g for g in groups if g["libs"] & merged["libs"]]:
            merged["tests"] |= g["tests"]
            merged["libs"] |= g["libs"]
            groups.remove(g)
        groups.append(merged)

    for g in groups:
        tests = sorted(g["tests"])
        out = [f"# Test fix brief: {', '.join(tests)} (level {n}, round {k})", "",
               port.prompt("fix-test.md"), "", "## Files", "", "Files you may edit:", ""]
        for tuid in tests:
            out.append(f"- test `{port.target(tuid)}`, translated from "
                       + ", ".join(f"`{p}`" for p in port.sources(tuid)))
        for uid in sorted(g["libs"]):
            out.append(f"- library `{port.target(uid)}`, translated from "
                       + ", ".join(f"`{p}`" for p in port.sources(uid))
                       + f"; its translation brief is `{port.brief(uid)}`")
        out += ["", "Every other file is read-only for you.", "", "## Failing tests", ""]
        for tuid in tests:
            for r in failing[tuid]:
                out += [f"### {r['name']}", "", "```", r["message"][:1500], r["stack"][:1500], "```", ""]
        out += log_section(port, n, tests[0])
        path = os.path.join(rdir, tests[0] + ".md")
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as f:
            f.write("\n".join(out))
        count = sum(len(failing[t]) for t in tests)
        print("\t".join(["test", port.model("test"), ", ".join(tests), f"{count} failing", path]))
    for tuid in failing:
        if tuid not in port.units:
            print(f"unmapped\tcoordinator\t{tuid}\t{len(failing[tuid])} failing")
    if results and not failed and not skipped and code == 0:
        print("tests clean")


# ---------------------------------------------------------------- parity and review

def parity_ignore(port):
    cfg = port.cfg
    ignore = set(CPP_WORDS) | set(port.gate.get("parity_ignore", []))
    for e in read_json(resolve(cfg, cfg["inventory"]), []):
        ignore.add(e["name"])
    tm = read_json(resolve(cfg, cfg["types"]), {})
    ignore.update(IDENT.findall(json.dumps({k: tm.get(k) for k in ("std", "names", "other_members")})))
    for name, t in tm.get("types", {}).items():
        ignore.update(IDENT.findall(name))
        ignore.update(t.get("members", {}))
    table = read_json(resolve(cfg, cfg["kinds"]["output"]), {"aliases": {}})
    ignore.update(q.split("::")[-1] for q in table["aliases"])
    return ignore


def parity_of(port, uid, ignore):
    src = strip_comments(port.source_text(uid))
    src = re.sub(r'^[ \t]*#[ \t]*include[^\n]*$', '', src, flags=re.M)
    with open(port.target(uid), errors="replace") as f:
        dst = set(IDENT.findall(f.read()))
    names = set(IDENT.findall(src)) - ignore
    return sorted(names - dst), len(names)


def cmd_parity(port, args):
    ignore = parity_ignore(port)
    threshold = port.gate["parity_threshold"]
    flagged = 0
    for uid in sorted(port.live(args.n, exact=True)):
        if port.units[uid]["disposition"] != "translate" or not os.path.exists(port.target(uid)):
            continue
        missing, total = parity_of(port, uid, ignore)
        if total and len(missing) / total > threshold:
            flagged += 1
            print(f"{len(missing)}/{total}\t{uid}\t{' '.join(missing[:20])}")
    print(f"{flagged} units above {threshold:.0%} missing identifiers")


STRUCT_DECL = re.compile(r'\bstruct\s+(\w+)\b')
FIELD_DECL = re.compile(r'^[ \t]+(?:(?:public|private|protected|internal|readonly)[ \t]+)+(\w+)[ \t]+(m\w+)[ \t]*;', re.M)


def struct_defaults(text):
    """Names of the structs in text whose parameterless constructor assigns something"""
    found = set()
    for m in STRUCT_DECL.finditer(text):
        name = m.group(1)
        ctor = re.search(r'\bpublic\s+' + name + r'\s*\(\s*\)\s*(?::\s*this\([^)]*\))?\s*\{([^}]*)\}', text[m.end():m.end() + 40000])
        if ctor and ctor.group(1).strip():
            found.add(name)
    return found


def cmd_defaults(port, args):
    # The whole build tree defines the struct types; the level's own files are the ones checked.
    texts = {}
    for uid in port.live(args.n):
        path = port.target(uid)
        if os.path.exists(path):
            with open(path) as f:
                texts[uid] = strip_comments(f.read())
    with_ctor = set()
    for text in texts.values():
        with_ctor |= struct_defaults(text)
    # A constructor that only zeroes (mTotalLambda = Vec3.sZero()) is reported too; skip those by recording them in the
    # gate config under "zeroing_defaults".
    with_ctor -= set(port.gate.get("zeroing_defaults", []))
    count = 0
    for uid in sorted(port.live(args.n, exact=True)):
        text = texts.get(uid)
        if text is None:
            continue
        for m in FIELD_DECL.finditer(text):
            if m.group(1) in with_ctor:
                count += 1
                line = text.count("\n", 0, m.start()) + 1
                print(f"{uid}:{line}\t{m.group(1)} {m.group(2)}\tadd = new {m.group(1)}() (a struct owner also needs an explicit parameterless constructor)")
    print(f"{count} fields start zeroed where the source member starts in its type's default constructor state")


def cmd_review(port, args):
    n = args.n
    tm = read_json(resolve(port.cfg, port.cfg["types"]), {"types": {}})
    ignore = parity_ignore(port)
    rdir = port.gate_dir(n, "review")
    for uid in sorted(port.live(n, exact=True)):
        u = port.units[uid]
        if u["disposition"] != "translate" or u["kind"] != "library" or u.get("tests"):
            continue
        if not os.path.exists(port.target(uid)):
            print(f"missing\t-\t{uid}\tnot translated yet")
            continue
        if os.path.exists(port.log_path(n, uid, "review.jsonl")) and not getattr(args, "again", False):
            continue    # reviewed already, perhaps ahead of the gate
        code = strip_comments(port.source_text(uid))
        out = [f"# Fidelity review brief: {uid} (level {n})", "", port.prompt("review-unit.md"), "",
               "## Files", "", f"Translated file: `{port.target(uid)}`", "", "C++ source:", ""]
        out += [f"- `{p}`" for p in port.sources(uid)]
        out += ["", f"The translation brief, with the conventions and type map: `{port.brief(uid)}`", "",
                "## Hazards of the mapped types this unit uses", ""]
        hazards = []
        for name, t in tm["types"].items():
            if re.search(t.get("match", re.escape(name)), code):
                hazards += [f"- {name}: {h}" for h in t["hazards"]]
        out += hazards or ["None."]
        missing, total = parity_of(port, uid, ignore)
        out += ["", "## Source identifiers absent from the translated file", "",
                (" ".join(f"`{m}`" for m in missing[:60]) if missing else "None."), "",
                "Each of these is a name the source uses that the translation does not. Account for "
                "every one: a rule that removes it, or a finding.", "",
                "## Findings", "",
                f"Write one JSON object per line to `{port.log_path(n, uid, 'review.jsonl')}`. Create "
                'the file even if you find nothing; an empty file means the unit passed. Fields: '
                '`"category"`: `"finding"`; `"severity"`: `"wrong"` (behaviour differs), `"missing"` '
                '(source code with no counterpart) or `"added"` (code with no source); `"line"`: line '
                'in the translated file; `"source"`: file name and line in the C++; `"what"`: the '
                'difference in one sentence.', ""]
        path = os.path.join(rdir, uid + ".md")
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as f:
            f.write("\n".join(out))
        print("\t".join(["review", port.model("review"), uid, f"{u['lines']} lines", path]))


# ---------------------------------------------------------------- log and green

def read_log(port, n):
    root = os.path.join(resolve(port.cfg, port.gate["log"]), f"L{n:02d}")
    entries, bad, reviewed = [], [], set()
    for dirpath, _, names in os.walk(root):
        for name in names:
            if not name.endswith(".jsonl"):
                continue
            path = os.path.join(dirpath, name)
            unit = os.path.relpath(path, root).replace(".review.jsonl", "").replace(".jsonl", "")
            if name.endswith(".review.jsonl"):
                reviewed.add(unit)
            with open(path, errors="replace") as f:
                for i, line in enumerate(f, 1):
                    if not line.strip():
                        continue
                    try:
                        e = json.loads(line)
                        assert e["category"] in CATEGORIES
                        e["unit"] = unit
                        entries.append(e)
                    except Exception:
                        bad.append(f"{path}:{i}")
    return entries, bad, reviewed


def open_findings(port, n):
    """Findings no fixer has answered: a fix or a refusal carries the finding's line number."""
    entries = read_log(port, n)[0]
    answered = {(e["unit"], str(e["finding"])) for e in entries
                if e["category"] != "finding" and e.get("finding") is not None}
    return [e for e in entries if e["category"] == "finding"
            and (e["unit"], str(e.get("line"))) not in answered]


def cmd_log(port, args):
    entries, bad, _ = read_log(port, args.n)
    by = collections.Counter(e["category"] for e in entries)
    units = collections.defaultdict(set)
    for e in entries:
        units[e["category"]].add(e["unit"])
    print(f"level {args.n}: {len(entries)} log entries")
    for cat in CATEGORIES:
        if by[cat]:
            print(f"  {cat:22} {by[cat]:4} in {len(units[cat])} units")
    for cat, title in (("convention-gap", "Proposed rules"), ("needs", "Requests for other files"),
                       ("blocked", "Blocked"), ("deviation", "Deviations from the source"),
                       ("finding", "Review findings")):
        rows = [e for e in entries if e["category"] == cat]
        if rows:
            print(f"\n{title}:")
        for e in rows:
            text = e.get("rule") or e.get("what") or e.get("change", "")
            extra = f" -> {e['other']}" if e.get("other") else ""
            print(f"  {e['unit']}:{e.get('line', '?')}{extra}: {text}")
    for b in bad:
        print(f"unreadable log line: {b}")


def cmd_accept(port, args):
    """Record every open needs, blocked and finding entry of the level as accepted. The log is
    append-only, so an entry stays in it after the problem it describes is solved; the coordinator
    runs this after reading `log` and confirming that each one is solved or is a known difference."""
    status_path = resolve(port.cfg, port.gate["status"])
    status = read_json(status_path, {"green": {}})
    entries = read_log(port, args.n)[0]
    keys = {f"{e['unit']}:{e.get('line', '?')}:{e['category']}"
            for e in [e for e in entries if e["category"] in ("needs", "blocked")] + open_findings(port, args.n)}
    accepted = set(status.setdefault("accepted", {}).get(str(args.n), [])) | keys
    status["accepted"][str(args.n)] = sorted(accepted)
    with open(status_path, "w") as f:
        json.dump(status, f, indent=1)
        f.write("\n")
    print(f"level {args.n}: {len(keys)} entries accepted")


def cmd_green(port, args):
    n = args.n
    status_path = resolve(port.cfg, port.gate["status"])
    status = read_json(status_path, {"green": {}})
    if n > 0 and str(n - 1) not in status["green"]:
        sys.exit(f"level {n - 1} is not green")
    problems = [f"missing target: {u}" for u in missing_targets(port, n)]
    code, diags, _ = run_build(port)
    if code != 0 or diags:
        problems.append(f"build: exit {code}, {len(diags)} errors")
    else:
        _, _, tcode, results = run_tests(port, n)
        failed = [r for r in results if r["outcome"] != "Passed"]
        has_tests = any(port.units[u]["kind"] == "test" for u in port.live(n))
        if failed or (has_tests and (tcode != 0 or not results)):
            problems.append(f"tests: exit {tcode}, {len(failed)} not passing of {len(results)}")
    deferred = set(status.get("deferred_markers", {}).get(str(n), []))
    for uid in port.live(n, exact=True):
        marks = port.markers(uid)
        if marks and uid not in deferred:
            problems.append(f"markers: {uid} has {len(marks)}")
    entries, bad, reviewed = read_log(port, n)
    open_items = [e for e in entries if e["category"] in ("needs", "blocked")]
    wrong = open_findings(port, n)
    accepted = set(status.get("accepted", {}).get(str(n), []))
    for e in open_items + wrong:
        key = f"{e['unit']}:{e.get('line', '?')}:{e['category']}"
        if key not in accepted:
            problems.append(f"open {e['category']}: {key}")
    for uid in port.live(n, exact=True):
        u = port.units[uid]
        if u["disposition"] == "translate" and u["kind"] == "library" and not u.get("tests") \
                and uid not in reviewed:
            problems.append(f"not reviewed: {uid}")
    problems += [f"unreadable log line: {b}" for b in bad]
    if problems:
        for p in problems:
            print(p)
        sys.exit(f"level {n} is not green: {len(problems)} problems")
    status["green"][str(n)] = {"date": datetime.date.today().isoformat(),
                               "units": len(list(port.live(n, exact=True))),
                               "log_entries": len(entries)}
    with open(status_path, "w") as f:
        json.dump(status, f, indent=1)
        f.write("\n")
    print(f"level {n} is green")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default="port/port.json")
    ap.add_argument("--target-root", help="gate a scratch copy instead of the configured target")
    ap.add_argument("--partial", action="store_true",
                    help="build even though targets are missing; for trial runs only")
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("promote", "preflight", "build", "test", "parity", "defaults", "review", "log", "accept", "green"):
        sp = sub.add_parser(name)
        sp.add_argument("n", type=int)
        if name == "promote":
            sp.add_argument("--force", action="store_true")
            sp.add_argument("--units", help="regex: promote only matching units, every level up to n, and hold nothing. "
                            "For adding new code on top of a port whose other units are already promoted and changed.")
        if name in ("parity", "defaults", "review"):
            sp.add_argument("--staged", action="store_true")
        if name == "review":
            sp.add_argument("--again", action="store_true", help="review units that already have a review")
    args = ap.parse_args()
    cfg = load_config(args.config)
    if args.target_root:
        root = os.path.abspath(args.target_root)
        cfg["target_root"] = root
        cfg["staging"] = None
        cfg["briefs"] = os.path.join(root, "briefs")
        cfg["gate"] = dict(cfg["gate"], output=os.path.join(root, "gate"),
                           log=os.path.join(root, "log"), status=os.path.join(root, "status.json"))
    port = Port(cfg)
    port.staged = getattr(args, "staged", False)
    {"promote": cmd_promote, "preflight": cmd_preflight, "build": cmd_build, "test": cmd_test, "parity": cmd_parity,
     "defaults": cmd_defaults, "review": cmd_review, "log": cmd_log, "accept": cmd_accept, "green": cmd_green}[args.cmd](port, args)


if __name__ == "__main__":
    main()
