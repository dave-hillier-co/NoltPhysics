#!/usr/bin/env python3
"""Type-map stage of a C/C++ port.

Checks that every standard-library name and every foreign-style member call in the stripped
source has a recorded target-language equivalent.

Subcommands:
  inventory  List std:: names and foreign-style member calls with counts and coverage.
  check      Exit non-zero if anything is uncovered or the type map is malformed.
  contracts  List template parameters that need a declared contract, with their assignment.

All paths in the config are relative to the config file's directory.
"""
import argparse
import collections
import json
import os
import re
import sys

COMMENT_OR_STRING = re.compile(
    r'//[^\n]*|/\*.*?\*/|"(?:\\.|[^"\\\n])*"|\'(?:\\.|[^\'\\\n])*\'', re.S)
STD_NAME = re.compile(r'\bstd::\w+')
MEMBER_CALL = re.compile(r'(?:\.|->)\s*([A-Za-z_]\w*)\s*\(')
REQUIRED = ("source", "target", "why", "members", "rules", "hazards")


def load_config(path):
    with open(path) as f:
        cfg = json.load(f)
    cfg["_base"] = os.path.dirname(os.path.abspath(path))
    return cfg


def resolve(cfg, rel):
    return os.path.normpath(os.path.join(cfg["_base"], rel))


def load_types(cfg):
    path = resolve(cfg, cfg["types"])
    if not os.path.exists(path):
        return {"types": {}, "std": {}, "other_members": {}}
    with open(path) as f:
        tm = json.load(f)
    for name, t in tm.get("types", {}).items():
        missing = [k for k in REQUIRED if k not in t]
        if missing:
            sys.exit(f"{path}: {name}: missing {', '.join(missing)}")
    return tm


def strip_comments(text):
    def repl(m):
        s = m.group(0)
        if s.startswith("/*"):
            return "\n" * s.count("\n")
        return "" if s.startswith("//") else '""'
    return COMMENT_OR_STRING.sub(repl, text)


def scan(cfg, tm):
    stripped = resolve(cfg, cfg["stripped"])
    if not os.path.isdir(stripped):
        sys.exit(f"{stripped} missing: run port-preprocess strip first")
    exts = tuple(cfg["source"]["extensions"])
    foreign = re.compile(cfg["foreign_member_pattern"])
    foreign_name = re.compile(cfg.get("foreign_name_pattern", r"(?!x)x"))
    c_names = collections.Counter()
    replaced = {u for t in tm["types"].values() for u in t["source"]}
    disp = {"units": {}, "patterns": []}
    disp_path = resolve(cfg, cfg["dispositions"])
    if os.path.exists(disp_path):
        with open(disp_path) as f:
            disp = json.load(f)

    def not_translated(unit):
        rule = disp.get("units", {}).get(unit) or next(
            (p for p in disp.get("patterns", []) if re.search(p["match"], unit)), None)
        return unit in replaced or (rule is not None and rule["disposition"] != "translate")
    seen_units = set()
    site_types = {name: (re.compile(t["site_pattern"]), t.get("sites", {}))
                  for name, t in tm["types"].items() if "site_pattern" in t}
    found_sites = collections.defaultdict(set)
    std = collections.Counter()
    members = collections.Counter()
    where = collections.defaultdict(set)
    for dirpath, _, names in os.walk(stripped):
        for n in names:
            if not n.endswith(exts):
                continue
            rel = os.path.relpath(os.path.join(dirpath, n), stripped)
            unit = os.path.splitext(rel)[0]
            seen_units.add(unit)
            if not_translated(unit):
                continue
            with open(os.path.join(stripped, rel), errors="replace") as f:
                text = strip_comments(f.read())
            for name in STD_NAME.findall(text):
                std[name] += 1
                where[name].add(unit)
            for name in MEMBER_CALL.findall(text):
                if foreign.search(name):
                    members[name] += 1
                    where[name].add(unit)
            for m in foreign_name.finditer(text):
                c_names[m.group(0)] += 1
                where[m.group(0)].add(unit)
            for type_name, (pattern, _) in site_types.items():
                for m in pattern.finditer(text):
                    declared = next(g for g in m.groups() if g)
                    found_sites[type_name].add(f"{unit}:{declared}")
    site_problems = []
    for type_name, (_, sites) in site_types.items():
        for key in sorted(found_sites[type_name] - set(sites)):
            site_problems.append(f"{type_name}: site {key} has no chosen target")
        for key in sorted(set(sites) - found_sites[type_name]):
            site_problems.append(f"{type_name}: listed site {key} is not in the source")
        for key, site in sites.items():
            if "target" not in site:
                site_problems.append(f"{type_name}: site {key} needs a target")
    unknown_sources = sorted(replaced - seen_units)
    return std, members, c_names, where, unknown_sources, site_problems


TEMPLATE = re.compile(r'template\s*<([^<>]*(?:<[^<>]*>[^<>]*)*)>\s*')
FUNCTION_HEAD = re.compile(r'[^;{]*?(\w+)\s*\(([^{;]*)\)\s*(?:const\s*)?(?:->[^{;]*)?\{', re.S)


def block_end(text, start):
    depth = 0
    for i in range(start, len(text)):
        if text[i] == "{":
            depth += 1
        elif text[i] == "}":
            depth -= 1
            if depth == 0:
                return i
    return len(text)


def scan_templates(cfg, tm):
    """Find template type parameters the body uses by calling members or operators on a value
    of that type. Each one needs a contract, because a generic needs a declared constraint."""
    stripped = resolve(cfg, cfg["stripped"])
    exts = tuple(cfg["source"]["extensions"])
    replaced = {u for t in tm["types"].values() for u in t["source"]}
    disp = {"units": {}, "patterns": []}
    disp_path = resolve(cfg, cfg["dispositions"])
    if os.path.exists(disp_path):
        with open(disp_path) as f:
            disp = json.load(f)
    found = {}
    for dirpath, _, files in os.walk(stripped):
        for n in sorted(files):
            if not n.endswith(exts):
                continue
            rel = os.path.relpath(os.path.join(dirpath, n), stripped)
            unit = os.path.splitext(rel)[0]
            rule = disp.get("units", {}).get(unit) or next(
                (p for p in disp.get("patterns", []) if re.search(p["match"], unit)), None)
            if unit in replaced or (rule is not None and rule["disposition"] != "translate"):
                continue
            with open(os.path.join(stripped, rel), errors="replace") as f:
                text = strip_comments(f.read())
            for m in TEMPLATE.finditer(text):
                params = [x.split()[-1] for x in re.findall(r'(?:class|typename)\s+\w+', m.group(1))]
                head = FUNCTION_HEAD.match(text[m.end():m.end() + 1500])
                if not params or not head:
                    continue
                start = m.end() + head.end() - 1
                body = text[start:block_end(text, start)]
                for p in params:
                    for arg in re.finditer(r'(?:const\s+)?\b' + re.escape(p) + r'\s*(?:&&?|\*)?\s*(\w+)',
                                           head.group(2)):
                        name = re.escape(arg.group(1))
                        uses = set(re.findall(r'\b' + name + r'\s*(?:\.|->)\s*(\w+)\s*\(', body))
                        if re.search(r'\b' + name + r'\s*\(', body):
                            uses.add("()")
                        if re.search(r'\b' + name + r'\s*\[', body):
                            uses.add("[]")
                        if uses:
                            key = f"{unit}::{head.group(1)}<{p}>"
                            found.setdefault(key, set()).update(uses)
    return {k: sorted(v) for k, v in sorted(found.items())}


def load_contracts(cfg):
    path = resolve(cfg, cfg["contracts"])
    if not os.path.exists(path):
        return {"contracts": {}, "parameters": {}}
    with open(path) as f:
        return json.load(f)


def report_contracts(cfg, tm, verbose):
    table = load_contracts(cfg)
    found = scan_templates(cfg, tm)
    problems, pending = [], []
    for key, uses in found.items():
        name = table["parameters"].get(key)
        contract = table["contracts"].get(name) if name else None
        if not name:
            problems.append(f"template parameter without a contract: {key} uses {' '.join(uses)}")
        elif contract is None:
            problems.append(f"{key} names unknown contract {name}")
        elif not contract.get("declaration"):
            pending.append(f"{key} -> {name} (pending)")
        if verbose:
            print(f"{name or 'UNASSIGNED':28} {key}  [{' '.join(uses)}]")
    # "manual" lists parameters the scan cannot see (the template only forwards its argument).
    for key in sorted(set(table["parameters"]) - set(found) - set(table.get("manual", []))):
        problems.append(f"contract assigned to a template parameter not in the source: {key}")
    print(f"{len(found)} duck-typed template parameters, {len(table['contracts'])} contracts, "
          f"{len(pending)} pending, {len(problems)} problems")
    for p in pending:
        print("pending: " + p)
    for p in problems:
        print(p)
    return problems


def coverage(tm):
    member_owner = collections.defaultdict(list)
    for name, t in tm["types"].items():
        for m in t["members"]:
            member_owner[m].append(name)
    for m in tm.get("other_members", {}):
        member_owner[m].append("other_members")
    return set(tm.get("std", {})), member_owner


def report(cfg, only_uncovered, limit):
    tm = load_types(cfg)
    std, members, names, where, unknown_sources, site_problems = scan(cfg, tm)
    std_covered, member_owner = coverage(tm)
    rows = []
    for name, n in std.most_common():
        rows.append(("std", name, n, "covered" if name in std_covered else None))
    for name, n in members.most_common():
        owners = member_owner.get(name)
        rows.append(("member", name, n, ", ".join(owners) if owners else None))
    for name, n in names.most_common():
        rows.append(("name", name, n, "covered" if name in tm.get("names", {}) else None))
    uncovered = [r for r in rows if r[3] is None]
    shown = uncovered if only_uncovered else rows
    for kind, name, n, cover in shown[:limit]:
        sample = ", ".join(sorted(where[name])[:2])
        print(f"{n:5}  {kind:6}  {name:40}  {cover or 'UNCOVERED  e.g. ' + sample}")
    print(f"{len(tm['types'])} mapped types, {len(std)} std names, {len(members)} member names, "
          f"{len(uncovered)} uncovered")
    for u in unknown_sources:
        print(f"type map names a source unit that does not exist: {u}")
    for p in site_problems:
        print(p)
    return uncovered, unknown_sources + site_problems


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default="port/port.json")
    sub = ap.add_subparsers(dest="cmd", required=True)
    inv = sub.add_parser("inventory")
    inv.add_argument("--uncovered", action="store_true")
    inv.add_argument("--limit", type=int, default=200)
    sub.add_parser("check")
    sub.add_parser("contracts")
    args = ap.parse_args()
    cfg = load_config(args.config)
    if args.cmd == "inventory":
        report(cfg, args.uncovered, args.limit)
    elif args.cmd == "contracts":
        report_contracts(cfg, load_types(cfg), True)
    else:
        uncovered, unknown = report(cfg, True, 10000)
        problems = report_contracts(cfg, load_types(cfg), False)
        if uncovered or unknown or problems:
            sys.exit("type map incomplete")


if __name__ == "__main__":
    main()
