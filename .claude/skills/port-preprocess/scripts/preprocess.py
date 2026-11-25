#!/usr/bin/env python3
"""Preprocessor stage of a C/C++ port.

Subcommands:
  inventory  List every macro the source depends on, with its classification.
  check      Exit non-zero if any macro is unclassified.
  strip      Write a copy of the source with pinned macros resolved by unifdef.

All paths in the config are relative to the config file's directory.
"""
import argparse
import collections
import fnmatch
import json
import os
import re
import shutil
import subprocess
import sys

STRATEGIES = {"pin", "carry", "dispatch", "rewrite", "design"}

COMMENT_OR_STRING = re.compile(
    r'//[^\n]*|/\*.*?\*/|"(?:\\.|[^"\\\n])*"|\'(?:\\.|[^\'\\\n])*\'', re.S)
DIRECTIVE = re.compile(r'^[ \t]*#[ \t]*(\w+)[ \t]*(.*)$')
IDENT = re.compile(r'[A-Za-z_]\w*')
CONDITION_KEYWORDS = {"defined", "true", "false", "__has_include", "__has_cpp_attribute",
                      "__has_feature", "__has_builtin", "__has_attribute"}


def load_config(path):
    with open(path) as f:
        cfg = json.load(f)
    cfg["_base"] = os.path.dirname(os.path.abspath(path))
    return cfg


def resolve(cfg, rel):
    return os.path.normpath(os.path.join(cfg["_base"], rel))


def source_files(cfg):
    """Yield paths relative to the source root, sorted."""
    src = cfg["source"]
    root = resolve(cfg, src["root"])
    exts = tuple(src["extensions"])
    exclude = src.get("exclude", [])
    found = []
    for d in src["dirs"]:
        for dirpath, _, names in os.walk(os.path.join(root, d)):
            for n in names:
                rel = os.path.relpath(os.path.join(dirpath, n), root)
                if n.endswith(exts) and not any(fnmatch.fnmatch(rel, g) for g in exclude):
                    found.append(rel)
    return root, sorted(found)


def strip_comments(text):
    def keep_strings(m):
        s = m.group(0)
        if s.startswith("/"):
            return "\n" * s.count("\n") if s.startswith("/*") else ""
        return '""'
    return COMMENT_OR_STRING.sub(keep_strings, text)


def logical_lines(text):
    """Yield (line_number, text) with backslash continuations joined."""
    buf, start = "", 0
    for i, line in enumerate(text.split("\n"), 1):
        if not buf:
            start = i
        if line.endswith("\\"):
            buf += line[:-1] + " "
            continue
        yield start, buf + line
        buf = ""
    if buf:
        yield start, buf


def scan(cfg):
    root, files = source_files(cfg)
    macros = {}
    tokens = collections.Counter()
    token_files = collections.defaultdict(set)

    def entry(name):
        return macros.setdefault(name, {
            "name": name, "kinds": set(), "defined_at": [],
            "condition_uses": 0, "condition_files": set()})

    for rel in files:
        with open(os.path.join(root, rel), errors="replace") as f:
            text = strip_comments(f.read())
        pending_guard = None
        for lineno, line in logical_lines(text):
            m = DIRECTIVE.match(line)
            if not m:
                if line.strip():
                    pending_guard = None
                for t in IDENT.findall(line):
                    tokens[t] += 1
                    token_files[t].add(rel)
                continue
            kind, rest = m.group(1), m.group(2)
            if kind in ("if", "elif", "ifdef", "ifndef"):
                rest = re.sub(r'__has_\w+\s*\([^)]*\)', '', rest)
                names = [t for t in IDENT.findall(rest) if t not in CONDITION_KEYWORDS]
                if kind == "ifndef" and len(names) == 1:
                    pending_guard = (names[0], lineno)
                for n in names:
                    e = entry(n)
                    e["kinds"].add("condition")
                    e["condition_uses"] += 1
                    e["condition_files"].add(rel)
            elif kind == "define":
                dm = re.match(r'([A-Za-z_]\w*)(\()?', rest)
                if not dm:
                    continue
                name = dm.group(1)
                if pending_guard and pending_guard[0] == name:
                    # include guard: undo the condition count and skip
                    e = macros[name]
                    e["condition_uses"] -= 1
                    if e["condition_uses"] == 0 and not e["defined_at"]:
                        del macros[name]
                    pending_guard = None
                    continue
                e = entry(name)
                e["kinds"].add("function" if dm.group(2) else "object")
                if len(e["defined_at"]) < 3:
                    e["defined_at"].append(f"{rel}:{lineno}")
                body = rest[dm.end():]
                for t in IDENT.findall(body):
                    tokens[t] += 1
                    token_files[t].add(rel)
            if kind != "ifndef":
                pending_guard = None

    out = []
    for name, e in macros.items():
        out.append({
            "name": name,
            "kinds": sorted(e["kinds"]),
            "external": not e["defined_at"],
            "defined_at": e["defined_at"],
            "condition_uses": e["condition_uses"],
            "condition_files": len(e["condition_files"]),
            "code_uses": tokens.get(name, 0),
            "code_files": len(token_files.get(name, ())),
        })
    out.sort(key=lambda e: (-(e["condition_uses"] + e["code_uses"]), e["name"]))
    return out


def load_classification(cfg):
    path = resolve(cfg, cfg["macros"])
    if not os.path.exists(path):
        return {"macros": {}, "patterns": []}
    with open(path) as f:
        cls = json.load(f)
    for name, rule in list(cls.get("macros", {}).items()) + [
            (p["match"], p) for p in cls.get("patterns", [])]:
        if rule.get("strategy") not in STRATEGIES:
            sys.exit(f"{path}: {name}: strategy must be one of {sorted(STRATEGIES)}")
        if rule["strategy"] == "pin" and "define" not in rule:
            sys.exit(f"{path}: {name}: pin needs \"define\": true, false or a value string")
    return cls


def classify(cls, name):
    rule = cls.get("macros", {}).get(name)
    if rule:
        return rule
    for p in cls.get("patterns", []):
        if re.search(p["match"], name):
            return p
    return None


def cmd_inventory(cfg, args):
    cls = load_classification(cfg)
    inv = scan(cfg)
    for e in inv:
        rule = classify(cls, e["name"])
        e["strategy"] = rule["strategy"] if rule else None
    out_path = resolve(cfg, cfg["inventory"])
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    with open(out_path, "w") as f:
        json.dump(inv, f, indent=1)
        f.write("\n")
    by = collections.Counter(e["strategy"] or "UNCLASSIFIED" for e in inv)
    print(f"{len(inv)} macros -> {out_path}")
    for k, v in sorted(by.items()):
        print(f"  {k:13} {v}")
    rows = [e for e in inv if not e["strategy"]] if args.unclassified else inv
    for e in rows[:args.limit]:
        print(f"{e['condition_uses']:5} cond {e['code_uses']:5} code  "
              f"{'/'.join(e['kinds']):18} {'ext' if e['external'] else 'src'}  "
              f"{e['strategy'] or '-':9} {e['name']}")
    return inv


def cmd_check(cfg, args):
    cls = load_classification(cfg)
    missing = [e for e in scan(cfg) if not classify(cls, e["name"])]
    for e in missing:
        where = e["defined_at"][0] if e["defined_at"] else "external"
        print(f"unclassified: {e['name']} ({'/'.join(e['kinds'])}, {where})")
    if missing:
        sys.exit(f"{len(missing)} unclassified macros")
    print("all macros classified")


def simplify_condition(expr, pinned):
    """Fold pinned symbols out of a condition unifdef could not fully resolve."""
    def sub_defined(m):
        name = m.group(1) or m.group(2)
        return ("1" if pinned[name] else "0") if name in pinned else m.group(0)
    expr = re.sub(r'defined\s*\(\s*(\w+)\s*\)|defined\s+(\w+)', sub_defined, expr)
    rules = [
        (r'!\s*0\b', '1'), (r'!\s*1\b', '0'),
        (r'\(\s*([01])\s*\)', r'\1'),
        (r'\b0\s*\|\|\s*', ''), (r'\s*\|\|\s*0\b', ''),
        (r'\b1\s*&&\s*', ''), (r'\s*&&\s*1\b', ''),
    ]
    while True:
        before = expr
        for pat, rep in rules:
            expr = re.sub(pat, rep, expr)
        if expr == before:
            return expr


def fold_residuals(path, pinned):
    """Rewrite #if/#elif lines in place; return pinned names still present."""
    with open(path, errors="replace") as f:
        lines = f.read().split("\n")
    left = set()
    for i, line in enumerate(lines):
        m = re.match(r'^([ \t]*#[ \t]*(?:if|elif)\b)(.*)$', line)
        if not m or line.endswith("\\"):
            continue
        expr, _, comment = m.group(2).partition("//")
        folded = simplify_condition(expr, pinned)
        if folded != expr:
            lines[i] = m.group(1) + folded.rstrip() + (" //" + comment if comment else "")
        left.update(t for t in IDENT.findall(folded) if t in pinned)
    with open(path, "w") as f:
        f.write("\n".join(lines))
    return left


def cmd_strip(cfg, args):
    if not shutil.which("unifdef"):
        sys.exit("unifdef not found on PATH")
    cls = load_classification(cfg)
    flags, pinned = [], {}
    for e in scan(cfg):
        rule = classify(cls, e["name"])
        if not rule or rule["strategy"] != "pin" or "condition" not in e["kinds"]:
            continue
        d = rule["define"]
        pinned[e["name"]] = d is not False
        if d is False:
            flags.append(f"-U{e['name']}")
        elif d is True:
            flags.append(f"-D{e['name']}")
        else:
            flags.append(f"-D{e['name']}={d}")
    root, files = source_files(cfg)
    out_root = resolve(cfg, cfg["stripped"])
    if os.path.isdir(out_root):
        shutil.rmtree(out_root)
    changed = 0
    residual = collections.defaultdict(list)
    for rel in files:
        dst = os.path.join(out_root, rel)
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        r = subprocess.run(["unifdef", *flags, "-o", dst, os.path.join(root, rel)],
                           capture_output=True, text=True)
        if r.returncode > 1:
            sys.exit(f"unifdef failed on {rel}: {r.stderr.strip()}")
        changed += r.returncode
        for name in fold_residuals(dst, pinned):
            residual[name].append(rel)
    print(f"{len(files)} files -> {out_root} ({changed} changed, {len(flags)} pinned symbols)")
    for name, where in sorted(residual.items()):
        print(f"residual pinned symbol in a condition: {name} ({', '.join(where[:3])})")
    if residual:
        sys.exit("pinned symbols survived stripping; resolve by hand or extend simplify_condition")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default="port/port.json")
    sub = ap.add_subparsers(dest="cmd", required=True)
    inv = sub.add_parser("inventory")
    inv.add_argument("--unclassified", action="store_true", help="print only unclassified macros")
    inv.add_argument("--limit", type=int, default=60)
    sub.add_parser("check")
    sub.add_parser("strip")
    args = ap.parse_args()
    cfg = load_config(args.config)
    {"inventory": cmd_inventory, "check": cmd_check, "strip": cmd_strip}[args.cmd](cfg, args)


if __name__ == "__main__":
    main()
