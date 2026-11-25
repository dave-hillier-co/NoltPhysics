#!/usr/bin/env python3
"""Adds [SerializePointer] and [SerializeInstance] to translated serializable fields.

The object stream needs to know how the source held each registered member: a raw pointer
(`T *`) is written as "pointer T", a class-kind object held by value is written inline, and a
Ref<T> is written as a reference. In C# all three are a plain reference field, so the difference
is recorded as an attribute, derived here from the C++ declaration of the member.

Usage: serialize_markers.py <root> [--check]     root is the staging directory or the port root.
"""
import json, os, re, sys

HERE = os.path.dirname(os.path.abspath(__file__))
PORT = os.path.dirname(HERE)
ADD = re.compile(r'JPH_ADD_(?:ENUM_)?ATTRIBUTE(?:_WITH_ALIAS)?\s*\(\s*([\w:]+)\s*,\s*(\w+)')
COMMENT = re.compile(r'//[^\n]*|/\*.*?\*/', re.S)


def main():
    root = os.path.abspath(sys.argv[1])
    check = "--check" in sys.argv
    graph = json.load(open(os.path.join(PORT, "generated/graph.json")))["units"]
    table = json.load(open(os.path.join(PORT, "generated/kinds.json")))
    kinds, aliases = table["types"], table["aliases"]
    stripped = os.path.join(PORT, "generated/stripped")
    changed = missing = 0
    for uid, u in sorted(graph.items()):
        if u.get("disposition") != "translate" or not u.get("target"):
            continue
        text = "\n".join(COMMENT.sub("", open(os.path.join(stripped, f), errors="replace").read()) for f in u["files"])
        members = {m.group(2) for m in ADD.finditer(text)}
        target = os.path.join(root, u["target"])
        if not members or not os.path.exists(target):
            continue
        cs = open(target).read()
        out = cs
        for member in sorted(members):
            decl = re.search(r'(?m)^[ \t]*((?:const[ \t]+)?[\w:]+(?:[ \t]*<[^;{}()]*>)?[ \t]*\**)[ \t]*\b' + member
                             + r'\b[ \t]*(?:\[[^\]]*\][ \t]*)*(?:=[^;]*|\{[^;]*\})?;', text)
            if not decl:
                continue
            # The same member name declared with different types in one unit (a settings class and
            # its runtime class): the registered one cannot be told apart here.
            every = {re.sub(r'\s+', ' ', d.group(1).strip()) for d in re.finditer(
                r'(?m)^[ \t]*((?:const[ \t]+)?[\w:]+(?:[ \t]*<[^;{}()]*>)?[ \t]*\**)[ \t]*\b' + member
                + r'\b[ \t]*(?:\[[^\]]*\][ \t]*)*(?:=[^;]*|\{[^;]*\})?;', text)} - {"return"}
            if len(every) > 1:
                print(f"ambiguous, decide by hand\t{uid}\t{member}\t{' | '.join(sorted(every))}")
                continue
            ctype = decl.group(1).strip()
            inner = ctype
            while True:
                m = re.match(r'(?:const\s+)?(?:Array|StaticArray)\s*<\s*(.+?)(?:\s*,\s*[\w:]+)?\s*>$', inner)
                if not m:
                    break
                inner = m.group(1).strip()
            # A class-scope alias (using Points = Array<Point>) stands for its target.
            bare = re.sub(r'^const\s+', '', inner).strip()
            def owned_here(q):
                k = kinds.get(q.split("::")[0], {})
                return uid in (k.get("units") or [d["unit"] for d in k.get("defs", [])])
            targets = {t for q, t in aliases.items() if q.endswith("::" + bare) and owned_here(q)}
            if len(targets) == 1:
                inner = targets.pop()
                while True:
                    m = re.match(r'(?:const\s+)?(?:Array|StaticArray)\s*<\s*(.+?)(?:\s*,\s*[\w:]+)?\s*>$', inner)
                    if not m:
                        break
                    inner = m.group(1).strip()
            if re.match(r'(?:const\s+)?(?:Ref|RefConst)\s*<', inner):
                continue
            if inner.endswith("*"):
                marker = "SerializePointer"
            else:
                name = re.sub(r'^const\s+', '', inner).split("<")[0].split("::")[-1].strip()
                k = kinds.get(name, {})
                kind = k.get("kind")
                if kind == "mixed":
                    defs = [d["kind"] for d in k.get("defs", []) if d["unit"] == uid] or [d["kind"] for d in k.get("defs", []) if not d.get("nested")]
                    kind = defs[0] if len(set(defs)) == 1 else None
                if kind != "class":
                    continue
                marker = "SerializeInstance"
            field = re.search(r'(?m)^([ \t]*)\[Serialize\([^\]]*\)\]([ \t]*\n[ \t]*|[ \t]+)(?![ \t]*\[Serialize)[^\n;]*\b' + member + r'\b[^\n]*;', out)
            if not field:
                missing += 1
                print(f"no [Serialize] field found\t{uid}\t{member}\t{ctype}")
                continue
            before = out[max(0, field.start() - 60):field.start()]
            if f"[{marker}]" in before or f"[{marker}]" in field.group(0):
                continue
            out = out[:field.start()] + f"{field.group(1)}[{marker}]\n" + out[field.start():]
            changed += 1
            print(f"{marker}\t{uid}\t{member}\t{ctype}")
        if out != cs and not check:
            open(target, "w").write(out)
    print(f"{changed} markers {'needed' if check else 'added'}, {missing} registered members with no [Serialize] field")


if __name__ == "__main__":
    main()
