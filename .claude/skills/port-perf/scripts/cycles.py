#!/usr/bin/env python3
"""Cycle-weighted profiles of a port against its source, down to single instructions (Apple silicon).

Subcommands:
  record <binary> <out> [args...]   Run <binary> [args...] under Instruments' CPU Profiler template (samples on CPU
                                    cycles, each with its cycle weight and call stack) and export the samples to
                                    <out>.xml (the trace is kept as <out>.trace).
  top <xml> <steps> [n]             Cycles per step by function (innermost frame), the n largest (default 25).
  where <xml> <binary>[:<symbols>] <symbol regex> <steps> [n]
                                    The matching function with the most cycles: its disassembly with kilocycles per step
                                    on each instruction, then its n hottest instructions (default 25) and its cycles by
                                    instruction kind (load, store, vector, branch, other). <symbols> is a separate file
                                    to read symbols from (a .dSYM's DWARF file) for a Native AOT build.

Run both programs for the same scene and steps. A sample's cycles are charged to the instruction it was taken at,
which on an out-of-order core is usually the oldest instruction not yet retired: a load that misses, or an
instruction waiting on one, collects the cycles of the stall. Compare the two builds' listings of the same function
side by side; the source's compiler may have inlined more into it.
"""
import collections
import os
import re
import subprocess
import sys
import xml.etree.ElementTree as ET


def record(binary, out, args):
    trace, xml = out + ".trace", out + ".xml"
    subprocess.run(["rm", "-rf", trace])
    subprocess.run(["xcrun", "xctrace", "record", "--template", "CPU Profiler", "--output", trace,
                    "--launch", "--", binary, *args], check=True, capture_output=True)
    with open(xml, "w") as f:
        subprocess.run(["xcrun", "xctrace", "export", "--input", trace, "--xpath",
                        '/trace-toc/run[@number="1"]/data/table[@schema="cpu-profile"]'], check=True, stdout=f)
    print(f"{xml}: {sum(1 for _ in ET.parse(xml).getroot().iter('row'))} samples")


def samples(path):
    """(cycles, frames) per sample; frames are (name, addr, binary name, binary load address) innermost first."""
    root = ET.parse(path).getroot()
    ids = {x.get("id"): x for x in root.iter() if x.get("id")}
    res = lambda e: ids.get(e.get("ref"), e) if e is not None and e.get("ref") else e
    out = []
    for row in root.iter("row"):
        w = res(row.find("cycle-weight"))
        bt = res(row.find("backtrace"))
        if w is None or bt is None:
            continue
        frames = []
        for f in bt.findall("frame"):
            f = res(f)
            b = f.find("binary")
            b = res(b) if b is not None else None
            frames.append((f.get("name"), int(f.get("addr"), 16), b.get("name") if b is not None else None,
                           int(b.get("load-addr"), 16) if b is not None else None))
        out.append((int(w.text), frames))
    return out


def top(xml, steps, n):
    by = collections.Counter()
    total = 0
    for w, frames in samples(xml):
        total += w
        by[frames[0][0] if frames else "?"] += w
    print(f"{total / steps / 1e6:.2f} Mcycles per step")
    for name, w in by.most_common(n):
        print(f"  {w / steps / 1e3:10.1f} kcycles  {(name or '?')[:110]}")


def where(xml, binary, pattern, steps, n):
    binary, _, symbols = binary.partition(":")
    symbols = symbols or binary
    name = os.path.basename(binary)
    pcs = collections.Counter()
    for w, frames in samples(xml):
        if frames and frames[0][2] == name:
            pcs[(frames[0][1] - frames[0][3] + 0x100000000) & ~3] += w  # the export gives the PC plus one
    starts = []
    for line in subprocess.run(["nm", "-n", symbols], capture_output=True, text=True).stdout.split("\n"):
        p = line.split()
        if len(p) >= 3:
            starts.append((int(p[0], 16), p[2]))
    starts.sort()
    ranked = []
    for i, (a, s) in enumerate(starts):
        if re.search(pattern, s) and "_lsda" not in s:
            end = next((b for b, _ in starts[i + 1:] if b > a), a + 0x10000)
            ranked.append((sum(v for k, v in pcs.items() if a <= k < end), a, end, s))
    if not ranked:
        sys.exit(f"no symbol matches {pattern}")
    ranked.sort(reverse=True)
    total, a, end, s = ranked[0]
    print(f"{s}: {total / steps / 1e3:.1f} kcycles per step, {end - a} bytes")
    dis = subprocess.run(["objdump", "-d", "--no-show-raw-insn", f"--start-address={a}", f"--stop-address={end}",
                          binary], capture_output=True, text=True).stdout.split("\n")
    rows = []
    for line in dis:
        m = re.match(r"\s*([0-9a-f]+):\s+(.*)", line)
        if m:
            pc = int(m.group(1), 16)
            rows.append((pc - a, m.group(2).split(";")[0].strip(), pcs.get(pc, 0) / steps / 1e3))
    for off, ins, k in rows:
        print(f"{k:9.1f}  {off:5x}  {ins[:72]}" if k else f"           {off:5x}  {ins[:72]}")
    print(f"\nhottest {n} instructions (kcycles per step, share of the function):")
    for off, ins, k in sorted(rows, key=lambda r: -r[2])[:n]:
        print(f"  {k:8.1f}  {100 * k * 1e3 * steps / max(1, total):5.1f}%  {off:5x}  {ins[:70]}")
    kinds = collections.Counter()
    for off, ins, k in rows:
        op = ins.split()[0] if ins else ""
        kind = ("load" if re.match(r"(ldr|ldp|ldur|ld1|ldap|ldar|ldx)", op) else
                "store" if re.match(r"(str|stp|stur|st1|stl)", op) else
                "branch" if re.match(r"(b\.|b$|bl|br|cb|tb|ret)", op) else
                "vector" if re.search(r"\.(4s|2s|16b|8b|2d|4h|8h)|\bv\d+\b|\bq\d+\b|\bs\d+\b", ins) else "other")
        kinds[kind] += k
    print("by kind (kcycles per step): " + ", ".join(f"{k} {v:.1f}" for k, v in kinds.most_common()))


def main():
    a = sys.argv
    if len(a) >= 4 and a[1] == "record":
        record(a[2], a[3], a[4:])
    elif len(a) >= 4 and a[1] == "top":
        top(a[2], int(a[3]), int(a[4]) if len(a) > 4 else 25)
    elif len(a) >= 6 and a[1] == "where":
        where(a[2], a[3], a[4], int(a[5]), int(a[6]) if len(a) > 6 else 25)
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main()
