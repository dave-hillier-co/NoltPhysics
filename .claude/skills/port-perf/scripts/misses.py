#!/usr/bin/env python3
"""Cache-miss profiling of a port against its source, with Apple's CPU counters.

Subcommands:
  record <binary> <out> [args...]   Run <binary> [args...] under the L1D Miss Sampling template and export its
                                    samples to <out>.xml (the trace is kept as <out>.trace).
  compare <port.xml> <source.xml> <steps> [event...]
                                    Print misses per step by event (l1d_load_miss, l1d_store_miss, l1d_tlb_miss),
                                    then, for each event given (default l1d_load_miss), the functions with the most
                                    misses in the port beside the same functions in the source.
  where <trace.xml> <binary>[:<symbols>] <symbol regex> <event> [steps] [--callers]
                                    Print the disassembly of the matching function with the most misses of <event>,
                                    each instruction with its misses per step, then a summary by base register (the
                                    register in the [xN, ...] operand of loads and stores). <symbols> is a separate
                                    file to read symbols from (a .dSYM's DWARF file) when <binary> is stripped.
                                    --callers also attributes misses sampled inside library code (memset, memmove)
                                    to the first frame in <binary> that called them (needs samples with
                                    call stacks deeper than the leaf).

The template (port/tools/instruments/L1D Miss Sampling.tracetemplate) is Apple's CPU Counters template with its
counting mode set to l1d_miss_sampling: a sample, with its call stack, every 10000 L1D load misses, store misses
and TLB misses. Misses per function are its samples times 10000, attributed to the innermost frame, so a
function the source inlines appears under its caller there. Run both programs for the same scene and steps.
"""
import collections
import os
import re
import subprocess
import sys
import xml.etree.ElementTree as ET

PERIOD = 10000
TEMPLATE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "..",
                        "port", "tools", "instruments", "L1D Miss Sampling.tracetemplate")


def record(binary, out, args):
    trace, xml = out + ".trace", out + ".xml"
    subprocess.run(["rm", "-rf", trace])
    subprocess.run(["xcrun", "xctrace", "record", "--template", os.path.normpath(TEMPLATE), "--output", trace,
                    "--launch", "--", binary, *args], check=True, capture_output=True)
    with open(xml, "w") as f:
        subprocess.run(["xcrun", "xctrace", "export", "--input", trace, "--xpath",
                        '/trace-toc/run[@number="1"]/data/table[@schema="SamplingModeSamples"]'],
                       check=True, stdout=f)
    print(f"{xml}: {sum(1 for _ in ET.parse(xml).getroot().iter('row'))} samples")


def norm(name):
    s = name or ""
    prev = None
    while prev != s:  # template arguments innermost first, so parentheses inside them do not end the name
        prev = s
        s = re.sub(r"<[^<>]*>", "", s)
    s = re.sub(r"\(.*$", "", s)
    s = re.sub(r"^(?:[A-Za-z_][\w:]*\s+)+(?=[A-Za-z_][\w:]*::)", "", s)  # a C++ return type
    s = s.replace("JPH::", "").replace("Nolt_Nolt_", "").replace("S_P_CoreLib_", "CoreLib_")
    s = re.sub(r"_[0-9a-f]{8,}$", "", s)
    if "::" not in s:
        s = s.replace("__", "::")
    return s


def load(path):
    root = ET.parse(path).getroot()
    ids = {x.get("id"): x for x in root.iter() if x.get("id")}
    resolve = lambda e: ids.get(e.get("ref"), e) if e is not None and e.get("ref") else e
    events, functions = collections.Counter(), collections.Counter()
    for row in root.iter("row"):
        cells = list(row)
        event = resolve(cells[1]).get("fmt") if len(cells) > 1 else "?"
        backtrace = resolve(row.find("backtrace"))
        frames = [resolve(f) for f in backtrace.findall("frame")] if backtrace is not None else []
        top = norm(frames[0].get("name") or frames[0].get("addr")) if frames else "?"
        events[event] += 1
        functions[(event, top)] += 1
    return events, functions


def compare(port_xml, source_xml, steps, events):
    (pe, pf), (se, sf) = load(port_xml), load(source_xml)
    per = lambda n: n * PERIOD / steps
    print(f"misses per step ({PERIOD} per sample, {steps} steps)")
    for e in sorted(set(pe) | set(se)):
        print(f"  {e:16} port {per(pe[e]):11.0f}   source {per(se[e]):11.0f}   ratio {pe[e] / max(1, se[e]):.2f}")
    for e in events:
        print(f"top functions by {e}, per step:")
        source = {k[1]: v for k, v in sf.items() if k[0] == e}
        for name, n in sorted(((k[1], v) for k, v in pf.items() if k[0] == e), key=lambda kv: -kv[1])[:12]:
            print(f"  port {per(n):10.0f}   source {per(source.get(name, 0)):10.0f}   {name[:90]}")


def sample_pcs(path, event, binary_name, callers):
    """Counter of file addresses of the innermost frame in <binary_name> (or, with callers, of the first frame in it)
    for each sample of <event>, and of the library function names that were skipped to reach it."""
    root = ET.parse(path).getroot()
    ids = {x.get("id"): x for x in root.iter() if x.get("id")}
    resolve = lambda e: ids.get(e.get("ref"), e) if e is not None and e.get("ref") else e
    pcs, via, base = collections.Counter(), collections.Counter(), None
    for row in root.iter("row"):
        cells = list(row)
        if len(cells) < 2 or resolve(cells[1]).get("fmt") != event:
            continue
        backtrace = resolve(row.find("backtrace"))
        if backtrace is None:
            continue
        frames = [resolve(f) for f in backtrace.findall("frame")]
        for depth, frame in enumerate(frames if callers else frames[:1]):
            b = frame.find("binary")
            b = resolve(b) if b is not None else None
            if b is None or b.get("name") != binary_name:
                continue
            base = int(b.get("load-addr"), 16)
            pcs[int(frame.get("addr"), 16) - base + 0x100000000] += 1
            if depth:
                via[(int(frame.get("addr"), 16) - base + 0x100000000, frames[0].get("name") or "?")] += 1
            break
    return pcs, via


def where(xml, binary, pattern, event, steps, callers):
    binary, _, symbols = binary.partition(":")
    symbols = symbols or binary
    pcs, via = sample_pcs(xml, event, os.path.basename(binary), callers)
    starts = []
    for line in subprocess.run(["nm", "-n", symbols], capture_output=True, text=True).stdout.split("\n"):
        p = line.split()
        if len(p) >= 3:
            starts.append((int(p[0], 16), p[2]))
    starts.sort()
    per = lambda n: n * PERIOD / steps
    ranked = []
    for i, (a, n) in enumerate(starts):
        if re.search(pattern, n) and "_lsda" not in n:
            end = next((b for b, _ in starts[i + 1:] if b > a), a + 0x10000)
            ranked.append((sum(v for k, v in pcs.items() if a <= k < end), a, end, n))
    if not ranked:
        sys.exit(f"no symbol matches {pattern}")
    ranked.sort(reverse=True)
    for total, a, end, n in ranked[:5]:
        print(f"{per(total):8.0f} {event} per step  {n[:100]}")
    total, a, end, n = ranked[0]
    print(f"\n{n}: {per(total):.0f} {event} per step, {end - a} bytes")
    dis = subprocess.run(["objdump", "-d", "--no-show-raw-insn", f"--start-address={a}", f"--stop-address={end}",
                          binary], capture_output=True, text=True).stdout.split("\n")
    by_register = collections.Counter()
    for line in dis:
        m = re.match(r"\s*([0-9a-f]+):\s+(.*)", line)
        if not m:
            continue
        pc, text = int(m.group(1), 16), m.group(2)
        c = pcs.get(pc, 0)
        if c:
            r = re.search(r"\[(\w+)", text)
            by_register[r.group(1) if r else "(no memory operand)"] += c
        print(f"{per(c):8.0f}  {pc - a:5x}  {text[:70]}" if c else f"{'':8}  {pc - a:5x}  {text[:70]}")
    print("\nmisses per step by base register (sampling can skid by an instruction, so a miss may be one line late):")
    for r, c in by_register.most_common():
        print(f"  {r:22} {per(c):8.0f}  {c / max(1, total):5.1%}")
    if callers:
        library = collections.Counter()
        for (pc, name), c in via.items():
            if a <= pc < end:
                library[name] += c
        print("\nmisses inside library code reached from this function, per step:")
        if not via:
            print("  none: this trace's samples carry only the leaf frame, so library misses have no caller")
        for name, c in library.most_common(10):
            print(f"  {per(c):8.0f}  {name[:90]}")


def main():
    if len(sys.argv) >= 6 and sys.argv[1] == "where":
        args = [x for x in sys.argv[2:] if x != "--callers"]
        where(args[0], args[1], args[2], args[3], int(args[4]) if len(args) > 4 else 500, "--callers" in sys.argv)
    elif len(sys.argv) >= 3 and sys.argv[1] == "record":
        record(os.path.abspath(sys.argv[2]), sys.argv[3], sys.argv[4:])
    elif len(sys.argv) >= 5 and sys.argv[1] == "compare":
        compare(sys.argv[2], sys.argv[3], int(sys.argv[4]), sys.argv[5:] or ["l1d_load_miss"])
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main()
