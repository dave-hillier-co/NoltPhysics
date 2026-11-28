#!/usr/bin/env python3
"""Cache-miss profiling of a port against its source, with Apple's CPU counters.

Subcommands:
  record <binary> <out> [args...]   Run <binary> [args...] under the L1D Miss Sampling template and export its
                                    samples to <out>.xml (the trace is kept as <out>.trace).
  compare <port.xml> <source.xml> <steps> [event...]
                                    Print misses per step by event (l1d_load_miss, l1d_store_miss, l1d_tlb_miss),
                                    then, for each event given (default l1d_load_miss), the functions with the most
                                    misses in the port beside the same functions in the source.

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


def main():
    if len(sys.argv) >= 3 and sys.argv[1] == "record":
        record(os.path.abspath(sys.argv[2]), sys.argv[3], sys.argv[4:])
    elif len(sys.argv) >= 5 and sys.argv[1] == "compare":
        compare(sys.argv[2], sys.argv[3], int(sys.argv[4]), sys.argv[5:] or ["l1d_load_miss"])
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main()
