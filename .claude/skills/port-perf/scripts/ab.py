#!/usr/bin/env python3
"""Like-for-like performance comparison of two builds of a port.

Subcommands:
  compare <base> <candidate>   Build both, run them interleaved with an A/A control, check every
                               scene's hash, and print medians against the base. Each side is a
                               directory or a git ref (checked out into a temporary worktree).
  build <name> <tree>          Build one tree into <output>/<name>.
  run <name>...                Run already built variants interleaved; the first is the base and is
                               run twice (as <name> and <name>~aa).
  hashes <name>...             Run every configured scene once per variant and check its hash.
  summary <csv>                Print medians and quartiles of a results file against its base.

On macOS each timed run is wrapped in /usr/bin/time -l, and the summary also reports the process's cycles and
instructions retired, with their own A/A gap: cycles resolve changes of a fraction of a percent that the rate cannot.

--scenes A,B and --passes 1:10,4:20 (before the subcommand) override timed_scenes and passes for one
run, to time the scenes a candidate targets.

Everything project specific is in the "perf" section of port/port.json:
  output        directory for builds and results, relative to the config file
  harness       the benchmark sources; compare warns when they differ between the two trees
  build         command that builds {tree} into {out}
  run           command that runs {out} for {scene} at {threads} threads for {steps} steps
  env           environment for runs; {source} is the configured source root
  result        regex with named groups rate and hash, matched against the run output
  timed_scenes  scenes in the timed loop
  passes        [[threads, rounds], ...]
  steps         steps per timed run
  scenes        {scene: expected hash} for the hash check (run at the last pass's thread count)
  busy_percent  a process above this CPU share before or after the run is reported

A run is valid only when the two trees differ in the change under test (port-perf, "A comparison is
valid only when"). This script makes the rest of that list mechanical; the diff is yours to check.
"""
import argparse
import csv
import json
import os
import re
import shutil
import statistics
import subprocess
import sys


def load(config):
    with open(config) as f:
        cfg = json.load(f)
    base = os.path.dirname(os.path.abspath(config))
    perf = cfg["perf"]
    perf["_out"] = os.path.normpath(os.path.join(base, perf["output"]))
    perf["_source"] = os.path.normpath(os.path.join(base, cfg["source"]["root"]))
    perf["_repo"] = subprocess.run(["git", "rev-parse", "--show-toplevel"], cwd=base, capture_output=True,
                                   text=True, check=True).stdout.strip()
    return perf


def fill(args, **values):
    return [a.format(**values) for a in args]


def env_of(perf):
    env = dict(os.environ)
    env.update({k: v.format(source=perf["_source"]) for k, v in perf.get("env", {}).items()})
    return env


def busy(perf, when):
    out = subprocess.run(["ps", "-Ao", "pcpu=,comm="], capture_output=True, text=True).stdout
    limit = perf.get("busy_percent", 20)
    hot = []
    for line in out.splitlines():
        parts = line.strip().split(None, 1)
        if len(parts) == 2:
            try:
                if float(parts[0]) >= limit:
                    hot.append(f"{float(parts[0]):.0f}% {os.path.basename(parts[1])[:60]}")
            except ValueError:
                pass
    if hot:
        print(f"background load {when}: " + "; ".join(hot))
    return hot


def resolve_tree(perf, side):
    """A directory is used as it is; anything else is a git ref checked out into a worktree."""
    if os.path.isdir(side):
        return os.path.abspath(side), None
    sha = subprocess.run(["git", "rev-parse", "--short", side], cwd=perf["_repo"], capture_output=True,
                         text=True, check=True).stdout.strip()
    path = os.path.join(perf["_out"], "trees", sha)
    if not os.path.isdir(path):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        subprocess.run(["git", "worktree", "add", "--detach", path, sha], cwd=perf["_repo"], check=True,
                       capture_output=True)
    return path, path


def build(perf, name, tree):
    out = os.path.join(perf["_out"], name)
    cmd = fill(perf["build"], tree=tree, out=out)
    print(f"building {name} from {tree}")
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        sys.exit(f"build of {name} failed:\n{r.stdout[-3000:]}\n{r.stderr[-2000:]}")
    return out


COUNTERS = os.path.exists("/usr/bin/time") and sys.platform == "darwin"


def run_once(perf, name, scene, threads, steps, counters=False):
    """Rate and hash; with counters, also the process's cycles and instructions retired (macOS /usr/bin/time -l), as
    (rate, hash, cycles, instructions). Cycles are the process's own: far less affected by other load and clock changes
    than the rate, and instructions are close to deterministic."""
    out = os.path.join(perf["_out"], name.split("~")[0])
    cmd = fill(perf["run"], out=out, scene=scene, threads=threads, steps=steps)
    if counters:
        cmd = ["/usr/bin/time", "-l", *cmd]
    r = subprocess.run(cmd, capture_output=True, text=True, env=env_of(perf))
    m = None
    for m in re.finditer(perf["result"], r.stdout, re.M):
        pass
    if not m:
        sys.exit(f"{name} {scene}: no result line\n{r.stdout[-1500:]}\n{r.stderr[-1500:]}")
    if not counters:
        return float(m.group("rate")), m.group("hash")
    cyc = re.search(r"(\d+)\s+cycles elapsed", r.stderr)
    ins = re.search(r"(\d+)\s+instructions retired", r.stderr)
    return float(m.group("rate")), m.group("hash"), int(cyc.group(1)) if cyc else 0, int(ins.group(1)) if ins else 0


def run(perf, names, csv_path):
    variants = [names[0], *names[1:], names[0] + "~aa"]
    expected = perf.get("scenes", {})
    with open(csv_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["variant", "scene", "threads", "round", "rate", "hash", "cycles", "instructions"])
        for threads, rounds in perf["passes"]:
            for r in range(1, rounds + 1):
                for scene in perf["timed_scenes"]:
                    for v in variants:
                        rate, h, cyc, ins = run_once(perf, v, scene, threads, perf["steps"], counters=COUNTERS)
                        if scene in expected and h != expected[scene]:
                            print(f"HASH MISMATCH {v} {scene} t{threads}: {h}, expected {expected[scene]}")
                        w.writerow([v, scene, threads, r, rate, h, cyc, ins])
                        f.flush()
            print(f"pass at {threads} threads done")
    return csv_path


def hashes(perf, names):
    threads = perf["passes"][-1][0]
    bad = 0
    for scene, want in perf.get("scenes", {}).items():
        got = {n: run_once(perf, n, scene, threads, perf.get("hash_steps", perf["steps"]))[1] for n in names}
        ok = all(h == want for h in got.values())
        bad += not ok
        print(f"{'ok ' if ok else 'BAD'} {scene:20} " + " ".join(f"{n}={h}" for n, h in got.items()))
    return bad


def summary(csv_path):
    rows = list(csv.DictReader(open(csv_path)))
    base = rows[0]["variant"]
    metrics = [("rate", "steps/s, higher is faster", 1)]
    if rows and rows[0].get("cycles") not in (None, "", "0"):
        metrics += [("cycles", "process cycles (1e9), lower is faster", -1), ("instructions", "instructions retired (1e9)", -1)]
    for key, label, sign in metrics:
        data = {}
        for r in rows:
            x = float(r[key]) if key == "rate" else float(r[key]) / 1e9
            data.setdefault((r["scene"], int(r["threads"])), {}).setdefault(r["variant"], []).append(x)
        print(f"\n{label}")
        print(f"{'scene':16}{'thr':>4}  {'variant':16}{'median':>9}  {'quartiles':>17}  vs {base} (+ is faster)")
        for (scene, threads), by in data.items():
            b = statistics.median(by[base])
            for v, xs in by.items():
                m = statistics.median(xs)
                q = statistics.quantiles(xs, n=4) if len(xs) > 1 else [m, m, m]
                gain = (m / b - 1) if sign > 0 else (b / m - 1)
                print(f"{scene:16}{threads:>4}  {v:16}{m:9.3f}  {q[0]:8.3f}-{q[2]:8.3f}  {100 * gain:+6.1f}%")
        aa = [abs(statistics.median(by[base + "~aa"]) / statistics.median(by[base]) - 1) for by in data.values()
              if base + "~aa" in by]
        if aa:
            print(f"A/A control ({key}): largest gap {100 * max(aa):.2f}%; a difference smaller than that is not a result")


def harness_diff(perf, a, b):
    h = perf.get("harness")
    if not h:
        return
    r = subprocess.run(["diff", "-rq", "-x", "bin", "-x", "obj", os.path.join(a, h), os.path.join(b, h)],
                       capture_output=True, text=True)
    if r.stdout.strip():
        print("WARNING: the benchmark harness differs between the trees; check the edits are outside the timed loop:")
        print(r.stdout.strip())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default="port/port.json")
    ap.add_argument("--scenes", help="comma-separated scenes to time instead of timed_scenes")
    ap.add_argument("--passes", help="threads:rounds,... instead of passes, as 1:10,4:20")
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("compare")
    c.add_argument("base")
    c.add_argument("candidate")
    c.add_argument("--keep-trees", action="store_true", help="keep worktrees made for git refs")
    c.add_argument("--quick", action="store_true", help="two rounds per pass: checks the setup, not a result")
    b = sub.add_parser("build")
    b.add_argument("name")
    b.add_argument("tree")
    r = sub.add_parser("run")
    r.add_argument("names", nargs="+")
    r.add_argument("--csv")
    h = sub.add_parser("hashes")
    h.add_argument("names", nargs="+")
    s = sub.add_parser("summary")
    s.add_argument("csv")
    args = ap.parse_args()
    perf = load(args.config)
    os.makedirs(perf["_out"], exist_ok=True)
    if args.scenes:
        perf["timed_scenes"] = args.scenes.split(",")
    if args.passes:
        perf["passes"] = [[int(t), int(r)] for t, r in (p.split(":") for p in args.passes.split(","))]
    if getattr(args, "quick", False):
        perf["passes"] = [[t, 2] for t, _ in perf["passes"]]

    if args.cmd == "build":
        build(perf, args.name, os.path.abspath(args.tree))
    elif args.cmd == "run":
        busy(perf, "before")
        summary(run(perf, args.names, args.csv or os.path.join(perf["_out"], "results.csv")))
        busy(perf, "after")
    elif args.cmd == "hashes":
        sys.exit(1 if hashes(perf, args.names) else 0)
    elif args.cmd == "summary":
        summary(args.csv)
    elif args.cmd == "compare":
        made = []
        try:
            (a, ma), (b2, mb) = resolve_tree(perf, args.base), resolve_tree(perf, args.candidate)
            made = [m for m in (ma, mb) if m]
            harness_diff(perf, a, b2)
            build(perf, "base", a)
            build(perf, "candidate", b2)
            busy(perf, "before")
            path = run(perf, ["base", "candidate"], os.path.join(perf["_out"], "compare.csv"))
            busy(perf, "after")
            summary(path)
            bad = hashes(perf, ["base", "candidate"])
            print("hashes: all match" if not bad else f"hashes: {bad} scenes differ")
            print(f"results: {path}")
        finally:
            if not args.keep_trees:
                for m in made:
                    subprocess.run(["git", "worktree", "remove", "--force", m], cwd=perf["_repo"], capture_output=True)


if __name__ == "__main__":
    main()
