#!/usr/bin/env python3
"""Publish both benchmarks as Native AOT and run them interleaved (A B A B ...) on each scene.

    python3 samples/WrapperBenchmark/run.py [--rounds 5] [--steps 500] [--scenes pyramid,pyramid-listener,raycasts]
                                            [--rays 1000] [--skip-publish] [--no-wait]
                                            [--native <path to libjoltc.dylib>]

Side A is Nolt (the port), side B is JoltPhysicsSharp (the wrapper). Before every run the script waits until the machine is
quiet: no process above 60% CPU and a total below 160%, polled every 30 s. Prints the median steps/s per side and scene, the
ratio A/B (above 1 means the port steps faster), the spread, and the callback counts of the last run of each side.
"""
import argparse
import os
import re
import shutil
import statistics
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "artifacts")
RID = "osx-arm64"
SIDES = [
    ("nolt", "Nolt.WrapperBench", ["-p:JoltAsserts=false"]),
    ("joltsharp", "JoltSharp.WrapperBench", []),
]
MAX_PROCESS_CPU = 60.0
MAX_TOTAL_CPU = 160.0
POLL_SECONDS = 30


def publish(project, extra):
    out = os.path.join(OUT, project)
    cmd = ["dotnet", "publish", os.path.join(HERE, project), "-c", "Release", "-r", RID,
           "-p:PublishAot=true", "-p:IlcInstructionSet=native", *extra,
           "-o", out, "--artifacts-path", out + "-obj", "--nologo", "-v", "q"]
    print("publish:", " ".join(cmd), flush=True)
    subprocess.run(cmd, check=True)
    return os.path.join(out, project)


def machine_load():
    text = subprocess.run(["ps", "-Ao", "pcpu=,comm="], capture_output=True, text=True, check=True).stdout
    loads = []
    for line in text.splitlines():
        parts = line.strip().split(None, 1)
        if len(parts) == 2:
            try:
                loads.append((float(parts[0]), parts[1]))
            except ValueError:
                pass
    loads.sort(reverse=True)
    return sum(l for l, _ in loads), loads[0] if loads else (0.0, "")


def wait_quiet():
    while True:
        total, top = machine_load()
        if top[0] <= MAX_PROCESS_CPU and total < MAX_TOTAL_CPU:
            return
        print(f"  waiting: busiest {top[1]} at {top[0]:.0f}%, total {total:.0f}%", flush=True)
        time.sleep(POLL_SECONDS)


def run_once(exe, scene, steps, rays, wait):
    if wait:
        wait_quiet()
    result = subprocess.run([exe, f"--scene={scene}", f"--steps={steps}", f"--rays={rays}"], capture_output=True, text=True, check=True)
    rate = float(re.search(r"steps_per_s=([0-9.]+)", result.stdout).group(1))
    return rate, result.stdout.strip().splitlines()[1:]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--rounds", type=int, default=5)
    parser.add_argument("--steps", type=int, default=500)
    parser.add_argument("--rays", type=int, default=1000)
    parser.add_argument("--scenes", default="pyramid,pyramid-listener,raycasts")
    parser.add_argument("--native", help="add a third side, joltsharp-det: the wrapper run with this libjoltc.dylib (for example the "
                        "cross platform deterministic build of build_joltc.sh) instead of the packaged one, which stays the joltsharp side")
    parser.add_argument("--skip-publish", action="store_true")
    parser.add_argument("--no-wait", action="store_true")
    args = parser.parse_args()

    sides = list(SIDES)
    exes = {}
    for name, project, extra in SIDES:
        exes[name] = os.path.join(OUT, project, project) if args.skip_publish else publish(project, extra)
    if args.native:
        # A copy of the published wrapper directory with the chosen native library next to the executable (the program looks there first)
        det_dir = os.path.join(OUT, "JoltSharp.WrapperBench-det")
        if not args.skip_publish:
            shutil.rmtree(det_dir, ignore_errors=True)
            shutil.copytree(os.path.join(OUT, "JoltSharp.WrapperBench"), det_dir)
            shutil.copyfile(args.native, os.path.join(det_dir, "libjoltc.dylib"))
        sides.append(("joltsharp-det", "JoltSharp.WrapperBench", []))
        exes["joltsharp-det"] = os.path.join(det_dir, "JoltSharp.WrapperBench")

    summary = []
    for scene in args.scenes.split(","):
        print(f"\nscene {scene}", flush=True)
        rates = {name: [] for name, _, _ in sides}
        details = {}
        for round_number in range(1, args.rounds + 1):
            line = []
            for name, _, _ in sides:
                rate, details[name] = run_once(exes[name], scene, args.steps, args.rays, not args.no_wait)
                rates[name].append(rate)
                line.append(f"{name} {rate:8.2f}")
            print(f"  round {round_number}: " + "   ".join(line), flush=True)
        summary.append((scene, rates, details))

    print("\nsteps/s, median of %d interleaved runs, %d steps, one thread, Native AOT %s" % (args.rounds, args.steps, RID))
    print(f"{'scene':<18}{'side':<15}{'median':>10}{'nolt/side':>11}   spread (min-max)")
    for scene, rates, _ in summary:
        a = statistics.median(rates["nolt"])
        for name, _, _ in sides:
            m = statistics.median(rates[name])
            print(f"{scene:<18}{name:<15}{m:>10.2f}{a / m:>11.3f}   {min(rates[name]):.1f}-{max(rates[name]):.1f}")

    print("\nwork done (last run of each side)")
    for scene, _, details in summary:
        for name, _, _ in sides:
            print(f"{scene:<18}{name:<15}" + " | ".join(details[name]))


if __name__ == "__main__":
    sys.exit(main())
