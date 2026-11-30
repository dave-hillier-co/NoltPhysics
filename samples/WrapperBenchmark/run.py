#!/usr/bin/env python3
"""Publish both benchmarks as Native AOT and run them interleaved (A B A B ...) on each scene.

    python3 samples/WrapperBenchmark/run.py [--rounds 5] [--steps 500] [--scenes pyramid,pyramid-listener,raycasts]
                                            [--rays 1000] [--skip-publish] [--no-wait]

Side A is Nolt (the port), side B is JoltPhysicsSharp (the wrapper). Before every run the script waits until the machine is
quiet: no process above 60% CPU and a total below 160%, polled every 30 s. Prints the median steps/s per side and scene, the
ratio A/B (above 1 means the port steps faster), the spread, and the callback counts of the last run of each side.
"""
import argparse
import os
import re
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
    parser.add_argument("--skip-publish", action="store_true")
    parser.add_argument("--no-wait", action="store_true")
    args = parser.parse_args()

    exes = {}
    for name, project, extra in SIDES:
        exes[name] = os.path.join(OUT, project, project) if args.skip_publish else publish(project, extra)

    summary = []
    for scene in args.scenes.split(","):
        print(f"\nscene {scene}", flush=True)
        rates = {name: [] for name, _, _ in SIDES}
        details = {}
        for round_number in range(1, args.rounds + 1):
            line = []
            for name, _, _ in SIDES:
                rate, details[name] = run_once(exes[name], scene, args.steps, args.rays, not args.no_wait)
                rates[name].append(rate)
                line.append(f"{name} {rate:8.2f}")
            print(f"  round {round_number}: " + "   ".join(line), flush=True)
        summary.append((scene, rates, details))

    print("\nsteps/s, median of %d interleaved runs, %d steps, one thread, Native AOT %s" % (args.rounds, args.steps, RID))
    print(f"{'scene':<18}{'nolt':>10}{'joltsharp':>12}{'nolt/joltsharp':>16}   spread nolt / joltsharp (min-max)")
    for scene, rates, _ in summary:
        a = statistics.median(rates["nolt"])
        b = statistics.median(rates["joltsharp"])
        print(f"{scene:<18}{a:>10.2f}{b:>12.2f}{a / b:>16.3f}   {min(rates['nolt']):.1f}-{max(rates['nolt']):.1f} / {min(rates['joltsharp']):.1f}-{max(rates['joltsharp']):.1f}")

    print("\nwork done (last run of each side)")
    for scene, _, details in summary:
        for name, _, _ in SIDES:
            print(f"{scene:<18}{name:<11}" + " | ".join(details[name]))


if __name__ == "__main__":
    sys.exit(main())
