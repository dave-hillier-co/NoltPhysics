#!/usr/bin/env python3
"""Run sequential profile/backend/concurrency comparisons and reject changed state hashes."""

import argparse
import json
from pathlib import Path
import statistics
import subprocess
import sys


def positive(value):
    result = int(value)
    if result < 1:
        raise argparse.ArgumentTypeError("must be positive")
    return result


def nonnegative(value):
    result = int(value)
    if result < 0:
        raise argparse.ArgumentTypeError("must be nonnegative")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", action="append", help="repeat for multiple scenes; default HighSpeed and Pyramid")
    parser.add_argument("--threads", type=positive, nargs="+", default=[1, 4], help="total concurrency including caller")
    parser.add_argument("--iterations", type=positive, default=200)
    parser.add_argument("--warmup", type=nonnegative, default=30)
    parser.add_argument("--repeat", type=positive, default=3)
    parser.add_argument("--quality", choices=["Discrete", "LinearCast"], default="Discrete")
    parser.add_argument("--competing-work", type=nonnegative, default=0)
    parser.add_argument("--timeout", type=positive, default=600, help="seconds per process")
    parser.add_argument("--skip-build", action="store_true")
    parser.add_argument("--output", type=Path, required=True, help="new directory for result JSONL, logs and commands")
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[2]
    sample = root / "samples" / "PerformanceTest"
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    commands = []

    def run(command, log):
        commands.append(command)
        (output / "commands.json").write_text(json.dumps(commands, indent=2) + "\n")
        print("Running:", " ".join(command), flush=True)
        with log.open("w") as stream:
            subprocess.run(command, cwd=root, stdout=stream, stderr=subprocess.STDOUT,
                           check=True, timeout=args.timeout)

    profiles = [("Ported", "ported"), ("Ported", "managed"), ("Ported", "dotnet"),
                ("Managed", "managed"), ("Managed", "dotnet")]
    try:
        if not args.skip_build:
            for profile in ("Ported", "Managed"):
                run(["dotnet", "build", str(sample / "PerformanceTest.csproj"), "-c", "Release",
                     f"-p:NoltJobBackend={profile}", "--nologo"], output / f"build-{profile}.log")
        results = []
        expected_hashes = {}
        for scene in args.scene or ["HighSpeed", "Pyramid"]:
            for threads in args.threads:
                for profile, backend in profiles:
                    tag = f"{scene}-{args.quality}-{profile}-{backend}-t{threads}"
                    result_path = output / f"{tag}.jsonl"
                    command = ["dotnet", str(sample / "bin" / profile / "Release" / "net10.0" / "PerformanceTest.dll"),
                               f"-s={scene}", f"-q={args.quality}", f"-backend={backend}", f"-t={threads}",
                               f"-i={args.iterations}", f"-warmup={args.warmup}", f"-repeat={args.repeat}",
                               f"-competing_work={args.competing_work}", "-no_sleep", f"-json={result_path}"]
                    if scene in expected_hashes:
                        command.append(f"-validate_hash={expected_hashes[scene]}")
                    run(command, output / f"{tag}.log")
                    samples = [json.loads(line) for line in result_path.read_text().splitlines()]
                    if len(samples) != args.repeat:
                        raise ValueError(f"{tag}: expected {args.repeat} samples, got {len(samples)}")
                    for record in samples:
                        expected_hash = expected_hashes.setdefault(scene, record["hash"])
                        if record["hash"] != expected_hash:
                            raise ValueError(f"{tag}: hash changed: {record['hash']} != {expected_hash}")
                    results.append({"scene": scene, "profile": profile, "backend": backend,
                                    "concurrency": threads, "hash": samples[0]["hash"],
                                    "medianStepsPerSecond": statistics.median(s["stepsPerSecond"] for s in samples),
                                    "medianAllocatedBytesPerStep": statistics.median(s["allocatedBytesPerStep"] for s in samples),
                                    "medianP99FrameMilliseconds": statistics.median(s["p99FrameMilliseconds"] for s in samples)})
                    print(json.dumps(results[-1], sort_keys=True), flush=True)
        (output / "summary.json").write_text(json.dumps(results, indent=2) + "\n")
    except (subprocess.SubprocessError, OSError, ValueError) as error:
        print(f"Comparison failed: {error}. See logs in {output}", file=sys.stderr)
        return 1
    print(f"All {len(results)} comparisons matched their scene's baseline hash. Results: {output}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
