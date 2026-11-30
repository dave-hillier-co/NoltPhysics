# Measuring and improving the port's performance

How the port is compared with the C++ library, how an optimisation is judged, and where the
results are recorded. Decisions still to re-examine are in [perf-revisit.md](perf-revisit.md);
the rules each optimisation turned into are in [conventions.md](conventions.md), sections 10a
("Cost") and 11 ("Keeping the whole-vector idiom").

## Principles

- **Native AOT is the target.** The library is for games, so the figure that counts is a Native
  AOT build. Profile and iterate under the JIT if it is quicker, but every kept change and every
  comparison with C++ is validated on AOT.
- **Results must not change by accident.** The final-state hash of each scene is a check of the
  port against its own previous build: a change that is not meant to alter the simulation keeps
  every hash identical. So no reordering of floating-point operations, no fused multiply-add, no
  `Math.Min`/`Max` in place of the source's comparisons, unless that is the point of the change.
  Departing from the C++ results is allowed when it is deliberate (for example to simplify the
  code): record the departure in [known-differences.md](known-differences.md) and update the
  expected hashes below in the same commit.
- **Small gains count.** The remaining gap is spread over many functions, so a 1% improvement is
  worth keeping. Use a measurement that can resolve 1% rather than a high threshold.
- **Prefer rules to one-off tuning.** A change that is an instance of a general rule goes into the
  conventions, so that the translator produces it, and a fix to a shared helper or generator is
  better than a fix at call sites.
- **Allocation is judged separately from time.** Removing an allocation outright is always good.
  Pooling and per-thread reuse trade garbage for retained memory; decide those with a long-running
  measurement of the collector, not with step time (see perf-revisit.md).

## The benchmark

`samples/PerformanceTest` is a port of Jolt's PerformanceTest and prints
`<quality>, <threads>, <steps per second>, <hash>` for each run. Useful arguments:
`-s=<Scene> -t=<threads> -q=Discrete -i=<steps>`. Scenes that load assets need
`JOLT_ASSETS=<path to JoltPhysics>/Assets`.

Expected hashes of the port, `-q=Discrete`, any thread count. These are the port's own
reference values; where one differs from the C++ value, known-differences.md says why.

| Scene | Hash |
|---|---|
| Pyramid | `0x74c279c4288ddcb5` |
| ConvexVsMesh | `0x32de4f392e83621a` |
| HighSpeed | `0xaddc231070175f9d` |
| CharacterVirtual | `0xdecf506b4c0601f8` |
| ConvexHullPile | `0xd587300c9e18dd7f` |
| Ragdoll | `0xe9da60f6cf255de7` |
| RagdollSinglePile | `0x55f3ae4dfed82137` |
| ConvexVsMesh, 100 steps (`-i=100`) | `0x7511f9609267551e` |
| Pyramid, 100 steps (`-i=100`) | `0x6401ef0fc0865e57` |

The C++ output for the scenes it could run is in `port/reference/PerformanceTest.txt`. The two
Ragdoll hashes and the CharacterVirtual hash equal the C++ hashes. The C++ PerformanceTest finds its assets by walking up from
the binary to a directory with an `Assets` folder, and otherwise uses `Assets` under the working
directory, so run the reference build from the JoltPhysics checkout; from elsewhere it prints
"Unable to load ragdoll" and no result line. CharacterVirtual matches since the port translates
Jolt's own hash table (its iteration order reaches the contact removal callbacks); see
[known-differences.md](known-differences.md).

Pyramid and ConvexVsMesh at one thread, 500 steps, are the standard pair: each takes a few
seconds and between them they cover the solver, the contact cache, convex and mesh collision.

**Never run MaxBodies routinely, and run only one heavy program at a time.** LargeMesh peaks at
about 43 GB of memory footprint in the port (`/usr/bin/time -l`, "peak memory footprint") and
takes 10 to 15 minutes, nearly all of it building meshes. Compare memory by peak footprint, not
maximum resident set size: the resident peak of the same build varied from 29 to 34 GB between
runs, depending on how much macOS compressed, and is too noisy to tell builds apart. Running several heavy scenes
at once has crashed the machine. Keep thread counts at 4 or below while measuring.

## Builds

Asserts are on by default, including in Release; always measure with them off. The debug renderer
is off by default (`-p:JoltDebugRenderer=true` turns it on), as in the C++ reference build, so the
two compare like for like; timings taken with it on are not comparable with the C++ figures.

- **Native AOT:** `OptimizationPreference=Speed` is set in `Directory.Build.props`. It is an application
  setting, read when the program is published, so a program using the library must set it as well. It
  measured 5 to 7% on one thread and 2 to 3% on four, at the same binary size, because more of the
  math helpers are inlined into large callers.
  Build:
  `dotnet publish samples/PerformanceTest -c Release -r osx-arm64 -p:JoltAsserts=false -p:PublishAot=true -p:IlcInstructionSet=native -o <dir> --artifacts-path <dir>-obj`,
  then run `<dir>/PerformanceTest`. A separate output and artifacts directory per build lets two
  builds be compared side by side.
- **JIT:** from `samples/PerformanceTest`, `dotnet build -c Release -p:JoltAsserts=false`, then
  `DOTNET_TC_QuickJit=0 dotnet bin/Release/net10.0/PerformanceTest.dll ...`. Without
  `DOTNET_TC_QuickJit=0` the runs are too short for tiered compilation to finish: the runtime's
  call-counting delay keeps hot code in unoptimised first-tier code, which costs about 30% on one
  thread and more than half on four. Do not put this setting in the project; it is an
  environment variable for measurement only.
- **C++ reference:** build JoltPhysics' `Build/` CMake project into `port/generated/cpp-ref-fast`
  with `CMAKE_BUILD_TYPE=Release`, `CROSS_PLATFORM_DETERMINISTIC=ON`,
  `INTERPROCEDURAL_OPTIMIZATION=ON`, the profiler and debug renderer off
  (`PROFILER_IN_DEBUG_AND_RELEASE=OFF`, `DEBUG_RENDERER_IN_DEBUG_AND_RELEASE=OFF`),
  `USE_ASSERTS=OFF`, and only `TARGET_PERFORMANCE_TEST=ON`. Cross-platform determinism is on so
  that the C++ build obeys the same floating-point restrictions as the port. `port/generated` is
  not committed.

## Judging a change

`python3 .claude/skills/port-perf/scripts/ab.py compare <base> <candidate>` runs steps 1 to 4 with the
settings in the `perf` section of `port/port.json`; each side is a directory or a git ref. Its
output reports the A/A gap, background load and every scene hash.

1. Build the current tree (A) and the candidate (B) as Native AOT, into separate directories.
   Diff the two trees first: they must differ only in the change under test. Both use the same
   `samples/PerformanceTest` source; diagnostics, counters and extra measurement code are
   compiled out of both. A change that forces a harness edit keeps that edit outside the timed
   loop.
2. Run them interleaved, A B A B ..., ten runs each, one thread, on Pyramid and ConvexVsMesh.
   Interleaving matters: the machine drifts by a few percent over minutes, and interleaving puts
   the drift into both sides equally. Put a second copy of A in the rotation as an A/A control:
   the gap between the two copies is the noise of that run, and a difference smaller than it is
   not a result. Before and during the run, check `ps -Ao pcpu,comm -r` for background load;
   Spotlight indexes after many new builds or worktrees, and a virtual machine or another agent
   can take a core.
3. Compare medians. Keep the change if both hashes are unchanged and it gains 1% or more on
   either scene (or about 0.5% on both) with no loss beyond noise on the other. A change that
   removes work the C++ provably does not do (an extra clear, a boxing, a copy, an `Activator`
   call) may be kept when neutral. Revert anything negative.
4. For a change that only matters with several threads (padding, lock-free structures, the job
   system), measure at four threads with twenty runs: four-thread figures are much noisier.
5. After every few kept changes, run both test configurations,
   `dotnet test tests/Nolt.Tests/Nolt.Tests.csproj` and the same with
   `-c Release -p:JoltAsserts=false`, and check the other scenes' hashes.

Changes to the NEON branches of the math types are not exercised by the x64 code paths. SIMD is
selected at compile time, so each path is its own build: run the tests with `-p:NoltSimd=none` for
the scalar path, and `port/tools/test_x64.sh` for emulated x64 at the AVX2, SSE4.2 and scalar levels
(it needs Docker). An x64 Native AOT build (`-r osx-x64`) runs under Rosetta at the SSE4.2 level;
Rosetta does not provide AVX.

## Finding candidates

- **Side-by-side profile.** Start the AOT build in the background with `-i=1500`, sample it with
  `sample <pid> 3 1 -file port.txt`, and do the same for the C++ build with `-i=2500`. The section
  "Sort by top of stack" lists exclusive samples per function. Compare inclusive time per step
  rather than raw counts: C++ inlines callees that appear as separate functions in the port, and
  the two runs cover different numbers of steps.
  The port has no built-in profiler (Jolt's `JPH_PROFILE` scopes are not translated); use `sample`,
  dotnet-trace or another platform sampler.
- **Machine code.** `DOTNET_JitDisasm=<Method> DOTNET_JitStdOutFile=<file>` with a Release JIT
  build, and `objdump -d` on the C++ binary. Look for calls that were not inlined, struct copies,
  bounds checks in loops, redundant zeroing and static initialisation checks. Native AOT inlines
  less than the JIT, so confirm in the AOT binary: the published binary is stripped, but
  `nm -n <dir>/PerformanceTest.dSYM/Contents/Resources/DWARF/PerformanceTest` gives each
  function's address, and `objdump -d --start-address=<a> --stop-address=<next>` on the binary
  disassembles it. A helper that appears as a call target in the AOT code but not in the JIT
  code was not inlined by the AOT compiler.
- **Losses in a candidate.** Sample both builds and rank functions by the change in samples. A
  function that appears only in the candidate has usually stopped being inlined. Bisect bundled
  changes by reverting one edit at a time in separate worktrees, all measured in one interleaved
  run against the same baseline.
- **Cache misses.** `.claude/skills/port-perf/scripts/misses.py` records L1D load, store and TLB
  misses with call stacks for the port and the C++ build and compares them per step per function
  (see the port-perf skill). Use it when a function's code matches the source but its time does not.
- **Allocation.** `port/tools/AllocProbe.cs` totals sampled allocations by type and prints them at
  exit with collection counts by generation and pause time. Copy it into a scratch copy of the
  samples (never commit it into a project) and build with `-p:ImplicitUsings=enable`.

## Recording

- Every kept change: one JSON line in `port/log/perf/<unit id>.jsonl` with `category`, `line`,
  `change`, `why` (what the C++ does there and why the change is safe) and `measured`.
- Every reverted candidate: one line in `port/log/perf/reverted.jsonl` with what was tried and
  the measurement, so it is not tried again blindly.
- A change whose main effect is on allocation gets `"revisit": "gc"` and goes on the list in
  perf-revisit.md.
- The general rule behind a kept change goes into the conventions, worded so that it is
  triggered by what the C++ text says, not by knowing which code is hot.

## Running optimisation agents

Only one agent may edit the working tree at a time; an agent measuring performance must also be
the only heavy program running. Another session editing the same folder corrupts both the
measurements and the result, so give a second line of work its own `git worktree`.
