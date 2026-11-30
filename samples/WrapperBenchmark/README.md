# Wrapper benchmark: NoltPhysics against JoltPhysicsSharp

Compares the port (NoltPhysics, a C# port of Jolt Physics, compiled with the benchmark by Native AOT) with
[JoltPhysicsSharp](https://github.com/amerkoleci/JoltPhysicsSharp), the most used .NET wrapper of the C++ Jolt library. The
wrapper P/Invokes into the native joltc C API ([joltc](https://github.com/amerkoleci/joltc)). The interest is callback-heavy
work: every callback from the native library into managed code is a reverse P/Invoke (a native to managed transition, plus
the wrapper's handle lookup), which the port does not pay.

## Running

    python3 samples/WrapperBenchmark/run.py

Publishes both programs as Native AOT for osx-arm64, then runs them interleaved (nolt, joltsharp, nolt, joltsharp, ...), 5
rounds per scene, and prints the median steps/s per side, the ratio and the spread. Before every run it waits until the
machine is quiet (no process above 60% CPU and a total under 160%, polled every 30 s). Options: `--rounds`, `--steps`,
`--rays`, `--scenes`, `--skip-publish`, `--no-wait`. Each program also runs on its own:

    dotnet publish samples/WrapperBenchmark/Nolt.WrapperBench -c Release -r osx-arm64 -p:JoltAsserts=false -p:PublishAot=true -p:IlcInstructionSet=native -o <dir>
    dotnet publish samples/WrapperBenchmark/JoltSharp.WrapperBench -c Release -r osx-arm64 -p:PublishAot=true -p:IlcInstructionSet=native -o <dir>
    <dir>/Nolt.WrapperBench --scene=pyramid-listener --steps=500

To include the cross platform deterministic native library as a third side (see below), build it once and pass it:

    samples/WrapperBenchmark/build_joltc.sh
    python3 samples/WrapperBenchmark/run.py --native ~/repos/joltc-build/lib/libjoltc.dylib

`--native` adds the side `joltsharp-det`: a copy of the published wrapper with that `libjoltc.dylib` next to the executable. The
packaged library stays the `joltsharp` side.

Both also run under the JIT (`dotnet build -c Release`, then `dotnet <dll>`); use `DOTNET_TC_QuickJit=0` for timing. The native
`libjoltc.dylib` is copied next to the published executable.

## Scenes

All scenes: time step 1/60 s, one collision step, 500 steps, one thread. Only the stepping and the per-step queries are
timed; setup (including `OptimizeBroadPhase`) is not.

1. `pyramid`: the PerformanceTest Pyramid scene. A 100 x 2 x 100 m floor box (static, layer NON_MOVING) and a 15 high pyramid
   of 1240 dynamic 2 m boxes with zero convex radius (layer MOVING), sleeping off. No listener. The port side compiles
   `samples/PerformanceTest/PyramidScene.cs`, `Layers.cs` and `PerformanceTestScene.cs` themselves; the wrapper side repeats
   the same loops and float expressions.
2. `pyramid-listener`: the same, with a contact listener implementing OnContactValidate (accept all contacts for the pair),
   OnContactAdded, OnContactPersisted and OnContactRemoved. Validate counts and reads the penetration depth; added and
   persisted count, read the manifold's penetration depth and contact point 0 on body 1, and add to a checksum; removed counts
   and adds the two body indices to the checksum. State is held in fields, identical work on both sides.
3. `raycasts`: the pyramid plus, after each step, 1000 rays through the narrow phase query (locking variant) with an all-hits
   collector. Rays start on the plane z = -40 on a 40 x 25 grid (x from -14.13 step 0.671, y from 0.37 step 1.463), are 80 m
   long along +z with a small per-column tilt in x, back faces ignored, convex treated as solid. Hits are about 5 per ray.
   The collector's AddHit is a managed callback on both sides and accumulates hit count, fraction sum and a quantised
   fraction checksum. On the wrapper side the callback is the `[UnmanagedCallersOnly]` function pointer overload of
   `NarrowPhaseQuery.CastRay` (joltc `JPH_NarrowPhaseQuery_CastRay2`), one reverse P/Invoke per hit; the returned fraction
   becomes the early out fraction, so it returns 1 + epsilon to keep collecting all hits. The wrapper's other all-hits
   overload (into an `ICollection`) goes through the same callback and a GCHandle, so the function pointer one is the leaner
   choice for the wrapper.
4. A body activation listener scene was not added: the pyramid never sleeps, so it would measure nothing.

Physics system: 10240 bodies, 65536 body pairs, 20480 contact constraints (the PerformanceTest scene's values), 32 MB temp
allocator (`TempAllocatorImpl` on both sides), default physics settings, two object layers and two broad phase layers with
the same collision rules (the port uses the PerformanceTest layer classes, the wrapper uses joltc's table implementations, so
layer queries never call back into managed code there).

## Job system, one thread

- Port: `JobSystemSingleThreaded`, which runs every job inline on the calling thread (`--jobs=pool0` selects a
  `JobSystemThreadPool` with no worker threads, as PerformanceTest's one thread mode).
- Wrapper: JoltPhysicsSharp 2.30.0 exposes only `JobSystemThreadPool`, and joltc turns `numThreads <= 0` into all cores
  minus one, so the smallest pool is one worker thread plus the caller (`--jobs=pool1`, two threads). That is not single
  threaded, so the default is `InlineJobSystem`: joltc has `JPH_JobSystemCallback_Create`, which takes a queue-job callback
  (declared in the wrapper but internal); the benchmark calls it through its own function pointer with `maxConcurrency = 1`
  and a callback that runs the job inline. That is the same design as `JobSystemSingleThreaded`, but each queued job is one
  reverse P/Invoke (about 19 per step in the pyramid; the run prints `jobs_queued`).

## Versions and native build

- JoltPhysicsSharp 2.30.0, which depends on JoltPhysics.Native 1.4.0 (joltc, commit 61c9435 of JoltPhysicsSharp; joltc
  repository commit add2fad). `libjoltc.dylib` is universal x86_64 + arm64, built for macOS 26.
- Jolt version wrapped: joltc's CMakeLists fetches `JoltPhysics` tag **v5.7.0** (`GIT_TAG v5.7.0`) when no local copy is
  present. The port is Jolt 5.7.0 plus 20 commits. Counts and checksums can therefore differ a little, and they also differ
  because of the build flags below.
- Native build flags (from joltc's CMakeLists, its CI workflow, and the binary):
  - The package is the CI's `Distribution` configuration (`cmake -DCMAKE_BUILD_TYPE=Distribution -DCMAKE_OSX_ARCHITECTURES="x86_64;arm64"`).
  - Asserts off (`USE_ASSERTS=OFF`; the binary contains no assertion expression strings). The port is measured with
    `-p:JoltAsserts=false` for the same reason.
  - Cross platform determinism off (`CROSS_PLATFORM_DETERMINISTIC=OFF`): the arm64 slice contains about 4200 fused multiply-add
    instructions (`-ffp-contract=on` on ARM). The port is cross platform deterministic and does not fuse, so the two simulations
    diverge slightly (a few listener callbacks differ, sums differ in the low digits).
  - Single precision (`DOUBLE_PRECISION=OFF`), 32 bit object layers (`OBJECT_LAYER_BITS=32`; the port uses 16 bit layers).
  - The debug renderer is compiled in (`DEBUG_RENDERER_IN_DISTRIBUTION` defaults ON in joltc, and the `JPH_DebugRenderer_*`
    functions, which are inside `#ifdef JPH_DEBUG_RENDERER`, are exported). Jolt documents this as costing some performance
    even when not drawing. The port builds without it.
  - Profiler off (`PROFILER_IN_DISTRIBUTION=OFF`; joltc's own `PROFILER_IN_DEBUG_AND_RELEASE=ON` does not apply to Distribution).
    The `JPH_PROFILE_ENABLED` string in the binary is only the list of macros Jolt's version check compares.
  - Interprocedural optimisation on (Jolt's `SET_INTERPROCEDURAL_OPTIMIZATION`), C++ exceptions and RTTI off, NEON on arm64.
  - The binary is stripped; these were checked with `strings`, `nm`, `otool` and the CMake files, not by rebuilding.

## Deterministic native library and result hashes

`build_joltc.sh` builds `libjoltc.dylib` for osx-arm64 out of tree (joltc is cloned to `~/repos/joltc-src` at add2fad, built in
`~/repos/joltc-build`; neither is in a repository). The Jolt source is the local JoltPhysics checkout (joltc's
`JOLT_PHYSICS_ROOT`; commit cb1a6244, v5.7.0 plus 20 commits), the same source as the port and the C++ reference, and it is only
read. joltc add2fad builds against it without changes. Options: `CMAKE_BUILD_TYPE=Distribution`, `CMAKE_OSX_ARCHITECTURES=arm64`,
`CROSS_PLATFORM_DETERMINISTIC=ON` (`-ffp-contract=off`: no fused multiply-add), `INTERPROCEDURAL_OPTIMIZATION=ON`,
`DEBUG_RENDERER_IN_DISTRIBUTION=OFF`, `DEBUG_RENDERER_IN_DEBUG_AND_RELEASE=OFF`, `PROFILER_IN_DISTRIBUTION=OFF`,
`PROFILER_IN_DEBUG_AND_RELEASE=OFF`, `USE_ASSERTS=OFF`, `DOUBLE_PRECISION=OFF`, `OBJECT_LAYER_BITS=32`, `JPH_BUILD_SHARED=ON`,
samples and tests off. Against the package: arm64 only, deterministic, no debug renderer, local Jolt instead of v5.7.0.

Each app prints `hash=0x...` on its result line: the hash PerformanceTest prints (FNV-1a over the position, three floats, and the
rotation, x y z w, of every body in `GetBodies` order, from the empty-hash seed). The wrapper side reimplements it.
Pyramid, 500 steps, Discrete, one thread (`pyramid-listener` and `raycasts` give the same hash on each side, as they do not
change the simulation):

| side | hash |
| --- | --- |
| C++ reference (`PerformanceTest -s=Pyramid -q=Discrete -t=1 -i=500`) | 0x74c279c4288ddcb5 |
| port (`Nolt.WrapperBench`) | 0x74c279c4288ddcb5 |
| wrapper, deterministic joltc | 0x74c279c4288ddcb5 |
| wrapper, packaged joltc | 0x7d745983159fda20 |

With the deterministic library the listener counts and checksums and the raycast hit counts and checksums are also identical to the
port's (50 000 rays: 740050 hits, same checksum); with the packaged library they differ slightly.

## Results

Measured on an M1 Max (osx-arm64), Native AOT, one thread, 500 steps, median of 5 interleaved runs,
with the NoltPhysics main branch of 30 November 2026 and JoltPhysicsSharp 2.30.0. Steps per second:

| Scene | Nolt | Wrapper, deterministic joltc | Wrapper, packaged joltc | Nolt / deterministic | Nolt / packaged |
|---|---|---|---|---|---|
| pyramid | 113.4 | 119.9 | 123.2 | 0.946 | 0.921 |
| pyramid-listener | 108.6 | 111.9 | 114.6 | 0.971 | 0.948 |
| raycasts | 103.8 | 109.4 | 112.3 | 0.949 | 0.925 |

Every side's spread was under 1%. The port and the wrapper on the deterministic joltc give the same
hash in every scene (0x74c279c4288ddcb5, also the C++ reference's) and identical callback counts and
checksums (4,082,865 persisted contacts, 2,525,885 ray hits); the packaged joltc gives
0x7d745983159fda20.

- Determinism costs the native library about 3% (no fused multiply-add).
- The contact listener (about 8,200 callbacks per step) costs the wrapper 6.7% of its step rate and the
  port 4.2%, so the gap halves with callbacks: 94.6% of the deterministic wrapper without them, 97.1%
  with them. Callbacks with more marshalling per call, or more of them, would narrow it further.
- These are one machine's numbers at one point in time; rerun `run.py` to reproduce them.

## Caveats and unfairness

- With the packaged library the Jolt version differs (5.7.0 against 5.7.0+20) and the native library is not cross platform
  deterministic; counts are close, not equal (the deterministic build above removes both differences). Sums of floats differ in the low digits. Compare counts and the order of magnitude of the checksums, not
  exact equality. In 50 step runs the added and persisted counts matched exactly and validate matched to 0.3%.
- In the wrapper's favour: native C++ with fused multiply-add and LTO; layer filters are native tables; the single threaded job
  system is the only part where the wrapper pays for the single thread request (inline callback).
- In the port's favour: the wrapper's shipped library has the debug renderer compiled in; the port has no
  marshalling at all for callbacks; the wrapper resolves each `Body` argument through a handle dictionary with a lock for
  every contact callback (the wrapper's own design, measured as part of the cost); the wrapper's contact validate callback
  converts the base offset to a double precision `RVector3` for every call.
- The listener work is small, so callback cost shows as a few percent of a step; scale `--rays` to make the raycast scene
  more callback heavy.
- Allocation: the wrapper's listener and ray callbacks do not allocate; the port's callbacks are virtual calls and do not
  allocate either. GC settings are the runtime defaults on both sides.
- Native AOT: the wrapper works unmodified under Native AOT (its P/Invokes are source generated, its callbacks are
  `UnmanagedCallersOnly`); the native library is loaded from next to the executable.
