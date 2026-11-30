# NoltPhysics

NoltPhysics is a C# port of [Jolt Physics](https://github.com/jrouwe/JoltPhysics), the rigid body
physics library by Jorrit Rouwe. It is the whole library translated to .NET: rigid bodies, every
shape type, constraints, characters, vehicles, soft bodies and collision queries, with Jolt's own
unit tests and performance test scenes translated alongside it.

It is also an experiment in porting a large C++ codebase with an LLM, and then improving the
port's speed with an automated, measurement-driven loop. The tooling for both is in this
repository.

## What it is

- **Managed code, compiled into your app.** No native library per platform: the physics is
  ordinary C# and compiles with your application, including under Native AOT, which is the
  primary target. The library is marked AOT compatible.
- **The source's structure, with .NET names.** Classes and methods keep Jolt's structure and
  names, so Jolt's documentation and samples carry over; members follow .NET conventions
  (`body.IsDynamic`, `settings.Position`, `MotionType.Dynamic`, camelCase parameters), applied by
  the tooling in [port/idioms.md](port/idioms.md). Where the port departs from the source it says
  so in a `// Port:` comment.
- **Deterministic across every .NET platform.** By default a simulation gives bit-identical
  results on x64 and arm64, Windows, macOS and Linux, with or without SIMD, so lockstep or
  rollback networking and replays work between them. Native Jolt has this only when built with
  `CROSS_PLATFORM_DETERMINISTIC`; in C# it costs almost nothing, because the .NET compilers do not
  fuse floating-point operations on their own. The `NoltFma` option gives the source's
  non-deterministic configuration instead.
- **Verified bit for bit against the C++ library.** Each PerformanceTest scene ends with a hash of
  every body's position and rotation, and the port's hashes equal those of Jolt built from the same
  commit with `CROSS_PLATFORM_DETERMINISTIC`. A simulation is chaotic, so a single different bit in
  any step's arithmetic changes the final hash: matching hashes show the port computes exactly what
  the source computes, and every performance change in this repository was required to keep them.
  The hashes cover what those scenes exercise; the translated unit tests cover the rest. Behaviour
  that differs from the source is listed in [port/known-differences.md](port/known-differences.md).
- **Tied to one Jolt commit.** Jolt does not keep results identical between its own versions, so
  the port matches the commit it was ported from (recorded in [port/port.json](port/port.json)).
  Exchanging simulation state with native Jolt, for example a C++ server with .NET clients, works
  only when both are built from that commit.
- **Not a wrapper.** .NET wrappers such as JoltPhysicsSharp call the native C++ library through a
  C API. [samples/WrapperBenchmark](samples/WrapperBenchmark) compares the two on identical
  scenes, including a deterministic build of the wrapper's native library that gives the same
  hashes.

## Building

Requires the .NET 10 SDK.

```sh
dotnet build Nolt.slnx
dotnet test tests/Nolt.Tests/Nolt.Tests.csproj
```

Build options (MSBuild properties, set with `-p:Name=value`):

| Property | Default | Effect |
|---|---|---|
| `NoltSimd` | from the target: `neon` on arm64, `sse4.2` on x64 | SIMD path chosen at compile time: `neon`, `sse4.2`, `avx2`, `avx512` or `none` |
| `JoltAsserts` | `true` | Jolt's asserts; turn off for release and benchmark builds |
| `JoltDebugRenderer` | `false` | Compile in the debug renderer interface |
| `JoltDoublePrecision` | `false` | Double precision world positions |
| `NoltFma` | `false` | The source's non-deterministic configuration (fused multiply-add); results then differ from the deterministic build and between platforms |

A Native AOT build of the performance test, as used for the measurements:

```sh
dotnet publish samples/PerformanceTest -c Release -r osx-arm64 \
  -p:JoltAsserts=false -p:PublishAot=true -p:IlcInstructionSet=native -o out/PerformanceTest
JOLT_ASSETS=<path to JoltPhysics>/Assets out/PerformanceTest/PerformanceTest -s=Pyramid -q=Discrete -t=1
```

The scenes that load assets (the ragdolls) need a checkout of Jolt Physics for its `Assets`
folder.

## Using it

[samples/HelloWorld](samples/HelloWorld) is Jolt's HelloWorld sample, translated: layers, a
physics system, a floor and a falling sphere. Jolt's
[documentation](https://jrouwe.github.io/JoltPhysics/) applies, with C# types in place of C++
ones (for example `List<T>` for `Array<T>`, a class or struct as the source's type requires).

## Repository layout

| Path | Contents |
|---|---|
| `src/Nolt` | The library |
| `tests/Nolt.Tests` | Jolt's unit tests, translated, plus tests for port-specific code |
| `samples/HelloWorld` | Jolt's HelloWorld sample |
| `samples/PerformanceTest` | Jolt's PerformanceTest, the scenes every performance claim is measured on |
| `samples/WrapperBenchmark` | The port against JoltPhysicsSharp, the C++ library through a C API |
| `port/` | The porting record: decisions, conventions, type map, logs of every change |
| `.claude/skills/` | The porting and performance tooling, as Claude Code skills |

## How it was made

The port was produced by a set of [Claude Code](https://claude.com/claude-code) skills, each one
stage of a pipeline:

| Skill | Stage |
|---|---|
| `port-preprocess` | inventory every macro and decide one strategy for each; strip the source |
| `port-types` | map every standard-library and library type to a .NET type, member by member |
| `port-graph` | build the dependency graph and split the code into levels that compile bottom up |
| `port-translate` | write a brief per source unit and translate it |
| `port-gate` | build and test level by level, fix, and log every change by category |
| `port-run` | run the stages as concurrent tracks |
| `port-perf` | measure the port against the C++ library and judge each optimisation |

Every decision is recorded under `port/`: [macros.json](port/macros.json) (one strategy per
macro), [types.json](port/types.json) (the type map), [conventions.md](port/conventions.md) (the
translation rules, including those learned from performance work) and `port/log/` (one line per
change, with the reason).

### Performance work

[port/performance.md](port/performance.md) describes the method. In short:

- Native AOT is what is measured.
- Every candidate is compared with an interleaved A/B run that includes an A/A control: the
  baseline run twice, whose gap is the noise floor. Each run also records instructions retired,
  which are close to deterministic and show whether a change removes work.
- Every scene's result hash must stay the same, so an optimisation cannot quietly change the
  simulation.
- Cycle profiles (`.claude/skills/port-perf/scripts/cycles.py`) attribute cost to individual
  instructions, port against C++.
- Kept changes are logged under `port/log/perf/`, rejected ones in
  [port/log/perf/reverted.jsonl](port/log/perf/reverted.jsonl) with their numbers, so nothing is
  tried twice blindly.

The [port-perf skill](.claude/skills/port-perf/SKILL.md) holds the lessons in general form, for
example that RyuJIT never inlines a method with more than 32 IL locals, that code layout alone can
move a scene by 2%, and that changes too small to measure one at a time should be re-tested
together.

To compare the port with the C++ library yourself, build Jolt's PerformanceTest with
`CROSS_PLATFORM_DETERMINISTIC=ON` (settings in [port/performance.md](port/performance.md)) and run
both on the same scenes.

## Licence

MIT, as Jolt Physics is. See [LICENSE](LICENSE), which includes Jolt's copyright notice.
