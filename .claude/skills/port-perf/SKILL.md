---
name: port-perf
description: Performance stage of porting a C or C++ codebase to C#. Measures the green port against the source and judges each optimisation or platform adaptation by an interleaved, like-for-like comparison on the target build (Native AOT where that is the target), with an A/A control and unchanged result hashes. Use after the gate has the port green, whenever a change is claimed to be faster, slower or neutral, and before replacing ported machinery with platform types.
---

# port-perf

The gate makes the port correct. This stage makes it fast without making it different: every
kept change leaves the results identical, and every claim about speed rests on a measurement that
could have shown otherwise.

## Files

| File | Purpose |
|---|---|
| `port/performance.md` | the project's method: benchmark, builds, expected hashes, thresholds |
| `port/perf-revisit.md` | decisions to re-examine, such as pooling against garbage |
| `port/log/perf/<unit>.jsonl` | one line per kept change: what, why it is safe, measured |
| `port/log/perf/reverted.jsonl` | one line per rejected candidate, with its measurement |
| `scripts/ab.py` | the comparison: build, interleaved runs with the A/A control, hashes, summary |
| `port/port.json`, section `perf` | the project's build and run commands, scenes and expected hashes |

## A comparison is valid only when

1. **Like for like.** The two builds differ only in the change under test. Diff the trees before
   measuring. The benchmark harness is identical on both sides; if the change forces a harness
   edit, the edit is outside the timed region. Diagnostics, counters and extra measurement code
   are compiled out of both builds. A change that bundles several edits is measured as one, so
   split it first when attribution matters.
2. **On the target build.** If the product ships as Native AOT, measure Native AOT. JIT results
   differ in inlining and code layout, and a change can be neutral under one and costly under the
   other.
3. **Interleaved.** Run A B A B... in one loop, not all A then all B, so that drift lands on both
   sides. Compare medians and quartiles.
4. **With an A/A control.** Include the baseline twice, as two entries in the rotation. The gap
   between the two copies is the noise floor of that run; a difference smaller than it is not a
   result.
5. **On a quiet machine.** Before and during the run, check for background load (file indexers
   after many new builds or worktrees, virtual machines, other agents). Only one heavy program
   runs at a time; concurrent heavy runs distort timings and can exhaust memory.
6. **With results unchanged.** Every run prints the result hash, and every hash must match the
   expected value. A faster build with a different hash is a different program.

## Procedure

`python3 .claude/skills/port-perf/scripts/ab.py compare <base> <candidate>` does steps 1 to 3:
each side is a directory or a git ref, the harness is diffed between them, and background load
is reported before and after. `--quick` runs two rounds per pass, to check a setup before the
real run. Diffing the two trees for anything beyond the change under test stays your job.

1. Build the baseline and the candidate into separate output and artifact directories.
2. Run the interleaved loop with the A/A control, at one thread and at the thread counts that
   matter for the change. Single-thread runs resolve about 1%; multi-thread runs need more
   repetitions.
3. Check every hash, then the medians against the control.
4. Keep, revert or investigate:
   - keep a change that is faster beyond the control, or neutral and removes work, allocation,
     memory or code (memory is judged by the bytes reserved and moved, as for a smaller record in a
     preallocated buffer; allocation is judged separately from time: short-lived garbage is cheap
     per step, but every collection is a pause, and fewer collections improve the slowest steps);
   - revert a loss, and record it in `reverted.jsonl` with the numbers;
   - investigate a loss in a change worth having before giving up on it.
5. Record kept changes in the per-unit log, and turn the general rule behind each into a
   convention or a type-map default (see port-types, "Defaults learned from earlier ports"), so
   the translator produces it next time.

## Inlining under Native AOT

Count the calls the AOT binary still makes to methods marked `AggressiveInlining`: disassemble it, map call
targets to names through its symbols, and match them against the attribute in the sources. On the first
port 157 of 355 such methods were still calls, at 628 sites, all inside large callers, including one-
instruction vector helpers. Two things help: `OptimizationPreference=Speed` for the published program (5 to
7% on one thread at the same size), and compile-time SIMD selection, so a helper's IL holds only the branch
for its target (port-preprocess: `carry`, not `dispatch`, for SIMD macros). Inlining a frame from a
profile helps only when the frame is call overhead; when it is the body, inlining is neutral.

A well-predicted virtual call is cheap under Native AOT; replacing one with a switch on a type field
(each case a direct, inlinable call on a sealed class) made the first port's character scene 7% slower:
RyuJIT puts the jump table in the code section, so each call loads from code memory, and the
dispatcher's frame is sized for its largest case. With many inlined cases the inliner's budget runs
out and the helpers inside the cases become calls; inlining the dispatcher into its callers bloats
them. Static PGO's guarded devirtualisation (one likely type, inlined into the hot caller) is the form
that helped, and only where the profile matches the workload.

## Measuring cache misses

Time profiles cannot say whether a slow function waits on memory. On Apple silicon,
`scripts/misses.py` records L1D load misses, store misses and TLB misses with their call stacks
(Instruments' CPU Counters in L1D Miss Sampling mode, from
`port/tools/instruments/L1D Miss Sampling.tracetemplate`: the mode cannot be chosen from the
command line, so the template carries it), and compares misses per step per function against the
source build for the same scene and steps:

```sh
python3 .claude/skills/port-perf/scripts/misses.py record <port binary> port-run -s=<scene> -i=500
python3 .claude/skills/port-perf/scripts/misses.py record <source binary> source-run -s=<scene> -i=500
python3 .claude/skills/port-perf/scripts/misses.py compare port-run.xml source-run.xml 500 l1d_load_miss l1d_store_miss
```

To see which object a function's misses land on, use `where`. It prints the function's
disassembly with the misses per step on each instruction, then sums them by base register (the
register in the `[xN, ...]` operand), so a solver's misses split into the constraint, the bodies'
motion properties and the rest:

```sh
python3 .claude/skills/port-perf/scripts/misses.py where port-run.xml <port binary>[:<symbol file>] '<symbol regex>' l1d_load_miss 500
```

The regex picks the matching symbol with the most misses and lists the next four, so one
instantiation of a template is told from another. A base register is an argument or a value
loaded from one: read the disassembly to see which (for the solver, the constraint pointer against
the two `MotionProperties` arguments). Sampling can skid by an instruction, so a miss may be
attributed to the instruction after the load: judge a register's share by the summary, not a single
line. `--callers` attributes misses sampled inside library code (`memset`) to the first caller in
the binary, when the samples carry stacks deeper than the leaf.

A function the source inlines shows its misses under its caller there, so a function that appears
only in the port's list is usually an inlining difference, not extra misses. Compare subsystems by
summing the functions that make them up on each side (the source's job lambdas included) before
calling a gap. On the first port, four "port-only" broad phase and tree walk functions summed to
within 10% of the source's two, while the velocity solver, whose code matched the source, took
6.7 times the source's load misses on a scene where the port stored every contact constraint at its
largest size.

Misses are not time. Test a memory explanation by changing the source build the same way before
rewriting the port: making the source store every contact constraint at its largest size
reproduced half of the port's extra solver misses and none of its slowdown. Touching lines ahead
(software prefetch, beyond the source's one-line hint) cut misses and cost as much in extra loads
every time it was tried; removing work the source does not do (zeroing, clearing) paid.

## Comparing time profiles and machine code

`scripts/profile.py record` takes whole-run `sample` profiles, several runs per build, and
`scripts/profile.py compare <stem> <port rate> <source rate>` turns self time into milliseconds
per step and sums it by subsystem (the `CATEGORIES` table), port against source. Sample the whole
run of both builds: a window of part of a run compares different phases. Read gaps by subsystem
first; per-function rows are only comparable where both builds have the function, since the source
inlines more.

`scripts/disasm.py info|list|hist` shows one function's machine code with its instruction, memory,
vector and call counts, for the port's AOT build (symbols in the .dSYM) and the source build alike.
Equal instruction counts do not mean equal code: compare the loop bodies, data-dependent branches
(clang emits selects where RyuJIT often branches), spills, helper calls and calls the source inlines.

## Measuring allocation

Allocation by type comes from the runtime's sampled allocation events, read in-process by an
`EventListener` that totals bytes per type and prints them at exit with collection counts and
pause time (keep the probe outside every project and copy it into a scratch build). Event sources
are not available under Native AOT by default, so run the probe on a JIT build: the allocations
are the same. Run it on the scene with the largest gap to the source, and work down the list:

- a type that is a class only because of how it was classified (no virtual members, held by
  value in the source) becomes a struct;
- a capturing lambda passed to an algorithm becomes a struct comparer;
- a polymorphic per-call object becomes a per-thread instance;
- anything else is recorded in the revisit list with its size and lifetime.

## Code layout noise

A change can move code it does not touch: every function after it in the binary shifts, and a hot
loop that lands on a different alignment can run several percent slower with identical
instructions. Before rejecting a candidate for a loss on one scene, check that the slower
functions are ones it changed. Hash each hot function's disassembly with the addresses stripped
(`disasm.py list`, then remove hex addresses) and compare addresses modulo the cache line: same
code at a new address is layout, not the change.

Measure the layout noise of each scene directly: build the baseline with nothing added but a
never-called padding method placed among the hot functions (methods are grouped by type, so put
it in the hot function's class, and adjust its size until the hot function moves), and run that
build in the same rotation as a layout control beside the A/A copy. On the first port, HighSpeed
moved 1.0 to 1.6% from padding alone while the A/A gap was 0.5%, and seven measurements had
rejected five changes for HighSpeed losses of 0.2 to 2% in code they did not change. Judge such candidates
together, on every scene, against both controls. Profile-guided layout (static PGO, hot/cold
method ordering) or a fixed symbol order (ILC `--order`) removes this noise at the source.

## Changes below the noise floor

A candidate judged alone against an A/A gap of 0.5 to 1.5% cannot show a gain of half a percent, so
"neutral" rejections accumulate gains that were never seen. Keep their branches, and periodically
combine every candidate rejected only for being inside the gap (not for a measured loss) on one
branch and measure it against the baseline on a quiet machine; if it gains, find the contributors
by taking candidates out. On the first port seven such candidates together gave 0.2 to 1.0% fewer
cycles in five of seven scenes and 0.3 to 0.9% fewer instructions in all of them.

`ab.py` also records each run's process cycles and instructions retired (`/usr/bin/time -l`).
Instructions retired are close to deterministic (A/A gap 0.0% for a single-threaded, deterministic
scene), so they show exactly whether a change removes work; cycles had an A/A gap of 0.24% on a
quiet machine against 0.5% for the rate, but are no steadier than the rate under load. Neither
replaces the rate: fewer instructions can still be slower (stalls, layout).

## Investigating a loss

- Sample both builds on the scene with the largest loss and rank functions by the change in
  samples, not by their totals. A function that appears only in the candidate has usually stopped
  being inlined.
- Compare the machine code of the top function in both AOT binaries, using the symbols in the
  `.dSYM` (or `.pdb`) to find its address range: size, calls and their targets. Compare JIT output
  as well; when the JIT matches and AOT does not, the cause is an AOT inlining or code generation
  decision.
- Bisect bundled changes by reverting one at a time in separate worktrees, each measured against
  the same baseline in one interleaved run.

## Parallel work

Agents that edit code in parallel each get their own git worktree, and may build and run unit
tests there but never benchmark. The coordinator measures all candidates afterwards, one run at a
time, against one baseline.

## Rules for the coordinator

- Never report a speed difference without the control's gap beside it.
- Never compare a build with diagnostics, profiling or a different harness against one without.
- A measured rejection is a result: write it down so the change is not tried again blindly.
