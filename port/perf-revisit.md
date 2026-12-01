# Performance decisions to revisit

Decisions made on short timing runs (500 steps, one to three seconds) that need a second look
once there is a longer-running benchmark that measures the garbage collector: collections by
generation, pause time and bytes allocated per step.

The question for each item is the same. Removing an allocation outright (building in place, a
struct instead of a class, fixing a boxing call) has no cost to the collector. Pooling and
per-thread reuse trade garbage for retained memory and bookkeeping, and short-lived gen0 garbage
may be cheaper than the pool that replaces it. So each pooled or reused object should be judged
on object size, lifetime (per call, or surviving a step) and measured GC behaviour, not on step
time alone.

The detailed record of each change is in `port/log/perf/`; lines tagged `"revisit": "gc"` belong
to this list.

## Needed first

- A long-running benchmark mode for `samples/PerformanceTest` that reaches steady state and
  reports gen0/gen1/gen2 collection counts, total pause time and bytes allocated per step,
  validated on a Native AOT build. A scratch version exists: copy `port/tools/GcStats.cs` into a
  copy of the sample (it prints collector totals at exit and nothing during the run) and run with
  `-f -i=3000` or more for per-frame times. Pyramid and ConvexVsMesh mostly fall asleep in a long
  run, so a scene that stays active would make a better steady-state measure.

## Reverted as time-neutral, but reduce allocation

Candidates dropped because step time did not improve. They may be worth having for the garbage
they remove.

| Candidate | Where | Note |
|---|---|---|
| Pool the node ID buffer of the broad phase rebuild | `QuadTree.UpdatePrepare` | The source heap-allocates here too. Sized by body count, so it can reach the large object heap in big scenes. An outside audit measured 59 KB to 54 KB per frame on Pyramid with no throughput change. |

## Pooling and reuse that is kept, checked against the collector

These three were first kept on short timing runs. Each was then switched off on its own and all
together, on Native AOT, with interleaved timing and long runs that measure the collector
(`port/tools/GcStats.cs`, per-frame times with `-f`). The record is in
`port/log/perf/pooling-check.jsonl`. All three stay.

| Change | Where | Without it |
|---|---|---|
| Body-pair reduction collector reused per thread | `PhysicsSystem.ProcessBodyPair` | 67 KB per body pair. ConvexVsMesh half the step rate, about 120 times the bytes allocated, p99 step time doubled |
| EPA hull builder, triangles, points and edge stack reused per thread | `EPAPenetrationDepth`, `EPAConvexHullBuilder` | Pyramid 3% slower on one thread, 5% on four, seven times the gen0 collections |
| Support objects from a per-thread pool | `ConvexShape.SupportBuffer`, all convex shapes | one small object per `GetSupportFunction` call. ConvexVsMesh 2% to 3% slower, three times the gen0 collections; Pyramid neutral |

Without any of them, the garbage is still all gen0 (no measurable promotion), so the "gen0 is
cheaper than a pool" case does not apply here: the cost is the allocation volume itself (zeroing,
and a collection that suspends every job thread every few steps), not survival. None of the pools
made a visible difference to the working set.

Still to check: whether released objects keep references alive longer than the source would (the
support pool can hold a shape reference until reuse), and behaviour with more than four threads.

## Remaining per-call allocations not yet decided

Small objects still allocated on per-step paths, where the source uses a stack local. Candidates
for becoming structs (no pooling involved) before any pooling is considered.

- the broad phase rebuild buffers in `QuadTree` (`centers` in `BuildTree`, `node_ids` in
  `UpdatePrepare`): heap arrays in the source too, so removing them means pooling (see the
  reverted `node_ids` row above). Together the largest remaining per-step allocation.
- `UpdateStateImpl`, boxed once per broad phase update in `BroadPhaseQuadTree.UpdatePrepare`
- the `ContactConstraint[]` rented per step
- default filters and collectors created by the `NarrowPhaseQuery` and `BroadPhaseQuery`
  overloads when the caller passes none (`ShapeFilter` must not be shared: it carries per-query
  body state)

## Open leads from the profile against C++

Measured on Native AOT, one thread, both builds sampled across the whole 500-step run (sampling only
part of a run compares different phases: EPA dominates while the pyramid settles, the solver after).

Cache misses summed by subsystem (broad phase, contact cache, contact solver, mesh walk) are within
about 10% of the source on ConvexVsMesh; on Pyramid the contact solver takes about 12% more L1D load
misses (motion properties loads and the solver loops) and 20% more TLB misses. The remaining time
gap is in instructions more than memory: compare time profiles by subsystem next.

- `ContactConstraintManager.TemplatedGetContactsFromCache` takes 1.05 ms per Pyramid step against
  0.61 ms in C++, with 24 calls where the C++ makes 4. Marking the small callees `AggressiveInlining`
  lost 2 to 3.5% (see `log/perf/reverted.jsonl`), so the fix is not attributes; find what keeps the
  inliner from them in this method.
- The contact listener path (now `NotifyContactPersistedFromCache`, no longer zeroed) and the
  other listener callbacks are not exercised by any timed scene; a scene with a contact listener
  would measure them.
- `sSolveVelocityConstraint<Dynamic, Dynamic>` is 4.79 ms against 4.36 ms per Pyramid step (10%).
  Its machine code matches the source (248 against 258 instructions, no calls), and for a dynamic
  against dynamic pair with four points the constraint is 504 bytes in both, so the gap is not
  code size or layout there. Cache-miss profiling found 24% more L1D load misses; the solver loops
  now touch the next constraint (PrefetchL1), which recovered part of it. What remains is mostly
  loads through the `MotionProperties` arguments (211k against 113k per step); loads through the
  constraint are about 8% more. The port's `MotionProperties` is a separate object per body
  (velocities at offset 0x48), where the source embeds it right after the `Body` with the
  velocities first.
- Contact constraint storage. The source's `ContactConstraint` is templated on the motion types
  and allocated with exactly its number of contact points (`mContactPoints[1]`): 312 + 64 per extra
  point for dynamic against dynamic, 224 + 40 per extra point for static against dynamic. The port
  stores every constraint as 504 bytes with four points. On ConvexVsMesh most solver load misses
  are in the dynamic against dynamic instantiation, 5,920 against 880 per step, almost all through
  the constraint itself although that layout is identical (504 bytes in both). That points to
  footprint, not layout: island working sets overflow L1 because the port's constraints are always
  the largest size, and are zeroed on creation. Matching the source means variable-size,
  motion-specialised constraints in ContactConstraintManager.
- The mesh tree walk and triangle decode take about 0.8 ms per ConvexVsMesh step against 0.3 ms in
  C++. Span bounds checks and stack zeroing there were neutral; the cost is elsewhere in the walk.

### The scenes outside `timed_scenes`

At one thread, 500 steps, the port against the source in steps/s:

| Scene | Port | Source | Share |
|---|---|---|---|
| HighSpeed | 169.0 | 234.5 | 72% |
| ConvexHullPile | 18.96 | 24.24 | 78% |
| CharacterVirtual | 385 | 576 | 67% (measured before the hash table translation; the hash then differed) |
| Ragdoll | 61.2 | 81.7 | 75% |
| RagdollSinglePile | 36.7 | 50.2 | 73% |

Whole-run profiles, three per build, compared with `profile.py`:

- Ragdoll and RagdollSinglePile, compound shapes: `StaticCompoundShape.WalkTree` plus
  `sCollideShapeVsCompound` take 1.72 ms against 0.88 ms per Ragdoll step and 2.72 against 1.29 per
  RagdollSinglePile step. The source inlines the walk into `sCollideShapeVsCompound` (488
  instructions, one call); the port's `sCollideShapeVsCompound` calls `WalkTree`,
  `AABox.Transformed`, `GetSubShapeIDBits`, `CheckCastClass` and `BulkMoveWithWriteBarrier`
  (0.25 ms per RagdollSinglePile step: a struct holding references copied by value).
- Ragdoll scenes, `HeightFieldShape.DecodingContext.WalkHeightField` (0.33 to 0.42 ms per step)
  has no frame in the source, and `TaperedCapsule.GetSupport` takes 0.46 against 0.15 ms per
  RagdollSinglePile step, called from GJK running on shared generic code (`__Canon`).
- Ragdoll scenes, the solver is 0.7 to 1.4 ms per step behind: the contact velocity solver and
  `PointConstraintPart` are separate frames, and `SwingTwistConstraint`'s setup and warm start
  take more than the source's.
- Ragdoll scenes, `ProcessBodyPair` calls the collide function through a delegate
  (`InvokeOpenStaticThunk`, 0.27 ms per RagdollSinglePile step) and pays the thread statics below
  (0.3 to 0.5 ms per step).
- CharacterVirtual: `RotatedTranslatedShape.GetWorldSpaceBounds` 0.40 against 0.22 ms per step,
  and the mesh walk 0.43 against 0.16.
- Shared generic code: support objects are classes, so the GJK and EPA instantiations over them
  run on `__Canon` code with virtual support calls, about 1.0 ms per ConvexHullPile step. The
  source instantiates each template for each support type.
- ConvexHullPile, `ConvexHullShape.GetSupportingFace`: 2.05 against 0.88 ms per step, 246
  instructions against 135, with bounds and enumerator checks.

- ConvexHullPile, `ConvexHullShape.GetSupportFunction` (ExcludeConvexRadius, which shrinks every
  hull point by intersecting three offset planes): 4.76 ms plus 2.40 ms in a separate
  `Plane.sIntersectPlanes`, against 4.20 ms in C++ with everything inlined (354 instructions and
  no calls, against 665 instructions and 42 calls). `Plane.Offset` and `sIntersectPlanes` are
  calls, the loop is a `List<Point>` enumerator, and `SupportBuffer.Construct<T>` goes through
  shared generic code (`Get<__Canon>`, the `TypeIndex<T>` lookup, `Activator.CreateInstance`)
  and a thread static.
- Thread statics are calls on macOS Native AOT (`GetUninlinedThreadStaticBaseForType`,
  `RhGetThreadStaticStorage`, `tlv_get_addr`): about 0.46 ms per ConvexHullPile step, from the
  per-thread instances of `ProcessBodyPair_ReductionCollideShapeCollector`, `SimShapeFilterWrapper`
  (acquire and release), `SupportBufferStorage` and the EPA builders, each looked up per body pair
  or per support function. Fetch the per-thread state once per job and pass it down.
- ConvexHullPile, `ConvexShape.sCollideConvexVsConvex` calls `CheckCastClass` (about 0.15 ms per
  step) for casts the source does with `static_cast`.
- HighSpeed allocates per CCD body: `JobFindCCDContacts` creates its narrow phase collector, broad
  phase collector and `SimShapeFilterWrapper` with `new` inside the body loop, and the background
  collector runs during the scene. Hoist or reuse them.
- HighSpeed zeroes per CCD cast: `ShapeCastResult`'s constructor clears the struct (its face
  arrays), and `QuadTree.WalkTree<CastAABox_Visitor>` clears its `stackalloc` node stack; both
  appear as `SpanHelpers.ClearWithoutReferences` (0.12 ms per step). The source leaves both
  uninitialised.
- HighSpeed's broad phase is 3.85 ms against 3.21 ms per step: `FindCollidingPairs` and the
  `WalkTree` it no longer inlines, `EncapsulateChildBounds` and `LoadChildBounds` port-only.

## Collector costs that are not allocation volume

Allocation rate is only one of the ways managed code pays the collector. These have not been
examined at all.

- **References stored into hot data.** Every store of an object reference into a heap object
  goes through a write barrier, and every array of structs that contain references has to be
  scanned. `ContactConstraint` holds `Body mBody1, mBody2` and is written for every contact
  every step; the source stores raw pointers for free. Other per-step structures holding
  references (job lists, the body-pair and manifold caches, island builder links) need the same
  check. Storing a body index instead of a reference removes both costs.
- **Objects that live for about one step.** A generational collector is cheapest for objects
  that die at once or live forever, and most expensive for objects that survive one collection
  and then die. Jobs and their free-list nodes, per-step contexts and anything held from one
  step to the next (the previous step's contact cache) are candidates. Measure gen1 collection
  counts and promoted bytes per step.
- **Large temporary arrays.** An array of 85,000 bytes or more goes to the large object heap,
  which is only collected with gen2. Any per-step or per-rebuild array sized by body or contact
  count can cross that line in a large scene and cause full collections. Known: the broad phase
  node ID buffer. Check everything rented or allocated per step with a size that scales.
- **Pinning.** 14 `fixed` statements and 11 `GCHandle` uses. Pinning inside the young
  generation obstructs compaction. Find which of them run per step.
- **Per-thread retained memory.** 13 thread-static pools. With many job threads the retained
  memory multiplies, and objects held there keep whatever they reference alive.
- **Collector pauses and the job system.** A collection suspends every thread. Check how long
  suspension takes when all job threads are busy, and whether a collection landing inside a
  step shows up as a spike in step time (worst-case step time matters more to a game than the
  mean).

There are no finalizers in the library, so the finalizer queue is not a concern.

## Collector configuration to recommend to applications

The library cannot set this; the application does. The intent is the least aggressive collector
that spends memory to avoid work, since the port's memory use is not the constraint (on the one
scene where both were measured, LargeMesh, the port peaked at 28.0 GB against 30.8 GB for the
C++ build, but those are resident peaks, which vary by several GB between runs of one build; the
comparison should be repeated with peak memory footprint; other scenes have not been compared). Each setting needs measuring on the long
benchmark, on Native AOT, before it is recommended:

- a larger gen0 budget, so that collections are rarer (a short test with 256 MB and 1 GB showed
  no change in step rate, but the run was too short to mean much);
- retaining memory instead of returning it to the operating system (`System.GC.RetainVM`);
- memory conservation left off (`System.GC.ConserveMemory` at its default of 0);
- workstation against server collector with the job threads running (server gave no gain in a
  short test; it also adds its own threads, which compete with the job system);
- concurrent (background) collection on against off: off removes a competing thread and some
  barrier cost, on shortens gen2 pauses;
- `GCSettings.LatencyMode = SustainedLowLatency`, and for an application with a fixed frame, a
  no-GC region around the physics step (`GC.TryStartNoGCRegion`) with collection between frames.

- LargeMesh step rate after the branch-free support loops, mesh triangle decode and by-lane 3x3
  products: two pairs of runs gave 1450 and 1343 steps/s before against 1327 and 1223 after
  (about 8% lower both times, hashes identical, memory footprint identical), while ConvexVsMesh
  got 4.5% faster with the same changes. Not resolved: the rate covers only 100 steps (about 70 ms)
  after 13 minutes of mesh building, and the same build varied by 7% between runs. To settle it,
  time the step phase on one fixed large mesh (about 18 million triangles) for a few thousand
  steps, interleaved with an A/A control, and bisect the three changes if it is real.

## Code layout sensitivity

HighSpeed changes by 1 to 2% with code layout alone. QuadTree.CastAABox has identical machine code in
the r3, r4 and perf-hs2 builds (389 instructions, same disassembly hash) at different addresses
(32, 64 and 0 modulo 128 bytes), and was 8% slower in the hs2 build. Two builds of r4 with only an
unused padding method inside QuadTree (port/generated/perf/pad10, pad14) ran HighSpeed 1.0% and 1.6%
slower than r4 with an A/A gap of 0.5%; Pyramid and ConvexVsMesh did not move. Seven measurements were
rejected for HighSpeed losses of this size in functions they did not change: solverdriver,
pairsetup, gjk, combo (the first two together), gjk2, cache2 and hs2. They are re-measured together
as perf-r5 with a padding build in the rotation as a layout control.

Fixing the layout of the hot code would remove this noise and may gain on its own: ILC takes
`--order <file>` (symbol order) and, with a .mibc profile, `--method-layout` HotCold, HotWarmCold or
PettisHansen.
ILC 10.0.2 on osx-arm64 ignored an `--order` file passed as an `IlcArg` (the map showed the default
order), so that route needs more work before it can fix the layout.

A small change elsewhere moves the hot code. Renaming members to .NET conventions left 8282 of 8294
methods byte-identical, but resized a few early ones, which moved the contact solver (more than half
of Pyramid's cycles) 160 bytes. Over 10 rounds that read as 0.3% slower on Pyramid; over 20 rounds
on a quiet machine it was within 0.1%, and a padding build that restored the old alignment was no
faster. A difference of this size in a function a change did not touch needs a quiet 20-round run,
and a padding control, before it counts.

## Known gaps against the source's machine code

- `Math.Sqrt` goes through a `Vector64` and back instead of a single square-root instruction.
- `HalfFloatConversion.ToFloat` runs the software fallback: .NET exposes no half-float
  conversion intrinsic.
- `Vec4 * v.SplatX()` in generic `Mat44` code: clang folds the splat into a multiply by lane,
  the .NET compilers do not. `GetInverseInertiaForRotation` is 137 instructions against 84.
- The double-precision branches of the math types have not been audited against the source.
- RyuJIT places vector constants in the code section after each function and loads them
  PC-relative; clang uses a separate constant section. 22% of the port's ConvexVsMesh L1D TLB
  misses are these loads (`OrientedBox.sOverlaps` is the largest). No compiler option is known to
  move them.
- Not yet padded: the mutexes of `MutexArray`, and `QuadTree.mNumBodies`.

## Other open questions

- The call-counting delay of the default JIT keeps hot code unoptimised for the length of a
  short run. Native AOT is the target, so this is not being tuned, but what a long-running JIT
  process settles to has not been measured.
- Four-thread figures vary too much between runs to judge small changes; multi-thread
  candidates need more runs or a longer scene.
- CharacterVirtual and the two Ragdoll scenes (which load `Human.tof`) run under Native AOT with
  the expected hashes; the reflection-based serialisation still emits trimming warnings.
