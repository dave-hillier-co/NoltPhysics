# Managed job system

The port has one job system, written for managed code. The source's `JobSystemThreadPool` keeps
native job lifetime machinery (a free list of job slots, reference counts, a lock-free queue with
tagged pointers and next links held outside the nodes) around objects the CLR already allocates and
keeps alive. That machinery is replaced rather than translated:

- [JobSystemManaged](../src/Nolt/Core/JobSystemManaged.cs) owns jobs as ordinary references in a
  `ConcurrentQueue<Job>`, retaining the source's dynamic barrier in
  [JobSystemWithBarrier](../src/Nolt/Core/JobSystemWithBarrier.cs).
- [JobSystemManagedThreadPool](../src/Nolt/Core/JobSystemManagedThreadPool.cs) runs dedicated
  workers. `JobSystemThreadPool` is a sealed subclass of it that keeps the source's name, so
  callers written against Jolt compile unchanged.
- `Job` has no reference count and no slot index. Jobs are never reused, so a handle that outlives
  its job still observes that job.
- Collision scratch (convex support objects, EPA builder, body-pair collector) is per thread, as in
  the source. Dedicated workers are a bounded population, so this is bounded too.
- `FixedSizeFreeList` remains for the QuadTree, where it stores node structs directly in array
  slots and provides stable indices.

[dotnet-adaptations.json](dotnet-adaptations.json) lists the adopted rules and the adaptations that
were measured and rejected, with their costs. The sections below are the reasoning behind the
design and the contracts any change to it must keep.

## Why jobs are managed objects

The native pool recycled indices, not objects: each allocation constructed a new managed `Node`
before handing it to the free list, so it paid for managed allocation as well as page arrays, free
list links, tagged pointers, reference counts and slot reclamation. Its queue kept next links
outside the nodes because native code can read a freed slot's storage, whereas clearing a managed
slot removes its reference. Dependency counters and the execute-once CAS remain, since they govern
execution, not storage lifetime. Clearing the completed job's delegate remains useful because it
releases captured references even when a handle still refers to the job.

[FixedSizeFreeList](../src/Nolt/Core/FixedSizeFreeList.cs) stores `QuadTree.Node` structs directly
in array slots, where it genuinely reuses object storage and provides stable indices. That use is
unchanged.

A `JobHandle` may survive completion. Resetting its underlying job for another operation would make
the old handle observe a different job; the garbage collector prevents premature reclamation but not
that logical use-after-return. Jobs are therefore never reused. Reuse would need an explicit lease
or generation-checked handle design.

## Measured and rejected

Each of these kept every scene hash identical and was measured under Native AOT, like for like.

| Adaptation | Cost |
| --- | --- |
| `ArrayPool<T>.Return(clearArray: true)` for reference-containing arrays | 5% on Pyramid, 11% on ConvexVsMesh, one thread |
| Bounded process-wide leases for collision scratch instead of per-thread instances | 3% at one thread, 8% at four threads, ConvexVsMesh |
| Dispatch through the shared .NET thread pool instead of dedicated workers | about 4% at four threads, ConvexVsMesh |

The port therefore keeps the source's behaviour for pooled arrays (an array returned to the shared
pool may hold references until reused), per-thread scratch, and dedicated workers. A later ownership
policy for pooled arrays should clear only the used range, and only where retention outlives the
objects referred to. See the
[ArrayPool return contract](https://learn.microsoft.com/en-us/dotnet/api/system.buffers.arraypool-1.return?view=net-10.0).

## Locks

[SharedMutex](../src/Nolt/Port/SharedMutex.cs) and its entry in [types.json](types.json) justify an
ownerless lock by saying broad-phase preparation and finalization acquire and release it on
different jobs. The current `PhysicsSystem.Update` call sites instead acquire through
`LockModifications` before scheduling and release through `UnlockModifications` after waiting,
on the calling thread. Worker jobs inspect whether the lock is held.

`ReaderWriterLockSlim` is therefore a candidate for those paths, provided update-phase assertions
are separated from thread ownership. Its lock-held properties describe the calling thread, and it
requires the acquiring thread to release the lock. The custom lock admits new readers while a writer
waits, so writer starvation is a concern under sustained reads. See
[ReaderWriterLockSlim semantics](https://learn.microsoft.com/en-us/dotnet/api/system.threading.readerwriterlockslim?view=net-10.0).

There is nevertheless an explicit
[test of cross-thread release and repeated read acquisition](../tests/Nolt.Tests/Port/PortExtensionsTests.cs).
That is an existing port contract, not permission to substitute the lock globally. Audit public
callers, recursion and nested queries; preserve the contract or document and test an intentional
change, and update the mapping rationale with it.

## Framework primitives

The port already uses `System.Threading.Lock`, `Interlocked`, `Volatile` and `SpinWait`. Changes
are about the protocols around them, and each needs a semantic and cost comparison.

| Area | Candidate | Constraint |
| --- | --- | --- |
| Completion | `CountdownEvent` or a simpler completion protocol | Preserve dynamic child registration, ready-work notifications and caller execution |
| Exclusive scopes | `Lock.EnterScope()` | Retain lock-order diagnostics where required |
| Shared locks | Audited `ReaderWriterLockSlim` adoption | Thread ownership, recursion and observable lock state differ |
| Semaphore | Retain the atomic wrapper | Its count can represent waiters; `SemaphoreSlim.CurrentCount` cannot |

`ConcurrentQueue` provides segmented ring buffers and separated head and tail state but can allocate
new segments. `SemaphoreSlim` locks during `Release`, so replacing the port's atomic fast path with
it is not automatically faster. Pin such observations to the runtime version used for measurement.

`CountdownEvent` can support dynamic registration with an initial sentinel but cannot replace the
barrier's helping loop by itself, and registration must not revive a count that has already reached
zero. A ready queue could avoid repeatedly scanning blocked jobs, but must handle readiness and
barrier attachment in either order and notify the waiter without losing wakeups.

The memory model lets `Job.Execute` publish completion with a plain `Volatile.Write` once the
execute-once CAS has been won, and lets the barrier's single waiter advance its read index the same
way. These rely on ownership invariants (rules DN003 to DN005 in
[dotnet-adaptations.json](dotnet-adaptations.json)); they are not a general replacement of
interlocked operations. See the
[.NET memory model](https://github.com/dotnet/runtime/blob/v10.0.0/docs/design/specs/Memory-model.md).

## Contracts the job system must keep

The job graph changes while it executes. Jobs may finish before barrier registration, and running
jobs may register children. Completion is not equivalent to waiting for an initial array of tasks.

- Dependencies reach zero before execution, and each job executes at most once even when the
  caller and workers race to execute it. Completion publishes the job's writes.
- Registration cannot race completion into an early barrier return. A parent must register its
  children before publishing its own completion.
- The waiting caller can make progress with zero workers or stalled workers. It must not help
  unrelated work that could violate physics lock ordering.
- `GetMaxConcurrency` bounds simultaneous physics execution, including helping callers. Worker
  callbacks must not keep using step storage after that storage is released.
- Handles remain valid observers after completion. Shutdown, worker restart and jobs whose
  dependencies never resolve have explicit behaviour: disposal drains ready jobs and joins workers,
  and an unresolved handle stays incomplete and cannot be queued afterwards.
- Thread initialization and exit callbacks run once per dedicated worker, including restarts.
  Execution context does not flow to workers. Job functions must not throw: there is no task-style
  exception aggregation, and no policy for dependent jobs after a failure.
- Ready-queue capacity is unbounded; `inMaxJobs` is a compatibility hint. The barrier keeps its
  2048 outstanding entries.
- `TempAllocator`'s stack allocation and free order can span threads and relies on job
  dependencies rather than internal locking. The job system must preserve that ordering.

`JobSystem` documents a start order. Work stealing is not FIFO, and even FIFO dequeue does not
guarantee actual start order across workers, so only dependency ordering is promised.

## Validation

The [job-system tests](../tests/Nolt.Tests/Core/JobSystemTest.cs),
[thread-pool tests](../tests/Nolt.Tests/Hand/JobSystemThreadPoolTests.cs) and
[managed scheduler tests](../tests/Nolt.Tests/Hand/ManagedJobSystemTests.cs) cover dynamic children,
zero workers, repeated execution, helping callers, shutdown with unresolved jobs and nested waits.
Do not weaken them to make a change pass.

Hold scene, seed, timestep and numerical configuration constant and compare the scene hashes in
[performance.md](performance.md); investigate a changed hash rather than loosening expectations.
Run both assertion configurations. Measure under Native AOT with long runs, explicit warmup and
interleaved A/B, at several thread counts, and record process-wide allocation rate and collection
counts: per-caller allocation counters miss worker allocations. Existing
[performance revisit notes](perf-revisit.md) explain why short timing runs are insufficient.
