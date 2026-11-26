# Reproducible .NET threading and memory adaptation

> **Where the implementation is.** The work this note describes is in progress on the
> `dotnet-adaptations` branch, not on this one. The adaptation catalog
> (`port/dotnet-adaptations.json`), the replay tool (`port/tools/DotNetAdapt`), the managed job
> backends and the PerformanceTest README that this note links to exist only there, so those
> links do not resolve on this branch.

**Implementation status (2026-11-26):** the first three adoption steps now have executable
implementations. See [the adaptation catalog](dotnet-adaptations.json),
[the replay tool](tools/DotNetAdapt/README.md), and
[PerformanceTest usage](../samples/PerformanceTest/README.md). `Ported` remains the default;
`Managed` removes job lifetime bookkeeping and bounds collision scratch retention. Both dedicated
and shared-pool schedulers are available for comparisons. The proposal below is retained as the
design rationale; statements describing these components as future work predate the implementation.
Lock and barrier redesigns remain separate experiments.

The Jolt port preserves native scheduling algorithms, but some of their storage and ownership
assumptions no longer hold in managed code. The clearest opportunity is to remove native job
lifetime machinery around objects that are already allocated and kept alive by the CLR.
Scheduling, object lifetime, and scratch storage must be changed together: selecting a different
thread pool can also change retained memory and the lifetime of cached physics objects.

The recommended first experiment is managed job lifetime and `ConcurrentQueue<Job>`, retaining
dedicated workers and the current barrier. A bounded .NET thread-pool backend follows once the
ownership contract is established. Lock and barrier redesigns should remain separate changes.

This is a design proposal based on the port at revision
`787f4815b4e5ef58c6868e27c3466c2cd50b83db`, targeting .NET 10. The proposed backends and Roslyn
transformation tool are not implemented by this note. Performance improvements require measurement.

## What the port teaches us

### Job pools reuse slots without reusing objects

[JobSystemThreadPool.AllocateJob](../src/Nolt/Core/JobSystemThreadPool.cs) constructs a new managed
`Node` before passing it to `FixedSizeFreeList<Node>.ConstructObject`. A failed allocation attempt
constructs another object on the next iteration. The pool recycles indices, not those objects.

The scheduler therefore pays for managed allocation as well as page arrays, free-list links,
tagged pointers, reference counts, and slot reclamation. Its queue also keeps next links outside
the nodes because native code can read a freed slot's storage, whereas clearing a managed slot
removes its reference. The file header documents additional adaptations for creator references
and reference counts that can return from zero.

These are consequences of combining managed object identity with native slot ownership. A queue
of ordinary job references would allow the job-specific free list, dummy node, next-link array,
and reclamation protocol to disappear. Dependency counters and the execute-once CAS remain:
they govern execution, not storage lifetime. Clearing the completed job's delegate remains useful
because it releases captured references even when a handle still refers to the job.

This conclusion is specific to managed jobs. The same
[FixedSizeFreeList](../src/Nolt/Core/FixedSizeFreeList.cs) stores `QuadTree.Node` structs directly in
array slots, where it genuinely reuses object storage and provides stable indices. Splitting
these uses is preferable to imposing a single pooling policy on both.

### Returning pooled storage can retain an object graph

[JobSystem.JobHandle.sRemoveDependencies](../src/Nolt/Core/JobSystem.cs) returns a rented `Job[]`
without clearing it. [PhysicsSystem](../src/Nolt/Physics/PhysicsSystem.cs) similarly returns
constraint arrays, and [ContactConstraintManager](../src/Nolt/Physics/Constraints/ContactConstraintManager.cs)
returns an array whose elements contain body references.

`ArrayPool<T>.Return` leaves contents unchanged by default. A retained array can therefore keep
its referenced objects alive after the caller has finished with it. The policy must consider
structs containing references as well as class element types. Clear reference-containing arrays
on return, or establish a specific ownership policy that justifies retaining their contents.
Clearing costs should be included in measurements. See the
[ArrayPool return contract](https://learn.microsoft.com/en-us/dotnet/api/system.buffers.arraypool-1.return?view=net-10.0).

Actual object reuse has a separate hazard. A `JobHandle` may survive completion. Resetting its
underlying job for another operation would make that old handle observe a different job. GC
prevents premature reclamation; it does not prevent this logical use-after-return. Start with
ordinary managed job lifetime. Later reuse would require an explicit lease or generation-checked
handle design.

### Thread-local scratch storage is a scheduler decision

The [support-object pool](../src/Nolt/Physics/Collision/Shape/ConvexShape.cs) retains instances per
thread and marks storage available on release without clearing all stored objects. Some support
implementations retain shape references. Other caches, such as the body-pair reduction collector
and EPA builder, explicitly clear selected references on release. Their policies are not uniform.

Dedicated workers give a controlled worker population. Physics jobs submitted to the shared .NET
pool may visit additional threads over time, even when simultaneous execution is bounded. A
concurrency limit therefore does not bound the total number of thread-local caches populated.
External callers making collision queries can populate caches too.

For the shared-pool backend, evaluate explicitly leased scratch contexts with bounded retention.
Acquire a context for an execution scope, reset retained references when returning it, and account
for nested queries and callbacks. A single workspace per thread or worker is insufficient if a
callback re-enters collision detection while its outer workspace is live.

Keep memory policy specific to the data. The unmanaged contact map has fixed storage and
variable-sized records; `ConcurrentDictionary` is not an equivalent representation. The
[TempAllocator](../src/Nolt/Core/TempAllocator.cs) already exposes an allocation seam over native
storage. Its stack allocation/free order can span threads and relies on job dependencies rather
than internal locking. Every backend must preserve that ordering.

### Lock comments are not a substitute for tracing ownership

[SharedMutex](../src/Nolt/Port/SharedMutex.cs) and its entry in [types.json](types.json) justify an
ownerless lock by saying broad-phase preparation and finalization acquire and release it on
different jobs. The current `PhysicsSystem.Update` call sites instead acquire through
`LockModifications` before scheduling and release through `UnlockModifications` after waiting,
on the calling thread. Worker jobs inspect whether the lock is held.

That distinction makes `ReaderWriterLockSlim` a candidate for those paths, provided update-phase
assertions are separated from thread ownership. Its lock-held properties describe the calling
thread, and it requires the acquiring thread to release the lock. The current custom lock also
admits new readers while a writer waits, so writer starvation is a concern under sustained reads.
The framework's documented waiting-writer policy is relevant to that workload. See
[ReaderWriterLockSlim semantics](https://learn.microsoft.com/en-us/dotnet/api/system.threading.readerwriterlockslim?view=net-10.0).

There is nevertheless an explicit
[test of cross-thread release and repeated read acquisition](../tests/Nolt.Tests/Port/PortExtensionsTests.cs).
This is an existing port contract, not permission to substitute the lock globally. Audit public
callers, recursion and nested queries; preserve the contract or document and test an intentional
change. Update the mapping rationale alongside any implementation change.

### Framework primitives need semantic and cost comparisons

The port already uses `System.Threading.Lock`, `Interlocked`, `Volatile`, and `SpinWait`.
Modernization is mainly about the protocols surrounding them.

| Area | Candidate adaptation | Constraint |
| --- | --- | --- |
| Job queue | `ConcurrentQueue<Job>` and managed references | Decide capacity and backpressure explicitly; preserve execute-once behavior |
| Worker scheduling | Bounded dispatch through the .NET thread pool | Preserve the concurrency bound including caller participation; reconcile worker callbacks |
| Completion | `CountdownEvent` or a simpler completion protocol | Preserve dynamic child registration, ready-work notifications, and caller execution |
| Exclusive scopes | `Lock.EnterScope()` | Retain lock-order diagnostics where required |
| Shared locks | Audited `ReaderWriterLockSlim` adoption | Thread ownership, recursion and observable lock state differ |
| Semaphore | Initially retain the atomic wrapper | Its count can represent waiters; `SemaphoreSlim.CurrentCount` cannot |

The .NET 10 [ConcurrentQueue implementation](https://github.com/dotnet/runtime/blob/v10.0.0/src/libraries/System.Private.CoreLib/src/System/Collections/Concurrent/ConcurrentQueue.cs)
provides segmented ring buffers and separated head/tail state, but can allocate new segments.
The .NET 10 [SemaphoreSlim implementation](https://github.com/dotnet/runtime/blob/v10.0.0/src/libraries/System.Private.CoreLib/src/System/Threading/SemaphoreSlim.cs)
still locks during `Release`. Replacing the port's atomic fast path with it is not automatically
faster. Pin these implementation observations to the runtime version used for measurements.

There are smaller transformations in `Job.Execute` and `Job.Release`: an unconditional exchange
can replace the barrier-pointer CAS loop, and the explicit fence following an interlocked
decrement is redundant under the [.NET memory model](https://github.com/dotnet/runtime/blob/v10.0.0/docs/design/specs/Memory-model.md).
Publishing the done state or the barrier's single-writer read index with `Volatile.Write` requires
preserving their ownership invariants. These should be separate, reviewable rules rather than a
general replacement of interlocked operations.

## Boundaries for selecting an implementation

[PhysicsSystem.Update](../src/Nolt/Physics/PhysicsSystem.cs) already takes a `JobSystem` argument.
[JobSystemWithBarrier](../src/Nolt/Core/JobSystemWithBarrier.cs) allows allocation and execution to
change while retaining the barrier; deriving directly from `JobSystem` also permits a new barrier.
The performance sample currently chooses the concrete scheduler at construction in
[PerformanceTest.cs](../samples/PerformanceTest/PerformanceTest.cs).

Use that runtime boundary for comparing execution backends with a compatible job representation.
It does not fully isolate memory policy: reference counting and slot identity are in the shared
`Job` type, and the shared barrier invokes lifetime methods. A no-op `FreeJob` does not eliminate
that bookkeeping. Shared locks and collision scratch caches are outside this seam too.

Compile-time selection is useful when a variant changes fields, handles or lifetime machinery.
Prefer complete implementation files and a small number of supported profiles over independent
switches for every primitive. An illustrative future property is `NoltJobBackend=Ported` or
`NoltJobBackend=Managed`; it is not currently implemented. Select it consistently for the library,
tests and samples, and separate intermediate/output directories by profile to prevent stale
assemblies from contaminating comparisons.

The existing [build properties](../Directory.Build.props) provide a configuration precedent.
Keep backend configuration separate from generated `Port.Symbols.props`, which describes port
availability. A library compiled with one profile cannot be changed by a consuming application's
preprocessor symbols; distributable variants need an explicit packaging and compatibility policy.

Compile-time selection's primary value here is removing a whole representation and its supporting
code. It does not by itself establish a worthwhile performance gain from avoiding virtual calls.

## Contracts every backend must address

The job graph changes while it executes. Jobs may finish before barrier registration, and running
jobs may register children. Completion is not equivalent to waiting for an initial array of tasks.

Preserve or explicitly version the following contracts:

- Dependencies reach zero before execution, and each job executes at most once even when the
  caller and workers race to execute it. Completion publishes the job's writes.
- Registration cannot race completion into an early barrier return. A parent must register its
  children before publishing its own completion.
- The waiting caller can make progress with zero workers or stalled workers. It must not help
  unrelated work that could violate physics lock ordering.
- `GetMaxConcurrency` bounds simultaneous physics execution, including helping callers. Worker
  dispatch callbacks must not keep using step storage after that storage is released.
- Handles remain valid observers after completion. Capacity exhaustion, shutdown, worker restart,
  and jobs whose dependencies never resolve have explicit behavior.
- Thread initialization/exit callbacks, execution-context flow, and exception behavior are defined.
  The existing job body does not implement task-style exception aggregation; adding it also needs
  a policy for dependent jobs and cleanup.

The current `JobSystem` documentation also promises a start order. Work stealing is not FIFO;
even FIFO dequeue order does not guarantee actual start order across workers. Audit callers and
tests before promising equivalent ordering or narrowing that contract to dependency ordering.

`IThreadPoolWorkItem` with `UnsafeQueueUserWorkItem` can avoid a separate task/callback wrapper and
execution-context capture. The existing job delegate and captures still have their own allocation
cost. Direct submission does not impose a per-system concurrency limit. A bounded set of draining
callbacks is a candidate; parking many pool callbacks behind a semaphore is not the intended
design. See the [thread-pool API](https://learn.microsoft.com/en-us/dotnet/api/system.threading.threadpool.unsafequeueuserworkitem?view=net-10.0).

Likewise, [CountdownEvent](https://learn.microsoft.com/en-us/dotnet/standard/threading/countdownevent)
can support dynamic registration with an initial sentinel, but cannot replace the barrier's helping
loop by itself. Registration must not revive a count that has already reached zero. A future ready
queue could avoid repeatedly scanning blocked jobs, but must handle readiness and barrier
attachment in either order and notify the waiter without losing wakeups.

## Reproducibility as part of the architecture

[The translation conventions](conventions.md) deliberately require fidelity and prohibit ad hoc
modernization. Preserve that role. Express .NET adaptations as a distinct, versioned stage with
handwritten backend sources and explicit transformation rules.

The desired pipeline is:

```text
Pinned Jolt revision and translation configuration
    -> reviewed C# port snapshot
    -> ordered semantic transformations and versioned backend sources
    -> selected compilable variant
    -> contract tests, simulation comparisons and benchmarks
```

The current translation workflow includes model-assisted generation and repair. Pinning a model
name or prompt does not establish byte-identical regeneration. A committed, reviewed C# snapshot
is therefore an input artifact to the deterministic adaptation stage. Full upstream regeneration
remains a separate process whose changes must be reviewed and accepted before replaying adapters.

Keep the following properties distinct:

| Property | Evidence |
| --- | --- |
| Source reproducibility | Identical declared inputs produce identical transformed source and manifest |
| Build reproducibility | Pinned tools and inputs, deterministic build settings, controlled paths and outputs |
| Concurrency correctness | Contract tests, race tests and stress runs under multiple scheduling conditions |
| Simulation determinism | State hashes or established tolerances for a specified platform and configuration |
| Performance repeatability | Repeated comparable workloads with recorded hardware, runtime and GC settings |

None implies the others. Repeatable source generation does not prove a correct synchronization
protocol, and a scheduler change need not reproduce the same interleaving to preserve the required
simulation result.

### A reproducible adaptation manifest

Record the upstream revision, reviewed port revision and any input patch, translation configuration
hashes, handwritten backend revision, transformation version and ordered rule IDs. Include the
.NET SDK, Roslyn/package versions, target framework, language version, compilation symbols,
backend profile, input/output hashes, and validation commands. Reject missing or unexpected inputs.

Use stable relative paths and ordering. Keep timestamps and machine-specific paths out of generated
source and content hashes. Record environment details separately with benchmark results. SDK and
package pinning are part of the proposed workflow; `net10.0` and `LangVersion=latest` alone do not
pin the compiler.

For an upstream update, first accept the new port snapshot, then replay the same adapter rules.
A changed symbol or unsupported code shape must produce a diagnostic requiring a rule update,
not a partial or silently skipped migration. Archive the report with the resulting diff.

## Roslyn as the migration mechanism

Use a standalone Roslyn tool to load the project with its actual references and compilation
options. Resolve symbols and generic arguments rather than matching identifier text. This allows
rules to distinguish job reference counting from unrelated `Release` methods, follow aliases, and
leave `FixedSizeFreeList<QuadTree.Node>` intact. See the
[Roslyn semantic model](https://learn.microsoft.com/en-us/dotnet/csharp/roslyn-sdk/work-with-semantics).

Proposed modes are `audit` for inventory, `check` for applicability and drift detection, and `apply`
for reviewable output. These are future tool interfaces, not existing commands.

Each rule should specify its target symbols, preconditions, expected matches, transformation,
postconditions and supporting tests. For example, removing job reference counting requires that
the selected queue, barrier and handles already use managed lifetime and no capacity policy relies
on `FreeJob`. Deleting calls must not discard receiver or argument side effects. Rebind the
compilation between dependent passes and reject new errors.

The tool should produce a complete candidate in a separate output tree and publish it only after
validation. Preserve license headers and avoid unrelated formatting changes. Make in-place
migrations idempotent; for variant generation, regenerate from the immutable baseline and compare
outputs. Test both properties where those modes exist.

Conditional compilation needs separate analysis for each supported symbol set: inactive branches
are not semantically analyzed as active code in a single compilation. A successful transformation
with assertions disabled does not validate the assertion-enabled code.

Handwrite the queue/worker integration and lifetime protocol. Roslyn applies their consequences;
it cannot generally prove the absence of escaped aliases, deadlock, starvation, or lost wakeups.
Use analyzers to prevent forbidden patterns from returning after migration. If adaptation runs
during a build, use an explicit preprocessing step that selects generated inputs; ordinary source
generators add source rather than rewriting existing method bodies.

Update the port's executable knowledge alongside the changes: [types.json](types.json),
[contracts.json](contracts.json), [dispositions.json](dispositions.json), and the applicable
conventions. Keep baseline translation rules separate from profile-specific adaptations so a
regeneration does not undo the migration or modernize the baseline accidentally. Record deviations
using the existing [port log](log/) convention, including rule identity and validation evidence.

## Validation and adoption sequence

Start with an audit and a stable baseline. The existing
[job-system tests](../tests/Nolt.Tests/Core/JobSystemTest.cs) and
[thread-pool tests](../tests/Nolt.Tests/Hand/JobSystemThreadPoolTests.cs) cover useful cases including
dynamic children, zero workers, repeated execution, and stalled-worker slot reclamation. Share
behavioral tests across backends, while keeping implementation-specific capacity and lifecycle
expectations explicit. Do not weaken baseline tests to make a new backend pass.

Add focused coverage for registration/completion races, shutdown with pending dispatch callbacks,
maximum simultaneous execution, handle validity, and any revised exception or capacity contract.
For the transformer, test wrong overloads, aliases, unsupported shapes, side effects, symbol
configurations, idempotence, and repeated generation with matching hashes.

Compare these changes in sequence so their effects remain attributable:

1. Managed job ownership and framework queue with dedicated workers and the existing barrier.
2. Removal of residual reference counting in shared job/barrier code through explicit rules.
3. Bounded .NET-pool execution with an audited scratch-context policy.
4. Barrier readiness/completion redesign, then shared-lock changes as separate experiments.

Run supported assertion/precision configurations and representative JIT and Native AOT builds.
For physics parity, hold scene, seed, timestep and numerical configuration constant, and compare
results against the established determinism contract. Investigate changed hashes rather than
loosening expectations automatically.

Extend the performance sample to select runtime backends or build profiles and record them in
results. Use long runs with explicit warmup and repeated samples, covering small and large scenes,
different concurrency levels, nested queries, and competing application work on the shared pool.
Measure throughput and median/tail frame times alongside process-wide allocation rate, collection
counts, GC pauses, retained heap/native memory, and the number of threads that acquire scratch
caches. Per-caller allocation counters miss worker allocations.

Include repeated world creation/disposal and an idle phase to expose retained references and cache
growth. Controlled full collections may help retention investigations, but should not be inserted
into the timed throughput loop. Existing [performance revisit notes](perf-revisit.md) explain why
short timing runs are insufficient; revalidate their observations against the selected revision.

Promote a profile only after its contract, regeneration, simulation and performance checks pass.
Keep the versioned baseline available for comparison, and make every intentional departure from it
replayable from declared inputs.
