// Compiled once the job system units it builds on are ported: see port/symbols.json.
#if NOLT_HAS_JobSystemThreadPool && !NOLT_MANAGED_JOBS
// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

// Hand-written port of Jolt/Core/JobSystemThreadPool.h and .cpp.
//
// The job queue is the source's Michael-Scott queue with tagged (index, count) pointers, kept lock free. Three things
// in the source depend on C++ memory behaviour that managed objects in FixedSizeFreeList<Node> do not give, and are
// changed here (each is marked "Port:" where it happens):
//
// 1. Next links. The source reads Node::mNext through an index that may name a node that was freed or freed and
//    reused, relying on the slot being the same memory. In FixedSizeFreeList a freed class slot is null and a reused
//    slot holds a different object, so a CAS on the old object's mNext would not be seen through the slot. The links
//    are therefore kept in mNext, a uint64 array indexed by node index that lives as long as the free list, which is
//    exactly the memory the source relies on. Node has no mNext member.
//
// 2. The creator's reference. In the source the JobHandle returned by CreateJob (or held in a lambda capture or an
//    array) owns a reference to the job. In the port JobHandle is a plain reference and counts nothing (Ref<T> maps to
//    a plain reference), so between RemoveDependency reaching zero and QueueJob taking the queue's references, a
//    barrier could execute the job, drop the only reference and free the slot, and QueueJob would then link a freed
//    (possibly reused) index into the queue. AllocateJob therefore takes one reference on behalf of the creator, and
//    QueueJob/QueueJobs drop it once the job has been queued. A job that is never queued (dependencies never reach
//    zero) keeps its slot; in the source it is freed when the last handle goes away.
//
// 3. A reference count that comes back from zero. Barrier::AddJob calls SetBarrier and then AddRef; in the source the
//    caller's handle keeps the count above zero in between. Here, once QueueJob has dropped the creator's reference,
//    the job can finish and drop to zero (and be freed) between those two calls, and the barrier then takes a
//    reference to a freed job and releases it again later, calling FreeJob a second time. The same happens to a job
//    queued while there are no worker threads: QueueJob drops the creator's reference before a barrier has picked
//    the job up. FreeJob is therefore idempotent per job (Node::mFreed): only the first call returns the slot.
//
// A job object is never reused: every allocation constructs a new Node, so a freed job stays a valid object for as
// long as anything refers to it, and its slot index is never used again once mFreed is set. A JobHandle (or a
// barrier) that outlives the job's slot sees the same job it saw before, as it would through a reference in the
// source.

using System.Buffers;

namespace Nolt;

/// <summary>
/// Implementation of a JobSystem using a thread pool
///
/// Note that this is considered an example implementation. It is expected that when you integrate
/// the physics engine into your own project that you'll provide your own implementation of the
/// JobSystem built on top of whatever job system your project uses.
/// </summary>
public sealed class JobSystemThreadPool : JobSystemWithBarrier
{
	/// <summary>
	/// Creates a thread pool.
	/// @see JobSystemThreadPool::Init
	/// </summary>
	public JobSystemThreadPool(uint inMaxJobs, uint inMaxBarriers, int inNumThreads = -1)
	{
		Init(inMaxJobs, inMaxBarriers, inNumThreads);
	}

	public JobSystemThreadPool()
	{
	}

	// Port: the destructor. It overrides the base Dispose so that disposing through a JobSystemWithBarrier reference also stops the threads.
	public override void Dispose()
	{
		// Stop all worker threads
		StopThreads();

		base.Dispose();
	}

	// Functions to call when a thread is initialized or exits, must be set before calling Init()
	// using InitExitFunction = function<void(int)>;   (Action<int> at each use)
	public void SetThreadInitFunction(Action<int> inInitFunction)
	{
		mThreadInitFunction = inInitFunction;
	}

	public void SetThreadExitFunction(Action<int> inExitFunction)
	{
		mThreadExitFunction = inExitFunction;
	}

	/// <summary>
	/// Initialize the thread pool
	/// @param inMaxJobs Max number of jobs that can be allocated at any time (note that the actual number of jobs that can be queued is inMaxJobs - 1 because the queue always contains a dummy node)
	/// @param inMaxBarriers Max number of barriers that can be allocated at any time
	/// @param inNumThreads Number of threads to start (the number of concurrent jobs is 1 more because the main thread will also run jobs while waiting for a barrier to complete). Use -1 to auto detect the amount of CPU's.
	/// </summary>
	public void Init(uint inMaxJobs, uint inMaxBarriers, int inNumThreads = -1)
	{
		base.Init(inMaxBarriers);

		// Init freelist of jobs
		mJobs.Init(inMaxJobs, inMaxJobs);

		// Port: the next links of all nodes (see the file header), the null pointer until a node is first queued
		mNext = new uint64[inMaxJobs];
		for (uint i = 0; i < inMaxJobs; ++i)
			Volatile.Write(ref mNext[i], sMakePointer(cNullIndex, 0));

		// Start the worker threads
		StartThreads(inNumThreads);
	}

	// See JobSystem
	public override int GetMaxConcurrency()
	{
		return mThreads.Count + 1;
	}

	public override JobHandle CreateJob(string inName, ColorArg inColor, Action inJobFunction, uint32 inNumDependencies = 0)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("CreateJob");
#endif

		Job job = AllocateJob(inName, inColor, inJobFunction, inNumDependencies);

		// Construct handle to keep a reference, the job is queued below and may immediately complete
		JobHandle handle = new JobHandle(job);

		// If there are no dependencies, queue the job now
		if (inNumDependencies == 0)
			QueueJob(job);

		// Return the handle
		return handle;
	}

	public override void CreateJobs(string inName, ColorArg inColor, Action inJobFunction, Span<JobHandle> outJobs, uint32 inNumDependencies = 0)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("CreateJobs");
#endif

		uint32 inNumJobs = (uint32)outJobs.Length;

		// Port: the source reinterprets outJobs as Job ** for QueueJobs (a JobHandle is a single Job pointer); here the jobs are also kept in a pooled array
		Job[] jobs = ArrayPool<Job>.Shared.Rent((int)inNumJobs);
		try
		{
			for (uint32 i = 0; i < inNumJobs; ++i)
			{
				Job job = AllocateJob(inName, inColor, inJobFunction, inNumDependencies);
				outJobs[(int)i] = new JobHandle(job);
				jobs[i] = job;
			}

			// If there are no dependencies, queue the jobs now
			if (inNumDependencies == 0)
			{
				// static_assert(sizeof(JobHandle) == sizeof(Job *));
				QueueJobs(jobs.AsSpan(0, (int)inNumJobs));
			}
		}
		finally
		{
			ArrayPool<Job>.Shared.Return(jobs, true);
		}
	}

	/// <summary>
	/// Change the max concurrency after initialization
	/// </summary>
	public void SetNumThreads(int inNumThreads)
	{
		StopThreads();
		StartThreads(inNumThreads);
	}

	// See JobSystem
	protected override void QueueJob(Job inJob)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("QueueJob");
#endif

		// If we have no worker threads, we can't queue the job either. We assume in this case that the job will be added to a barrier and that the barrier will execute the job when it's Wait() function is called.
		if (mThreads.Count == 0)
		{
			// Port: drop the creator's reference taken in AllocateJob. The job may be freed here, before it has run; a barrier that executes it later brings the count back from zero (see the file header)
			inJob.Release();
			return;
		}

		Enqueue(inJob);

		// Wake up thread
		mSemaphore.Release();

		// Port: the queue holds its own references now, drop the creator's reference taken in AllocateJob (see the file header)
		inJob.Release();
	}

	protected override void QueueJobs(Span<Job> inJobs)
	{
		uint inNumJobs = (uint)inJobs.Length;

		// If no jobs are scheduled, do nothing
		if (inNumJobs == 0)
			return;

#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("QueueJobs");
#endif

		// If we have no worker threads, we can't queue the job either. We assume in this case that the job will be added to a barrier and that the barrier will execute the job when it's Wait() function is called.
		if (mThreads.Count == 0)
		{
			// Port: drop the creator's references taken in AllocateJob, as in QueueJob
			foreach (Job job in inJobs)
				job.Release();
			return;
		}

		foreach (Job job in inJobs)
			Enqueue(job);

		// Wake up threads
		mSemaphore.Release(Math.Min(inNumJobs, (uint)mThreads.Count));

		// Port: the queue holds its own references now, drop the creator's references taken in AllocateJob (see the file header)
		foreach (Job job in inJobs)
			job.Release();
	}

	protected override void FreeJob(Job inJob)
	{
		Node node = (Node)inJob;

		// Port: the reference count of a job can come back from zero, so FreeJob can be called twice for the same job; only the first call returns the slot (see the file header)
		if (Interlocked.Exchange(ref node.mFreed, 1) != 0)
			return;

		mJobs.DestructObject(node);
	}

	/// <summary>
	/// A job that is also a node of the queue. The queue is a Michael-Scott multi producer multi consumer queue.
	/// See 'Simple, Fast, and Practical Non-Blocking and Blocking Concurrent Queue Algorithms'.
	/// Pointers are stored as an index in mJobs combined with a modification count (to prevent the ABA problem) packed in a uint64.
	/// </summary>
	private class Node : Job
	{
		public Node(string inJobName, ColorArg inColor, JobSystem inJobSystem, Action inJobFunction, uint32 inNumDependencies)
			: base(inJobName, inColor, inJobSystem, inJobFunction, inNumDependencies)
		{
			// Port: the source atomically initialises mNext to 0 here to work around a TSAN false positive when a freed node is recycled.
			// The next links live in JobSystemThreadPool.mNext, which is never constructed or destructed with the node, so there is nothing to initialise.
		}

		// Port: atomic<uint64> mNext (index to the next node in the queue and counter) is JobSystemThreadPool.mNext[node index], see the file header

		/// <summary>
		/// Port: 1 once FreeJob has returned this job's slot, see FreeJob and the file header
		/// </summary>
		public int mFreed;
	}

	private const uint32 cNullIndex = 0xffffffff;

	private static uint64 sMakePointer(uint32 inIndex, uint32 inCount)
	{
		return ((uint64)inCount << 32) | inIndex;
	}

	private static uint32 sGetIndex(uint64 inPointer)
	{
		return (uint32)inPointer;
	}

	private static uint32 sGetCount(uint64 inPointer)
	{
		return (uint32)(inPointer >> 32);
	}

	/// <summary>
	/// Allocate a job
	/// </summary>
	private Job AllocateJob(string inName, ColorArg inColor, Action inJobFunction, uint32 inNumDependencies)
	{
		// Loop until we can get a job from the free list
		// WARNING: If this loops forever, then inMaxJobs in the Init function is too low and needs to be increased
		uint32 index;
		bool reported = false;
		for (;;)
		{
			index = mJobs.ConstructObject(new Node(inName, inColor, this, inJobFunction, inNumDependencies));
			if (index != FixedSizeFreeList<Node>.cInvalidObjectIndex)
				break;

			// Jobs that have finished executing (e.g. by a barrier) remain in the queue until a worker thread removes them.
			// If the worker threads don't get scheduled, the queue could grow until we run out of jobs, so free the finished jobs at the front of the queue now.
			bool freed_jobs = false;
			for (Job job = Dequeue(true); job != null; job = Dequeue(true))
			{
				job.Release(); // The job has already executed, so we only need to release the reference that was taken in Enqueue
				freed_jobs = true;
			}
			if (freed_jobs)
				continue; // Try to allocate a job again, maybe we can now get one

			// Report the stall once, if this happens often, consider increasing inMaxJobs in the Init function
			if (!reported)
			{
				Trace("JobSystemThreadPool: No jobs available, stalling! If this happens regularly consider increasing inMaxJobs in the Init function.");
				reported = true;
			}

			// Wake up all threads so that they can execute and free the jobs that are in the queue
			if (mThreads.Count != 0)
				mSemaphore.Release((uint)mThreads.Count);

			Thread.Sleep(TimeSpan.FromTicks(1000)); // 100 microseconds
		}

		Node node = mJobs.Get(index);

		// Port: the reference that the creator's JobHandle holds in the source, dropped by QueueJob/QueueJobs (see the file header)
		node.AddRef();

		return node;
	}

	/// <summary>
	/// Add a job to the queue
	/// </summary>
	private void Enqueue(Job inJob)
	{
		Node node = (Node)inJob;
		uint32 node_index = mJobs.GetObjectIndex(node);
		Assert(node_index != FixedSizeFreeList<Node>.cInvalidObjectIndex);

		// Add references to the job: one for the queue (held until the node is no longer the dummy node) and one for the thread that will execute it
		node.AddRef(2);

		// Set the next pointer to null, the count must be different from any previous use of this node
		Volatile.Write(ref mNext[node_index], sMakePointer(cNullIndex, sGetCount(Volatile.Read(ref mTail))));

		for (;;)
		{
			uint64 tail = Volatile.Read(ref mTail);
			ref uint64 tail_node_next = ref mNext[sGetIndex(tail)]; // Port: tail_node.mNext
			uint64 next = Volatile.Read(ref tail_node_next); // Node could be deleted but since the next links outlive the nodes, the memory is still accessible
			if (tail == Volatile.Read(ref mTail)) // Are tail and next consistent?
			{
				if (sGetIndex(next) == cNullIndex) // Was tail pointing to the last node?
				{
					// Try to link the node at the end of the list
					if (PortAtomic.CompareExchange(ref tail_node_next, ref next, sMakePointer(node_index, sGetCount(next) + 1)))
					{
						// Enqueue is done, try to swing tail to the inserted node
						PortAtomic.CompareExchange(ref mTail, ref tail, sMakePointer(node_index, sGetCount(tail) + 1));
						return;
					}
				}
				else
				{
					// Tail was not pointing to the last node, try to swing it to the next node
					PortAtomic.CompareExchange(ref mTail, ref tail, sMakePointer(sGetIndex(next), sGetCount(tail) + 1));
				}
			}
		}
	}

	/// <summary>
	/// Take a job from the queue, returns nullptr when the queue is empty. The caller must Release() the returned job after executing it.
	/// If inOnlyIfDone is true, it will also return nullptr when the first job in the queue has not finished executing yet.
	/// </summary>
	private Job Dequeue(bool inOnlyIfDone = false)
	{
		for (;;)
		{
			uint64 head = Volatile.Read(ref mHead);
			uint64 tail = Volatile.Read(ref mTail);
			uint64 next = Volatile.Read(ref mNext[sGetIndex(head)]); // Node could be deleted but since the next links outlive the nodes, the memory is still accessible
			if (inOnlyIfDone && sGetIndex(next) != cNullIndex)
			{
				// Port: next could be stale, so its slot can be empty (null) or hold a different job; an empty slot is treated as not done
				Node next_node = mJobs.Get(sGetIndex(next));
				if (next_node == null || !next_node.IsDone())
					return null; // First job in the queue has not finished yet (next could be stale, in which case we stop early, which is harmless)
			}
			if (head == Volatile.Read(ref mHead)) // Are head, tail and next consistent?
			{
				if (sGetIndex(head) == sGetIndex(tail)) // Is queue empty or tail falling behind?
				{
					if (sGetIndex(next) == cNullIndex)
						return null; // Queue is empty

					// Tail is falling behind, try to advance it
					PortAtomic.CompareExchange(ref mTail, ref tail, sMakePointer(sGetIndex(next), sGetCount(tail) + 1));
				}
				else
				{
					// Try to swing head to the next node, this makes it the new dummy node
					if (PortAtomic.CompareExchange(ref mHead, ref head, sMakePointer(sGetIndex(next), sGetCount(head) + 1)))
					{
						// This node is no longer in the queue so we can release the queue's reference to it
						mJobs.Get(sGetIndex(head)).Release();

						// The caller owns the other reference to the job that was taken in Enqueue
						// (Port: the slot is read after the release above; it belongs to next, which the queue and the caller still hold, so it is not null)
						return mJobs.Get(sGetIndex(next));
					}
				}
			}
		}
	}

	/// <summary>
	/// Start/stop the worker threads
	/// </summary>
	private void StartThreads(int inNumThreads)
	{
		// Auto detect number of threads
		if (inNumThreads < 0)
			inNumThreads = Environment.ProcessorCount - 1;

		// If no threads are requested we're done
		if (inNumThreads == 0)
			return;

		// Don't quit the threads
		Volatile.Write(ref mQuit, false);

		// Reset the queue: create the dummy node that is the only node in the queue, the queue holds a reference to it
		uint32 dummy_index = mJobs.ConstructObject(new Node("Dummy", Color.sBlack, this, null, 0));
		Node dummy = mJobs.Get(dummy_index);
		dummy.AddRef();
		Volatile.Write(ref mNext[dummy_index], sMakePointer(cNullIndex, 0));
		uint64 dummy_pointer = sMakePointer(mJobs.GetObjectIndex(dummy), 0);
		Volatile.Write(ref mHead, dummy_pointer);
		Volatile.Write(ref mTail, dummy_pointer);

		// Start running threads
		Assert(mThreads.Count == 0);
		mThreads.Capacity = inNumThreads;
		for (int i = 0; i < inNumThreads; ++i)
		{
			int thread_index = i;

			// Port: background threads, so that a pool that is never disposed does not keep the process alive (a C++ program would run the destructor)
			Thread t = new Thread(() => ThreadMain(thread_index));
			t.IsBackground = true;
			mThreads.Add(t);
			t.Start();
		}
	}

	private void StopThreads()
	{
		if (mThreads.Count == 0)
			return;

		// Signal threads that we want to stop and wake them up
		Volatile.Write(ref mQuit, true);
		mSemaphore.Release((uint)mThreads.Count);

		// Wait for all threads to finish
		foreach (Thread t in mThreads)
			if (t.IsAlive)
				t.Join();

		// Delete all threads
		mThreads.Clear();

		// Ensure that there are no lingering jobs in the queue
		ExecuteJobs();

		// Destruct the dummy job
		uint64 dummy = Volatile.Read(ref mTail);
		mJobs.DestructObject(sGetIndex(dummy));
	}

	/// <summary>
	/// Entry point for a thread
	/// </summary>
	private void ThreadMain(int inThreadIndex)
	{
		// Name the thread
		string name = "Worker " + (inThreadIndex + 1).ToString(System.Globalization.CultureInfo.InvariantCulture);
		Thread.CurrentThread.Name = name;

		// Enable floating point exceptions
		using var enable_exceptions = new FPExceptionsEnable();

		// JPH_PROFILE_THREAD_START(name);

		// Call the thread init function
		mThreadInitFunction(inThreadIndex);

		while (!Volatile.Read(ref mQuit))
		{
			// Wait for jobs
			mSemaphore.Acquire();

			ExecuteJobs();
		}

		// Call the thread exit function
		mThreadExitFunction(inThreadIndex);

		// JPH_PROFILE_THREAD_END();
	}

	/// <summary>
	/// Execute all jobs in the queue
	/// </summary>
	private void ExecuteJobs()
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("Executing Jobs");
#endif

		for (Job job = Dequeue(); job != null; job = Dequeue())
		{
			// Execute the associated job
			job.Execute();
			job.Release();
		}
	}

	/// <summary>
	/// Functions to call when initializing or exiting a thread
	/// </summary>
	private Action<int> mThreadInitFunction = (int _) => { };
	private Action<int> mThreadExitFunction = (int _) => { };

	/// <summary>
	/// Array of jobs (fixed size)
	/// </summary>
	// using AvailableJobs = FixedSizeFreeList<Node>;
	private FixedSizeFreeList<Node> mJobs = new FixedSizeFreeList<Node>();

	/// <summary>
	/// Port: Node::mNext of every node, indexed by node index (see the file header)
	/// </summary>
	private uint64[] mNext;

	/// <summary>
	/// Threads running jobs
	/// </summary>
	private List<Thread> mThreads = new List<Thread>();

	// Head and tail of the queue, these are index + counters (see sMakePointer)
	// Port: alignas(JPH_CACHE_LINE_SIZE) on both, expressed as a padded block (see Port/CacheLine.cs)
	private struct HeadTail_Block
	{
		private CacheLineBytes mPadding0;
		public uint64 mHead;
		private CacheLineBytes mPadding1;
		public uint64 mTail;
		private CacheLineBytes mPadding2;
	}

	private HeadTail_Block mHeadTail;
	private ref uint64 mHead => ref mHeadTail.mHead;
	private ref uint64 mTail => ref mHeadTail.mTail;

	/// <summary>
	/// Semaphore used to signal worker threads that there is new work
	/// </summary>
	private Semaphore mSemaphore = new Semaphore();

	/// <summary>
	/// Boolean to indicate that we want to stop the job system
	/// </summary>
	private bool mQuit = false;
}
#endif
