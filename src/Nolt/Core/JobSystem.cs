// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Buffers;

namespace Nolt;

/// <summary>
/// A class that allows units of work (Jobs) to be scheduled across multiple threads.
/// It allows dependencies between the jobs so that the jobs form a graph.
///
/// The pattern for using this class is:
///
///		// Create job system
///		JobSystem *job_system = new JobSystemThreadPool(...);
///
///		// Create some jobs
///		JobHandle second_job = job_system-&gt;CreateJob("SecondJob", Color::sRed, []() { ... }, 1); // Create a job with 1 dependency
///		JobHandle first_job = job_system-&gt;CreateJob("FirstJob", Color::sGreen, [second_job]() { ....; second_job.RemoveDependency(); }, 0); // Job can start immediately, will start second job when it's done
///		JobHandle third_job = job_system-&gt;CreateJob("ThirdJob", Color::sBlue, []() { ... }, 0); // This job can run immediately as well and can run in parallel to job 1 and 2
///
///		// Add the jobs to the barrier so that we can execute them while we're waiting
///		Barrier *barrier = job_system-&gt;CreateBarrier();
///		barrier-&gt;AddJob(first_job);
///		barrier-&gt;AddJob(second_job);
///		barrier-&gt;AddJob(third_job);
///		job_system-&gt;WaitForJobs(barrier);
///
///		// Clean up
///		job_system-&gt;DestroyBarrier(barrier);
///		delete job_system;
///
/// Jobs become eligible when their dependencies reach zero. Concurrent workers do not guarantee actual start order.
/// The waiting caller scans ready jobs in barrier insertion order.
///
/// If you want to implement your own job system, inherit from JobSystem and implement:
///
/// * JobSystem::GetMaxConcurrency - This should return the maximum number of jobs that can run in parallel.
/// * JobSystem::CreateJob - This should create a Job object and return it to the caller.
/// * JobSystem::FreeJob - This should free the memory associated with the job object. It is called by the Job destructor when it is Release()-ed for the last time.
/// * JobSystem::QueueJob/QueueJobs - These should store the job pointer in an internal queue to run immediately (dependencies are tracked internally, this function is called when the job can run).
/// The Job objects are reference counted and are guaranteed to stay alive during the QueueJob(s) call. If you store the job in your own data structure you need to call AddRef() to take a reference.
/// After the job has been executed you need to call Release() to release the reference. Make sure you no longer dereference the job pointer after calling Release().
///
/// JobSystem::Barrier is used to track the completion of a set of jobs. Jobs will be created by other jobs and added to the barrier while it is being waited on. This means that you cannot
/// create a dependency graph beforehand as the graph changes while jobs are running. Implement the following functions:
///
/// * Barrier::AddJob/AddJobs - Add a job to the barrier, any call to WaitForJobs will now also wait for this job to complete.
/// If you store the job in a data structure in the Barrier you need to call AddRef() on the job to keep it alive and Release() after you're done with it.
/// * Barrier::OnJobFinished - This function is called when a job has finished executing, you can use this to track completion and remove the job from the list of jobs to wait on.
///
/// The functions on JobSystem that need to be implemented to support barriers are:
///
/// * JobSystem::CreateBarrier - Create a new barrier.
/// * JobSystem::DestroyBarrier - Destroy a barrier.
/// * JobSystem::WaitForJobs - This is the main function that is used to wait for all jobs that have been added to a Barrier. WaitForJobs can execute jobs that have
/// been added to the barrier while waiting. It is not wise to execute other jobs that touch physics structures as this can cause race conditions and deadlocks. Please keep in mind that the barrier is
/// only intended to wait on the completion of the Jolt jobs added to it, if you scheduled any jobs in your engine's job system to execute the Jolt jobs as part of QueueJob/QueueJobs, you might still need
/// to wait for these in this function after the barrier is finished waiting.
///
/// An example implementation is JobSystemThreadPool. If you don't want to write the Barrier class you can also inherit from JobSystemWithBarrier.
/// </summary>
public abstract class JobSystem
{
	// class Job;

	/// <summary>
	/// A job handle contains a reference to a job. The job will be deleted as soon as there are no JobHandles.
	/// referring to the job and when it is not in the job queue / being processed.
	/// </summary>
	public class JobHandle
	{
		private Job? mBase;

		// Constructor
		// inline JobHandle()	= default;
		public JobHandle()
		{
		}

		/// <summary>
		/// Copy constructor, memberwise
		/// </summary>
		public JobHandle(JobHandle inRHS)
		{
			mBase = inRHS.mBase;
		}

		// Move constructor, a duplicate of the copy constructor once translated, so it is not declared
		// inline JobHandle(JobHandle &&inHandle) noexcept	: Ref<Job>(std::move(inHandle)) { }

		/// <summary>
		/// Constructor, only to be used by JobSystem
		/// </summary>
		internal JobHandle(Job inJob)
		{
			mBase = inJob;
		}

		// Assignment
		// inline JobHandle &	operator = (const JobHandle &inHandle)		= default;
		// inline JobHandle &	operator = (JobHandle &&inHandle) noexcept	= default;

		/// <summary>
		/// Check if this handle contains a job
		/// </summary>
		public bool IsValid()
		{
			return mBase != null;
		}

		/// <summary>
		/// Check if this job has finished executing
		/// </summary>
		public bool IsDone()
		{
			return mBase != null && mBase.IsDone();
		}

		/// <summary>
		/// Add to the dependency counter.
		/// </summary>
		public void AddDependency(int inCount = 1)
		{
			mBase.AddDependency(inCount);
		}

		/// <summary>
		/// Remove from the dependency counter. Job will start whenever the dependency counter reaches zero
		/// and if it does it is no longer valid to call the AddDependency/RemoveDependency functions.
		/// </summary>
		public void RemoveDependency(int inCount = 1)
		{
			mBase.RemoveDependencyAndQueue(inCount);
		}

		/// <summary>
		/// Remove a dependency from a batch of jobs at once, this can be more efficient than removing them one by one as it requires less locking
		/// </summary>
		public static void sRemoveDependencies(ReadOnlySpan<JobHandle> inHandles, int inCount = 1)
		{
#if JPH_PROFILE_ENABLED
			using var profile = new ProfileMeasurement("sRemoveDependencies");
#endif

			JPH.Assert(inHandles.Length > 0);

			// Get the job system, all jobs should be part of the same job system
			JobSystem job_system = inHandles[0].mBase.GetJobSystem();

			// Allocate a buffer to store the jobs that need to be queued
			Job[] jobs_to_queue = ArrayPool<Job>.Shared.Rent(inHandles.Length);
			try
			{
				int next_job = 0;

				// Remove the dependencies on all jobs
				for (int handle_index = 0, handle_end = inHandles.Length; handle_index < handle_end; ++handle_index)
				{
					JobHandle handle = inHandles[handle_index];
					Job job = handle.mBase;
					JPH.Assert(job.GetJobSystem() == job_system); // All jobs should belong to the same job system
					if (job.RemoveDependency(inCount))
						jobs_to_queue[next_job++] = job;
				}

				// If any jobs need to be scheduled, schedule them as a batch
				uint num_jobs_to_queue = (uint)next_job;
				if (num_jobs_to_queue != 0)
					job_system.QueueJobs(jobs_to_queue.AsSpan(0, (int)num_jobs_to_queue));
			}
			finally
			{
				ArrayPool<Job>.Shared.Return(jobs_to_queue, clearArray: true);
			}
		}

		/// <summary>
		/// Helper function to remove dependencies on a static array of job handles
		/// </summary>
		public static void sRemoveDependencies(ref StaticArray_cMaxConcurrency<JobHandle> inHandles, int inCount = 1)
		{
			sRemoveDependencies(inHandles.AsSpan(), inCount);
		}

		// Inherit the GetPtr function, only to be used by the JobSystem
		// using Ref<Job>::GetPtr;
		internal Job? GetPtr()
		{
			return mBase;
		}
	}

	/// <summary>
	/// A job barrier keeps track of a number of jobs and allows waiting until they are all completed.
	/// </summary>
	public abstract class Barrier
	{
		/// <summary>
		/// Add a job to this barrier
		/// Note that jobs can keep being added to the barrier while waiting for the barrier
		/// </summary>
		public abstract void AddJob(JobHandle inJob);

		/// <summary>
		/// Add multiple jobs to this barrier
		/// Note that jobs can keep being added to the barrier while waiting for the barrier
		/// </summary>
		public abstract void AddJobs(ReadOnlySpan<JobHandle> inHandles);

		// Job needs to be able to call OnJobFinished
		// friend class Job;

		// Destructor, you should call JobSystem::DestroyBarrier instead of destructing this object directly
		// virtual ~Barrier() = default;

		/// <summary>
		/// Called by a Job to mark that it is finished
		/// </summary>
		internal abstract void OnJobFinished(Job inJob);
	}

	// Main function of the job
	// using JobFunction = function<void()>;   (see Action at each use)

	// Destructor
	// virtual ~JobSystem() = default;

	/// <summary>
	/// Get maximum number of concurrently executing jobs
	/// </summary>
	public abstract int GetMaxConcurrency();

	/// <summary>
	/// Create a new job, the job is started immediately if inNumDependencies == 0 otherwise it starts when
	/// RemoveDependency causes the dependency counter to reach 0.
	/// </summary>
	public abstract JobHandle CreateJob(string inName, ColorArg inColor, Action inJobFunction, uint32 inNumDependencies = 0);

	/// <summary>
	/// Create a number of similar jobs, the jobs are started immediately if inNumDependencies == 0 otherwise they start when
	/// RemoveDependency causes the dependency counter to reach 0.
	/// </summary>
	public abstract void CreateJobs(string inName, ColorArg inColor, Action inJobFunction, Span<JobHandle> outJobs, uint32 inNumDependencies = 0);

	/// <summary>
	/// Create a new barrier, used to wait on jobs
	/// </summary>
	public abstract Barrier CreateBarrier();

	/// <summary>
	/// Destroy a barrier when it is no longer used. The barrier should be empty at this point.
	/// </summary>
	public abstract void DestroyBarrier(Barrier inBarrier);

	/// <summary>
	/// Wait for a set of jobs to be finished, note that only 1 thread can be waiting on a barrier at a time
	/// </summary>
	public abstract void WaitForJobs(Barrier inBarrier);

	/// <summary>
	/// A class that contains information for a single unit of work
	/// </summary>
	protected internal class Job
#if !NOLT_MANAGED_JOBS
		: IFreeListObjectIndex
#endif
	{
		/// <summary>
		/// Port: the job's slot in the FixedSizeFreeList that created it (the source finds it from the object's address)
		/// </summary>
#if !NOLT_MANAGED_JOBS
		private uint32 mFreeListObjectIndex = FixedSizeFreeList<Job>.cInvalidObjectIndex;
		uint32 IFreeListObjectIndex.FreeListObjectIndex { get => mFreeListObjectIndex; set => mFreeListObjectIndex = value; }
#endif

		/// <summary>
		/// Constructor
		/// </summary>
		public Job(string inJobName, ColorArg inColor, JobSystem inJobSystem, Action inJobFunction, uint32 inNumDependencies)
		{
			mJobFunction = inJobFunction;
#if JPH_PROFILE_ENABLED
			mJobName = inJobName;
			mColor = inColor;
#endif // defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
			mJobSystem = inJobSystem;
			Volatile.Write(ref mNumDependencies, inNumDependencies);
		}

		/// <summary>
		/// Get the jobs system to which this job belongs
		/// </summary>
		public JobSystem GetJobSystem()
		{
			return mJobSystem;
		}

		/// <summary>
		/// Add or release a reference to this object
		/// </summary>
#if !NOLT_MANAGED_JOBS
		public void AddRef(uint inCount = 1)
		{
			// Adding a reference can use relaxed memory ordering
			Interlocked.Add(ref mReferenceCount, inCount);
		}

		public void Release()
		{
			// Releasing a reference must use release semantics...
			if (Interlocked.Add(ref mReferenceCount, unchecked((uint)(-1))) + 1 == 1)
			{
				// ... so that we can use acquire to ensure that we see any updates from other threads that released a ref before freeing the job
				// atomic_thread_fence(memory_order_acquire);
				Interlocked.MemoryBarrier();
				mJobSystem.FreeJob(this);
			}
		}

#endif

		/// <summary>
		/// Add to the dependency counter.
		/// </summary>
		public void AddDependency(int inCount)
		{
#if JPH_ENABLE_ASSERTS
			uint old_value = Interlocked.Add(ref mNumDependencies, (uint)inCount) - (uint)inCount;
			JPH.Assert(old_value > 0 && old_value != cExecutingState && old_value != cDoneState, "Job is queued, running or done, it is not allowed to add a dependency to a running job");
#else
			Interlocked.Add(ref mNumDependencies, (uint)inCount);
#endif
		}

		/// <summary>
		/// Remove from the dependency counter. Returns true whenever the dependency counter reaches zero
		/// and if it does it is no longer valid to call the AddDependency/RemoveDependency functions.
		/// </summary>
		public bool RemoveDependency(int inCount)
		{
			uint old_value = Interlocked.Add(ref mNumDependencies, unchecked((uint)(-inCount))) + (uint)inCount;
			JPH.Assert(old_value != cExecutingState && old_value != cDoneState, "Job is running or done, it is not allowed to add a dependency to a running job");
			uint new_value = old_value - (uint)inCount;
			JPH.Assert(old_value > new_value, "Test wrap around, this is a logic error");
			return new_value == 0;
		}

		/// <summary>
		/// Remove from the dependency counter. Job will be queued whenever the dependency counter reaches zero
		/// and if it does it is no longer valid to call the AddDependency/RemoveDependency functions.
		/// </summary>
		public void RemoveDependencyAndQueue(int inCount)
		{
			if (RemoveDependency(inCount))
				mJobSystem.QueueJob(this);
		}

		/// <summary>
		/// Set the job barrier that this job belongs to and returns false if this was not possible because the job already finished
		/// </summary>
		public bool SetBarrier(Barrier inBarrier)
		{
			// Acquire on failure so that, if the job already finished, the caller sees all side effects of the job function
			object? barrier = null;
			if (PortAtomic.CompareExchange(ref mBarrier, ref barrier, inBarrier))
				return true;
			JPH.Assert(barrier == cBarrierDoneState, "A job can only belong to 1 barrier");
			return false;
		}

		/// <summary>
		/// Run the job function, returns the number of dependencies that this job still has or cExecutingState or cDoneState
		/// </summary>
		public uint Execute()
		{
			// Transition job to executing state
			uint state = 0; // We can only start running with a dependency counter of 0
			if (!PortAtomic.CompareExchange(ref mNumDependencies, ref state, cExecutingState))
				return state; // state is updated by compare_exchange_strong to the current value

			// Run the job function
			{
#if JPH_PROFILE_ENABLED
				using var profile = new ProfileMeasurement(mJobName, mColor.GetUInt32());
#endif
				mJobSystem.ExecuteJobFunction(mJobFunction);
			}

			// Clear the job function. It is a lambda with captured state that we want to destruct in a controlled fashion.
			// If we release it after notifying the barrier then that state might access deleted data.
			mJobFunction = null;

			// Fetch the barrier pointer and exchange it for the done state, so we're sure that no barrier gets set after we want to call the callback
#if NOLT_MANAGED_JOBS
			// DN003: the exchange is unconditional; a retrying CAS adds no ownership check.
			object? barrier = Interlocked.Exchange(ref mBarrier, cBarrierDoneState);
#else
			object? barrier = Volatile.Read(ref mBarrier);
			for (;;)
			{
				// Acquire to pair with the release in SetBarrier, release so that a failing SetBarrier sees the side effects of the job function
				if (PortAtomic.CompareExchange(ref mBarrier, ref barrier, cBarrierDoneState))
					break;
			}
#endif
			JPH.Assert(barrier != cBarrierDoneState);

			// Mark job as done, release so that a thread that sees the done state through IsDone also sees the side effects of the job function
#if NOLT_MANAGED_JOBS
			// DN004: only the execute-once CAS winner can publish completion.
			JPH.Assert(Volatile.Read(ref mNumDependencies) == cExecutingState);
			Volatile.Write(ref mNumDependencies, cDoneState);
#else
			state = cExecutingState;
			PortAtomic.CompareExchange(ref mNumDependencies, ref state, cDoneState);
			JPH.Assert(state == cExecutingState);
#endif

			// Notify the barrier after we've changed the job to the done state so that any thread reading the state after receiving the callback will see that the job has finished
			if (barrier != null)
				((Barrier)barrier).OnJobFinished(this);

			return cDoneState;
		}

		/// <summary>
		/// Test if the job can be executed
		/// </summary>
		public bool CanBeExecuted()
		{
			return Volatile.Read(ref mNumDependencies) == 0;
		}

		/// <summary>
		/// Test if the job finished executing. If this returns true, the side effects of the job function are visible to the calling thread.
		/// </summary>
		public bool IsDone()
		{
			return Volatile.Read(ref mNumDependencies) == cDoneState;
		}

#if JPH_PROFILE_ENABLED
		/// <summary>
		/// Get the name of the job
		/// </summary>
		public string GetName()
		{
			return mJobName;
		}
#endif // defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)

		/// <summary>Value of mNumDependencies when job is executing</summary>
		public const uint cExecutingState = 0xe0e0e0e0;

		/// <summary>Value of mNumDependencies when job is done executing</summary>
		public const uint cDoneState = 0xd0d0d0d0;

		/// <summary>Value to use when the barrier has been triggered</summary>
		public static readonly object cBarrierDoneState = new object();

		// Main job function (first member because it fills an entire cache line)
		private Action mJobFunction;
#if JPH_PROFILE_ENABLED
		private string mJobName; // Name of the job
		private Color mColor; // Color of the job in the profiler
#endif // defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
		private JobSystem mJobSystem; // The job system we belong to
		private object? mBarrier = null; // Barrier that this job is associated with (is a Barrier pointer)
#if !NOLT_MANAGED_JOBS
		private uint mReferenceCount = 0; // Amount of JobHandles pointing to this job
#endif
		private uint mNumDependencies; // Amount of jobs that need to complete before this job can run
	}

	/// <summary>
	/// Adds a job to the job queue
	/// </summary>
	protected abstract void QueueJob(Job inJob);

	/// <summary>
	/// Adds a number of jobs at once to the job queue
	/// </summary>
	protected abstract void QueueJobs(Span<Job> inJobs);

	/// <summary>
	/// Frees a job
	/// </summary>
#if !NOLT_MANAGED_JOBS
	protected abstract void FreeJob(Job inJob);
#endif

	// Managed backends bound actual delegate execution, including barrier helping callers.
	protected virtual void ExecuteJobFunction(Action inFunction) => inFunction();
}

// using JobHandle = JobSystem::JobHandle;   (project-wide alias, kept as the name JobHandle)
