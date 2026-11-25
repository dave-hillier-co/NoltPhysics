// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Implementation of a JobSystem without threads, runs jobs as soon as they are added
/// </summary>
public sealed class JobSystemSingleThreaded : JobSystem
{
	// Constructor
	public JobSystemSingleThreaded(uint inMaxJobs)
	{
		Init(inMaxJobs);
	}

	/// <summary>
	/// Initialize the job system
	/// @param inMaxJobs Max number of jobs that can be allocated at any time
	/// </summary>
	public void Init(uint inMaxJobs)
	{
		mJobs.Init(inMaxJobs, inMaxJobs);
	}

	// See JobSystem
	public override int GetMaxConcurrency()
	{
		return 1;
	}

	// PORT-TODO(type): JobFunction is not in the brief's type map or struct-or-class table, so its passing mode is unknown
	// See JobSystem
	public override JobHandle CreateJob(string inJobName, ColorArg inColor, JobFunction inJobFunction, uint32 inNumDependencies = 0)
	{
		// Construct an object
		uint32 index = mJobs.ConstructObject(new Job(inJobName, inColor, this, inJobFunction, inNumDependencies));
		JPH.Assert(index != FixedSizeFreeList<Job>.cInvalidObjectIndex);
		Job job = mJobs.Get(index);

		// Construct handle to keep a reference, the job is queued below and will immediately complete
		JobHandle handle = new JobHandle(job);

		// If there are no dependencies, queue the job now
		if (inNumDependencies == 0)
			QueueJob(job);

		// Return the handle
		return handle;
	}

	// PORT-TODO(type): JobFunction is not in the brief's type map or struct-or-class table, so its passing mode is unknown
	// See JobSystem
	public override void CreateJobs(string inName, ColorArg inColor, JobFunction inJobFunction, Span<JobHandle> outJobs, uint32 inNumDependencies = 0)
	{
		for (uint32 i = 0; i < (uint32)outJobs.Length; ++i)
			outJobs[i] = CreateJob(inName, inColor, inJobFunction, inNumDependencies);
	}

	// See JobSystem
	public override Barrier CreateBarrier()
	{
		return mDummyBarrier;
	}

	// See JobSystem
	public override void DestroyBarrier(Barrier inBarrier)
	{
		// There's nothing to do here, the barrier is just a dummy
	}

	// See JobSystem
	public override void WaitForJobs(Barrier inBarrier)
	{
		// There's nothing to do here, the barrier is just a dummy, we just execute the jobs immediately
	}

	/// <summary>
	/// Dummy implementation of Barrier, all jobs are executed immediately
	/// </summary>
	protected class BarrierImpl : Barrier
	{
		// See Barrier
		public override void AddJob(JobHandle inJob)
		{
			/* We don't need to track jobs */
		}

		// See Barrier
		public override void AddJobs(ReadOnlySpan<JobHandle> inHandles)
		{
			/* We don't need to track jobs */
		}

		/// <summary>
		/// Called by a Job to mark that it is finished
		/// </summary>
		protected override void OnJobFinished(Job inJob)
		{
			/* We don't need to track jobs */
		}
	}

	// See JobSystem
	protected override void QueueJob(Job inJob)
	{
		inJob.Execute();
	}

	// See JobSystem
	protected override void QueueJobs(Span<Job> inJobs)
	{
		for (uint i = 0; i < (uint)inJobs.Length; ++i)
			QueueJob(inJobs[i]);
	}

	// See JobSystem
	protected override void FreeJob(Job inJob)
	{
		mJobs.DestructObject(inJob);
	}

	/// <summary>
	/// Shared barrier since the barrier implementation does nothing
	/// </summary>
	protected BarrierImpl mDummyBarrier = new BarrierImpl();

	// using AvailableJobs = FixedSizeFreeList<Job>;

	/// <summary>
	/// Array of jobs (fixed size)
	/// </summary>
	protected FixedSizeFreeList<Job> mJobs = new FixedSizeFreeList<Job>();
}
