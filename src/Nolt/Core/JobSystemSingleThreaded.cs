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
	public JobSystemSingleThreaded(uint maxJobs)
	{
		Init(maxJobs);
	}

	/// <summary>
	/// Initialize the job system
	/// @param inMaxJobs Max number of jobs that can be allocated at any time
	/// </summary>
	public void Init(uint maxJobs)
	{
	}

	// See JobSystem
	public override int GetMaxConcurrency() => 1;

	// See JobSystem
	public override JobHandle CreateJob(string jobName, ColorArg color, Action jobFunction, uint32 numDependencies = 0)
	{
		Job job = new(jobName, color, this, jobFunction, numDependencies);

		// Construct the handle, the job is queued below and will immediately complete
		JobHandle handle = new(job);

		// If there are no dependencies, queue the job now
		if (numDependencies == 0)
			QueueJob(job);

		// Return the handle
		return handle;
	}

	// See JobSystem
	public override void CreateJobs(string name, ColorArg color, Action jobFunction, Span<JobHandle> jobs, uint32 numDependencies = 0)
	{
		for (uint32 i = 0; i < (uint32)jobs.Length; ++i)
			jobs[(int)i] = CreateJob(name, color, jobFunction, numDependencies);
	}

	// See JobSystem
	public override Barrier CreateBarrier() => _dummyBarrier;

	// See JobSystem
	public override void DestroyBarrier(Barrier barrier)
	{
		// There's nothing to do here, the barrier is just a dummy
	}

	// See JobSystem
	public override void WaitForJobs(Barrier barrier)
	{
		// There's nothing to do here, the barrier is just a dummy, we just execute the jobs immediately
	}

	/// <summary>
	/// Dummy implementation of Barrier, all jobs are executed immediately
	/// </summary>
	private class BarrierImpl : Barrier
	{
		// See Barrier
		public override void AddJob(JobHandle job)
		{
			/* We don't need to track jobs */
		}

		// See Barrier
		public override void AddJobs(ReadOnlySpan<JobHandle> handles)
		{
			/* We don't need to track jobs */
		}

		/// <summary>
		/// Called by a Job to mark that it is finished
		/// </summary>
		internal override void OnJobFinished(Job job)
		{
			/* We don't need to track jobs */
		}
	}

	// See JobSystem
	protected override void QueueJob(Job job) => job.Execute();

	// See JobSystem
	protected override void QueueJobs(Span<Job> jobs)
	{
		for (uint i = 0; i < (uint)jobs.Length; ++i)
			QueueJob(jobs[(int)i]);
	}

	/// <summary>
	/// Shared barrier since the barrier implementation does nothing
	/// </summary>
	private readonly BarrierImpl _dummyBarrier = new();
}
