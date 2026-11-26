// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Nolt contributors
// SPDX-License-Identifier: MIT

using System.Collections.Concurrent;

namespace Nolt;

/// <summary>
/// Managed job ownership and a FIFO ready queue, retaining Jolt's dynamic barrier.
/// Jobs and handles are never reused. Queue capacity is unbounded; inMaxJobs is a compatibility
/// hint, not a hard capacity or backpressure mechanism. The barrier retains its 2048-entry limit.
/// Job functions must not throw, as in the ported scheduler: no dependent-job cancellation or
/// task-style exception aggregation is provided. ExecutionContext is not captured for workers.
/// Dispose drains queued ready jobs and joins dispatchers. With zero workers, jobs are owned only
/// by handles/barriers and must be executed by WaitForJobs. Unresolved dependencies are not waited for;
/// their handles remain valid and incomplete, and subsequently queuing them throws.
/// </summary>
public abstract class JobSystemManaged : JobSystemWithBarrier
{
	protected readonly ConcurrentQueue<Job> mReadyJobs = new ConcurrentQueue<Job>();
	protected readonly object mLifecycleLock = new object();
	protected bool mStopping;
	protected bool mDisposed;
	protected int mNumWorkers;
	private System.Threading.SemaphoreSlim mExecutionSlots;
	private bool mInitialized;

	// A linked stack through saved locals permits nested queries / barrier waits without consuming
	// another physical execution slot. Restore it in finally so idle pool threads retain no system.
	[ThreadStatic] private static JobSystemManaged sExecutingSystem;

	protected void Initialize(uint inMaxJobs, uint inMaxBarriers, int inNumThreads)
	{
		ArgumentOutOfRangeException.ThrowIfZero(inMaxJobs);
		ArgumentOutOfRangeException.ThrowIfZero(inMaxBarriers);
		if (mInitialized)
			throw new InvalidOperationException("The job system is already initialized.");
		base.Init(inMaxBarriers);
		mInitialized = true;
		ConfigureConcurrency(inNumThreads);
	}

	protected void ConfigureConcurrency(int inNumThreads)
	{
		if (inNumThreads < -1)
			throw new ArgumentOutOfRangeException(nameof(inNumThreads));
		mNumWorkers = inNumThreads < 0 ? Math.Max(0, Environment.ProcessorCount - 1) : inNumThreads;
		mExecutionSlots?.Dispose();
		mExecutionSlots = new System.Threading.SemaphoreSlim(checked(mNumWorkers + 1));
	}

	public override int GetMaxConcurrency() => mNumWorkers + 1;

	private void CheckAcceptingWork()
	{
		if (!mInitialized)
			throw new InvalidOperationException("The job system is not initialized.");
		// Existing jobs can finish their dependency graph during shutdown. External producers must
		// be stopped before disposal; reject them once shutdown has begun.
		ObjectDisposedException.ThrowIf(mDisposed || (mStopping && sExecutingSystem != this), this);
	}

	public override JobHandle CreateJob(string inName, ColorArg inColor, Action inJobFunction, uint inNumDependencies = 0)
	{
		ArgumentNullException.ThrowIfNull(inJobFunction);
		lock (mLifecycleLock)
		{
			CheckAcceptingWork();
			Job job = new Job(inName, inColor, this, inJobFunction, inNumDependencies);
			JobHandle handle = new JobHandle(job);
			if (inNumDependencies == 0 && mNumWorkers != 0)
			{
				mReadyJobs.Enqueue(job);
				OnJobsQueued(1);
			}
			return handle;
		}
	}

	public override void CreateJobs(string inName, ColorArg inColor, Action inJobFunction, Span<JobHandle> outJobs, uint inNumDependencies = 0)
	{
		ArgumentNullException.ThrowIfNull(inJobFunction);
		lock (mLifecycleLock)
		{
			CheckAcceptingWork();
			for (int i = 0; i < outJobs.Length; ++i)
			{
				Job job = new Job(inName, inColor, this, inJobFunction, inNumDependencies);
				outJobs[i] = new JobHandle(job);
				if (inNumDependencies == 0 && mNumWorkers != 0)
					mReadyJobs.Enqueue(job);
			}
			if (inNumDependencies == 0 && mNumWorkers != 0 && outJobs.Length != 0)
				OnJobsQueued(outJobs.Length);
		}
	}

	protected override void QueueJob(Job inJob)
	{
		lock (mLifecycleLock)
		{
			CheckAcceptingWork();
			if (mNumWorkers == 0)
				return;
			mReadyJobs.Enqueue(inJob);
			OnJobsQueued(1);
		}
	}

	protected override void QueueJobs(Span<Job> inJobs)
	{
		lock (mLifecycleLock)
		{
			CheckAcceptingWork();
			if (mNumWorkers == 0)
				return;
			foreach (Job job in inJobs)
				mReadyJobs.Enqueue(job);
			if (inJobs.Length != 0)
				OnJobsQueued(inJobs.Length);
		}
	}

	// Called with mLifecycleLock held. Implementations reserve workers before dispatching them.
	protected abstract void OnJobsQueued(int inCount);

#if !NOLT_MANAGED_JOBS
	// The Ported build can compare framework queues against native queues with the same Job
	// representation. Select NoltJobBackend=Managed to remove the reference-count protocol itself.
	protected override void FreeJob(Job inJob) { }
#endif

	protected override void ExecuteJobFunction(Action inFunction)
	{
		JobSystemManaged previous = sExecutingSystem;
		bool owns_slot = previous != this;
		if (owns_slot)
			mExecutionSlots.Wait();
		sExecutingSystem = this;
		try
		{
			inFunction();
		}
		finally
		{
			sExecutingSystem = previous;
			if (owns_slot)
				mExecutionSlots.Release();
		}
	}

	protected void DrainReadyJobs()
	{
		while (mReadyJobs.TryDequeue(out Job job))
			job.Execute();
	}

	protected void EnsureNotExecuting()
	{
		if (sExecutingSystem == this)
			throw new InvalidOperationException("A job cannot shut down or reconfigure its own scheduler.");
	}
}
