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
	protected readonly ConcurrentQueue<Job> mReadyJobs = new();
	protected readonly object mLifecycleLock = new();
	protected bool mStopping;
	protected bool mDisposed;
	protected int mNumWorkers;
	private System.Threading.SemaphoreSlim _executionSlots;
	private bool _initialized;

	// A linked stack through saved locals permits nested queries / barrier waits without consuming
	// another physical execution slot. Restore it in finally so idle pool threads retain no system.
	[ThreadStatic] private static JobSystemManaged t_executingSystem;

	protected void Initialize(uint maxJobs, uint maxBarriers, int numThreads)
	{
		ArgumentOutOfRangeException.ThrowIfZero(maxJobs);
		ArgumentOutOfRangeException.ThrowIfZero(maxBarriers);
		if (_initialized)
			throw new InvalidOperationException("The job system is already initialized.");
		base.Init(maxBarriers);
		_initialized = true;
		ConfigureConcurrency(numThreads);
	}

	protected void ConfigureConcurrency(int numThreads)
	{
		if (numThreads < -1)
			throw new ArgumentOutOfRangeException(nameof(numThreads));
		mNumWorkers = numThreads < 0 ? Math.Max(0, Environment.ProcessorCount - 1) : numThreads;
		_executionSlots?.Dispose();
		_executionSlots = new System.Threading.SemaphoreSlim(checked(mNumWorkers + 1));
	}

	public override int GetMaxConcurrency() => mNumWorkers + 1;

	private void CheckAcceptingWork()
	{
		if (!_initialized)
			throw new InvalidOperationException("The job system is not initialized.");
		// Existing jobs can finish their dependency graph during shutdown. External producers must
		// be stopped before disposal; reject them once shutdown has begun.
		ObjectDisposedException.ThrowIf(mDisposed || (mStopping && t_executingSystem != this), this);
	}

	public override JobHandle CreateJob(string name, ColorArg color, Action jobFunction, uint numDependencies = 0)
	{
		ArgumentNullException.ThrowIfNull(jobFunction);
		lock (mLifecycleLock)
		{
			CheckAcceptingWork();
			Job job = new(name, color, this, jobFunction, numDependencies);
			JobHandle handle = new(job);
			if (numDependencies == 0 && mNumWorkers != 0)
			{
				mReadyJobs.Enqueue(job);
				OnJobsQueued(1);
			}
			return handle;
		}
	}

	public override void CreateJobs(string name, ColorArg color, Action jobFunction, Span<JobHandle> jobs, uint numDependencies = 0)
	{
		ArgumentNullException.ThrowIfNull(jobFunction);
		lock (mLifecycleLock)
		{
			CheckAcceptingWork();
			for (int i = 0; i < jobs.Length; ++i)
			{
				Job job = new(name, color, this, jobFunction, numDependencies);
				jobs[i] = new JobHandle(job);
				if (numDependencies == 0 && mNumWorkers != 0)
					mReadyJobs.Enqueue(job);
			}
			if (numDependencies == 0 && mNumWorkers != 0 && jobs.Length != 0)
				OnJobsQueued(jobs.Length);
		}
	}

	protected override void QueueJob(Job job)
	{
		lock (mLifecycleLock)
		{
			CheckAcceptingWork();
			if (mNumWorkers == 0)
				return;
			mReadyJobs.Enqueue(job);
			OnJobsQueued(1);
		}
	}

	protected override void QueueJobs(Span<Job> jobs)
	{
		lock (mLifecycleLock)
		{
			CheckAcceptingWork();
			if (mNumWorkers == 0)
				return;
			foreach (Job job in jobs)
				mReadyJobs.Enqueue(job);
			if (jobs.Length != 0)
				OnJobsQueued(jobs.Length);
		}
	}

	// Called with mLifecycleLock held. Implementations reserve workers before dispatching them.
	protected abstract void OnJobsQueued(int count);


	protected override void ExecuteJobFunction(Action function)
	{
		JobSystemManaged previous = t_executingSystem;
		bool ownsSlot = previous != this;
		if (ownsSlot)
			_executionSlots.Wait();
		t_executingSystem = this;
		try
		{
			function();
		}
		finally
		{
			t_executingSystem = previous;
			if (ownsSlot)
				_executionSlots.Release();
		}
	}

	protected void DrainReadyJobs()
	{
		while (mReadyJobs.TryDequeue(out Job job))
			job.Execute();
	}

	protected void EnsureNotExecuting()
	{
		if (t_executingSystem == this)
			throw new InvalidOperationException("A job cannot shut down or reconfigure its own scheduler.");
	}
}
