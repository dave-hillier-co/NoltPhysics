// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Nolt contributors
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// A bounded set of draining .NET thread-pool callbacks. At most inNumThreads callbacks are
/// outstanding; the caller supplies one additional execution slot. Other barrier waiters share
/// those slots, so GetMaxConcurrency remains a system-wide bound. No callback is submitted only
/// to park behind a semaphore. Init/exit hooks are deliberately absent: shared threads belong to
/// the runtime and have no scheduler-specific lifetime. Unsafe dispatch does not flow context.
/// Select the Managed profile for bounded, reference-clearing collision scratch leases.
/// </summary>
public sealed class JobSystemDotNetThreadPool : JobSystemManaged, IThreadPoolWorkItem
{
	private int mDispatchers;

	public JobSystemDotNetThreadPool(uint inMaxJobs, uint inMaxBarriers, int inNumThreads = -1)
	{
		Initialize(inMaxJobs, inMaxBarriers, inNumThreads);
	}

	protected override void OnJobsQueued(int inCount)
	{
		int desired = Math.Min(mNumWorkers, mDispatchers + inCount);
		while (mDispatchers < desired)
		{
			++mDispatchers;
			if (!ThreadPool.UnsafeQueueUserWorkItem(this, preferLocal: false))
			{
				--mDispatchers;
				throw new InvalidOperationException("The runtime refused the job dispatcher.");
			}
		}
	}

	void IThreadPoolWorkItem.Execute()
	{
		try
		{
			DrainReadyJobs();
		}
		finally
		{
			lock (mLifecycleLock)
			{
				--mDispatchers;
				// Queue publication and dispatcher retirement share this lock; work cannot be
				// stranded between the final empty dequeue and retiring the final dispatcher.
				if (!mReadyJobs.IsEmpty)
					OnJobsQueued(1);
				Monitor.PulseAll(mLifecycleLock);
			}
		}
	}

	public override void Dispose()
	{
		EnsureNotExecuting();
		lock (mLifecycleLock)
		{
			if (mDisposed)
				return;
			mStopping = true;
			while (mDispatchers != 0)
				Monitor.Wait(mLifecycleLock);
		}
		// Zero-worker systems are useful for deterministic caller-only execution.
		DrainReadyJobs();
		lock (mLifecycleLock)
			mDisposed = true;
		base.Dispose();
	}
}
