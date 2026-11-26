// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Nolt contributors
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Dedicated workers with managed job lifetime and ConcurrentQueue storage. Worker init/exit
/// callbacks execute once per dedicated thread, including restarts. Set them before Init or a
/// quiescent SetNumThreads. Callbacks and jobs must not throw. Reconfiguration requires no active
/// barrier waiters or external producers; it drains old ready work before starting new workers.
/// </summary>
public class JobSystemManagedThreadPool : JobSystemManaged
{
	private Thread[] mThreads = Array.Empty<Thread>();
	private readonly System.Threading.SemaphoreSlim mReadySignal = new System.Threading.SemaphoreSlim(0);
	private Action<int> mThreadInitFunction;
	private Action<int> mThreadExitFunction;

	public JobSystemManagedThreadPool() { }

	public JobSystemManagedThreadPool(uint inMaxJobs, uint inMaxBarriers, int inNumThreads = -1)
	{
		Init(inMaxJobs, inMaxBarriers, inNumThreads);
	}

	public void Init(uint inMaxJobs, uint inMaxBarriers, int inNumThreads = -1)
	{
		Initialize(inMaxJobs, inMaxBarriers, inNumThreads);
		StartThreads();
	}

	public void SetThreadInitFunction(Action<int> inFunction) => mThreadInitFunction = inFunction;
	public void SetThreadExitFunction(Action<int> inFunction) => mThreadExitFunction = inFunction;

	private void StartThreads()
	{
		mStopping = false;
		mDisposed = false;
		mThreads = new Thread[mNumWorkers];
		for (int i = 0; i < mThreads.Length; ++i)
		{
			int index = i;
			Thread thread = new Thread(() => Worker(index)) { IsBackground = true, Name = "Worker " + (i + 1) };
			mThreads[i] = thread;
			// Dedicated workers follow the same no-ExecutionContext-flow policy as shared workers.
			if (ExecutionContext.IsFlowSuppressed())
				thread.Start();
			else
				using (ExecutionContext.SuppressFlow())
					thread.Start();
		}
	}

	protected override void OnJobsQueued(int inCount)
	{
		if (mNumWorkers != 0)
			mReadySignal.Release(inCount);
	}

	private void Worker(int inIndex)
	{
		mThreadInitFunction?.Invoke(inIndex);
		try
		{
			for (;;)
			{
				mReadySignal.Wait();
				if (mReadyJobs.TryDequeue(out Job job))
					job.Execute();
				else if (Volatile.Read(ref mStopping))
					return;
			}
		}
		finally
		{
			mThreadExitFunction?.Invoke(inIndex);
		}
	}

	private void StopThreads()
	{
		EnsureNotExecuting();
		lock (mLifecycleLock)
		{
			if (mDisposed)
				return;
			Volatile.Write(ref mStopping, true);
			if (mThreads.Length != 0)
				mReadySignal.Release(mThreads.Length);
		}
		foreach (Thread thread in mThreads)
			thread.Join();
		// With zero workers shutdown itself executes ready jobs; unresolved dependencies stay pending.
		DrainReadyJobs();
		lock (mLifecycleLock)
		{
			mDisposed = true;
			mThreads = Array.Empty<Thread>();
			while (mReadySignal.Wait(0)) { }
		}
	}

	public void SetNumThreads(int inNumThreads)
	{
		if (inNumThreads < -1)
			throw new ArgumentOutOfRangeException(nameof(inNumThreads));
		StopThreads();
		ConfigureConcurrency(inNumThreads);
		StartThreads();
	}

	public override void Dispose()
	{
		StopThreads();
		base.Dispose();
	}
}

#if NOLT_MANAGED_JOBS
/// <summary>
/// Source-compatible dedicated scheduler name for the Managed build profile. The Ported profile
/// compiles the original native-style implementation instead. No fixed job capacity is imposed.
/// </summary>
public sealed class JobSystemThreadPool : JobSystemManagedThreadPool
{
	public JobSystemThreadPool() { }
	public JobSystemThreadPool(uint inMaxJobs, uint inMaxBarriers, int inNumThreads = -1)
		: base(inMaxJobs, inMaxBarriers, inNumThreads) { }
}
#endif
