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
	private Thread[] _threads = Array.Empty<Thread>();
	private readonly System.Threading.SemaphoreSlim _readySignal = new(0);
	private Action<int> _threadInitFunction;
	private Action<int> _threadExitFunction;

	public JobSystemManagedThreadPool() { }

	public JobSystemManagedThreadPool(uint maxJobs, uint maxBarriers, int numThreads = -1)
	{
		Init(maxJobs, maxBarriers, numThreads);
	}

	public void Init(uint maxJobs, uint maxBarriers, int numThreads = -1)
	{
		Initialize(maxJobs, maxBarriers, numThreads);
		StartThreads();
	}

	public void SetThreadInitFunction(Action<int> function) => _threadInitFunction = function;
	public void SetThreadExitFunction(Action<int> function) => _threadExitFunction = function;

	private void StartThreads()
	{
		mStopping = false;
		mDisposed = false;
		_threads = new Thread[mNumWorkers];
		for (int i = 0; i < _threads.Length; ++i)
		{
			int index = i;
			Thread thread = new(() => Worker(index)) { IsBackground = true, Name = "Worker " + (i + 1) };
			_threads[i] = thread;
			// Dedicated workers follow the same no-ExecutionContext-flow policy as shared workers.
			if (ExecutionContext.IsFlowSuppressed())
				thread.Start();
			else
				using (ExecutionContext.SuppressFlow())
					thread.Start();
		}
	}

	protected override void OnJobsQueued(int count)
	{
		if (mNumWorkers != 0)
			_readySignal.Release(count);
	}

	private void Worker(int index)
	{
		_threadInitFunction?.Invoke(index);
		try
		{
			for (;;)
			{
				_readySignal.Wait();
				if (mReadyJobs.TryDequeue(out Job job))
					job.Execute();
				else if (Volatile.Read(ref mStopping))
					return;
			}
		}
		finally
		{
			_threadExitFunction?.Invoke(index);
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
			if (_threads.Length != 0)
				_readySignal.Release(_threads.Length);
		}
		foreach (Thread thread in _threads)
			thread.Join();
		// With zero workers shutdown itself executes ready jobs; unresolved dependencies stay pending.
		DrainReadyJobs();
		lock (mLifecycleLock)
		{
			mDisposed = true;
			_threads = Array.Empty<Thread>();
			while (_readySignal.Wait(0)) { }
		}
	}

	public void SetNumThreads(int numThreads)
	{
		if (numThreads < -1)
			throw new ArgumentOutOfRangeException(nameof(numThreads));
		StopThreads();
		ConfigureConcurrency(numThreads);
		StartThreads();
	}

	public override void Dispose()
	{
		StopThreads();
		base.Dispose();
	}
}

/// <summary>
/// The dedicated scheduler under the name the C++ library gives it, so callers written against
/// JobSystemThreadPool compile unchanged. No fixed job capacity is imposed.
/// </summary>
public sealed class JobSystemThreadPool : JobSystemManagedThreadPool
{
	public JobSystemThreadPool() { }
	public JobSystemThreadPool(uint maxJobs, uint maxBarriers, int numThreads = -1)
		: base(maxJobs, maxBarriers, numThreads) { }
}
