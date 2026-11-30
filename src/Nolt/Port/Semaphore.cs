namespace Nolt;

// Core/Semaphore.h. System.Threading.SemaphoreSlim cannot stand in for it on a hot path: its Release always takes
// a lock, and the job system releases its semaphores from every worker thread for every job. The source keeps an
// atomic count and only touches the operating system's semaphore when a thread is actually waiting (the count is
// negative). This follows that algorithm (the JPH_USE_PTHREADS branch), with a SemaphoreSlim as the blocking part.
public sealed class Semaphore
{
	/// Release the semaphore, signaling the thread waiting on the barrier that there may be work
	public void Release(uint number = 1)
	{
		Assert(number > 0);

		int oldValue = Interlocked.Add(ref _count, (int)number) - (int)number;
		if (oldValue < 0)
		{
			int newValue = oldValue + (int)number;
			int numToRelease = (0 < newValue ? 0 : newValue) - oldValue;
			_semaphore.Release(numToRelease);
		}
	}

	/// Acquire the semaphore inNumber times
	public void Acquire(uint number = 1)
	{
		Assert(number > 0);

		int oldValue = Interlocked.Add(ref _count, -(int)number) + (int)number;
		int newValue = oldValue - (int)number;
		if (newValue < 0)
		{
			int numToAcquire = (0 < oldValue ? 0 : oldValue) - newValue;
			for (int i = 0; i < numToAcquire; ++i)
				_semaphore.Wait();
		}
	}

	/// Get the current value of the semaphore
	public int GetValue() => Volatile.Read(ref _count);

	// We increment mCount for every release, to acquire we decrement the count. If the count is negative we know
	// that we are waiting on the actual semaphore.
	private int _count = 0;

	// The semaphore that threads block on; only used when the count is negative
	private readonly SemaphoreSlim _semaphore = new(0);
}
