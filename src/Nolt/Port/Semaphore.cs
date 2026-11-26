namespace Nolt;

// Core/Semaphore.h. System.Threading.SemaphoreSlim cannot stand in for it on a hot path: its Release always takes
// a lock, and the job system releases its semaphores from every worker thread for every job. The source keeps an
// atomic count and only touches the operating system's semaphore when a thread is actually waiting (the count is
// negative). This follows that algorithm (the JPH_USE_PTHREADS branch), with a SemaphoreSlim as the blocking part.
public sealed class Semaphore
{
	/// Release the semaphore, signaling the thread waiting on the barrier that there may be work
	public void Release(uint inNumber = 1)
	{
		Assert(inNumber > 0);

		int old_value = Interlocked.Add(ref mCount, (int)inNumber) - (int)inNumber;
		if (old_value < 0)
		{
			int new_value = old_value + (int)inNumber;
			int num_to_release = (0 < new_value ? 0 : new_value) - old_value;
			mSemaphore.Release(num_to_release);
		}
	}

	/// Acquire the semaphore inNumber times
	public void Acquire(uint inNumber = 1)
	{
		Assert(inNumber > 0);

		int old_value = Interlocked.Add(ref mCount, -(int)inNumber) + (int)inNumber;
		int new_value = old_value - (int)inNumber;
		if (new_value < 0)
		{
			int num_to_acquire = (0 < old_value ? 0 : old_value) - new_value;
			for (int i = 0; i < num_to_acquire; ++i)
				mSemaphore.Wait();
		}
	}

	/// Get the current value of the semaphore
	public int GetValue()
	{
		return Volatile.Read(ref mCount);
	}

	// We increment mCount for every release, to acquire we decrement the count. If the count is negative we know
	// that we are waiting on the actual semaphore.
	private int mCount = 0;

	// The semaphore that threads block on; only used when the count is negative
	private readonly SemaphoreSlim mSemaphore = new SemaphoreSlim(0);
}
