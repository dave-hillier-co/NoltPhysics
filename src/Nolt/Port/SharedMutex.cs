namespace Nolt;

// Core/Mutex.h's SharedMutex. System.Threading.ReaderWriterLockSlim cannot stand in for it: it is owned by the
// thread that entered it, and the source takes this lock in one job and releases it in another (the broad phase
// locks its update mutex in UpdatePrepare and unlocks it in UpdateFinalize, which run on different threads), and
// asserts that the lock is held, by whichever thread. This lock has no owner. It keeps the member names of
// ReaderWriterLockSlim that the translated code uses.
public sealed class SharedMutex
{
	// 0 when free, -1 when held exclusively, otherwise the number of shared holders
	private int mState;

	/// lock_shared
	public void EnterReadLock()
	{
		SpinWait wait = new SpinWait();
		for (;;)
		{
			int state = Volatile.Read(ref mState);
			if (state >= 0 && Interlocked.CompareExchange(ref mState, state + 1, state) == state)
				return;
			wait.SpinOnce();
		}
	}

	/// try_lock_shared
	public bool TryEnterReadLock()
	{
		for (;;)
		{
			int state = Volatile.Read(ref mState);
			if (state < 0)
				return false;
			if (Interlocked.CompareExchange(ref mState, state + 1, state) == state)
				return true;
		}
	}

	/// unlock_shared
	public void ExitReadLock()
	{
		int state = Interlocked.Decrement(ref mState);
		Assert(state >= 0);
	}

	/// lock
	public void EnterWriteLock()
	{
		SpinWait wait = new SpinWait();
		while (Interlocked.CompareExchange(ref mState, -1, 0) != 0)
			wait.SpinOnce();
	}

	/// try_lock
	public bool TryEnterWriteLock()
	{
		return Interlocked.CompareExchange(ref mState, -1, 0) == 0;
	}

	/// unlock
	public void ExitWriteLock()
	{
		int state = Interlocked.Exchange(ref mState, 0);
		Assert(state == -1);
	}

	/// True when the lock is held exclusively, by any thread
	public bool IsWriteLockHeld => Volatile.Read(ref mState) == -1;

	/// True when the lock is held shared, by any thread
	public bool IsReadLockHeld => Volatile.Read(ref mState) > 0;

	/// shared_lock and SharedLock over a SharedMutex: `using var lock = m.ReadScope();`
	public ReadScopeLock ReadScope()
	{
		EnterReadLock();
		return new ReadScopeLock(this);
	}

	/// unique_lock and UniqueLock over a SharedMutex: `using var lock = m.WriteScope();`
	public WriteScopeLock WriteScope()
	{
		EnterWriteLock();
		return new WriteScopeLock(this);
	}
}
