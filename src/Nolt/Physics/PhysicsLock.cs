// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

#if JPH_ENABLE_ASSERTS

/// <summary>
/// This is the list of locks used by the physics engine, they need to be locked in a particular order (from top of the list to bottom of the list) in order to prevent deadlocks
/// </summary>
public enum EPhysicsLockTypes
{
	BroadPhaseQuery			= 1 << 0,
	PerBody					= 1 << 1,
	BodiesList				= 1 << 2,
	BroadPhaseUpdate		= 1 << 3,
	ConstraintsList			= 1 << 4,
	ActiveBodiesList		= 1 << 5,
}

// A token that indicates the context of a lock (we use 1 per physics system and we use the body manager pointer because it's convenient)
// class BodyManager;
// using PhysicsLockContext = const BodyManager *;

#endif // !JPH_ENABLE_ASSERTS

/// <summary>
/// Helpers to safely lock the different mutexes that are part of the physics system while preventing deadlock
/// Class that keeps track per thread which lock are taken and if the order of locking is correct
/// </summary>
public struct PhysicsLock
{
#if JPH_ENABLE_ASSERTS
	/// <summary>
	/// Call before taking the lock
	/// </summary>
	public static void sCheckLock(PhysicsLockContext context, EPhysicsLockTypes type)
	{
		ref uint32 mutexes = ref sGetLockedMutexes(context);
		JPH.Assert((uint32)type > mutexes, "A lock of same or higher priority was already taken, this can create a deadlock!");
		mutexes |= (uint32)type;
	}

	/// <summary>
	/// Call after releasing the lock
	/// </summary>
	public static void sCheckUnlock(PhysicsLockContext context, EPhysicsLockTypes type)
	{
		ref uint32 mutexes = ref sGetLockedMutexes(context);
		JPH.Assert((mutexes & (uint32)type) != 0, "Mutex was not locked!");
		mutexes &= ~(uint32)type;
	}
#endif // !JPH_ENABLE_ASSERTS

	public static void sLock(Lock mutex
#if JPH_ENABLE_ASSERTS
		, PhysicsLockContext context, EPhysicsLockTypes type
#endif
	)
	{
#if JPH_ENABLE_ASSERTS
		sCheckLock(context, type);
#endif
		mutex.Enter();
	}

	public static void sLock(SharedMutex mutex
#if JPH_ENABLE_ASSERTS
		, PhysicsLockContext context, EPhysicsLockTypes type
#endif
	)
	{
#if JPH_ENABLE_ASSERTS
		sCheckLock(context, type);
#endif
		mutex.EnterWriteLock();
	}

	public static void sUnlock(Lock mutex
#if JPH_ENABLE_ASSERTS
		, PhysicsLockContext context, EPhysicsLockTypes type
#endif
	)
	{
#if JPH_ENABLE_ASSERTS
		sCheckUnlock(context, type);
#endif
		mutex.Exit();
	}

	public static void sUnlock(SharedMutex mutex
#if JPH_ENABLE_ASSERTS
		, PhysicsLockContext context, EPhysicsLockTypes type
#endif
	)
	{
#if JPH_ENABLE_ASSERTS
		sCheckUnlock(context, type);
#endif
		mutex.ExitWriteLock();
	}

	public static void sLockShared(SharedMutex mutex
#if JPH_ENABLE_ASSERTS
		, PhysicsLockContext context, EPhysicsLockTypes type
#endif
	)
	{
#if JPH_ENABLE_ASSERTS
		sCheckLock(context, type);
#endif
		mutex.EnterReadLock();
	}

	public static void sUnlockShared(SharedMutex mutex
#if JPH_ENABLE_ASSERTS
		, PhysicsLockContext context, EPhysicsLockTypes type
#endif
	)
	{
#if JPH_ENABLE_ASSERTS
		sCheckUnlock(context, type);
#endif
		mutex.ExitReadLock();
	}

#if JPH_ENABLE_ASSERTS
	private struct LockData
	{
		public uint32 mLockedMutexes;
		public PhysicsLockContext mContext;

		public LockData()
		{
			mLockedMutexes = 0;
			mContext = null;
		}
	}

	[ThreadStatic] private static LockData[] t_getLockedMutexes_sLocks_Value;
	[ThreadStatic] private static bool t_getLockedMutexes_sLocks_Initialized;
	private static LockData[] sGetLockedMutexes_sLocks
	{
		get
		{
			if (!t_getLockedMutexes_sLocks_Initialized)
			{
				t_getLockedMutexes_sLocks_Value = new LockData[4];
				t_getLockedMutexes_sLocks_Initialized = true;
			}
			return t_getLockedMutexes_sLocks_Value;
		}
	}

	// Helper function to find the locked mutexes for a particular context
	private static ref uint32 sGetLockedMutexes(PhysicsLockContext context)
	{
		LockData[] sLocks = sGetLockedMutexes_sLocks;

		// If we find a matching context we can use it
		for (int i = 0; i < sLocks.Length; ++i)
		{
			ref LockData l = ref sLocks[i];
			if (l.mContext == context)
				return ref l.mLockedMutexes;
		}

		// Otherwise we look for an entry that is not in use
		for (int i = 0; i < sLocks.Length; ++i)
		{
			ref LockData l = ref sLocks[i];
			if (l.mLockedMutexes == 0)
			{
				l.mContext = context;
				return ref l.mLockedMutexes;
			}
		}

		JPH.Assert(false, "Too many physics systems locked at the same time!");
		return ref sLocks[0].mLockedMutexes;
	}
#endif // !JPH_ENABLE_ASSERTS
}

/// <summary>
/// Helper class that is similar to std::unique_lock
/// </summary>
public readonly ref struct UniqueLock<LockType>
{
	public UniqueLock(LockType inLock
#if JPH_ENABLE_ASSERTS
		, PhysicsLockContext context, EPhysicsLockTypes type
#endif
	)
	{
		_lock = inLock;
#if JPH_ENABLE_ASSERTS
		_context = context;
		_type = type;
		if (_lock is Lock mutex)
			PhysicsLock.sLock(mutex, _context, _type);
		else
			PhysicsLock.sLock((SharedMutex)(object)_lock, _context, _type);
#else
		if (_lock is Lock mutex)
			PhysicsLock.sLock(mutex);
		else
			PhysicsLock.sLock((SharedMutex)(object)_lock);
#endif
	}

	public readonly void Dispose()
	{
#if JPH_ENABLE_ASSERTS
		if (_lock is Lock mutex)
			PhysicsLock.sUnlock(mutex, _context, _type);
		else
			PhysicsLock.sUnlock((SharedMutex)(object)_lock, _context, _type);
#else
		if (_lock is Lock mutex)
			PhysicsLock.sUnlock(mutex);
		else
			PhysicsLock.sUnlock((SharedMutex)(object)_lock);
#endif
	}

	private readonly LockType _lock;
#if JPH_ENABLE_ASSERTS
	private readonly PhysicsLockContext _context;
	private readonly EPhysicsLockTypes _type;
#endif
}

/// <summary>
/// Helper class that is similar to std::shared_lock
/// </summary>
public readonly ref struct SharedLock<LockType>
{
	public SharedLock(LockType inLock
#if JPH_ENABLE_ASSERTS
		, PhysicsLockContext context, EPhysicsLockTypes type
#endif
	)
	{
		_lock = inLock;
#if JPH_ENABLE_ASSERTS
		_context = context;
		_type = type;
		PhysicsLock.sLockShared((SharedMutex)(object)_lock, _context, _type);
#else
		PhysicsLock.sLockShared((SharedMutex)(object)_lock);
#endif
	}

	public readonly void Dispose() =>
#if JPH_ENABLE_ASSERTS
		PhysicsLock.sUnlockShared((SharedMutex)(object)_lock, _context, _type);
#else
		PhysicsLock.sUnlockShared((SharedMutex)(object)_lock);
#endif


	private readonly LockType _lock;
#if JPH_ENABLE_ASSERTS
	private readonly PhysicsLockContext _context;
	private readonly EPhysicsLockTypes _type;
#endif
}
