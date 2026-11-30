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
	public static void sCheckLock(PhysicsLockContext inContext, EPhysicsLockTypes inType)
	{
		ref uint32 mutexes = ref sGetLockedMutexes(inContext);
		JPH.Assert((uint32)inType > mutexes, "A lock of same or higher priority was already taken, this can create a deadlock!");
		mutexes = mutexes | (uint32)inType;
	}

	/// <summary>
	/// Call after releasing the lock
	/// </summary>
	public static void sCheckUnlock(PhysicsLockContext inContext, EPhysicsLockTypes inType)
	{
		ref uint32 mutexes = ref sGetLockedMutexes(inContext);
		JPH.Assert((mutexes & (uint32)inType) != 0, "Mutex was not locked!");
		mutexes = mutexes & ~(uint32)inType;
	}
#endif // !JPH_ENABLE_ASSERTS

	public static void sLock(Lock inMutex
#if JPH_ENABLE_ASSERTS
		, PhysicsLockContext inContext, EPhysicsLockTypes inType
#endif
	)
	{
#if JPH_ENABLE_ASSERTS
		sCheckLock(inContext, inType);
#endif
		inMutex.Enter();
	}

	public static void sLock(SharedMutex inMutex
#if JPH_ENABLE_ASSERTS
		, PhysicsLockContext inContext, EPhysicsLockTypes inType
#endif
	)
	{
#if JPH_ENABLE_ASSERTS
		sCheckLock(inContext, inType);
#endif
		inMutex.EnterWriteLock();
	}

	public static void sUnlock(Lock inMutex
#if JPH_ENABLE_ASSERTS
		, PhysicsLockContext inContext, EPhysicsLockTypes inType
#endif
	)
	{
#if JPH_ENABLE_ASSERTS
		sCheckUnlock(inContext, inType);
#endif
		inMutex.Exit();
	}

	public static void sUnlock(SharedMutex inMutex
#if JPH_ENABLE_ASSERTS
		, PhysicsLockContext inContext, EPhysicsLockTypes inType
#endif
	)
	{
#if JPH_ENABLE_ASSERTS
		sCheckUnlock(inContext, inType);
#endif
		inMutex.ExitWriteLock();
	}

	public static void sLockShared(SharedMutex inMutex
#if JPH_ENABLE_ASSERTS
		, PhysicsLockContext inContext, EPhysicsLockTypes inType
#endif
	)
	{
#if JPH_ENABLE_ASSERTS
		sCheckLock(inContext, inType);
#endif
		inMutex.EnterReadLock();
	}

	public static void sUnlockShared(SharedMutex inMutex
#if JPH_ENABLE_ASSERTS
		, PhysicsLockContext inContext, EPhysicsLockTypes inType
#endif
	)
	{
#if JPH_ENABLE_ASSERTS
		sCheckUnlock(inContext, inType);
#endif
		inMutex.ExitReadLock();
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

	[ThreadStatic] private static LockData[] sGetLockedMutexes_sLocks_Value;
	[ThreadStatic] private static bool sGetLockedMutexes_sLocks_Initialized;
	private static LockData[] sGetLockedMutexes_sLocks
	{
		get
		{
			if (!sGetLockedMutexes_sLocks_Initialized)
			{
				sGetLockedMutexes_sLocks_Value = new LockData[4];
				sGetLockedMutexes_sLocks_Initialized = true;
			}
			return sGetLockedMutexes_sLocks_Value;
		}
	}

	// Helper function to find the locked mutexes for a particular context
	private static ref uint32 sGetLockedMutexes(PhysicsLockContext inContext)
	{
		LockData[] sLocks = sGetLockedMutexes_sLocks;

		// If we find a matching context we can use it
		for (int i = 0; i < sLocks.Length; ++i)
		{
			ref LockData l = ref sLocks[i];
			if (l.mContext == inContext)
				return ref l.mLockedMutexes;
		}

		// Otherwise we look for an entry that is not in use
		for (int i = 0; i < sLocks.Length; ++i)
		{
			ref LockData l = ref sLocks[i];
			if (l.mLockedMutexes == 0)
			{
				l.mContext = inContext;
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
		, PhysicsLockContext inContext, EPhysicsLockTypes inType
#endif
	)
	{
		mLock = inLock;
#if JPH_ENABLE_ASSERTS
		mContext = inContext;
		mType = inType;
		if (mLock is Lock mutex)
			PhysicsLock.sLock(mutex, mContext, mType);
		else
			PhysicsLock.sLock((SharedMutex)(object)mLock, mContext, mType);
#else
		if (mLock is Lock mutex)
			PhysicsLock.sLock(mutex);
		else
			PhysicsLock.sLock((SharedMutex)(object)mLock);
#endif
	}

	public readonly void Dispose()
	{
#if JPH_ENABLE_ASSERTS
		if (mLock is Lock mutex)
			PhysicsLock.sUnlock(mutex, mContext, mType);
		else
			PhysicsLock.sUnlock((SharedMutex)(object)mLock, mContext, mType);
#else
		if (mLock is Lock mutex)
			PhysicsLock.sUnlock(mutex);
		else
			PhysicsLock.sUnlock((SharedMutex)(object)mLock);
#endif
	}

	private readonly LockType mLock;
#if JPH_ENABLE_ASSERTS
	private readonly PhysicsLockContext mContext;
	private readonly EPhysicsLockTypes mType;
#endif
}

/// <summary>
/// Helper class that is similar to std::shared_lock
/// </summary>
public readonly ref struct SharedLock<LockType>
{
	public SharedLock(LockType inLock
#if JPH_ENABLE_ASSERTS
		, PhysicsLockContext inContext, EPhysicsLockTypes inType
#endif
	)
	{
		mLock = inLock;
#if JPH_ENABLE_ASSERTS
		mContext = inContext;
		mType = inType;
		PhysicsLock.sLockShared((SharedMutex)(object)mLock, mContext, mType);
#else
		PhysicsLock.sLockShared((SharedMutex)(object)mLock);
#endif
	}

	public readonly void Dispose()
	{
#if JPH_ENABLE_ASSERTS
		PhysicsLock.sUnlockShared((SharedMutex)(object)mLock, mContext, mType);
#else
		PhysicsLock.sUnlockShared((SharedMutex)(object)mLock);
#endif
	}

	private readonly LockType mLock;
#if JPH_ENABLE_ASSERTS
	private readonly PhysicsLockContext mContext;
	private readonly EPhysicsLockTypes mType;
#endif
}
