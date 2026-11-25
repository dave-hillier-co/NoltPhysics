// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Base class interface for locking a body. Usually you will use BodyLockRead / BodyLockWrite / BodyLockMultiRead / BodyLockMultiWrite instead.
/// </summary>
public abstract class BodyLockInterface
{
	/// <summary>
	/// Redefine MutexMask
	/// </summary>
	// using MutexMask = BodyManager::MutexMask;  (uint64)

	/// <summary>
	/// Constructor
	/// </summary>
	public BodyLockInterface(BodyManager inBodyManager) : mBodyManager(inBodyManager) { }

	// @name Locking functions
	// @{
	public abstract SharedMutex? LockRead(in BodyID inBodyID);
	public abstract void UnlockRead(SharedMutex? inMutex);
	public abstract SharedMutex? LockWrite(in BodyID inBodyID);
	public abstract void UnlockWrite(SharedMutex? inMutex);
	// @}

	/// <summary>
	/// Get the mask needed to lock all bodies
	/// </summary>
	public uint64 GetAllBodiesMutexMask()
	{
		return mBodyManager.GetAllBodiesMutexMask();
	}

	// @name Batch locking functions
	// @{
	public abstract uint64 GetMutexMask(ReadOnlySpan<BodyID> inBodies);
	public abstract void LockRead(uint64 inMutexMask);
	public abstract void UnlockRead(uint64 inMutexMask);
	public abstract void LockWrite(uint64 inMutexMask);
	public abstract void UnlockWrite(uint64 inMutexMask);
	// @}

	/// <summary>
	/// Convert body ID to body
	/// </summary>
	public Body? TryGetBody(in BodyID inBodyID)
	{
		return mBodyManager.TryGetBody(inBodyID);
	}

	protected BodyManager mBodyManager;
}

/// <summary>
/// Implementation that performs no locking (assumes the lock has already been taken)
/// </summary>
public sealed class BodyLockInterfaceNoLock : BodyLockInterface
{
	// using BodyLockInterface::BodyLockInterface;
	public BodyLockInterfaceNoLock(BodyManager inBodyManager) : base(inBodyManager) { }

	// @name Locking functions
	public override SharedMutex? LockRead(in BodyID inBodyID)
	{
		return null;
	}

	public override void UnlockRead(SharedMutex? inMutex) { /* Nothing to do */ }
	public override SharedMutex? LockWrite(in BodyID inBodyID)
	{
		return null;
	}

	public override void UnlockWrite(SharedMutex? inMutex) { /* Nothing to do */ }

	// @name Batch locking functions
	public override uint64 GetMutexMask(ReadOnlySpan<BodyID> inBodies)
	{
		return 0;
	}

	public override void LockRead(uint64 inMutexMask) { /* Nothing to do */ }
	public override void UnlockRead(uint64 inMutexMask) { /* Nothing to do */ }
	public override void LockWrite(uint64 inMutexMask) { /* Nothing to do */ }
	public override void UnlockWrite(uint64 inMutexMask) { /* Nothing to do */ }
}

/// <summary>
/// Implementation that uses the body manager to lock the correct mutex for a body
/// </summary>
public sealed class BodyLockInterfaceLocking : BodyLockInterface
{
	// using BodyLockInterface::BodyLockInterface;
	public BodyLockInterfaceLocking(BodyManager inBodyManager) : base(inBodyManager) { }

	// @name Locking functions
	public override SharedMutex? LockRead(in BodyID inBodyID)
	{
		SharedMutex mutex = mBodyManager.GetMutexForBody(inBodyID);
		PhysicsLock.sLockShared(mutex
#if JPH_ENABLE_ASSERTS
			, mBodyManager, EPhysicsLockTypes.PerBody
#endif
		);
		return mutex;
	}

	public override void UnlockRead(SharedMutex? inMutex)
	{
		PhysicsLock.sUnlockShared(inMutex
#if JPH_ENABLE_ASSERTS
			, mBodyManager, EPhysicsLockTypes.PerBody
#endif
		);
	}

	public override SharedMutex? LockWrite(in BodyID inBodyID)
	{
		SharedMutex mutex = mBodyManager.GetMutexForBody(inBodyID);
		PhysicsLock.sLock(mutex
#if JPH_ENABLE_ASSERTS
			, mBodyManager, EPhysicsLockTypes.PerBody
#endif
		);
		return mutex;
	}

	public override void UnlockWrite(SharedMutex? inMutex)
	{
		PhysicsLock.sUnlock(inMutex
#if JPH_ENABLE_ASSERTS
			, mBodyManager, EPhysicsLockTypes.PerBody
#endif
		);
	}

	// @name Batch locking functions
	public override uint64 GetMutexMask(ReadOnlySpan<BodyID> inBodies)
	{
		return mBodyManager.GetMutexMask(inBodies);
	}

	public override void LockRead(uint64 inMutexMask)
	{
		mBodyManager.LockRead(inMutexMask);
	}

	public override void UnlockRead(uint64 inMutexMask)
	{
		mBodyManager.UnlockRead(inMutexMask);
	}

	public override void LockWrite(uint64 inMutexMask)
	{
		mBodyManager.LockWrite(inMutexMask);
	}

	public override void UnlockWrite(uint64 inMutexMask)
	{
		mBodyManager.UnlockWrite(inMutexMask);
	}
}
