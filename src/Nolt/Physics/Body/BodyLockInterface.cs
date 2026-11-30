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
	public BodyLockInterface(BodyManager bodyManager) { mBodyManager = bodyManager; }

	// @name Locking functions
	// @{
	public abstract SharedMutex? LockRead(in BodyID bodyID);
	public abstract void UnlockRead(SharedMutex? mutex);
	public abstract SharedMutex? LockWrite(in BodyID bodyID);
	public abstract void UnlockWrite(SharedMutex? mutex);
	// @}

	/// <summary>
	/// Get the mask needed to lock all bodies
	/// </summary>
	public uint64 GetAllBodiesMutexMask() => mBodyManager.GetAllBodiesMutexMask();

	// @name Batch locking functions
	// @{
	public abstract uint64 GetMutexMask(ReadOnlySpan<BodyID> bodies);
	public abstract void LockRead(uint64 mutexMask);
	public abstract void UnlockRead(uint64 mutexMask);
	public abstract void LockWrite(uint64 mutexMask);
	public abstract void UnlockWrite(uint64 mutexMask);
	// @}

	/// <summary>
	/// Convert body ID to body
	/// </summary>
	public Body? TryGetBody(in BodyID bodyID) => mBodyManager.TryGetBody(bodyID);

	protected BodyManager mBodyManager;
}

/// <summary>
/// Implementation that performs no locking (assumes the lock has already been taken)
/// </summary>
public sealed class BodyLockInterfaceNoLock : BodyLockInterface
{
	// using BodyLockInterface::BodyLockInterface;
	public BodyLockInterfaceNoLock(BodyManager bodyManager) : base(bodyManager) { }

	// @name Locking functions
	public override SharedMutex? LockRead(in BodyID bodyID) => null;

	public override void UnlockRead(SharedMutex? mutex) { /* Nothing to do */ }
	public override SharedMutex? LockWrite(in BodyID bodyID) => null;

	public override void UnlockWrite(SharedMutex? mutex) { /* Nothing to do */ }

	// @name Batch locking functions
	public override uint64 GetMutexMask(ReadOnlySpan<BodyID> bodies) => 0;

	public override void LockRead(uint64 mutexMask) { /* Nothing to do */ }
	public override void UnlockRead(uint64 mutexMask) { /* Nothing to do */ }
	public override void LockWrite(uint64 mutexMask) { /* Nothing to do */ }
	public override void UnlockWrite(uint64 mutexMask) { /* Nothing to do */ }
}

/// <summary>
/// Implementation that uses the body manager to lock the correct mutex for a body
/// </summary>
public sealed class BodyLockInterfaceLocking : BodyLockInterface
{
	// using BodyLockInterface::BodyLockInterface;
	public BodyLockInterfaceLocking(BodyManager bodyManager) : base(bodyManager) { }

	// @name Locking functions
	public override SharedMutex? LockRead(in BodyID bodyID)
	{
		SharedMutex mutex = mBodyManager.GetMutexForBody(bodyID);
		PhysicsLock.sLockShared(mutex
#if JPH_ENABLE_ASSERTS
			, mBodyManager, EPhysicsLockTypes.PerBody
#endif
		);
		return mutex;
	}

	public override void UnlockRead(SharedMutex? mutex)
	{
		PhysicsLock.sUnlockShared(mutex
#if JPH_ENABLE_ASSERTS
			, mBodyManager, EPhysicsLockTypes.PerBody
#endif
		);
	}

	public override SharedMutex? LockWrite(in BodyID bodyID)
	{
		SharedMutex mutex = mBodyManager.GetMutexForBody(bodyID);
		PhysicsLock.sLock(mutex
#if JPH_ENABLE_ASSERTS
			, mBodyManager, EPhysicsLockTypes.PerBody
#endif
		);
		return mutex;
	}

	public override void UnlockWrite(SharedMutex? mutex)
	{
		PhysicsLock.sUnlock(mutex
#if JPH_ENABLE_ASSERTS
			, mBodyManager, EPhysicsLockTypes.PerBody
#endif
		);
	}

	// @name Batch locking functions
	public override uint64 GetMutexMask(ReadOnlySpan<BodyID> bodies) => mBodyManager.GetMutexMask(bodies);

	public override void LockRead(uint64 mutexMask) => mBodyManager.LockRead(mutexMask);

	public override void UnlockRead(uint64 mutexMask) => mBodyManager.UnlockRead(mutexMask);

	public override void LockWrite(uint64 mutexMask) => mBodyManager.LockWrite(mutexMask);

	public override void UnlockWrite(uint64 mutexMask) => mBodyManager.UnlockWrite(mutexMask);
}
