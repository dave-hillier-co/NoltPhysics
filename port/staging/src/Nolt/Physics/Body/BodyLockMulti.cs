// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Base class for locking multiple bodies for the duration of the scope of this class (do not use directly)
/// </summary>
// PORT-TODO(template): the bool Write non-type template parameter has no C# form on a class; the if (Write) branches below are unresolved
public class BodyLockMultiBase<BodyType> : IDisposable
{
	/// <summary>
	/// Redefine MutexMask
	/// </summary>
	// using MutexMask = BodyLockInterface::MutexMask;  // aliased type written at every use: BodyManager.MutexMask

	/// <summary>
	/// Constructor will lock the bodies
	/// </summary>
	public BodyLockMultiBase(BodyLockInterface inBodyLockInterface, ReadOnlySpan<BodyID> inBodyIDs)
	{
		mBodyLockInterface = inBodyLockInterface;
		mMutexMask = inBodyLockInterface.GetMutexMask(inBodyIDs);
		// PORT-TODO(type): the source keeps a borrowed pointer to the caller's body IDs; a span cannot be a class field, so this copies them
		mBodyIDs = inBodyIDs.ToArray();
		mNumBodyIDs = inBodyIDs.Length;

		if (mMutexMask != 0)
		{
			// Get mutex
			if (Write)
				inBodyLockInterface.LockWrite(mMutexMask);
			else
				inBodyLockInterface.LockRead(mMutexMask);
		}
	}

	/// <summary>
	/// Explicitly release the locks on all bodies (normally this is done in the destructor)
	/// </summary>
	public void ReleaseLocks()
	{
		if (mMutexMask != 0)
		{
			if (Write)
				mBodyLockInterface.UnlockWrite(mMutexMask);
			else
				mBodyLockInterface.UnlockRead(mMutexMask);

			mMutexMask = 0;
			mBodyIDs = null;
			mNumBodyIDs = 0;
		}
	}

	/// <summary>
	/// Destructor will unlock the bodies
	/// </summary>
	// PORT-TODO(destructor): the C++ destructor becomes Dispose(); callers must use a using statement to release the locks
	public void Dispose()
	{
		ReleaseLocks();
	}

	/// <summary>
	/// Returns the number of bodies that were locked
	/// </summary>
	public int GetNumBodies()
	{
		return mNumBodyIDs;
	}

	/// <summary>
	/// Access the body (returns null if body was not properly locked)
	/// </summary>
	public BodyType? GetBody(int inBodyIndex)
	{
		// Range check
		JPH.Assert(inBodyIndex >= 0 && inBodyIndex < mNumBodyIDs);

		// Get body ID
		ref readonly BodyID body_id = ref mBodyIDs[inBodyIndex];
		if (body_id.IsInvalid())
			return null;

		// Get a reference to the body or nullptr when it is no longer valid
		return mBodyLockInterface.TryGetBody(body_id);
	}

	private BodyLockInterface mBodyLockInterface;
	private BodyManager.MutexMask mMutexMask;
	// PORT-TODO(type): the borrowed body ID pointer is held as an owned array, see the constructor
	private BodyID[] mBodyIDs;
	private int mNumBodyIDs;
}

/// <summary>
/// A multi body lock takes a number of body IDs and locks the underlying bodies so that other threads cannot access its members
///
/// The common usage pattern is:
///
///		BodyLockInterface lock_interface = physics_system.GetBodyLockInterface(); // Or non-locking interface if the lock is already taken
///		const BodyID *body_id = ...; // Obtain IDs to bodies
///		int num_body_ids = ...;
///
///		// Scoped lock
///		{
///			BodyLockMultiRead lock(lock_interface, body_ids, num_body_ids);
///			for (int i = 0; i &lt; num_body_ids; ++i)
///			{
///				const Body *body = lock.GetBody(i);
///				if (body != nullptr)
///				{
///					const Body &amp;body = lock.Body();
///
///					// Do something with body
///					...
///				}
///			}
///		}
/// </summary>
// PORT-TODO(template): the bool Write argument (false) of the C++ base has no C# form; the base is written without it
public class BodyLockMultiRead : BodyLockMultiBase<Body>
{
	// using BodyLockMultiBase::BodyLockMultiBase;
	public BodyLockMultiRead(BodyLockInterface inBodyLockInterface, ReadOnlySpan<BodyID> inBodyIDs) : base(inBodyLockInterface, inBodyIDs)
	{
	}
}

/// <summary>
/// Specialization that locks multiple bodies for writing to. @see BodyLockMultiRead for usage patterns.
/// </summary>
// PORT-TODO(template): the bool Write argument (true) of the C++ base has no C# form; the base is written without it
public class BodyLockMultiWrite : BodyLockMultiBase<Body>
{
	// using BodyLockMultiBase::BodyLockMultiBase;
	public BodyLockMultiWrite(BodyLockInterface inBodyLockInterface, ReadOnlySpan<BodyID> inBodyIDs) : base(inBodyLockInterface, inBodyIDs)
	{
	}
}
