// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Base class for locking bodies for the duration of the scope of this class (do not use directly)
/// </summary>
// PORT-TODO(template): non-type template parameter bool Write has no C# form on a class
public class BodyLockBase<BodyType> : IDisposable
{
	/// <summary>
	/// Constructor will lock the body
	/// </summary>
	public BodyLockBase(BodyLockInterface inBodyLockInterface, in BodyID inBodyID) :
		mBodyLockInterface(inBodyLockInterface)
	{
		if (inBodyID == new BodyID())
		{
			// Invalid body id
			mBodyLockMutex = null;
			mBody = null;
		}
		else
		{
			// Get mutex
			mBodyLockMutex = Write ? inBodyLockInterface.LockWrite(inBodyID) : inBodyLockInterface.LockRead(inBodyID);

			// Get a reference to the body or nullptr when it is no longer valid
			mBody = inBodyLockInterface.TryGetBody(inBodyID);
		}
	}

	/// <summary>
	/// Explicitly release the lock (normally this is done in the destructor)
	/// </summary>
	public void ReleaseLock()
	{
		if (mBodyLockMutex != null)
		{
			if (Write)
				mBodyLockInterface.UnlockWrite(mBodyLockMutex);
			else
				mBodyLockInterface.UnlockRead(mBodyLockMutex);

			mBodyLockMutex = null;
			mBody = null;
		}
	}

	/// <summary>
	/// Destructor will unlock the body
	/// </summary>
	// PORT-TODO(destructor): destructor with a body becomes Dispose
	public void Dispose()
	{
		ReleaseLock();
	}

	/// <summary>
	/// Test if the lock was successful (if the body ID was valid)
	/// </summary>
	public bool Succeeded()
	{
		return mBody != null;
	}

	/// <summary>
	/// Test if the lock was successful (if the body ID was valid) and the body is still in the broad phase
	/// </summary>
	public bool SucceededAndIsInBroadPhase()
	{
		return mBody != null && mBody.IsInBroadPhase();
	}

	/// <summary>
	/// Access the body
	/// </summary>
	public BodyType GetBody()
	{
		JPH.Assert(mBody != null, "Should check Succeeded() first");
		return mBody;
	}

	private BodyLockInterface mBodyLockInterface;
	private SharedMutex? mBodyLockMutex;
	private BodyType? mBody;
}

/// <summary>
/// A body lock takes a body ID and locks the underlying body so that other threads cannot access its members
///
/// The common usage pattern is:
///
///		BodyLockInterface lock_interface = physics_system.GetBodyLockInterface(); // Or non-locking interface if the lock is already taken
///		BodyID body_id = ...; // Obtain ID to body
///
///		// Scoped lock
///		{
///			BodyLockRead lock(lock_interface, body_id);
///			if (lock.Succeeded()) // body_id may no longer be valid
///			{
///				const Body &amp;body = lock.GetBody();
///
///				// Do something with body
///				...
///			}
///		}
/// </summary>
// PORT-TODO(template): base template argument Write = false has no C# form
public class BodyLockRead : BodyLockBase<Body>
{
	public BodyLockRead(BodyLockInterface inBodyLockInterface, in BodyID inBodyID) : base(inBodyLockInterface, inBodyID)
	{
	}
}

/// <summary>
/// Specialization that locks a body for writing to. @see BodyLockRead for usage patterns.
/// </summary>
// PORT-TODO(template): base template argument Write = true has no C# form
public class BodyLockWrite : BodyLockBase<Body>
{
	public BodyLockWrite(BodyLockInterface inBodyLockInterface, in BodyID inBodyID) : base(inBodyLockInterface, inBodyID)
	{
	}
}
