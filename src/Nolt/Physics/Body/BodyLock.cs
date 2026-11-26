// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Diagnostics.CodeAnalysis;

namespace Nolt;

/// <summary>
/// Base class for locking bodies for the duration of the scope of this class (do not use directly)
/// </summary>
/// <remarks>
/// Mixin `BodyLockBase&lt;Write, BodyType&gt;`: the fields, read through these properties, are repeated in
/// every deriving type; the methods live once in <see cref="BodyLockBaseExtensions"/>.
/// BodyType is `const Body` or `Body` in the source, both `Body` here, so it is not a parameter.
/// </remarks>
public interface IBodyLockBase
{
	static abstract bool Write { get; }

	[UnscopedRef] ref BodyLockInterface mBodyLockInterface { get; }
	[UnscopedRef] ref SharedMutex? mBodyLockMutex { get; }
	[UnscopedRef] ref Body? mBody { get; }
}

/// <summary>
/// Methods of the mixin BodyLockBase
/// </summary>
public static class BodyLockBaseExtensions
{
	/// <summary>
	/// Explicitly release the lock (normally this is done in the destructor)
	/// </summary>
	public static void ReleaseLock<T>(this ref T inThis) where T : struct, IBodyLockBase, allows ref struct
	{
		if (inThis.mBodyLockMutex != null)
		{
			if (T.Write)
				inThis.mBodyLockInterface.UnlockWrite(inThis.mBodyLockMutex);
			else
				inThis.mBodyLockInterface.UnlockRead(inThis.mBodyLockMutex);

			inThis.mBodyLockMutex = null;
			inThis.mBody = null;
		}
	}

	/// <summary>
	/// Test if the lock was successful (if the body ID was valid)
	/// </summary>
	public static bool Succeeded<T>(this ref T inThis) where T : struct, IBodyLockBase, allows ref struct
	{
		return inThis.mBody != null;
	}

	/// <summary>
	/// Test if the lock was successful (if the body ID was valid) and the body is still in the broad phase
	/// </summary>
	public static bool SucceededAndIsInBroadPhase<T>(this ref T inThis) where T : struct, IBodyLockBase, allows ref struct
	{
		return inThis.mBody != null && inThis.mBody.IsInBroadPhase();
	}

	/// <summary>
	/// Access the body
	/// </summary>
	public static Body GetBody<T>(this ref T inThis) where T : struct, IBodyLockBase, allows ref struct
	{
		JPH.Assert(inThis.mBody != null, "Should check Succeeded() first");
		return inThis.mBody;
	}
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
public ref struct BodyLockRead : IBodyLockBase
{
	// Fields of BodyLockBase
	private BodyLockInterface mBodyLockInterface;
	private SharedMutex? mBodyLockMutex;
	private Body? mBody;

	static bool IBodyLockBase.Write => false;
	[UnscopedRef] ref BodyLockInterface IBodyLockBase.mBodyLockInterface => ref mBodyLockInterface;
	[UnscopedRef] ref SharedMutex? IBodyLockBase.mBodyLockMutex => ref mBodyLockMutex;
	[UnscopedRef] ref Body? IBodyLockBase.mBody => ref mBody;

	// using BodyLockBase::BodyLockBase;
	/// <summary>
	/// Constructor will lock the body
	/// </summary>
	public BodyLockRead(BodyLockInterface inBodyLockInterface, in BodyID inBodyID)
	{
		mBodyLockInterface = inBodyLockInterface;

		if (inBodyID == new BodyID())
		{
			// Invalid body id
			mBodyLockMutex = null;
			mBody = null;
		}
		else
		{
			// Get mutex
			mBodyLockMutex = inBodyLockInterface.LockRead(inBodyID);

			// Get a reference to the body or nullptr when it is no longer valid
			mBody = inBodyLockInterface.TryGetBody(inBodyID);
		}
	}

	/// <summary>
	/// Destructor will unlock the body
	/// </summary>
	public void Dispose()
	{
		BodyLockBaseExtensions.ReleaseLock(ref this);
	}

	// Mixin methods forwarded so they can be called on a `using var` (a using variable cannot be passed by ref)
	public void ReleaseLock() => BodyLockBaseExtensions.ReleaseLock(ref this);
	public bool Succeeded() => BodyLockBaseExtensions.Succeeded(ref this);
	public bool SucceededAndIsInBroadPhase() => BodyLockBaseExtensions.SucceededAndIsInBroadPhase(ref this);
	public Body GetBody() => BodyLockBaseExtensions.GetBody(ref this);
}

/// <summary>
/// Specialization that locks a body for writing to. @see BodyLockRead for usage patterns.
/// </summary>
public ref struct BodyLockWrite : IBodyLockBase
{
	// Fields of BodyLockBase
	private BodyLockInterface mBodyLockInterface;
	private SharedMutex? mBodyLockMutex;
	private Body? mBody;

	static bool IBodyLockBase.Write => true;
	[UnscopedRef] ref BodyLockInterface IBodyLockBase.mBodyLockInterface => ref mBodyLockInterface;
	[UnscopedRef] ref SharedMutex? IBodyLockBase.mBodyLockMutex => ref mBodyLockMutex;
	[UnscopedRef] ref Body? IBodyLockBase.mBody => ref mBody;

	// using BodyLockBase::BodyLockBase;
	/// <summary>
	/// Constructor will lock the body
	/// </summary>
	public BodyLockWrite(BodyLockInterface inBodyLockInterface, in BodyID inBodyID)
	{
		mBodyLockInterface = inBodyLockInterface;

		if (inBodyID == new BodyID())
		{
			// Invalid body id
			mBodyLockMutex = null;
			mBody = null;
		}
		else
		{
			// Get mutex
			mBodyLockMutex = inBodyLockInterface.LockWrite(inBodyID);

			// Get a reference to the body or nullptr when it is no longer valid
			mBody = inBodyLockInterface.TryGetBody(inBodyID);
		}
	}

	/// <summary>
	/// Destructor will unlock the body
	/// </summary>
	public void Dispose()
	{
		BodyLockBaseExtensions.ReleaseLock(ref this);
	}

	// Mixin methods forwarded so they can be called on a `using var` (a using variable cannot be passed by ref)
	public void ReleaseLock() => BodyLockBaseExtensions.ReleaseLock(ref this);
	public bool Succeeded() => BodyLockBaseExtensions.Succeeded(ref this);
	public bool SucceededAndIsInBroadPhase() => BodyLockBaseExtensions.SucceededAndIsInBroadPhase(ref this);
	public Body GetBody() => BodyLockBaseExtensions.GetBody(ref this);
}
