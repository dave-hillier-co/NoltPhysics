// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Diagnostics.CodeAnalysis;

namespace Nolt;

/// <summary>
/// Base class for locking multiple bodies for the duration of the scope of this class (do not use directly)
/// </summary>
/// <remarks>
/// Mixin `BodyLockMultiBase&lt;Write, BodyType&gt;`: the fields, read through these properties, are repeated in
/// every deriving type; the methods live once in <see cref="BodyLockMultiBaseExtensions"/>.
/// BodyType is `const Body` or `Body` in the source, both `Body` here, so it is not a parameter.
/// </remarks>
public interface IBodyLockMultiBase
{
	/// <summary>
	/// Redefine MutexMask
	/// </summary>
	// using MutexMask = BodyLockInterface::MutexMask;  // aliased type written at every use: BodyManager.MutexMask

	static abstract bool Write { get; }

	[UnscopedRef] ref BodyLockInterface mBodyLockInterface { get; }
	[UnscopedRef] ref uint64 mMutexMask { get; }
	[UnscopedRef] ref ReadOnlySpan<BodyID> mBodyIDs { get; }
	[UnscopedRef] ref int mNumBodyIDs { get; }
}

/// <summary>
/// Methods of the mixin BodyLockMultiBase
/// </summary>
public static class BodyLockMultiBaseExtensions
{
	/// <summary>
	/// Explicitly release the locks on all bodies (normally this is done in the destructor)
	/// </summary>
	public static void ReleaseLocks<T>(this ref T inThis) where T : struct, IBodyLockMultiBase, allows ref struct
	{
		if (inThis.mMutexMask != 0)
		{
			if (T.Write)
				inThis.mBodyLockInterface.UnlockWrite(inThis.mMutexMask);
			else
				inThis.mBodyLockInterface.UnlockRead(inThis.mMutexMask);

			inThis.mMutexMask = 0;
			inThis.mBodyIDs = null;
			inThis.mNumBodyIDs = 0;
		}
	}

	/// <summary>
	/// Returns the number of bodies that were locked
	/// </summary>
	public static int GetNumBodies<T>(this ref T inThis) where T : struct, IBodyLockMultiBase, allows ref struct
	{
		return inThis.mNumBodyIDs;
	}

	/// <summary>
	/// Access the body (returns null if body was not properly locked)
	/// </summary>
	public static Body? GetBody<T>(this ref T inThis, int inBodyIndex) where T : struct, IBodyLockMultiBase, allows ref struct
	{
		// Range check
		JPH.Assert(inBodyIndex >= 0 && inBodyIndex < inThis.mNumBodyIDs);

		// Get body ID
		ref readonly BodyID body_id = ref inThis.mBodyIDs[inBodyIndex];
		if (body_id.IsInvalid())
			return null;

		// Get a reference to the body or nullptr when it is no longer valid
		return inThis.mBodyLockInterface.TryGetBody(body_id);
	}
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
public ref struct BodyLockMultiRead : IBodyLockMultiBase
{
	// Fields of BodyLockMultiBase
	private BodyLockInterface mBodyLockInterface;
	private uint64 mMutexMask;
	private ReadOnlySpan<BodyID> mBodyIDs;
	private int mNumBodyIDs;

	static bool IBodyLockMultiBase.Write => false;
	[UnscopedRef] ref BodyLockInterface IBodyLockMultiBase.mBodyLockInterface => ref mBodyLockInterface;
	[UnscopedRef] ref uint64 IBodyLockMultiBase.mMutexMask => ref mMutexMask;
	[UnscopedRef] ref ReadOnlySpan<BodyID> IBodyLockMultiBase.mBodyIDs => ref mBodyIDs;
	[UnscopedRef] ref int IBodyLockMultiBase.mNumBodyIDs => ref mNumBodyIDs;

	// using BodyLockMultiBase::BodyLockMultiBase;
	/// <summary>
	/// Constructor will lock the bodies
	/// </summary>
	public BodyLockMultiRead(BodyLockInterface inBodyLockInterface, ReadOnlySpan<BodyID> inBodyIDs)
	{
		mBodyLockInterface = inBodyLockInterface;
		mMutexMask = inBodyLockInterface.GetMutexMask(inBodyIDs);
		mBodyIDs = inBodyIDs;
		mNumBodyIDs = inBodyIDs.Length;

		if (mMutexMask != 0)
		{
			// Get mutex
			inBodyLockInterface.LockRead(mMutexMask);
		}
	}

	/// <summary>
	/// Destructor will unlock the bodies
	/// </summary>
	public void Dispose()
	{
		BodyLockMultiBaseExtensions.ReleaseLocks(ref this);
	}

	// Mixin methods forwarded so they can be called on a `using var` (a using variable cannot be passed by ref)
	public void ReleaseLocks() => BodyLockMultiBaseExtensions.ReleaseLocks(ref this);
	public int GetNumBodies() => BodyLockMultiBaseExtensions.GetNumBodies(ref this);
	public Body? GetBody(int inBodyIndex) => BodyLockMultiBaseExtensions.GetBody(ref this, inBodyIndex);
}

/// <summary>
/// Specialization that locks multiple bodies for writing to. @see BodyLockMultiRead for usage patterns.
/// </summary>
public ref struct BodyLockMultiWrite : IBodyLockMultiBase
{
	// Fields of BodyLockMultiBase
	private BodyLockInterface mBodyLockInterface;
	private uint64 mMutexMask;
	private ReadOnlySpan<BodyID> mBodyIDs;
	private int mNumBodyIDs;

	static bool IBodyLockMultiBase.Write => true;
	[UnscopedRef] ref BodyLockInterface IBodyLockMultiBase.mBodyLockInterface => ref mBodyLockInterface;
	[UnscopedRef] ref uint64 IBodyLockMultiBase.mMutexMask => ref mMutexMask;
	[UnscopedRef] ref ReadOnlySpan<BodyID> IBodyLockMultiBase.mBodyIDs => ref mBodyIDs;
	[UnscopedRef] ref int IBodyLockMultiBase.mNumBodyIDs => ref mNumBodyIDs;

	// using BodyLockMultiBase::BodyLockMultiBase;
	/// <summary>
	/// Constructor will lock the bodies
	/// </summary>
	public BodyLockMultiWrite(BodyLockInterface inBodyLockInterface, ReadOnlySpan<BodyID> inBodyIDs)
	{
		mBodyLockInterface = inBodyLockInterface;
		mMutexMask = inBodyLockInterface.GetMutexMask(inBodyIDs);
		mBodyIDs = inBodyIDs;
		mNumBodyIDs = inBodyIDs.Length;

		if (mMutexMask != 0)
		{
			// Get mutex
			inBodyLockInterface.LockWrite(mMutexMask);
		}
	}

	/// <summary>
	/// Destructor will unlock the bodies
	/// </summary>
	public void Dispose()
	{
		BodyLockMultiBaseExtensions.ReleaseLocks(ref this);
	}

	// Mixin methods forwarded so they can be called on a `using var` (a using variable cannot be passed by ref)
	public void ReleaseLocks() => BodyLockMultiBaseExtensions.ReleaseLocks(ref this);
	public int GetNumBodies() => BodyLockMultiBaseExtensions.GetNumBodies(ref this);
	public Body? GetBody(int inBodyIndex) => BodyLockMultiBaseExtensions.GetBody(ref this, inBodyIndex);
}
