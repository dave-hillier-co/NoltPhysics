// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Classes
#if JPH_DEBUG_RENDERER

/// <summary>
/// Defines how to color soft body constraints
/// </summary>
public enum ESoftBodyConstraintColor
{
	/// <summary>Draw different types of constraints in different colors</summary>
	ConstraintType,
	/// <summary>Draw constraints in the same group in the same color, non-parallel group will be red</summary>
	ConstraintGroup,
	/// <summary>Draw constraints in the same group in the same color, non-parallel group will be red, and order within each group will be indicated with gradient</summary>
	ConstraintOrder,
}

#endif // JPH_DEBUG_RENDERER

// Array of bodies
// using BodyVector = Array<Body *>;

// Array of body ID's
// using BodyIDVector = Array<BodyID>;

/// <summary>
/// Class that contains all bodies
///
/// WARNING: This class is an internal part of PhysicsSystem, it has no functions that can be called by users of the library.
/// Its functionality is exposed through PhysicsSystem, BodyInterface, BodyLockRead and BodyLockWrite.
/// </summary>
public class BodyManager : IDisposable
{
	/// <summary>
	/// Destructor
	/// </summary>
	public void Dispose()
	{
		using var @lock = new UniqueLock<Lock>(mBodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, EPhysicsLockTypes.BodiesList
#endif
			);

		// Destroy any bodies that are still alive
		foreach (Body b in mBodies)
			if (sIsValidBodyPointer(b))
				sDeleteBody(b);

		foreach (BodyID[] active_bodies in mActiveBodies)
		{
			// delete [] active_bodies;
		}
	}

	/// <summary>
	/// Initialize the manager
	/// </summary>
	public void Init(uint inMaxBodies, uint inNumBodyMutexes, BroadPhaseLayerInterface inLayerInterface)
	{
		using var @lock = new UniqueLock<Lock>(mBodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, EPhysicsLockTypes.BodiesList
#endif
			);

		// Num body mutexes must be a power of two and not bigger than our MutexMask
		uint num_body_mutexes = Clamp<uint>(GetNextPowerOf2(inNumBodyMutexes == 0 ? 2 * (uint)Environment.ProcessorCount : inNumBodyMutexes), 1, sizeof(uint64) * 8);

		// Allocate the body mutexes
		mBodyMutexes.Init(num_body_mutexes);

		// Allocate space for bodies
		mBodies.EnsureCapacity((int)inMaxBodies);
		mBodiesCapacity = (int)inMaxBodies;

		// Allocate space for active bodies
		foreach (ref BodyID[] active_bodies in mActiveBodies.AsSpan())
		{
			JPH.Assert(active_bodies == null);
			active_bodies = new BodyID[inMaxBodies];
		}

		// Allocate space for sequence numbers
		mBodySequenceNumbers.Resize((int)inMaxBodies, (uint8)0);

		// Keep layer interface
		mBroadPhaseLayerInterface = inLayerInterface;
	}

	/// <summary>
	/// Gets the current amount of bodies that are in the body manager
	/// </summary>
	public uint GetNumBodies()
	{
		using var @lock = new UniqueLock<Lock>(mBodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, EPhysicsLockTypes.BodiesList
#endif
			);

		return mNumBodies;
	}

	/// <summary>
	/// Gets the max bodies that we can support
	/// </summary>
	public uint GetMaxBodies() { return (uint)mBodiesCapacity; }

	/// <summary>
	/// Helper struct that counts the number of bodies of each type
	/// </summary>
	public struct BodyStats
	{
		public BodyStats() { }

		/// <summary>Total number of bodies in the body manager</summary>
		public uint mNumBodies = 0;
		/// <summary>Max allowed number of bodies in the body manager (as configured in Init(...))</summary>
		public uint mMaxBodies = 0;

		/// <summary>Number of static bodies</summary>
		public uint mNumBodiesStatic = 0;

		/// <summary>Number of dynamic bodies</summary>
		public uint mNumBodiesDynamic = 0;
		/// <summary>Number of dynamic bodies that are currently active</summary>
		public uint mNumActiveBodiesDynamic = 0;

		/// <summary>Number of kinematic bodies</summary>
		public uint mNumBodiesKinematic = 0;
		/// <summary>Number of kinematic bodies that are currently active</summary>
		public uint mNumActiveBodiesKinematic = 0;

		/// <summary>Number of soft bodies</summary>
		public uint mNumSoftBodies = 0;
		/// <summary>Number of soft bodies that are currently active</summary>
		public uint mNumActiveSoftBodies = 0;
	}

	/// <summary>
	/// Get stats about the bodies in the body manager (slow, iterates through all bodies)
	/// </summary>
	public BodyStats GetBodyStats()
	{
		using var @lock = new UniqueLock<Lock>(mBodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, EPhysicsLockTypes.BodiesList
#endif
			);

		BodyStats stats = new BodyStats();
		stats.mNumBodies = mNumBodies;
		stats.mMaxBodies = (uint)mBodiesCapacity;

		foreach (Body body in mBodies)
			if (sIsValidBodyPointer(body))
			{
				if (body.IsSoftBody())
				{
					stats.mNumSoftBodies++;
					if (body.IsActive())
						stats.mNumActiveSoftBodies++;
				}
				else
				{
					switch (body.GetMotionType())
					{
					case EMotionType.Static:
						stats.mNumBodiesStatic++;
						break;

					case EMotionType.Dynamic:
						stats.mNumBodiesDynamic++;
						if (body.IsActive())
							stats.mNumActiveBodiesDynamic++;
						break;

					case EMotionType.Kinematic:
						stats.mNumBodiesKinematic++;
						if (body.IsActive())
							stats.mNumActiveBodiesKinematic++;
						break;
					}
				}
			}

		return stats;
	}

	/// <summary>
	/// Create a body using creation settings. The returned body will not be part of the body manager yet.
	/// </summary>
	public Body AllocateBody(BodyCreationSettings inBodyCreationSettings)
	{
		// Fill in basic properties
		Body body;
		if (inBodyCreationSettings.HasMassProperties())
		{
			BodyWithMotionProperties bmp = new BodyWithMotionProperties();
			body = bmp;
			body.mMotionProperties = bmp.mMotionProperties;
		}
		else
		{
			body = new Body();
		}
		body.mBodyType = EBodyType.RigidBody;
		body.ApplyBodyCreationSettings(inBodyCreationSettings, mBroadPhaseLayerInterface!);

		return body;
	}

	/// <summary>
	/// Create a soft body using creation settings. The returned body will not be part of the body manager yet.
	/// </summary>
	public Body AllocateSoftBody(SoftBodyCreationSettings inSoftBodyCreationSettings)
	{
		// Fill in basic properties
		SoftBodyWithMotionPropertiesAndShape bmp = new SoftBodyWithMotionPropertiesAndShape();
		SoftBodyMotionProperties mp = bmp.mMotionProperties;
		SoftBodyShape shape = bmp.mShape;
		Body body = bmp;
		shape.mSoftBodyMotionProperties = mp;
		body.mBodyType = EBodyType.SoftBody;
		body.mMotionProperties = mp;
		body.mShape = shape;
		body.ApplySoftBodyCreationSettings(inSoftBodyCreationSettings, mBroadPhaseLayerInterface!);

		return body;
	}

	/// <summary>
	/// Free a body that has not been added to the body manager yet (if it has, use DestroyBodies).
	/// </summary>
	public void FreeBody(Body inBody)
	{
		JPH.Assert(inBody.GetID().IsInvalid(), "This function should only be called on a body that doesn't have an ID yet, use DestroyBody otherwise");

		sDeleteBody(inBody);
	}

	/// <summary>
	/// Add a body to the body manager, assigning it the next available ID. Returns false if no more IDs are available.
	/// </summary>
	public bool AddBody(Body ioBody)
	{
		// Return error when body was already added
		if (!ioBody.GetID().IsInvalid())
			return false;

		// Determine next free index
		uint32 idx;
		{
			using var @lock = new UniqueLock<Lock>(mBodiesMutex
#if JPH_ENABLE_ASSERTS
				, this, EPhysicsLockTypes.BodiesList
#endif
				);

			if (mBodyIDFreeListStart != cBodyIDFreeListEnd)
			{
				// Pop an item from the freelist
				JPH.Assert((mBodyIDFreeListStart & cIsFreedBody) != 0);
				idx = (uint32)(mBodyIDFreeListStart >> (int)cFreedBodyIndexShift);
				JPH.Assert(!sIsValidBodyPointer(mBodies[(int)idx]));
				mBodyIDFreeListStart = mBodyFreeListNext[(int)idx];
				mBodies[(int)idx] = ioBody;
			}
			else
			{
				if (mBodies.Count < mBodiesCapacity)
				{
					// Allocate a new entry, note that the array should not actually resize since we've reserved it at init time
					idx = (uint32)mBodies.Count;
					mBodies.Add(ioBody);
					mBodyFreeListNext.Add(0);
				}
				else
				{
					// Out of bodies
					return false;
				}
			}

			// Update cached number of bodies
			mNumBodies++;
		}

		// Get next sequence number and assign the ID
		uint8 seq_no = GetNextSequenceNumber((int)idx);
		ioBody.mID = new BodyID(idx, seq_no);
		return true;
	}

	/// <summary>
	/// Add a body to the body manager, assigning it a custom ID. Returns false if the ID is not valid.
	/// </summary>
	public bool AddBodyWithCustomID(Body ioBody, in BodyID inBodyID)
	{
		// Return error when body was already added
		if (!ioBody.GetID().IsInvalid())
			return false;

		{
			using var @lock = new UniqueLock<Lock>(mBodiesMutex
#if JPH_ENABLE_ASSERTS
				, this, EPhysicsLockTypes.BodiesList
#endif
				);

			// Check if index is beyond the max body ID
			uint32 idx = inBodyID.GetIndex();
			if (idx >= mBodiesCapacity)
				return false; // Return error

			if (idx < mBodies.Count)
			{
				// Body array entry has already been allocated, check if there's a free body here
				if (sIsValidBodyPointer(mBodies[(int)idx]))
					return false; // Return error

				// Remove the entry from the freelist
				nuint idx_start = mBodyIDFreeListStart >> (int)cFreedBodyIndexShift;
				if (idx == idx_start)
				{
					// First entry, easy to remove, the start of the list is our next
					mBodyIDFreeListStart = mBodyFreeListNext[(int)idx];
				}
				else
				{
					// Loop over the freelist and find the entry in the freelist pointing to our index
					// TODO: This is O(N), see if this becomes a performance problem (don't want to put the freed bodies in a double linked list)
					nuint cur, next;
					for (cur = idx_start; cur != cBodyIDFreeListEnd >> (int)cFreedBodyIndexShift; cur = next)
					{
						next = mBodyFreeListNext[(int)cur] >> (int)cFreedBodyIndexShift;
						if (next == idx)
						{
							mBodyFreeListNext[(int)cur] = mBodyFreeListNext[(int)idx];
							break;
						}
					}
					JPH.Assert(cur != cBodyIDFreeListEnd >> (int)cFreedBodyIndexShift);
				}

				// Put the body in the slot
				mBodies[(int)idx] = ioBody;
			}
			else
			{
				// Ensure that all body IDs up to this body ID have been allocated and added to the free list
				while (idx > mBodies.Count)
				{
					// Push the id onto the freelist
					mBodies.Add(null!);
					mBodyFreeListNext.Add(mBodyIDFreeListStart);
					mBodyIDFreeListStart = ((nuint)(mBodies.Count - 1) << (int)cFreedBodyIndexShift) | cIsFreedBody;
				}

				// Add the element to the list
				mBodies.Add(ioBody);
				mBodyFreeListNext.Add(0);
			}

			// Update cached number of bodies
			mNumBodies++;

			// A custom ID establishes the current sequence number for this slot.
			// Keep normal allocation from immediately reissuing the same ID after this body is destroyed.
			mBodySequenceNumbers[(int)idx] = inBodyID.GetSequenceNumber();
		}

		// Assign the ID
		ioBody.mID = inBodyID;
		return true;
	}

	/// <summary>
	/// Remove a list of bodies from the body manager
	/// </summary>
	public void RemoveBodies(ReadOnlySpan<BodyID> inBodyIDs, Span<Body> outBodies)
	{
		// Don't take lock if no bodies are to be destroyed
		if (inBodyIDs.Length <= 0)
			return;

		using var @lock = new UniqueLock<Lock>(mBodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, EPhysicsLockTypes.BodiesList
#endif
			);

		// Update cached number of bodies
		JPH.Assert(mNumBodies >= (uint)inBodyIDs.Length);
		mNumBodies -= (uint)inBodyIDs.Length;

		for (int b = 0, b_end = inBodyIDs.Length; b < b_end; b++)
		{
			// Remove body
			Body body = RemoveBodyInternal(inBodyIDs[b]);

			// Clear the ID
			body.mID = new BodyID();

			// Return the body to the caller
			if (!outBodies.IsEmpty)
			{
				outBodies[0] = body;
				outBodies = outBodies.Slice(1);
			}
		}

#if DEBUG && JPH_ENABLE_ASSERTS
		ValidateFreeList();
#endif // defined(JPH_DEBUG) && _defined(JPH_ENABLE_ASSERTS)
	}

	/// <summary>
	/// Remove a set of bodies from the body manager and frees them.
	/// </summary>
	public void DestroyBodies(ReadOnlySpan<BodyID> inBodyIDs)
	{
		// Don't take lock if no bodies are to be destroyed
		if (inBodyIDs.Length <= 0)
			return;

		using var @lock = new UniqueLock<Lock>(mBodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, EPhysicsLockTypes.BodiesList
#endif
			);

		// Update cached number of bodies
		JPH.Assert(mNumBodies >= (uint)inBodyIDs.Length);
		mNumBodies -= (uint)inBodyIDs.Length;

		for (int b = 0, b_end = inBodyIDs.Length; b < b_end; b++)
		{
			// Remove body
			Body body = RemoveBodyInternal(inBodyIDs[b]);

			// Free the body
			sDeleteBody(body);
		}

#if DEBUG && JPH_ENABLE_ASSERTS
		ValidateFreeList();
#endif // defined(JPH_DEBUG) && _defined(JPH_ENABLE_ASSERTS)
	}

	/// <summary>
	/// Activate a list of bodies.
	/// This function should only be called when an exclusive lock for the bodies are held.
	/// </summary>
	public void ActivateBodies(ReadOnlySpan<BodyID> inBodyIDs)
	{
		// Don't take lock if no bodies are to be activated
		if (inBodyIDs.Length <= 0)
			return;

		using var @lock = new UniqueLock<Lock>(mActiveBodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, EPhysicsLockTypes.ActiveBodiesList
#endif
			);

#if JPH_ENABLE_ASSERTS
		JPH.Assert(!mActiveBodiesLocked || sOverrideAllowActivation);
#endif

		for (int b = 0, b_end = inBodyIDs.Length; b < b_end; b++)
			if (!inBodyIDs[b].IsInvalid())
			{
				BodyID body_id = inBodyIDs[b];
				Body body = mBodies[(int)body_id.GetIndex()];

				JPH.Assert(body.GetID() == body_id);
				JPH.Assert(body.IsInBroadPhase(), "Use BodyInterface::AddBody to add the body first!");

				if (!body.IsStatic())
				{
					// Reset sleeping timer so that we don't immediately go to sleep again
					body.ResetSleepTimer();

					// Check if we're sleeping
					if (body.mMotionProperties.GetIndexInActiveBodiesInternal() == Body.cInactiveIndex)
					{
						AddBodyToActiveBodies(body);

						// Call activation listener
						if (mActivationListener != null)
							mActivationListener.OnBodyActivated(body_id, body.GetUserData());
					}
				}
			}
	}

	/// <summary>
	/// Deactivate a list of bodies.
	/// This function should only be called when an exclusive lock for the bodies are held.
	/// </summary>
	public void DeactivateBodies(ReadOnlySpan<BodyID> inBodyIDs)
	{
		// Don't take lock if no bodies are to be deactivated
		if (inBodyIDs.Length <= 0)
			return;

		using var @lock = new UniqueLock<Lock>(mActiveBodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, EPhysicsLockTypes.ActiveBodiesList
#endif
			);

#if JPH_ENABLE_ASSERTS
		JPH.Assert(!mActiveBodiesLocked || sOverrideAllowDeactivation);
#endif

		for (int b = 0, b_end = inBodyIDs.Length; b < b_end; b++)
			if (!inBodyIDs[b].IsInvalid())
			{
				BodyID body_id = inBodyIDs[b];
				Body body = mBodies[(int)body_id.GetIndex()];

				JPH.Assert(body.GetID() == body_id);
				JPH.Assert(body.IsInBroadPhase(), "Use BodyInterface::AddBody to add the body first!");

				if (body.IsActive())
				{
					// Remove the body from the active bodies list
					RemoveBodyFromActiveBodies(body);

					// Mark this body as no longer active
					body.mMotionProperties.mIslandIndex = Body.cInactiveIndex;


					// Reset velocity
					body.mMotionProperties.mLinearVelocity = Vec3.sZero();
					body.mMotionProperties.mAngularVelocity = Vec3.sZero();

					// Call activation listener
					if (mActivationListener != null)
						mActivationListener.OnBodyDeactivated(body_id, body.GetUserData());
				}
			}
	}

	/// <summary>
	/// Update the motion quality for a body
	/// </summary>
	public void SetMotionQuality(Body ioBody, EMotionQuality inMotionQuality)
	{
		MotionProperties? mp = ioBody.GetMotionPropertiesUnchecked();
		if (mp != null && mp.GetMotionQuality() != inMotionQuality)
		{
			using var @lock = new UniqueLock<Lock>(mActiveBodiesMutex
#if JPH_ENABLE_ASSERTS
				, this, EPhysicsLockTypes.ActiveBodiesList
#endif
				);

#if JPH_ENABLE_ASSERTS
			JPH.Assert(!mActiveBodiesLocked);
#endif

			bool is_active = ioBody.IsActive();
			if (is_active && mp.GetMotionQuality() == EMotionQuality.LinearCast)
				--mNumActiveCCDBodies;

			mp.mMotionQuality = inMotionQuality;

			if (is_active && mp.GetMotionQuality() == EMotionQuality.LinearCast)
				++mNumActiveCCDBodies;
		}
	}

	/// <summary>
	/// Get copy of the list of active bodies under protection of a lock.
	/// </summary>
	public void GetActiveBodies(EBodyType inType, ref BodyIDVector outBodyIDs)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("GetActiveBodies");
#endif

		using var @lock = new UniqueLock<Lock>(mActiveBodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, EPhysicsLockTypes.ActiveBodiesList
#endif
			);

		BodyID[] active_bodies = mActiveBodies[(int)inType];
		outBodyIDs.Assign(active_bodies.AsSpan(0, (int)Volatile.Read(ref mNumActiveBodies[(int)inType])));
	}

	/// <summary>
	/// Get the list of active bodies. Note: Not thread safe. The active bodies list can change at any moment.
	/// </summary>
	public BodyID[] GetActiveBodiesUnsafe(EBodyType inType) { return mActiveBodies[(int)inType]; }

	/// <summary>
	/// Get the number of active bodies.
	/// </summary>
	public uint32 GetNumActiveBodies(EBodyType inType) { return Volatile.Read(ref mNumActiveBodies[(int)inType]); }

	/// <summary>
	/// Get the number of active bodies that are using continuous collision detection
	/// </summary>
	public uint32 GetNumActiveCCDBodies() { return mNumActiveCCDBodies; }

	/// <summary>
	/// Listener that is notified whenever a body is activated/deactivated
	/// </summary>
	public void SetBodyActivationListener(BodyActivationListener? inListener)
	{
		using var @lock = new UniqueLock<Lock>(mActiveBodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, EPhysicsLockTypes.ActiveBodiesList
#endif
			);

		mActivationListener = inListener;
	}
	public BodyActivationListener? GetBodyActivationListener() { return mActivationListener; }

	/// <summary>
	/// Check if this is a valid body pointer. When a body is freed the memory that the pointer occupies is reused to store a freelist.
	/// </summary>
	public static bool sIsValidBodyPointer(Body inBody) { return inBody != null; }

	/// <summary>
	/// Get all bodies. Note that this can contain invalid body pointers, call sIsValidBodyPointer to check.
	/// </summary>
	// public BodyVector GetBodies() { return mBodies; } // const overload, identical once const is dropped

	/// <summary>
	/// Get all bodies. Note that this can contain invalid body pointers, call sIsValidBodyPointer to check.
	/// </summary>
	public BodyVector GetBodies() { return mBodies; }

	/// <summary>
	/// Get all body IDs under the protection of a lock
	/// </summary>
	public void GetBodyIDs(ref BodyIDVector outBodies)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("GetBodyIDs");
#endif

		using var @lock = new UniqueLock<Lock>(mBodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, EPhysicsLockTypes.BodiesList
#endif
			);

		// Reserve space for all bodies
		outBodies.Clear();
		outBodies.EnsureCapacity((int)mNumBodies);

		// Iterate the list and find the bodies that are not null
		foreach (Body b in mBodies)
			if (sIsValidBodyPointer(b))
				outBodies.Add(b.GetID());

		// Validate that our reservation was correct
		JPH.Assert(outBodies.Count == mNumBodies);
	}

	/// <summary>
	/// Access a body (not protected by lock)
	/// </summary>
	// public Body GetBody(in BodyID inID) { return mBodies[(int)inID.GetIndex()]; } // const overload, identical once const is dropped

	/// <summary>
	/// Access a body (not protected by lock)
	/// </summary>
	public Body GetBody(in BodyID inID) { return mBodies[(int)inID.GetIndex()]; }

	/// <summary>
	/// Access a body, will return a nullptr if the body ID is no longer valid (not protected by lock)
	/// </summary>
	// public Body? TryGetBody(in BodyID inID) // const overload, identical once const is dropped
	// {
	// 	uint32 idx = inID.GetIndex();
	// 	if (idx >= mBodies.Count)
	// 		return null;
	//
	// 	Body body = mBodies[(int)idx];
	// 	if (sIsValidBodyPointer(body) && body.GetID() == inID)
	// 		return body;
	//
	// 	return null;
	// }

	/// <summary>
	/// Access a body, will return a nullptr if the body ID is no longer valid (not protected by lock)
	/// </summary>
	public Body? TryGetBody(in BodyID inID)
	{
		uint32 idx = inID.GetIndex();
		if (idx >= mBodies.Count)
			return null;

		Body body = mBodies[(int)idx];
		if (sIsValidBodyPointer(body) && body.GetID() == inID)
			return body;

		return null;
	}

	/// <summary>
	/// Access the mutex for a single body
	/// </summary>
	public SharedMutex GetMutexForBody(in BodyID inID) { return mBodyMutexes.GetMutexByObjectIndex(inID.GetIndex()); }

	// Bodies are protected using an array of mutexes (so a fixed number, not 1 per body). Each bit in this mask indicates a locked mutex.
	// using MutexMask = uint64;

	// @name Batch body mutex access (do not use directly)
	// @{
	public uint64 GetAllBodiesMutexMask() { return mBodyMutexes.GetNumMutexes() == sizeof(uint64) * 8 ? ~(uint64)0 : ((uint64)1 << (int)mBodyMutexes.GetNumMutexes()) - 1; }
	public uint64 GetMutexMask(ReadOnlySpan<BodyID> inBodies)
	{
		JPH.Assert(sizeof(uint64) * 8 >= mBodyMutexes.GetNumMutexes(), "MutexMask must have enough bits");

		if (inBodies.Length >= (int)mBodyMutexes.GetNumMutexes())
		{
			// Just lock everything if there are too many bodies
			return GetAllBodiesMutexMask();
		}
		else
		{
			uint64 mask = 0;
			for (int b = 0, b_end = inBodies.Length; b < b_end; ++b)
				if (!inBodies[b].IsInvalid())
				{
					uint32 index = mBodyMutexes.GetMutexIndex(inBodies[b].GetIndex());
					mask |= ((uint64)1 << (int)index);
				}
			return mask;
		}
	}
	public void LockRead(uint64 inMutexMask)
	{
#if JPH_ENABLE_ASSERTS
		PhysicsLock.sCheckLock(this, EPhysicsLockTypes.PerBody);
#endif

		int index = 0;
		for (uint64 mask = inMutexMask; mask != 0; mask >>= 1, index++)
			if ((mask & 1) != 0)
				mBodyMutexes.GetMutexByIndex((uint32)index).EnterReadLock();
	}
	public void UnlockRead(uint64 inMutexMask)
	{
#if JPH_ENABLE_ASSERTS
		PhysicsLock.sCheckUnlock(this, EPhysicsLockTypes.PerBody);
#endif

		int index = 0;
		for (uint64 mask = inMutexMask; mask != 0; mask >>= 1, index++)
			if ((mask & 1) != 0)
				mBodyMutexes.GetMutexByIndex((uint32)index).ExitReadLock();
	}
	public void LockWrite(uint64 inMutexMask)
	{
#if JPH_ENABLE_ASSERTS
		PhysicsLock.sCheckLock(this, EPhysicsLockTypes.PerBody);
#endif

		int index = 0;
		for (uint64 mask = inMutexMask; mask != 0; mask >>= 1, index++)
			if ((mask & 1) != 0)
				mBodyMutexes.GetMutexByIndex((uint32)index).EnterWriteLock();
	}
	public void UnlockWrite(uint64 inMutexMask)
	{
#if JPH_ENABLE_ASSERTS
		PhysicsLock.sCheckUnlock(this, EPhysicsLockTypes.PerBody);
#endif

		int index = 0;
		for (uint64 mask = inMutexMask; mask != 0; mask >>= 1, index++)
			if ((mask & 1) != 0)
				mBodyMutexes.GetMutexByIndex((uint32)index).ExitWriteLock();
	}
	// @}

	/// <summary>
	/// Lock all bodies. This should only be done during PhysicsSystem::Update().
	/// </summary>
	public void LockAllBodies()
	{
#if JPH_ENABLE_ASSERTS
		PhysicsLock.sCheckLock(this, EPhysicsLockTypes.PerBody);
#endif
		mBodyMutexes.LockAll();

		PhysicsLock.sLock(mBodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, EPhysicsLockTypes.BodiesList
#endif
			);
	}

	/// <summary>
	/// Unlock all bodies. This should only be done during PhysicsSystem::Update().
	/// </summary>
	public void UnlockAllBodies()
	{
		PhysicsLock.sUnlock(mBodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, EPhysicsLockTypes.BodiesList
#endif
			);

#if JPH_ENABLE_ASSERTS
		PhysicsLock.sCheckUnlock(this, EPhysicsLockTypes.PerBody);
#endif
		mBodyMutexes.UnlockAll();
	}

	/// <summary>
	/// Set the Body::EFlags::InvalidateContactCache flag for the specified body. This means that the collision cache is invalid for any body pair involving that body until the next physics step.
	/// </summary>
	public void InvalidateContactCacheForBody(Body ioBody)
	{
		// If this is the first time we flip the collision cache invalid flag, we need to add it to an internal list to ensure we reset the flag at the end of the physics update
		if (ioBody.InvalidateContactCacheInternal())
		{
			using var @lock = mBodiesCacheInvalidMutex.EnterScope();
			mBodiesCacheInvalid.Add(ioBody.GetID());
		}
	}

	/// <summary>
	/// Reset the Body::EFlags::InvalidateContactCache flag for all bodies. All contact pairs in the contact cache will now by valid again.
	/// </summary>
	public void ValidateContactCacheForAllBodies()
	{
		using var @lock = mBodiesCacheInvalidMutex.EnterScope();

		foreach (BodyID b in mBodiesCacheInvalid)
		{
			// The body may have been removed between the call to InvalidateContactCacheForBody and this call, so check if it still exists
			Body? body = TryGetBody(b);
			if (body != null)
				body.ValidateContactCacheInternal();
		}
		mBodiesCacheInvalid.Clear();
	}

	/// <summary>
	/// Return the BroadPhaseLayerInterface that this class has been initialized with
	/// </summary>
	public BroadPhaseLayerInterface GetBroadPhaseLayerInterface() { return mBroadPhaseLayerInterface!; }

	/// <summary>
	/// Saving state for replay
	/// </summary>
	public void SaveState(StateRecorder inStream, StateRecorderFilter? inFilter)
	{
		{
			LockAllBodies();

			// Determine which bodies to save
			List<Body> bodies = new List<Body>();
			bodies.EnsureCapacity((int)mNumBodies);
			foreach (Body b in mBodies)
				if (sIsValidBodyPointer(b) && b.IsInBroadPhase() && (inFilter == null || inFilter.ShouldSaveBody(b)))
					bodies.Add(b);

			// Write state of bodies
			uint32 num_bodies = (uint32)bodies.Count;
			inStream.Write(num_bodies);
			foreach (Body b in bodies)
			{
				inStream.Write(b.GetID());
				inStream.Write(b.IsActive());
				b.SaveState(inStream);
			}

			UnlockAllBodies();
		}
	}

	/// <summary>
	/// Restoring state for replay. Returns false if failed.
	/// </summary>
	public bool RestoreState(StateRecorder inStream)
	{
		BodyIDVector bodies_to_activate = new BodyIDVector(), bodies_to_deactivate = new BodyIDVector();

		{
			LockAllBodies();

			if (inStream.IsValidating())
			{
				// Read state of bodies, note this reads it in a way to be consistent with validation
				uint32 old_num_bodies = 0;
				foreach (Body b in mBodies)
					if (sIsValidBodyPointer(b) && b.IsInBroadPhase())
						++old_num_bodies;
				uint32 num_bodies = old_num_bodies; // Initialize to current value for validation
				inStream.Read(ref num_bodies);
				if (num_bodies != old_num_bodies)
				{
					JPH.Assert(false, "Cannot handle adding/removing bodies");
					UnlockAllBodies();
					return false;
				}

				foreach (Body b in mBodies)
					if (sIsValidBodyPointer(b) && b.IsInBroadPhase())
					{
						BodyID body_id = b.GetID(); // Initialize to current value for validation
						inStream.Read(ref body_id);
						if (body_id != b.GetID())
						{
							JPH.Assert(false, "Cannot handle adding/removing bodies");
							UnlockAllBodies();
							return false;
						}
						bool is_active = b.IsActive(); // Initialize to current value for validation
						inStream.Read(ref is_active);
						if (is_active != b.IsActive())
						{
							if (is_active)
								bodies_to_activate.Add(body_id);
							else
								bodies_to_deactivate.Add(body_id);
						}
						b.RestoreState(inStream);
					}
			}
			else
			{
				// Not validating, we can be a bit more loose, read number of bodies
				uint32 num_bodies = 0;
				inStream.Read(ref num_bodies);

				// Iterate over the stored bodies and restore their state
				for (uint32 idx = 0; idx < num_bodies; ++idx)
				{
					BodyID body_id = new BodyID();
					inStream.Read(ref body_id);
					Body? b = TryGetBody(body_id);
					if (b == null)
					{
						JPH.Assert(false, "Restoring state for non-existing body");
						UnlockAllBodies();
						return false;
					}
					bool is_active = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
					inStream.Read(ref is_active);
					if (is_active != b.IsActive())
					{
						if (is_active)
							bodies_to_activate.Add(body_id);
						else
							bodies_to_deactivate.Add(body_id);
					}
					b.RestoreState(inStream);
				}
			}

			UnlockAllBodies();
		}

		{
			using var @lock = new UniqueLock<Lock>(mActiveBodiesMutex
#if JPH_ENABLE_ASSERTS
				, this, EPhysicsLockTypes.ActiveBodiesList
#endif
				);

			foreach (BodyID body_id in bodies_to_activate)
			{
				Body? body = TryGetBody(body_id);
				AddBodyToActiveBodies(body!);
			}

			foreach (BodyID body_id in bodies_to_deactivate)
			{
				Body? body = TryGetBody(body_id);
				RemoveBodyFromActiveBodies(body!);
			}
		}

		return true;
	}

	/// <summary>
	/// Save the state of a single body for replay
	/// </summary>
	public void SaveBodyState(Body inBody, StateRecorder inStream)
	{
		inStream.Write(inBody.IsActive());

		inBody.SaveState(inStream);
	}

	/// <summary>
	/// Save the state of a single body for replay
	/// </summary>
	public void RestoreBodyState(Body ioBody, StateRecorder inStream)
	{
		bool is_active = ioBody.IsActive();
		inStream.Read(ref is_active);

		ioBody.RestoreState(inStream);

		if (is_active != ioBody.IsActive())
		{
			using var @lock = new UniqueLock<Lock>(mActiveBodiesMutex
#if JPH_ENABLE_ASSERTS
				, this, EPhysicsLockTypes.ActiveBodiesList
#endif
				);

#if JPH_ENABLE_ASSERTS
			JPH.Assert(!mActiveBodiesLocked || sOverrideAllowActivation);
#endif

			if (is_active)
				AddBodyToActiveBodies(ioBody);
			else
				RemoveBodyFromActiveBodies(ioBody);
		}
	}

#if JPH_DEBUG_RENDERER
	public enum EShapeColor
	{
		/// <summary>Random color per instance</summary>
		InstanceColor,
		/// <summary>Convex = green, scaled = yellow, compound = orange, mesh = red</summary>
		ShapeTypeColor,
		/// <summary>Static = grey, keyframed = green, dynamic = random color per instance</summary>
		MotionTypeColor,
		/// <summary>Static = grey, keyframed = green, dynamic = yellow, sleeping = red</summary>
		SleepColor,
		/// <summary>Static = grey, active = random color per island, sleeping = light grey</summary>
		IslandColor,
		/// <summary>Color as defined by the PhysicsMaterial of the shape</summary>
		MaterialColor,
	}

	/// <summary>
	/// Draw settings
	///
	/// Note that there are several debug drawing features that are not exposed through this interface since they use information
	/// that is only available deep inside the simulation update and are mostly there to facilitate debugging Jolt. These options
	/// use DebugRenderer::sInstance to draw.
	///
	/// E.g.:
	/// * To draw contact information, use ContactConstraintManager::sDrawContactManifolds.
	/// * To draw when continuous collision detection is used, use PhysicsSystem::sDrawMotionQualityLinearCast.
	/// * To draw what's going on in a CharacterVirtual update, use CharacterVirtual::sDrawConstraints, CharacterVirtual::sDrawWalkStairs and CharacterVirtual::sDrawStickToFloor.
	/// * To draw the volume of water that interacts with a shape, use Shape::sDrawSubmergedVolumes.
	/// </summary>
	public struct DrawSettings
	{
		public DrawSettings() { }

		/// <summary>Draw the GetSupport() function, used for convex collision detection</summary>
		public bool mDrawGetSupportFunction = false;
		/// <summary>When drawing the support function, also draw which direction mapped to a specific support point</summary>
		public bool mDrawSupportDirection = false;
		/// <summary>Draw the faces that were found colliding during collision detection</summary>
		public bool mDrawGetSupportingFace = false;
		/// <summary>Draw the shapes of all bodies</summary>
		public bool mDrawShape = true;
		/// <summary>When mDrawShape is true and this is true, the shapes will be drawn in wireframe instead of solid.</summary>
		public bool mDrawShapeWireframe = false;
		/// <summary>Coloring scheme to use for shapes</summary>
		public EShapeColor mDrawShapeColor = EShapeColor.MotionTypeColor;
		/// <summary>Draw a bounding box per body</summary>
		public bool mDrawBoundingBox = false;
		/// <summary>Draw the center of mass for each body</summary>
		public bool mDrawCenterOfMassTransform = false;
		/// <summary>Draw the world transform (which can be different than the center of mass) for each body</summary>
		public bool mDrawWorldTransform = false;
		/// <summary>Draw the velocity vector for each body</summary>
		public bool mDrawVelocity = false;
		/// <summary>Draw the mass and inertia (as the box equivalent) for each body</summary>
		public bool mDrawMassAndInertia = false;
		/// <summary>Draw stats regarding the sleeping algorithm of each body</summary>
		public bool mDrawSleepStats = false;
		/// <summary>Draw the vertices of soft bodies</summary>
		public bool mDrawSoftBodyVertices = false;
		/// <summary>Draw the velocities of the vertices of soft bodies</summary>
		public bool mDrawSoftBodyVertexVelocities = false;
		/// <summary>Draw the edge constraints of soft bodies</summary>
		public bool mDrawSoftBodyEdgeConstraints = false;
		/// <summary>Draw the bend constraints of soft bodies</summary>
		public bool mDrawSoftBodyBendConstraints = false;
		/// <summary>Draw the volume constraints of soft bodies</summary>
		public bool mDrawSoftBodyVolumeConstraints = false;
		/// <summary>Draw the skin constraints of soft bodies</summary>
		public bool mDrawSoftBodySkinConstraints = false;
		/// <summary>Draw the LRA constraints of soft bodies</summary>
		public bool mDrawSoftBodyLRAConstraints = false;
		/// <summary>Draw the rods of soft bodies</summary>
		public bool mDrawSoftBodyRods = false;
		/// <summary>Draw the rod states (orientation and angular velocity) of soft bodies</summary>
		public bool mDrawSoftBodyRodStates = false;
		/// <summary>Draw the rod bend twist constraints of soft bodies</summary>
		public bool mDrawSoftBodyRodBendTwistConstraints = false;
		/// <summary>Draw the predicted bounds of soft bodies</summary>
		public bool mDrawSoftBodyPredictedBounds = false;
		/// <summary>Coloring scheme to use for soft body constraints</summary>
		public ESoftBodyConstraintColor mDrawSoftBodyConstraintColor = ESoftBodyConstraintColor.ConstraintType;
	}

	/// <summary>
	/// Draw the state of the bodies (debugging purposes)
	/// </summary>
	public void Draw(in DrawSettings inDrawSettings, in PhysicsSettings inPhysicsSettings, DebugRenderer inRenderer, BodyDrawFilter? inBodyFilter = null)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("Draw");
#endif

		LockAllBodies();

		foreach (Body body in mBodies)
			if (sIsValidBodyPointer(body) && body.IsInBroadPhase() && (inBodyFilter == null || inBodyFilter.ShouldDraw(body)))
			{
				JPH.Assert(mBodies[(int)body.GetID().GetIndex()] == body);

				bool is_sensor = body.IsSensor();

				// Determine drawing mode
				Color color = new Color();
				if (is_sensor)
					color = Color.sYellow;
				else
					switch (inDrawSettings.mDrawShapeColor)
					{
					case EShapeColor.InstanceColor:
						// Each instance has own color
						color = Color.sGetDistinctColor((int)body.mID.GetIndex());
						break;

					case EShapeColor.ShapeTypeColor:
						color = ShapeFunctions.sGet(body.GetShape().GetSubType()).mColor;
						break;

					case EShapeColor.MotionTypeColor:
						// Determine color based on motion type
						switch (body.mMotionType)
						{
						case EMotionType.Static:
							color = Color.sGrey;
							break;

						case EMotionType.Kinematic:
							color = Color.sGreen;
							break;

						case EMotionType.Dynamic:
							color = Color.sGetDistinctColor((int)body.mID.GetIndex());
							break;

						default:
							JPH.Assert(false);
							color = Color.sBlack;
							break;
						}
						break;

					case EShapeColor.SleepColor:
						// Determine color based on motion type
						switch (body.mMotionType)
						{
						case EMotionType.Static:
							color = Color.sGrey;
							break;

						case EMotionType.Kinematic:
							color = body.IsActive() ? Color.sGreen : Color.sRed;
							break;

						case EMotionType.Dynamic:
							color = body.IsActive() ? Color.sYellow : Color.sRed;
							break;

						default:
							JPH.Assert(false);
							color = Color.sBlack;
							break;
						}
						break;

					case EShapeColor.IslandColor:
						// Determine color based on motion type
						switch (body.mMotionType)
						{
						case EMotionType.Static:
							color = Color.sGrey;
							break;

						case EMotionType.Kinematic:
						case EMotionType.Dynamic:
							{
								uint32 idx = body.GetMotionProperties().GetIslandIndexInternal();
								color = idx != Body.cInactiveIndex ? Color.sGetDistinctColor((int)idx) : Color.sLightGrey;
							}
							break;

						default:
							JPH.Assert(false);
							color = Color.sBlack;
							break;
						}
						break;

					case EShapeColor.MaterialColor:
						color = Color.sWhite;
						break;

					default:
						JPH.Assert(false);
						color = Color.sBlack;
						break;
					}

				// Draw the results of GetSupportFunction
				if (inDrawSettings.mDrawGetSupportFunction)
					body.mShape.DrawGetSupportFunction(inRenderer, body.GetCenterOfMassTransform(), Vec3.sOne(), color, inDrawSettings.mDrawSupportDirection);

				// Draw the results of GetSupportingFace
				if (inDrawSettings.mDrawGetSupportingFace)
					body.mShape.DrawGetSupportingFace(inRenderer, body.GetCenterOfMassTransform(), Vec3.sOne());

				// Draw the shape
				if (inDrawSettings.mDrawShape)
					body.mShape.Draw(inRenderer, body.GetCenterOfMassTransform(), Vec3.sOne(), color, inDrawSettings.mDrawShapeColor == EShapeColor.MaterialColor, inDrawSettings.mDrawShapeWireframe || is_sensor);

				// Draw bounding box
				if (inDrawSettings.mDrawBoundingBox)
					inRenderer.DrawWireBox(body.mBounds, color);

				// Draw center of mass transform
				if (inDrawSettings.mDrawCenterOfMassTransform)
					inRenderer.DrawCoordinateSystem(body.GetCenterOfMassTransform(), 0.2f);

				// Draw world transform
				if (inDrawSettings.mDrawWorldTransform)
					inRenderer.DrawCoordinateSystem(body.GetWorldTransform(), 0.2f);

				// Draw world space linear and angular velocity
				if (inDrawSettings.mDrawVelocity)
				{
					RVec3 pos = body.GetCenterOfMassPosition();
					inRenderer.DrawArrow(pos, pos + body.GetLinearVelocity(), Color.sGreen, 0.1f);
					inRenderer.DrawArrow(pos, pos + body.GetAngularVelocity(), Color.sRed, 0.1f);
				}

				if (inDrawSettings.mDrawMassAndInertia && body.IsDynamic())
				{
					MotionProperties mp = body.GetMotionProperties();
					if (mp.GetInverseMass() > 0.0f
						&& !Vec3.sEquals(mp.GetInverseInertiaDiagonal(), Vec3.sZero()).TestAnyXYZTrue())
					{
						// Invert mass again
						float mass = 1.0f / mp.GetInverseMass();

						// Invert diagonal again
						Vec3 diagonal = mp.GetInverseInertiaDiagonal().Reciprocal();

						// Determine how big of a box has the equivalent inertia
						Vec3 box_size = MassProperties.sGetEquivalentSolidBoxSize(mass, diagonal);

						// Draw box with equivalent inertia
						inRenderer.DrawWireBox(body.GetCenterOfMassTransform() * Mat44.sRotation(mp.GetInertiaRotation()), new AABox(-0.5f * box_size, 0.5f * box_size), Color.sOrange);

						// Draw mass
						inRenderer.DrawText3D(body.GetCenterOfMassPosition(), StringFormat("%.2f", (double)mass), Color.sOrange, 0.2f);
					}
				}

				if (inDrawSettings.mDrawSleepStats && body.IsDynamic() && body.IsActive())
				{
					// Draw stats to know which bodies could go to sleep
					string text = StringFormat("t: %.1f", (double)body.mMotionProperties.mSleepTestTimer);
					uint8 g = (uint8)Clamp(255.0f * body.mMotionProperties.mSleepTestTimer / inPhysicsSettings.mTimeBeforeSleep, 0.0f, 255.0f);
					Color sleep_color = new Color(0, (uint8)(255 - g), g);
					inRenderer.DrawText3D(body.GetCenterOfMassPosition(), text, sleep_color, 0.2f);
					for (int i = 0; i < 3; ++i)
						inRenderer.DrawMarker(
#if JPH_DOUBLE_PRECISION
							body.mMotionProperties.GetSleepTestOffset() +
#endif
							body.mMotionProperties.mSleepTestSpheres[i].GetCenter(), sleep_color, body.mMotionProperties.mSleepTestSpheres[i].GetRadius());
				}

				if (body.IsSoftBody())
				{
					SoftBodyMotionProperties mp = (SoftBodyMotionProperties)body.GetMotionProperties();
					RMat44 com = body.GetCenterOfMassTransform();

					if (inDrawSettings.mDrawSoftBodyVertices)
						mp.DrawVertices(inRenderer, com);

					if (inDrawSettings.mDrawSoftBodyVertexVelocities)
						mp.DrawVertexVelocities(inRenderer, com);

					if (inDrawSettings.mDrawSoftBodyEdgeConstraints)
						mp.DrawEdgeConstraints(inRenderer, com, inDrawSettings.mDrawSoftBodyConstraintColor);

					if (inDrawSettings.mDrawSoftBodyRods)
						mp.DrawRods(inRenderer, com, inDrawSettings.mDrawSoftBodyConstraintColor);

					if (inDrawSettings.mDrawSoftBodyRodStates)
						mp.DrawRodStates(inRenderer, com, inDrawSettings.mDrawSoftBodyConstraintColor);

					if (inDrawSettings.mDrawSoftBodyRodBendTwistConstraints)
						mp.DrawRodBendTwistConstraints(inRenderer, com, inDrawSettings.mDrawSoftBodyConstraintColor);

					if (inDrawSettings.mDrawSoftBodyBendConstraints)
						mp.DrawBendConstraints(inRenderer, com, inDrawSettings.mDrawSoftBodyConstraintColor);

					if (inDrawSettings.mDrawSoftBodyVolumeConstraints)
						mp.DrawVolumeConstraints(inRenderer, com, inDrawSettings.mDrawSoftBodyConstraintColor);

					if (inDrawSettings.mDrawSoftBodySkinConstraints)
						mp.DrawSkinConstraints(inRenderer, com, inDrawSettings.mDrawSoftBodyConstraintColor);

					if (inDrawSettings.mDrawSoftBodyLRAConstraints)
						mp.DrawLRAConstraints(inRenderer, com, inDrawSettings.mDrawSoftBodyConstraintColor);

					if (inDrawSettings.mDrawSoftBodyPredictedBounds)
						mp.DrawPredictedBounds(inRenderer, com);
				}
			}

		UnlockAllBodies();
	}
#endif // JPH_DEBUG_RENDERER

#if JPH_ENABLE_ASSERTS
	/// <summary>
	/// Lock the active body list, asserts when Activate/DeactivateBody is called.
	/// </summary>
	public void SetActiveBodiesLocked(bool inLocked) { mActiveBodiesLocked = inLocked; }

	/// <summary>
	/// Per thread override of the locked state, to be used by the PhysicsSystem only!
	/// </summary>
	public struct GrantActiveBodiesAccess : IDisposable
	{
		public GrantActiveBodiesAccess(bool inAllowActivation, bool inAllowDeactivation)
		{
			JPH.Assert(!sGetOverrideAllowActivation());
			sSetOverrideAllowActivation(inAllowActivation);

			JPH.Assert(!sGetOverrideAllowDeactivation());
			sSetOverrideAllowDeactivation(inAllowDeactivation);
		}

		public void Dispose()
		{
			sSetOverrideAllowActivation(false);
			sSetOverrideAllowDeactivation(false);
		}
	}
#endif

#if DEBUG
	/// <summary>
	/// Validate if the cached bounding boxes are correct for all active bodies
	/// </summary>
	public void ValidateActiveBodyBounds()
	{
		using var @lock = new UniqueLock<Lock>(mActiveBodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, EPhysicsLockTypes.ActiveBodiesList
#endif
			);

		for (uint type = 0; type < cBodyTypeCount; ++type)
			for (int id = 0, id_end = (int)Volatile.Read(ref mNumActiveBodies[type]); id < id_end; ++id)
			{
				Body body = mBodies[(int)mActiveBodies[type][id].GetIndex()];
				body.ValidateCachedBounds();
			}
	}
#endif // JPH_DEBUG


	/// <summary>
	/// Increment and get the sequence number of the body
	/// </summary>
	private uint8 GetNextSequenceNumber(int inBodyIndex) { return ++mBodySequenceNumbers[inBodyIndex]; }

	/// <summary>
	/// Add a single body to mActiveBodies, note doesn't lock the active body mutex!
	/// </summary>
	private void AddBodyToActiveBodies(Body ioBody)
	{
		// Select the correct array to use
		int type = (int)ioBody.GetBodyType();
		ref uint32 num_active_bodies = ref mNumActiveBodies[type];
		BodyID[] active_bodies = mActiveBodies[type];

		MotionProperties mp = ioBody.mMotionProperties;
		uint32 num_active_bodies_val = Volatile.Read(ref num_active_bodies);
		Volatile.Write(ref mp.mIndexInActiveBodies, num_active_bodies_val); // Can be read without lock by other threads (e.g. Body::IsActive)
		JPH.Assert(num_active_bodies_val < GetMaxBodies());
		active_bodies[num_active_bodies_val] = ioBody.GetID();
		Interlocked.Add(ref num_active_bodies, 1); // Increment atomic after setting the body ID so that PhysicsSystem::JobFindCollisions (which doesn't lock the mActiveBodiesMutex) will only read valid IDs

		// Count CCD bodies
		if (mp.GetMotionQuality() == EMotionQuality.LinearCast)
			mNumActiveCCDBodies++;
	}

	/// <summary>
	/// Remove a single body from mActiveBodies, note doesn't lock the active body mutex!
	/// </summary>
	private void RemoveBodyFromActiveBodies(Body ioBody)
	{
		// Select the correct array to use
		int type = (int)ioBody.GetBodyType();
		ref uint32 num_active_bodies = ref mNumActiveBodies[type];
		BodyID[] active_bodies = mActiveBodies[type];

		uint32 last_body_index = Volatile.Read(ref num_active_bodies) - 1;
		MotionProperties mp = ioBody.mMotionProperties;
		uint32 index_in_active_bodies = mp.GetIndexInActiveBodiesInternal();
		if (index_in_active_bodies != last_body_index)
		{
			// This is not the last body, use the last body to fill the hole
			BodyID last_body_id = active_bodies[last_body_index];
			active_bodies[index_in_active_bodies] = last_body_id;

			// Update that body's index in the active list.
			// Note that we don't hold the lock of last_body, so another thread can be reading this value at the same time (e.g. through Body::IsActive).
			// This is fine since we change it from one valid index to another, so the active state of last_body doesn't change.
			Body last_body = mBodies[(int)last_body_id.GetIndex()];
			JPH.Assert(last_body.mMotionProperties.GetIndexInActiveBodiesInternal() == last_body_index);
			Volatile.Write(ref last_body.mMotionProperties.mIndexInActiveBodies, index_in_active_bodies);
		}

		// Mark this body as no longer active
		Volatile.Write(ref mp.mIndexInActiveBodies, Body.cInactiveIndex);

		// Remove unused element from active bodies list
		Interlocked.Add(ref num_active_bodies, unchecked((uint)-1));

		// Count CCD bodies
		if (mp.GetMotionQuality() == EMotionQuality.LinearCast)
			mNumActiveCCDBodies--;
	}

	/// <summary>
	/// Helper function to remove a body from the manager
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private Body RemoveBodyInternal(in BodyID inBodyID)
	{
		// Get body
		uint32 idx = inBodyID.GetIndex();
		Body body = mBodies[(int)idx];

		// Validate that it can be removed
		JPH.Assert(body.GetID() == inBodyID);
		JPH.Assert(!body.IsActive());
		JPH.Assert(!body.IsInBroadPhase(), "Use BodyInterface::RemoveBody to remove this body first!");

		// Push the id onto the freelist
		mBodies[(int)idx] = null!;
		mBodyFreeListNext[(int)idx] = mBodyIDFreeListStart;
		mBodyIDFreeListStart = ((nuint)idx << (int)cFreedBodyIndexShift) | cIsFreedBody;

		return body;
	}

	/// <summary>
	/// Helper function to delete a body (which could actually be a BodyWithMotionProperties)
	/// </summary>
	private static void sDeleteBody(Body inBody)
	{
		if (inBody.mMotionProperties != null)
		{
#if JPH_ENABLE_ASSERTS
			inBody.mMotionProperties = null;
#endif
			if (inBody.IsSoftBody())
			{
				inBody.mShape = null; // Release the shape to avoid assertion on shape destruction because of embedded object with refcount > 0
				// delete static_cast<SoftBodyWithMotionPropertiesAndShape *>(inBody);
			}
			else
			{
				// delete static_cast<BodyWithMotionProperties *>(inBody);
			}
		}
		else
		{
			// delete inBody;
		}
	}

#if DEBUG && JPH_ENABLE_ASSERTS
	/// <summary>
	/// Function to check that the free list is not corrupted
	/// </summary>
	private void ValidateFreeList()
	{
		// Check that the freelist is correct
		size_t num_freed = 0;
		for (nuint start = mBodyIDFreeListStart; start != cBodyIDFreeListEnd; start = mBodyFreeListNext[(int)(start >> (int)cFreedBodyIndexShift)])
		{
			JPH.Assert((start & cIsFreedBody) != 0);
			num_freed++;
		}
		JPH.Assert(mNumBodies == (size_t)mBodies.Count - num_freed);
	}
#endif // defined(JPH_DEBUG) && _defined(JPH_ENABLE_ASSERTS)

	/// <summary>
	/// List of pointers to all bodies. Contains invalid pointers for deleted bodies, check with sIsValidBodyPointer. Note that this array is reserved to the max bodies that is passed in the Init function so that adding bodies will not reallocate the array.
	/// </summary>
	private BodyVector mBodies = new BodyVector();

	/// <summary>
	/// Deviation from the source: List.EnsureCapacity may round up, so the exact capacity C++ gets from mBodies.reserve(inMaxBodies) is kept here and used wherever C++ reads mBodies.capacity().
	/// </summary>
	private int mBodiesCapacity = 0;

	/// <summary>
	/// Deviation from the source: C# has no pointer tagging, so a freed slot of mBodies holds null and the tagged freelist entry that C++ stores in the slot is kept at the same index here. Always the same length as mBodies.
	/// </summary>
	private List<nuint> mBodyFreeListNext = new List<nuint>();

	/// <summary>
	/// Current number of allocated bodies
	/// </summary>
	private uint mNumBodies = 0;

	/// <summary>
	/// Indicates that there are no more freed body IDs
	/// </summary>
	private static readonly nuint cBodyIDFreeListEnd = ~(nuint)0;

	/// <summary>
	/// Bit that indicates a pointer in mBodies is actually the index of the next freed body. We use the lowest bit because we know that Bodies need to be 16 byte aligned so addresses can never end in a 1 bit.
	/// </summary>
	private const nuint cIsFreedBody = 1;

	/// <summary>
	/// Amount of bits to shift to get an index to the next freed body
	/// </summary>
	private const uint cFreedBodyIndexShift = 1;

	/// <summary>
	/// Index of first entry in mBodies that is unused
	/// </summary>
	private nuint mBodyIDFreeListStart = cBodyIDFreeListEnd;

	/// <summary>
	/// Protects mBodies array (but not the bodies it points to), mNumBodies and mBodyIDFreeListStart
	/// </summary>
	private Lock mBodiesMutex = new Lock();

	/// <summary>
	/// An array of mutexes protecting the bodies in the mBodies array
	/// </summary>
	// using BodyMutexes = MutexArray<SharedMutex>;
	private MutexArray<SharedMutex> mBodyMutexes = new MutexArray<SharedMutex>();

	/// <summary>
	/// List of next sequence number for a body ID
	/// </summary>
	private List<uint8> mBodySequenceNumbers = new List<uint8>();

	/// <summary>
	/// Mutex that protects the mActiveBodies array
	/// </summary>
	private Lock mActiveBodiesMutex = new Lock();

	/// <summary>
	/// List of all active dynamic bodies (size is equal to max amount of bodies)
	/// </summary>
	private BodyID[][] mActiveBodies = new BodyID[cBodyTypeCount][];

	/// <summary>
	/// How many bodies there are in the list of active bodies
	/// </summary>
	private uint32[] mNumActiveBodies = new uint32[cBodyTypeCount];

	/// <summary>
	/// How many of the active bodies have continuous collision detection enabled
	/// </summary>
	private uint32 mNumActiveCCDBodies = 0;

	/// <summary>
	/// Mutex that protects the mBodiesCacheInvalid array
	/// </summary>
	private Lock mBodiesCacheInvalidMutex = new Lock();

	/// <summary>
	/// List of all bodies that should have their cache invalidated
	/// </summary>
	private BodyIDVector mBodiesCacheInvalid = new BodyIDVector();

	/// <summary>
	/// Listener that is notified whenever a body is activated/deactivated
	/// </summary>
	private BodyActivationListener? mActivationListener = null;

	/// <summary>
	/// Cached broadphase layer interface
	/// </summary>
	private BroadPhaseLayerInterface? mBroadPhaseLayerInterface = null;

#if JPH_ENABLE_ASSERTS
	[ThreadStatic] private static bool sOverrideAllowActivation;
	[ThreadStatic] private static bool sOverrideAllowDeactivation;

	private static bool sGetOverrideAllowActivation()
	{
		return sOverrideAllowActivation;
	}

	private static void sSetOverrideAllowActivation(bool inValue)
	{
		sOverrideAllowActivation = inValue;
	}

	private static bool sGetOverrideAllowDeactivation()
	{
		return sOverrideAllowDeactivation;
	}

	private static void sSetOverrideAllowDeactivation(bool inValue)
	{
		sOverrideAllowDeactivation = inValue;
	}

	/// <summary>
	/// Debug system that tries to limit changes to active bodies during the PhysicsSystem::Update()
	/// </summary>
	private bool mActiveBodiesLocked = false;
#endif
}

// @cond INTERNAL
/// <summary>
/// Helper class that combines a body and its motion properties
/// </summary>
public class BodyWithMotionProperties : Body
{
	public new MotionProperties mMotionProperties = new MotionProperties();
}
// @endcond

// @cond INTERNAL
/// <summary>
/// Helper class that combines a soft body its motion properties and shape
/// </summary>
public class SoftBodyWithMotionPropertiesAndShape : Body
{
	public SoftBodyWithMotionPropertiesAndShape()
	{
		// mShape.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)
	}

	public new SoftBodyMotionProperties mMotionProperties = new SoftBodyMotionProperties();
	public new SoftBodyShape mShape = new SoftBodyShape();
}
// @endcond
