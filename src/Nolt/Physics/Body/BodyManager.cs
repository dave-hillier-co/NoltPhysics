// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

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
		using var @lock = new UniqueLock<Lock>(_bodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, EPhysicsLockTypes.BodiesList
#endif
			);

		// Destroy any bodies that are still alive
		foreach (Body b in _bodies)
			if (sIsValidBodyPointer(b))
				sDeleteBody(b);

		foreach (BodyID[] activeBodies in _activeBodies)
		{
			// delete [] active_bodies;
		}
	}

	/// <summary>
	/// Initialize the manager
	/// </summary>
	public void Init(uint maxBodies, uint numBodyMutexes, BroadPhaseLayerInterface layerInterface)
	{
		using var @lock = new UniqueLock<Lock>(_bodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, EPhysicsLockTypes.BodiesList
#endif
			);

		// Num body mutexes must be a power of two and not bigger than our MutexMask
		uint num_body_mutexes = Clamp<uint>(GetNextPowerOf2(numBodyMutexes == 0 ? 2 * (uint)Environment.ProcessorCount : numBodyMutexes), 1, sizeof(uint64) * 8);

		// Allocate the body mutexes
		_bodyMutexes.Init(num_body_mutexes);

		// Allocate space for bodies
		_bodies.EnsureCapacity((int)maxBodies);
		_bodiesCapacity = (int)maxBodies;

		// Allocate space for active bodies
		foreach (ref BodyID[] activeBodies in _activeBodies.AsSpan())
		{
			JPH.Assert(activeBodies == null);
			activeBodies = new BodyID[maxBodies];
		}

		// Allocate space for sequence numbers
		_bodySequenceNumbers.Resize((int)maxBodies, (uint8)0);

		// Keep layer interface
		_broadPhaseLayerInterface = layerInterface;
	}

	/// <summary>
	/// Gets the current amount of bodies that are in the body manager
	/// </summary>
	public uint GetNumBodies()
	{
		using var @lock = new UniqueLock<Lock>(_bodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, EPhysicsLockTypes.BodiesList
#endif
			);

		return _numBodies;
	}

	/// <summary>
	/// Gets the max bodies that we can support
	/// </summary>
	public uint GetMaxBodies() => (uint)_bodiesCapacity;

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
		using var @lock = new UniqueLock<Lock>(_bodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, EPhysicsLockTypes.BodiesList
#endif
			);

		BodyStats stats = new();
		stats.mNumBodies = _numBodies;
		stats.mMaxBodies = (uint)_bodiesCapacity;

		foreach (Body body in _bodies)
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
	public Body AllocateBody(BodyCreationSettings bodyCreationSettings)
	{
		// Fill in basic properties
		Body body;
		if (bodyCreationSettings.HasMassProperties())
		{
			BodyWithMotionProperties bmp = new();
			body = bmp;
			body._motionProperties = bmp.mMotionProperties;
		}
		else
		{
			body = new Body();
		}
		body._bodyType = EBodyType.RigidBody;
		body.ApplyBodyCreationSettings(bodyCreationSettings, _broadPhaseLayerInterface!);

		return body;
	}

	/// <summary>
	/// Create a soft body using creation settings. The returned body will not be part of the body manager yet.
	/// </summary>
	public Body AllocateSoftBody(SoftBodyCreationSettings softBodyCreationSettings)
	{
		// Fill in basic properties
		SoftBodyWithMotionPropertiesAndShape bmp = new();
		SoftBodyMotionProperties mp = bmp.mMotionProperties;
		SoftBodyShape shape = bmp.mShape;
		Body body = bmp;
		shape._softBodyMotionProperties = mp;
		body._bodyType = EBodyType.SoftBody;
		body._motionProperties = mp;
		body._shape = shape;
		body.ApplySoftBodyCreationSettings(softBodyCreationSettings, _broadPhaseLayerInterface!);

		return body;
	}

	/// <summary>
	/// Free a body that has not been added to the body manager yet (if it has, use DestroyBodies).
	/// </summary>
	public void FreeBody(Body body)
	{
		JPH.Assert(body.GetID().IsInvalid(), "This function should only be called on a body that doesn't have an ID yet, use DestroyBody otherwise");

		sDeleteBody(body);
	}

	/// <summary>
	/// Add a body to the body manager, assigning it the next available ID. Returns false if no more IDs are available.
	/// </summary>
	public bool AddBody(Body body)
	{
		// Return error when body was already added
		if (!body.GetID().IsInvalid())
			return false;

		// Determine next free index
		uint32 idx;
		{
			using var @lock = new UniqueLock<Lock>(_bodiesMutex
#if JPH_ENABLE_ASSERTS
				, this, EPhysicsLockTypes.BodiesList
#endif
				);

			if (_bodyIDFreeListStart != cBodyIDFreeListEnd)
			{
				// Pop an item from the freelist
				JPH.Assert((_bodyIDFreeListStart & cIsFreedBody) != 0);
				idx = (uint32)(_bodyIDFreeListStart >> (int)cFreedBodyIndexShift);
				JPH.Assert(!sIsValidBodyPointer(_bodies[(int)idx]));
				_bodyIDFreeListStart = _bodyFreeListNext[(int)idx];
				_bodies[(int)idx] = body;
			}
			else
			{
				if (_bodies.Count < _bodiesCapacity)
				{
					// Allocate a new entry, note that the array should not actually resize since we've reserved it at init time
					idx = (uint32)_bodies.Count;
					_bodies.Add(body);
					_bodyFreeListNext.Add(0);
				}
				else
				{
					// Out of bodies
					return false;
				}
			}

			// Update cached number of bodies
			_numBodies++;
		}

		// Get next sequence number and assign the ID
		uint8 seqNo = GetNextSequenceNumber((int)idx);
		body._id = new BodyID(idx, seqNo);
		return true;
	}

	/// <summary>
	/// Add a body to the body manager, assigning it a custom ID. Returns false if the ID is not valid.
	/// </summary>
	public bool AddBodyWithCustomID(Body body, in BodyID bodyID)
	{
		// Return error when body was already added
		if (!body.GetID().IsInvalid())
			return false;

		{
			using var @lock = new UniqueLock<Lock>(_bodiesMutex
#if JPH_ENABLE_ASSERTS
				, this, EPhysicsLockTypes.BodiesList
#endif
				);

			// Check if index is beyond the max body ID
			uint32 idx = bodyID.GetIndex();
			if (idx >= _bodiesCapacity)
				return false; // Return error

			if (idx < _bodies.Count)
			{
				// Body array entry has already been allocated, check if there's a free body here
				if (sIsValidBodyPointer(_bodies[(int)idx]))
					return false; // Return error

				// Remove the entry from the freelist
				nuint idxStart = _bodyIDFreeListStart >> (int)cFreedBodyIndexShift;
				if (idx == idxStart)
				{
					// First entry, easy to remove, the start of the list is our next
					_bodyIDFreeListStart = _bodyFreeListNext[(int)idx];
				}
				else
				{
					// Loop over the freelist and find the entry in the freelist pointing to our index
					// TODO: This is O(N), see if this becomes a performance problem (don't want to put the freed bodies in a double linked list)
					nuint cur, next;
					for (cur = idxStart; cur != cBodyIDFreeListEnd >> (int)cFreedBodyIndexShift; cur = next)
					{
						next = _bodyFreeListNext[(int)cur] >> (int)cFreedBodyIndexShift;
						if (next == idx)
						{
							_bodyFreeListNext[(int)cur] = _bodyFreeListNext[(int)idx];
							break;
						}
					}
					JPH.Assert(cur != cBodyIDFreeListEnd >> (int)cFreedBodyIndexShift);
				}

				// Put the body in the slot
				_bodies[(int)idx] = body;
			}
			else
			{
				// Ensure that all body IDs up to this body ID have been allocated and added to the free list
				while (idx > _bodies.Count)
				{
					// Push the id onto the freelist
					_bodies.Add(null!);
					_bodyFreeListNext.Add(_bodyIDFreeListStart);
					_bodyIDFreeListStart = ((nuint)(_bodies.Count - 1) << (int)cFreedBodyIndexShift) | cIsFreedBody;
				}

				// Add the element to the list
				_bodies.Add(body);
				_bodyFreeListNext.Add(0);
			}

			// Update cached number of bodies
			_numBodies++;

			// A custom ID establishes the current sequence number for this slot.
			// Keep normal allocation from immediately reissuing the same ID after this body is destroyed.
			_bodySequenceNumbers[(int)idx] = bodyID.GetSequenceNumber();
		}

		// Assign the ID
		body._id = bodyID;
		return true;
	}

	/// <summary>
	/// Remove a list of bodies from the body manager
	/// </summary>
	public void RemoveBodies(ReadOnlySpan<BodyID> bodyIDs, Span<Body> bodies)
	{
		// Don't take lock if no bodies are to be destroyed
		if (bodyIDs.Length <= 0)
			return;

		using var @lock = new UniqueLock<Lock>(_bodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, EPhysicsLockTypes.BodiesList
#endif
			);

		// Update cached number of bodies
		JPH.Assert(_numBodies >= (uint)bodyIDs.Length);
		_numBodies -= (uint)bodyIDs.Length;

		for (int b = 0, bEnd = bodyIDs.Length; b < bEnd; b++)
		{
			// Remove body
			Body body = RemoveBodyInternal(bodyIDs[b]);

			// Clear the ID
			body._id = new BodyID();

			// Return the body to the caller
			if (!bodies.IsEmpty)
			{
				bodies[0] = body;
				bodies = bodies.Slice(1);
			}
		}

#if DEBUG && JPH_ENABLE_ASSERTS
		ValidateFreeList();
#endif // defined(JPH_DEBUG) && _defined(JPH_ENABLE_ASSERTS)
	}

	/// <summary>
	/// Remove a set of bodies from the body manager and frees them.
	/// </summary>
	public void DestroyBodies(ReadOnlySpan<BodyID> bodyIDs)
	{
		// Don't take lock if no bodies are to be destroyed
		if (bodyIDs.Length <= 0)
			return;

		using var @lock = new UniqueLock<Lock>(_bodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, EPhysicsLockTypes.BodiesList
#endif
			);

		// Update cached number of bodies
		JPH.Assert(_numBodies >= (uint)bodyIDs.Length);
		_numBodies -= (uint)bodyIDs.Length;

		for (int b = 0, bEnd = bodyIDs.Length; b < bEnd; b++)
		{
			// Remove body
			Body body = RemoveBodyInternal(bodyIDs[b]);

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
	public void ActivateBodies(ReadOnlySpan<BodyID> bodyIDs)
	{
		// Don't take lock if no bodies are to be activated
		if (bodyIDs.Length <= 0)
			return;

		using var @lock = new UniqueLock<Lock>(_activeBodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, EPhysicsLockTypes.ActiveBodiesList
#endif
			);

#if JPH_ENABLE_ASSERTS
		JPH.Assert(!_activeBodiesLocked || sOverrideAllowActivation);
#endif

		for (int b = 0, bEnd = bodyIDs.Length; b < bEnd; b++)
			if (!bodyIDs[b].IsInvalid())
			{
				BodyID bodyId = bodyIDs[b];
				Body body = _bodies[(int)bodyId.GetIndex()];

				JPH.Assert(body.GetID() == bodyId);
				JPH.Assert(body.IsInBroadPhase(), "Use BodyInterface::AddBody to add the body first!");

				if (!body.IsStatic())
				{
					// Reset sleeping timer so that we don't immediately go to sleep again
					body.ResetSleepTimer();

					// Check if we're sleeping
					if (body._motionProperties.GetIndexInActiveBodiesInternal() == Body.cInactiveIndex)
					{
						AddBodyToActiveBodies(body);

						// Call activation listener
						_activationListener?.OnBodyActivated(bodyId, body.GetUserData());
					}
				}
			}
	}

	/// <summary>
	/// Deactivate a list of bodies.
	/// This function should only be called when an exclusive lock for the bodies are held.
	/// </summary>
	public void DeactivateBodies(ReadOnlySpan<BodyID> bodyIDs)
	{
		// Don't take lock if no bodies are to be deactivated
		if (bodyIDs.Length <= 0)
			return;

		using var @lock = new UniqueLock<Lock>(_activeBodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, EPhysicsLockTypes.ActiveBodiesList
#endif
			);

#if JPH_ENABLE_ASSERTS
		JPH.Assert(!_activeBodiesLocked || sOverrideAllowDeactivation);
#endif

		for (int b = 0, bEnd = bodyIDs.Length; b < bEnd; b++)
			if (!bodyIDs[b].IsInvalid())
			{
				BodyID bodyId = bodyIDs[b];
				Body body = _bodies[(int)bodyId.GetIndex()];

				JPH.Assert(body.GetID() == bodyId);
				JPH.Assert(body.IsInBroadPhase(), "Use BodyInterface::AddBody to add the body first!");

				if (body.IsActive())
				{
					// Remove the body from the active bodies list
					RemoveBodyFromActiveBodies(body);

					// Mark this body as no longer active
					body._motionProperties._islandIndex = Body.cInactiveIndex;


					// Reset velocity
					body._motionProperties._linearVelocity = Vec3.sZero();
					body._motionProperties._angularVelocity = Vec3.sZero();

					// Call activation listener
					_activationListener?.OnBodyDeactivated(bodyId, body.GetUserData());
				}
			}
	}

	/// <summary>
	/// Update the motion quality for a body
	/// </summary>
	public void SetMotionQuality(Body body, EMotionQuality motionQuality)
	{
		MotionProperties? mp = body.GetMotionPropertiesUnchecked();
		if (mp != null && mp.GetMotionQuality() != motionQuality)
		{
			using var @lock = new UniqueLock<Lock>(_activeBodiesMutex
#if JPH_ENABLE_ASSERTS
				, this, EPhysicsLockTypes.ActiveBodiesList
#endif
				);

#if JPH_ENABLE_ASSERTS
			JPH.Assert(!_activeBodiesLocked);
#endif

			bool isActive = body.IsActive();
			if (isActive && mp.GetMotionQuality() == EMotionQuality.LinearCast)
				--_numActiveCCDBodies;

			mp._motionQuality = motionQuality;

			if (isActive && mp.GetMotionQuality() == EMotionQuality.LinearCast)
				++_numActiveCCDBodies;
		}
	}

	/// <summary>
	/// Get copy of the list of active bodies under protection of a lock.
	/// </summary>
	public void GetActiveBodies(EBodyType type, ref BodyIDVector bodyIDs)
	{
		using var @lock = new UniqueLock<Lock>(_activeBodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, EPhysicsLockTypes.ActiveBodiesList
#endif
			);

		BodyID[] activeBodies = _activeBodies[(int)type];
		bodyIDs.Assign(activeBodies.AsSpan(0, (int)Volatile.Read(ref _numActiveBodies[(int)type])));
	}

	/// <summary>
	/// Get the list of active bodies. Note: Not thread safe. The active bodies list can change at any moment.
	/// </summary>
	public BodyID[] GetActiveBodiesUnsafe(EBodyType type) => _activeBodies[(int)type];

	/// <summary>
	/// Get the number of active bodies.
	/// </summary>
	public uint32 GetNumActiveBodies(EBodyType type) => Volatile.Read(ref _numActiveBodies[(int)type]);

	/// <summary>
	/// Get the number of active bodies that are using continuous collision detection
	/// </summary>
	public uint32 GetNumActiveCCDBodies() => _numActiveCCDBodies;

	/// <summary>
	/// Listener that is notified whenever a body is activated/deactivated
	/// </summary>
	public void SetBodyActivationListener(BodyActivationListener? listener)
	{
		using var @lock = new UniqueLock<Lock>(_activeBodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, EPhysicsLockTypes.ActiveBodiesList
#endif
			);

		_activationListener = listener;
	}
	public BodyActivationListener? GetBodyActivationListener() => _activationListener;

	/// <summary>
	/// Check if this is a valid body pointer. When a body is freed the memory that the pointer occupies is reused to store a freelist.
	/// </summary>
	public static bool sIsValidBodyPointer(Body body) => body != null;

	/// <summary>
	/// Get all bodies. Note that this can contain invalid body pointers, call sIsValidBodyPointer to check.
	/// </summary>
	// public BodyVector GetBodies() { return mBodies; } // const overload, identical once const is dropped

	/// <summary>
	/// Get all bodies. Note that this can contain invalid body pointers, call sIsValidBodyPointer to check.
	/// </summary>
	public BodyVector GetBodies() => _bodies;

	/// <summary>
	/// Get all body IDs under the protection of a lock
	/// </summary>
	public void GetBodyIDs(ref BodyIDVector bodies)
	{
		using var @lock = new UniqueLock<Lock>(_bodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, EPhysicsLockTypes.BodiesList
#endif
			);

		// Reserve space for all bodies
		bodies.Clear();
		bodies.EnsureCapacity((int)_numBodies);

		// Iterate the list and find the bodies that are not null
		foreach (Body b in _bodies)
			if (sIsValidBodyPointer(b))
				bodies.Add(b.GetID());

		// Validate that our reservation was correct
		JPH.Assert(bodies.Count == _numBodies);
	}

	/// <summary>
	/// Access a body (not protected by lock)
	/// </summary>
	// public Body GetBody(in BodyID inID) { return mBodies[(int)inID.GetIndex()]; } // const overload, identical once const is dropped

	/// <summary>
	/// Access a body (not protected by lock)
	/// </summary>
	public Body GetBody(in BodyID id) => _bodies[(int)id.GetIndex()];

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
	public Body? TryGetBody(in BodyID id)
	{
		uint32 idx = id.GetIndex();
		if (idx >= _bodies.Count)
			return null;

		Body body = _bodies[(int)idx];
		if (sIsValidBodyPointer(body) && body.GetID() == id)
			return body;

		return null;
	}

	/// <summary>
	/// Access the mutex for a single body
	/// </summary>
	public SharedMutex GetMutexForBody(in BodyID id) => _bodyMutexes.GetMutexByObjectIndex(id.GetIndex());

	// Bodies are protected using an array of mutexes (so a fixed number, not 1 per body). Each bit in this mask indicates a locked mutex.
	// using MutexMask = uint64;

	// @name Batch body mutex access (do not use directly)
	// @{
	public uint64 GetAllBodiesMutexMask() => _bodyMutexes.GetNumMutexes() == sizeof(uint64) * 8 ? ~(uint64)0 : ((uint64)1 << (int)_bodyMutexes.GetNumMutexes()) - 1;
	public uint64 GetMutexMask(ReadOnlySpan<BodyID> bodies)
	{
		JPH.Assert(sizeof(uint64) * 8 >= _bodyMutexes.GetNumMutexes(), "MutexMask must have enough bits");

		if (bodies.Length >= (int)_bodyMutexes.GetNumMutexes())
		{
			// Just lock everything if there are too many bodies
			return GetAllBodiesMutexMask();
		}
		else
		{
			uint64 mask = 0;
			for (int b = 0, bEnd = bodies.Length; b < bEnd; ++b)
				if (!bodies[b].IsInvalid())
				{
					uint32 index = _bodyMutexes.GetMutexIndex(bodies[b].GetIndex());
					mask |= ((uint64)1 << (int)index);
				}
			return mask;
		}
	}
	public void LockRead(uint64 mutexMask)
	{
#if JPH_ENABLE_ASSERTS
		PhysicsLock.sCheckLock(this, EPhysicsLockTypes.PerBody);
#endif

		int index = 0;
		for (uint64 mask = mutexMask; mask != 0; mask >>= 1, index++)
			if ((mask & 1) != 0)
				_bodyMutexes.GetMutexByIndex((uint32)index).EnterReadLock();
	}
	public void UnlockRead(uint64 mutexMask)
	{
#if JPH_ENABLE_ASSERTS
		PhysicsLock.sCheckUnlock(this, EPhysicsLockTypes.PerBody);
#endif

		int index = 0;
		for (uint64 mask = mutexMask; mask != 0; mask >>= 1, index++)
			if ((mask & 1) != 0)
				_bodyMutexes.GetMutexByIndex((uint32)index).ExitReadLock();
	}
	public void LockWrite(uint64 mutexMask)
	{
#if JPH_ENABLE_ASSERTS
		PhysicsLock.sCheckLock(this, EPhysicsLockTypes.PerBody);
#endif

		int index = 0;
		for (uint64 mask = mutexMask; mask != 0; mask >>= 1, index++)
			if ((mask & 1) != 0)
				_bodyMutexes.GetMutexByIndex((uint32)index).EnterWriteLock();
	}
	public void UnlockWrite(uint64 mutexMask)
	{
#if JPH_ENABLE_ASSERTS
		PhysicsLock.sCheckUnlock(this, EPhysicsLockTypes.PerBody);
#endif

		int index = 0;
		for (uint64 mask = mutexMask; mask != 0; mask >>= 1, index++)
			if ((mask & 1) != 0)
				_bodyMutexes.GetMutexByIndex((uint32)index).ExitWriteLock();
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
		_bodyMutexes.LockAll();

		PhysicsLock.sLock(_bodiesMutex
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
		PhysicsLock.sUnlock(_bodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, EPhysicsLockTypes.BodiesList
#endif
			);

#if JPH_ENABLE_ASSERTS
		PhysicsLock.sCheckUnlock(this, EPhysicsLockTypes.PerBody);
#endif
		_bodyMutexes.UnlockAll();
	}

	/// <summary>
	/// Set the Body::EFlags::InvalidateContactCache flag for the specified body. This means that the collision cache is invalid for any body pair involving that body until the next physics step.
	/// </summary>
	public void InvalidateContactCacheForBody(Body body)
	{
		// If this is the first time we flip the collision cache invalid flag, we need to add it to an internal list to ensure we reset the flag at the end of the physics update
		if (body.InvalidateContactCacheInternal())
		{
			using var @lock = _bodiesCacheInvalidMutex.EnterScope();
			_bodiesCacheInvalid.Add(body.GetID());
		}
	}

	/// <summary>
	/// Reset the Body::EFlags::InvalidateContactCache flag for all bodies. All contact pairs in the contact cache will now by valid again.
	/// </summary>
	public void ValidateContactCacheForAllBodies()
	{
		using var @lock = _bodiesCacheInvalidMutex.EnterScope();

		foreach (BodyID b in _bodiesCacheInvalid)
		{
			// The body may have been removed between the call to InvalidateContactCacheForBody and this call, so check if it still exists
			Body? body = TryGetBody(b);
			body?.ValidateContactCacheInternal();
		}
		_bodiesCacheInvalid.Clear();
	}

	/// <summary>
	/// Return the BroadPhaseLayerInterface that this class has been initialized with
	/// </summary>
	public BroadPhaseLayerInterface GetBroadPhaseLayerInterface() => _broadPhaseLayerInterface!;

	/// <summary>
	/// Saving state for replay
	/// </summary>
	public void SaveState(StateRecorder stream, StateRecorderFilter? filter)
	{
		{
			LockAllBodies();

			// Determine which bodies to save
			List<Body> bodies = new();
			bodies.EnsureCapacity((int)_numBodies);
			foreach (Body b in _bodies)
				if (sIsValidBodyPointer(b) && b.IsInBroadPhase() && (filter == null || filter.ShouldSaveBody(b)))
					bodies.Add(b);

			// Write state of bodies
			uint32 numBodies = (uint32)bodies.Count;
			stream.Write(numBodies);
			foreach (Body b in bodies)
			{
				stream.Write(b.GetID());
				stream.Write(b.IsActive());
				b.SaveState(stream);
			}

			UnlockAllBodies();
		}
	}

	/// <summary>
	/// Restoring state for replay. Returns false if failed.
	/// </summary>
	public bool RestoreState(StateRecorder stream)
	{
		BodyIDVector bodiesToActivate = new(), bodiesToDeactivate = new();

		{
			LockAllBodies();

			if (stream.IsValidating())
			{
				// Read state of bodies, note this reads it in a way to be consistent with validation
				uint32 oldNumBodies = 0;
				foreach (Body b in _bodies)
					if (sIsValidBodyPointer(b) && b.IsInBroadPhase())
						++oldNumBodies;
				uint32 numBodies = oldNumBodies; // Initialize to current value for validation
				stream.Read(ref numBodies);
				if (numBodies != oldNumBodies)
				{
					JPH.Assert(false, "Cannot handle adding/removing bodies");
					UnlockAllBodies();
					return false;
				}

				foreach (Body b in _bodies)
					if (sIsValidBodyPointer(b) && b.IsInBroadPhase())
					{
						BodyID bodyId = b.GetID(); // Initialize to current value for validation
						stream.Read(ref bodyId);
						if (bodyId != b.GetID())
						{
							JPH.Assert(false, "Cannot handle adding/removing bodies");
							UnlockAllBodies();
							return false;
						}
						bool isActive = b.IsActive(); // Initialize to current value for validation
						stream.Read(ref isActive);
						if (isActive != b.IsActive())
						{
							if (isActive)
								bodiesToActivate.Add(bodyId);
							else
								bodiesToDeactivate.Add(bodyId);
						}
						b.RestoreState(stream);
					}
			}
			else
			{
				// Not validating, we can be a bit more loose, read number of bodies
				uint32 numBodies = 0;
				stream.Read(ref numBodies);

				// Iterate over the stored bodies and restore their state
				for (uint32 idx = 0; idx < numBodies; ++idx)
				{
					BodyID bodyId = new();
					stream.Read(ref bodyId);
					Body? b = TryGetBody(bodyId);
					if (b == null)
					{
						JPH.Assert(false, "Restoring state for non-existing body");
						UnlockAllBodies();
						return false;
					}
					bool isActive = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
					stream.Read(ref isActive);
					if (isActive != b.IsActive())
					{
						if (isActive)
							bodiesToActivate.Add(bodyId);
						else
							bodiesToDeactivate.Add(bodyId);
					}
					b.RestoreState(stream);
				}
			}

			UnlockAllBodies();
		}

		{
			using var @lock = new UniqueLock<Lock>(_activeBodiesMutex
#if JPH_ENABLE_ASSERTS
				, this, EPhysicsLockTypes.ActiveBodiesList
#endif
				);

			foreach (BodyID bodyId in bodiesToActivate)
			{
				Body? body = TryGetBody(bodyId);
				AddBodyToActiveBodies(body!);
			}

			foreach (BodyID bodyId in bodiesToDeactivate)
			{
				Body? body = TryGetBody(bodyId);
				RemoveBodyFromActiveBodies(body!);
			}
		}

		return true;
	}

	/// <summary>
	/// Save the state of a single body for replay
	/// </summary>
	public void SaveBodyState(Body body, StateRecorder stream)
	{
		stream.Write(body.IsActive());

		body.SaveState(stream);
	}

	/// <summary>
	/// Save the state of a single body for replay
	/// </summary>
	public void RestoreBodyState(Body body, StateRecorder stream)
	{
		bool isActive = body.IsActive();
		stream.Read(ref isActive);

		body.RestoreState(stream);

		if (isActive != body.IsActive())
		{
			using var @lock = new UniqueLock<Lock>(_activeBodiesMutex
#if JPH_ENABLE_ASSERTS
				, this, EPhysicsLockTypes.ActiveBodiesList
#endif
				);

#if JPH_ENABLE_ASSERTS
			JPH.Assert(!_activeBodiesLocked || sOverrideAllowActivation);
#endif

			if (isActive)
				AddBodyToActiveBodies(body);
			else
				RemoveBodyFromActiveBodies(body);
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
	public void Draw(in DrawSettings drawSettings, in PhysicsSettings physicsSettings, DebugRenderer renderer, BodyDrawFilter? bodyFilter = null)
	{
		LockAllBodies();

		foreach (Body body in _bodies)
			if (sIsValidBodyPointer(body) && body.IsInBroadPhase() && (bodyFilter == null || bodyFilter.ShouldDraw(body)))
			{
				JPH.Assert(_bodies[(int)body.GetID().GetIndex()] == body);

				bool isSensor = body.IsSensor();

				// Determine drawing mode
				Color color = new Color();
				if (isSensor)
					color = Color.sYellow;
				else
					switch (drawSettings.mDrawShapeColor)
					{
					case EShapeColor.InstanceColor:
						// Each instance has own color
						color = Color.sGetDistinctColor((int)body._id.GetIndex());
						break;

					case EShapeColor.ShapeTypeColor:
						color = ShapeFunctions.sGet(body.GetShape().GetSubType()).mColor;
						break;

					case EShapeColor.MotionTypeColor:
						// Determine color based on motion type
						switch (body._motionType)
						{
						case EMotionType.Static:
							color = Color.sGrey;
							break;

						case EMotionType.Kinematic:
							color = Color.sGreen;
							break;

						case EMotionType.Dynamic:
							color = Color.sGetDistinctColor((int)body._id.GetIndex());
							break;

						default:
							JPH.Assert(false);
							color = Color.sBlack;
							break;
						}
						break;

					case EShapeColor.SleepColor:
						// Determine color based on motion type
						switch (body._motionType)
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
						switch (body._motionType)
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
				if (drawSettings.mDrawGetSupportFunction)
					body._shape.DrawGetSupportFunction(renderer, body.GetCenterOfMassTransform(), Vec3.sOne(), color, drawSettings.mDrawSupportDirection);

				// Draw the results of GetSupportingFace
				if (drawSettings.mDrawGetSupportingFace)
					body._shape.DrawGetSupportingFace(renderer, body.GetCenterOfMassTransform(), Vec3.sOne());

				// Draw the shape
				if (drawSettings.mDrawShape)
					body._shape.Draw(renderer, body.GetCenterOfMassTransform(), Vec3.sOne(), color, drawSettings.mDrawShapeColor == EShapeColor.MaterialColor, drawSettings.mDrawShapeWireframe || isSensor);

				// Draw bounding box
				if (drawSettings.mDrawBoundingBox)
					renderer.DrawWireBox(body._bounds, color);

				// Draw center of mass transform
				if (drawSettings.mDrawCenterOfMassTransform)
					renderer.DrawCoordinateSystem(body.GetCenterOfMassTransform(), 0.2f);

				// Draw world transform
				if (drawSettings.mDrawWorldTransform)
					renderer.DrawCoordinateSystem(body.GetWorldTransform(), 0.2f);

				// Draw world space linear and angular velocity
				if (drawSettings.mDrawVelocity)
				{
					RVec3 pos = body.GetCenterOfMassPosition();
					renderer.DrawArrow(pos, pos + body.GetLinearVelocity(), Color.sGreen, 0.1f);
					renderer.DrawArrow(pos, pos + body.GetAngularVelocity(), Color.sRed, 0.1f);
				}

				if (drawSettings.mDrawMassAndInertia && body.IsDynamic())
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
						Vec3 boxSize = MassProperties.sGetEquivalentSolidBoxSize(mass, diagonal);

						// Draw box with equivalent inertia
						renderer.DrawWireBox(body.GetCenterOfMassTransform() * Mat44.sRotation(mp.GetInertiaRotation()), new AABox(-0.5f * boxSize, 0.5f * boxSize), Color.sOrange);

						// Draw mass
						renderer.DrawText3D(body.GetCenterOfMassPosition(), string.Create(CultureInfo.InvariantCulture, $"{(double)mass:F2}"), Color.sOrange, 0.2f);
					}
				}

				if (drawSettings.mDrawSleepStats && body.IsDynamic() && body.IsActive())
				{
					// Draw stats to know which bodies could go to sleep
					string text = string.Create(CultureInfo.InvariantCulture, $"t: {(double)body._motionProperties._sleepTestTimer:F1}");
					uint8 g = (uint8)Clamp(255.0f * body._motionProperties._sleepTestTimer / physicsSettings.mTimeBeforeSleep, 0.0f, 255.0f);
					Color sleepColor = new Color(0, (uint8)(255 - g), g);
					renderer.DrawText3D(body.GetCenterOfMassPosition(), text, sleepColor, 0.2f);
					for (int i = 0; i < 3; ++i)
						renderer.DrawMarker(
#if JPH_DOUBLE_PRECISION
							body.mMotionProperties.GetSleepTestOffset() +
#endif
							body._motionProperties._sleepTestSpheres[i].GetCenter(), sleepColor, body._motionProperties._sleepTestSpheres[i].GetRadius());
				}

				if (body.IsSoftBody())
				{
					SoftBodyMotionProperties mp = (SoftBodyMotionProperties)body.GetMotionProperties();
					RMat44 com = body.GetCenterOfMassTransform();

					if (drawSettings.mDrawSoftBodyVertices)
						mp.DrawVertices(renderer, com);

					if (drawSettings.mDrawSoftBodyVertexVelocities)
						mp.DrawVertexVelocities(renderer, com);

					if (drawSettings.mDrawSoftBodyEdgeConstraints)
						mp.DrawEdgeConstraints(renderer, com, drawSettings.mDrawSoftBodyConstraintColor);

					if (drawSettings.mDrawSoftBodyRods)
						mp.DrawRods(renderer, com, drawSettings.mDrawSoftBodyConstraintColor);

					if (drawSettings.mDrawSoftBodyRodStates)
						mp.DrawRodStates(renderer, com, drawSettings.mDrawSoftBodyConstraintColor);

					if (drawSettings.mDrawSoftBodyRodBendTwistConstraints)
						mp.DrawRodBendTwistConstraints(renderer, com, drawSettings.mDrawSoftBodyConstraintColor);

					if (drawSettings.mDrawSoftBodyBendConstraints)
						mp.DrawBendConstraints(renderer, com, drawSettings.mDrawSoftBodyConstraintColor);

					if (drawSettings.mDrawSoftBodyVolumeConstraints)
						mp.DrawVolumeConstraints(renderer, com, drawSettings.mDrawSoftBodyConstraintColor);

					if (drawSettings.mDrawSoftBodySkinConstraints)
						mp.DrawSkinConstraints(renderer, com, drawSettings.mDrawSoftBodyConstraintColor);

					if (drawSettings.mDrawSoftBodyLRAConstraints)
						mp.DrawLRAConstraints(renderer, com, drawSettings.mDrawSoftBodyConstraintColor);

					if (drawSettings.mDrawSoftBodyPredictedBounds)
						mp.DrawPredictedBounds(renderer, com);
				}
			}

		UnlockAllBodies();
	}
#endif // JPH_DEBUG_RENDERER

#if JPH_ENABLE_ASSERTS
	/// <summary>
	/// Lock the active body list, asserts when Activate/DeactivateBody is called.
	/// </summary>
	public void SetActiveBodiesLocked(bool locked) => _activeBodiesLocked = locked;

	/// <summary>
	/// Per thread override of the locked state, to be used by the PhysicsSystem only!
	/// </summary>
	public struct GrantActiveBodiesAccess : IDisposable
	{
		public GrantActiveBodiesAccess(bool allowActivation, bool allowDeactivation)
		{
			JPH.Assert(!sGetOverrideAllowActivation());
			sSetOverrideAllowActivation(allowActivation);

			JPH.Assert(!sGetOverrideAllowDeactivation());
			sSetOverrideAllowDeactivation(allowDeactivation);
		}

		public readonly void Dispose()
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
		using var @lock = new UniqueLock<Lock>(_activeBodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, EPhysicsLockTypes.ActiveBodiesList
#endif
			);

		for (uint type = 0; type < cBodyTypeCount; ++type)
			for (int id = 0, idEnd = (int)Volatile.Read(ref _numActiveBodies[type]); id < idEnd; ++id)
			{
				Body body = _bodies[(int)_activeBodies[type][id].GetIndex()];
				body.ValidateCachedBounds();
			}
	}
#endif // JPH_DEBUG


	/// <summary>
	/// Increment and get the sequence number of the body
	/// </summary>
	private uint8 GetNextSequenceNumber(int bodyIndex) => ++_bodySequenceNumbers[bodyIndex];

	/// <summary>
	/// Add a single body to mActiveBodies, note doesn't lock the active body mutex!
	/// </summary>
	private void AddBodyToActiveBodies(Body body)
	{
		// Select the correct array to use
		int type = (int)body.GetBodyType();
		ref uint32 numActiveBodies = ref _numActiveBodies[type];
		BodyID[] activeBodies = _activeBodies[type];

		MotionProperties mp = body._motionProperties;
		uint32 numActiveBodiesVal = Volatile.Read(ref numActiveBodies);
		Volatile.Write(ref mp._indexInActiveBodies, numActiveBodiesVal); // Can be read without lock by other threads (e.g. Body::IsActive)
		JPH.Assert(numActiveBodiesVal < GetMaxBodies());
		activeBodies[numActiveBodiesVal] = body.GetID();
		Interlocked.Add(ref numActiveBodies, 1); // Increment atomic after setting the body ID so that PhysicsSystem::JobFindCollisions (which doesn't lock the mActiveBodiesMutex) will only read valid IDs

		// Count CCD bodies
		if (mp.GetMotionQuality() == EMotionQuality.LinearCast)
			_numActiveCCDBodies++;
	}

	/// <summary>
	/// Remove a single body from mActiveBodies, note doesn't lock the active body mutex!
	/// </summary>
	private void RemoveBodyFromActiveBodies(Body body)
	{
		// Select the correct array to use
		int type = (int)body.GetBodyType();
		ref uint32 numActiveBodies = ref _numActiveBodies[type];
		BodyID[] activeBodies = _activeBodies[type];

		uint32 lastBodyIndex = Volatile.Read(ref numActiveBodies) - 1;
		MotionProperties mp = body._motionProperties;
		uint32 indexInActiveBodies = mp.GetIndexInActiveBodiesInternal();
		if (indexInActiveBodies != lastBodyIndex)
		{
			// This is not the last body, use the last body to fill the hole
			BodyID lastBodyId = activeBodies[lastBodyIndex];
			activeBodies[indexInActiveBodies] = lastBodyId;

			// Update that body's index in the active list.
			// Note that we don't hold the lock of last_body, so another thread can be reading this value at the same time (e.g. through Body::IsActive).
			// This is fine since we change it from one valid index to another, so the active state of last_body doesn't change.
			Body lastBody = _bodies[(int)lastBodyId.GetIndex()];
			JPH.Assert(lastBody._motionProperties.GetIndexInActiveBodiesInternal() == lastBodyIndex);
			Volatile.Write(ref lastBody._motionProperties._indexInActiveBodies, indexInActiveBodies);
		}

		// Mark this body as no longer active
		Volatile.Write(ref mp._indexInActiveBodies, Body.cInactiveIndex);

		// Remove unused element from active bodies list
		Interlocked.Add(ref numActiveBodies, unchecked((uint)-1));

		// Count CCD bodies
		if (mp.GetMotionQuality() == EMotionQuality.LinearCast)
			_numActiveCCDBodies--;
	}

	/// <summary>
	/// Helper function to remove a body from the manager
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private Body RemoveBodyInternal(in BodyID bodyID)
	{
		// Get body
		uint32 idx = bodyID.GetIndex();
		Body body = _bodies[(int)idx];

		// Validate that it can be removed
		JPH.Assert(body.GetID() == bodyID);
		JPH.Assert(!body.IsActive());
		JPH.Assert(!body.IsInBroadPhase(), "Use BodyInterface::RemoveBody to remove this body first!");

		// Push the id onto the freelist
		_bodies[(int)idx] = null!;
		_bodyFreeListNext[(int)idx] = _bodyIDFreeListStart;
		_bodyIDFreeListStart = ((nuint)idx << (int)cFreedBodyIndexShift) | cIsFreedBody;

		return body;
	}

	/// <summary>
	/// Helper function to delete a body (which could actually be a BodyWithMotionProperties)
	/// </summary>
	private static void sDeleteBody(Body body)
	{
		if (body._motionProperties != null)
		{
#if JPH_ENABLE_ASSERTS
			body._motionProperties = null;
#endif
			if (body.IsSoftBody())
			{
				body._shape = null; // Release the shape to avoid assertion on shape destruction because of embedded object with refcount > 0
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
		size_t numFreed = 0;
		for (nuint start = _bodyIDFreeListStart; start != cBodyIDFreeListEnd; start = _bodyFreeListNext[(int)(start >> (int)cFreedBodyIndexShift)])
		{
			JPH.Assert((start & cIsFreedBody) != 0);
			numFreed++;
		}
		JPH.Assert(_numBodies == (size_t)_bodies.Count - numFreed);
	}
#endif // defined(JPH_DEBUG) && _defined(JPH_ENABLE_ASSERTS)

	/// <summary>
	/// List of pointers to all bodies. Contains invalid pointers for deleted bodies, check with sIsValidBodyPointer. Note that this array is reserved to the max bodies that is passed in the Init function so that adding bodies will not reallocate the array.
	/// </summary>
	private readonly BodyVector _bodies = new();

	/// <summary>
	/// Deviation from the source: List.EnsureCapacity may round up, so the exact capacity C++ gets from mBodies.reserve(inMaxBodies) is kept here and used wherever C++ reads mBodies.capacity().
	/// </summary>
	private int _bodiesCapacity = 0;

	/// <summary>
	/// Deviation from the source: C# has no pointer tagging, so a freed slot of mBodies holds null and the tagged freelist entry that C++ stores in the slot is kept at the same index here. Always the same length as mBodies.
	/// </summary>
	private readonly List<nuint> _bodyFreeListNext = new();

	/// <summary>
	/// Current number of allocated bodies
	/// </summary>
	private uint _numBodies = 0;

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
	private nuint _bodyIDFreeListStart = cBodyIDFreeListEnd;

	/// <summary>
	/// Protects mBodies array (but not the bodies it points to), mNumBodies and mBodyIDFreeListStart
	/// </summary>
	private readonly Lock _bodiesMutex = new();

	/// <summary>
	/// An array of mutexes protecting the bodies in the mBodies array
	/// </summary>
	// using BodyMutexes = MutexArray<SharedMutex>;
	private readonly MutexArray<SharedMutex> _bodyMutexes = new();

	/// <summary>
	/// List of next sequence number for a body ID
	/// </summary>
	private readonly List<uint8> _bodySequenceNumbers = new();

	/// <summary>
	/// Mutex that protects the mActiveBodies array
	/// </summary>
	private readonly Lock _activeBodiesMutex = new();

	/// <summary>
	/// List of all active dynamic bodies (size is equal to max amount of bodies)
	/// </summary>
	private readonly BodyID[][] _activeBodies = new BodyID[cBodyTypeCount][];

	/// <summary>
	/// How many bodies there are in the list of active bodies
	/// </summary>
	private readonly uint32[] _numActiveBodies = new uint32[cBodyTypeCount];

	/// <summary>
	/// How many of the active bodies have continuous collision detection enabled
	/// </summary>
	private uint32 _numActiveCCDBodies = 0;

	/// <summary>
	/// Mutex that protects the mBodiesCacheInvalid array
	/// </summary>
	private readonly Lock _bodiesCacheInvalidMutex = new();

	/// <summary>
	/// List of all bodies that should have their cache invalidated
	/// </summary>
	private readonly BodyIDVector _bodiesCacheInvalid = new();

	/// <summary>
	/// Listener that is notified whenever a body is activated/deactivated
	/// </summary>
	private BodyActivationListener? _activationListener = null;

	/// <summary>
	/// Cached broadphase layer interface
	/// </summary>
	private BroadPhaseLayerInterface? _broadPhaseLayerInterface = null;

#if JPH_ENABLE_ASSERTS
	[ThreadStatic] private static bool sOverrideAllowActivation;
	[ThreadStatic] private static bool sOverrideAllowDeactivation;

	private static bool sGetOverrideAllowActivation() => sOverrideAllowActivation;

	private static void sSetOverrideAllowActivation(bool value) => sOverrideAllowActivation = value;

	private static bool sGetOverrideAllowDeactivation() => sOverrideAllowDeactivation;

	private static void sSetOverrideAllowDeactivation(bool value) => sOverrideAllowDeactivation = value;

	/// <summary>
	/// Debug system that tries to limit changes to active bodies during the PhysicsSystem::Update()
	/// </summary>
	private bool _activeBodiesLocked = false;
#endif
}

// @cond INTERNAL
/// <summary>
/// Helper class that combines a body and its motion properties
/// </summary>
public class BodyWithMotionProperties : Body
{
	public new MotionProperties mMotionProperties = new();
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

	public new SoftBodyMotionProperties mMotionProperties = new();
	public new SoftBodyShape mShape = new();
}
// @endcond
