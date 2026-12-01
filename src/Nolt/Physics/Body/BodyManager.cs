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
public enum SoftBodyConstraintColor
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

// Array of body ID's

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
			, this, PhysicsLockTypes.BodiesList
#endif
			);

		// Destroy any bodies that are still alive
		foreach (Body b in _bodies)
			if (IsValidBodyPointer(b))
				DeleteBody(b);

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
			, this, PhysicsLockTypes.BodiesList
#endif
			);

		// Num body mutexes must be a power of two and not bigger than our MutexMask
		uint num_body_mutexes = Clamp<uint>(GetNextPowerOf2(numBodyMutexes == 0 ? 2 * (uint)Environment.ProcessorCount : numBodyMutexes), 1, sizeof(ulong) * 8);

		// Allocate the body mutexes
		_bodyMutexes.Init(num_body_mutexes);

		// Allocate space for bodies
		_bodies.EnsureCapacity((int)maxBodies);
		_bodyMotionProperties.EnsureCapacity((int)maxBodies);
		_bodiesCapacity = (int)maxBodies;

		// Allocate space for active bodies
		foreach (ref BodyID[] activeBodies in _activeBodies.AsSpan())
		{
			JPH.Assert(activeBodies == null);
			activeBodies = new BodyID[maxBodies];
		}

		// Allocate space for sequence numbers
		_bodySequenceNumbers.Resize((int)maxBodies, (byte)0);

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
			, this, PhysicsLockTypes.BodiesList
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
		public uint NumBodies = 0;
		/// <summary>Max allowed number of bodies in the body manager (as configured in Init(...))</summary>
		public uint MaxBodies = 0;

		/// <summary>Number of static bodies</summary>
		public uint NumBodiesStatic = 0;

		/// <summary>Number of dynamic bodies</summary>
		public uint NumBodiesDynamic = 0;
		/// <summary>Number of dynamic bodies that are currently active</summary>
		public uint NumActiveBodiesDynamic = 0;

		/// <summary>Number of kinematic bodies</summary>
		public uint NumBodiesKinematic = 0;
		/// <summary>Number of kinematic bodies that are currently active</summary>
		public uint NumActiveBodiesKinematic = 0;

		/// <summary>Number of soft bodies</summary>
		public uint NumSoftBodies = 0;
		/// <summary>Number of soft bodies that are currently active</summary>
		public uint NumActiveSoftBodies = 0;
	}

	/// <summary>
	/// Get stats about the bodies in the body manager (slow, iterates through all bodies)
	/// </summary>
	public BodyStats GetBodyStats()
	{
		using var @lock = new UniqueLock<Lock>(_bodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, PhysicsLockTypes.BodiesList
#endif
			);

		BodyStats stats = new();
		stats.NumBodies = _numBodies;
		stats.MaxBodies = (uint)_bodiesCapacity;

		foreach (Body body in _bodies)
			if (IsValidBodyPointer(body))
			{
				if (body.IsSoftBody)
				{
					stats.NumSoftBodies++;
					if (body.IsActive())
						stats.NumActiveSoftBodies++;
				}
				else
				{
					switch (body.GetMotionType())
					{
					case MotionType.Static:
						stats.NumBodiesStatic++;
						break;

					case MotionType.Dynamic:
						stats.NumBodiesDynamic++;
						if (body.IsActive())
							stats.NumActiveBodiesDynamic++;
						break;

					case MotionType.Kinematic:
						stats.NumBodiesKinematic++;
						if (body.IsActive())
							stats.NumActiveBodiesKinematic++;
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
		if (bodyCreationSettings.HasMassProperties)
		{
			BodyWithMotionProperties bmp = new();
			body = bmp;
			body._motionProperties = bmp.MotionProperties;
		}
		else
		{
			body = new Body();
		}
		body._bodyType = BodyType.RigidBody;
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
		SoftBodyMotionProperties mp = bmp.MotionProperties;
		SoftBodyShape shape = bmp.Shape;
		Body body = bmp;
		shape._softBodyMotionProperties = mp;
		body._bodyType = BodyType.SoftBody;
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
		JPH.Assert(body.ID.IsInvalid, "This function should only be called on a body that doesn't have an ID yet, use DestroyBody otherwise");

		DeleteBody(body);
	}

	/// <summary>
	/// Add a body to the body manager, assigning it the next available ID. Returns false if no more IDs are available.
	/// </summary>
	public bool AddBody(Body body)
	{
		// Return error when body was already added
		if (!body.ID.IsInvalid)
			return false;

		// Determine next free index
		uint idx;
		{
			using var @lock = new UniqueLock<Lock>(_bodiesMutex
#if JPH_ENABLE_ASSERTS
				, this, PhysicsLockTypes.BodiesList
#endif
				);

			if (_bodyIDFreeListStart != BodyIDFreeListEnd)
			{
				// Pop an item from the freelist
				JPH.Assert((_bodyIDFreeListStart & IsFreedBody) != 0);
				idx = (uint)(_bodyIDFreeListStart >> (int)FreedBodyIndexShift);
				JPH.Assert(!IsValidBodyPointer(_bodies[(int)idx]));
				_bodyIDFreeListStart = _bodyFreeListNext[(int)idx];
				_bodies[(int)idx] = body;
				_bodyMotionProperties[(int)idx] = body.MotionPropertiesUnchecked;
			}
			else
			{
				if (_bodies.Count < _bodiesCapacity)
				{
					// Allocate a new entry, note that the array should not actually resize since we've reserved it at init time
					idx = (uint)_bodies.Count;
					_bodies.Add(body);
					_bodyMotionProperties.Add(body.MotionPropertiesUnchecked);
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
		byte seqNo = GetNextSequenceNumber((int)idx);
		body._id = new BodyID(idx, seqNo);
		return true;
	}

	/// <summary>
	/// Add a body to the body manager, assigning it a custom ID. Returns false if the ID is not valid.
	/// </summary>
	public bool AddBodyWithCustomID(Body body, in BodyID bodyID)
	{
		// Return error when body was already added
		if (!body.ID.IsInvalid)
			return false;

		{
			using var @lock = new UniqueLock<Lock>(_bodiesMutex
#if JPH_ENABLE_ASSERTS
				, this, PhysicsLockTypes.BodiesList
#endif
				);

			// Check if index is beyond the max body ID
			uint idx = bodyID.Index;
			if (idx >= _bodiesCapacity)
				return false; // Return error

			if (idx < _bodies.Count)
			{
				// Body array entry has already been allocated, check if there's a free body here
				if (IsValidBodyPointer(_bodies[(int)idx]))
					return false; // Return error

				// Remove the entry from the freelist
				nuint idxStart = _bodyIDFreeListStart >> (int)FreedBodyIndexShift;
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
					for (cur = idxStart; cur != BodyIDFreeListEnd >> (int)FreedBodyIndexShift; cur = next)
					{
						next = _bodyFreeListNext[(int)cur] >> (int)FreedBodyIndexShift;
						if (next == idx)
						{
							_bodyFreeListNext[(int)cur] = _bodyFreeListNext[(int)idx];
							break;
						}
					}
					JPH.Assert(cur != BodyIDFreeListEnd >> (int)FreedBodyIndexShift);
				}

				// Put the body in the slot
				_bodies[(int)idx] = body;
				_bodyMotionProperties[(int)idx] = body.MotionPropertiesUnchecked;
			}
			else
			{
				// Ensure that all body IDs up to this body ID have been allocated and added to the free list
				while (idx > _bodies.Count)
				{
					// Push the id onto the freelist
					_bodies.Add(null!);
					_bodyMotionProperties.Add(null);
					_bodyFreeListNext.Add(_bodyIDFreeListStart);
					_bodyIDFreeListStart = ((nuint)(_bodies.Count - 1) << (int)FreedBodyIndexShift) | IsFreedBody;
				}

				// Add the element to the list
				_bodies.Add(body);
				_bodyMotionProperties.Add(body.MotionPropertiesUnchecked);
				_bodyFreeListNext.Add(0);
			}

			// Update cached number of bodies
			_numBodies++;

			// A custom ID establishes the current sequence number for this slot.
			// Keep normal allocation from immediately reissuing the same ID after this body is destroyed.
			_bodySequenceNumbers[(int)idx] = bodyID.SequenceNumber;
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
			, this, PhysicsLockTypes.BodiesList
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
			, this, PhysicsLockTypes.BodiesList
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
			DeleteBody(body);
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
			, this, PhysicsLockTypes.ActiveBodiesList
#endif
			);

#if JPH_ENABLE_ASSERTS
		JPH.Assert(!_activeBodiesLocked || t_overrideAllowActivation);
#endif

		for (int b = 0, bEnd = bodyIDs.Length; b < bEnd; b++)
			if (!bodyIDs[b].IsInvalid)
			{
				BodyID bodyId = bodyIDs[b];
				Body body = _bodies[(int)bodyId.Index];

				JPH.Assert(body.ID == bodyId);
				JPH.Assert(body.IsInBroadPhase(), "Use BodyInterface::AddBody to add the body first!");

				if (!body.IsStatic)
				{
					// Reset sleeping timer so that we don't immediately go to sleep again
					body.ResetSleepTimer();

					// Check if we're sleeping
					if (body._motionProperties.GetIndexInActiveBodiesInternal() == Body.InactiveIndex)
					{
						AddBodyToActiveBodies(body);

						// Call activation listener
						_activationListener?.OnBodyActivated(bodyId, body.UserData);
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
			, this, PhysicsLockTypes.ActiveBodiesList
#endif
			);

#if JPH_ENABLE_ASSERTS
		JPH.Assert(!_activeBodiesLocked || t_overrideAllowDeactivation);
#endif

		for (int b = 0, bEnd = bodyIDs.Length; b < bEnd; b++)
			if (!bodyIDs[b].IsInvalid)
			{
				BodyID bodyId = bodyIDs[b];
				Body body = _bodies[(int)bodyId.Index];

				JPH.Assert(body.ID == bodyId);
				JPH.Assert(body.IsInBroadPhase(), "Use BodyInterface::AddBody to add the body first!");

				if (body.IsActive())
				{
					// Remove the body from the active bodies list
					RemoveBodyFromActiveBodies(body);

					// Mark this body as no longer active
					body._motionProperties._islandIndex = Body.InactiveIndex;


					// Reset velocity
					body._motionProperties._linearVelocity = Vec3.Zero();
					body._motionProperties._angularVelocity = Vec3.Zero();

					// Call activation listener
					_activationListener?.OnBodyDeactivated(bodyId, body.UserData);
				}
			}
	}

	/// <summary>
	/// Update the motion quality for a body
	/// </summary>
	public void SetMotionQuality(Body body, MotionQuality motionQuality)
	{
		MotionProperties? mp = body.MotionPropertiesUnchecked;
		if (mp != null && mp.GetMotionQuality() != motionQuality)
		{
			using var @lock = new UniqueLock<Lock>(_activeBodiesMutex
#if JPH_ENABLE_ASSERTS
				, this, PhysicsLockTypes.ActiveBodiesList
#endif
				);

#if JPH_ENABLE_ASSERTS
			JPH.Assert(!_activeBodiesLocked);
#endif

			bool isActive = body.IsActive();
			if (isActive && mp.GetMotionQuality() == MotionQuality.LinearCast)
				--_numActiveCCDBodies;

			mp._motionQuality = motionQuality;

			if (isActive && mp.GetMotionQuality() == MotionQuality.LinearCast)
				++_numActiveCCDBodies;
		}
	}

	/// <summary>
	/// Get copy of the list of active bodies under protection of a lock.
	/// </summary>
	public void GetActiveBodies(BodyType type, ref BodyIDVector bodyIDs)
	{
		using var @lock = new UniqueLock<Lock>(_activeBodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, PhysicsLockTypes.ActiveBodiesList
#endif
			);

		BodyID[] activeBodies = _activeBodies[(int)type];
		bodyIDs.Assign(activeBodies.AsSpan(0, (int)Volatile.Read(ref _numActiveBodies[(int)type])));
	}

	/// <summary>
	/// Get the list of active bodies. Note: Not thread safe. The active bodies list can change at any moment.
	/// </summary>
	public BodyID[] GetActiveBodiesUnsafe(BodyType type) => _activeBodies[(int)type];

	/// <summary>
	/// Get the number of active bodies.
	/// </summary>
	public uint GetNumActiveBodies(BodyType type) => Volatile.Read(ref _numActiveBodies[(int)type]);

	/// <summary>
	/// Get the number of active bodies that are using continuous collision detection
	/// </summary>
	public uint NumActiveCCDBodies => _numActiveCCDBodies;

	/// <summary>
	/// Listener that is notified whenever a body is activated/deactivated
	/// </summary>
	public void SetBodyActivationListener(BodyActivationListener? listener)
	{
		using var @lock = new UniqueLock<Lock>(_activeBodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, PhysicsLockTypes.ActiveBodiesList
#endif
			);

		_activationListener = listener;
	}
	public BodyActivationListener? GetBodyActivationListener() => _activationListener;

	/// <summary>
	/// Check if this is a valid body pointer. When a body is freed the memory that the pointer occupies is reused to store a freelist.
	/// </summary>
	public static bool IsValidBodyPointer(Body body) => body != null;

	/// <summary>
	/// Get all bodies. Note that this can contain invalid body pointers, call IsValidBodyPointer to check.
	/// </summary>
	// public BodyVector GetBodies() { return mBodies; } // const overload, identical once const is dropped

	/// <summary>
	/// Get all bodies. Note that this can contain invalid body pointers, call IsValidBodyPointer to check.
	/// </summary>
	public BodyVector Bodies => _bodies;

	/// <summary>
	/// Port: the motion properties of each body, indexed as Bodies (null for static bodies and free slots). The source embeds them after
	/// the Body and reaches them by pointer arithmetic; here they are a separate object, so the contact solver reads them from this
	/// dense list instead of loading each Body and then its reference. Kept in step with Bodies where bodies are added and removed;
	/// a body's motion properties do not change while it is in the list.
	/// </summary>
	public List<MotionProperties?> BodyMotionProperties => _bodyMotionProperties;

	/// <summary>
	/// Get all body IDs under the protection of a lock
	/// </summary>
	public void GetBodyIDs(ref BodyIDVector bodies)
	{
		using var @lock = new UniqueLock<Lock>(_bodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, PhysicsLockTypes.BodiesList
#endif
			);

		// Reserve space for all bodies
		bodies.Clear();
		bodies.EnsureCapacity((int)_numBodies);

		// Iterate the list and find the bodies that are not null
		foreach (Body b in _bodies)
			if (IsValidBodyPointer(b))
				bodies.Add(b.ID);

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
	public Body GetBody(in BodyID id) => _bodies[(int)id.Index];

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
		uint idx = id.Index;
		if (idx >= _bodies.Count)
			return null;

		Body body = _bodies[(int)idx];
		if (IsValidBodyPointer(body) && body.ID == id)
			return body;

		return null;
	}

	/// <summary>
	/// Access the mutex for a single body
	/// </summary>
	public SharedMutex GetMutexForBody(in BodyID id) => _bodyMutexes.GetMutexByObjectIndex(id.Index);

	// Bodies are protected using an array of mutexes (so a fixed number, not 1 per body). Each bit in this mask indicates a locked mutex.
	
	// @name Batch body mutex access (do not use directly)
	public ulong GetAllBodiesMutexMask() => _bodyMutexes.NumMutexes == sizeof(ulong) * 8 ? ~(ulong)0 : ((ulong)1 << (int)_bodyMutexes.NumMutexes) - 1;
	public ulong GetMutexMask(ReadOnlySpan<BodyID> bodies)
	{
		JPH.Assert(sizeof(ulong) * 8 >= _bodyMutexes.NumMutexes, "MutexMask must have enough bits");

		if (bodies.Length >= (int)_bodyMutexes.NumMutexes)
		{
			// Just lock everything if there are too many bodies
			return GetAllBodiesMutexMask();
		}
		else
		{
			ulong mask = 0;
			for (int b = 0, bEnd = bodies.Length; b < bEnd; ++b)
				if (!bodies[b].IsInvalid)
				{
					uint index = _bodyMutexes.GetMutexIndex(bodies[b].Index);
					mask |= ((ulong)1 << (int)index);
				}
			return mask;
		}
	}
	public void LockRead(ulong mutexMask)
	{
#if JPH_ENABLE_ASSERTS
		PhysicsLock.CheckLock(this, PhysicsLockTypes.PerBody);
#endif

		int index = 0;
		for (ulong mask = mutexMask; mask != 0; mask >>= 1, index++)
			if ((mask & 1) != 0)
				_bodyMutexes.GetMutexByIndex((uint)index).EnterReadLock();
	}
	public void UnlockRead(ulong mutexMask)
	{
#if JPH_ENABLE_ASSERTS
		PhysicsLock.CheckUnlock(this, PhysicsLockTypes.PerBody);
#endif

		int index = 0;
		for (ulong mask = mutexMask; mask != 0; mask >>= 1, index++)
			if ((mask & 1) != 0)
				_bodyMutexes.GetMutexByIndex((uint)index).ExitReadLock();
	}
	public void LockWrite(ulong mutexMask)
	{
#if JPH_ENABLE_ASSERTS
		PhysicsLock.CheckLock(this, PhysicsLockTypes.PerBody);
#endif

		int index = 0;
		for (ulong mask = mutexMask; mask != 0; mask >>= 1, index++)
			if ((mask & 1) != 0)
				_bodyMutexes.GetMutexByIndex((uint)index).EnterWriteLock();
	}
	public void UnlockWrite(ulong mutexMask)
	{
#if JPH_ENABLE_ASSERTS
		PhysicsLock.CheckUnlock(this, PhysicsLockTypes.PerBody);
#endif

		int index = 0;
		for (ulong mask = mutexMask; mask != 0; mask >>= 1, index++)
			if ((mask & 1) != 0)
				_bodyMutexes.GetMutexByIndex((uint)index).ExitWriteLock();
	}

	/// <summary>
	/// Lock all bodies. This should only be done during PhysicsSystem.Update().
	/// </summary>
	public void LockAllBodies()
	{
#if JPH_ENABLE_ASSERTS
		PhysicsLock.CheckLock(this, PhysicsLockTypes.PerBody);
#endif
		_bodyMutexes.LockAll();

		PhysicsLock.sLock(_bodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, PhysicsLockTypes.BodiesList
#endif
			);
	}

	/// <summary>
	/// Unlock all bodies. This should only be done during PhysicsSystem.Update().
	/// </summary>
	public void UnlockAllBodies()
	{
		PhysicsLock.Unlock(_bodiesMutex
#if JPH_ENABLE_ASSERTS
			, this, PhysicsLockTypes.BodiesList
#endif
			);

#if JPH_ENABLE_ASSERTS
		PhysicsLock.CheckUnlock(this, PhysicsLockTypes.PerBody);
#endif
		_bodyMutexes.UnlockAll();
	}

	/// <summary>
	/// Set the Body.Flags.InvalidateContactCache flag for the specified body. This means that the collision cache is invalid for any body pair involving that body until the next physics step.
	/// </summary>
	public void InvalidateContactCacheForBody(Body body)
	{
		// If this is the first time we flip the collision cache invalid flag, we need to add it to an internal list to ensure we reset the flag at the end of the physics update
		if (body.InvalidateContactCacheInternal())
		{
			using var @lock = _bodiesCacheInvalidMutex.EnterScope();
			_bodiesCacheInvalid.Add(body.ID);
		}
	}

	/// <summary>
	/// Reset the Body.Flags.InvalidateContactCache flag for all bodies. All contact pairs in the contact cache will now by valid again.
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
				if (IsValidBodyPointer(b) && b.IsInBroadPhase() && (filter == null || filter.ShouldSaveBody(b)))
					bodies.Add(b);

			// Write state of bodies
			uint numBodies = (uint)bodies.Count;
			stream.Write(numBodies);
			foreach (Body b in bodies)
			{
				stream.Write(b.ID);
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

			if (stream.IsValidating)
			{
				// Read state of bodies, note this reads it in a way to be consistent with validation
				uint oldNumBodies = 0;
				foreach (Body b in _bodies)
					if (IsValidBodyPointer(b) && b.IsInBroadPhase())
						++oldNumBodies;
				uint numBodies = oldNumBodies; // Initialize to current value for validation
				stream.Read(ref numBodies);
				if (numBodies != oldNumBodies)
				{
					JPH.Assert(false, "Cannot handle adding/removing bodies");
					UnlockAllBodies();
					return false;
				}

				foreach (Body b in _bodies)
					if (IsValidBodyPointer(b) && b.IsInBroadPhase())
					{
						BodyID bodyId = b.ID; // Initialize to current value for validation
						stream.Read(ref bodyId);
						if (bodyId != b.ID)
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
				uint numBodies = 0;
				stream.Read(ref numBodies);

				// Iterate over the stored bodies and restore their state
				for (uint idx = 0; idx < numBodies; ++idx)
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
				, this, PhysicsLockTypes.ActiveBodiesList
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
				, this, PhysicsLockTypes.ActiveBodiesList
#endif
				);

#if JPH_ENABLE_ASSERTS
			JPH.Assert(!_activeBodiesLocked || t_overrideAllowActivation);
#endif

			if (isActive)
				AddBodyToActiveBodies(body);
			else
				RemoveBodyFromActiveBodies(body);
		}
	}

#if JPH_DEBUG_RENDERER
	public enum ShapeColor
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
	/// use DebugRenderer.Instance to draw.
	///
	/// E.g.:
	/// * To draw contact information, use ContactConstraintManager.DrawContactManifolds.
	/// * To draw when continuous collision detection is used, use PhysicsSystem.DrawMotionQualityLinearCast.
	/// * To draw what's going on in a CharacterVirtual update, use CharacterVirtual.DrawConstraints, CharacterVirtual.DrawWalkStairs and CharacterVirtual.DrawStickToFloor.
	/// * To draw the volume of water that interacts with a shape, use Shape.DrawSubmergedVolumes.
	/// </summary>
	public struct DrawSettings
	{
		public DrawSettings() { }

		/// <summary>Draw the GetSupport() function, used for convex collision detection</summary>
		public bool DrawGetSupportFunction = false;
		/// <summary>When drawing the support function, also draw which direction mapped to a specific support point</summary>
		public bool DrawSupportDirection = false;
		/// <summary>Draw the faces that were found colliding during collision detection</summary>
		public bool DrawGetSupportingFace = false;
		/// <summary>Draw the shapes of all bodies</summary>
		public bool DrawShape = true;
		/// <summary>When DrawShape is true and this is true, the shapes will be drawn in wireframe instead of solid.</summary>
		public bool DrawShapeWireframe = false;
		/// <summary>Coloring scheme to use for shapes</summary>
		public ShapeColor DrawShapeColor = ShapeColor.MotionTypeColor;
		/// <summary>Draw a bounding box per body</summary>
		public bool DrawBoundingBox = false;
		/// <summary>Draw the center of mass for each body</summary>
		public bool DrawCenterOfMassTransform = false;
		/// <summary>Draw the world transform (which can be different than the center of mass) for each body</summary>
		public bool DrawWorldTransform = false;
		/// <summary>Draw the velocity vector for each body</summary>
		public bool DrawVelocity = false;
		/// <summary>Draw the mass and inertia (as the box equivalent) for each body</summary>
		public bool DrawMassAndInertia = false;
		/// <summary>Draw stats regarding the sleeping algorithm of each body</summary>
		public bool DrawSleepStats = false;
		/// <summary>Draw the vertices of soft bodies</summary>
		public bool DrawSoftBodyVertices = false;
		/// <summary>Draw the velocities of the vertices of soft bodies</summary>
		public bool DrawSoftBodyVertexVelocities = false;
		/// <summary>Draw the edge constraints of soft bodies</summary>
		public bool DrawSoftBodyEdgeConstraints = false;
		/// <summary>Draw the bend constraints of soft bodies</summary>
		public bool DrawSoftBodyBendConstraints = false;
		/// <summary>Draw the volume constraints of soft bodies</summary>
		public bool DrawSoftBodyVolumeConstraints = false;
		/// <summary>Draw the skin constraints of soft bodies</summary>
		public bool DrawSoftBodySkinConstraints = false;
		/// <summary>Draw the LRA constraints of soft bodies</summary>
		public bool DrawSoftBodyLRAConstraints = false;
		/// <summary>Draw the rods of soft bodies</summary>
		public bool DrawSoftBodyRods = false;
		/// <summary>Draw the rod states (orientation and angular velocity) of soft bodies</summary>
		public bool DrawSoftBodyRodStates = false;
		/// <summary>Draw the rod bend twist constraints of soft bodies</summary>
		public bool DrawSoftBodyRodBendTwistConstraints = false;
		/// <summary>Draw the predicted bounds of soft bodies</summary>
		public bool DrawSoftBodyPredictedBounds = false;
		/// <summary>Coloring scheme to use for soft body constraints</summary>
		public SoftBodyConstraintColor DrawSoftBodyConstraintColor = SoftBodyConstraintColor.ConstraintType;
	}

	/// <summary>
	/// Draw the state of the bodies (debugging purposes)
	/// </summary>
	public void Draw(in DrawSettings drawSettings, in PhysicsSettings physicsSettings, DebugRenderer renderer, BodyDrawFilter? bodyFilter = null)
	{
		LockAllBodies();

		foreach (Body body in _bodies)
			if (IsValidBodyPointer(body) && body.IsInBroadPhase() && (bodyFilter == null || bodyFilter.ShouldDraw(body)))
			{
				JPH.Assert(_bodies[(int)body.ID.Index] == body);

				bool isSensor = body.IsSensor();

				// Determine drawing mode
				Color color = new Color();
				if (isSensor)
					color = Color.Yellow;
				else
					switch (drawSettings.DrawShapeColor)
					{
					case ShapeColor.InstanceColor:
						// Each instance has own color
						color = Color.GetDistinctColor((int)body._id.Index);
						break;

					case ShapeColor.ShapeTypeColor:
						color = ShapeFunctions.Get(body.GetShape().SubType).Color;
						break;

					case ShapeColor.MotionTypeColor:
						// Determine color based on motion type
						switch (body._motionType)
						{
						case MotionType.Static:
							color = Color.Grey;
							break;

						case MotionType.Kinematic:
							color = Color.Green;
							break;

						case MotionType.Dynamic:
							color = Color.GetDistinctColor((int)body._id.Index);
							break;

						default:
							JPH.Assert(false);
							color = Color.Black;
							break;
						}
						break;

					case ShapeColor.SleepColor:
						// Determine color based on motion type
						switch (body._motionType)
						{
						case MotionType.Static:
							color = Color.Grey;
							break;

						case MotionType.Kinematic:
							color = body.IsActive() ? Color.Green : Color.Red;
							break;

						case MotionType.Dynamic:
							color = body.IsActive() ? Color.Yellow : Color.Red;
							break;

						default:
							JPH.Assert(false);
							color = Color.Black;
							break;
						}
						break;

					case ShapeColor.IslandColor:
						// Determine color based on motion type
						switch (body._motionType)
						{
						case MotionType.Static:
							color = Color.Grey;
							break;

						case MotionType.Kinematic:
						case MotionType.Dynamic:
							{
								uint idx = body.GetMotionProperties().IslandIndexInternal;
								color = idx != Body.InactiveIndex ? Color.GetDistinctColor((int)idx) : Color.LightGrey;
							}
							break;

						default:
							JPH.Assert(false);
							color = Color.Black;
							break;
						}
						break;

					case ShapeColor.MaterialColor:
						color = Color.White;
						break;

					default:
						JPH.Assert(false);
						color = Color.Black;
						break;
					}

				// Draw the results of GetSupportFunction
				if (drawSettings.DrawGetSupportFunction)
					body._shape.DrawGetSupportFunction(renderer, body.GetCenterOfMassTransform(), Vec3.One(), color, drawSettings.DrawSupportDirection);

				// Draw the results of GetSupportingFace
				if (drawSettings.DrawGetSupportingFace)
					body._shape.DrawGetSupportingFace(renderer, body.GetCenterOfMassTransform(), Vec3.One());

				// Draw the shape
				if (drawSettings.DrawShape)
					body._shape.Draw(renderer, body.GetCenterOfMassTransform(), Vec3.One(), color, drawSettings.DrawShapeColor == ShapeColor.MaterialColor, drawSettings.DrawShapeWireframe || isSensor);

				// Draw bounding box
				if (drawSettings.DrawBoundingBox)
					renderer.DrawWireBox(body._bounds, color);

				// Draw center of mass transform
				if (drawSettings.DrawCenterOfMassTransform)
					renderer.DrawCoordinateSystem(body.GetCenterOfMassTransform(), 0.2f);

				// Draw world transform
				if (drawSettings.DrawWorldTransform)
					renderer.DrawCoordinateSystem(body.GetWorldTransform(), 0.2f);

				// Draw world space linear and angular velocity
				if (drawSettings.DrawVelocity)
				{
					RVec3 pos = body.GetCenterOfMassPosition();
					renderer.DrawArrow(pos, pos + body.GetLinearVelocity(), Color.Green, 0.1f);
					renderer.DrawArrow(pos, pos + body.GetAngularVelocity(), Color.Red, 0.1f);
				}

				if (drawSettings.DrawMassAndInertia && body.IsDynamic)
				{
					MotionProperties mp = body.GetMotionProperties();
					if (mp.GetInverseMass() > 0.0f
						&& !Vec3.sEquals(mp.GetInverseInertiaDiagonal(), Vec3.Zero()).TestAnyXYZTrue())
					{
						// Invert mass again
						float mass = 1.0f / mp.GetInverseMass();

						// Invert diagonal again
						Vec3 diagonal = mp.GetInverseInertiaDiagonal().Reciprocal();

						// Determine how big of a box has the equivalent inertia
						Vec3 boxSize = MassProperties.GetEquivalentSolidBoxSize(mass, diagonal);

						// Draw box with equivalent inertia
						renderer.DrawWireBox(body.GetCenterOfMassTransform() * Mat44.Rotation(mp.InertiaRotation), new AABox(-0.5f * boxSize, 0.5f * boxSize), Color.Orange);

						// Draw mass
						renderer.DrawText3D(body.GetCenterOfMassPosition(), string.Create(CultureInfo.InvariantCulture, $"{(double)mass:F2}"), Color.Orange, 0.2f);
					}
				}

				if (drawSettings.DrawSleepStats && body.IsDynamic && body.IsActive())
				{
					// Draw stats to know which bodies could go to sleep
					string text = string.Create(CultureInfo.InvariantCulture, $"t: {(double)body._motionProperties._sleepTestTimer:F1}");
					byte g = (byte)Clamp(255.0f * body._motionProperties._sleepTestTimer / physicsSettings.TimeBeforeSleep, 0.0f, 255.0f);
					Color sleepColor = new Color(0, (byte)(255 - g), g);
					renderer.DrawText3D(body.GetCenterOfMassPosition(), text, sleepColor, 0.2f);
					for (int i = 0; i < 3; ++i)
						renderer.DrawMarker(
#if JPH_DOUBLE_PRECISION
							body._motionProperties.GetSleepTestOffset() +
#endif
							body._motionProperties._sleepTestSpheres[i].GetCenter(), sleepColor, body._motionProperties._sleepTestSpheres[i].Radius);
				}

				if (body.IsSoftBody)
				{
					SoftBodyMotionProperties mp = (SoftBodyMotionProperties)body.GetMotionProperties();
					RMat44 com = body.GetCenterOfMassTransform();

					if (drawSettings.DrawSoftBodyVertices)
						mp.DrawVertices(renderer, com);

					if (drawSettings.DrawSoftBodyVertexVelocities)
						mp.DrawVertexVelocities(renderer, com);

					if (drawSettings.DrawSoftBodyEdgeConstraints)
						mp.DrawEdgeConstraints(renderer, com, drawSettings.DrawSoftBodyConstraintColor);

					if (drawSettings.DrawSoftBodyRods)
						mp.DrawRods(renderer, com, drawSettings.DrawSoftBodyConstraintColor);

					if (drawSettings.DrawSoftBodyRodStates)
						mp.DrawRodStates(renderer, com, drawSettings.DrawSoftBodyConstraintColor);

					if (drawSettings.DrawSoftBodyRodBendTwistConstraints)
						mp.DrawRodBendTwistConstraints(renderer, com, drawSettings.DrawSoftBodyConstraintColor);

					if (drawSettings.DrawSoftBodyBendConstraints)
						mp.DrawBendConstraints(renderer, com, drawSettings.DrawSoftBodyConstraintColor);

					if (drawSettings.DrawSoftBodyVolumeConstraints)
						mp.DrawVolumeConstraints(renderer, com, drawSettings.DrawSoftBodyConstraintColor);

					if (drawSettings.DrawSoftBodySkinConstraints)
						mp.DrawSkinConstraints(renderer, com, drawSettings.DrawSoftBodyConstraintColor);

					if (drawSettings.DrawSoftBodyLRAConstraints)
						mp.DrawLRAConstraints(renderer, com, drawSettings.DrawSoftBodyConstraintColor);

					if (drawSettings.DrawSoftBodyPredictedBounds)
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
			JPH.Assert(!GetOverrideAllowActivation());
			SetOverrideAllowActivation(allowActivation);

			JPH.Assert(!GetOverrideAllowDeactivation());
			SetOverrideAllowDeactivation(allowDeactivation);
		}

		public readonly void Dispose()
		{
			SetOverrideAllowActivation(false);
			SetOverrideAllowDeactivation(false);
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
			, this, PhysicsLockTypes.ActiveBodiesList
#endif
			);

		for (uint type = 0; type < BodyTypeCount; ++type)
			for (int id = 0, idEnd = (int)Volatile.Read(ref _numActiveBodies[type]); id < idEnd; ++id)
			{
				Body body = _bodies[(int)_activeBodies[type][id].Index];
				body.ValidateCachedBounds();
			}
	}
#endif // JPH_DEBUG


	/// <summary>
	/// Increment and get the sequence number of the body
	/// </summary>
	private byte GetNextSequenceNumber(int bodyIndex) => ++_bodySequenceNumbers[bodyIndex];

	/// <summary>
	/// Add a single body to _activeBodies, note doesn't lock the active body mutex!
	/// </summary>
	private void AddBodyToActiveBodies(Body body)
	{
		// Select the correct array to use
		int type = (int)body.GetBodyType();
		ref uint numActiveBodies = ref _numActiveBodies[type];
		BodyID[] activeBodies = _activeBodies[type];

		MotionProperties mp = body._motionProperties;
		uint numActiveBodiesVal = Volatile.Read(ref numActiveBodies);
		Volatile.Write(ref mp._indexInActiveBodies, numActiveBodiesVal); // Can be read without lock by other threads (e.g. Body.IsActive)
		JPH.Assert(numActiveBodiesVal < GetMaxBodies());
		activeBodies[numActiveBodiesVal] = body.ID;
		Interlocked.Add(ref numActiveBodies, 1); // Increment atomic after setting the body ID so that PhysicsSystem.JobFindCollisions (which doesn't lock the _activeBodiesMutex) will only read valid IDs

		// Count CCD bodies
		if (mp.GetMotionQuality() == MotionQuality.LinearCast)
			_numActiveCCDBodies++;
	}

	/// <summary>
	/// Remove a single body from _activeBodies, note doesn't lock the active body mutex!
	/// </summary>
	private void RemoveBodyFromActiveBodies(Body body)
	{
		// Select the correct array to use
		int type = (int)body.GetBodyType();
		ref uint numActiveBodies = ref _numActiveBodies[type];
		BodyID[] activeBodies = _activeBodies[type];

		uint lastBodyIndex = Volatile.Read(ref numActiveBodies) - 1;
		MotionProperties mp = body._motionProperties;
		uint indexInActiveBodies = mp.GetIndexInActiveBodiesInternal();
		if (indexInActiveBodies != lastBodyIndex)
		{
			// This is not the last body, use the last body to fill the hole
			BodyID lastBodyId = activeBodies[lastBodyIndex];
			activeBodies[indexInActiveBodies] = lastBodyId;

			// Update that body's index in the active list.
			// Note that we don't hold the lock of lastBody, so another thread can be reading this value at the same time (e.g. through Body.IsActive).
			// This is fine since we change it from one valid index to another, so the active state of lastBody doesn't change.
			Body lastBody = _bodies[(int)lastBodyId.Index];
			JPH.Assert(lastBody._motionProperties.GetIndexInActiveBodiesInternal() == lastBodyIndex);
			Volatile.Write(ref lastBody._motionProperties._indexInActiveBodies, indexInActiveBodies);
		}

		// Mark this body as no longer active
		Volatile.Write(ref mp._indexInActiveBodies, Body.InactiveIndex);

		// Remove unused element from active bodies list
		Interlocked.Add(ref numActiveBodies, unchecked((uint)-1));

		// Count CCD bodies
		if (mp.GetMotionQuality() == MotionQuality.LinearCast)
			_numActiveCCDBodies--;
	}

	/// <summary>
	/// Helper function to remove a body from the manager
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private Body RemoveBodyInternal(in BodyID bodyID)
	{
		// Get body
		uint idx = bodyID.Index;
		Body body = _bodies[(int)idx];

		// Validate that it can be removed
		JPH.Assert(body.ID == bodyID);
		JPH.Assert(!body.IsActive());
		JPH.Assert(!body.IsInBroadPhase(), "Use BodyInterface::RemoveBody to remove this body first!");

		// Push the id onto the freelist
		_bodies[(int)idx] = null!;
		_bodyMotionProperties[(int)idx] = null;
		_bodyFreeListNext[(int)idx] = _bodyIDFreeListStart;
		_bodyIDFreeListStart = ((nuint)idx << (int)FreedBodyIndexShift) | IsFreedBody;

		return body;
	}

	/// <summary>
	/// Helper function to delete a body (which could actually be a BodyWithMotionProperties)
	/// </summary>
	private static void DeleteBody(Body body)
	{
		if (body._motionProperties != null)
		{
#if JPH_ENABLE_ASSERTS
			body._motionProperties = null;
#endif
			if (body.IsSoftBody)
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
		nuint numFreed = 0;
		for (nuint start = _bodyIDFreeListStart; start != BodyIDFreeListEnd; start = _bodyFreeListNext[(int)(start >> (int)FreedBodyIndexShift)])
		{
			JPH.Assert((start & IsFreedBody) != 0);
			numFreed++;
		}
		JPH.Assert(_numBodies == (nuint)_bodies.Count - numFreed);
	}
#endif // defined(JPH_DEBUG) && _defined(JPH_ENABLE_ASSERTS)

	/// <summary>
	/// List of pointers to all bodies. Contains invalid pointers for deleted bodies, check with IsValidBodyPointer. Note that this array is reserved to the max bodies that is passed in the Init function so that adding bodies will not reallocate the array.
	/// </summary>
	private readonly BodyVector _bodies = new();
	private readonly List<MotionProperties?> _bodyMotionProperties = new();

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
	private static readonly nuint BodyIDFreeListEnd = ~(nuint)0;

	/// <summary>
	/// Bit that indicates a pointer in _bodies is actually the index of the next freed body. We use the lowest bit because we know that Bodies need to be 16 byte aligned so addresses can never end in a 1 bit.
	/// </summary>
	private const nuint IsFreedBody = 1;

	/// <summary>
	/// Amount of bits to shift to get an index to the next freed body
	/// </summary>
	private const uint FreedBodyIndexShift = 1;

	/// <summary>
	/// Index of first entry in _bodies that is unused
	/// </summary>
	private nuint _bodyIDFreeListStart = BodyIDFreeListEnd;

	/// <summary>
	/// Protects _bodies array (but not the bodies it points to), _numBodies and _bodyIDFreeListStart
	/// </summary>
	private readonly Lock _bodiesMutex = new();

	/// <summary>
	/// An array of mutexes protecting the bodies in the _bodies array
	/// </summary>
	private readonly MutexArray<SharedMutex> _bodyMutexes = new();

	/// <summary>
	/// List of next sequence number for a body ID
	/// </summary>
	private readonly List<byte> _bodySequenceNumbers = new();

	/// <summary>
	/// Mutex that protects the _activeBodies array
	/// </summary>
	private readonly Lock _activeBodiesMutex = new();

	/// <summary>
	/// List of all active dynamic bodies (size is equal to max amount of bodies)
	/// </summary>
	private readonly BodyID[][] _activeBodies = new BodyID[BodyTypeCount][];

	/// <summary>
	/// How many bodies there are in the list of active bodies
	/// </summary>
	private readonly uint[] _numActiveBodies = new uint[BodyTypeCount];

	/// <summary>
	/// How many of the active bodies have continuous collision detection enabled
	/// </summary>
	private uint _numActiveCCDBodies = 0;

	/// <summary>
	/// Mutex that protects the _bodiesCacheInvalid array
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
	[ThreadStatic] private static bool t_overrideAllowActivation;
	[ThreadStatic] private static bool t_overrideAllowDeactivation;

	private static bool GetOverrideAllowActivation() => t_overrideAllowActivation;

	private static void SetOverrideAllowActivation(bool value) => t_overrideAllowActivation = value;

	private static bool GetOverrideAllowDeactivation() => t_overrideAllowDeactivation;

	private static void SetOverrideAllowDeactivation(bool value) => t_overrideAllowDeactivation = value;

	/// <summary>
	/// Debug system that tries to limit changes to active bodies during the PhysicsSystem.Update()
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
	public new MotionProperties MotionProperties = new();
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

	public new SoftBodyMotionProperties MotionProperties = new();
	public new SoftBodyShape Shape = new();
}
// @endcond
