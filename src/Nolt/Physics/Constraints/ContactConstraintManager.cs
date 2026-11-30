// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

////////////////////////////////////////////////////////////////////////////////////////////////////////
// ContactConstraintManager
////////////////////////////////////////////////////////////////////////////////////////////////////////

/// <summary>
/// A contact constraint manager manages all contacts between two bodies
///
/// WARNING: This class is an internal part of PhysicsSystem, it has no functions that can be called by users of the library.
/// </summary>
public class ContactConstraintManager : IDisposable
{
	/// <summary>
	/// Constructor
	/// </summary>
	public ContactConstraintManager(in PhysicsSettings physicsSettings)
	{
		_physicsSettings = physicsSettings;

#if JPH_ENABLE_ASSERTS
		// For the first frame mark this empty buffer as finalized
		_cache[_cacheWriteIdx ^ 1].Finalize();
#endif
	}

	// Not in the source: the source reads PhysicsSystem::mPhysicsSettings through a reference, a C# class cannot hold a reference to a struct field of another object, so PhysicsSystem::SetPhysicsSettings passes the new settings here
	internal void SetPhysicsSettings(in PhysicsSettings physicsSettings) => _physicsSettings = physicsSettings;

	public unsafe void Dispose()
	{
		JPH.Assert(_constraints == null);
		JPH.Assert(_constraintIdxToOffset == null);
	}

	/// <summary>
	/// Initialize the system.
	/// @param inMaxBodyPairs Maximum amount of body pairs to process (anything else will fall through the world), this number should generally be much higher than the max amount of contact points as there will be lots of bodies close that are not actually touching
	/// @param inMaxContactConstraints Maximum amount of contact constraints to process (anything else will fall through the world)
	/// </summary>
	public void Init(uint maxBodyPairs, uint maxContactConstraints)
	{
		// Limit the number of constraints so that the allocation size fits in an unsigned integer
		_maxConstraints = (cMaxContactConstraintsLimit < maxContactConstraints ? cMaxContactConstraintsLimit : maxContactConstraints);
		JPH.Assert(_maxConstraints == maxContactConstraints, "Cannot support this many contact constraints!");
		_maxConstraints = (_maxConstraints < 4u ? 4u : _maxConstraints); // Because our hash map requires at least 4 buckets, we need to have a minimum number of constraints

		// Calculate worst case cache usage
		uint maxManifoldSizePerConstraint = (uint)(Unsafe.SizeOf<LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue>() + CachedManifold.sGetRequiredExtraSize(MaxContactPoints));
		// static_assert(cMaxManifoldSizePerConstraint < cMaxConstraintSize); // If not true, then the next line can overflow
		uint cachedManifoldsSize = _maxConstraints * maxManifoldSizePerConstraint;

		// Init the caches
		_cache[0].Init(maxBodyPairs, _maxConstraints, cachedManifoldsSize);
		_cache[1].Init(maxBodyPairs, _maxConstraints, cachedManifoldsSize);
	}

	/// <summary>
	/// Listener that is notified whenever a contact point between two bodies is added/updated/removed
	/// </summary>
	public void SetContactListener(ContactListener? listener) => _contactListener = listener;
	public ContactListener? GetContactListener() => _contactListener;

	/// <summary>
	/// Callback function to combine the restitution or friction of two bodies
	/// Note that when merging manifolds (when PhysicsSettings::mUseManifoldReduction is true) you will only get a callback for the merged manifold.
	/// It is not possible in that case to get all sub shape ID pairs that were colliding, you'll get the first encountered pair.
	/// </summary>
	// using CombineFunction = float (*)(const Body &inBody1, const SubShapeID &inSubShapeID1, const Body &inBody2, const SubShapeID &inSubShapeID2);

	/// <summary>
	/// Set the function that combines the friction of two bodies and returns it
	/// Default method is the geometric mean: sqrt(friction1 * friction2).
	/// </summary>
	public unsafe void SetCombineFriction(delegate*<Body, in SubShapeID, Body, in SubShapeID, float> combineFriction) => _combineFriction = combineFriction;
	public unsafe delegate*<Body, in SubShapeID, Body, in SubShapeID, float> GetCombineFriction() => _combineFriction;

	/// <summary>
	/// Set the function that combines the restitution of two bodies and returns it
	/// Default method is max(restitution1, restitution1)
	/// </summary>
	public unsafe void SetCombineRestitution(delegate*<Body, in SubShapeID, Body, in SubShapeID, float> combineRestitution) => _combineRestitution = combineRestitution;
	public unsafe delegate*<Body, in SubShapeID, Body, in SubShapeID, float> GetCombineRestitution() => _combineRestitution;

	/// <summary>
	/// Get the max number of contact constraints that are allowed
	/// </summary>
	public uint32 GetMaxConstraints() => _maxConstraints;

	/// <summary>
	/// Check with the listener if inBody1 and inBody2 could collide, returns false if not
	/// </summary>
	public ValidateResult ValidateContactPoint(Body body1, Body body2, RVec3Arg baseOffset, in CollideShapeResult collisionResult)
	{
		if (_contactListener == null)
			return ValidateResult.AcceptAllContactsForThisBodyPair;

		return _contactListener.OnContactValidate(body1, body2, baseOffset, collisionResult);
	}

	/// <summary>
	/// Sets up the constraint buffer. Should be called before starting collision detection.
	/// </summary>
	public unsafe void PrepareConstraintBuffer(PhysicsUpdateContext context)
	{
		// Store context
		_updateContext = context;

		// Store read / write cache
		_readCache = _cacheWriteIdx ^ 1;
		_writeCache = _cacheWriteIdx;

		// Allocate temporary constraint buffer
		JPH.Assert(_constraints == null);
		// Port: the constraints hold BodyIDs, not Body references (see ContactConstraint), so the buffer can come from the TempAllocator like the source's
		_constraints = (byte*)context.mTempAllocator.Allocate(_maxConstraints * cMaxConstraintSize);
		JPH.Assert(_constraintIdxToOffset == null);
		_constraintIdxToOffset = (uint32*)context.mTempAllocator.Allocate(_maxConstraints * sizeof(uint32));
	}

	/// <summary>
	/// Max 4 contact points are needed for a stable manifold
	/// </summary>
	public const int MaxContactPoints = 4;

	/// <summary>
	/// Contacts are allocated in a lock free hash map
	/// </summary>
	public class ContactAllocator : LFHMAllocatorContext
	{
		// using LFHMAllocatorContext::LFHMAllocatorContext;
		public ContactAllocator(LFHMAllocator allocator, uint32 blockSize) : base(allocator, blockSize)
		{
		}

		/// <summary>
		/// Total number of body pairs added using this allocator
		/// </summary>
		public uint mNumBodyPairs = 0;

		/// <summary>
		/// Total number of manifolds added using this allocator
		/// </summary>
		public uint mNumManifolds = 0;

		/// <summary>
		/// Errors reported on this allocator
		/// </summary>
		public EPhysicsUpdateError mErrors = EPhysicsUpdateError.None;
	}

	/// <summary>
	/// Get a new allocator context for storing contacts. Note that you should call this once and then add multiple contacts using the context.
	/// </summary>
	public ContactAllocator GetContactAllocator() => _cache[_cacheWriteIdx].GetContactAllocator();

	/// <summary>
	/// Check if the contact points from the previous frame are reusable and if so copy them.
	/// When the cache was usable and the pair has been handled: outPairHandled = true.
	/// </summary>
	// using DispatchFunc = void (ContactConstraintManager::*)(ContactAllocator &, Body &, Body &, const CachedBodyPair &, CachedBodyPair &);
	private unsafe delegate void GetContactsFromCache_DispatchFunc(ContactConstraintManager inThis, ContactAllocator contactAllocator, Body body1, Body body2, in CachedBodyPair inCachedBodyPair, ref CachedBodyPair outCachedBodyPair);

	// Build dispatch table
	// Note: Non-dynamic vs non-dynamic can happen in this case due to one body being a sensor, so we need to have an extended table here
	private static readonly GetContactsFromCache_DispatchFunc[] GetContactsFromCache_table = [
		null, // Static vs static doesn't exist
		(inThis, contactAllocator, body1, body2, in inCachedBodyPair, ref outCachedBodyPair) => inThis.TemplatedGetContactsFromCache<MotionTypeStatic, MotionTypeKinematic>(contactAllocator, body1, body2, inCachedBodyPair, ref outCachedBodyPair),
		(inThis, contactAllocator, body1, body2, in inCachedBodyPair, ref outCachedBodyPair) => inThis.TemplatedGetContactsFromCache<MotionTypeStatic, MotionTypeDynamic>(contactAllocator, body1, body2, inCachedBodyPair, ref outCachedBodyPair),
		(inThis, contactAllocator, body1, body2, in inCachedBodyPair, ref outCachedBodyPair) => inThis.TemplatedGetContactsFromCache<MotionTypeKinematic, MotionTypeStatic>(contactAllocator, body1, body2, inCachedBodyPair, ref outCachedBodyPair),
		(inThis, contactAllocator, body1, body2, in inCachedBodyPair, ref outCachedBodyPair) => inThis.TemplatedGetContactsFromCache<MotionTypeKinematic, MotionTypeKinematic>(contactAllocator, body1, body2, inCachedBodyPair, ref outCachedBodyPair),
		(inThis, contactAllocator, body1, body2, in inCachedBodyPair, ref outCachedBodyPair) => inThis.TemplatedGetContactsFromCache<MotionTypeKinematic, MotionTypeDynamic>(contactAllocator, body1, body2, inCachedBodyPair, ref outCachedBodyPair),
		(inThis, contactAllocator, body1, body2, in inCachedBodyPair, ref outCachedBodyPair) => inThis.TemplatedGetContactsFromCache<MotionTypeDynamic, MotionTypeStatic>(contactAllocator, body1, body2, inCachedBodyPair, ref outCachedBodyPair),
		(inThis, contactAllocator, body1, body2, in inCachedBodyPair, ref outCachedBodyPair) => inThis.TemplatedGetContactsFromCache<MotionTypeDynamic, MotionTypeKinematic>(contactAllocator, body1, body2, inCachedBodyPair, ref outCachedBodyPair),
		(inThis, contactAllocator, body1, body2, in inCachedBodyPair, ref outCachedBodyPair) => inThis.TemplatedGetContactsFromCache<MotionTypeDynamic, MotionTypeDynamic>(contactAllocator, body1, body2, inCachedBodyPair, ref outCachedBodyPair)
	];

	public unsafe void GetContactsFromCache(ContactAllocator contactAllocator, Body inBody1, Body inBody2, out bool pairHandled)
	{
		// Start with not handled
		pairHandled = false;

		// Swap bodies so that body 1 id < body 2 id
		Body body1, body2;
		if (inBody1.GetID() < inBody2.GetID())
		{
			body1 = inBody1;
			body2 = inBody2;
		}
		else
		{
			body1 = inBody2;
			body2 = inBody1;
		}

		// Find the cached body pair
		BodyPair bodyPairKey = new(body1.GetID(), body2.GetID());
		uint64 bodyPairHash = bodyPairKey.GetHash();
		LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValue* kv = _cache[_readCache].Find(bodyPairKey, bodyPairHash);
		if (kv == null)
			return;
		ref CachedBodyPair inputCbp = ref kv->GetValue();

		// Get relative translation
		Quat invR1 = body1.GetRotation().Conjugated();
		Vec3 deltaPosition = invR1 * (Vec3)(body2.GetCenterOfMassPosition() - body1.GetCenterOfMassPosition());

		// Get old position delta
		Vec3 oldDeltaPosition = Vec3.sLoadFloat3Unsafe(inputCbp.mDeltaPosition);

		// Check if bodies are still roughly in the same relative position
		if ((deltaPosition - oldDeltaPosition).LengthSq() > _physicsSettings.mBodyPairCacheMaxDeltaPositionSq)
			return;

		// Determine relative orientation
		Quat deltaRotation = invR1 * body2.GetRotation();

		// Reconstruct old quaternion delta
		Quat oldDeltaRotation = Quat.sLoadFloat3Unsafe(inputCbp.mDeltaRotation);

		// Check if bodies are still roughly in the same relative orientation
		// The delta between 2 quaternions p and q is: p q^* = [rotation_axis * sin(angle / 2), cos(angle / 2)]
		// From the W component we can extract the angle: cos(angle / 2) = px * qx + py * qy + pz * qz + pw * qw = p . q
		// Since we want to abort if the rotation is smaller than -angle or bigger than angle, we can write the comparison as |p . q| < cos(angle / 2)
		if (MathF.Abs(deltaRotation.Dot(oldDeltaRotation)) < _physicsSettings.mBodyPairCacheCosMaxDeltaRotationDiv2)
			return;

		// The cache is valid, return that we've handled this body pair
		pairHandled = true;

		// Copy the cached body pair to this frame
		LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValue* outputBpKv = _cache[_writeCache].Create(contactAllocator, bodyPairKey, bodyPairHash);
		if (outputBpKv == null)
			return; // Out of cache space
		ref CachedBodyPair outputCbp = ref outputBpKv->GetValue();
		outputCbp = inputCbp;

		// If there were no contacts, we have handled the contact
		if (inputCbp.mFirstCachedManifold == LockFreeHashMap<SubShapeIDPair, CachedManifold>.cInvalidHandle)
			return;

		// Dispatch to the correct templated form
		GetContactsFromCache_table[(int)body1.GetMotionType() * 3 + (int)body2.GetMotionType()](this, contactAllocator, body1, body2, inputCbp, ref outputCbp);
	}

	/// <summary>
	/// Handle used to keep track of the current body pair
	/// </summary>
	// using BodyPairHandle = void *;

	/// <summary>
	/// Create a handle for a colliding body pair so that contact constraints can be added between them.
	/// Needs to be called once per body pair per frame before calling AddContactConstraint.
	/// </summary>
	public unsafe void* AddBodyPair(ContactAllocator contactAllocator, Body inBody1, Body inBody2)
	{
		// Swap bodies so that body 1 id < body 2 id
		Body body1, body2;
		if (inBody1.GetID() < inBody2.GetID())
		{
			body1 = inBody1;
			body2 = inBody2;
		}
		else
		{
			body1 = inBody2;
			body2 = inBody1;
		}

		// Add an entry
		BodyPair bodyPairKey = new(body1.GetID(), body2.GetID());
		uint64 bodyPairHash = bodyPairKey.GetHash();
		LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValue* bodyPairKv = _cache[_writeCache].Create(contactAllocator, bodyPairKey, bodyPairHash);
		if (bodyPairKv == null)
			return null; // Out of cache space
		ref CachedBodyPair cbp = ref bodyPairKv->GetValue();
		cbp.mFirstCachedManifold = LockFreeHashMap<SubShapeIDPair, CachedManifold>.cInvalidHandle;

		// Get relative translation
		Quat invR1 = body1.GetRotation().Conjugated();
		Vec3 deltaPosition = invR1 * (Vec3)(body2.GetCenterOfMassPosition() - body1.GetCenterOfMassPosition());

		// Store it
		deltaPosition.StoreFloat3(out cbp.mDeltaPosition);

		// Determine relative orientation
		Quat deltaRotation = invR1 * body2.GetRotation();

		// Store it
		deltaRotation.StoreFloat3(out cbp.mDeltaRotation);

		return Unsafe.AsPointer(ref cbp);
	}

	/// <summary>
	/// Add a contact constraint for this frame.
	///
	/// @param ioContactAllocator The allocator that reserves memory for the contacts
	/// @param ioActivateAndLinkBodies When true, this function attempts to activate and link the bodies and then sets ioActivateAndLinkBodies to false so that it only happens once
	/// @param inBodyPair The handle for the contact cache for this body pair
	/// @param inBody1 The first body that is colliding
	/// @param inBody2 The second body that is colliding
	/// @param inManifold The manifold that describes the collision
	///
	/// This is using the approach described in 'Modeling and Solving Constraints' by Erin Catto presented at GDC 2009 (and later years with slight modifications).
	/// We're using the formulas from slide 50 - 53 combined.
	///
	/// Euler velocity integration:
	///
	/// v1' = v1 + M^-1 P
	///
	/// Impulse:
	///
	/// P = J^T lambda
	///
	/// Constraint force:
	///
	/// lambda = -K^-1 J v1
	///
	/// Inverse effective mass:
	///
	/// K = J M^-1 J^T
	///
	/// Constraint equation (limits movement in 1 axis):
	///
	/// C = (p2 - p1) . n
	///
	/// Jacobian (for position constraint)
	///
	/// J = [-n, -r1 x n, n, r2 x n]
	///
	/// n = contact normal (pointing away from body 1).
	/// p1, p2 = positions of collision on body 1 and 2.
	/// r1, r2 = contact point relative to center of mass of body 1 and body 2 (r1 = p1 - x1, r2 = p2 - x2).
	/// v1, v2 = (linear velocity, angular velocity): 6 vectors containing linear and angular velocity for body 1 and 2.
	/// M = mass matrix, a diagonal matrix of the mass and inertia with diagonal [m1, I1, m2, I2].
	/// </summary>
	// using DispatchFunc = void (ContactConstraintManager::*)(ContactAllocator &, bool &, BodyPairHandle, Body &, Body &, const ContactManifold &);
	private unsafe delegate void AddContactConstraint_DispatchFunc(ContactConstraintManager inThis, ContactAllocator contactAllocator, ref bool activateAndLinkBodies, void* bodyPairHandle, Body body1, Body body2, in ContactManifold manifold);

	// Build dispatch table
	// Note: Non-dynamic vs non-dynamic can happen in this case due to one body being a sensor, so we need to have an extended table here
	private static unsafe readonly AddContactConstraint_DispatchFunc[] AddContactConstraint_table = [
		null, // Static vs static doesn't exist
		(inThis, contactAllocator, ref activateAndLinkBodies, bodyPairHandle, body1, body2, in manifold) => inThis.TemplatedAddContactConstraint<MotionTypeStatic, MotionTypeKinematic>(contactAllocator, ref activateAndLinkBodies, bodyPairHandle, body1, body2, manifold),
		(inThis, contactAllocator, ref activateAndLinkBodies, bodyPairHandle, body1, body2, in manifold) => inThis.TemplatedAddContactConstraint<MotionTypeStatic, MotionTypeDynamic>(contactAllocator, ref activateAndLinkBodies, bodyPairHandle, body1, body2, manifold),
		(inThis, contactAllocator, ref activateAndLinkBodies, bodyPairHandle, body1, body2, in manifold) => inThis.TemplatedAddContactConstraint<MotionTypeKinematic, MotionTypeStatic>(contactAllocator, ref activateAndLinkBodies, bodyPairHandle, body1, body2, manifold),
		(inThis, contactAllocator, ref activateAndLinkBodies, bodyPairHandle, body1, body2, in manifold) => inThis.TemplatedAddContactConstraint<MotionTypeKinematic, MotionTypeKinematic>(contactAllocator, ref activateAndLinkBodies, bodyPairHandle, body1, body2, manifold),
		(inThis, contactAllocator, ref activateAndLinkBodies, bodyPairHandle, body1, body2, in manifold) => inThis.TemplatedAddContactConstraint<MotionTypeKinematic, MotionTypeDynamic>(contactAllocator, ref activateAndLinkBodies, bodyPairHandle, body1, body2, manifold),
		(inThis, contactAllocator, ref activateAndLinkBodies, bodyPairHandle, body1, body2, in manifold) => inThis.TemplatedAddContactConstraint<MotionTypeDynamic, MotionTypeStatic>(contactAllocator, ref activateAndLinkBodies, bodyPairHandle, body1, body2, manifold),
		(inThis, contactAllocator, ref activateAndLinkBodies, bodyPairHandle, body1, body2, in manifold) => inThis.TemplatedAddContactConstraint<MotionTypeDynamic, MotionTypeKinematic>(contactAllocator, ref activateAndLinkBodies, bodyPairHandle, body1, body2, manifold),
		(inThis, contactAllocator, ref activateAndLinkBodies, bodyPairHandle, body1, body2, in manifold) => inThis.TemplatedAddContactConstraint<MotionTypeDynamic, MotionTypeDynamic>(contactAllocator, ref activateAndLinkBodies, bodyPairHandle, body1, body2, manifold)
	];

	// Perf: locals are not zeroed on entry; every local is written before it is read and none is stackalloc
	[System.Runtime.CompilerServices.SkipLocalsInit]
	public unsafe void AddContactConstraint(ContactAllocator contactAllocator, ref bool activateAndLinkBodies, void* bodyPair, Body inBody1, Body inBody2, in ContactManifold inManifold)
	{
		JPH.Assert(inManifold.mWorldSpaceNormal.IsNormalized());

		// Swap bodies so that body 1 id < body 2 id
		ref readonly ContactManifold manifold = ref inManifold;
		Body body1, body2;
		// Perf: the C++ `ContactManifold temp;` leaves it uninitialised (its arrays empty) and only reads it after the swap below has
		// written every field. ContactManifold is unmanaged, so it is left uninitialised here too instead of zeroing 2 KB.
		ContactManifold temp;
		System.Runtime.CompilerServices.Unsafe.SkipInit(out temp);
		if (inBody2.GetID() < inBody1.GetID())
		{
			body1 = inBody2;
			body2 = inBody1;
			// Perf: written through out instead of returned by value (a zeroed temporary and a 2 KB copy)
			inManifold.SwapShapes(out temp);
			manifold = ref temp;
		}
		else
		{
			body1 = inBody1;
			body2 = inBody2;
			manifold = ref inManifold;
		}

		// Dispatch to the correct templated form
		AddContactConstraint_table[(int)body1.GetMotionType() * 3 + (int)body2.GetMotionType()](this, contactAllocator, ref activateAndLinkBodies, bodyPair, body1, body2, manifold);
	}

	/// <summary>
	/// Finalizes the contact cache, the contact cache that was generated during the calls to AddContactConstraint in this update
	/// will be used from now on to read from. After finalizing the contact cache, the contact removed callbacks will be called.
	/// inExpectedNumBodyPairs / inExpectedNumManifolds are the amount of body pairs / manifolds found in the previous step and is
	/// used to determine the amount of buckets the contact cache hash map will use in the next update.
	/// </summary>
	public void FinalizeContactCacheAndCallContactPointRemovedCallbacks(uint expectedNumBodyPairs, uint expectedNumManifolds)
	{
#if JPH_ENABLE_ASSERTS
		// Mark cache as finalized
		ref ManifoldCache oldWriteCache = ref _cache[_cacheWriteIdx];
		oldWriteCache.Finalize();

		// Check that the count of body pairs and manifolds that we tracked outside of the cache (to avoid contention on an atomic) is correct
		JPH.Assert(oldWriteCache.GetNumBodyPairs() == expectedNumBodyPairs);
		JPH.Assert(oldWriteCache.GetNumManifolds() == expectedNumManifolds);
#endif

		// Buffers are now complete, make write buffer the read buffer
		_cacheWriteIdx ^= 1;

		// Get the old read cache / new write cache
		ref ManifoldCache oldReadCache = ref _cache[_cacheWriteIdx];

		// Call the contact point removal callbacks
		if (_contactListener != null)
			oldReadCache.ContactPointRemovedCallbacks(_contactListener);

		// We're done with the old read cache now
		oldReadCache.Clear();

		// Use the amount of contacts from the last iteration to determine the amount of buckets to use in the hash map for the next iteration
		oldReadCache.Prepare(expectedNumBodyPairs, expectedNumManifolds);
	}

	/// <summary>
	/// Check if 2 bodies were in contact during the last simulation step. Since contacts are only detected between active bodies, at least one of the bodies must be active.
	/// Uses the read collision cache to determine if 2 bodies are in contact.
	/// </summary>
	public unsafe bool WereBodiesInContact(in BodyID body1ID, in BodyID body2ID)
	{
		// The body pair needs to be in the cache and it needs to have a manifold (otherwise it's just a record indicating that there are no collisions)
		ref readonly ManifoldCache readCache = ref _cache[_cacheWriteIdx ^ 1];
		BodyPair key = new();
		if (body1ID < body2ID)
			key = new BodyPair(body1ID, body2ID);
		else
			key = new BodyPair(body2ID, body1ID);
		uint64 keyHash = key.GetHash();
		LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValue* kv = readCache.Find(key, keyHash);
		return kv != null && kv->GetValue().mFirstCachedManifold != LockFreeHashMap<SubShapeIDPair, CachedManifold>.cInvalidHandle;
	}

	/// <summary>
	/// Get the number of contact constraints that were found
	/// </summary>
	public uint32 GetNumConstraints()
	{
		uint32 numConstraints = (uint32)Volatile.Read(ref _numConstraintsAndNextConstraintOffset);
		return (_maxConstraints < numConstraints ? _maxConstraints : numConstraints);
	}

	/// <summary>
	/// Update constraint indices to constraint offsets
	/// </summary>
	public unsafe void ConstraintIdxToConstraintOffset(Span<uint32> constraintIdxBegin)
	{
		for (int i = 0; i < constraintIdxBegin.Length; ++i)
			constraintIdxBegin[i] = _constraintIdxToOffset[constraintIdxBegin[i]];
	}

	/// <summary>
	/// Sort contact constraints deterministically
	/// </summary>
	public unsafe void SortContacts(Span<uint32> constraintOffsetBegin) => QuickSort(constraintOffsetBegin, 0, constraintOffsetBegin.Length, new SortContacts_Less(_constraints));

	/// <summary>
	/// Get the affected bodies for a given constraint
	/// </summary>
	public unsafe void GetAffectedBodies(uint32 constraintOffset, out Body body1, out Body body2)
	{
		ref ContactConstraint constraint = ref sConstraintAt(_constraints, constraintOffset);
		ref Body bodies = ref GetBodiesBase();
		body1 = Unsafe.Add(ref bodies, (int)constraint.mBodyID1.GetIndex());
		body2 = Unsafe.Add(ref bodies, (int)constraint.mBodyID2.GetIndex());
	}

	/// <summary>
	/// Apply last frame's impulses as an initial guess for this frame's impulses
	/// </summary>
	// using DispatchFunc = void (*)(ContactConstraintBase &, MotionProperties *, MotionProperties *, float);
	// Port: the source's function pointer type, as a C# function pointer (a delegate is an indirect call through a thunk and a lambda)

	// Build dispatch table
	private static unsafe readonly delegate*<ref ContactConstraint, MotionProperties, MotionProperties, float, void>[] WarmStartVelocityConstraints_table = new delegate*<ref ContactConstraint, MotionProperties, MotionProperties, float, void>[] {
		null, // Static vs static doesn't exist
		null, // Static vs kinematic doesn't exist
		&sWarmStartConstraint<MotionTypeStatic, MotionTypeDynamic>,
		null, // Kinematic vs static doesn't exist
		null, // Kinematic vs kinematic doesn't exist
		&sWarmStartConstraint<MotionTypeKinematic, MotionTypeDynamic>,
		&sWarmStartConstraint<MotionTypeDynamic, MotionTypeStatic>,
		&sWarmStartConstraint<MotionTypeDynamic, MotionTypeKinematic>,
		&sWarmStartConstraint<MotionTypeDynamic, MotionTypeDynamic>
	};

	public unsafe void WarmStartVelocityConstraints<MotionPropertiesCallback>(ReadOnlySpan<uint32> constraintOffsetBegin, float warmStartImpulseRatio, ref MotionPropertiesCallback callback) where MotionPropertiesCallback : struct, IMotionPropertiesCallback
	{
		if (constraintOffsetBegin.Length <= 0)
			return;

		ref Body bodies = ref GetBodiesBase();
		// Port: the offsets are read through a reference: the loop is guarded by the length, as the source's pointer loop is unchecked.
		ref uint32 offsets = ref MemoryMarshal.GetReference(constraintOffsetBegin);
		ref ContactConstraint nextConstraint = ref sConstraintAt(_constraints, offsets);
		// Port: the dispatch table is read once, so the loop has no static base lookup or reload per constraint.
		var dispatchTable = WarmStartVelocityConstraints_table;
		uint prefetched = 0;
		for (int nextConstraintOffset = 1; !Unsafe.IsNullRef(ref nextConstraint); ++nextConstraintOffset)
		{
			ref ContactConstraint constraint = ref nextConstraint;
			if (nextConstraintOffset < constraintOffsetBegin.Length)
			{
				nextConstraint = ref sConstraintAt(_constraints, Unsafe.Add(ref offsets, nextConstraintOffset));
				prefetched += PrefetchL1(nextConstraint);
			}
			else
				nextConstraint = ref Unsafe.NullRef<ContactConstraint>();

			// Dispatch to the correct templated form
			Body body1 = Unsafe.Add(ref bodies, (int)constraint.mBodyID1.GetIndex());
			Body body2 = Unsafe.Add(ref bodies, (int)constraint.mBodyID2.GetIndex());
			MotionProperties motionProperties1 = body1.GetMotionPropertiesUnchecked();
			MotionProperties motionProperties2 = body2.GetMotionPropertiesUnchecked();
			dispatchTable[(int)body1.GetMotionType() * 3 + (int)body2.GetMotionType()](ref constraint, motionProperties1, motionProperties2, warmStartImpulseRatio);

			// Call callbacks
			if (body1.IsDynamic())
				callback.Invoke(motionProperties1);
			if (body2.IsDynamic())
				callback.Invoke(motionProperties2);
		}
		sKeepPrefetches = prefetched; // Port: keeps the prefetch loads, see PrefetchL1
	}

	// Specialize for the two body callback types

	/// <summary>
	/// Solve velocity constraints, when almost nothing changes this should only apply very small impulses
	/// since we're warm starting with the total impulse applied in the last frame above.
	///
	/// Friction wise we're using the Coulomb friction model which says that:
	///
	/// |F_T| &lt;= mu |F_N|
	///
	/// Where F_T is the tangential force, F_N is the normal force and mu is the friction coefficient
	///
	/// In impulse terms this becomes:
	///
	/// |lambda_T| &lt;= mu |lambda_N|
	///
	/// And the constraint that needs to be applied is exactly the same as a non penetration constraint
	/// except that we use a tangent instead of a normal. The tangent should point in the direction of the
	/// tangential velocity of the point:
	///
	/// J = [-T, -r1 x T, T, r2 x T]
	///
	/// Where T is the tangent.
	///
	/// See slide 42 and 43.
	///
	/// Restitution is implemented as a velocity bias (see slide 41):
	///
	/// b = e v_n^-
	///
	/// e = the restitution coefficient, v_n^- is the normal velocity prior to the collision
	///
	/// Restitution is only applied when v_n^- is large enough and the points are moving towards collision
	/// </summary>
	// using DispatchFunc = bool (*)(ContactConstraintBase &, MotionProperties *, MotionProperties *);
	// Port: the source's function pointer type, as a C# function pointer (a delegate is an indirect call through a thunk and a lambda)

	// Build dispatch table
	private static unsafe readonly delegate*<ref ContactConstraint, MotionProperties, MotionProperties, bool>[] SolveVelocityConstraints_table = new delegate*<ref ContactConstraint, MotionProperties, MotionProperties, bool>[] {
		null, // Static vs static doesn't exist
		null, // Static vs kinematic doesn't exist
		&sSolveVelocityConstraint<MotionTypeStatic, MotionTypeDynamic>,
		null, // Kinematic vs static doesn't exist
		null, // Kinematic vs kinematic doesn't exist
		&sSolveVelocityConstraint<MotionTypeKinematic, MotionTypeDynamic>,
		&sSolveVelocityConstraint<MotionTypeDynamic, MotionTypeStatic>,
		&sSolveVelocityConstraint<MotionTypeDynamic, MotionTypeKinematic>,
		&sSolveVelocityConstraint<MotionTypeDynamic, MotionTypeDynamic>
	};

	public unsafe bool SolveVelocityConstraints(ReadOnlySpan<uint32> constraintOffsetBegin)
	{
		if (constraintOffsetBegin.Length <= 0)
			return false;

		bool anyImpulseApplied = false;

		ref Body bodies = ref GetBodiesBase();
		// Port: the offsets are read through a reference: the loop is guarded by the length, as the source's pointer loop is unchecked.
		ref uint32 offsets = ref MemoryMarshal.GetReference(constraintOffsetBegin);
		ref ContactConstraint nextConstraint = ref sConstraintAt(_constraints, offsets);
		// Port: the dispatch table is read once, so the loop has no static base lookup or reload per constraint.
		var dispatchTable = SolveVelocityConstraints_table;
		uint prefetched = 0;
		for (int nextConstraintOffset = 1; !Unsafe.IsNullRef(ref nextConstraint); ++nextConstraintOffset)
		{
			ref ContactConstraint constraint = ref nextConstraint;
			if (nextConstraintOffset < constraintOffsetBegin.Length)
			{
				nextConstraint = ref sConstraintAt(_constraints, Unsafe.Add(ref offsets, nextConstraintOffset));
				prefetched += PrefetchL1(nextConstraint);
			}
			else
				nextConstraint = ref Unsafe.NullRef<ContactConstraint>();

			// Dispatch to the correct templated form
			Body body1 = Unsafe.Add(ref bodies, (int)constraint.mBodyID1.GetIndex());
			Body body2 = Unsafe.Add(ref bodies, (int)constraint.mBodyID2.GetIndex());
			anyImpulseApplied |= dispatchTable[(int)body1.GetMotionType() * 3 + (int)body2.GetMotionType()](ref constraint, body1.GetMotionPropertiesUnchecked(), body2.GetMotionPropertiesUnchecked());
		}
		sKeepPrefetches = prefetched; // Port: keeps the prefetch loads, see PrefetchL1

		return anyImpulseApplied;
	}

	/// <summary>
	/// Save back the lambdas to the contact cache for the next warm start
	/// </summary>
	// using DispatchFunc = void (*)(ContactConstraintBase &, ManifoldCache &);
	// Port: the source's function pointer type, as a C# function pointer (a delegate is an indirect call through a thunk and a lambda)

	// Build dispatch table
	private static unsafe readonly delegate*<ref ContactConstraint, ref ManifoldCache, void>[] StoreAppliedImpulses_table = new delegate*<ref ContactConstraint, ref ManifoldCache, void>[] {
		null, // Static vs static doesn't exist
		null, // Static vs kinematic doesn't exist
		&sStoreAppliedImpulses<MotionTypeStatic, MotionTypeDynamic>,
		null, // Kinematic vs static doesn't exist
		null, // Kinematic vs kinematic doesn't exist
		&sStoreAppliedImpulses<MotionTypeKinematic, MotionTypeDynamic>,
		&sStoreAppliedImpulses<MotionTypeDynamic, MotionTypeStatic>,
		&sStoreAppliedImpulses<MotionTypeDynamic, MotionTypeKinematic>,
		&sStoreAppliedImpulses<MotionTypeDynamic, MotionTypeDynamic>
	};

	public unsafe void StoreAppliedImpulses(ReadOnlySpan<uint32> constraintOffsetBegin)
	{
		if (constraintOffsetBegin.Length <= 0)
			return;

		// Copy back total applied impulse to cache for the next frame
		ref Body bodies = ref GetBodiesBase();
		// Port: the offsets are read through a reference: the loop is guarded by the length, as the source's pointer loop is unchecked.
		ref uint32 offsets = ref MemoryMarshal.GetReference(constraintOffsetBegin);
		ref ContactConstraint nextConstraint = ref sConstraintAt(_constraints, offsets);
		// Port: the dispatch table is read once, so the loop has no static base lookup or reload per constraint.
		var dispatchTable = StoreAppliedImpulses_table;
		// Port: the write cache is the same for every constraint, so it is looked up once.
		ref ManifoldCache cache = ref _cache[_writeCache];
		uint prefetched = 0;
		for (int nextConstraintOffset = 1; !Unsafe.IsNullRef(ref nextConstraint); ++nextConstraintOffset)
		{
			ref ContactConstraint constraint = ref nextConstraint;
			if (nextConstraintOffset < constraintOffsetBegin.Length)
			{
				nextConstraint = ref sConstraintAt(_constraints, Unsafe.Add(ref offsets, nextConstraintOffset));
				prefetched += PrefetchL1(nextConstraint);
			}
			else
				nextConstraint = ref Unsafe.NullRef<ContactConstraint>();

			// Dispatch to the correct templated form
			dispatchTable[(int)Unsafe.Add(ref bodies, (int)constraint.mBodyID1.GetIndex()).GetMotionType() * 3 + (int)Unsafe.Add(ref bodies, (int)constraint.mBodyID2.GetIndex()).GetMotionType()](ref constraint, ref cache);
		}
		sKeepPrefetches = prefetched; // Port: keeps the prefetch loads, see PrefetchL1
	}

	/// <summary>
	/// Solve position constraints.
	/// This is using the approach described in 'Modeling and Solving Constraints' by Erin Catto presented at GDC 2007.
	/// On slide 78 it is suggested to split up the Baumgarte stabilization for positional drift so that it does not
	/// actually add to the momentum. We combine an Euler velocity integrate + a position integrate and then discard the velocity
	/// change.
	///
	/// Constraint force:
	///
	/// lambda = -K^-1 b
	///
	/// Baumgarte stabilization:
	///
	/// b = beta / dt C
	///
	/// beta = baumgarte stabilization factor.
	/// dt = delta time.
	/// </summary>
	// using DispatchFunc = bool (*)(ContactConstraintBase &, Body &, Body &, const PhysicsSettings &, const ManifoldCache &);
	// Port: the source's function pointer type, as a C# function pointer (a delegate is an indirect call through a thunk and a lambda)

	// Build dispatch table
	private static unsafe readonly delegate*<ref ContactConstraint, Body, Body, in PhysicsSettings, in ManifoldCache, bool>[] SolvePositionConstraints_table = new delegate*<ref ContactConstraint, Body, Body, in PhysicsSettings, in ManifoldCache, bool>[] {
		null, // Static vs static doesn't exist
		null, // Static vs kinematic doesn't exist
		&sSolvePositionConstraint<MotionTypeStatic, MotionTypeDynamic>,
		null, // Kinematic vs static doesn't exist
		null, // Kinematic vs kinematic doesn't exist
		&sSolvePositionConstraint<MotionTypeKinematic, MotionTypeDynamic>,
		&sSolvePositionConstraint<MotionTypeDynamic, MotionTypeStatic>,
		&sSolvePositionConstraint<MotionTypeDynamic, MotionTypeKinematic>,
		&sSolvePositionConstraint<MotionTypeDynamic, MotionTypeDynamic>
	};

	public unsafe bool SolvePositionConstraints(ReadOnlySpan<uint32> constraintOffsetBegin)
	{
		if (constraintOffsetBegin.Length <= 0)
			return false;

		bool anyImpulseApplied = false;

		ref Body bodies = ref GetBodiesBase();
		// Port: the offsets are read through a reference: the loop is guarded by the length, as the source's pointer loop is unchecked.
		ref uint32 offsets = ref MemoryMarshal.GetReference(constraintOffsetBegin);
		ref ContactConstraint nextConstraint = ref sConstraintAt(_constraints, offsets);
		// Port: the dispatch table is read once, so the loop has no static base lookup or reload per constraint.
		var dispatchTable = SolvePositionConstraints_table;
		// Port: the write cache is the same for every constraint, so it is looked up once.
		ref ManifoldCache cache = ref _cache[_writeCache];
		uint prefetched = 0;
		for (int nextConstraintOffset = 1; !Unsafe.IsNullRef(ref nextConstraint); ++nextConstraintOffset)
		{
			ref ContactConstraint constraint = ref nextConstraint;
			if (nextConstraintOffset < constraintOffsetBegin.Length)
			{
				nextConstraint = ref sConstraintAt(_constraints, Unsafe.Add(ref offsets, nextConstraintOffset));
				prefetched += PrefetchL1(nextConstraint);
			}
			else
				nextConstraint = ref Unsafe.NullRef<ContactConstraint>();

			// Fetch bodies
			Body body1 = Unsafe.Add(ref bodies, (int)constraint.mBodyID1.GetIndex());
			Body body2 = Unsafe.Add(ref bodies, (int)constraint.mBodyID2.GetIndex());

			// Dispatch to the correct templated form
			anyImpulseApplied |= dispatchTable[(int)body1.GetMotionType() * 3 + (int)body2.GetMotionType()](ref constraint, body1, body2, _physicsSettings, cache);
		}
		sKeepPrefetches = prefetched; // Port: keeps the prefetch loads, see PrefetchL1

		return anyImpulseApplied;
	}

	/// <summary>
	/// Recycle the constraint buffer. Should be called between collision simulation steps.
	/// </summary>
	public unsafe void RecycleConstraintBuffer()
	{
		// Reset constraint array
		Volatile.Write(ref _numConstraintsAndNextConstraintOffset, 0);

		// Store read / write cache
		_readCache = _cacheWriteIdx ^ 1;
		_writeCache = _cacheWriteIdx;
	}

	/// <summary>
	/// Terminate the constraint buffer. Should be called after simulation ends.
	/// </summary>
	public unsafe void FinishConstraintBuffer()
	{
		// Free constraints buffer
		_updateContext.mTempAllocator.Free(_constraintIdxToOffset, _maxConstraints * sizeof(uint32));
		_constraintIdxToOffset = null;
		_updateContext.mTempAllocator.Free(_constraints, _maxConstraints * cMaxConstraintSize);
		_constraints = null;
		Volatile.Write(ref _numConstraintsAndNextConstraintOffset, 0);

		// Reset update context
		_updateContext = null;
		_readCache = -1;
		_writeCache = -1;
	}

	/// <summary>
	/// Called by continuous collision detection to notify the contact listener that a contact was added
	/// @param ioContactAllocator The allocator that reserves memory for the contacts
	/// @param inBody1 The first body that is colliding
	/// @param inBody2 The second body that is colliding
	/// @param inManifold The manifold that describes the collision
	/// @param outSettings The calculated contact settings (may be overridden by the contact listener)
	/// </summary>
	// Perf: locals are not zeroed on entry; the manifold temp is written by the swap before it is read, and every other local is written before it is read
	[System.Runtime.CompilerServices.SkipLocalsInit]
	public unsafe void OnCCDContactAdded(ContactAllocator contactAllocator, Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings settings)
	{
		JPH.Assert(inManifold.mWorldSpaceNormal.IsNormalized());

		// Calculate contact settings
		settings.mCombinedFriction = _combineFriction(inBody1, inManifold.mSubShapeID1, inBody2, inManifold.mSubShapeID2);
		settings.mCombinedRestitution = _combineRestitution(inBody1, inManifold.mSubShapeID1, inBody2, inManifold.mSubShapeID2);
		settings.mIsSensor = false; // For now, no sensors are supported during CCD

		// The remainder of this function only deals with calling contact callbacks, if there's no contact callback we also don't need to do this work
		if (_contactListener != null)
		{
			// Swap bodies so that body 1 id < body 2 id
			ref readonly ContactManifold manifold = ref inManifold;
			Body body1, body2;
			// Perf: as in AddContactConstraint, the C++ `ContactManifold temp;` is uninitialised and written by the swap before it is read
			ContactManifold temp;
			System.Runtime.CompilerServices.Unsafe.SkipInit(out temp);
			if (inBody2.GetID() < inBody1.GetID())
			{
				body1 = inBody2;
				body2 = inBody1;
				inManifold.SwapShapes(out temp);
				manifold = ref temp;
			}
			else
			{
				body1 = inBody1;
				body2 = inBody2;
				manifold = ref inManifold;
			}

			// Calculate hash
			SubShapeIDPair key = new(body1.GetID(), manifold.mSubShapeID1, body2.GetID(), manifold.mSubShapeID2);
			uint64 keyHash = key.GetHash();

			// Check if we already created this contact this physics update
			bool newManifoldCreated = _cache[_writeCache].FindOrCreate(contactAllocator, key, keyHash, 0, out LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue* newManifoldKv);
			if (newManifoldCreated)
			{
				// This contact is new for this physics update, check if previous update we already had this contact.
				LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue* oldManifoldKv = _cache[_readCache].Find(key, keyHash);
				if (oldManifoldKv == null)
				{
					// New contact
					_contactListener.OnContactAdded(body1, body2, manifold, ref settings);
				}
				else
				{
					// Existing contact
					_contactListener.OnContactPersisted(body1, body2, manifold, ref settings);

					// Mark contact as persisted so that we won't fire OnContactRemoved callbacks
					PortAtomic.Or(ref oldManifoldKv->GetValue().mFlags, (uint16)CachedManifold.EFlags.ContactPersisted);
				}

				// Check if the cache is full
				if (newManifoldKv != null)
				{
					// We don't store any contact points in this manifold as it is not for caching impulses, we only need to know that the contact was created
					ref CachedManifold newManifold = ref newManifoldKv->GetValue();
					newManifold.mContactNormal = new Float3(0, 0, 0);
					PortAtomic.Or(ref newManifold.mFlags, (uint16)CachedManifold.EFlags.CCDContact);
				}
			}
			else
			{
				// Already found this contact this physics update.
				// Note that we can trigger OnContactPersisted multiple times per physics update, but otherwise we have no way of obtaining the settings
				_contactListener.OnContactPersisted(body1, body2, manifold, ref settings);
			}

			// If we swapped body1 and body2 we need to swap the mass scales back
			if (Unsafe.AreSame(in manifold, in temp))
			{
				(settings.mInvMassScale1, settings.mInvMassScale2) = (settings.mInvMassScale2, settings.mInvMassScale1);
				(settings.mInvInertiaScale1, settings.mInvInertiaScale2) = (settings.mInvInertiaScale2, settings.mInvInertiaScale1);
				// Note we do not need to negate the relative surface velocity as it is not applied by the CCD collision constraint
			}
		}

		JPH.Assert(settings.mIsSensor || !(inBody1.IsSensor() || inBody2.IsSensor()), "Sensors cannot be converted into regular bodies by a contact callback!");
	}

#if JPH_DEBUG_RENDERER
	// Drawing properties
	public static bool sDrawContactPoint = false;
	public static bool sDrawSupportingFaces = false;
	public static bool sDrawContactPointReduction = false;
	public static bool sDrawContactManifolds = false;
#endif // JPH_DEBUG_RENDERER

	//#define JPH_MANIFOLD_CACHE_DEBUG

	/// <summary>
	/// Saving state for replay
	/// </summary>
	public void SaveState(StateRecorder stream, StateRecorderFilter? filter) => _cache[_cacheWriteIdx ^ 1].SaveState(stream, filter);

	/// <summary>
	/// Restoring state for replay. Returns false when failed.
	/// </summary>
	public bool RestoreState(StateRecorder stream, StateRecorderFilter? filter)
	{
		bool success = _cache[_cacheWriteIdx].RestoreState(_cache[_cacheWriteIdx ^ 1], stream, filter);

		// If this is the last part, the cache is finalized
		if (stream.IsLastPart())
		{
			_cacheWriteIdx ^= 1;
			_cache[_cacheWriteIdx].Clear();
		}

		return success;
	}

	////////////////////////////////////////////////////////////////////////////////////////////////////////
	// ContactConstraintManager::CachedContactPoint
	////////////////////////////////////////////////////////////////////////////////////////////////////////

	/// <summary>
	/// Local space contact point, used for caching impulses
	/// </summary>
	private struct CachedContactPoint
	{
		/// <summary>
		/// Saving / restoring state for replay
		/// </summary>
		public readonly void SaveState(StateRecorder stream)
		{
			stream.Write(mPosition1);
			stream.Write(mPosition2);
			stream.Write(mNonPenetrationLambda);
		}

		public void RestoreState(StateRecorder stream)
		{
			stream.Read(ref mPosition1);
			stream.Read(ref mPosition2);
			stream.Read(ref mNonPenetrationLambda);
		}

		/// <summary>
		/// Local space positions on body 1 and 2.
		/// Note: these values are read through sLoadFloat3Unsafe.
		/// </summary>
		public Float3 mPosition1;
		public Float3 mPosition2;

		/// <summary>
		/// Total applied impulse during the last update that it was used
		/// </summary>
		public float mNonPenetrationLambda;
	}

	// static_assert(sizeof(CachedContactPoint) == 28, "Unexpected size");
	// static_assert(alignof(CachedContactPoint) == 4, "Assuming 4 byte aligned");

	////////////////////////////////////////////////////////////////////////////////////////////////////////
	// ContactConstraintManager::CachedManifold
	////////////////////////////////////////////////////////////////////////////////////////////////////////

	/// <summary>
	/// A single cached manifold
	/// </summary>
	private struct CachedManifold
	{
		/// <summary>
		/// Calculate size in bytes needed beyond the size of the class to store inNumContactPoints
		/// </summary>
		public static int sGetRequiredExtraSize(int numContactPoints) => (0 < numContactPoints - 1 ? numContactPoints - 1 : 0) * Unsafe.SizeOf<CachedContactPoint>();

		/// <summary>
		/// Calculate total class size needed for storing inNumContactPoints
		/// </summary>
		public static int sGetRequiredTotalSize(int numContactPoints) => Unsafe.SizeOf<CachedManifold>() + sGetRequiredExtraSize(numContactPoints);

		/// <summary>
		/// Saving / restoring state for replay
		/// </summary>
		public readonly void SaveState(StateRecorder stream)
		{
			stream.Write(mContactNormal);
			stream.Write(mFrictionLambda);
			stream.Write(mAngularFrictionLambda);
		}

		public void RestoreState(StateRecorder stream)
		{
			stream.Read(ref mContactNormal);
			stream.Read(ref mFrictionLambda);
			stream.Read(ref mAngularFrictionLambda);
		}

		/// <summary>
		/// Handle to next cached contact points in ManifoldCache::mCachedManifolds for the same body pair
		/// </summary>
		public uint32 mNextWithSameBodyPair;

		/// <summary>
		/// Contact normal in the space of 2.
		/// Note: this value is read through sLoadFloat3Unsafe.
		/// </summary>
		public Float3 mContactNormal;

		/// <summary>
		/// Total applied impulse during the last update that it was used
		/// </summary>
		public Vector_2 mFrictionLambda;
		public float mAngularFrictionLambda;

		/// <summary>
		/// Flags for this cached manifold
		/// </summary>
		public enum EFlags : uint16
		{
			/// <summary>
			/// If this cache entry was reused in the next simulation update
			/// </summary>
			ContactPersisted	= 1,

			/// <summary>
			/// This is a cached manifold reported by continuous collision detection and was only used to create a contact callback
			/// </summary>
			CCDContact			= 2
		}

		/// <summary>
		/// @see EFlags
		/// </summary>
		public uint16 mFlags;

		/// <summary>
		/// Number of contact points in the array below
		/// </summary>
		public uint16 mNumContactPoints;

		/// <summary>
		/// Contact points that this manifold consists of
		/// </summary>
		// Port: CachedContactPoint mContactPoints[1], with the points beyond the first stored after the struct in the extra bytes
		// of its allocation (sGetRequiredExtraSize). The indexer is unchecked, as indexing the source's array is: an inline array
		// would bounds-check every index beyond the first, and one sized for MaxContactPoints would make every allocation 84
		// bytes larger than the source's and fill the manifold cache earlier.
		public struct mContactPoints_Array
		{
			private CachedContactPoint _element0;

			public readonly ref CachedContactPoint this[int index] => ref Unsafe.Add(ref Unsafe.AsRef(in _element0), index);
		}
		public mContactPoints_Array mContactPoints;

		public CachedManifold()
		{
			mFlags = 0;
		}
	}

	// static_assert(sizeof(CachedManifold) == 60, "This structure is expect to not contain any waste due to alignment"); (ContactConstraintManagerLayoutTests)
	// static_assert(alignof(CachedManifold) == 4, "Assuming 4 byte aligned");

	/// <summary>
	/// Define a map that maps SubShapeIDPair -> manifold
	/// </summary>
	// using ManifoldMap = LockFreeHashMap<SubShapeIDPair, CachedManifold>;
	// using MKeyValue = ManifoldMap::KeyValue;
	// using MKVAndCreated = std::pair<MKeyValue *, bool>;

	////////////////////////////////////////////////////////////////////////////////////////////////////////
	// ContactConstraintManager::CachedBodyPair
	////////////////////////////////////////////////////////////////////////////////////////////////////////

	/// <summary>
	/// Start of list of contact points for a particular pair of bodies
	/// </summary>
	private struct CachedBodyPair
	{
		/// <summary>
		/// Saving / restoring state for replay
		/// </summary>
		public readonly void SaveState(StateRecorder stream)
		{
			stream.Write(mDeltaPosition);
			stream.Write(mDeltaRotation);
		}

		public void RestoreState(StateRecorder stream)
		{
			stream.Read(ref mDeltaPosition);
			stream.Read(ref mDeltaRotation);
		}

		/// <summary>
		/// Local space position difference from Body A to Body B.
		/// Note: this value is read through sLoadFloat3Unsafe
		/// </summary>
		public Float3 mDeltaPosition;

		/// <summary>
		/// Local space rotation difference from Body A to Body B, fourth component of quaternion is not stored but is guaranteed >= 0.
		/// Note: this value is read through sLoadFloat3Unsafe
		/// </summary>
		public Float3 mDeltaRotation;

		/// <summary>
		/// Handle to first manifold in ManifoldCache::mCachedManifolds
		/// </summary>
		public uint32 mFirstCachedManifold;
	}

	// static_assert(sizeof(CachedBodyPair) == 28, "Unexpected size");
	// static_assert(alignof(CachedBodyPair) == 4, "Assuming 4 byte aligned");

	/// <summary>
	/// Define a map that maps BodyPair -> CachedBodyPair
	/// </summary>
	// using BodyPairMap = LockFreeHashMap<BodyPair, CachedBodyPair>;
	// using BPKeyValue = BodyPairMap::KeyValue;

	////////////////////////////////////////////////////////////////////////////////////////////////////////
	// ContactConstraintManager::ManifoldCache
	////////////////////////////////////////////////////////////////////////////////////////////////////////

	/// <summary>
	/// Holds all caches that are needed to quickly find cached body pairs / manifolds
	/// </summary>
	private struct ManifoldCache
	{
		/// <summary>
		/// Initialize the cache
		/// </summary>
		public readonly void Init(uint maxBodyPairs, uint maxContactConstraints, uint cachedManifoldsSize)
		{
			JPH.Assert(maxContactConstraints <= cMaxContactConstraintsLimit); // Should have been enforced by caller

			uint max_body_pairs = (cMaxBodyPairsLimit < maxBodyPairs ? cMaxBodyPairsLimit : maxBodyPairs);
			JPH.Assert(max_body_pairs == maxBodyPairs, "Cannot support this many body pairs!");
			max_body_pairs = (max_body_pairs < 4u ? 4u : max_body_pairs); // Because our hash map requires at least 4 buckets, we need to have a minimum number of body pairs

			_allocator.Init((uint)((uint64)(~(uint)0) < (uint64)max_body_pairs * (uint64)Unsafe.SizeOf<LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValue>() + cachedManifoldsSize ? (uint64)(~(uint)0) : (uint64)max_body_pairs * (uint64)Unsafe.SizeOf<LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValue>() + cachedManifoldsSize));

			_cachedManifolds.Init(GetNextPowerOf2(maxContactConstraints));
			_cachedBodyPairs.Init(GetNextPowerOf2(max_body_pairs));
		}

		/// <summary>
		/// Reset all entries from the cache
		/// </summary>
		public void Clear()
		{
			_cachedManifolds.Clear();
			_cachedBodyPairs.Clear();
			_allocator.Clear();

#if JPH_ENABLE_ASSERTS
			// Mark as incomplete
			_isFinalized = false;
#endif
		}

		/// <summary>
		/// Prepare cache before creating new contacts.
		/// inExpectedNumBodyPairs / inExpectedNumManifolds are the amount of body pairs / manifolds found in the previous step and is used to determine the amount of buckets the contact cache hash map will use.
		/// </summary>
		public readonly void Prepare(uint expectedNumBodyPairs, uint expectedNumManifolds)
		{
			// Minimum amount of buckets to use in the hash map
			uint32 minBuckets = 1024;

			// Use the next higher power of 2 of amount of objects in the cache from last frame to determine the amount of buckets in this frame
			_cachedManifolds.SetNumBuckets((_cachedManifolds.GetMaxBuckets() < (minBuckets < GetNextPowerOf2(expectedNumManifolds) ? GetNextPowerOf2(expectedNumManifolds) : minBuckets) ? _cachedManifolds.GetMaxBuckets() : (minBuckets < GetNextPowerOf2(expectedNumManifolds) ? GetNextPowerOf2(expectedNumManifolds) : minBuckets)));
			_cachedBodyPairs.SetNumBuckets((_cachedBodyPairs.GetMaxBuckets() < (minBuckets < GetNextPowerOf2(expectedNumBodyPairs) ? GetNextPowerOf2(expectedNumBodyPairs) : minBuckets) ? _cachedBodyPairs.GetMaxBuckets() : (minBuckets < GetNextPowerOf2(expectedNumBodyPairs) ? GetNextPowerOf2(expectedNumBodyPairs) : minBuckets)));
		}

		/// <summary>
		/// Get a new allocator context for storing contacts. Note that you should call this once and then add multiple contacts using the context.
		/// </summary>
		public readonly ContactAllocator GetContactAllocator() => new ContactAllocator(_allocator, cAllocatorBlockSize);

		/// <summary>
		/// Find / create cached entry for SubShapeIDPair -> CachedManifold
		/// </summary>
		public readonly unsafe LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue* Find(in SubShapeIDPair key, uint64 keyHash)
		{
#if JPH_ENABLE_ASSERTS
			JPH.Assert(_isFinalized);
#endif
			return _cachedManifolds.Find(key, keyHash);
		}

		public readonly unsafe LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue* Create(ContactAllocator contactAllocator, in SubShapeIDPair key, uint64 keyHash, int numContactPoints)
		{
#if JPH_ENABLE_ASSERTS
			JPH.Assert(!_isFinalized);
#endif
			// Perf: the value is constructed here, where its type is known; the generic overload's new Value() is a call to
			// Activator.CreateInstance<CachedManifold> and a copy, because CachedManifold has a parameterless constructor
			LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue* kv = _cachedManifolds.Create(contactAllocator, key, keyHash, CachedManifold.sGetRequiredExtraSize(numContactPoints), new CachedManifold());
			if (kv == null)
			{
				contactAllocator.mErrors |= EPhysicsUpdateError.ManifoldCacheFull;
				return null;
			}
			kv->GetValue().mNumContactPoints = (uint16)numContactPoints;
			++contactAllocator.mNumManifolds;
			return kv;
		}

		// The std::pair<MKeyValue *, bool> result is returned as the bool, the MKeyValue pointer is the out parameter outKeyValue
		public unsafe bool FindOrCreate(ContactAllocator contactAllocator, in SubShapeIDPair key, uint64 keyHash, int numContactPoints, out LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue* keyValue)
		{
			LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue* kv = _cachedManifolds.Find(key, keyHash);
			if (kv != null)
			{
				keyValue = kv;
				return false;
			}

			keyValue = Create(contactAllocator, key, keyHash, numContactPoints);
			return true;
		}

		public readonly unsafe uint32 ToHandle(LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue* keyValue)
		{
#if JPH_ENABLE_ASSERTS
			JPH.Assert(!_isFinalized);
#endif
			return _cachedManifolds.ToHandle(keyValue);
		}

		public readonly unsafe LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue* FromHandle(uint32 handle) => _cachedManifolds.FromHandle(handle);

		// Required by C#: the const and non-const overloads are one method, declared above
		// MKeyValue *				FromHandle(uint32 inHandle);

		/// <summary>
		/// Find / create entry for BodyPair -> CachedBodyPair
		/// </summary>
		public readonly unsafe LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValue* Find(in BodyPair key, uint64 keyHash)
		{
#if JPH_ENABLE_ASSERTS
			JPH.Assert(_isFinalized);
#endif
			return _cachedBodyPairs.Find(key, keyHash);
		}

		public readonly unsafe LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValue* Create(ContactAllocator contactAllocator, in BodyPair key, uint64 keyHash)
		{
#if JPH_ENABLE_ASSERTS
			JPH.Assert(!_isFinalized);
#endif
			LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValue* kv = _cachedBodyPairs.Create(contactAllocator, key, keyHash, 0);
			if (kv == null)
			{
				contactAllocator.mErrors |= EPhysicsUpdateError.BodyPairCacheFull;
				return null;
			}
			++contactAllocator.mNumBodyPairs;
			return kv;
		}

		public readonly void GetAllBodyPairsSorted(ref List<LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValuePtr> all)
		{
#if JPH_ENABLE_ASSERTS
			JPH.Assert(_isFinalized);
#endif
			_cachedBodyPairs.GetAllKeyValues(all);

			// Sort by key
			QuickSort(CollectionsMarshal.AsSpan(all), 0, all.Count, (LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValuePtr lhs, LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValuePtr rhs) => lhs.GetKey() < rhs.GetKey());
		}

		public readonly unsafe void GetAllManifoldsSorted(in CachedBodyPair bodyPair, ref List<LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr> all)
		{
#if JPH_ENABLE_ASSERTS
			JPH.Assert(_isFinalized);
#endif

			// Iterate through the attached manifolds
			for (uint32 handle = bodyPair.mFirstCachedManifold; handle != LockFreeHashMap<SubShapeIDPair, CachedManifold>.cInvalidHandle; handle = FromHandle(handle)->GetValue().mNextWithSameBodyPair)
			{
				LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue* kv = _cachedManifolds.FromHandle(handle);
				all.Add(kv);
			}

			// Sort by key
			QuickSort(CollectionsMarshal.AsSpan(all), 0, all.Count, (LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr lhs, LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr rhs) => lhs.GetKey() < rhs.GetKey());
		}

		public readonly void GetAllCCDManifoldsSorted(ref List<LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr> all)
		{
			_cachedManifolds.GetAllKeyValues(all);

			for (int i = (int)all.Count - 1; i >= 0; --i)
				if ((Volatile.Read(ref all[i].GetValue().mFlags) & (uint16)CachedManifold.EFlags.CCDContact) == 0)
				{
					all[i] = all[^1];
					all.RemoveAt(all.Count - 1);
				}

			// Sort by key
			QuickSort(CollectionsMarshal.AsSpan(all), 0, all.Count, (LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr lhs, LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr rhs) => lhs.GetKey() < rhs.GetKey());
		}

		public readonly unsafe void ContactPointRemovedCallbacks(ContactListener listener)
		{
			foreach (ref LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue kv in _cachedManifolds)
				if ((Volatile.Read(ref kv.GetValue().mFlags) & (uint16)CachedManifold.EFlags.ContactPersisted) == 0)
					listener.OnContactRemoved(kv.GetKey());
		}

#if JPH_ENABLE_ASSERTS
		/// <summary>
		/// Get the amount of manifolds in the cache
		/// </summary>
		public readonly uint GetNumManifolds() => _cachedManifolds.GetNumKeyValues();

		/// <summary>
		/// Get the amount of body pairs in the cache
		/// </summary>
		public readonly uint GetNumBodyPairs() => _cachedBodyPairs.GetNumKeyValues();

		/// <summary>
		/// Before a cache is finalized you can only do Create(), after only Find() or Clear()
		/// </summary>
		public void Finalize() => _isFinalized = true;
#endif

		/// <summary>
		/// Saving / restoring state for replay
		/// </summary>
		public readonly unsafe void SaveState(StateRecorder stream, StateRecorderFilter? filter)
		{
#if JPH_ENABLE_ASSERTS
			JPH.Assert(_isFinalized);
#endif

			// Get contents of cache
			List<LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValuePtr> allBp = new();
			GetAllBodyPairsSorted(ref allBp);

			// Determine which ones to save
			List<LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValuePtr> selectedBp;
			if (filter == null)
				selectedBp = allBp;
			else
			{
				selectedBp = new List<LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValuePtr>();
				selectedBp.EnsureCapacity(allBp.Count);
				foreach (LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValuePtr bpKv in allBp)
					if (filter.ShouldSaveContact(bpKv.GetKey().mBodyA, bpKv.GetKey().mBodyB))
						selectedBp.Add(bpKv);
			}

			// Write body pairs
			uint32 numBodyPairs = (uint32)selectedBp.Count;
			stream.Write(numBodyPairs);
			foreach (LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValuePtr bpKv in selectedBp)
			{
				// Write body pair key
				stream.Write(bpKv.GetKey());

				// Write body pair
				ref CachedBodyPair bp = ref bpKv.GetValue();
				bp.SaveState(stream);

				// Get attached manifolds
				List<LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr> allM = new();
				GetAllManifoldsSorted(bp, ref allM);

				// Write num manifolds
				uint32 numManifolds = (uint32)allM.Count;
				stream.Write(numManifolds);

				// Write all manifolds
				foreach (LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr mKv in allM)
				{
					// Write key
					stream.Write(mKv.GetKey());
					ref CachedManifold cm = ref mKv.GetValue();
					JPH.Assert((Volatile.Read(ref cm.mFlags) & (uint16)CachedManifold.EFlags.CCDContact) == 0);

					// Write amount of contacts
					stream.Write(cm.mNumContactPoints);

					// Write manifold
					cm.SaveState(stream);

					// Write contact points
					for (uint32 i = 0; i < cm.mNumContactPoints; ++i)
						cm.mContactPoints[(int)i].SaveState(stream);
				}
			}

			// Get CCD manifolds
			List<LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr> allM2 = new();
			GetAllCCDManifoldsSorted(ref allM2);

			// Determine which ones to save
			List<LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr> selectedM;
			if (filter == null)
				selectedM = allM2;
			else
			{
				selectedM = new List<LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr>();
				selectedM.EnsureCapacity(allM2.Count);
				foreach (LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr mKv in allM2)
					if (filter.ShouldSaveContact(mKv.GetKey().GetBody1ID(), mKv.GetKey().GetBody2ID()))
						selectedM.Add(mKv);
			}

			// Write all CCD manifold keys
			uint32 numManifolds2 = (uint32)selectedM.Count;
			stream.Write(numManifolds2);
			foreach (LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr mKv in selectedM)
				stream.Write(mKv.GetKey());
		}

		public unsafe bool RestoreState(in ManifoldCache readCache, StateRecorder stream, StateRecorderFilter? filter)
		{
#if JPH_ENABLE_ASSERTS
			JPH.Assert(!_isFinalized);
#endif

			bool success = true;

			// Create a contact allocator for restoring the contact cache
			ContactAllocator contactAllocator = GetContactAllocator();

			// When validating, get all existing body pairs
			List<LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValuePtr> allBp = new();
			if (stream.IsValidating())
				readCache.GetAllBodyPairsSorted(ref allBp);

			// Read amount of body pairs
			uint32 numBodyPairs = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
			if (stream.IsValidating())
				numBodyPairs = (uint32)allBp.Count;
			stream.Read(ref numBodyPairs);

			// Read entire cache
			for (uint32 i = 0; i < numBodyPairs; ++i)
			{
				// Read key
				BodyPair bodyPairKey = new();
				if (stream.IsValidating() && i < allBp.Count)
					bodyPairKey = allBp[(int)i].GetKey();
				stream.Read(ref bodyPairKey);

				// Check if we want to restore this contact
				if (filter == null || filter.ShouldRestoreContact(bodyPairKey.mBodyA, bodyPairKey.mBodyB))
				{
					// Create new entry for this body pair
					uint64 bodyPairHash = bodyPairKey.GetHash();
					LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValue* bpKv = Create(contactAllocator, bodyPairKey, bodyPairHash);
					if (bpKv == null)
					{
						// Out of cache space
						success = false;
						break;
					}
					ref CachedBodyPair bp = ref bpKv->GetValue();

					// Read body pair
					if (stream.IsValidating() && i < allBp.Count)
					{
						bp = allBp[(int)i].GetValue();
					}
					bp.RestoreState(stream);

					// When validating, get all existing manifolds
					List<LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr> allM = new();
					if (stream.IsValidating() && i < allBp.Count)
						readCache.GetAllManifoldsSorted(allBp[(int)i].GetValue(), ref allM);

					// Read amount of manifolds
					uint32 numManifolds = 0;
					if (stream.IsValidating())
						numManifolds = (uint32)allM.Count;
					stream.Read(ref numManifolds);

					uint32 handle = LockFreeHashMap<SubShapeIDPair, CachedManifold>.cInvalidHandle;
					for (uint32 j = 0; j < numManifolds; ++j)
					{
						// Read key
						SubShapeIDPair subShapeKey = new();
						if (stream.IsValidating() && j < allM.Count)
							subShapeKey = allM[(int)j].GetKey();
						stream.Read(ref subShapeKey);
						uint64 subShapeKeyHash = subShapeKey.GetHash();

						// Read amount of contact points
						uint16 numContactPoints = 0;
						if (stream.IsValidating() && j < allM.Count)
							numContactPoints = allM[(int)j].GetValue().mNumContactPoints;
						stream.Read(ref numContactPoints);

						// Read manifold
						LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue* mKv = Create(contactAllocator, subShapeKey, subShapeKeyHash, numContactPoints);
						if (mKv == null)
						{
							// Out of cache space
							success = false;
							break;
						}
						ref CachedManifold cm = ref mKv->GetValue();
						if (stream.IsValidating() && j < allM.Count)
						{
							Buffer.MemoryCopy(Unsafe.AsPointer(ref allM[(int)j].GetValue()), Unsafe.AsPointer(ref cm), CachedManifold.sGetRequiredTotalSize(numContactPoints), CachedManifold.sGetRequiredTotalSize(numContactPoints));
							cm.mNumContactPoints = (uint16)numContactPoints; // Restore num contact points
						}
						cm.RestoreState(stream);
						cm.mNextWithSameBodyPair = handle;
						handle = ToHandle(mKv);

						// Read contact points
						for (uint32 k = 0; k < numContactPoints; ++k)
							cm.mContactPoints[(int)k].RestoreState(stream);
					}
					bp.mFirstCachedManifold = handle;
				}
				else
				{
					// Skip the contact
					CachedBodyPair bp = new();
					bp.RestoreState(stream);
					uint32 numManifolds = 0;
					stream.Read(ref numManifolds);
					for (uint32 j = 0; j < numManifolds; ++j)
					{
						SubShapeIDPair subShapeKey = new();
						stream.Read(ref subShapeKey);
						uint16 numContactPoints = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
						stream.Read(ref numContactPoints);
						CachedManifold cm = new();
						cm.RestoreState(stream);
						for (uint32 k = 0; k < numContactPoints; ++k)
							cm.mContactPoints[0].RestoreState(stream);
					}
				}
			}

			// When validating, get all existing CCD manifolds
			List<LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr> allM2 = new();
			if (stream.IsValidating())
				readCache.GetAllCCDManifoldsSorted(ref allM2);

			// Read amount of CCD manifolds
			uint32 numManifolds2 = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
			if (stream.IsValidating())
				numManifolds2 = (uint32)allM2.Count;
			stream.Read(ref numManifolds2);

			for (uint32 j = 0; j < numManifolds2; ++j)
			{
				// Read key
				SubShapeIDPair subShapeKey = new();
				if (stream.IsValidating() && j < allM2.Count)
					subShapeKey = allM2[(int)j].GetKey();
				stream.Read(ref subShapeKey);

				// Check if we want to restore this contact
				if (filter == null || filter.ShouldRestoreContact(subShapeKey.GetBody1ID(), subShapeKey.GetBody2ID()))
				{
					// Create CCD manifold
					uint64 subShapeKeyHash = subShapeKey.GetHash();
					LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue* mKv = Create(contactAllocator, subShapeKey, subShapeKeyHash, 0);
					if (mKv == null)
					{
						// Out of cache space
						success = false;
						break;
					}
					ref CachedManifold cm = ref mKv->GetValue();
					PortAtomic.Or(ref cm.mFlags, (uint16)CachedManifold.EFlags.CCDContact);
				}
			}

#if JPH_ENABLE_ASSERTS
			// We don't finalize until the last part is restored
			if (stream.IsLastPart())
				_isFinalized = true;
#endif

			return success;
		}

		/// <summary>
		/// Block size used when allocating new blocks in the contact cache
		/// </summary>
		private const uint32 cAllocatorBlockSize = 4096;

		/// <summary>
		/// Allocator used by both mCachedManifolds and mCachedBodyPairs, this makes it more likely that a body pair and its manifolds are close in memory
		/// </summary>
		private readonly LFHMAllocator _allocator;

		/// <summary>
		/// Simple hash map for SubShapeIDPair -> CachedManifold
		/// </summary>
		private readonly LockFreeHashMap<SubShapeIDPair, CachedManifold> _cachedManifolds;

		/// <summary>
		/// Simple hash map for BodyPair -> CachedBodyPair
		/// </summary>
		private readonly LockFreeHashMap<BodyPair, CachedBodyPair> _cachedBodyPairs;

#if JPH_ENABLE_ASSERTS
		/// <summary>
		/// Marks if this buffer is complete
		/// </summary>
		private bool _isFinalized;
#endif

		public ManifoldCache()
		{
			_allocator = new LFHMAllocator();
			_cachedManifolds = new LockFreeHashMap<SubShapeIDPair, CachedManifold>(_allocator);
			_cachedBodyPairs = new LockFreeHashMap<BodyPair, CachedBodyPair>(_allocator);
#if JPH_ENABLE_ASSERTS
			_isFinalized = false;
#endif
		}
	}

	/// <summary>
	/// We have one cache to read from and one to write to
	/// </summary>
	private readonly ManifoldCache[] _cache = [new ManifoldCache(), new ManifoldCache()];

	/// <summary>
	/// Which cache we're currently writing to
	/// </summary>
	private int _cacheWriteIdx = 0;

	/// <summary>
	/// The cache we're currently reading from (fixed at the start of the step so that it remains even after we swap mCacheWriteIdx in FinalizeContactCacheAndCallContactPointRemovedCallbacks, valid only during stepping)
	/// </summary>
	// Index into mCache instead of a pointer to the element, -1 is nullptr
	private int _readCache = -1;

	/// <summary>
	/// The cache we're currently writing to (fixed at the start of the step so that it remains even after we swap mCacheWriteIdx in FinalizeContactCacheAndCallContactPointRemovedCallbacks, valid only during stepping)
	/// </summary>
	// Index into mCache instead of a pointer to the element, -1 is nullptr
	private int _writeCache = -1;

	////////////////////////////////////////////////////////////////////////////////////////////////////////
	// ContactConstraintManager::WorldContactPoint
	////////////////////////////////////////////////////////////////////////////////////////////////////////

	/// <summary>
	/// World space contact point, used for solving penetrations
	/// </summary>
	private struct WorldContactPoint
	{
		// using ConstraintPart = ContactConstraintPart<Type1, Type2>;

		/// <summary>
		/// Calculate constraint properties for the non penetration constraint
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void CalculateNonPenetrationConstraintProperties(float deltaTime, Vec3Arg gravity, Body body1, Body body2, float invM1, float invM2, Mat44Arg invI1, Mat44Arg invI2, Vec3Arg r1, Vec3Arg r2, float penetration, Vec3Arg worldSpaceNormal, in ContactSettings settings, float minVelocityForRestitution, EMotionType Type1, EMotionType Type2)
		{
			MotionProperties mp1 = body1.GetMotionPropertiesUnchecked();
			MotionProperties mp2 = body2.GetMotionPropertiesUnchecked();

			// Calculate velocity of collision points
			Vec3 relativeVelocity;
			if (Type1 != EMotionType.Static && Type2 != EMotionType.Static)
				relativeVelocity = mp2.GetPointVelocityCOM(r2) - mp1.GetPointVelocityCOM(r1);
			else if (Type1 != EMotionType.Static)
				relativeVelocity = -mp1.GetPointVelocityCOM(r1);
			else if (Type2 != EMotionType.Static)
				relativeVelocity = mp2.GetPointVelocityCOM(r2);
			else
			{
				JPH.Assert(false, "Static vs static makes no sense");
				relativeVelocity = Vec3.sZero();
			}
			float normalVelocity = relativeVelocity.Dot(worldSpaceNormal);

			// If there is no penetration, this is a speculative contact and we will apply a bias to the contact constraint
			// so that the constraint becomes relative_velocity . contact normal > -penetration / delta_time
			// instead of relative_velocity . contact normal > 0
			// See: GDC 2013: "Physics for Game Programmers; Continuous Collision" - Erin Catto
			// Port: scalar max instead of the ternary. RyuJIT compiles the ternary to a branch on the sign of the penetration (mispredicted often, about 1%
			// of a Pyramid step); clang emits fcsel. Differs only for NaN (the ternary gives 0, max gives NaN), which a penetration cannot be
			float speculativeContactVelocityBias = Math.Max(0.0f, -penetration / deltaTime);

			// Determine if the velocity is big enough for restitution
			float normalVelocityBias;
			if (settings.mCombinedRestitution > 0.0f && normalVelocity < -minVelocityForRestitution)
			{
				// We have a velocity that is big enough for restitution. This is where speculative contacts don't work
				// great as we have to decide now if we're going to apply the restitution or not. If the relative
				// velocity is big enough for a hit, we apply the restitution (in the end, due to other constraints,
				// the objects may actually not collide and we will have applied restitution incorrectly). Another
				// artifact that occurs because of this approximation is that the object will bounce from its current
				// position rather than from a position where it is touching the other object. This causes the object
				// to appear to move faster for 1 frame (the opposite of time stealing).
				if (normalVelocity < -speculativeContactVelocityBias)
				{
					// The gravity / constant forces are applied in the beginning of the time step.
					// If we get here, there was a collision at the beginning of the time step, so we've applied too much force.
					// This means that our calculated restitution can be too high resulting in an increase in energy.
					// So, when we apply restitution, we cancel the added velocity due to these forces.
					Vec3 relativeAcceleration;

					// Calculate effect of gravity
					if (Type1 != EMotionType.Static && Type2 != EMotionType.Static)
						relativeAcceleration = gravity * (mp2.GetGravityFactor() - mp1.GetGravityFactor());
					else if (Type1 != EMotionType.Static)
						relativeAcceleration = -gravity * mp1.GetGravityFactor();
					else if (Type2 != EMotionType.Static)
						relativeAcceleration = gravity * mp2.GetGravityFactor();
					else
					{
						JPH.Assert(false, "Static vs static makes no sense");
						relativeAcceleration = Vec3.sZero();
					}

					// Calculate effect of accumulated forces
					if (Type1 == EMotionType.Dynamic)
						relativeAcceleration -= mp1.GetAccumulatedForce() * mp1.GetInverseMass();
					if (Type2 == EMotionType.Dynamic)
						relativeAcceleration += mp2.GetAccumulatedForce() * mp2.GetInverseMass();

					// We only compensate forces towards the contact normal.
					float forceDeltaVelocity = (relativeAcceleration.Dot(worldSpaceNormal) * deltaTime < 0.0f ? relativeAcceleration.Dot(worldSpaceNormal) * deltaTime : 0.0f);

					normalVelocityBias = settings.mCombinedRestitution * (normalVelocity - forceDeltaVelocity);
				}
				else
				{
					// In this case we have predicted that we don't hit the other object, but if we do (due to other constraints changing velocities)
					// the speculative contact will prevent penetration but will not apply restitution leading to another artifact.
					normalVelocityBias = speculativeContactVelocityBias;
				}
			}
			else
			{
				// No restitution. We can safely apply our contact velocity bias.
				normalVelocityBias = speculativeContactVelocityBias;
			}

			mNonPenetrationConstraint.CalculateConstraintProperties(invM1, invI1, r1, invM2, invI2, r2, worldSpaceNormal, Type1, Type2, normalVelocityBias);
		}

		/// <summary>
		/// The constraint parts
		/// </summary>
		public ContactConstraintPart mNonPenetrationConstraint;
		// Note that this needs to be followed by data of size float, see comment at ContactConstraintPart

		/// <summary>
		/// Distance between the friction center and this contact point
		/// </summary>
		public float mDistanceToFrictionCenter;
	}

	private struct ContactConstraintBase
	{
		/// <summary>
		/// Convert the world space normal to a Vec3
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Vec3 GetWorldSpaceNormal() => Vec3.sLoadFloat3Unsafe(mWorldSpaceNormal);

		/// <summary>
		/// Get the tangents for this contact constraint
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void GetTangents(out Vec3 tangent1, out Vec3 tangent2)
		{
			tangent1 = Vec3.sLoadFloat3Unsafe(mWorldSpaceTangent1);
			tangent2 = Vec3.sLoadFloat3Unsafe(mWorldSpaceTangent2);
		}

		// Port: the source stores Body *mBody1, *mBody2 here. A managed Body reference cannot live in the unmanaged constraint buffer
		// (the TempAllocator memory the source uses), so the full BodyID is stored: the solver turns it into the Body with one load from
		// the body array (mBodies[id.GetIndex()], see GetBodiesBase) and the sort compares the IDs as the source does. The alternative, a
		// managed Body[] side array indexed by constraint index, costs the same one dependent load per body but needs a constraint index
		// in the header too, a GC write barrier for every store, a loop to clear it and a working set of 16 bytes per constraint instead of
		// the 8 bytes per body that mBodies already holds and that the solver touches anyway.
		public BodyID mBodyID1;
		public BodyID mBodyID2;
		public uint64 mSortKey;
		public Float3 mWorldSpaceNormal;
		public Float3 mWorldSpaceTangent1;
		public Float3 mWorldSpaceTangent2;
		public float mCombinedFriction;
		public float mInvMass1;
		public float mInvInertiaScale1;
		public float mInvMass2;
		public float mInvInertiaScale2;
		public uint32 mCachedManifoldHandle;
		public uint32 mNumContactPoints;
	}

	////////////////////////////////////////////////////////////////////////////////////////////////////////
	// ContactConstraintManager::ContactConstraint
	////////////////////////////////////////////////////////////////////////////////////////////////////////

	/// <summary>
	/// Contact constraint class, used for solving penetrations
	/// </summary>
	// Port: laid out as the source's ContactConstraint<Dynamic, Dynamic> with 4 contact points (the parts are not specialised per motion type, see the parts), but only the first mNumContactPoints of mContactPoints are in memory, see CreateConstraint
	private struct ContactConstraint
	{
		// Members of ContactConstraintBase

		/// <summary>
		/// Convert the world space normal to a Vec3
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Vec3 GetWorldSpaceNormal() => Vec3.sLoadFloat3Unsafe(mWorldSpaceNormal);

		/// <summary>
		/// Get the tangents for this contact constraint
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void GetTangents(out Vec3 tangent1, out Vec3 tangent2)
		{
			tangent1 = Vec3.sLoadFloat3Unsafe(mWorldSpaceTangent1);
			tangent2 = Vec3.sLoadFloat3Unsafe(mWorldSpaceTangent2);
		}

		// Port: the source stores Body *mBody1, *mBody2 here. A managed Body reference cannot live in the unmanaged constraint buffer
		// (the TempAllocator memory the source uses), so the full BodyID is stored: the solver turns it into the Body with one load from
		// the body array (mBodies[id.GetIndex()], see GetBodiesBase) and the sort compares the IDs as the source does. The alternative, a
		// managed Body[] side array indexed by constraint index, costs the same one dependent load per body but needs a constraint index
		// in the header too, a GC write barrier for every store, a loop to clear it and a working set of 16 bytes per constraint instead of
		// the 8 bytes per body that mBodies already holds and that the solver touches anyway.
		public BodyID mBodyID1;
		public BodyID mBodyID2;
		public uint64 mSortKey;
		public Float3 mWorldSpaceNormal;
		public Float3 mWorldSpaceTangent1;
		public Float3 mWorldSpaceTangent2;
		public float mCombinedFriction;
		public float mInvMass1;
		public float mInvInertiaScale1;
		public float mInvMass2;
		public float mInvInertiaScale2;
		public uint32 mCachedManifoldHandle;
		public uint32 mNumContactPoints;

		// Members of ContactConstraint

		/// <summary>
		/// Calculate constraint properties for the friction constraint
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void CalculateFrictionConstraintProperties(float invM1, float invM2, Mat44Arg invI1, Mat44Arg invI2, ReadOnlySpan<Vec3> r1, ReadOnlySpan<Vec3> r2, Vec3Arg worldSpaceNormal, Vec3Arg worldSpaceTangent1, Vec3Arg worldSpaceTangent2, in ContactSettings settings, EMotionType Type1, EMotionType Type2)
		{
			// Calculate friction part
			if (settings.mCombinedFriction > 0.0f)
			{
				// Calculate the point where the friction applies for each body separately by averaging that
				// body's own contact points. For a speculative contact the two bodies' contact points are still
				// separated along the normal, so using their shared midpoint as the friction application point
				// would give both friction lever arms an error along the normal.
				Vec3 frictionPoint1 = r1[0], frictionPoint2 = r2[0];
				for (uint32 i = 1; i < mNumContactPoints; ++i)
				{
					frictionPoint1 += r1[(int)i];
					frictionPoint2 += r2[(int)i];
				}
				frictionPoint1 /= (float)mNumContactPoints;
				frictionPoint2 /= (float)mNumContactPoints;

				// Calculate distance of contact points to friction center in the normal plane
				for (uint32 i = 0; i < mNumContactPoints; ++i)
				{
					Vec3 delta = r1[(int)i] - frictionPoint1;
					mContactPoints[(int)i].mDistanceToFrictionCenter = (delta - delta.Dot(worldSpaceNormal) * worldSpaceNormal).Length();
				}

				// Get surface velocity relative to tangents
				Vec3 wsSurfaceVelocity = settings.mRelativeLinearSurfaceVelocity + settings.mRelativeAngularSurfaceVelocity.Cross(frictionPoint1);
				float surfaceVelocity1 = worldSpaceTangent1.Dot(wsSurfaceVelocity);
				float surfaceVelocity2 = worldSpaceTangent2.Dot(wsSurfaceVelocity);

				// Implement friction as 2 ContactConstraintParts
				mFrictionConstraint1.CalculateConstraintProperties(invM1, invI1, frictionPoint1, invM2, invI2, frictionPoint2, worldSpaceTangent1, Type1, Type2, surfaceVelocity1);
				mFrictionConstraint2.CalculateConstraintProperties(invM1, invI1, frictionPoint1, invM2, invI2, frictionPoint2, worldSpaceTangent2, Type1, Type2, surfaceVelocity2);

				// Only apply angular friction if we have more than 1 contact point
				if (mNumContactPoints > 1)
					mAngularFrictionConstraint.CalculateConstraintProperties(invI1, invI2, worldSpaceNormal, Type1, Type2, settings.mRelativeAngularSurfaceVelocity.Dot(worldSpaceNormal));
				else
					mAngularFrictionConstraint.Deactivate();
			}
			else
			{
				// Turn off friction constraint
				mFrictionConstraint1.Deactivate();
				mFrictionConstraint2.Deactivate();
				mAngularFrictionConstraint.Deactivate();
			}
		}

#if JPH_DEBUG_RENDERER
		/// <summary>
		/// Draw the state of the contact constraint
		/// </summary>
		public readonly unsafe void Draw(Body body1, Body body2, DebugRenderer renderer, in ManifoldCache manifoldCache, ColorArg manifoldColor)
		{
			if (mNumContactPoints == 0)
				return;

			ref CachedManifold cachedManifold = ref manifoldCache.FromHandle(mCachedManifoldHandle)->GetValue();

			// Get body transforms
			RMat44 transformBody1 = body1.GetCenterOfMassTransform();
			RMat44 transformBody2 = body2.GetCenterOfMassTransform();

			RVec3 prevPoint = transformBody1 * Vec3.sLoadFloat3Unsafe(cachedManifold.mContactPoints[(int)(mNumContactPoints - 1)].mPosition1);
			for (uint32 i = 0; i < mNumContactPoints; ++i)
			{
				ref readonly WorldContactPoint wcp = ref mContactPoints[(int)i];
				ref CachedContactPoint ccp = ref cachedManifold.mContactPoints[(int)i];

				// Test if any lambda from the previous frame was transferred
				float radius = wcp.mNonPenetrationConstraint.GetTotalLambda() == 0.0f
							&& mFrictionConstraint1.GetTotalLambda() == 0.0f
							&& mFrictionConstraint2.GetTotalLambda() == 0.0f
							&& mAngularFrictionConstraint.GetTotalLambda() == 0.0f? 0.1f :  0.2f;

				RVec3 nextPoint = transformBody1 * Vec3.sLoadFloat3Unsafe(ccp.mPosition1);
				renderer.DrawMarker(nextPoint, Color.sCyan, radius);
				renderer.DrawMarker(transformBody2 * Vec3.sLoadFloat3Unsafe(ccp.mPosition2), Color.sPurple, radius);

				// Draw edge
				renderer.DrawArrow(prevPoint, nextPoint, manifoldColor, 0.05f);
				prevPoint = nextPoint;
			}

			// Draw normal
			RVec3 wp = transformBody1 * Vec3.sLoadFloat3Unsafe(cachedManifold.mContactPoints[0].mPosition1);
			renderer.DrawArrow(wp, wp + GetWorldSpaceNormal(), Color.sRed, 0.05f);

			// Get tangents
			Vec3 t1, t2;
			GetTangents(out t1, out t2);

			// Draw tangents
			renderer.DrawLine(wp, wp + t1, Color.sGreen);
			renderer.DrawLine(wp, wp + t2, Color.sBlue);
		}
#endif // JPH_DEBUG_RENDERER

		public ContactConstraintPart mFrictionConstraint1;
		public ContactConstraintPart mFrictionConstraint2;
		public AngularFrictionConstraintPart mAngularFrictionConstraint;

		// Sized for the maximum number of contact points because an inline array of 1 bounds-checks every index beyond the first, the allocation size is still calculated from the number of contact points used
		// Port: the indexer is unchecked, as indexing the source's array is (an InlineArray indexer bounds-checks and leaves a throw call in the solver)
		[InlineArray(MaxContactPoints)]
		private struct mContactPoints_Storage { private WorldContactPoint _element0; }
		public struct mContactPoints_Array
		{
			private mContactPoints_Storage _storage;

			public readonly ref WorldContactPoint this[int index] => ref Unsafe.Add(ref Unsafe.As<mContactPoints_Storage, WorldContactPoint>(ref Unsafe.AsRef(in _storage)), index);
		}
		public mContactPoints_Array mContactPoints;

		public static implicit operator ContactConstraintBase(in ContactConstraint value)
		{
			return new ContactConstraintBase
			{
				mBodyID1 = value.mBodyID1,
				mBodyID2 = value.mBodyID2,
				mSortKey = value.mSortKey,
				mWorldSpaceNormal = value.mWorldSpaceNormal,
				mWorldSpaceTangent1 = value.mWorldSpaceTangent1,
				mWorldSpaceTangent2 = value.mWorldSpaceTangent2,
				mCombinedFriction = value.mCombinedFriction,
				mInvMass1 = value.mInvMass1,
				mInvInertiaScale1 = value.mInvInertiaScale1,
				mInvMass2 = value.mInvMass2,
				mInvInertiaScale2 = value.mInvInertiaScale2,
				mCachedManifoldHandle = value.mCachedManifoldHandle,
				mNumContactPoints = value.mNumContactPoints
			};
		}
	}

	/// <summary>
	/// Size of a constraint without its contact points, and the size of one contact point
	/// </summary>
	// Port: the source's sizeof(ContactConstraint) (which holds 1 contact point) and sizeof(WorldContactPoint); here the struct holds MaxContactPoints, so the part without contact points is the offset of the contact points
	private static readonly uint32 cConstraintHeaderSize = (uint32)Unsafe.SizeOf<ContactConstraint>() - MaxContactPoints * (uint32)Unsafe.SizeOf<WorldContactPoint>();
	private static readonly uint32 cContactPointSize = (uint32)Unsafe.SizeOf<WorldContactPoint>();

	/// <summary>
	/// Maximum size a single constraint can take
	/// </summary>
	public static readonly uint32 cMaxConstraintSize = (uint32)Unsafe.SizeOf<ContactConstraint>();

	/// <summary>
	/// The maximum value that can be passed to Init for inMaxContactConstraints. Note you should really use a lower value, using this value will cost a lot of memory!
	/// </summary>
	public static readonly uint cMaxContactConstraintsLimit = ~(uint)0 / cMaxConstraintSize;

	/// <summary>
	/// The maximum value that can be passed to Init for inMaxBodyPairs. Note you should really use a lower value, using this value will cost a lot of memory!
	/// </summary>
	public static readonly uint cMaxBodyPairsLimit = ~(uint)0 / (uint)Unsafe.SizeOf<LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValue>();

	/// <summary>Port: the wake up and link branch of CreateConstraint, which runs once per body pair. Its stackalloc kept CreateConstraint from being inlined into its callers.</summary>
	[MethodImpl(MethodImplOptions.NoInlining)]
	private unsafe void ActivateAndLinkBodies(Body body1, Body body2, bool body1Dynamic, bool body2Dynamic)
	{
		// Wake up sleeping bodies
		Span<BodyID> bodyIds = stackalloc BodyID[2];
		int numBodies = 0;
		if (body1Dynamic && !body1.IsActive())
			bodyIds[numBodies++] = body1.GetID();
		if (body2Dynamic && !body2.IsActive())
			bodyIds[numBodies++] = body2.GetID();
		if (numBodies > 0)
			_updateContext.mBodyManager.ActivateBodies(bodyIds.Slice(0, numBodies));

		// Link the two bodies only if both are dynamic. If one of them is static or kinematic they don't need to go into
		// the same simulation island as a constraint cannot affect the velocity of a kinematic body.
		if (body1Dynamic && body2Dynamic)
			_updateContext.mIslandBuilder.LinkBodies(body1.GetIndexInActiveBodiesInternal(), body2.GetIndexInActiveBodiesInternal());
	}

	/// <summary>
	/// Create a new contact constraint
	/// </summary>
	// Returns a reference to the constraint in mConstraints, a null reference (Unsafe.IsNullRef) where the source returns nullptr
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private unsafe ref ContactConstraint CreateConstraint(ref bool activateAndLinkBodies, Body body1, Body body2, uint64 sortKey, uint32 cachedManifoldHandle, Vec3Arg worldSpaceNormal, in ContactSettings settings, uint32 numContactPoints, EMotionType Type1, EMotionType Type2)
	{
		// Calculate the size of this constraint
		uint32 constraintSize = ((uint32)Unsafe.SizeOf<ContactConstraint>() - MaxContactPoints * (uint32)Unsafe.SizeOf<WorldContactPoint>() + numContactPoints * (uint32)Unsafe.SizeOf<WorldContactPoint>() + 7u) & ~7u; // AlignUp(, alignof(ContactConstraint))
		JPH.Assert(numContactPoints <= MaxContactPoints);
		JPH.Assert(constraintSize <= cMaxConstraintSize);

		// Reserve space for constraint
		uint64 constraintIdxAndConstraintOffset = Interlocked.Add(ref _numConstraintsAndNextConstraintOffset, ((uint64)constraintSize << 32) + 1) - (((uint64)constraintSize << 32) + 1);
		uint32 constraintIdx = (uint32)constraintIdxAndConstraintOffset;
		if (constraintIdx >= _maxConstraints)
			return ref Unsafe.NullRef<ContactConstraint>();

		bool body1Dynamic = body1.IsDynamic();
		bool body2Dynamic = body2.IsDynamic();

		if (activateAndLinkBodies)
		{
			// Do this only once
			activateAndLinkBodies = false;
			ActivateAndLinkBodies(body1, body2, body1Dynamic, body2Dynamic);
		}

		// Link the contact to the first dynamic body
		if (body1Dynamic)
			_updateContext.mIslandBuilder.LinkContact(constraintIdx, body1.GetIndexInActiveBodiesInternal());
		else
		{
			JPH.Assert(body2Dynamic);
			_updateContext.mIslandBuilder.LinkContact(constraintIdx, body2.GetIndexInActiveBodiesInternal());
		}

		// Store offset for constraint
		uint32 constraintOffset = (uint32)(constraintIdxAndConstraintOffset >> 32);
		JPH.Assert((uint64)constraintOffset + constraintSize <= (uint64)_maxConstraints * cMaxConstraintSize);
		_constraintIdxToOffset[constraintIdx] = constraintOffset;

		// Construct constraint
		ref ContactConstraint constraint = ref sConstraintAt(_constraints, constraintOffset);
		JPH.Assert(((nuint)Unsafe.AsPointer(ref constraint) & 7) == 0);
		// Port: like the source's placement new this does not zero the constraint, only the fields set below and by the caller are written
#if JPH_ENABLE_ASSERTS
		// Port: poison the uninitialised bytes (0xFF is a NaN float) so the tests catch a read of a field nothing wrote
		Unsafe.InitBlockUnaligned(Unsafe.AsPointer(ref constraint), 0xFF, constraintSize);
#endif
		constraint.mBodyID1 = body1.GetID();
		constraint.mBodyID2 = body2.GetID();
		constraint.mSortKey = sortKey;
		worldSpaceNormal.StoreFloat3(out constraint.mWorldSpaceNormal);
		Vec3 tangent1 = worldSpaceNormal.GetNormalizedPerpendicular();
		tangent1.StoreFloat3(out constraint.mWorldSpaceTangent1);
		worldSpaceNormal.Cross(tangent1).StoreFloat3(out constraint.mWorldSpaceTangent2);
		constraint.mCombinedFriction = settings.mCombinedFriction;
		constraint.mInvInertiaScale1 = settings.mInvInertiaScale1;
		constraint.mInvInertiaScale2 = settings.mInvInertiaScale2;
		constraint.mCachedManifoldHandle = cachedManifoldHandle;
		constraint.mNumContactPoints = numContactPoints;

		return ref constraint;
	}

	/// <summary>
	/// Internal helper function to add a contact constraint from the cache. Templated to the motion type to reduce the amount of branches and calculations.
	/// </summary>
	// Perf: locals and the two stackalloc arrays are not zeroed on entry (the source declares them uninitialised); r1 and r2 are written for every contact point before the friction constraint reads them, and every other local is written before it is read
	[System.Runtime.CompilerServices.SkipLocalsInit]
	private unsafe void TemplatedGetContactsFromCache<Type1, Type2>(ContactAllocator contactAllocator, Body body1, Body body2, in CachedBodyPair inCachedBodyPair, ref CachedBodyPair outCachedBodyPair) where Type1 : struct, IMotionTypeArg where Type2 : struct, IMotionTypeArg
	{
		// Get body rotations
		Mat44 rotation1 = Mat44.sRotation(body1.GetRotation());
		Mat44 rotation2 = Mat44.sRotation(body2.GetRotation());
		Vec3 deltaCom = (Vec3)(body1.GetCenterOfMassPosition() - body2.GetCenterOfMassPosition());

		// Get time step and gravity
		float deltaTime = _updateContext.mStepDeltaTime;
		Vec3 gravity = _updateContext.mPhysicsSystem.GetGravity();

		// Copy manifolds
		uint32 outputHandle = LockFreeHashMap<SubShapeIDPair, CachedManifold>.cInvalidHandle;
		uint32 inputHandle = inCachedBodyPair.mFirstCachedManifold;
		bool linkBodies = true;
		Span<Vec3> r1 = stackalloc Vec3[MaxContactPoints], r2 = stackalloc Vec3[MaxContactPoints];
		do
		{
			// Find the existing manifold
			LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue* inputKv = _cache[_readCache].FromHandle(inputHandle);
			SubShapeIDPair inputKey = inputKv->GetKey();
			ref CachedManifold inputCm = ref inputKv->GetValue();
			JPH.Assert(inputCm.mNumContactPoints > 0); // There should be contact points in this manifold!

			// Create room for manifold in write buffer and copy data
			uint64 inputHash = inputKey.GetHash();
			LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue* outputKv = _cache[_writeCache].Create(contactAllocator, inputKey, inputHash, inputCm.mNumContactPoints);
			if (outputKv == null)
				break; // Out of cache space
			ref CachedManifold outputCm = ref outputKv->GetValue();
			Buffer.MemoryCopy(Unsafe.AsPointer(ref inputCm), Unsafe.AsPointer(ref outputCm), CachedManifold.sGetRequiredTotalSize(inputCm.mNumContactPoints), CachedManifold.sGetRequiredTotalSize(inputCm.mNumContactPoints));

			// Link the object under the body pairs
			outputCm.mNextWithSameBodyPair = outputHandle;
			outputHandle = _cache[_writeCache].ToHandle(outputKv);

			// Calculate default contact settings
			ContactSettings settings = new();
			settings.mCombinedFriction = _combineFriction(body1, inputKey.GetSubShapeID1(), body2, inputKey.GetSubShapeID2());
			settings.mCombinedRestitution = _combineRestitution(body1, inputKey.GetSubShapeID1(), body2, inputKey.GetSubShapeID2());
			settings.mIsSensor = body1.IsSensor() || body2.IsSensor();

			// Calculate world space contact normal
			Vec3 worldSpaceNormal = rotation2.Multiply3x3(Vec3.sLoadFloat3Unsafe(outputCm.mContactNormal)).Normalized();

			// Call contact listener to update settings
			// Perf: the listener branch is its own method. Inline, its 2 KB manifold and the code that fills it counted against
			// this method's inlining allowance and frame on every call, though the branch only runs with a contact listener.
			if (_contactListener != null)
				NotifyContactPersistedFromCache(body1, body2, worldSpaceNormal, inputKey, ref outputCm, rotation1, rotation2, deltaCom, ref settings);

			JPH.Assert(settings.mIsSensor || !(body1.IsSensor() || body2.IsSensor()), "Sensors cannot be converted into regular bodies by a contact callback!");
			if (!settings.mIsSensor // If one of the bodies is a sensor, don't actually create the constraint
				&& ((Type1.Value == EMotionType.Dynamic && settings.mInvMassScale1 != 0.0f) // One of the bodies must have mass to be able to create a contact constraint
					|| (Type2.Value == EMotionType.Dynamic && settings.mInvMassScale2 != 0.0f)))
			{
				// Create a new constraint
				ref ContactConstraint constraint = ref CreateConstraint(ref linkBodies, body1, body2, inputHash, outputHandle, worldSpaceNormal, settings, outputCm.mNumContactPoints, Type1.Value, Type2.Value);
				if (Unsafe.IsNullRef(ref constraint))
				{
					contactAllocator.mErrors |= EPhysicsUpdateError.ContactConstraintsFull;
					break;
				}

				// Calculate scaled mass and inertia
				Mat44 invI1;
				if (Type1.Value == EMotionType.Dynamic)
				{
					MotionProperties mp1 = body1.GetMotionPropertiesUnchecked();
					constraint.mInvMass1 = settings.mInvMassScale1 * mp1.GetInverseMass();
					invI1 = mp1.GetScaledInverseInertiaForRotation(rotation1, settings.mInvInertiaScale1);
				}
				else
				{
					constraint.mInvMass1 = 0.0f;
					invI1 = Mat44.sZero();
				}

				Mat44 invI2;
				if (Type2.Value == EMotionType.Dynamic)
				{
					MotionProperties mp2 = body2.GetMotionPropertiesUnchecked();
					constraint.mInvMass2 = settings.mInvMassScale2 * mp2.GetInverseMass();
					invI2 = mp2.GetScaledInverseInertiaForRotation(rotation2, settings.mInvInertiaScale2);
				}
				else
				{
					constraint.mInvMass2 = 0.0f;
					invI2 = Mat44.sZero();
				}

				// Port: the loop bound and the element bases are read once. The stores to wcp and r1/r2 are through refs the JIT cannot
				// disambiguate from constraint.mNumContactPoints, so it reloaded the count and re-checked the indexers every iteration.
				uint32 numContactPoints = constraint.mNumContactPoints;
				ref CachedContactPoint ccp0 = ref outputCm.mContactPoints[0];
				ref WorldContactPoint wcp0 = ref constraint.mContactPoints[0];
				ref Vec3 r10 = ref MemoryMarshal.GetReference(r1);
				ref Vec3 r20 = ref MemoryMarshal.GetReference(r2);
				// Setup non-penetration constraints
				for (uint32 i = 0; i < numContactPoints; ++i)
				{
					ref CachedContactPoint ccp = ref Unsafe.Add(ref ccp0, (int)i);
					ref WorldContactPoint wcp = ref Unsafe.Add(ref wcp0, (int)i);

					// Make relative to body center of mass in world space
					Vec3 p1 = rotation1.Multiply3x3(Vec3.sLoadFloat3Unsafe(ccp.mPosition1));
					Vec3 p2 = rotation2.Multiply3x3(Vec3.sLoadFloat3Unsafe(ccp.mPosition2));

					// Store contacts
					Unsafe.Add(ref r10, (int)i) = p1;
					Unsafe.Add(ref r20, (int)i) = p2;

					// Calculate penetration
					float penetration = (p1 - p2 + deltaCom).Dot(worldSpaceNormal);

					wcp.mNonPenetrationConstraint.SetTotalLambda(ccp.mNonPenetrationLambda);
					wcp.CalculateNonPenetrationConstraintProperties(deltaTime, gravity, body1, body2, constraint.mInvMass1, constraint.mInvMass2, invI1, invI2, p1, p2, penetration, worldSpaceNormal, settings, _physicsSettings.mMinVelocityForRestitution, Type1.Value, Type2.Value);
				}

				// Calculate tangents
				Vec3 t1, t2;
				constraint.GetTangents(out t1, out t2);

				// Setup friction constraints
				constraint.mFrictionConstraint1.SetTotalLambda(outputCm.mFrictionLambda[0]);
				constraint.mFrictionConstraint2.SetTotalLambda(outputCm.mFrictionLambda[1]);
				constraint.mAngularFrictionConstraint.SetTotalLambda(outputCm.mAngularFrictionLambda);
				constraint.CalculateFrictionConstraintProperties(constraint.mInvMass1, constraint.mInvMass2, invI1, invI2, r1, r2, worldSpaceNormal, t1, t2, settings, Type1.Value, Type2.Value);

			#if JPH_DEBUG_RENDERER
				// Draw the manifold
				if (sDrawContactManifolds)
					constraint.Draw(body1, body2, DebugRenderer.sInstance, _cache[_writeCache], Color.sYellow);
			#endif // JPH_DEBUG_RENDERER
			}

			// Mark contact as persisted so that we won't fire OnContactRemoved callbacks
			PortAtomic.Or(ref inputCm.mFlags, (uint16)CachedManifold.EFlags.ContactPersisted);

			// Fetch the next manifold
			inputHandle = inputCm.mNextWithSameBodyPair;
		}
		while (inputHandle != LockFreeHashMap<SubShapeIDPair, CachedManifold>.cInvalidHandle);
		outCachedBodyPair.mFirstCachedManifold = outputHandle;
	}

	/// <summary>Port: the contact listener branch of TemplatedGetContactsFromCache, see there</summary>
	[MethodImpl(MethodImplOptions.NoInlining)]
	[SkipLocalsInit]
	private void NotifyContactPersistedFromCache(Body body1, Body body2, Vec3Arg worldSpaceNormal, in SubShapeIDPair inputKey, ref CachedManifold outputCm, in Mat44 rotation1, in Mat44 rotation2, Vec3Arg deltaCom, ref ContactSettings settings)
	{
		// Convert constraint to manifold structure for callback
		// Perf: every field is assigned below, so the 2 KB manifold is not zeroed first (conventions, section 10a)
		Unsafe.SkipInit(out ContactManifold manifold);
		manifold.mRelativeContactPointsOn1.InitUninitialized();
		manifold.mRelativeContactPointsOn2.InitUninitialized();
		manifold.mWorldSpaceNormal = worldSpaceNormal;
		manifold.mSubShapeID1 = inputKey.GetSubShapeID1();
		manifold.mSubShapeID2 = inputKey.GetSubShapeID2();
		manifold.mBaseOffset = body1.GetCenterOfMassPosition();
		manifold.mRelativeContactPointsOn1.resize(outputCm.mNumContactPoints);
		manifold.mRelativeContactPointsOn2.resize(outputCm.mNumContactPoints);
		float penetrationDepth = -FLT_MAX;
		for (uint32 i = 0; i < outputCm.mNumContactPoints; ++i)
		{
			ref CachedContactPoint ccp = ref outputCm.mContactPoints[(int)i];
			manifold.mRelativeContactPointsOn1[i] = rotation1.Multiply3x3(Vec3.sLoadFloat3Unsafe(ccp.mPosition1));
			manifold.mRelativeContactPointsOn2[i] = rotation2.Multiply3x3(Vec3.sLoadFloat3Unsafe(ccp.mPosition2)) - deltaCom;
			penetrationDepth = (penetrationDepth < (manifold.mRelativeContactPointsOn1[i] - manifold.mRelativeContactPointsOn2[i]).Dot(worldSpaceNormal) ? (manifold.mRelativeContactPointsOn1[i] - manifold.mRelativeContactPointsOn2[i]).Dot(worldSpaceNormal) : penetrationDepth);
		}
		manifold.mPenetrationDepth = penetrationDepth; // We don't have the penetration depth anymore, estimate it

		// Notify callback
		_contactListener.OnContactPersisted(body1, body2, manifold, ref settings);
	}

	/// <summary>
	/// Internal helper function to add a contact constraint. Templated to the motion type to reduce the amount of branches and calculations.
	/// </summary>
	// Perf: locals and the two stackalloc arrays are not zeroed on entry (the source declares them uninitialised); r1 and r2 are written for every contact point before the friction constraint reads them, and every other local is written before it is read
	[System.Runtime.CompilerServices.SkipLocalsInit]
	private unsafe void TemplatedAddContactConstraint<Type1, Type2>(ContactAllocator contactAllocator, ref bool activateAndLinkBodies, void* bodyPairHandle, Body body1, Body body2, in ContactManifold manifold) where Type1 : struct, IMotionTypeArg where Type2 : struct, IMotionTypeArg
	{
		// Calculate hash
		SubShapeIDPair key = new(body1.GetID(), manifold.mSubShapeID1, body2.GetID(), manifold.mSubShapeID2);
		uint64 keyHash = key.GetHash();

		// Determine number of contact points
		int numContactPoints = (int)manifold.mRelativeContactPointsOn1.size();
		JPH.Assert(numContactPoints <= MaxContactPoints);
		JPH.Assert(numContactPoints == (int)manifold.mRelativeContactPointsOn2.size());

		// Reserve space for new contact cache entry
		// Note that for dynamic vs dynamic we always require the first body to have a lower body id to get a consistent key
		// under which to look up the contact
		LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue* newManifoldKv = _cache[_writeCache].Create(contactAllocator, key, keyHash, numContactPoints);
		if (newManifoldKv == null)
			return; // Out of cache space
		ref CachedManifold newManifold = ref newManifoldKv->GetValue();
		uint32 newManifoldHandle = _cache[_writeCache].ToHandle(newManifoldKv);

		// Transform the world space normal to the space of body 2 (this is usually the static body)
		Vec3 body2ComMinusBase = (Vec3)(body2.GetCenterOfMassPosition() - manifold.mBaseOffset);
		Mat44 inverseTransformBody2 = Mat44.sInverseRotationTranslation(body2.GetRotation(), body2ComMinusBase);
		inverseTransformBody2.Multiply3x3(manifold.mWorldSpaceNormal).Normalized().StoreFloat3(out newManifold.mContactNormal);

		// Settings object that gets passed to the callback
		ContactSettings settings = new();
		settings.mCombinedFriction = _combineFriction(body1, manifold.mSubShapeID1, body2, manifold.mSubShapeID2);
		settings.mCombinedRestitution = _combineRestitution(body1, manifold.mSubShapeID1, body2, manifold.mSubShapeID2);
		settings.mIsSensor = body1.IsSensor() || body2.IsSensor();

		// Get the contact points for the old cache entry
		LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue* oldManifoldKv = _cache[_readCache].Find(key, keyHash);
		ReadOnlySpan<CachedContactPoint> ccpStart;
		int ccpEnd;
		if (oldManifoldKv != null)
		{
			// Call point persisted listener
			_contactListener?.OnContactPersisted(body1, body2, manifold, ref settings);

			// Fetch the contact points from the old manifold
			ref CachedManifold oldManifold = ref oldManifoldKv->GetValue();
			ccpStart = MemoryMarshal.CreateReadOnlySpan(ref oldManifold.mContactPoints[0], oldManifold.mNumContactPoints);
			ccpEnd = ccpStart.Length;

			// Mark contact as persisted so that we won't fire OnContactRemoved callbacks
			PortAtomic.Or(ref oldManifold.mFlags, (uint16)CachedManifold.EFlags.ContactPersisted);
		}
		else
		{
			// Call point added listener
			_contactListener?.OnContactAdded(body1, body2, manifold, ref settings);

			// No contact points available from old manifold
			ccpStart = default;
			ccpEnd = 0;
		}

		// Get inverse transform for body 1 relative to the base offset of this manifold
		Vec3 body1ComMinusBase = (Vec3)(body1.GetCenterOfMassPosition() - manifold.mBaseOffset);
		Mat44 inverseTransformBody1 = Mat44.sInverseRotationTranslation(body1.GetRotation(), body1ComMinusBase);

		// If one of the bodies is a sensor, don't actually create the constraint
		JPH.Assert(settings.mIsSensor || !(body1.IsSensor() || body2.IsSensor()), "Sensors cannot be converted into regular bodies by a contact callback!");
		if (!settings.mIsSensor
			&& ((Type1.Value == EMotionType.Dynamic && settings.mInvMassScale1 != 0.0f) // One of the bodies must have mass to be able to create a contact constraint
				|| (Type2.Value == EMotionType.Dynamic && settings.mInvMassScale2 != 0.0f)))
		{
			// Create a new constraint
			ref ContactConstraint constraint = ref CreateConstraint(ref activateAndLinkBodies, body1, body2, keyHash, newManifoldHandle, manifold.mWorldSpaceNormal, settings, (uint32)numContactPoints, Type1.Value, Type2.Value);
			if (Unsafe.IsNullRef(ref constraint))
			{
				contactAllocator.mErrors |= EPhysicsUpdateError.ContactConstraintsFull;

				// Manifold has been created already, we're not filling it in, so we need to reset the contact number of points.
				// Note that we don't hook it up to the body pair cache so that it won't be used as a cache during the next simulation.
				newManifold.mNumContactPoints = 0;
				return;
			}

			// Get time step and gravity
			float deltaTime = _updateContext.mStepDeltaTime;
			Vec3 gravity = _updateContext.mPhysicsSystem.GetGravity();

			// Calculate scaled mass and inertia
			Mat44 invI1;
			if (Type1.Value == EMotionType.Dynamic)
			{
				MotionProperties mp1 = body1.GetMotionPropertiesUnchecked();
				constraint.mInvMass1 = settings.mInvMassScale1 * mp1.GetInverseMass();
				invI1 = mp1.GetScaledInverseInertiaForRotation(inverseTransformBody1.Transposed3x3(), settings.mInvInertiaScale1);
			}
			else
			{
				constraint.mInvMass1 = 0.0f;
				invI1 = Mat44.sZero();
			}

			Mat44 invI2;
			if (Type2.Value == EMotionType.Dynamic)
			{
				MotionProperties mp2 = body2.GetMotionPropertiesUnchecked();
				constraint.mInvMass2 = settings.mInvMassScale2 * mp2.GetInverseMass();
				invI2 = mp2.GetScaledInverseInertiaForRotation(inverseTransformBody2.Transposed3x3(), settings.mInvInertiaScale2);
			}
			else
			{
				constraint.mInvMass2 = 0.0f;
				invI2 = Mat44.sZero();
			}

			Span<Vec3> r1 = stackalloc Vec3[MaxContactPoints], r2 = stackalloc Vec3[MaxContactPoints];
			for (int i = 0; i < numContactPoints; ++i)
			{
				Vec3 p1 = manifold.mRelativeContactPointsOn1[i];
				Vec3 p2 = manifold.mRelativeContactPointsOn2[i];

				// Convert to local space to the body
				Vec3 r1Ls = inverseTransformBody1 * p1;
				Vec3 r2Ls = inverseTransformBody2 * p2;

				// Store contact points
				ref CachedContactPoint cp = ref newManifold.mContactPoints[i];
				r1Ls.StoreFloat3(out cp.mPosition1);
				r2Ls.StoreFloat3(out cp.mPosition2);

				// Check if we have a close contact point from last update
				ref WorldContactPoint wcp = ref constraint.mContactPoints[i];
				wcp.mNonPenetrationConstraint.SetTotalLambda(0.0f);
				for (int ccp = 0; ccp < ccpEnd; ccp++)
					if (Vec3.sLoadFloat3Unsafe(ccpStart[ccp].mPosition1).IsClose(r1Ls, _physicsSettings.mContactPointPreserveLambdaMaxDistSq)
						&& Vec3.sLoadFloat3Unsafe(ccpStart[ccp].mPosition2).IsClose(r2Ls, _physicsSettings.mContactPointPreserveLambdaMaxDistSq))
					{
						// Get lambdas from previous frame
						wcp.mNonPenetrationConstraint.SetTotalLambda(ccpStart[ccp].mNonPenetrationLambda);
						break;
					}

				// Calculate penetration
				float penetration = (p1 - p2).Dot(manifold.mWorldSpaceNormal);

				// Make relative to body center of mass in world space
				p1 -= body1ComMinusBase;
				p2 -= body2ComMinusBase;

				// Store contacts
				r1[i] = p1;
				r2[i] = p2;

				// Setup velocity constraint
				wcp.CalculateNonPenetrationConstraintProperties(deltaTime, gravity, body1, body2, constraint.mInvMass1, constraint.mInvMass2, invI1, invI2, p1, p2, penetration, manifold.mWorldSpaceNormal, settings, _physicsSettings.mMinVelocityForRestitution, Type1.Value, Type2.Value);
			}

			// Calculate tangents
			Vec3 t1, t2;
			constraint.GetTangents(out t1, out t2);

			// Setup friction constraint
			if (oldManifoldKv != null)
			{
				ref CachedManifold oldManifold = ref oldManifoldKv->GetValue();
				constraint.mFrictionConstraint1.SetTotalLambda(oldManifold.mFrictionLambda[0]);
				constraint.mFrictionConstraint2.SetTotalLambda(oldManifold.mFrictionLambda[1]);
				constraint.mAngularFrictionConstraint.SetTotalLambda(oldManifold.mAngularFrictionLambda);
			}
			else
			{
				constraint.mFrictionConstraint1.SetTotalLambda(0.0f);
				constraint.mFrictionConstraint2.SetTotalLambda(0.0f);
				constraint.mAngularFrictionConstraint.SetTotalLambda(0.0f);
			}
			constraint.CalculateFrictionConstraintProperties(constraint.mInvMass1, constraint.mInvMass2, invI1, invI2, r1, r2, manifold.mWorldSpaceNormal, t1, t2, settings, Type1.Value, Type2.Value);

#if JPH_DEBUG_RENDERER
			// Draw the manifold
			if (sDrawContactManifolds)
				constraint.Draw(body1, body2, DebugRenderer.sInstance, _cache[_writeCache], Color.sOrange);
		#endif // JPH_DEBUG_RENDERER
		}
		else
		{
			// Store the contact manifold in the cache
			for (int i = 0; i < numContactPoints; ++i)
			{
				// Convert to local space to the body
				Vec3 r1Ls = inverseTransformBody1 * manifold.mRelativeContactPointsOn1[i];
				Vec3 r2Ls = inverseTransformBody2 * manifold.mRelativeContactPointsOn2[i];

				// Create new contact point
				ref CachedContactPoint cp = ref newManifold.mContactPoints[i];
				r1Ls.StoreFloat3(out cp.mPosition1);
				r2Ls.StoreFloat3(out cp.mPosition2);

				// Reset contact impulses, we haven't applied any
				cp.mNonPenetrationLambda = 0.0f;
			}

			newManifold.mFrictionLambda[0] = 0.0f;
			newManifold.mFrictionLambda[1] = 0.0f;
			newManifold.mAngularFrictionLambda = 0.0f;
		}

		// Store cached contact point in body pair cache
		ref CachedBodyPair cbp = ref *(CachedBodyPair*)bodyPairHandle;
		newManifold.mNextWithSameBodyPair = cbp.mFirstCachedManifold;
		cbp.mFirstCachedManifold = newManifoldHandle;
	}

	/// <summary>
	/// Read the velocities from the motion properties
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private static void sGetVelocities(MotionProperties motionProperties1, MotionProperties motionProperties2, out Vec3 linearVelocity1, out Vec3 angularVelocity1, out Vec3 linearVelocity2, out Vec3 angularVelocity2, EMotionType Type1, EMotionType Type2)
	{
		linearVelocity1 = default;
		angularVelocity1 = default;
		linearVelocity2 = default;
		angularVelocity2 = default;

		if (Type1 != EMotionType.Static)
		{
			linearVelocity1 = motionProperties1.GetLinearVelocity();
			angularVelocity1 = motionProperties1.GetAngularVelocity();
		}
		else
		{
#if DEBUG
			linearVelocity1 = Vec3.sNaN();
#endif
#if DEBUG
			angularVelocity1 = Vec3.sNaN();
#endif
		}

		if (Type2 != EMotionType.Static)
		{
			linearVelocity2 = motionProperties2.GetLinearVelocity();
			angularVelocity2 = motionProperties2.GetAngularVelocity();
		}
		else
		{
#if DEBUG
			linearVelocity2 = Vec3.sNaN();
#endif
#if DEBUG
			angularVelocity2 = Vec3.sNaN();
#endif
		}
	}

	/// <summary>
	/// Apply changed velocities to the motion properties
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private static void sSetVelocities(MotionProperties motionProperties1, MotionProperties motionProperties2, Vec3Arg linearVelocity1, Vec3Arg angularVelocity1, Vec3Arg linearVelocity2, Vec3Arg angularVelocity2, EMotionType Type1, EMotionType Type2)
	{
		if (Type1 == EMotionType.Dynamic)
		{
			motionProperties1.ApplyLinearVelocityStep(linearVelocity1);
			motionProperties1.ApplyAngularVelocityStep(angularVelocity1);
		}

		if (Type2 == EMotionType.Dynamic)
		{
			motionProperties2.ApplyLinearVelocityStep(linearVelocity2);
			motionProperties2.ApplyAngularVelocityStep(angularVelocity2);
		}
	}

	/// <summary>
	/// Internal helper function to warm start contact constraint. Templated to the motion type to reduce the amount of branches and calculations.
	/// </summary>
	private static void sWarmStartConstraint<Type1, Type2>(ref ContactConstraint ioConstraint, MotionProperties motionProperties1, MotionProperties motionProperties2, float warmStartImpulseRatio) where Type1 : struct, IMotionTypeArg where Type2 : struct, IMotionTypeArg
	{
		ref ContactConstraint constraint = ref ioConstraint;

		bool anyImpulseApplied = false;

		// Calculate tangents
		Vec3 t1, t2;
		constraint.GetTangents(out t1, out t2);

		// Get velocities
		Vec3 linearVelocity1, angularVelocity1, linearVelocity2, angularVelocity2;
		sGetVelocities(motionProperties1, motionProperties2, out linearVelocity1, out angularVelocity1, out linearVelocity2, out angularVelocity2, Type1.Value, Type2.Value);

		Vec3 wsNormal = constraint.GetWorldSpaceNormal();

		// Warm starting: Apply impulse from last frame
		if (constraint.mFrictionConstraint1.IsActive() && constraint.mFrictionConstraint1.WarmStart(ref linearVelocity1, ref angularVelocity1, ref linearVelocity2, ref angularVelocity2, constraint.mInvMass1, constraint.mInvMass2, t1, warmStartImpulseRatio, Type1.Value, Type2.Value))
			anyImpulseApplied = true;
		if (constraint.mFrictionConstraint2.IsActive() && constraint.mFrictionConstraint2.WarmStart(ref linearVelocity1, ref angularVelocity1, ref linearVelocity2, ref angularVelocity2, constraint.mInvMass1, constraint.mInvMass2, t2, warmStartImpulseRatio, Type1.Value, Type2.Value))
			anyImpulseApplied = true;
		if (constraint.mAngularFrictionConstraint.IsActive() && constraint.mAngularFrictionConstraint.WarmStart(ref angularVelocity1, ref angularVelocity2, warmStartImpulseRatio, Type1.Value, Type2.Value))
			anyImpulseApplied = true;

		// Port: count and inverse masses read once, points walked by reference (see sSolveVelocityConstraint)
		{
			float invMass1 = constraint.mInvMass1, invMass2 = constraint.mInvMass2;
			ref WorldContactPoint wcp = ref constraint.mContactPoints[0];
			for (uint32 i = 0, n = constraint.mNumContactPoints; i < n; ++i, wcp = ref Unsafe.Add(ref wcp, 1))
			{
				if (wcp.mNonPenetrationConstraint.WarmStart(ref linearVelocity1, ref angularVelocity1, ref linearVelocity2, ref angularVelocity2, invMass1, invMass2, wsNormal, warmStartImpulseRatio, Type1.Value, Type2.Value))
					anyImpulseApplied = true;
			}
		}

		// Apply changed velocities
		if (anyImpulseApplied)
			sSetVelocities(motionProperties1, motionProperties2, linearVelocity1, angularVelocity1, linearVelocity2, angularVelocity2, Type1.Value, Type2.Value);
	}

	/// <summary>
	/// Internal helper function to solve a single velocity constraint. Templated to the motion type to reduce the amount of branches and calculations.
	/// </summary>
	private static bool sSolveVelocityConstraint<Type1, Type2>(ref ContactConstraint ioConstraint, MotionProperties motionProperties1, MotionProperties motionProperties2) where Type1 : struct, IMotionTypeArg where Type2 : struct, IMotionTypeArg
	{
		ref ContactConstraint constraint = ref ioConstraint;

		bool anyImpulseApplied = false;

		// Calculate tangents
		Vec3 t1, t2;
		constraint.GetTangents(out t1, out t2);

		// Get velocities
		Vec3 linearVelocity1, angularVelocity1, linearVelocity2, angularVelocity2;
		sGetVelocities(motionProperties1, motionProperties2, out linearVelocity1, out angularVelocity1, out linearVelocity2, out angularVelocity2, Type1.Value, Type2.Value);

		bool linearFrictionActive = constraint.mFrictionConstraint1.IsActive() || constraint.mFrictionConstraint2.IsActive();
		bool angularFrictionActive = constraint.mAngularFrictionConstraint.IsActive();

		// Calculate max impulse that can be applied. Note that we're using the non-penetration impulse from the previous iteration here.
		// We do this because non-penetration is more important so is solved last (the last things that are solved in an iterative solver
		// contribute the most).
		float maxLinearLambda = 0.0f, maxAngularLambda = 0.0f;
		if (linearFrictionActive || angularFrictionActive)
		{
			// Port: walk the contact points with a reference instead of indexing them (no bounds check or address
			// computation per point), as the source's loop over its array does
			ref WorldContactPoint wcp = ref constraint.mContactPoints[0];
			for (uint32 i = 0, n = constraint.mNumContactPoints; i < n; ++i, wcp = ref Unsafe.Add(ref wcp, 1))
			{
				float lambda = wcp.mNonPenetrationConstraint.GetTotalLambda();
				maxLinearLambda += lambda;
				maxAngularLambda += wcp.mDistanceToFrictionCenter * lambda;
			}
			maxLinearLambda *= constraint.mCombinedFriction;
			maxAngularLambda *= constraint.mCombinedFriction;
		}

		// First apply friction constraint (non-penetration is more important than friction)
		if (linearFrictionActive)
		{
			// Calculate impulse to stop motion in tangential direction
			float lambda1 = constraint.mFrictionConstraint1.SolveVelocityConstraintGetTotalLambda(linearVelocity1, angularVelocity1, linearVelocity2, angularVelocity2, t1, Type1.Value, Type2.Value);
			float lambda2 = constraint.mFrictionConstraint2.SolveVelocityConstraintGetTotalLambda(linearVelocity1, angularVelocity1, linearVelocity2, angularVelocity2, t2, Type1.Value, Type2.Value);

			// If the total lambda that we will apply is too large, scale it back
			float totalLambdaSq = Square(lambda1) + Square(lambda2);
			if (totalLambdaSq > Square(maxLinearLambda) + FLT_MIN) // ensure total_lambda_sq > FLT_MIN to avoid division by zero in MulRSqrtApproximate
			{
				float scale = MulRSqrtApproximate(maxLinearLambda, totalLambdaSq);
				lambda1 *= scale;
				lambda2 *= scale;
			}

			// Apply the friction impulse
			if (constraint.mFrictionConstraint1.SolveVelocityConstraintApplyLambda(ref linearVelocity1, ref angularVelocity1, ref linearVelocity2, ref angularVelocity2, constraint.mInvMass1, constraint.mInvMass2, t1, lambda1, Type1.Value, Type2.Value))
				anyImpulseApplied = true;
			if (constraint.mFrictionConstraint2.SolveVelocityConstraintApplyLambda(ref linearVelocity1, ref angularVelocity1, ref linearVelocity2, ref angularVelocity2, constraint.mInvMass1, constraint.mInvMass2, t2, lambda2, Type1.Value, Type2.Value))
				anyImpulseApplied = true;
		}

		// Apply angular friction
		Vec3 wsNormal = constraint.GetWorldSpaceNormal();
		if (angularFrictionActive && constraint.mAngularFrictionConstraint.SolveVelocityConstraint(ref angularVelocity1, ref angularVelocity2, wsNormal, -maxAngularLambda, maxAngularLambda, Type1.Value, Type2.Value))
			anyImpulseApplied = true;

		// Then apply all non-penetration constraints
		// Port: the point count and the inverse masses are read once before the loop. The source reads them as members in the
		// loop and clang keeps them in registers; RyuJIT reloads them after every store of a total lambda into the constraint,
		// since it cannot tell the store does not alias them. The points are walked by reference (see above).
		{
			float invMass1 = constraint.mInvMass1, invMass2 = constraint.mInvMass2;
			ref WorldContactPoint wcp = ref constraint.mContactPoints[0];
			for (uint32 i = 0, n = constraint.mNumContactPoints; i < n; ++i, wcp = ref Unsafe.Add(ref wcp, 1))
			{
				// Calculate impulse
				float totalLambda = wcp.mNonPenetrationConstraint.SolveVelocityConstraintGetTotalLambda(linearVelocity1, angularVelocity1, linearVelocity2, angularVelocity2, wsNormal, Type1.Value, Type2.Value);

				// Contact constraints can only push and not pull
				// Port: scalar fmax (clang emits fcsel for the source's ternary; RyuJIT keeps a branch and does not if-convert in loops).
				// Differs from the ternary only for -0, which cannot occur: the sum is the previous lambda (never -0) plus a product.
				totalLambda = MathF.Max(totalLambda, 0.0f);

				// Apply impulse
				if (wcp.mNonPenetrationConstraint.SolveVelocityConstraintApplyLambda(ref linearVelocity1, ref angularVelocity1, ref linearVelocity2, ref angularVelocity2, invMass1, invMass2, wsNormal, totalLambda, Type1.Value, Type2.Value))
					anyImpulseApplied = true;
			}
		}

		if (!anyImpulseApplied)
			return false;

		sSetVelocities(motionProperties1, motionProperties2, linearVelocity1, angularVelocity1, linearVelocity2, angularVelocity2, Type1.Value, Type2.Value);
		return true;
	}

	/// <summary>
	/// Internal helper function to store lambdas applied during sSolveVelocityConstraint.
	/// </summary>
	private static unsafe void sStoreAppliedImpulses<Type1, Type2>(ref ContactConstraint ioConstraint, ref ManifoldCache manifoldCache) where Type1 : struct, IMotionTypeArg where Type2 : struct, IMotionTypeArg
	{
		ref ContactConstraint constraint = ref ioConstraint;
		ref CachedManifold cachedManifold = ref manifoldCache.FromHandle(constraint.mCachedManifoldHandle)->GetValue();

		for (uint32 i = 0; i < constraint.mNumContactPoints; ++i)
		{
			ref readonly WorldContactPoint wcp = ref constraint.mContactPoints[(int)i];
			ref CachedContactPoint ccp = ref cachedManifold.mContactPoints[(int)i];
			ccp.mNonPenetrationLambda = wcp.mNonPenetrationConstraint.GetTotalLambda();
		}

		cachedManifold.mFrictionLambda[0] = constraint.mFrictionConstraint1.GetTotalLambda();
		cachedManifold.mFrictionLambda[1] = constraint.mFrictionConstraint2.GetTotalLambda();
		cachedManifold.mAngularFrictionLambda = constraint.mAngularFrictionConstraint.GetTotalLambda();
	}

	/// <summary>
	/// Internal helper function to solve a single position constraint. Templated to the motion type to reduce the amount of branches and calculations.
	/// </summary>
	private static unsafe bool sSolvePositionConstraint<Type1, Type2>(ref ContactConstraint ioConstraint, Body body1, Body body2, in PhysicsSettings settings, in ManifoldCache manifoldCache) where Type1 : struct, IMotionTypeArg where Type2 : struct, IMotionTypeArg
	{
		ref ContactConstraint constraint = ref ioConstraint;
		ref CachedManifold cachedManifold = ref manifoldCache.FromHandle(constraint.mCachedManifoldHandle)->GetValue();

		// Get rotation
		Mat44 rotation1 = Mat44.sRotation(body1.GetRotation());
		Mat44 rotation2 = Mat44.sRotation(body2.GetRotation());

		Vec3 wsNormal = constraint.GetWorldSpaceNormal();

		Vec3 deltaCom = (Vec3)(body1.GetCenterOfMassPosition() - body2.GetCenterOfMassPosition());

		bool anyImpulseApplied = false;

		// Port: the point count, inverse masses, inertia scales and settings are read once and the points are walked by
		// reference (see sSolveVelocityConstraint)
		float invMass1 = constraint.mInvMass1, invMass2 = constraint.mInvMass2;
		float invInertiaScale1 = constraint.mInvInertiaScale1, invInertiaScale2 = constraint.mInvInertiaScale2;
		float penetrationSlop = settings.mPenetrationSlop, maxPenetration = settings.mMaxPenetrationDistance, baumgarte = settings.mBaumgarte;
		ref WorldContactPoint wcp = ref constraint.mContactPoints[0];
		ref CachedContactPoint ccp = ref cachedManifold.mContactPoints[0];
		for (uint32 i = 0, n = constraint.mNumContactPoints; i < n; ++i, wcp = ref Unsafe.Add(ref wcp, 1), ccp = ref Unsafe.Add(ref ccp, 1))
		{
			// Calculate new contact point positions in world space relative to center of mass (the bodies may have moved)
			Vec3 r1 = rotation1.Multiply3x3(Vec3.sLoadFloat3Unsafe(ccp.mPosition1));
			Vec3 r2 = rotation2.Multiply3x3(Vec3.sLoadFloat3Unsafe(ccp.mPosition2));

			// Calculate separation along the normal (negative if interpenetrating)
			// Allow a little penetration by default (PhysicsSettings::mPenetrationSlop) to avoid jittering between contact/no-contact which wipes out the contact cache and warm start impulses
			// Clamp penetration to a max PhysicsSettings::mMaxPenetrationDistance so that we don't apply a huge impulse if we're penetrating a lot
			// Port: the source's max(x, -max_penetration) with x computed once
			float separation = (r2 - r1 - deltaCom).Dot(wsNormal) + penetrationSlop;
			separation = separation < -maxPenetration ? -maxPenetration : separation;

			// Only enforce constraint when separation < 0 (otherwise we're apart)
			if (separation < 0.0f)
			{
				// Calculate scaled inertia
				Mat44 invI1;
				if (Type1.Value == EMotionType.Dynamic)
					invI1 = body1.GetMotionPropertiesUnchecked().GetScaledInverseInertiaForRotationInlined(rotation1, invInertiaScale1);
				else
					invI1 = Mat44.sZero();

				Mat44 invI2;
				if (Type2.Value == EMotionType.Dynamic)
					invI2 = body2.GetMotionPropertiesUnchecked().GetScaledInverseInertiaForRotationInlined(rotation2, invInertiaScale2);
				else
					invI2 = Mat44.sZero();

				// Update constraint properties (bodies may have moved)
				wcp.mNonPenetrationConstraint.CalculateConstraintProperties(invMass1, invI1, r1, invMass2, invI2, r2, wsNormal, Type1.Value, Type2.Value);

				// Solve position errors
				if (wcp.mNonPenetrationConstraint.SolvePositionConstraint(body1, invMass1, body2, invMass2, wsNormal, separation, baumgarte, Type1.Value, Type2.Value))
					anyImpulseApplied = true;
			}
		}

		return anyImpulseApplied;
	}

	/// <summary>
	/// The main physics settings instance
	/// </summary>
	// The source holds a const reference to PhysicsSystem::mPhysicsSettings; this is a copy, kept equal to it by SetPhysicsSettings, which PhysicsSystem::SetPhysicsSettings calls
	private PhysicsSettings _physicsSettings;

	/// <summary>
	/// Listener that is notified whenever a contact point between two bodies is added/updated/removed
	/// </summary>
	private ContactListener? _contactListener = null;

	/// <summary>
	/// Functions that are used to combine friction and restitution of 2 bodies
	/// </summary>
	private static float mCombineFriction_Lambda(Body body1, in SubShapeID subShapeID1, Body body2, in SubShapeID subShapeID2) => Sqrt(body1.GetFriction() * body2.GetFriction());
	private static float mCombineRestitution_Lambda(Body body1, in SubShapeID subShapeID1, Body body2, in SubShapeID subShapeID2) => (body1.GetRestitution() < body2.GetRestitution() ? body2.GetRestitution() : body1.GetRestitution());
	private unsafe delegate*<Body, in SubShapeID, Body, in SubShapeID, float> _combineFriction = &mCombineFriction_Lambda;
	private unsafe delegate*<Body, in SubShapeID, Body, in SubShapeID, float> _combineRestitution = &mCombineRestitution_Lambda;

	/// <summary>
	/// The constraints that were added this frame
	/// </summary>
	// Cast to ContactConstraint<MotionType1, MotionType2> depending on the motion types of the bodies in the constraint
	// Port: the source's uint8 *, each constraint only occupies its used contact points
	private unsafe byte* _constraints = null;

	/// <summary>
	/// The constraint that starts at the given byte offset in the constraint buffer
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private static unsafe ref ContactConstraint sConstraintAt(byte* constraints, uint32 offset) => ref Unsafe.AsRef<ContactConstraint>(constraints + offset);

	/// <summary>
	/// The first element of the array of bodies, indexed by BodyID::GetIndex. Port: replaces the Body pointers of the source's constraints, see ContactConstraint.
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private ref Body GetBodiesBase() => ref MemoryMarshal.GetReference(CollectionsMarshal.AsSpan(_updateContext.mBodyManager.GetBodies()));

	/// <summary>
	/// Maps from constraint index to offset in mConstraints
	/// </summary>
	private unsafe uint32* _constraintIdxToOffset = null;
	private uint32 _maxConstraints = 0;
	private uint64 _numConstraintsAndNextConstraintOffset = 0; // Lower 32 bits: number of constraints, upper 32 bits next constraint offset

	/// <summary>
	/// Context used for this physics update
	/// </summary>
	private PhysicsUpdateContext _updateContext;

	// The lambda of SortContacts, as a struct so that QuickSort is compiled for it (see ILess)
	private readonly struct SortContacts_Less : ILess<uint32>
	{
		private readonly unsafe byte* _constraints;
		public unsafe SortContacts_Less(byte* constraints) { _constraints = constraints; }

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public unsafe bool Invoke(uint32 inLHS, uint32 inRHS)
		{
			ref ContactConstraint lhs = ref sConstraintAt(_constraints, inLHS);
			ref ContactConstraint rhs = ref sConstraintAt(_constraints, inRHS);

			// Most of the time the sort key will be different so we sort on that
			if (lhs.mSortKey != rhs.mSortKey)
				return lhs.mSortKey < rhs.mSortKey;

			// If they're equal we use the IDs of body 1 to order
			// Port: bodies are equal if their IDs are, so the IDs are compared directly
			if (lhs.mBodyID1 != rhs.mBodyID1)
				return lhs.mBodyID1 < rhs.mBodyID1;

			// If they're still equal we use the IDs of body 2 to order
			if (lhs.mBodyID2 != rhs.mBodyID2)
				return lhs.mBodyID2 < rhs.mBodyID2;

			JPH.Assert(inLHS == inRHS, "Hash collision, ordering will be inconsistent");
			return false;
		}
	}
}
