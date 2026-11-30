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
	public ContactConstraintManager(in PhysicsSettings inPhysicsSettings)
	{
		mPhysicsSettings = inPhysicsSettings;

#if JPH_ENABLE_ASSERTS
		// For the first frame mark this empty buffer as finalized
		mCache[mCacheWriteIdx ^ 1].Finalize();
#endif
	}

	// Not in the source: the source reads PhysicsSystem::mPhysicsSettings through a reference, a C# class cannot hold a reference to a struct field of another object, so PhysicsSystem::SetPhysicsSettings passes the new settings here
	internal void SetPhysicsSettings(in PhysicsSettings inPhysicsSettings)
	{
		mPhysicsSettings = inPhysicsSettings;
	}

	public unsafe void Dispose()
	{
		JPH.Assert(mConstraints == null);
		JPH.Assert(mConstraintIdxToOffset == null);
	}

	/// <summary>
	/// Initialize the system.
	/// @param inMaxBodyPairs Maximum amount of body pairs to process (anything else will fall through the world), this number should generally be much higher than the max amount of contact points as there will be lots of bodies close that are not actually touching
	/// @param inMaxContactConstraints Maximum amount of contact constraints to process (anything else will fall through the world)
	/// </summary>
	public void Init(uint inMaxBodyPairs, uint inMaxContactConstraints)
	{
		// Limit the number of constraints so that the allocation size fits in an unsigned integer
		mMaxConstraints = (cMaxContactConstraintsLimit < inMaxContactConstraints ? cMaxContactConstraintsLimit : inMaxContactConstraints);
		JPH.Assert(mMaxConstraints == inMaxContactConstraints, "Cannot support this many contact constraints!");
		mMaxConstraints = (mMaxConstraints < 4u ? 4u : mMaxConstraints); // Because our hash map requires at least 4 buckets, we need to have a minimum number of constraints

		// Calculate worst case cache usage
		uint cMaxManifoldSizePerConstraint = (uint)(Unsafe.SizeOf<LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue>() + CachedManifold.sGetRequiredExtraSize(MaxContactPoints));
		// static_assert(cMaxManifoldSizePerConstraint < cMaxConstraintSize); // If not true, then the next line can overflow
		uint cached_manifolds_size = mMaxConstraints * cMaxManifoldSizePerConstraint;

		// Init the caches
		mCache[0].Init(inMaxBodyPairs, mMaxConstraints, cached_manifolds_size);
		mCache[1].Init(inMaxBodyPairs, mMaxConstraints, cached_manifolds_size);
	}

	/// <summary>
	/// Listener that is notified whenever a contact point between two bodies is added/updated/removed
	/// </summary>
	public void SetContactListener(ContactListener? inListener)						{ mContactListener = inListener; }
	public ContactListener? GetContactListener()										{ return mContactListener; }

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
	public unsafe void SetCombineFriction(delegate*<Body, in SubShapeID, Body, in SubShapeID, float> inCombineFriction)				{ mCombineFriction = inCombineFriction; }
	public unsafe delegate*<Body, in SubShapeID, Body, in SubShapeID, float> GetCombineFriction()											{ return mCombineFriction; }

	/// <summary>
	/// Set the function that combines the restitution of two bodies and returns it
	/// Default method is max(restitution1, restitution1)
	/// </summary>
	public unsafe void SetCombineRestitution(delegate*<Body, in SubShapeID, Body, in SubShapeID, float> inCombineRestitution)			{ mCombineRestitution = inCombineRestitution; }
	public unsafe delegate*<Body, in SubShapeID, Body, in SubShapeID, float> GetCombineRestitution()										{ return mCombineRestitution; }

	/// <summary>
	/// Get the max number of contact constraints that are allowed
	/// </summary>
	public uint32 GetMaxConstraints()											{ return mMaxConstraints; }

	/// <summary>
	/// Check with the listener if inBody1 and inBody2 could collide, returns false if not
	/// </summary>
	public ValidateResult ValidateContactPoint(Body inBody1, Body inBody2, RVec3Arg inBaseOffset, in CollideShapeResult inCollisionResult)
	{
		if (mContactListener == null)
			return ValidateResult.AcceptAllContactsForThisBodyPair;

		return mContactListener.OnContactValidate(inBody1, inBody2, inBaseOffset, inCollisionResult);
	}

	/// <summary>
	/// Sets up the constraint buffer. Should be called before starting collision detection.
	/// </summary>
	public unsafe void PrepareConstraintBuffer(PhysicsUpdateContext inContext)
	{
		// Store context
		mUpdateContext = inContext;

		// Store read / write cache
		mReadCache = mCacheWriteIdx ^ 1;
		mWriteCache = mCacheWriteIdx;

		// Allocate temporary constraint buffer
		JPH.Assert(mConstraints == null);
		// Port: the constraints hold BodyIDs, not Body references (see ContactConstraint), so the buffer can come from the TempAllocator like the source's
		mConstraints = (byte*)inContext.mTempAllocator.Allocate(mMaxConstraints * cMaxConstraintSize);
		JPH.Assert(mConstraintIdxToOffset == null);
		mConstraintIdxToOffset = (uint32*)inContext.mTempAllocator.Allocate(mMaxConstraints * sizeof(uint32));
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
		public ContactAllocator(LFHMAllocator inAllocator, uint32 inBlockSize) : base(inAllocator, inBlockSize)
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
	public ContactAllocator GetContactAllocator()												{ return mCache[mCacheWriteIdx].GetContactAllocator(); }

	/// <summary>
	/// Check if the contact points from the previous frame are reusable and if so copy them.
	/// When the cache was usable and the pair has been handled: outPairHandled = true.
	/// </summary>
	// using DispatchFunc = void (ContactConstraintManager::*)(ContactAllocator &, Body &, Body &, const CachedBodyPair &, CachedBodyPair &);
	private unsafe delegate void GetContactsFromCache_DispatchFunc(ContactConstraintManager inThis, ContactAllocator ioContactAllocator, Body ioBody1, Body ioBody2, in CachedBodyPair inCachedBodyPair, ref CachedBodyPair outCachedBodyPair);

	// Build dispatch table
	// Note: Non-dynamic vs non-dynamic can happen in this case due to one body being a sensor, so we need to have an extended table here
	private static readonly GetContactsFromCache_DispatchFunc[] GetContactsFromCache_table = [
		null, // Static vs static doesn't exist
		(inThis, ioContactAllocator, ioBody1, ioBody2, in inCachedBodyPair, ref outCachedBodyPair) => inThis.TemplatedGetContactsFromCache<MotionTypeStatic, MotionTypeKinematic>(ioContactAllocator, ioBody1, ioBody2, inCachedBodyPair, ref outCachedBodyPair),
		(inThis, ioContactAllocator, ioBody1, ioBody2, in inCachedBodyPair, ref outCachedBodyPair) => inThis.TemplatedGetContactsFromCache<MotionTypeStatic, MotionTypeDynamic>(ioContactAllocator, ioBody1, ioBody2, inCachedBodyPair, ref outCachedBodyPair),
		(inThis, ioContactAllocator, ioBody1, ioBody2, in inCachedBodyPair, ref outCachedBodyPair) => inThis.TemplatedGetContactsFromCache<MotionTypeKinematic, MotionTypeStatic>(ioContactAllocator, ioBody1, ioBody2, inCachedBodyPair, ref outCachedBodyPair),
		(inThis, ioContactAllocator, ioBody1, ioBody2, in inCachedBodyPair, ref outCachedBodyPair) => inThis.TemplatedGetContactsFromCache<MotionTypeKinematic, MotionTypeKinematic>(ioContactAllocator, ioBody1, ioBody2, inCachedBodyPair, ref outCachedBodyPair),
		(inThis, ioContactAllocator, ioBody1, ioBody2, in inCachedBodyPair, ref outCachedBodyPair) => inThis.TemplatedGetContactsFromCache<MotionTypeKinematic, MotionTypeDynamic>(ioContactAllocator, ioBody1, ioBody2, inCachedBodyPair, ref outCachedBodyPair),
		(inThis, ioContactAllocator, ioBody1, ioBody2, in inCachedBodyPair, ref outCachedBodyPair) => inThis.TemplatedGetContactsFromCache<MotionTypeDynamic, MotionTypeStatic>(ioContactAllocator, ioBody1, ioBody2, inCachedBodyPair, ref outCachedBodyPair),
		(inThis, ioContactAllocator, ioBody1, ioBody2, in inCachedBodyPair, ref outCachedBodyPair) => inThis.TemplatedGetContactsFromCache<MotionTypeDynamic, MotionTypeKinematic>(ioContactAllocator, ioBody1, ioBody2, inCachedBodyPair, ref outCachedBodyPair),
		(inThis, ioContactAllocator, ioBody1, ioBody2, in inCachedBodyPair, ref outCachedBodyPair) => inThis.TemplatedGetContactsFromCache<MotionTypeDynamic, MotionTypeDynamic>(ioContactAllocator, ioBody1, ioBody2, inCachedBodyPair, ref outCachedBodyPair)
	];

	public unsafe void GetContactsFromCache(ContactAllocator ioContactAllocator, Body inBody1, Body inBody2, out bool outPairHandled)
	{
		// Start with not handled
		outPairHandled = false;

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
		BodyPair body_pair_key = new BodyPair(body1.GetID(), body2.GetID());
		uint64 body_pair_hash = body_pair_key.GetHash();
		LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValue* kv = mCache[mReadCache].Find(body_pair_key, body_pair_hash);
		if (kv == null)
			return;
		ref CachedBodyPair input_cbp = ref kv->GetValue();

		// Get relative translation
		Quat inv_r1 = body1.GetRotation().Conjugated();
		Vec3 delta_position = inv_r1 * (Vec3)(body2.GetCenterOfMassPosition() - body1.GetCenterOfMassPosition());

		// Get old position delta
		Vec3 old_delta_position = Vec3.sLoadFloat3Unsafe(input_cbp.mDeltaPosition);

		// Check if bodies are still roughly in the same relative position
		if ((delta_position - old_delta_position).LengthSq() > mPhysicsSettings.mBodyPairCacheMaxDeltaPositionSq)
			return;

		// Determine relative orientation
		Quat delta_rotation = inv_r1 * body2.GetRotation();

		// Reconstruct old quaternion delta
		Quat old_delta_rotation = Quat.sLoadFloat3Unsafe(input_cbp.mDeltaRotation);

		// Check if bodies are still roughly in the same relative orientation
		// The delta between 2 quaternions p and q is: p q^* = [rotation_axis * sin(angle / 2), cos(angle / 2)]
		// From the W component we can extract the angle: cos(angle / 2) = px * qx + py * qy + pz * qz + pw * qw = p . q
		// Since we want to abort if the rotation is smaller than -angle or bigger than angle, we can write the comparison as |p . q| < cos(angle / 2)
		if (MathF.Abs(delta_rotation.Dot(old_delta_rotation)) < mPhysicsSettings.mBodyPairCacheCosMaxDeltaRotationDiv2)
			return;

		// The cache is valid, return that we've handled this body pair
		outPairHandled = true;

		// Copy the cached body pair to this frame
		LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValue* output_bp_kv = mCache[mWriteCache].Create(ioContactAllocator, body_pair_key, body_pair_hash);
		if (output_bp_kv == null)
			return; // Out of cache space
		ref CachedBodyPair output_cbp = ref output_bp_kv->GetValue();
		output_cbp = input_cbp;

		// If there were no contacts, we have handled the contact
		if (input_cbp.mFirstCachedManifold == LockFreeHashMap<SubShapeIDPair, CachedManifold>.cInvalidHandle)
			return;

		// Dispatch to the correct templated form
		GetContactsFromCache_table[(int)body1.GetMotionType() * 3 + (int)body2.GetMotionType()](this, ioContactAllocator, body1, body2, input_cbp, ref output_cbp);
	}

	/// <summary>
	/// Handle used to keep track of the current body pair
	/// </summary>
	// using BodyPairHandle = void *;

	/// <summary>
	/// Create a handle for a colliding body pair so that contact constraints can be added between them.
	/// Needs to be called once per body pair per frame before calling AddContactConstraint.
	/// </summary>
	public unsafe void* AddBodyPair(ContactAllocator ioContactAllocator, Body inBody1, Body inBody2)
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
		BodyPair body_pair_key = new BodyPair(body1.GetID(), body2.GetID());
		uint64 body_pair_hash = body_pair_key.GetHash();
		LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValue* body_pair_kv = mCache[mWriteCache].Create(ioContactAllocator, body_pair_key, body_pair_hash);
		if (body_pair_kv == null)
			return null; // Out of cache space
		ref CachedBodyPair cbp = ref body_pair_kv->GetValue();
		cbp.mFirstCachedManifold = LockFreeHashMap<SubShapeIDPair, CachedManifold>.cInvalidHandle;

		// Get relative translation
		Quat inv_r1 = body1.GetRotation().Conjugated();
		Vec3 delta_position = inv_r1 * (Vec3)(body2.GetCenterOfMassPosition() - body1.GetCenterOfMassPosition());

		// Store it
		delta_position.StoreFloat3(out cbp.mDeltaPosition);

		// Determine relative orientation
		Quat delta_rotation = inv_r1 * body2.GetRotation();

		// Store it
		delta_rotation.StoreFloat3(out cbp.mDeltaRotation);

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
	private unsafe delegate void AddContactConstraint_DispatchFunc(ContactConstraintManager inThis, ContactAllocator ioContactAllocator, ref bool ioActivateAndLinkBodies, void* inBodyPairHandle, Body ioBody1, Body ioBody2, in ContactManifold inManifold);

	// Build dispatch table
	// Note: Non-dynamic vs non-dynamic can happen in this case due to one body being a sensor, so we need to have an extended table here
	private static unsafe readonly AddContactConstraint_DispatchFunc[] AddContactConstraint_table = [
		null, // Static vs static doesn't exist
		(inThis, ioContactAllocator, ref ioActivateAndLinkBodies, inBodyPairHandle, ioBody1, ioBody2, in inManifold) => inThis.TemplatedAddContactConstraint<MotionTypeStatic, MotionTypeKinematic>(ioContactAllocator, ref ioActivateAndLinkBodies, inBodyPairHandle, ioBody1, ioBody2, inManifold),
		(inThis, ioContactAllocator, ref ioActivateAndLinkBodies, inBodyPairHandle, ioBody1, ioBody2, in inManifold) => inThis.TemplatedAddContactConstraint<MotionTypeStatic, MotionTypeDynamic>(ioContactAllocator, ref ioActivateAndLinkBodies, inBodyPairHandle, ioBody1, ioBody2, inManifold),
		(inThis, ioContactAllocator, ref ioActivateAndLinkBodies, inBodyPairHandle, ioBody1, ioBody2, in inManifold) => inThis.TemplatedAddContactConstraint<MotionTypeKinematic, MotionTypeStatic>(ioContactAllocator, ref ioActivateAndLinkBodies, inBodyPairHandle, ioBody1, ioBody2, inManifold),
		(inThis, ioContactAllocator, ref ioActivateAndLinkBodies, inBodyPairHandle, ioBody1, ioBody2, in inManifold) => inThis.TemplatedAddContactConstraint<MotionTypeKinematic, MotionTypeKinematic>(ioContactAllocator, ref ioActivateAndLinkBodies, inBodyPairHandle, ioBody1, ioBody2, inManifold),
		(inThis, ioContactAllocator, ref ioActivateAndLinkBodies, inBodyPairHandle, ioBody1, ioBody2, in inManifold) => inThis.TemplatedAddContactConstraint<MotionTypeKinematic, MotionTypeDynamic>(ioContactAllocator, ref ioActivateAndLinkBodies, inBodyPairHandle, ioBody1, ioBody2, inManifold),
		(inThis, ioContactAllocator, ref ioActivateAndLinkBodies, inBodyPairHandle, ioBody1, ioBody2, in inManifold) => inThis.TemplatedAddContactConstraint<MotionTypeDynamic, MotionTypeStatic>(ioContactAllocator, ref ioActivateAndLinkBodies, inBodyPairHandle, ioBody1, ioBody2, inManifold),
		(inThis, ioContactAllocator, ref ioActivateAndLinkBodies, inBodyPairHandle, ioBody1, ioBody2, in inManifold) => inThis.TemplatedAddContactConstraint<MotionTypeDynamic, MotionTypeKinematic>(ioContactAllocator, ref ioActivateAndLinkBodies, inBodyPairHandle, ioBody1, ioBody2, inManifold),
		(inThis, ioContactAllocator, ref ioActivateAndLinkBodies, inBodyPairHandle, ioBody1, ioBody2, in inManifold) => inThis.TemplatedAddContactConstraint<MotionTypeDynamic, MotionTypeDynamic>(ioContactAllocator, ref ioActivateAndLinkBodies, inBodyPairHandle, ioBody1, ioBody2, inManifold)
	];

	// Perf: locals are not zeroed on entry; every local is written before it is read and none is stackalloc
	[System.Runtime.CompilerServices.SkipLocalsInit]
	public unsafe void AddContactConstraint(ContactAllocator ioContactAllocator, ref bool ioActivateAndLinkBodies, void* inBodyPair, Body inBody1, Body inBody2, in ContactManifold inManifold)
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
		AddContactConstraint_table[(int)body1.GetMotionType() * 3 + (int)body2.GetMotionType()](this, ioContactAllocator, ref ioActivateAndLinkBodies, inBodyPair, body1, body2, manifold);
	}

	/// <summary>
	/// Finalizes the contact cache, the contact cache that was generated during the calls to AddContactConstraint in this update
	/// will be used from now on to read from. After finalizing the contact cache, the contact removed callbacks will be called.
	/// inExpectedNumBodyPairs / inExpectedNumManifolds are the amount of body pairs / manifolds found in the previous step and is
	/// used to determine the amount of buckets the contact cache hash map will use in the next update.
	/// </summary>
	public void FinalizeContactCacheAndCallContactPointRemovedCallbacks(uint inExpectedNumBodyPairs, uint inExpectedNumManifolds)
	{
#if JPH_ENABLE_ASSERTS
		// Mark cache as finalized
		ref ManifoldCache old_write_cache = ref mCache[mCacheWriteIdx];
		old_write_cache.Finalize();

		// Check that the count of body pairs and manifolds that we tracked outside of the cache (to avoid contention on an atomic) is correct
		JPH.Assert(old_write_cache.GetNumBodyPairs() == inExpectedNumBodyPairs);
		JPH.Assert(old_write_cache.GetNumManifolds() == inExpectedNumManifolds);
#endif

		// Buffers are now complete, make write buffer the read buffer
		mCacheWriteIdx ^= 1;

		// Get the old read cache / new write cache
		ref ManifoldCache old_read_cache = ref mCache[mCacheWriteIdx];

		// Call the contact point removal callbacks
		if (mContactListener != null)
			old_read_cache.ContactPointRemovedCallbacks(mContactListener);

		// We're done with the old read cache now
		old_read_cache.Clear();

		// Use the amount of contacts from the last iteration to determine the amount of buckets to use in the hash map for the next iteration
		old_read_cache.Prepare(inExpectedNumBodyPairs, inExpectedNumManifolds);
	}

	/// <summary>
	/// Check if 2 bodies were in contact during the last simulation step. Since contacts are only detected between active bodies, at least one of the bodies must be active.
	/// Uses the read collision cache to determine if 2 bodies are in contact.
	/// </summary>
	public unsafe bool WereBodiesInContact(in BodyID inBody1ID, in BodyID inBody2ID)
	{
		// The body pair needs to be in the cache and it needs to have a manifold (otherwise it's just a record indicating that there are no collisions)
		ref readonly ManifoldCache read_cache = ref mCache[mCacheWriteIdx ^ 1];
		BodyPair key = new BodyPair();
		if (inBody1ID < inBody2ID)
			key = new BodyPair(inBody1ID, inBody2ID);
		else
			key = new BodyPair(inBody2ID, inBody1ID);
		uint64 key_hash = key.GetHash();
		LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValue* kv = read_cache.Find(key, key_hash);
		return kv != null && kv->GetValue().mFirstCachedManifold != LockFreeHashMap<SubShapeIDPair, CachedManifold>.cInvalidHandle;
	}

	/// <summary>
	/// Get the number of contact constraints that were found
	/// </summary>
	public uint32 GetNumConstraints()
	{
		uint32 num_constraints = (uint32)Volatile.Read(ref mNumConstraintsAndNextConstraintOffset);
		return (mMaxConstraints < num_constraints ? mMaxConstraints : num_constraints);
	}

	/// <summary>
	/// Update constraint indices to constraint offsets
	/// </summary>
	public unsafe void ConstraintIdxToConstraintOffset(Span<uint32> ioConstraintIdxBegin)
	{
		for (int i = 0; i < ioConstraintIdxBegin.Length; ++i)
			ioConstraintIdxBegin[i] = mConstraintIdxToOffset[ioConstraintIdxBegin[i]];
	}

	/// <summary>
	/// Sort contact constraints deterministically
	/// </summary>
	public unsafe void SortContacts(Span<uint32> ioConstraintOffsetBegin)
	{
		QuickSort(ioConstraintOffsetBegin, 0, ioConstraintOffsetBegin.Length, new SortContacts_Less(mConstraints));
	}

	/// <summary>
	/// Get the affected bodies for a given constraint
	/// </summary>
	public unsafe void GetAffectedBodies(uint32 inConstraintOffset, out Body outBody1, out Body outBody2)
	{
		ref ContactConstraint constraint = ref sConstraintAt(mConstraints, inConstraintOffset);
		ref Body bodies = ref GetBodiesBase();
		outBody1 = Unsafe.Add(ref bodies, (int)constraint.mBodyID1.GetIndex());
		outBody2 = Unsafe.Add(ref bodies, (int)constraint.mBodyID2.GetIndex());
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

	public unsafe void WarmStartVelocityConstraints<MotionPropertiesCallback>(ReadOnlySpan<uint32> inConstraintOffsetBegin, float inWarmStartImpulseRatio, ref MotionPropertiesCallback ioCallback) where MotionPropertiesCallback : struct, IMotionPropertiesCallback
	{
		if (inConstraintOffsetBegin.Length <= 0)
			return;

		ref Body bodies = ref GetBodiesBase();
		// Port: the offsets are read through a reference: the loop is guarded by the length, as the source's pointer loop is unchecked.
		ref uint32 offsets = ref MemoryMarshal.GetReference(inConstraintOffsetBegin);
		ref ContactConstraint next_constraint = ref sConstraintAt(mConstraints, offsets);
		// Port: the dispatch table is read once, so the loop has no static base lookup or reload per constraint.
		var dispatch_table = WarmStartVelocityConstraints_table;
		uint prefetched = 0;
		for (int next_constraint_offset = 1; !Unsafe.IsNullRef(ref next_constraint); ++next_constraint_offset)
		{
			ref ContactConstraint constraint = ref next_constraint;
			if (next_constraint_offset < inConstraintOffsetBegin.Length)
			{
				next_constraint = ref sConstraintAt(mConstraints, Unsafe.Add(ref offsets, next_constraint_offset));
				prefetched += PrefetchL1(next_constraint);
			}
			else
				next_constraint = ref Unsafe.NullRef<ContactConstraint>();

			// Dispatch to the correct templated form
			Body body1 = Unsafe.Add(ref bodies, (int)constraint.mBodyID1.GetIndex());
			Body body2 = Unsafe.Add(ref bodies, (int)constraint.mBodyID2.GetIndex());
			MotionProperties motion_properties1 = body1.GetMotionPropertiesUnchecked();
			MotionProperties motion_properties2 = body2.GetMotionPropertiesUnchecked();
			dispatch_table[(int)body1.GetMotionType() * 3 + (int)body2.GetMotionType()](ref constraint, motion_properties1, motion_properties2, inWarmStartImpulseRatio);

			// Call callbacks
			if (body1.IsDynamic())
				ioCallback.Invoke(motion_properties1);
			if (body2.IsDynamic())
				ioCallback.Invoke(motion_properties2);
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

	public unsafe bool SolveVelocityConstraints(ReadOnlySpan<uint32> inConstraintOffsetBegin)
	{
		if (inConstraintOffsetBegin.Length <= 0)
			return false;

		bool any_impulse_applied = false;

		ref Body bodies = ref GetBodiesBase();
		// Port: the offsets are read through a reference: the loop is guarded by the length, as the source's pointer loop is unchecked.
		ref uint32 offsets = ref MemoryMarshal.GetReference(inConstraintOffsetBegin);
		ref ContactConstraint next_constraint = ref sConstraintAt(mConstraints, offsets);
		// Port: the dispatch table is read once, so the loop has no static base lookup or reload per constraint.
		var dispatch_table = SolveVelocityConstraints_table;
		uint prefetched = 0;
		for (int next_constraint_offset = 1; !Unsafe.IsNullRef(ref next_constraint); ++next_constraint_offset)
		{
			ref ContactConstraint constraint = ref next_constraint;
			if (next_constraint_offset < inConstraintOffsetBegin.Length)
			{
				next_constraint = ref sConstraintAt(mConstraints, Unsafe.Add(ref offsets, next_constraint_offset));
				prefetched += PrefetchL1(next_constraint);
			}
			else
				next_constraint = ref Unsafe.NullRef<ContactConstraint>();

			// Dispatch to the correct templated form
			Body body1 = Unsafe.Add(ref bodies, (int)constraint.mBodyID1.GetIndex());
			Body body2 = Unsafe.Add(ref bodies, (int)constraint.mBodyID2.GetIndex());
			any_impulse_applied |= dispatch_table[(int)body1.GetMotionType() * 3 + (int)body2.GetMotionType()](ref constraint, body1.GetMotionPropertiesUnchecked(), body2.GetMotionPropertiesUnchecked());
		}
		sKeepPrefetches = prefetched; // Port: keeps the prefetch loads, see PrefetchL1

		return any_impulse_applied;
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

	public unsafe void StoreAppliedImpulses(ReadOnlySpan<uint32> inConstraintOffsetBegin)
	{
		if (inConstraintOffsetBegin.Length <= 0)
			return;

		// Copy back total applied impulse to cache for the next frame
		ref Body bodies = ref GetBodiesBase();
		// Port: the offsets are read through a reference: the loop is guarded by the length, as the source's pointer loop is unchecked.
		ref uint32 offsets = ref MemoryMarshal.GetReference(inConstraintOffsetBegin);
		ref ContactConstraint next_constraint = ref sConstraintAt(mConstraints, offsets);
		// Port: the dispatch table is read once, so the loop has no static base lookup or reload per constraint.
		var dispatch_table = StoreAppliedImpulses_table;
		// Port: the write cache is the same for every constraint, so it is looked up once.
		ref ManifoldCache cache = ref mCache[mWriteCache];
		uint prefetched = 0;
		for (int next_constraint_offset = 1; !Unsafe.IsNullRef(ref next_constraint); ++next_constraint_offset)
		{
			ref ContactConstraint constraint = ref next_constraint;
			if (next_constraint_offset < inConstraintOffsetBegin.Length)
			{
				next_constraint = ref sConstraintAt(mConstraints, Unsafe.Add(ref offsets, next_constraint_offset));
				prefetched += PrefetchL1(next_constraint);
			}
			else
				next_constraint = ref Unsafe.NullRef<ContactConstraint>();

			// Dispatch to the correct templated form
			dispatch_table[(int)Unsafe.Add(ref bodies, (int)constraint.mBodyID1.GetIndex()).GetMotionType() * 3 + (int)Unsafe.Add(ref bodies, (int)constraint.mBodyID2.GetIndex()).GetMotionType()](ref constraint, ref cache);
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

	public unsafe bool SolvePositionConstraints(ReadOnlySpan<uint32> inConstraintOffsetBegin)
	{
		if (inConstraintOffsetBegin.Length <= 0)
			return false;

		bool any_impulse_applied = false;

		ref Body bodies = ref GetBodiesBase();
		// Port: the offsets are read through a reference: the loop is guarded by the length, as the source's pointer loop is unchecked.
		ref uint32 offsets = ref MemoryMarshal.GetReference(inConstraintOffsetBegin);
		ref ContactConstraint next_constraint = ref sConstraintAt(mConstraints, offsets);
		// Port: the dispatch table is read once, so the loop has no static base lookup or reload per constraint.
		var dispatch_table = SolvePositionConstraints_table;
		// Port: the write cache is the same for every constraint, so it is looked up once.
		ref ManifoldCache cache = ref mCache[mWriteCache];
		uint prefetched = 0;
		for (int next_constraint_offset = 1; !Unsafe.IsNullRef(ref next_constraint); ++next_constraint_offset)
		{
			ref ContactConstraint constraint = ref next_constraint;
			if (next_constraint_offset < inConstraintOffsetBegin.Length)
			{
				next_constraint = ref sConstraintAt(mConstraints, Unsafe.Add(ref offsets, next_constraint_offset));
				prefetched += PrefetchL1(next_constraint);
			}
			else
				next_constraint = ref Unsafe.NullRef<ContactConstraint>();

			// Fetch bodies
			Body body1 = Unsafe.Add(ref bodies, (int)constraint.mBodyID1.GetIndex());
			Body body2 = Unsafe.Add(ref bodies, (int)constraint.mBodyID2.GetIndex());

			// Dispatch to the correct templated form
			any_impulse_applied |= dispatch_table[(int)body1.GetMotionType() * 3 + (int)body2.GetMotionType()](ref constraint, body1, body2, mPhysicsSettings, cache);
		}
		sKeepPrefetches = prefetched; // Port: keeps the prefetch loads, see PrefetchL1

		return any_impulse_applied;
	}

	/// <summary>
	/// Recycle the constraint buffer. Should be called between collision simulation steps.
	/// </summary>
	public unsafe void RecycleConstraintBuffer()
	{
		// Reset constraint array
		Volatile.Write(ref mNumConstraintsAndNextConstraintOffset, 0);

		// Store read / write cache
		mReadCache = mCacheWriteIdx ^ 1;
		mWriteCache = mCacheWriteIdx;
	}

	/// <summary>
	/// Terminate the constraint buffer. Should be called after simulation ends.
	/// </summary>
	public unsafe void FinishConstraintBuffer()
	{
		// Free constraints buffer
		mUpdateContext.mTempAllocator.Free(mConstraintIdxToOffset, mMaxConstraints * sizeof(uint32));
		mConstraintIdxToOffset = null;
		mUpdateContext.mTempAllocator.Free(mConstraints, mMaxConstraints * cMaxConstraintSize);
		mConstraints = null;
		Volatile.Write(ref mNumConstraintsAndNextConstraintOffset, 0);

		// Reset update context
		mUpdateContext = null;
		mReadCache = -1;
		mWriteCache = -1;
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
	public unsafe void OnCCDContactAdded(ContactAllocator ioContactAllocator, Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings outSettings)
	{
		JPH.Assert(inManifold.mWorldSpaceNormal.IsNormalized());

		// Calculate contact settings
		outSettings.mCombinedFriction = mCombineFriction(inBody1, inManifold.mSubShapeID1, inBody2, inManifold.mSubShapeID2);
		outSettings.mCombinedRestitution = mCombineRestitution(inBody1, inManifold.mSubShapeID1, inBody2, inManifold.mSubShapeID2);
		outSettings.mIsSensor = false; // For now, no sensors are supported during CCD

		// The remainder of this function only deals with calling contact callbacks, if there's no contact callback we also don't need to do this work
		if (mContactListener != null)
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
			SubShapeIDPair key = new SubShapeIDPair(body1.GetID(), manifold.mSubShapeID1, body2.GetID(), manifold.mSubShapeID2);
			uint64 key_hash = key.GetHash();

			// Check if we already created this contact this physics update
			bool new_manifold_created = mCache[mWriteCache].FindOrCreate(ioContactAllocator, key, key_hash, 0, out LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue* new_manifold_kv);
			if (new_manifold_created)
			{
				// This contact is new for this physics update, check if previous update we already had this contact.
				LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue* old_manifold_kv = mCache[mReadCache].Find(key, key_hash);
				if (old_manifold_kv == null)
				{
					// New contact
					mContactListener.OnContactAdded(body1, body2, manifold, ref outSettings);
				}
				else
				{
					// Existing contact
					mContactListener.OnContactPersisted(body1, body2, manifold, ref outSettings);

					// Mark contact as persisted so that we won't fire OnContactRemoved callbacks
					PortAtomic.Or(ref old_manifold_kv->GetValue().mFlags, (uint16)CachedManifold.EFlags.ContactPersisted);
				}

				// Check if the cache is full
				if (new_manifold_kv != null)
				{
					// We don't store any contact points in this manifold as it is not for caching impulses, we only need to know that the contact was created
					ref CachedManifold new_manifold = ref new_manifold_kv->GetValue();
					new_manifold.mContactNormal = new Float3(0, 0, 0);
					PortAtomic.Or(ref new_manifold.mFlags, (uint16)CachedManifold.EFlags.CCDContact);
				}
			}
			else
			{
				// Already found this contact this physics update.
				// Note that we can trigger OnContactPersisted multiple times per physics update, but otherwise we have no way of obtaining the settings
				mContactListener.OnContactPersisted(body1, body2, manifold, ref outSettings);
			}

			// If we swapped body1 and body2 we need to swap the mass scales back
			if (Unsafe.AreSame(in manifold, in temp))
			{
				(outSettings.mInvMassScale1, outSettings.mInvMassScale2) = (outSettings.mInvMassScale2, outSettings.mInvMassScale1);
				(outSettings.mInvInertiaScale1, outSettings.mInvInertiaScale2) = (outSettings.mInvInertiaScale2, outSettings.mInvInertiaScale1);
				// Note we do not need to negate the relative surface velocity as it is not applied by the CCD collision constraint
			}
		}

		JPH.Assert(outSettings.mIsSensor || !(inBody1.IsSensor() || inBody2.IsSensor()), "Sensors cannot be converted into regular bodies by a contact callback!");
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
	public void SaveState(StateRecorder inStream, StateRecorderFilter? inFilter)
	{
		mCache[mCacheWriteIdx ^ 1].SaveState(inStream, inFilter);
	}

	/// <summary>
	/// Restoring state for replay. Returns false when failed.
	/// </summary>
	public bool RestoreState(StateRecorder inStream, StateRecorderFilter? inFilter)
	{
		bool success = mCache[mCacheWriteIdx].RestoreState(mCache[mCacheWriteIdx ^ 1], inStream, inFilter);

		// If this is the last part, the cache is finalized
		if (inStream.IsLastPart())
		{
			mCacheWriteIdx ^= 1;
			mCache[mCacheWriteIdx].Clear();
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
		public readonly void SaveState(StateRecorder inStream)
		{
			inStream.Write(mPosition1);
			inStream.Write(mPosition2);
			inStream.Write(mNonPenetrationLambda);
		}

		public void RestoreState(StateRecorder inStream)
		{
			inStream.Read(ref mPosition1);
			inStream.Read(ref mPosition2);
			inStream.Read(ref mNonPenetrationLambda);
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
		public static int sGetRequiredExtraSize(int inNumContactPoints)						{ return (0 < inNumContactPoints - 1 ? inNumContactPoints - 1 : 0) * Unsafe.SizeOf<CachedContactPoint>(); }

		/// <summary>
		/// Calculate total class size needed for storing inNumContactPoints
		/// </summary>
		public static int sGetRequiredTotalSize(int inNumContactPoints)						{ return Unsafe.SizeOf<CachedManifold>() + sGetRequiredExtraSize(inNumContactPoints); }

		/// <summary>
		/// Saving / restoring state for replay
		/// </summary>
		public readonly void SaveState(StateRecorder inStream)
		{
			inStream.Write(mContactNormal);
			inStream.Write(mFrictionLambda);
			inStream.Write(mAngularFrictionLambda);
		}

		public void RestoreState(StateRecorder inStream)
		{
			inStream.Read(ref mContactNormal);
			inStream.Read(ref mFrictionLambda);
			inStream.Read(ref mAngularFrictionLambda);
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
			private CachedContactPoint mElement0;

			public readonly ref CachedContactPoint this[int inIndex] => ref Unsafe.Add(ref Unsafe.AsRef(in mElement0), inIndex);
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
		public readonly void SaveState(StateRecorder inStream)
		{
			inStream.Write(mDeltaPosition);
			inStream.Write(mDeltaRotation);
		}

		public void RestoreState(StateRecorder inStream)
		{
			inStream.Read(ref mDeltaPosition);
			inStream.Read(ref mDeltaRotation);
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
		public void Init(uint inMaxBodyPairs, uint inMaxContactConstraints, uint inCachedManifoldsSize)
		{
			JPH.Assert(inMaxContactConstraints <= cMaxContactConstraintsLimit); // Should have been enforced by caller

			uint max_body_pairs = (cMaxBodyPairsLimit < inMaxBodyPairs ? cMaxBodyPairsLimit : inMaxBodyPairs);
			JPH.Assert(max_body_pairs == inMaxBodyPairs, "Cannot support this many body pairs!");
			max_body_pairs = (max_body_pairs < 4u ? 4u : max_body_pairs); // Because our hash map requires at least 4 buckets, we need to have a minimum number of body pairs

			mAllocator.Init((uint)((uint64)(~(uint)0) < (uint64)max_body_pairs * (uint64)Unsafe.SizeOf<LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValue>() + inCachedManifoldsSize ? (uint64)(~(uint)0) : (uint64)max_body_pairs * (uint64)Unsafe.SizeOf<LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValue>() + inCachedManifoldsSize));

			mCachedManifolds.Init(GetNextPowerOf2(inMaxContactConstraints));
			mCachedBodyPairs.Init(GetNextPowerOf2(max_body_pairs));
		}

		/// <summary>
		/// Reset all entries from the cache
		/// </summary>
		public void Clear()
		{
			mCachedManifolds.Clear();
			mCachedBodyPairs.Clear();
			mAllocator.Clear();

#if JPH_ENABLE_ASSERTS
			// Mark as incomplete
			mIsFinalized = false;
#endif
		}

		/// <summary>
		/// Prepare cache before creating new contacts.
		/// inExpectedNumBodyPairs / inExpectedNumManifolds are the amount of body pairs / manifolds found in the previous step and is used to determine the amount of buckets the contact cache hash map will use.
		/// </summary>
		public void Prepare(uint inExpectedNumBodyPairs, uint inExpectedNumManifolds)
		{
			// Minimum amount of buckets to use in the hash map
			uint32 cMinBuckets = 1024;

			// Use the next higher power of 2 of amount of objects in the cache from last frame to determine the amount of buckets in this frame
			mCachedManifolds.SetNumBuckets((mCachedManifolds.GetMaxBuckets() < (cMinBuckets < GetNextPowerOf2(inExpectedNumManifolds) ? GetNextPowerOf2(inExpectedNumManifolds) : cMinBuckets) ? mCachedManifolds.GetMaxBuckets() : (cMinBuckets < GetNextPowerOf2(inExpectedNumManifolds) ? GetNextPowerOf2(inExpectedNumManifolds) : cMinBuckets)));
			mCachedBodyPairs.SetNumBuckets((mCachedBodyPairs.GetMaxBuckets() < (cMinBuckets < GetNextPowerOf2(inExpectedNumBodyPairs) ? GetNextPowerOf2(inExpectedNumBodyPairs) : cMinBuckets) ? mCachedBodyPairs.GetMaxBuckets() : (cMinBuckets < GetNextPowerOf2(inExpectedNumBodyPairs) ? GetNextPowerOf2(inExpectedNumBodyPairs) : cMinBuckets)));
		}

		/// <summary>
		/// Get a new allocator context for storing contacts. Note that you should call this once and then add multiple contacts using the context.
		/// </summary>
		public readonly ContactAllocator GetContactAllocator()						{ return new ContactAllocator(mAllocator, cAllocatorBlockSize); }

		/// <summary>
		/// Find / create cached entry for SubShapeIDPair -> CachedManifold
		/// </summary>
		public readonly unsafe LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue* Find(in SubShapeIDPair inKey, uint64 inKeyHash)
		{
#if JPH_ENABLE_ASSERTS
			JPH.Assert(mIsFinalized);
#endif
			return mCachedManifolds.Find(inKey, inKeyHash);
		}

		public unsafe LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue* Create(ContactAllocator ioContactAllocator, in SubShapeIDPair inKey, uint64 inKeyHash, int inNumContactPoints)
		{
#if JPH_ENABLE_ASSERTS
			JPH.Assert(!mIsFinalized);
#endif
			// Perf: the value is constructed here, where its type is known; the generic overload's new Value() is a call to
			// Activator.CreateInstance<CachedManifold> and a copy, because CachedManifold has a parameterless constructor
			LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue* kv = mCachedManifolds.Create(ioContactAllocator, inKey, inKeyHash, CachedManifold.sGetRequiredExtraSize(inNumContactPoints), new CachedManifold());
			if (kv == null)
			{
				ioContactAllocator.mErrors |= EPhysicsUpdateError.ManifoldCacheFull;
				return null;
			}
			kv->GetValue().mNumContactPoints = (uint16)inNumContactPoints;
			++ioContactAllocator.mNumManifolds;
			return kv;
		}

		// The std::pair<MKeyValue *, bool> result is returned as the bool, the MKeyValue pointer is the out parameter outKeyValue
		public unsafe bool FindOrCreate(ContactAllocator ioContactAllocator, in SubShapeIDPair inKey, uint64 inKeyHash, int inNumContactPoints, out LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue* outKeyValue)
		{
			LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue* kv = mCachedManifolds.Find(inKey, inKeyHash);
			if (kv != null)
			{
				outKeyValue = kv;
				return false;
			}

			outKeyValue = Create(ioContactAllocator, inKey, inKeyHash, inNumContactPoints);
			return true;
		}

		public readonly unsafe uint32 ToHandle(LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue* inKeyValue)
		{
#if JPH_ENABLE_ASSERTS
			JPH.Assert(!mIsFinalized);
#endif
			return mCachedManifolds.ToHandle(inKeyValue);
		}

		public readonly unsafe LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue* FromHandle(uint32 inHandle)
		{
			return mCachedManifolds.FromHandle(inHandle);
		}

		// Required by C#: the const and non-const overloads are one method, declared above
		// MKeyValue *				FromHandle(uint32 inHandle);

		/// <summary>
		/// Find / create entry for BodyPair -> CachedBodyPair
		/// </summary>
		public readonly unsafe LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValue* Find(in BodyPair inKey, uint64 inKeyHash)
		{
#if JPH_ENABLE_ASSERTS
			JPH.Assert(mIsFinalized);
#endif
			return mCachedBodyPairs.Find(inKey, inKeyHash);
		}

		public unsafe LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValue* Create(ContactAllocator ioContactAllocator, in BodyPair inKey, uint64 inKeyHash)
		{
#if JPH_ENABLE_ASSERTS
			JPH.Assert(!mIsFinalized);
#endif
			LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValue* kv = mCachedBodyPairs.Create(ioContactAllocator, inKey, inKeyHash, 0);
			if (kv == null)
			{
				ioContactAllocator.mErrors |= EPhysicsUpdateError.BodyPairCacheFull;
				return null;
			}
			++ioContactAllocator.mNumBodyPairs;
			return kv;
		}

		public readonly void GetAllBodyPairsSorted(ref List<LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValuePtr> outAll)
		{
#if JPH_ENABLE_ASSERTS
			JPH.Assert(mIsFinalized);
#endif
			mCachedBodyPairs.GetAllKeyValues(outAll);

			// Sort by key
			QuickSort(CollectionsMarshal.AsSpan(outAll), 0, outAll.Count, (LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValuePtr inLHS, LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValuePtr inRHS) => {
				return inLHS.GetKey() < inRHS.GetKey();
			});
		}

		public readonly unsafe void GetAllManifoldsSorted(in CachedBodyPair inBodyPair, ref List<LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr> outAll)
		{
#if JPH_ENABLE_ASSERTS
			JPH.Assert(mIsFinalized);
#endif

			// Iterate through the attached manifolds
			for (uint32 handle = inBodyPair.mFirstCachedManifold; handle != LockFreeHashMap<SubShapeIDPair, CachedManifold>.cInvalidHandle; handle = FromHandle(handle)->GetValue().mNextWithSameBodyPair)
			{
				LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue* kv = mCachedManifolds.FromHandle(handle);
				outAll.Add(kv);
			}

			// Sort by key
			QuickSort(CollectionsMarshal.AsSpan(outAll), 0, outAll.Count, (LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr inLHS, LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr inRHS) => {
				return inLHS.GetKey() < inRHS.GetKey();
			});
		}

		public readonly void GetAllCCDManifoldsSorted(ref List<LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr> outAll)
		{
			mCachedManifolds.GetAllKeyValues(outAll);

			for (int i = (int)outAll.Count - 1; i >= 0; --i)
				if ((Volatile.Read(ref outAll[i].GetValue().mFlags) & (uint16)CachedManifold.EFlags.CCDContact) == 0)
				{
					outAll[i] = outAll[^1];
					outAll.RemoveAt(outAll.Count - 1);
				}

			// Sort by key
			QuickSort(CollectionsMarshal.AsSpan(outAll), 0, outAll.Count, (LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr inLHS, LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr inRHS) => {
				return inLHS.GetKey() < inRHS.GetKey();
			});
		}

		public unsafe void ContactPointRemovedCallbacks(ContactListener inListener)
		{
			foreach (ref LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue kv in mCachedManifolds)
				if ((Volatile.Read(ref kv.GetValue().mFlags) & (uint16)CachedManifold.EFlags.ContactPersisted) == 0)
					inListener.OnContactRemoved(kv.GetKey());
		}

#if JPH_ENABLE_ASSERTS
		/// <summary>
		/// Get the amount of manifolds in the cache
		/// </summary>
		public readonly uint GetNumManifolds()						{ return mCachedManifolds.GetNumKeyValues(); }

		/// <summary>
		/// Get the amount of body pairs in the cache
		/// </summary>
		public readonly uint GetNumBodyPairs()						{ return mCachedBodyPairs.GetNumKeyValues(); }

		/// <summary>
		/// Before a cache is finalized you can only do Create(), after only Find() or Clear()
		/// </summary>
		public void Finalize()
		{
			mIsFinalized = true;

		}
#endif

		/// <summary>
		/// Saving / restoring state for replay
		/// </summary>
		public readonly unsafe void SaveState(StateRecorder inStream, StateRecorderFilter? inFilter)
		{
#if JPH_ENABLE_ASSERTS
			JPH.Assert(mIsFinalized);
#endif

			// Get contents of cache
			List<LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValuePtr> all_bp = new List<LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValuePtr>();
			GetAllBodyPairsSorted(ref all_bp);

			// Determine which ones to save
			List<LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValuePtr> selected_bp;
			if (inFilter == null)
				selected_bp = all_bp;
			else
			{
				selected_bp = new List<LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValuePtr>();
				selected_bp.EnsureCapacity(all_bp.Count);
				foreach (LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValuePtr bp_kv in all_bp)
					if (inFilter.ShouldSaveContact(bp_kv.GetKey().mBodyA, bp_kv.GetKey().mBodyB))
						selected_bp.Add(bp_kv);
			}

			// Write body pairs
			uint32 num_body_pairs = (uint32)selected_bp.Count;
			inStream.Write(num_body_pairs);
			foreach (LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValuePtr bp_kv in selected_bp)
			{
				// Write body pair key
				inStream.Write(bp_kv.GetKey());

				// Write body pair
				ref CachedBodyPair bp = ref bp_kv.GetValue();
				bp.SaveState(inStream);

				// Get attached manifolds
				List<LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr> all_m = new List<LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr>();
				GetAllManifoldsSorted(bp, ref all_m);

				// Write num manifolds
				uint32 num_manifolds = (uint32)all_m.Count;
				inStream.Write(num_manifolds);

				// Write all manifolds
				foreach (LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr m_kv in all_m)
				{
					// Write key
					inStream.Write(m_kv.GetKey());
					ref CachedManifold cm = ref m_kv.GetValue();
					JPH.Assert((Volatile.Read(ref cm.mFlags) & (uint16)CachedManifold.EFlags.CCDContact) == 0);

					// Write amount of contacts
					inStream.Write(cm.mNumContactPoints);

					// Write manifold
					cm.SaveState(inStream);

					// Write contact points
					for (uint32 i = 0; i < cm.mNumContactPoints; ++i)
						cm.mContactPoints[(int)i].SaveState(inStream);
				}
			}

			// Get CCD manifolds
			List<LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr> all_m2 = new List<LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr>();
			GetAllCCDManifoldsSorted(ref all_m2);

			// Determine which ones to save
			List<LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr> selected_m;
			if (inFilter == null)
				selected_m = all_m2;
			else
			{
				selected_m = new List<LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr>();
				selected_m.EnsureCapacity(all_m2.Count);
				foreach (LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr m_kv in all_m2)
					if (inFilter.ShouldSaveContact(m_kv.GetKey().GetBody1ID(), m_kv.GetKey().GetBody2ID()))
						selected_m.Add(m_kv);
			}

			// Write all CCD manifold keys
			uint32 num_manifolds2 = (uint32)selected_m.Count;
			inStream.Write(num_manifolds2);
			foreach (LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr m_kv in selected_m)
				inStream.Write(m_kv.GetKey());
		}

		public unsafe bool RestoreState(in ManifoldCache inReadCache, StateRecorder inStream, StateRecorderFilter? inFilter)
		{
#if JPH_ENABLE_ASSERTS
			JPH.Assert(!mIsFinalized);
#endif

			bool success = true;

			// Create a contact allocator for restoring the contact cache
			ContactAllocator contact_allocator = GetContactAllocator();

			// When validating, get all existing body pairs
			List<LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValuePtr> all_bp = new List<LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValuePtr>();
			if (inStream.IsValidating())
				inReadCache.GetAllBodyPairsSorted(ref all_bp);

			// Read amount of body pairs
			uint32 num_body_pairs = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
			if (inStream.IsValidating())
				num_body_pairs = (uint32)all_bp.Count;
			inStream.Read(ref num_body_pairs);

			// Read entire cache
			for (uint32 i = 0; i < num_body_pairs; ++i)
			{
				// Read key
				BodyPair body_pair_key = new BodyPair();
				if (inStream.IsValidating() && i < all_bp.Count)
					body_pair_key = all_bp[(int)i].GetKey();
				inStream.Read(ref body_pair_key);

				// Check if we want to restore this contact
				if (inFilter == null || inFilter.ShouldRestoreContact(body_pair_key.mBodyA, body_pair_key.mBodyB))
				{
					// Create new entry for this body pair
					uint64 body_pair_hash = body_pair_key.GetHash();
					LockFreeHashMap<BodyPair, CachedBodyPair>.KeyValue* bp_kv = Create(contact_allocator, body_pair_key, body_pair_hash);
					if (bp_kv == null)
					{
						// Out of cache space
						success = false;
						break;
					}
					ref CachedBodyPair bp = ref bp_kv->GetValue();

					// Read body pair
					if (inStream.IsValidating() && i < all_bp.Count)
					{
						bp = all_bp[(int)i].GetValue();
					}
					bp.RestoreState(inStream);

					// When validating, get all existing manifolds
					List<LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr> all_m = new List<LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr>();
					if (inStream.IsValidating() && i < all_bp.Count)
						inReadCache.GetAllManifoldsSorted(all_bp[(int)i].GetValue(), ref all_m);

					// Read amount of manifolds
					uint32 num_manifolds = 0;
					if (inStream.IsValidating())
						num_manifolds = (uint32)all_m.Count;
					inStream.Read(ref num_manifolds);

					uint32 handle = LockFreeHashMap<SubShapeIDPair, CachedManifold>.cInvalidHandle;
					for (uint32 j = 0; j < num_manifolds; ++j)
					{
						// Read key
						SubShapeIDPair sub_shape_key = new SubShapeIDPair();
						if (inStream.IsValidating() && j < all_m.Count)
							sub_shape_key = all_m[(int)j].GetKey();
						inStream.Read(ref sub_shape_key);
						uint64 sub_shape_key_hash = sub_shape_key.GetHash();

						// Read amount of contact points
						uint16 num_contact_points = 0;
						if (inStream.IsValidating() && j < all_m.Count)
							num_contact_points = all_m[(int)j].GetValue().mNumContactPoints;
						inStream.Read(ref num_contact_points);

						// Read manifold
						LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue* m_kv = Create(contact_allocator, sub_shape_key, sub_shape_key_hash, num_contact_points);
						if (m_kv == null)
						{
							// Out of cache space
							success = false;
							break;
						}
						ref CachedManifold cm = ref m_kv->GetValue();
						if (inStream.IsValidating() && j < all_m.Count)
						{
							Buffer.MemoryCopy(Unsafe.AsPointer(ref all_m[(int)j].GetValue()), Unsafe.AsPointer(ref cm), CachedManifold.sGetRequiredTotalSize(num_contact_points), CachedManifold.sGetRequiredTotalSize(num_contact_points));
							cm.mNumContactPoints = (uint16)num_contact_points; // Restore num contact points
						}
						cm.RestoreState(inStream);
						cm.mNextWithSameBodyPair = handle;
						handle = ToHandle(m_kv);

						// Read contact points
						for (uint32 k = 0; k < num_contact_points; ++k)
							cm.mContactPoints[(int)k].RestoreState(inStream);
					}
					bp.mFirstCachedManifold = handle;
				}
				else
				{
					// Skip the contact
					CachedBodyPair bp = new CachedBodyPair();
					bp.RestoreState(inStream);
					uint32 num_manifolds = 0;
					inStream.Read(ref num_manifolds);
					for (uint32 j = 0; j < num_manifolds; ++j)
					{
						SubShapeIDPair sub_shape_key = new SubShapeIDPair();
						inStream.Read(ref sub_shape_key);
						uint16 num_contact_points = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
						inStream.Read(ref num_contact_points);
						CachedManifold cm = new CachedManifold();
						cm.RestoreState(inStream);
						for (uint32 k = 0; k < num_contact_points; ++k)
							cm.mContactPoints[0].RestoreState(inStream);
					}
				}
			}

			// When validating, get all existing CCD manifolds
			List<LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr> all_m2 = new List<LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValuePtr>();
			if (inStream.IsValidating())
				inReadCache.GetAllCCDManifoldsSorted(ref all_m2);

			// Read amount of CCD manifolds
			uint32 num_manifolds2 = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
			if (inStream.IsValidating())
				num_manifolds2 = (uint32)all_m2.Count;
			inStream.Read(ref num_manifolds2);

			for (uint32 j = 0; j < num_manifolds2; ++j)
			{
				// Read key
				SubShapeIDPair sub_shape_key = new SubShapeIDPair();
				if (inStream.IsValidating() && j < all_m2.Count)
					sub_shape_key = all_m2[(int)j].GetKey();
				inStream.Read(ref sub_shape_key);

				// Check if we want to restore this contact
				if (inFilter == null || inFilter.ShouldRestoreContact(sub_shape_key.GetBody1ID(), sub_shape_key.GetBody2ID()))
				{
					// Create CCD manifold
					uint64 sub_shape_key_hash = sub_shape_key.GetHash();
					LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue* m_kv = Create(contact_allocator, sub_shape_key, sub_shape_key_hash, 0);
					if (m_kv == null)
					{
						// Out of cache space
						success = false;
						break;
					}
					ref CachedManifold cm = ref m_kv->GetValue();
					PortAtomic.Or(ref cm.mFlags, (uint16)CachedManifold.EFlags.CCDContact);
				}
			}

#if JPH_ENABLE_ASSERTS
			// We don't finalize until the last part is restored
			if (inStream.IsLastPart())
				mIsFinalized = true;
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
		private LFHMAllocator mAllocator;

		/// <summary>
		/// Simple hash map for SubShapeIDPair -> CachedManifold
		/// </summary>
		private LockFreeHashMap<SubShapeIDPair, CachedManifold> mCachedManifolds;

		/// <summary>
		/// Simple hash map for BodyPair -> CachedBodyPair
		/// </summary>
		private LockFreeHashMap<BodyPair, CachedBodyPair> mCachedBodyPairs;

#if JPH_ENABLE_ASSERTS
		/// <summary>
		/// Marks if this buffer is complete
		/// </summary>
		private bool mIsFinalized;
#endif

		public ManifoldCache()
		{
			mAllocator = new LFHMAllocator();
			mCachedManifolds = new LockFreeHashMap<SubShapeIDPair, CachedManifold>(mAllocator);
			mCachedBodyPairs = new LockFreeHashMap<BodyPair, CachedBodyPair>(mAllocator);
#if JPH_ENABLE_ASSERTS
			mIsFinalized = false;
#endif
		}
	}

	/// <summary>
	/// We have one cache to read from and one to write to
	/// </summary>
	private ManifoldCache[] mCache = [new ManifoldCache(), new ManifoldCache()];

	/// <summary>
	/// Which cache we're currently writing to
	/// </summary>
	private int mCacheWriteIdx = 0;

	/// <summary>
	/// The cache we're currently reading from (fixed at the start of the step so that it remains even after we swap mCacheWriteIdx in FinalizeContactCacheAndCallContactPointRemovedCallbacks, valid only during stepping)
	/// </summary>
	// Index into mCache instead of a pointer to the element, -1 is nullptr
	private int mReadCache = -1;

	/// <summary>
	/// The cache we're currently writing to (fixed at the start of the step so that it remains even after we swap mCacheWriteIdx in FinalizeContactCacheAndCallContactPointRemovedCallbacks, valid only during stepping)
	/// </summary>
	// Index into mCache instead of a pointer to the element, -1 is nullptr
	private int mWriteCache = -1;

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
		public void CalculateNonPenetrationConstraintProperties(float inDeltaTime, Vec3Arg inGravity, Body inBody1, Body inBody2, float inInvM1, float inInvM2, Mat44Arg inInvI1, Mat44Arg inInvI2, Vec3Arg inR1, Vec3Arg inR2, float inPenetration, Vec3Arg inWorldSpaceNormal, in ContactSettings inSettings, float inMinVelocityForRestitution, EMotionType Type1, EMotionType Type2)
		{
			MotionProperties mp1 = inBody1.GetMotionPropertiesUnchecked();
			MotionProperties mp2 = inBody2.GetMotionPropertiesUnchecked();

			// Calculate velocity of collision points
			Vec3 relative_velocity;
			if (Type1 != EMotionType.Static && Type2 != EMotionType.Static)
				relative_velocity = mp2.GetPointVelocityCOM(inR2) - mp1.GetPointVelocityCOM(inR1);
			else if (Type1 != EMotionType.Static)
				relative_velocity = -mp1.GetPointVelocityCOM(inR1);
			else if (Type2 != EMotionType.Static)
				relative_velocity = mp2.GetPointVelocityCOM(inR2);
			else
			{
				JPH.Assert(false, "Static vs static makes no sense");
				relative_velocity = Vec3.sZero();
			}
			float normal_velocity = relative_velocity.Dot(inWorldSpaceNormal);

			// If there is no penetration, this is a speculative contact and we will apply a bias to the contact constraint
			// so that the constraint becomes relative_velocity . contact normal > -penetration / delta_time
			// instead of relative_velocity . contact normal > 0
			// See: GDC 2013: "Physics for Game Programmers; Continuous Collision" - Erin Catto
			// Port: scalar max instead of the ternary. RyuJIT compiles the ternary to a branch on the sign of the penetration (mispredicted often, about 1%
			// of a Pyramid step); clang emits fcsel. Differs only for NaN (the ternary gives 0, max gives NaN), which a penetration cannot be
			float speculative_contact_velocity_bias = Math.Max(0.0f, -inPenetration / inDeltaTime);

			// Determine if the velocity is big enough for restitution
			float normal_velocity_bias;
			if (inSettings.mCombinedRestitution > 0.0f && normal_velocity < -inMinVelocityForRestitution)
			{
				// We have a velocity that is big enough for restitution. This is where speculative contacts don't work
				// great as we have to decide now if we're going to apply the restitution or not. If the relative
				// velocity is big enough for a hit, we apply the restitution (in the end, due to other constraints,
				// the objects may actually not collide and we will have applied restitution incorrectly). Another
				// artifact that occurs because of this approximation is that the object will bounce from its current
				// position rather than from a position where it is touching the other object. This causes the object
				// to appear to move faster for 1 frame (the opposite of time stealing).
				if (normal_velocity < -speculative_contact_velocity_bias)
				{
					// The gravity / constant forces are applied in the beginning of the time step.
					// If we get here, there was a collision at the beginning of the time step, so we've applied too much force.
					// This means that our calculated restitution can be too high resulting in an increase in energy.
					// So, when we apply restitution, we cancel the added velocity due to these forces.
					Vec3 relative_acceleration;

					// Calculate effect of gravity
					if (Type1 != EMotionType.Static && Type2 != EMotionType.Static)
						relative_acceleration = inGravity * (mp2.GetGravityFactor() - mp1.GetGravityFactor());
					else if (Type1 != EMotionType.Static)
						relative_acceleration = -inGravity * mp1.GetGravityFactor();
					else if (Type2 != EMotionType.Static)
						relative_acceleration = inGravity * mp2.GetGravityFactor();
					else
					{
						JPH.Assert(false, "Static vs static makes no sense");
						relative_acceleration = Vec3.sZero();
					}

					// Calculate effect of accumulated forces
					if (Type1 == EMotionType.Dynamic)
						relative_acceleration -= mp1.GetAccumulatedForce() * mp1.GetInverseMass();
					if (Type2 == EMotionType.Dynamic)
						relative_acceleration += mp2.GetAccumulatedForce() * mp2.GetInverseMass();

					// We only compensate forces towards the contact normal.
					float force_delta_velocity = (relative_acceleration.Dot(inWorldSpaceNormal) * inDeltaTime < 0.0f ? relative_acceleration.Dot(inWorldSpaceNormal) * inDeltaTime : 0.0f);

					normal_velocity_bias = inSettings.mCombinedRestitution * (normal_velocity - force_delta_velocity);
				}
				else
				{
					// In this case we have predicted that we don't hit the other object, but if we do (due to other constraints changing velocities)
					// the speculative contact will prevent penetration but will not apply restitution leading to another artifact.
					normal_velocity_bias = speculative_contact_velocity_bias;
				}
			}
			else
			{
				// No restitution. We can safely apply our contact velocity bias.
				normal_velocity_bias = speculative_contact_velocity_bias;
			}

			mNonPenetrationConstraint.CalculateConstraintProperties(inInvM1, inInvI1, inR1, inInvM2, inInvI2, inR2, inWorldSpaceNormal, Type1, Type2, normal_velocity_bias);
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
		public readonly Vec3 GetWorldSpaceNormal()
		{
			return Vec3.sLoadFloat3Unsafe(mWorldSpaceNormal);
		}

		/// <summary>
		/// Get the tangents for this contact constraint
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void GetTangents(out Vec3 outTangent1, out Vec3 outTangent2)
		{
			outTangent1 = Vec3.sLoadFloat3Unsafe(mWorldSpaceTangent1);
			outTangent2 = Vec3.sLoadFloat3Unsafe(mWorldSpaceTangent2);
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
		public readonly Vec3 GetWorldSpaceNormal()
		{
			return Vec3.sLoadFloat3Unsafe(mWorldSpaceNormal);
		}

		/// <summary>
		/// Get the tangents for this contact constraint
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void GetTangents(out Vec3 outTangent1, out Vec3 outTangent2)
		{
			outTangent1 = Vec3.sLoadFloat3Unsafe(mWorldSpaceTangent1);
			outTangent2 = Vec3.sLoadFloat3Unsafe(mWorldSpaceTangent2);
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
		public void CalculateFrictionConstraintProperties(float inInvM1, float inInvM2, Mat44Arg inInvI1, Mat44Arg inInvI2, ReadOnlySpan<Vec3> inR1, ReadOnlySpan<Vec3> inR2, Vec3Arg inWorldSpaceNormal, Vec3Arg inWorldSpaceTangent1, Vec3Arg inWorldSpaceTangent2, in ContactSettings inSettings, EMotionType Type1, EMotionType Type2)
		{
			// Calculate friction part
			if (inSettings.mCombinedFriction > 0.0f)
			{
				// Calculate the point where the friction applies for each body separately by averaging that
				// body's own contact points. For a speculative contact the two bodies' contact points are still
				// separated along the normal, so using their shared midpoint as the friction application point
				// would give both friction lever arms an error along the normal.
				Vec3 friction_point1 = inR1[0], friction_point2 = inR2[0];
				for (uint32 i = 1; i < mNumContactPoints; ++i)
				{
					friction_point1 += inR1[(int)i];
					friction_point2 += inR2[(int)i];
				}
				friction_point1 /= (float)mNumContactPoints;
				friction_point2 /= (float)mNumContactPoints;

				// Calculate distance of contact points to friction center in the normal plane
				for (uint32 i = 0; i < mNumContactPoints; ++i)
				{
					Vec3 delta = inR1[(int)i] - friction_point1;
					mContactPoints[(int)i].mDistanceToFrictionCenter = (delta - delta.Dot(inWorldSpaceNormal) * inWorldSpaceNormal).Length();
				}

				// Get surface velocity relative to tangents
				Vec3 ws_surface_velocity = inSettings.mRelativeLinearSurfaceVelocity + inSettings.mRelativeAngularSurfaceVelocity.Cross(friction_point1);
				float surface_velocity1 = inWorldSpaceTangent1.Dot(ws_surface_velocity);
				float surface_velocity2 = inWorldSpaceTangent2.Dot(ws_surface_velocity);

				// Implement friction as 2 ContactConstraintParts
				mFrictionConstraint1.CalculateConstraintProperties(inInvM1, inInvI1, friction_point1, inInvM2, inInvI2, friction_point2, inWorldSpaceTangent1, Type1, Type2, surface_velocity1);
				mFrictionConstraint2.CalculateConstraintProperties(inInvM1, inInvI1, friction_point1, inInvM2, inInvI2, friction_point2, inWorldSpaceTangent2, Type1, Type2, surface_velocity2);

				// Only apply angular friction if we have more than 1 contact point
				if (mNumContactPoints > 1)
					mAngularFrictionConstraint.CalculateConstraintProperties(inInvI1, inInvI2, inWorldSpaceNormal, Type1, Type2, inSettings.mRelativeAngularSurfaceVelocity.Dot(inWorldSpaceNormal));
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
		public readonly unsafe void Draw(Body inBody1, Body inBody2, DebugRenderer inRenderer, in ManifoldCache inManifoldCache, ColorArg inManifoldColor)
		{
			if (mNumContactPoints == 0)
				return;

			ref CachedManifold cached_manifold = ref inManifoldCache.FromHandle(mCachedManifoldHandle)->GetValue();

			// Get body transforms
			RMat44 transform_body1 = inBody1.GetCenterOfMassTransform();
			RMat44 transform_body2 = inBody2.GetCenterOfMassTransform();

			RVec3 prev_point = transform_body1 * Vec3.sLoadFloat3Unsafe(cached_manifold.mContactPoints[(int)(mNumContactPoints - 1)].mPosition1);
			for (uint32 i = 0; i < mNumContactPoints; ++i)
			{
				ref readonly WorldContactPoint wcp = ref mContactPoints[(int)i];
				ref CachedContactPoint ccp = ref cached_manifold.mContactPoints[(int)i];

				// Test if any lambda from the previous frame was transferred
				float radius = wcp.mNonPenetrationConstraint.GetTotalLambda() == 0.0f
							&& mFrictionConstraint1.GetTotalLambda() == 0.0f
							&& mFrictionConstraint2.GetTotalLambda() == 0.0f
							&& mAngularFrictionConstraint.GetTotalLambda() == 0.0f? 0.1f :  0.2f;

				RVec3 next_point = transform_body1 * Vec3.sLoadFloat3Unsafe(ccp.mPosition1);
				inRenderer.DrawMarker(next_point, Color.sCyan, radius);
				inRenderer.DrawMarker(transform_body2 * Vec3.sLoadFloat3Unsafe(ccp.mPosition2), Color.sPurple, radius);

				// Draw edge
				inRenderer.DrawArrow(prev_point, next_point, inManifoldColor, 0.05f);
				prev_point = next_point;
			}

			// Draw normal
			RVec3 wp = transform_body1 * Vec3.sLoadFloat3Unsafe(cached_manifold.mContactPoints[0].mPosition1);
			inRenderer.DrawArrow(wp, wp + GetWorldSpaceNormal(), Color.sRed, 0.05f);

			// Get tangents
			Vec3 t1, t2;
			GetTangents(out t1, out t2);

			// Draw tangents
			inRenderer.DrawLine(wp, wp + t1, Color.sGreen);
			inRenderer.DrawLine(wp, wp + t2, Color.sBlue);
		}
#endif // JPH_DEBUG_RENDERER

		public ContactConstraintPart mFrictionConstraint1;
		public ContactConstraintPart mFrictionConstraint2;
		public AngularFrictionConstraintPart mAngularFrictionConstraint;

		// Sized for the maximum number of contact points because an inline array of 1 bounds-checks every index beyond the first, the allocation size is still calculated from the number of contact points used
		// Port: the indexer is unchecked, as indexing the source's array is (an InlineArray indexer bounds-checks and leaves a throw call in the solver)
		[InlineArray(MaxContactPoints)]
		private struct mContactPoints_Storage { private WorldContactPoint mElement0; }
		public struct mContactPoints_Array
		{
			private mContactPoints_Storage mStorage;

			public readonly ref WorldContactPoint this[int inIndex] => ref Unsafe.Add(ref Unsafe.As<mContactPoints_Storage, WorldContactPoint>(ref Unsafe.AsRef(in mStorage)), inIndex);
		}
		public mContactPoints_Array mContactPoints;

		public static implicit operator ContactConstraintBase(in ContactConstraint inValue)
		{
			return new ContactConstraintBase
			{
				mBodyID1 = inValue.mBodyID1,
				mBodyID2 = inValue.mBodyID2,
				mSortKey = inValue.mSortKey,
				mWorldSpaceNormal = inValue.mWorldSpaceNormal,
				mWorldSpaceTangent1 = inValue.mWorldSpaceTangent1,
				mWorldSpaceTangent2 = inValue.mWorldSpaceTangent2,
				mCombinedFriction = inValue.mCombinedFriction,
				mInvMass1 = inValue.mInvMass1,
				mInvInertiaScale1 = inValue.mInvInertiaScale1,
				mInvMass2 = inValue.mInvMass2,
				mInvInertiaScale2 = inValue.mInvInertiaScale2,
				mCachedManifoldHandle = inValue.mCachedManifoldHandle,
				mNumContactPoints = inValue.mNumContactPoints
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
	private unsafe void ActivateAndLinkBodies(Body inBody1, Body inBody2, bool body1_dynamic, bool body2_dynamic)
	{
		// Wake up sleeping bodies
		Span<BodyID> body_ids = stackalloc BodyID[2];
		int num_bodies = 0;
		if (body1_dynamic && !inBody1.IsActive())
			body_ids[num_bodies++] = inBody1.GetID();
		if (body2_dynamic && !inBody2.IsActive())
			body_ids[num_bodies++] = inBody2.GetID();
		if (num_bodies > 0)
			mUpdateContext.mBodyManager.ActivateBodies(body_ids.Slice(0, num_bodies));

		// Link the two bodies only if both are dynamic. If one of them is static or kinematic they don't need to go into
		// the same simulation island as a constraint cannot affect the velocity of a kinematic body.
		if (body1_dynamic && body2_dynamic)
			mUpdateContext.mIslandBuilder.LinkBodies(inBody1.GetIndexInActiveBodiesInternal(), inBody2.GetIndexInActiveBodiesInternal());
	}

	/// <summary>
	/// Create a new contact constraint
	/// </summary>
	// Returns a reference to the constraint in mConstraints, a null reference (Unsafe.IsNullRef) where the source returns nullptr
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private unsafe ref ContactConstraint CreateConstraint(ref bool ioActivateAndLinkBodies, Body inBody1, Body inBody2, uint64 inSortKey, uint32 inCachedManifoldHandle, Vec3Arg inWorldSpaceNormal, in ContactSettings inSettings, uint32 inNumContactPoints, EMotionType Type1, EMotionType Type2)
	{
		// Calculate the size of this constraint
		uint32 constraint_size = ((uint32)Unsafe.SizeOf<ContactConstraint>() - MaxContactPoints * (uint32)Unsafe.SizeOf<WorldContactPoint>() + inNumContactPoints * (uint32)Unsafe.SizeOf<WorldContactPoint>() + 7u) & ~7u; // AlignUp(, alignof(ContactConstraint))
		JPH.Assert(inNumContactPoints <= MaxContactPoints);
		JPH.Assert(constraint_size <= cMaxConstraintSize);

		// Reserve space for constraint
		uint64 constraint_idx_and_constraint_offset = Interlocked.Add(ref mNumConstraintsAndNextConstraintOffset, ((uint64)constraint_size << 32) + 1) - (((uint64)constraint_size << 32) + 1);
		uint32 constraint_idx = (uint32)constraint_idx_and_constraint_offset;
		if (constraint_idx >= mMaxConstraints)
			return ref Unsafe.NullRef<ContactConstraint>();

		bool body1_dynamic = inBody1.IsDynamic();
		bool body2_dynamic = inBody2.IsDynamic();

		if (ioActivateAndLinkBodies)
		{
			// Do this only once
			ioActivateAndLinkBodies = false;
			ActivateAndLinkBodies(inBody1, inBody2, body1_dynamic, body2_dynamic);
		}

		// Link the contact to the first dynamic body
		if (body1_dynamic)
			mUpdateContext.mIslandBuilder.LinkContact(constraint_idx, inBody1.GetIndexInActiveBodiesInternal());
		else
		{
			JPH.Assert(body2_dynamic);
			mUpdateContext.mIslandBuilder.LinkContact(constraint_idx, inBody2.GetIndexInActiveBodiesInternal());
		}

		// Store offset for constraint
		uint32 constraint_offset = (uint32)(constraint_idx_and_constraint_offset >> 32);
		JPH.Assert((uint64)constraint_offset + constraint_size <= (uint64)mMaxConstraints * cMaxConstraintSize);
		mConstraintIdxToOffset[constraint_idx] = constraint_offset;

		// Construct constraint
		ref ContactConstraint constraint = ref sConstraintAt(mConstraints, constraint_offset);
		JPH.Assert(((nuint)Unsafe.AsPointer(ref constraint) & 7) == 0);
		// Port: like the source's placement new this does not zero the constraint, only the fields set below and by the caller are written
#if JPH_ENABLE_ASSERTS
		// Port: poison the uninitialised bytes (0xFF is a NaN float) so the tests catch a read of a field nothing wrote
		Unsafe.InitBlockUnaligned(Unsafe.AsPointer(ref constraint), 0xFF, constraint_size);
#endif
		constraint.mBodyID1 = inBody1.GetID();
		constraint.mBodyID2 = inBody2.GetID();
		constraint.mSortKey = inSortKey;
		inWorldSpaceNormal.StoreFloat3(out constraint.mWorldSpaceNormal);
		Vec3 tangent1 = inWorldSpaceNormal.GetNormalizedPerpendicular();
		tangent1.StoreFloat3(out constraint.mWorldSpaceTangent1);
		inWorldSpaceNormal.Cross(tangent1).StoreFloat3(out constraint.mWorldSpaceTangent2);
		constraint.mCombinedFriction = inSettings.mCombinedFriction;
		constraint.mInvInertiaScale1 = inSettings.mInvInertiaScale1;
		constraint.mInvInertiaScale2 = inSettings.mInvInertiaScale2;
		constraint.mCachedManifoldHandle = inCachedManifoldHandle;
		constraint.mNumContactPoints = inNumContactPoints;

		return ref constraint;
	}

	/// <summary>
	/// Internal helper function to add a contact constraint from the cache. Templated to the motion type to reduce the amount of branches and calculations.
	/// </summary>
	// Perf: locals and the two stackalloc arrays are not zeroed on entry (the source declares them uninitialised); r1 and r2 are written for every contact point before the friction constraint reads them, and every other local is written before it is read
	[System.Runtime.CompilerServices.SkipLocalsInit]
	private unsafe void TemplatedGetContactsFromCache<Type1, Type2>(ContactAllocator ioContactAllocator, Body inBody1, Body inBody2, in CachedBodyPair inCachedBodyPair, ref CachedBodyPair outCachedBodyPair) where Type1 : struct, IMotionTypeArg where Type2 : struct, IMotionTypeArg
	{
		// Get body rotations
		Mat44 rotation1 = Mat44.sRotation(inBody1.GetRotation());
		Mat44 rotation2 = Mat44.sRotation(inBody2.GetRotation());
		Vec3 delta_com = (Vec3)(inBody1.GetCenterOfMassPosition() - inBody2.GetCenterOfMassPosition());

		// Get time step and gravity
		float delta_time = mUpdateContext.mStepDeltaTime;
		Vec3 gravity = mUpdateContext.mPhysicsSystem.GetGravity();

		// Copy manifolds
		uint32 output_handle = LockFreeHashMap<SubShapeIDPair, CachedManifold>.cInvalidHandle;
		uint32 input_handle = inCachedBodyPair.mFirstCachedManifold;
		bool link_bodies = true;
		Span<Vec3> r1 = stackalloc Vec3[MaxContactPoints], r2 = stackalloc Vec3[MaxContactPoints];
		do
		{
			// Find the existing manifold
			LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue* input_kv = mCache[mReadCache].FromHandle(input_handle);
			SubShapeIDPair input_key = input_kv->GetKey();
			ref CachedManifold input_cm = ref input_kv->GetValue();
			JPH.Assert(input_cm.mNumContactPoints > 0); // There should be contact points in this manifold!

			// Create room for manifold in write buffer and copy data
			uint64 input_hash = input_key.GetHash();
			LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue* output_kv = mCache[mWriteCache].Create(ioContactAllocator, input_key, input_hash, input_cm.mNumContactPoints);
			if (output_kv == null)
				break; // Out of cache space
			ref CachedManifold output_cm = ref output_kv->GetValue();
			Buffer.MemoryCopy(Unsafe.AsPointer(ref input_cm), Unsafe.AsPointer(ref output_cm), CachedManifold.sGetRequiredTotalSize(input_cm.mNumContactPoints), CachedManifold.sGetRequiredTotalSize(input_cm.mNumContactPoints));

			// Link the object under the body pairs
			output_cm.mNextWithSameBodyPair = output_handle;
			output_handle = mCache[mWriteCache].ToHandle(output_kv);

			// Calculate default contact settings
			ContactSettings settings = new ContactSettings();
			settings.mCombinedFriction = mCombineFriction(inBody1, input_key.GetSubShapeID1(), inBody2, input_key.GetSubShapeID2());
			settings.mCombinedRestitution = mCombineRestitution(inBody1, input_key.GetSubShapeID1(), inBody2, input_key.GetSubShapeID2());
			settings.mIsSensor = inBody1.IsSensor() || inBody2.IsSensor();

			// Calculate world space contact normal
			Vec3 world_space_normal = rotation2.Multiply3x3(Vec3.sLoadFloat3Unsafe(output_cm.mContactNormal)).Normalized();

			// Call contact listener to update settings
			// Perf: the listener branch is its own method. Inline, its 2 KB manifold and the code that fills it counted against
			// this method's inlining allowance and frame on every call, though the branch only runs with a contact listener.
			if (mContactListener != null)
				NotifyContactPersistedFromCache(inBody1, inBody2, world_space_normal, input_key, ref output_cm, rotation1, rotation2, delta_com, ref settings);

			JPH.Assert(settings.mIsSensor || !(inBody1.IsSensor() || inBody2.IsSensor()), "Sensors cannot be converted into regular bodies by a contact callback!");
			if (!settings.mIsSensor // If one of the bodies is a sensor, don't actually create the constraint
				&& ((Type1.Value == EMotionType.Dynamic && settings.mInvMassScale1 != 0.0f) // One of the bodies must have mass to be able to create a contact constraint
					|| (Type2.Value == EMotionType.Dynamic && settings.mInvMassScale2 != 0.0f)))
			{
				// Create a new constraint
				ref ContactConstraint constraint = ref CreateConstraint(ref link_bodies, inBody1, inBody2, input_hash, output_handle, world_space_normal, settings, output_cm.mNumContactPoints, Type1.Value, Type2.Value);
				if (Unsafe.IsNullRef(ref constraint))
				{
					ioContactAllocator.mErrors |= EPhysicsUpdateError.ContactConstraintsFull;
					break;
				}

				// Calculate scaled mass and inertia
				Mat44 inv_i1;
				if (Type1.Value == EMotionType.Dynamic)
				{
					MotionProperties mp1 = inBody1.GetMotionPropertiesUnchecked();
					constraint.mInvMass1 = settings.mInvMassScale1 * mp1.GetInverseMass();
					inv_i1 = mp1.GetScaledInverseInertiaForRotation(rotation1, settings.mInvInertiaScale1);
				}
				else
				{
					constraint.mInvMass1 = 0.0f;
					inv_i1 = Mat44.sZero();
				}

				Mat44 inv_i2;
				if (Type2.Value == EMotionType.Dynamic)
				{
					MotionProperties mp2 = inBody2.GetMotionPropertiesUnchecked();
					constraint.mInvMass2 = settings.mInvMassScale2 * mp2.GetInverseMass();
					inv_i2 = mp2.GetScaledInverseInertiaForRotation(rotation2, settings.mInvInertiaScale2);
				}
				else
				{
					constraint.mInvMass2 = 0.0f;
					inv_i2 = Mat44.sZero();
				}

				// Port: the loop bound and the element bases are read once. The stores to wcp and r1/r2 are through refs the JIT cannot
				// disambiguate from constraint.mNumContactPoints, so it reloaded the count and re-checked the indexers every iteration.
				uint32 num_contact_points = constraint.mNumContactPoints;
				ref CachedContactPoint ccp0 = ref output_cm.mContactPoints[0];
				ref WorldContactPoint wcp0 = ref constraint.mContactPoints[0];
				ref Vec3 r1_0 = ref MemoryMarshal.GetReference(r1);
				ref Vec3 r2_0 = ref MemoryMarshal.GetReference(r2);
				// Setup non-penetration constraints
				for (uint32 i = 0; i < num_contact_points; ++i)
				{
					ref CachedContactPoint ccp = ref Unsafe.Add(ref ccp0, (int)i);
					ref WorldContactPoint wcp = ref Unsafe.Add(ref wcp0, (int)i);

					// Make relative to body center of mass in world space
					Vec3 p1 = rotation1.Multiply3x3(Vec3.sLoadFloat3Unsafe(ccp.mPosition1));
					Vec3 p2 = rotation2.Multiply3x3(Vec3.sLoadFloat3Unsafe(ccp.mPosition2));

					// Store contacts
					Unsafe.Add(ref r1_0, (int)i) = p1;
					Unsafe.Add(ref r2_0, (int)i) = p2;

					// Calculate penetration
					float penetration = (p1 - p2 + delta_com).Dot(world_space_normal);

					wcp.mNonPenetrationConstraint.SetTotalLambda(ccp.mNonPenetrationLambda);
					wcp.CalculateNonPenetrationConstraintProperties(delta_time, gravity, inBody1, inBody2, constraint.mInvMass1, constraint.mInvMass2, inv_i1, inv_i2, p1, p2, penetration, world_space_normal, settings, mPhysicsSettings.mMinVelocityForRestitution, Type1.Value, Type2.Value);
				}

				// Calculate tangents
				Vec3 t1, t2;
				constraint.GetTangents(out t1, out t2);

				// Setup friction constraints
				constraint.mFrictionConstraint1.SetTotalLambda(output_cm.mFrictionLambda[0]);
				constraint.mFrictionConstraint2.SetTotalLambda(output_cm.mFrictionLambda[1]);
				constraint.mAngularFrictionConstraint.SetTotalLambda(output_cm.mAngularFrictionLambda);
				constraint.CalculateFrictionConstraintProperties(constraint.mInvMass1, constraint.mInvMass2, inv_i1, inv_i2, r1, r2, world_space_normal, t1, t2, settings, Type1.Value, Type2.Value);

			#if JPH_DEBUG_RENDERER
				// Draw the manifold
				if (sDrawContactManifolds)
					constraint.Draw(inBody1, inBody2, DebugRenderer.sInstance, mCache[mWriteCache], Color.sYellow);
			#endif // JPH_DEBUG_RENDERER
			}

			// Mark contact as persisted so that we won't fire OnContactRemoved callbacks
			PortAtomic.Or(ref input_cm.mFlags, (uint16)CachedManifold.EFlags.ContactPersisted);

			// Fetch the next manifold
			input_handle = input_cm.mNextWithSameBodyPair;
		}
		while (input_handle != LockFreeHashMap<SubShapeIDPair, CachedManifold>.cInvalidHandle);
		outCachedBodyPair.mFirstCachedManifold = output_handle;
	}

	/// <summary>Port: the contact listener branch of TemplatedGetContactsFromCache, see there</summary>
	[MethodImpl(MethodImplOptions.NoInlining)]
	[SkipLocalsInit]
	private void NotifyContactPersistedFromCache(Body inBody1, Body inBody2, Vec3Arg world_space_normal, in SubShapeIDPair input_key, ref CachedManifold output_cm, in Mat44 rotation1, in Mat44 rotation2, Vec3Arg delta_com, ref ContactSettings settings)
	{
		// Convert constraint to manifold structure for callback
		// Perf: every field is assigned below, so the 2 KB manifold is not zeroed first (conventions, section 10a)
		Unsafe.SkipInit(out ContactManifold manifold);
		manifold.mRelativeContactPointsOn1.InitUninitialized();
		manifold.mRelativeContactPointsOn2.InitUninitialized();
		manifold.mWorldSpaceNormal = world_space_normal;
		manifold.mSubShapeID1 = input_key.GetSubShapeID1();
		manifold.mSubShapeID2 = input_key.GetSubShapeID2();
		manifold.mBaseOffset = inBody1.GetCenterOfMassPosition();
		manifold.mRelativeContactPointsOn1.resize(output_cm.mNumContactPoints);
		manifold.mRelativeContactPointsOn2.resize(output_cm.mNumContactPoints);
		float penetration_depth = -FLT_MAX;
		for (uint32 i = 0; i < output_cm.mNumContactPoints; ++i)
		{
			ref CachedContactPoint ccp = ref output_cm.mContactPoints[(int)i];
			manifold.mRelativeContactPointsOn1[i] = rotation1.Multiply3x3(Vec3.sLoadFloat3Unsafe(ccp.mPosition1));
			manifold.mRelativeContactPointsOn2[i] = rotation2.Multiply3x3(Vec3.sLoadFloat3Unsafe(ccp.mPosition2)) - delta_com;
			penetration_depth = (penetration_depth < (manifold.mRelativeContactPointsOn1[i] - manifold.mRelativeContactPointsOn2[i]).Dot(world_space_normal) ? (manifold.mRelativeContactPointsOn1[i] - manifold.mRelativeContactPointsOn2[i]).Dot(world_space_normal) : penetration_depth);
		}
		manifold.mPenetrationDepth = penetration_depth; // We don't have the penetration depth anymore, estimate it

		// Notify callback
		mContactListener.OnContactPersisted(inBody1, inBody2, manifold, ref settings);
	}

	/// <summary>
	/// Internal helper function to add a contact constraint. Templated to the motion type to reduce the amount of branches and calculations.
	/// </summary>
	// Perf: locals and the two stackalloc arrays are not zeroed on entry (the source declares them uninitialised); r1 and r2 are written for every contact point before the friction constraint reads them, and every other local is written before it is read
	[System.Runtime.CompilerServices.SkipLocalsInit]
	private unsafe void TemplatedAddContactConstraint<Type1, Type2>(ContactAllocator ioContactAllocator, ref bool ioActivateAndLinkBodies, void* inBodyPairHandle, Body inBody1, Body inBody2, in ContactManifold inManifold) where Type1 : struct, IMotionTypeArg where Type2 : struct, IMotionTypeArg
	{
		// Calculate hash
		SubShapeIDPair key = new SubShapeIDPair(inBody1.GetID(), inManifold.mSubShapeID1, inBody2.GetID(), inManifold.mSubShapeID2);
		uint64 key_hash = key.GetHash();

		// Determine number of contact points
		int num_contact_points = (int)inManifold.mRelativeContactPointsOn1.size();
		JPH.Assert(num_contact_points <= MaxContactPoints);
		JPH.Assert(num_contact_points == (int)inManifold.mRelativeContactPointsOn2.size());

		// Reserve space for new contact cache entry
		// Note that for dynamic vs dynamic we always require the first body to have a lower body id to get a consistent key
		// under which to look up the contact
		LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue* new_manifold_kv = mCache[mWriteCache].Create(ioContactAllocator, key, key_hash, num_contact_points);
		if (new_manifold_kv == null)
			return; // Out of cache space
		ref CachedManifold new_manifold = ref new_manifold_kv->GetValue();
		uint32 new_manifold_handle = mCache[mWriteCache].ToHandle(new_manifold_kv);

		// Transform the world space normal to the space of body 2 (this is usually the static body)
		Vec3 body2_com_minus_base = (Vec3)(inBody2.GetCenterOfMassPosition() - inManifold.mBaseOffset);
		Mat44 inverse_transform_body2 = Mat44.sInverseRotationTranslation(inBody2.GetRotation(), body2_com_minus_base);
		inverse_transform_body2.Multiply3x3(inManifold.mWorldSpaceNormal).Normalized().StoreFloat3(out new_manifold.mContactNormal);

		// Settings object that gets passed to the callback
		ContactSettings settings = new ContactSettings();
		settings.mCombinedFriction = mCombineFriction(inBody1, inManifold.mSubShapeID1, inBody2, inManifold.mSubShapeID2);
		settings.mCombinedRestitution = mCombineRestitution(inBody1, inManifold.mSubShapeID1, inBody2, inManifold.mSubShapeID2);
		settings.mIsSensor = inBody1.IsSensor() || inBody2.IsSensor();

		// Get the contact points for the old cache entry
		LockFreeHashMap<SubShapeIDPair, CachedManifold>.KeyValue* old_manifold_kv = mCache[mReadCache].Find(key, key_hash);
		ReadOnlySpan<CachedContactPoint> ccp_start;
		int ccp_end;
		if (old_manifold_kv != null)
		{
			// Call point persisted listener
			if (mContactListener != null)
				mContactListener.OnContactPersisted(inBody1, inBody2, inManifold, ref settings);

			// Fetch the contact points from the old manifold
			ref CachedManifold old_manifold = ref old_manifold_kv->GetValue();
			ccp_start = MemoryMarshal.CreateReadOnlySpan(ref old_manifold.mContactPoints[0], old_manifold.mNumContactPoints);
			ccp_end = ccp_start.Length;

			// Mark contact as persisted so that we won't fire OnContactRemoved callbacks
			PortAtomic.Or(ref old_manifold.mFlags, (uint16)CachedManifold.EFlags.ContactPersisted);
		}
		else
		{
			// Call point added listener
			if (mContactListener != null)
				mContactListener.OnContactAdded(inBody1, inBody2, inManifold, ref settings);

			// No contact points available from old manifold
			ccp_start = default;
			ccp_end = 0;
		}

		// Get inverse transform for body 1 relative to the base offset of this manifold
		Vec3 body1_com_minus_base = (Vec3)(inBody1.GetCenterOfMassPosition() - inManifold.mBaseOffset);
		Mat44 inverse_transform_body1 = Mat44.sInverseRotationTranslation(inBody1.GetRotation(), body1_com_minus_base);

		// If one of the bodies is a sensor, don't actually create the constraint
		JPH.Assert(settings.mIsSensor || !(inBody1.IsSensor() || inBody2.IsSensor()), "Sensors cannot be converted into regular bodies by a contact callback!");
		if (!settings.mIsSensor
			&& ((Type1.Value == EMotionType.Dynamic && settings.mInvMassScale1 != 0.0f) // One of the bodies must have mass to be able to create a contact constraint
				|| (Type2.Value == EMotionType.Dynamic && settings.mInvMassScale2 != 0.0f)))
		{
			// Create a new constraint
			ref ContactConstraint constraint = ref CreateConstraint(ref ioActivateAndLinkBodies, inBody1, inBody2, key_hash, new_manifold_handle, inManifold.mWorldSpaceNormal, settings, (uint32)num_contact_points, Type1.Value, Type2.Value);
			if (Unsafe.IsNullRef(ref constraint))
			{
				ioContactAllocator.mErrors |= EPhysicsUpdateError.ContactConstraintsFull;

				// Manifold has been created already, we're not filling it in, so we need to reset the contact number of points.
				// Note that we don't hook it up to the body pair cache so that it won't be used as a cache during the next simulation.
				new_manifold.mNumContactPoints = 0;
				return;
			}

			// Get time step and gravity
			float delta_time = mUpdateContext.mStepDeltaTime;
			Vec3 gravity = mUpdateContext.mPhysicsSystem.GetGravity();

			// Calculate scaled mass and inertia
			Mat44 inv_i1;
			if (Type1.Value == EMotionType.Dynamic)
			{
				MotionProperties mp1 = inBody1.GetMotionPropertiesUnchecked();
				constraint.mInvMass1 = settings.mInvMassScale1 * mp1.GetInverseMass();
				inv_i1 = mp1.GetScaledInverseInertiaForRotation(inverse_transform_body1.Transposed3x3(), settings.mInvInertiaScale1);
			}
			else
			{
				constraint.mInvMass1 = 0.0f;
				inv_i1 = Mat44.sZero();
			}

			Mat44 inv_i2;
			if (Type2.Value == EMotionType.Dynamic)
			{
				MotionProperties mp2 = inBody2.GetMotionPropertiesUnchecked();
				constraint.mInvMass2 = settings.mInvMassScale2 * mp2.GetInverseMass();
				inv_i2 = mp2.GetScaledInverseInertiaForRotation(inverse_transform_body2.Transposed3x3(), settings.mInvInertiaScale2);
			}
			else
			{
				constraint.mInvMass2 = 0.0f;
				inv_i2 = Mat44.sZero();
			}

			Span<Vec3> r1 = stackalloc Vec3[MaxContactPoints], r2 = stackalloc Vec3[MaxContactPoints];
			for (int i = 0; i < num_contact_points; ++i)
			{
				Vec3 p1 = inManifold.mRelativeContactPointsOn1[i];
				Vec3 p2 = inManifold.mRelativeContactPointsOn2[i];

				// Convert to local space to the body
				Vec3 r1_ls = inverse_transform_body1 * p1;
				Vec3 r2_ls = inverse_transform_body2 * p2;

				// Store contact points
				ref CachedContactPoint cp = ref new_manifold.mContactPoints[i];
				r1_ls.StoreFloat3(out cp.mPosition1);
				r2_ls.StoreFloat3(out cp.mPosition2);

				// Check if we have a close contact point from last update
				ref WorldContactPoint wcp = ref constraint.mContactPoints[i];
				wcp.mNonPenetrationConstraint.SetTotalLambda(0.0f);
				for (int ccp = 0; ccp < ccp_end; ccp++)
					if (Vec3.sLoadFloat3Unsafe(ccp_start[ccp].mPosition1).IsClose(r1_ls, mPhysicsSettings.mContactPointPreserveLambdaMaxDistSq)
						&& Vec3.sLoadFloat3Unsafe(ccp_start[ccp].mPosition2).IsClose(r2_ls, mPhysicsSettings.mContactPointPreserveLambdaMaxDistSq))
					{
						// Get lambdas from previous frame
						wcp.mNonPenetrationConstraint.SetTotalLambda(ccp_start[ccp].mNonPenetrationLambda);
						break;
					}

				// Calculate penetration
				float penetration = (p1 - p2).Dot(inManifold.mWorldSpaceNormal);

				// Make relative to body center of mass in world space
				p1 -= body1_com_minus_base;
				p2 -= body2_com_minus_base;

				// Store contacts
				r1[i] = p1;
				r2[i] = p2;

				// Setup velocity constraint
				wcp.CalculateNonPenetrationConstraintProperties(delta_time, gravity, inBody1, inBody2, constraint.mInvMass1, constraint.mInvMass2, inv_i1, inv_i2, p1, p2, penetration, inManifold.mWorldSpaceNormal, settings, mPhysicsSettings.mMinVelocityForRestitution, Type1.Value, Type2.Value);
			}

			// Calculate tangents
			Vec3 t1, t2;
			constraint.GetTangents(out t1, out t2);

			// Setup friction constraint
			if (old_manifold_kv != null)
			{
				ref CachedManifold old_manifold = ref old_manifold_kv->GetValue();
				constraint.mFrictionConstraint1.SetTotalLambda(old_manifold.mFrictionLambda[0]);
				constraint.mFrictionConstraint2.SetTotalLambda(old_manifold.mFrictionLambda[1]);
				constraint.mAngularFrictionConstraint.SetTotalLambda(old_manifold.mAngularFrictionLambda);
			}
			else
			{
				constraint.mFrictionConstraint1.SetTotalLambda(0.0f);
				constraint.mFrictionConstraint2.SetTotalLambda(0.0f);
				constraint.mAngularFrictionConstraint.SetTotalLambda(0.0f);
			}
			constraint.CalculateFrictionConstraintProperties(constraint.mInvMass1, constraint.mInvMass2, inv_i1, inv_i2, r1, r2, inManifold.mWorldSpaceNormal, t1, t2, settings, Type1.Value, Type2.Value);

#if JPH_DEBUG_RENDERER
			// Draw the manifold
			if (sDrawContactManifolds)
				constraint.Draw(inBody1, inBody2, DebugRenderer.sInstance, mCache[mWriteCache], Color.sOrange);
		#endif // JPH_DEBUG_RENDERER
		}
		else
		{
			// Store the contact manifold in the cache
			for (int i = 0; i < num_contact_points; ++i)
			{
				// Convert to local space to the body
				Vec3 r1_ls = inverse_transform_body1 * inManifold.mRelativeContactPointsOn1[i];
				Vec3 r2_ls = inverse_transform_body2 * inManifold.mRelativeContactPointsOn2[i];

				// Create new contact point
				ref CachedContactPoint cp = ref new_manifold.mContactPoints[i];
				r1_ls.StoreFloat3(out cp.mPosition1);
				r2_ls.StoreFloat3(out cp.mPosition2);

				// Reset contact impulses, we haven't applied any
				cp.mNonPenetrationLambda = 0.0f;
			}

			new_manifold.mFrictionLambda[0] = 0.0f;
			new_manifold.mFrictionLambda[1] = 0.0f;
			new_manifold.mAngularFrictionLambda = 0.0f;
		}

		// Store cached contact point in body pair cache
		ref CachedBodyPair cbp = ref *(CachedBodyPair*)inBodyPairHandle;
		new_manifold.mNextWithSameBodyPair = cbp.mFirstCachedManifold;
		cbp.mFirstCachedManifold = new_manifold_handle;
	}

	/// <summary>
	/// Read the velocities from the motion properties
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private static void sGetVelocities(MotionProperties inMotionProperties1, MotionProperties inMotionProperties2, out Vec3 outLinearVelocity1, out Vec3 outAngularVelocity1, out Vec3 outLinearVelocity2, out Vec3 outAngularVelocity2, EMotionType Type1, EMotionType Type2)
	{
		outLinearVelocity1 = default;
		outAngularVelocity1 = default;
		outLinearVelocity2 = default;
		outAngularVelocity2 = default;

		if (Type1 != EMotionType.Static)
		{
			outLinearVelocity1 = inMotionProperties1.GetLinearVelocity();
			outAngularVelocity1 = inMotionProperties1.GetAngularVelocity();
		}
		else
		{
#if DEBUG
			outLinearVelocity1 = Vec3.sNaN();
#endif
#if DEBUG
			outAngularVelocity1 = Vec3.sNaN();
#endif
		}

		if (Type2 != EMotionType.Static)
		{
			outLinearVelocity2 = inMotionProperties2.GetLinearVelocity();
			outAngularVelocity2 = inMotionProperties2.GetAngularVelocity();
		}
		else
		{
#if DEBUG
			outLinearVelocity2 = Vec3.sNaN();
#endif
#if DEBUG
			outAngularVelocity2 = Vec3.sNaN();
#endif
		}
	}

	/// <summary>
	/// Apply changed velocities to the motion properties
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private static void sSetVelocities(MotionProperties ioMotionProperties1, MotionProperties ioMotionProperties2, Vec3Arg inLinearVelocity1, Vec3Arg inAngularVelocity1, Vec3Arg inLinearVelocity2, Vec3Arg inAngularVelocity2, EMotionType Type1, EMotionType Type2)
	{
		if (Type1 == EMotionType.Dynamic)
		{
			ioMotionProperties1.ApplyLinearVelocityStep(inLinearVelocity1);
			ioMotionProperties1.ApplyAngularVelocityStep(inAngularVelocity1);
		}

		if (Type2 == EMotionType.Dynamic)
		{
			ioMotionProperties2.ApplyLinearVelocityStep(inLinearVelocity2);
			ioMotionProperties2.ApplyAngularVelocityStep(inAngularVelocity2);
		}
	}

	/// <summary>
	/// Internal helper function to warm start contact constraint. Templated to the motion type to reduce the amount of branches and calculations.
	/// </summary>
	private static void sWarmStartConstraint<Type1, Type2>(ref ContactConstraint ioConstraint, MotionProperties ioMotionProperties1, MotionProperties ioMotionProperties2, float inWarmStartImpulseRatio) where Type1 : struct, IMotionTypeArg where Type2 : struct, IMotionTypeArg
	{
		ref ContactConstraint constraint = ref ioConstraint;

		bool any_impulse_applied = false;

		// Calculate tangents
		Vec3 t1, t2;
		constraint.GetTangents(out t1, out t2);

		// Get velocities
		Vec3 linear_velocity1, angular_velocity1, linear_velocity2, angular_velocity2;
		sGetVelocities(ioMotionProperties1, ioMotionProperties2, out linear_velocity1, out angular_velocity1, out linear_velocity2, out angular_velocity2, Type1.Value, Type2.Value);

		Vec3 ws_normal = constraint.GetWorldSpaceNormal();

		// Warm starting: Apply impulse from last frame
		if (constraint.mFrictionConstraint1.IsActive() && constraint.mFrictionConstraint1.WarmStart(ref linear_velocity1, ref angular_velocity1, ref linear_velocity2, ref angular_velocity2, constraint.mInvMass1, constraint.mInvMass2, t1, inWarmStartImpulseRatio, Type1.Value, Type2.Value))
			any_impulse_applied = true;
		if (constraint.mFrictionConstraint2.IsActive() && constraint.mFrictionConstraint2.WarmStart(ref linear_velocity1, ref angular_velocity1, ref linear_velocity2, ref angular_velocity2, constraint.mInvMass1, constraint.mInvMass2, t2, inWarmStartImpulseRatio, Type1.Value, Type2.Value))
			any_impulse_applied = true;
		if (constraint.mAngularFrictionConstraint.IsActive() && constraint.mAngularFrictionConstraint.WarmStart(ref angular_velocity1, ref angular_velocity2, inWarmStartImpulseRatio, Type1.Value, Type2.Value))
			any_impulse_applied = true;

		// Port: count and inverse masses read once, points walked by reference (see sSolveVelocityConstraint)
		{
			float inv_mass1 = constraint.mInvMass1, inv_mass2 = constraint.mInvMass2;
			ref WorldContactPoint wcp = ref constraint.mContactPoints[0];
			for (uint32 i = 0, n = constraint.mNumContactPoints; i < n; ++i, wcp = ref Unsafe.Add(ref wcp, 1))
			{
				if (wcp.mNonPenetrationConstraint.WarmStart(ref linear_velocity1, ref angular_velocity1, ref linear_velocity2, ref angular_velocity2, inv_mass1, inv_mass2, ws_normal, inWarmStartImpulseRatio, Type1.Value, Type2.Value))
					any_impulse_applied = true;
			}
		}

		// Apply changed velocities
		if (any_impulse_applied)
			sSetVelocities(ioMotionProperties1, ioMotionProperties2, linear_velocity1, angular_velocity1, linear_velocity2, angular_velocity2, Type1.Value, Type2.Value);
	}

	/// <summary>
	/// Internal helper function to solve a single velocity constraint. Templated to the motion type to reduce the amount of branches and calculations.
	/// </summary>
	private static bool sSolveVelocityConstraint<Type1, Type2>(ref ContactConstraint ioConstraint, MotionProperties ioMotionProperties1, MotionProperties ioMotionProperties2) where Type1 : struct, IMotionTypeArg where Type2 : struct, IMotionTypeArg
	{
		ref ContactConstraint constraint = ref ioConstraint;

		bool any_impulse_applied = false;

		// Calculate tangents
		Vec3 t1, t2;
		constraint.GetTangents(out t1, out t2);

		// Get velocities
		Vec3 linear_velocity1, angular_velocity1, linear_velocity2, angular_velocity2;
		sGetVelocities(ioMotionProperties1, ioMotionProperties2, out linear_velocity1, out angular_velocity1, out linear_velocity2, out angular_velocity2, Type1.Value, Type2.Value);

		bool linear_friction_active = constraint.mFrictionConstraint1.IsActive() || constraint.mFrictionConstraint2.IsActive();
		bool angular_friction_active = constraint.mAngularFrictionConstraint.IsActive();

		// Calculate max impulse that can be applied. Note that we're using the non-penetration impulse from the previous iteration here.
		// We do this because non-penetration is more important so is solved last (the last things that are solved in an iterative solver
		// contribute the most).
		float max_linear_lambda = 0.0f, max_angular_lambda = 0.0f;
		if (linear_friction_active || angular_friction_active)
		{
			// Port: walk the contact points with a reference instead of indexing them (no bounds check or address
			// computation per point), as the source's loop over its array does
			ref WorldContactPoint wcp = ref constraint.mContactPoints[0];
			for (uint32 i = 0, n = constraint.mNumContactPoints; i < n; ++i, wcp = ref Unsafe.Add(ref wcp, 1))
			{
				float lambda = wcp.mNonPenetrationConstraint.GetTotalLambda();
				max_linear_lambda += lambda;
				max_angular_lambda += wcp.mDistanceToFrictionCenter * lambda;
			}
			max_linear_lambda *= constraint.mCombinedFriction;
			max_angular_lambda *= constraint.mCombinedFriction;
		}

		// First apply friction constraint (non-penetration is more important than friction)
		if (linear_friction_active)
		{
			// Calculate impulse to stop motion in tangential direction
			float lambda1 = constraint.mFrictionConstraint1.SolveVelocityConstraintGetTotalLambda(linear_velocity1, angular_velocity1, linear_velocity2, angular_velocity2, t1, Type1.Value, Type2.Value);
			float lambda2 = constraint.mFrictionConstraint2.SolveVelocityConstraintGetTotalLambda(linear_velocity1, angular_velocity1, linear_velocity2, angular_velocity2, t2, Type1.Value, Type2.Value);

			// If the total lambda that we will apply is too large, scale it back
			float total_lambda_sq = Square(lambda1) + Square(lambda2);
			if (total_lambda_sq > Square(max_linear_lambda) + FLT_MIN) // ensure total_lambda_sq > FLT_MIN to avoid division by zero in MulRSqrtApproximate
			{
				float scale = MulRSqrtApproximate(max_linear_lambda, total_lambda_sq);
				lambda1 *= scale;
				lambda2 *= scale;
			}

			// Apply the friction impulse
			if (constraint.mFrictionConstraint1.SolveVelocityConstraintApplyLambda(ref linear_velocity1, ref angular_velocity1, ref linear_velocity2, ref angular_velocity2, constraint.mInvMass1, constraint.mInvMass2, t1, lambda1, Type1.Value, Type2.Value))
				any_impulse_applied = true;
			if (constraint.mFrictionConstraint2.SolveVelocityConstraintApplyLambda(ref linear_velocity1, ref angular_velocity1, ref linear_velocity2, ref angular_velocity2, constraint.mInvMass1, constraint.mInvMass2, t2, lambda2, Type1.Value, Type2.Value))
				any_impulse_applied = true;
		}

		// Apply angular friction
		Vec3 ws_normal = constraint.GetWorldSpaceNormal();
		if (angular_friction_active && constraint.mAngularFrictionConstraint.SolveVelocityConstraint(ref angular_velocity1, ref angular_velocity2, ws_normal, -max_angular_lambda, max_angular_lambda, Type1.Value, Type2.Value))
			any_impulse_applied = true;

		// Then apply all non-penetration constraints
		// Port: the point count and the inverse masses are read once before the loop. The source reads them as members in the
		// loop and clang keeps them in registers; RyuJIT reloads them after every store of a total lambda into the constraint,
		// since it cannot tell the store does not alias them. The points are walked by reference (see above).
		{
			float inv_mass1 = constraint.mInvMass1, inv_mass2 = constraint.mInvMass2;
			ref WorldContactPoint wcp = ref constraint.mContactPoints[0];
			for (uint32 i = 0, n = constraint.mNumContactPoints; i < n; ++i, wcp = ref Unsafe.Add(ref wcp, 1))
			{
				// Calculate impulse
				float total_lambda = wcp.mNonPenetrationConstraint.SolveVelocityConstraintGetTotalLambda(linear_velocity1, angular_velocity1, linear_velocity2, angular_velocity2, ws_normal, Type1.Value, Type2.Value);

				// Contact constraints can only push and not pull
				// Port: scalar fmax (clang emits fcsel for the source's ternary; RyuJIT keeps a branch and does not if-convert in loops).
				// Differs from the ternary only for -0, which cannot occur: the sum is the previous lambda (never -0) plus a product.
				total_lambda = MathF.Max(total_lambda, 0.0f);

				// Apply impulse
				if (wcp.mNonPenetrationConstraint.SolveVelocityConstraintApplyLambda(ref linear_velocity1, ref angular_velocity1, ref linear_velocity2, ref angular_velocity2, inv_mass1, inv_mass2, ws_normal, total_lambda, Type1.Value, Type2.Value))
					any_impulse_applied = true;
			}
		}

		if (!any_impulse_applied)
			return false;

		sSetVelocities(ioMotionProperties1, ioMotionProperties2, linear_velocity1, angular_velocity1, linear_velocity2, angular_velocity2, Type1.Value, Type2.Value);
		return true;
	}

	/// <summary>
	/// Internal helper function to store lambdas applied during sSolveVelocityConstraint.
	/// </summary>
	private static unsafe void sStoreAppliedImpulses<Type1, Type2>(ref ContactConstraint ioConstraint, ref ManifoldCache inManifoldCache) where Type1 : struct, IMotionTypeArg where Type2 : struct, IMotionTypeArg
	{
		ref ContactConstraint constraint = ref ioConstraint;
		ref CachedManifold cached_manifold = ref inManifoldCache.FromHandle(constraint.mCachedManifoldHandle)->GetValue();

		for (uint32 i = 0; i < constraint.mNumContactPoints; ++i)
		{
			ref readonly WorldContactPoint wcp = ref constraint.mContactPoints[(int)i];
			ref CachedContactPoint ccp = ref cached_manifold.mContactPoints[(int)i];
			ccp.mNonPenetrationLambda = wcp.mNonPenetrationConstraint.GetTotalLambda();
		}

		cached_manifold.mFrictionLambda[0] = constraint.mFrictionConstraint1.GetTotalLambda();
		cached_manifold.mFrictionLambda[1] = constraint.mFrictionConstraint2.GetTotalLambda();
		cached_manifold.mAngularFrictionLambda = constraint.mAngularFrictionConstraint.GetTotalLambda();
	}

	/// <summary>
	/// Internal helper function to solve a single position constraint. Templated to the motion type to reduce the amount of branches and calculations.
	/// </summary>
	private static unsafe bool sSolvePositionConstraint<Type1, Type2>(ref ContactConstraint ioConstraint, Body ioBody1, Body ioBody2, in PhysicsSettings inSettings, in ManifoldCache inManifoldCache) where Type1 : struct, IMotionTypeArg where Type2 : struct, IMotionTypeArg
	{
		ref ContactConstraint constraint = ref ioConstraint;
		ref CachedManifold cached_manifold = ref inManifoldCache.FromHandle(constraint.mCachedManifoldHandle)->GetValue();

		// Get rotation
		Mat44 rotation1 = Mat44.sRotation(ioBody1.GetRotation());
		Mat44 rotation2 = Mat44.sRotation(ioBody2.GetRotation());

		Vec3 ws_normal = constraint.GetWorldSpaceNormal();

		Vec3 delta_com = (Vec3)(ioBody1.GetCenterOfMassPosition() - ioBody2.GetCenterOfMassPosition());

		bool any_impulse_applied = false;

		// Port: the point count, inverse masses, inertia scales and settings are read once and the points are walked by
		// reference (see sSolveVelocityConstraint)
		float inv_mass1 = constraint.mInvMass1, inv_mass2 = constraint.mInvMass2;
		float inv_inertia_scale1 = constraint.mInvInertiaScale1, inv_inertia_scale2 = constraint.mInvInertiaScale2;
		float penetration_slop = inSettings.mPenetrationSlop, max_penetration = inSettings.mMaxPenetrationDistance, baumgarte = inSettings.mBaumgarte;
		ref WorldContactPoint wcp = ref constraint.mContactPoints[0];
		ref CachedContactPoint ccp = ref cached_manifold.mContactPoints[0];
		for (uint32 i = 0, n = constraint.mNumContactPoints; i < n; ++i, wcp = ref Unsafe.Add(ref wcp, 1), ccp = ref Unsafe.Add(ref ccp, 1))
		{
			// Calculate new contact point positions in world space relative to center of mass (the bodies may have moved)
			Vec3 r1 = rotation1.Multiply3x3(Vec3.sLoadFloat3Unsafe(ccp.mPosition1));
			Vec3 r2 = rotation2.Multiply3x3(Vec3.sLoadFloat3Unsafe(ccp.mPosition2));

			// Calculate separation along the normal (negative if interpenetrating)
			// Allow a little penetration by default (PhysicsSettings::mPenetrationSlop) to avoid jittering between contact/no-contact which wipes out the contact cache and warm start impulses
			// Clamp penetration to a max PhysicsSettings::mMaxPenetrationDistance so that we don't apply a huge impulse if we're penetrating a lot
			// Port: the source's max(x, -max_penetration) with x computed once
			float separation = (r2 - r1 - delta_com).Dot(ws_normal) + penetration_slop;
			separation = separation < -max_penetration ? -max_penetration : separation;

			// Only enforce constraint when separation < 0 (otherwise we're apart)
			if (separation < 0.0f)
			{
				// Calculate scaled inertia
				Mat44 inv_i1;
				if (Type1.Value == EMotionType.Dynamic)
					inv_i1 = ioBody1.GetMotionPropertiesUnchecked().GetScaledInverseInertiaForRotationInlined(rotation1, inv_inertia_scale1);
				else
					inv_i1 = Mat44.sZero();

				Mat44 inv_i2;
				if (Type2.Value == EMotionType.Dynamic)
					inv_i2 = ioBody2.GetMotionPropertiesUnchecked().GetScaledInverseInertiaForRotationInlined(rotation2, inv_inertia_scale2);
				else
					inv_i2 = Mat44.sZero();

				// Update constraint properties (bodies may have moved)
				wcp.mNonPenetrationConstraint.CalculateConstraintProperties(inv_mass1, inv_i1, r1, inv_mass2, inv_i2, r2, ws_normal, Type1.Value, Type2.Value);

				// Solve position errors
				if (wcp.mNonPenetrationConstraint.SolvePositionConstraint(ioBody1, inv_mass1, ioBody2, inv_mass2, ws_normal, separation, baumgarte, Type1.Value, Type2.Value))
					any_impulse_applied = true;
			}
		}

		return any_impulse_applied;
	}

	/// <summary>
	/// The main physics settings instance
	/// </summary>
	// The source holds a const reference to PhysicsSystem::mPhysicsSettings; this is a copy, kept equal to it by SetPhysicsSettings, which PhysicsSystem::SetPhysicsSettings calls
	private PhysicsSettings mPhysicsSettings;

	/// <summary>
	/// Listener that is notified whenever a contact point between two bodies is added/updated/removed
	/// </summary>
	private ContactListener? mContactListener = null;

	/// <summary>
	/// Functions that are used to combine friction and restitution of 2 bodies
	/// </summary>
	private static float mCombineFriction_Lambda(Body inBody1, in SubShapeID inSubShapeID1, Body inBody2, in SubShapeID inSubShapeID2) { return Sqrt(inBody1.GetFriction() * inBody2.GetFriction()); }
	private static float mCombineRestitution_Lambda(Body inBody1, in SubShapeID inSubShapeID1, Body inBody2, in SubShapeID inSubShapeID2) { return (inBody1.GetRestitution() < inBody2.GetRestitution() ? inBody2.GetRestitution() : inBody1.GetRestitution()); }
	private unsafe delegate*<Body, in SubShapeID, Body, in SubShapeID, float> mCombineFriction = &mCombineFriction_Lambda;
	private unsafe delegate*<Body, in SubShapeID, Body, in SubShapeID, float> mCombineRestitution = &mCombineRestitution_Lambda;

	/// <summary>
	/// The constraints that were added this frame
	/// </summary>
	// Cast to ContactConstraint<MotionType1, MotionType2> depending on the motion types of the bodies in the constraint
	// Port: the source's uint8 *, each constraint only occupies its used contact points
	private unsafe byte* mConstraints = null;

	/// <summary>
	/// The constraint that starts at the given byte offset in the constraint buffer
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private static unsafe ref ContactConstraint sConstraintAt(byte* inConstraints, uint32 inOffset)
	{
		return ref Unsafe.AsRef<ContactConstraint>(inConstraints + inOffset);
	}

	/// <summary>
	/// The first element of the array of bodies, indexed by BodyID::GetIndex. Port: replaces the Body pointers of the source's constraints, see ContactConstraint.
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private ref Body GetBodiesBase()
	{
		return ref MemoryMarshal.GetReference(CollectionsMarshal.AsSpan(mUpdateContext.mBodyManager.GetBodies()));
	}

	/// <summary>
	/// Maps from constraint index to offset in mConstraints
	/// </summary>
	private unsafe uint32* mConstraintIdxToOffset = null;
	private uint32 mMaxConstraints = 0;
	private uint64 mNumConstraintsAndNextConstraintOffset = 0; // Lower 32 bits: number of constraints, upper 32 bits next constraint offset

	/// <summary>
	/// Context used for this physics update
	/// </summary>
	private PhysicsUpdateContext mUpdateContext;

	// The lambda of SortContacts, as a struct so that QuickSort is compiled for it (see ILess)
	private readonly struct SortContacts_Less : ILess<uint32>
	{
		private readonly unsafe byte* mConstraints;
		public unsafe SortContacts_Less(byte* inConstraints) { mConstraints = inConstraints; }

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public unsafe bool Invoke(uint32 inLHS, uint32 inRHS)
		{
			ref ContactConstraint lhs = ref sConstraintAt(mConstraints, inLHS);
			ref ContactConstraint rhs = ref sConstraintAt(mConstraints, inRHS);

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
