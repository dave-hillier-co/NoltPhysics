// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// class Body;
// class CollideShapeResult;

/// <summary>
/// Array of contact points
/// </summary>
// using ContactPoints = StaticArray<Vec3, 64>;

/// <summary>
/// Manifold class, describes the contact surface between two bodies
/// </summary>
public struct ContactManifold
{
	/// <summary>
	/// Swaps shape 1 and 2
	/// </summary>
	public readonly ContactManifold SwapShapes()
	{
		// return { mBaseOffset, -mWorldSpaceNormal, mPenetrationDepth, mSubShapeID2, mSubShapeID1, mRelativeContactPointsOn2, mRelativeContactPointsOn1 };
		return new ContactManifold
		{
			mBaseOffset = mBaseOffset,
			mWorldSpaceNormal = -mWorldSpaceNormal,
			mPenetrationDepth = mPenetrationDepth,
			mSubShapeID1 = mSubShapeID2,
			mSubShapeID2 = mSubShapeID1,
			mRelativeContactPointsOn1 = mRelativeContactPointsOn2,
			mRelativeContactPointsOn2 = mRelativeContactPointsOn1
		};
	}

	/// <summary>
	/// Access to the world space contact positions
	/// </summary>
	/// <summary>Perf: SwapShapes writing into outManifold (every field) instead of returning a copy; outManifold must not be this</summary>
	public readonly void SwapShapes(out ContactManifold outManifold)
	{
		// Perf: the source builds the result with the StaticArray copy constructor, which copies only the used contact points;
		// ContactManifold is unmanaged, so the arrays are copied with InitCopy into the uninitialised result instead of whole
		System.Runtime.CompilerServices.Unsafe.SkipInit(out outManifold);
		outManifold.mBaseOffset = mBaseOffset;
		outManifold.mWorldSpaceNormal = -mWorldSpaceNormal;
		outManifold.mPenetrationDepth = mPenetrationDepth;
		outManifold.mSubShapeID1 = mSubShapeID2;
		outManifold.mSubShapeID2 = mSubShapeID1;
		outManifold.mRelativeContactPointsOn1.InitCopy(mRelativeContactPointsOn2);
		outManifold.mRelativeContactPointsOn2.InitCopy(mRelativeContactPointsOn1);
	}

	public readonly RVec3 GetWorldSpaceContactPointOn1(uint inIndex) { return mBaseOffset + mRelativeContactPointsOn1[inIndex]; }

	/// <summary>
	/// Access to the world space contact positions
	/// </summary>
	public readonly RVec3 GetWorldSpaceContactPointOn2(uint inIndex) { return mBaseOffset + mRelativeContactPointsOn2[inIndex]; }

	/// <summary>
	/// Offset to which all the contact points are relative
	/// </summary>
	public RVec3 mBaseOffset;

	/// <summary>
	/// Normal for this manifold, direction along which to move body 2 out of collision along the shortest path
	/// </summary>
	public Vec3 mWorldSpaceNormal;

	/// <summary>
	/// Penetration depth (move shape 2 by this distance to resolve the collision). If this value is negative, this is a speculative contact point and may not actually result in a velocity change as during solving the bodies may not actually collide.
	/// </summary>
	public float mPenetrationDepth;

	/// <summary>
	/// Sub shapes that formed this manifold (note that when multiple manifolds are combined because they're coplanar, we lose some information here because we only keep track of one sub shape pair that we encounter, see description at Body::SetUseManifoldReduction)
	/// </summary>
	public SubShapeID mSubShapeID1;

	public SubShapeID mSubShapeID2;

	/// <summary>
	/// Contact points on the surface of shape 1 relative to mBaseOffset.
	/// </summary>
	public ContactPoints mRelativeContactPointsOn1;

	/// <summary>
	/// Contact points on the surface of shape 2 relative to mBaseOffset. If there's no penetration, this will be the same as mRelativeContactPointsOn1. If there is penetration they will be different.
	/// </summary>
	public ContactPoints mRelativeContactPointsOn2;
}

/// <summary>
/// When a contact point is added or persisted, the callback gets a chance to override certain properties of the contact constraint.
/// The values are filled in with their defaults by the system so the callback doesn't need to modify anything, but it can if it wants to.
/// </summary>
public struct ContactSettings
{
	/// <summary>
	/// Combined friction for the body pair (see: PhysicsSystem::SetCombineFriction)
	/// </summary>
	public float mCombinedFriction;

	/// <summary>
	/// Combined restitution for the body pair (see: PhysicsSystem::SetCombineRestitution)
	/// </summary>
	public float mCombinedRestitution;

	/// <summary>
	/// Scale factor for the inverse mass of body 1 (0 = infinite mass, 1 = use original mass, 2 = body has half the mass). For the same contact pair, you should strive to keep the value the same over time.
	/// </summary>
	public float mInvMassScale1 = 1.0f;

	/// <summary>
	/// Scale factor for the inverse inertia of body 1 (usually same as mInvMassScale1)
	/// </summary>
	public float mInvInertiaScale1 = 1.0f;

	/// <summary>
	/// Scale factor for the inverse mass of body 2 (0 = infinite mass, 1 = use original mass, 2 = body has half the mass). For the same contact pair, you should strive to keep the value the same over time.
	/// </summary>
	public float mInvMassScale2 = 1.0f;

	/// <summary>
	/// Scale factor for the inverse inertia of body 2 (usually same as mInvMassScale2)
	/// </summary>
	public float mInvInertiaScale2 = 1.0f;

	/// <summary>
	/// If the contact should be treated as a sensor vs body contact (no collision response)
	/// </summary>
	public bool mIsSensor;

	/// <summary>
	/// Relative linear surface velocity between the bodies (world space surface velocity of body 2 - world space surface velocity of body 1), can be used to create a conveyor belt effect
	/// </summary>
	public Vec3 mRelativeLinearSurfaceVelocity = Vec3.sZero();

	/// <summary>
	/// Relative angular surface velocity between the bodies (world space angular surface velocity of body 2 - world space angular surface velocity of body 1). Note that this angular velocity is relative to the center of mass of body 1, so if you want it relative to body 2's center of mass you need to add body 2 angular velocity x (body 1 world space center of mass - body 2 world space center of mass) to mRelativeLinearSurfaceVelocity.
	/// </summary>
	public Vec3 mRelativeAngularSurfaceVelocity = Vec3.sZero();

	// Default member initialisers in the source: explicit parameterless constructor
	public ContactSettings() { }
}

/// <summary>
/// Return value for the OnContactValidate callback. Determines if the contact is being processed or not.
/// Results are ordered so that the strongest accept has the lowest number and the strongest reject the highest number (which allows for easy combining of results)
/// </summary>
public enum ValidateResult
{
	/// <summary>
	/// Accept this and any further contact points for this body pair
	/// </summary>
	AcceptAllContactsForThisBodyPair,

	/// <summary>
	/// Accept this contact only (and continue calling this callback for every contact manifold for the same body pair)
	/// </summary>
	AcceptContact,

	/// <summary>
	/// Reject this contact only (but process any other contact manifolds for the same body pair)
	/// </summary>
	RejectContact,

	/// <summary>
	/// Rejects this and any further contact points for this body pair
	/// </summary>
	RejectAllContactsForThisBodyPair
}

/// <summary>
/// A listener class that receives collision contact events. It can be registered through PhysicsSystem::SetContactListener.
/// Only a single contact listener can be registered. A common pattern is to create a contact listener that casts Body::GetUserData
/// to a game object and then forwards the call to a handler specific for that game object.
/// Typically this is done on both objects involved in a collision event.
///
/// Note that contact listener callbacks are called from multiple threads at the same time when all bodies are locked, this means you cannot
/// use PhysicsSystem::GetBodyInterface / PhysicsSystem::GetBodyLockInterface but must use PhysicsSystem::GetBodyInterfaceNoLock / PhysicsSystem::GetBodyLockInterfaceNoLock instead.
/// If you use a locking interface, the simulation will deadlock. You're only allowed to read from the bodies and you can't change physics state.
///
/// While a callback can come from multiple threads, all callbacks relating to a single body pair are serialized.
/// For EMotionQuality::Discrete bodies, during every 'collision step' in a PhysicsSystem::Update, you will receive at most one OnContactAdded/Persisted/Removed call per body/sub shape pair.
/// For EMotionQuality::LinearCast bodies, you may get an OnContactAdded followed by an OnContactPersisted for the same body/sub shape pair.
/// This happens when a body collides both in the discrete and the continuous collision detection stage.
/// </summary>
public class ContactListener
{
	// Ensure virtual destructor: the defaulted virtual destructor is deleted

	/// <summary>
	/// Called after detecting a collision between a body pair, but before calling OnContactAdded and before adding the contact constraint.
	/// If the function rejects the contact, the contact will not be processed by the simulation.
	/// This is a rather expensive time to reject a contact point since a lot of the collision detection has happened already, make sure you
	/// filter out the majority of undesired body pairs through the ObjectLayerPairFilter that is registered on the PhysicsSystem.
	///
	/// This function may not be called again the next update if a contact persists and no new contact pairs between sub shapes are found.
	///
	/// Note that this callback is called when all bodies are locked, so don't use any locking functions! See detailed class description of ContactListener.
	///
	/// Body 1 will have a motion type that is larger or equal than body 2's motion type (order from large to small: dynamic -&gt; kinematic -&gt; static). When motion types are equal, they are ordered by BodyID.
	///
	/// The collision result (inCollisionResult) is reported relative to inBaseOffset.
	/// </summary>
	public virtual ValidateResult OnContactValidate(Body inBody1, Body inBody2, RVec3Arg inBaseOffset, in CollideShapeResult inCollisionResult) { return ValidateResult.AcceptAllContactsForThisBodyPair; }

	/// <summary>
	/// Called whenever a new contact point is detected.
	///
	/// Note that this callback is called when all bodies are locked, so don't use any locking functions! See detailed class description of ContactListener.
	///
	/// Body 1 and 2 will be sorted such that body 1 ID &lt; body 2 ID, so body 1 may not be dynamic.
	///
	/// Note that only active bodies will report contacts, as soon as a body goes to sleep the contacts between that body and all other
	/// bodies will receive an OnContactRemoved callback, if this is the case then Body::IsActive() will return false during the callback.
	///
	/// When contacts are added, the constraint solver has not run yet, so the collision impulse is unknown at that point.
	/// The velocities of inBody1 and inBody2 are the velocities before the contact has been resolved, so you can use this to
	/// estimate the collision impulse to e.g. determine the volume of the impact sound to play (see: EstimateCollisionResponse).
	/// </summary>
	public virtual void OnContactAdded(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings) { /* Do nothing */ }

	/// <summary>
	/// Called whenever a contact is detected that was also detected last update.
	///
	/// Note that this callback is called when all bodies are locked, so don't use any locking functions! See detailed class description of ContactListener.
	///
	/// Body 1 and 2 will be sorted such that body 1 ID &lt; body 2 ID, so body 1 may not be dynamic.
	///
	/// If the structure of the shape of a body changes between simulation steps (e.g. by adding/removing a child shape of a compound shape),
	/// it is possible that the same sub shape ID used to identify the removed child shape is now reused for a different child shape. The physics
	/// system cannot detect this, so may send a 'contact persisted' callback even though the contact is now on a different child shape. You can
	/// detect this by keeping the old shape (before adding/removing a part) around until the next PhysicsSystem::Update (when the OnContactPersisted
	/// callbacks are triggered) and resolving the sub shape ID against both the old and new shape to see if they still refer to the same child shape.
	/// </summary>
	public virtual void OnContactPersisted(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings) { /* Do nothing */ }

	/// <summary>
	/// Called whenever a contact was detected last update but is not detected anymore.
	///
	/// Note that this callback is called when all bodies are locked, so don't use any locking functions! See detailed class description of ContactListener.
	///
	/// Beware when trying to access the bodies at the time of callback:
	/// - Some properties of the bodies are being modified from another thread at the same time.
	/// Things that the simulation doesn't modify are safe to read (e.g. user data, if sensor, if added to system etc.).
	/// Things that the simulation does modify (e.g. position, rotation, velocity, bounding box) are not safe to read.
	/// Checking Body::IsActive may return that the body is active but another thread can be in the process of making it go to sleep.
	/// Writing to the bodies is not allowed.
	/// - The body may have been removed and destroyed (you'll receive an OnContactRemoved callback in the PhysicsSystem::Update after the body has been removed). Check that the body still exists.
	///
	/// If you need the properties that are being written, cache what you need in the OnContactAdded and OnContactPersisted callbacks and store it in a separate structure to use during this callback.
	/// Alternatively, you could just record that the contact was removed and process it after PhysicsSystem::Update.
	///
	/// Body 1 and 2 will be sorted such that body 1 ID &lt; body 2 ID, so body 1 may not be dynamic.
	///
	/// The sub shape IDs were created in the previous simulation step, so if the structure of a shape changes (e.g. by adding/removing a child shape of a compound shape),
	/// the sub shape ID may not be valid / may not point to the same sub shape anymore.
	/// If you want to know if this is the last contact between the two bodies, use PhysicsSystem::WereBodiesInContact.
	/// </summary>
	public virtual void OnContactRemoved(in SubShapeIDPair inSubShapePair) { /* Do nothing */ }
}
