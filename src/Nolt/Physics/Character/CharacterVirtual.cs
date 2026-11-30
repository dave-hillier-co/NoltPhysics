// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Contains the configuration of a character
/// </summary>
public class CharacterVirtualSettings : CharacterBaseSettings
{
	/// <summary>
	/// Constructor
	/// </summary>
	public CharacterVirtualSettings() { }

	public CharacterVirtualSettings(CharacterVirtualSettings inRHS) : base(inRHS)
	{
		mID = inRHS.mID;
		mMass = inRHS.mMass;
		mMaxStrength = inRHS.mMaxStrength;
		mShapeOffset = inRHS.mShapeOffset;
		mBackFaceMode = inRHS.mBackFaceMode;
		mPredictiveContactDistance = inRHS.mPredictiveContactDistance;
		mMaxCollisionIterations = inRHS.mMaxCollisionIterations;
		mMaxConstraintIterations = inRHS.mMaxConstraintIterations;
		mMinTimeRemaining = inRHS.mMinTimeRemaining;
		mCollisionTolerance = inRHS.mCollisionTolerance;
		mCharacterPadding = inRHS.mCharacterPadding;
		mMaxNumHits = inRHS.mMaxNumHits;
		mHitReductionCosMaxAngle = inRHS.mHitReductionCosMaxAngle;
		mPenetrationRecoverySpeed = inRHS.mPenetrationRecoverySpeed;
		mInnerBodyShape = inRHS.mInnerBodyShape;
		mInnerBodyIDOverride = inRHS.mInnerBodyIDOverride;
		mInnerBodyLayer = inRHS.mInnerBodyLayer;
	}

	/// <summary>
	/// ID to give to this character. This is used for deterministically sorting and as an identifier to represent the character in the contact removal callback.
	/// </summary>
	public CharacterID mID = CharacterID.sNextCharacterID();

	/// <summary>
	/// Character mass (kg). Used to push down objects with gravity when the character is standing on top.
	/// </summary>
	public float mMass = 70.0f;

	/// <summary>
	/// Maximum force with which the character can push other bodies (N).
	/// </summary>
	public float mMaxStrength = 100.0f;

	/// <summary>
	/// An extra offset applied to the shape in local space. This allows applying an extra offset to the shape in local space.
	/// </summary>
	public Vec3 mShapeOffset = Vec3.sZero();

	/// <summary>
	/// @name Movement settings
	/// When colliding with back faces, the character will not be able to move through back facing triangles. Use this if you have triangles that need to collide on both sides.
	/// </summary>
	public EBackFaceMode mBackFaceMode = EBackFaceMode.CollideWithBackFaces;
	/// <summary>How far to scan outside of the shape for predictive contacts. A value of 0 will most likely cause the character to get stuck as it cannot properly calculate a sliding direction anymore. A value that's too high will cause ghost collisions.</summary>
	public float mPredictiveContactDistance = 0.1f;
	/// <summary>Max amount of collision loops</summary>
	public uint mMaxCollisionIterations = 5;
	/// <summary>How often to try stepping in the constraint solving</summary>
	public uint mMaxConstraintIterations = 15;
	/// <summary>Early out condition: If this much time is left to simulate we are done</summary>
	public float mMinTimeRemaining = 1.0e-4f;
	/// <summary>How far we're willing to penetrate geometry</summary>
	public float mCollisionTolerance = 1.0e-3f;
	/// <summary>How far we try to stay away from the geometry, this ensures that the sweep will hit as little as possible lowering the collision cost and reducing the risk of getting stuck</summary>
	public float mCharacterPadding = 0.02f;
	/// <summary>Max num hits to collect in order to avoid excess of contact points collection</summary>
	public uint mMaxNumHits = 256;
	/// <summary>Cos(angle) where angle is the maximum angle between two hits contact normals that are allowed to be merged during hit reduction. Default is around 2.5 degrees. Set to -1 to turn off.</summary>
	public float mHitReductionCosMaxAngle = 0.999f;
	/// <summary>This value governs how fast a penetration will be resolved, 0 = nothing is resolved, 1 = everything in one update</summary>
	public float mPenetrationRecoverySpeed = 1.0f;

	/// <summary>
	/// This character can optionally have an inner rigid body. This rigid body can be used to give the character presence in the world. When set it means that:
	/// - Regular collision checks (e.g. NarrowPhaseQuery::CastRay) will collide with the rigid body (they cannot collide with CharacterVirtual since it is not added to the broad phase)
	/// - Regular contact callbacks will be called through the ContactListener (next to the ones that will be passed to the CharacterContactListener)
	/// - Fast moving objects of motion quality LinearCast will not be able to pass through the CharacterVirtual in 1 time step
	/// </summary>
	public Shape mInnerBodyShape;

	/// <summary>
	/// For a deterministic simulation, it is important to have a deterministic body ID. When set and when mInnerBodyShape is specified,
	/// the inner body will be created with this specified ID instead of a generated ID.
	/// </summary>
	public BodyID mInnerBodyIDOverride = new BodyID();

	/// <summary>
	/// Layer that the inner rigid body will be added to
	/// </summary>
	public ObjectLayer mInnerBodyLayer = 0;
}

/// <summary>
/// This class contains settings that allow you to override the behavior of a character's collision response
/// </summary>
public struct CharacterContactSettings
{
	public CharacterContactSettings() { }

	/// <summary>
	/// True when the object can push the virtual character.
	/// </summary>
	public bool mCanPushCharacter = true;

	/// <summary>
	/// True when the virtual character can apply impulses (push) the body.
	/// Note that this only works against rigid bodies. Other CharacterVirtual objects can only be moved in their own update,
	/// so you must ensure that in their OnCharacterContactAdded mCanPushCharacter is true.
	/// </summary>
	public bool mCanReceiveImpulses = true;
}

/// <summary>
/// Uniquely identifies a contact between a character and another body or character
/// </summary>
public struct CharacterContactKey : IHashable, IEquatable<CharacterContactKey>
{
	/// <summary>
	/// Constructor
	/// </summary>
	public CharacterContactKey()
	{
		mBodyB = new BodyID();
		mCharacterIDB = new CharacterID();
		mSubShapeIDB = new SubShapeID();
	}

	public CharacterContactKey(in CharacterContactKey inContact)
	{
		mBodyB = inContact.mBodyB;
		mCharacterIDB = inContact.mCharacterIDB;
		mSubShapeIDB = inContact.mSubShapeIDB;
	}

	public CharacterContactKey(in BodyID inBodyB, in SubShapeID inSubShapeID)
	{
		mBodyB = inBodyB;
		mCharacterIDB = new CharacterID();
		mSubShapeIDB = inSubShapeID;
	}

	public CharacterContactKey(in CharacterID inCharacterIDB, in SubShapeID inSubShapeID)
	{
		mBodyB = new BodyID();
		mCharacterIDB = inCharacterIDB;
		mSubShapeIDB = inSubShapeID;
	}

	// CharacterContactKey &operator = (const CharacterContactKey &inContact) = default;

	/// <summary>
	/// Checks if two contacts refer to the same body (or virtual character)
	/// </summary>
	public readonly bool IsSameBody(in CharacterContactKey inOther)
	{
		return mBodyB == inOther.mBodyB && mCharacterIDB == inOther.mCharacterIDB;
	}

	/// <summary>
	/// Equality operator
	/// </summary>
	public static bool operator ==(in CharacterContactKey inLHS, in CharacterContactKey inRHS)
	{
		return inLHS.mBodyB == inRHS.mBodyB && inLHS.mCharacterIDB == inRHS.mCharacterIDB && inLHS.mSubShapeIDB == inRHS.mSubShapeIDB;
	}

	public static bool operator !=(in CharacterContactKey inLHS, in CharacterContactKey inRHS)
	{
		return !(inLHS == inRHS);
	}

	public override bool Equals(object inObj)
	{
		return inObj is CharacterContactKey inRHS && this == inRHS;
	}

	// Port: so that the hash table's default KeyEqual (std::equal_to) compares without boxing
	public readonly bool Equals(CharacterContactKey inRHS)
	{
		return this == inRHS;
	}

	public override int GetHashCode()
	{
		return (int)GetHash();
	}

	/// <summary>
	/// Hash of this structure
	/// </summary>
	public readonly uint64 GetHash()
	{
		// static_assert(sizeof(BodyID) + sizeof(CharacterID) + sizeof(SubShapeID) == sizeof(CharacterContactKey), "No padding expected");
		return HashBytes(in this);
	}

	// Saving / restoring state for replay
	public readonly void SaveState(StateRecorder inStream)
	{
		inStream.Write(mBodyB);
		inStream.Write(mCharacterIDB);
		inStream.Write(mSubShapeIDB);
	}

	public void RestoreState(StateRecorder inStream)
	{
		inStream.Read(ref mBodyB);
		inStream.Read(ref mCharacterIDB);
		inStream.Read(ref mSubShapeIDB);
	}

	/// <summary>ID of body we're colliding with (if not invalid)</summary>
	public BodyID mBodyB = new BodyID();
	/// <summary>Character we're colliding with (if not invalid)</summary>
	public CharacterID mCharacterIDB = new CharacterID();
	/// <summary>Sub shape ID of body or character we're colliding with</summary>
	public SubShapeID mSubShapeIDB;
}

/// <summary>
/// Encapsulates a collision contact between a character and another rigid body / character
/// </summary>
public struct CharacterContact : IHashable
{
	// Members of CharacterContactKey

	/// <summary>
	/// Checks if two contacts refer to the same body (or virtual character)
	/// </summary>
	public readonly bool IsSameBody(in CharacterContactKey inOther)
	{
		return mBodyB == inOther.mBodyB && mCharacterIDB == inOther.mCharacterIDB;
	}

	/// <summary>
	/// Equality operator
	/// </summary>
	public static bool operator ==(in CharacterContact inLHS, in CharacterContact inRHS)
	{
		return inLHS.mBodyB == inRHS.mBodyB && inLHS.mCharacterIDB == inRHS.mCharacterIDB && inLHS.mSubShapeIDB == inRHS.mSubShapeIDB;
	}

	public static bool operator !=(in CharacterContact inLHS, in CharacterContact inRHS)
	{
		return !(inLHS == inRHS);
	}

	public override bool Equals(object inObj)
	{
		return inObj is CharacterContact inRHS && this == inRHS;
	}

	public override int GetHashCode()
	{
		return (int)GetHash();
	}

	/// <summary>
	/// Hash of this structure
	/// </summary>
	public readonly uint64 GetHash()
	{
		// static_assert(sizeof(BodyID) + sizeof(CharacterID) + sizeof(SubShapeID) == sizeof(CharacterContactKey), "No padding expected");
		CharacterContactKey key = this;
		return HashBytes(in key);
	}

	/// <summary>ID of body we're colliding with (if not invalid)</summary>
	public BodyID mBodyB = new BodyID();
	/// <summary>Character we're colliding with (if not invalid)</summary>
	public CharacterID mCharacterIDB = new CharacterID();
	/// <summary>Sub shape ID of body or character we're colliding with</summary>
	public SubShapeID mSubShapeIDB;

	public static implicit operator CharacterContactKey(in CharacterContact inValue)
	{
		CharacterContactKey outKey = new CharacterContactKey();
		outKey.mBodyB = inValue.mBodyB;
		outKey.mCharacterIDB = inValue.mCharacterIDB;
		outKey.mSubShapeIDB = inValue.mSubShapeIDB;
		return outKey;
	}

	// Members of CharacterContact

	public CharacterContact()
	{
		mBodyB = new BodyID();
		mCharacterIDB = new CharacterID();
		mSubShapeIDB = new SubShapeID();
	}

	// Saving / restoring state for replay
	public readonly void SaveState(StateRecorder inStream)
	{
		// CharacterContactKey::SaveState(inStream);
		inStream.Write(mBodyB);
		inStream.Write(mCharacterIDB);
		inStream.Write(mSubShapeIDB);

		inStream.Write(mPosition);
		inStream.Write(mLinearVelocity);
		inStream.Write(mContactNormal);
		inStream.Write(mSurfaceNormal);
		inStream.Write(mDistance);
		inStream.Write(mFraction);
		inStream.Write(mMotionTypeB);
		inStream.Write(mIsSensorB);
		inStream.Write(mHadCollision);
		inStream.Write(mWasDiscarded);
		inStream.Write(mCanPushCharacter);
		// Cannot store pointers to character B, user data and material
	}

	public void RestoreState(StateRecorder inStream)
	{
		// CharacterContactKey::RestoreState(inStream);
		inStream.Read(ref mBodyB);
		inStream.Read(ref mCharacterIDB);
		inStream.Read(ref mSubShapeIDB);

		inStream.Read(ref mPosition);
		inStream.Read(ref mLinearVelocity);
		inStream.Read(ref mContactNormal);
		inStream.Read(ref mSurfaceNormal);
		inStream.Read(ref mDistance);
		inStream.Read(ref mFraction);
		inStream.Read(ref mMotionTypeB);
		inStream.Read(ref mIsSensorB);
		inStream.Read(ref mHadCollision);
		inStream.Read(ref mWasDiscarded);
		inStream.Read(ref mCanPushCharacter);
		mCharacterB = null; // Cannot restore character B
		mUserData = 0; // Cannot restore user data
		mMaterial = PhysicsMaterial.sDefault; // Cannot restore material
	}

	/// <summary>Position where the character makes contact</summary>
	public RVec3 mPosition;
	/// <summary>Velocity of the contact point</summary>
	public Vec3 mLinearVelocity;
	/// <summary>Contact normal, pointing towards the character</summary>
	public Vec3 mContactNormal;
	/// <summary>Surface normal of the contact. Has been flipped if the contact is back facing (mIsBackFacingContact) and is equal to the contact normal if the contact normal is pointing up more.</summary>
	public Vec3 mSurfaceNormal;
	/// <summary>Distance to the contact &lt;= 0 means that it is an actual contact, &gt; 0 means predictive</summary>
	public float mDistance;
	/// <summary>Fraction along the path where this contact takes place</summary>
	public float mFraction;
	/// <summary>Motion type of B, used to determine the priority of the contact</summary>
	public EMotionType mMotionTypeB;
	/// <summary>If B is a sensor</summary>
	public bool mIsSensorB;
	/// <summary>Character we're colliding with (if not nullptr). Note that this may be a dangling pointer when accessed through GetActiveContacts(), use mCharacterIDB instead.</summary>
	public CharacterVirtual mCharacterB = null;
	/// <summary>User data of B</summary>
	public uint64 mUserData;
	/// <summary>Material of B</summary>
	public PhysicsMaterial mMaterial;
	/// <summary>If the character actually collided with the contact (can be false if a predictive contact never becomes a real one)</summary>
	public bool mHadCollision = false;
	/// <summary>If the contact validate callback chose to discard this contact or when the body is a sensor</summary>
	public bool mWasDiscarded = false;
	/// <summary>When true, the velocity of the contact point can push the character</summary>
	public bool mCanPushCharacter = true;
	/// <summary>If this contact came from a back facing triangle / collision shape</summary>
	public bool mIsBackFacingContact = false;
}

/// <summary>
/// This class receives callbacks when a virtual character hits something.
/// Once created, register it on a CharacterVirtual by using the character's SetListener method.
/// </summary>
public class CharacterContactListener
{
	/// <summary>
	/// Callback to adjust the velocity of a body as seen by the character. Can be adjusted to e.g. implement a conveyor belt or an inertial dampener system of a sci-fi space ship.
	/// Note that inBody2 is locked during the callback so you can read its properties freely.
	/// </summary>
	public virtual void OnAdjustBodyVelocity(CharacterVirtual inCharacter, Body inBody2, ref Vec3 ioLinearVelocity, ref Vec3 ioAngularVelocity) { /* Do nothing, the linear and angular velocity are already filled in */ }

	/// <summary>
	/// Checks if a character can collide with specified body. Return true if the contact is valid.
	/// </summary>
	public virtual bool OnContactValidate(CharacterVirtual inCharacter, in CharacterContact inContact) { return true; }

	/// <summary>
	/// Called whenever the character collides with a body for the first time.
	/// @param inCharacter Character that is being solved
	/// @param inContact Contact that we're colliding against
	/// @param ioSettings Settings returned by the contact callback to indicate how the character should behave
	/// </summary>
	public virtual void OnContactAdded(CharacterVirtual inCharacter, in CharacterContact inContact, ref CharacterContactSettings ioSettings) { /* Default do nothing */ }

	/// <summary>
	/// Called whenever the character persists colliding with a body.
	/// @param inCharacter Character that is being solved
	/// @param inContact Contact that we're colliding against
	/// @param ioSettings Settings returned by the contact callback to indicate how the character should behave
	/// </summary>
	public virtual void OnContactPersisted(CharacterVirtual inCharacter, in CharacterContact inContact, ref CharacterContactSettings ioSettings) { /* Default do nothing */ }

	/// <summary>
	/// Called whenever the character loses contact with a body.
	/// Note that there is no guarantee that the body or its sub shape still exists at this point. The body may have been deleted since the last update.
	/// @param inCharacter Character that is being solved
	/// @param inBodyID2 Body ID of body that is being hit
	/// @param inSubShapeID2 Sub shape ID of shape that is being hit
	/// </summary>
	public virtual void OnContactRemoved(CharacterVirtual inCharacter, in BodyID inBodyID2, in SubShapeID inSubShapeID2) { /* Default do nothing */ }

	/// <summary>
	/// Same as OnContactValidate but when colliding with a CharacterVirtual
	/// </summary>
	public virtual bool OnCharacterContactValidate(CharacterVirtual inCharacter, in CharacterContact inContact) { return true; }

	/// <summary>
	/// Same as OnContactAdded but when colliding with a CharacterVirtual
	/// </summary>
	public virtual void OnCharacterContactAdded(CharacterVirtual inCharacter, in CharacterContact inContact, ref CharacterContactSettings ioSettings) { /* Default do nothing */ }

	/// <summary>
	/// Same as OnContactPersisted but when colliding with a CharacterVirtual
	/// </summary>
	public virtual void OnCharacterContactPersisted(CharacterVirtual inCharacter, in CharacterContact inContact, ref CharacterContactSettings ioSettings) { /* Default do nothing */ }

	/// <summary>
	/// Same as OnContactRemoved but when colliding with a CharacterVirtual
	/// Note that inOtherCharacterID can be the ID of a character that has been deleted. This happens if the character was in contact with this character during the last update, but has been deleted since.
	/// </summary>
	public virtual void OnCharacterContactRemoved(CharacterVirtual inCharacter, in CharacterID inOtherCharacterID, in SubShapeID inSubShapeID2) { /* Default do nothing */ }

	/// <summary>
	/// Called whenever a contact is being used by the solver. Allows the listener to override the resulting character velocity (e.g. by preventing sliding along certain surfaces).
	/// @param inCharacter Character that is being solved
	/// @param inBodyID2 Body ID of body that is being hit
	/// @param inSubShapeID2 Sub shape ID of shape that is being hit
	/// @param inContactPosition World space contact position
	/// @param inContactNormal World space contact normal
	/// @param inContactVelocity World space velocity of contact point (e.g. for a moving platform)
	/// @param inContactMaterial Material of contact point
	/// @param inCharacterVelocity World space velocity of the character prior to hitting this contact
	/// @param ioNewCharacterVelocity Contains the calculated world space velocity of the character after hitting this contact, this velocity slides along the surface of the contact. Can be modified by the listener to provide an alternative velocity.
	/// </summary>
	public virtual void OnContactSolve(CharacterVirtual inCharacter, in BodyID inBodyID2, in SubShapeID inSubShapeID2, RVec3Arg inContactPosition, Vec3Arg inContactNormal, Vec3Arg inContactVelocity, PhysicsMaterial inContactMaterial, Vec3Arg inCharacterVelocity, ref Vec3 ioNewCharacterVelocity) { /* Default do nothing */ }

	/// <summary>
	/// Same as OnContactSolve but when colliding with a CharacterVirtual
	/// </summary>
	public virtual void OnCharacterContactSolve(CharacterVirtual inCharacter, CharacterVirtual inOtherCharacter, in SubShapeID inSubShapeID2, RVec3Arg inContactPosition, Vec3Arg inContactNormal, Vec3Arg inContactVelocity, PhysicsMaterial inContactMaterial, Vec3Arg inCharacterVelocity, ref Vec3 ioNewCharacterVelocity) { /* Default do nothing */ }
}

/// <summary>
/// Interface class that allows a CharacterVirtual to check collision with other CharacterVirtual instances.
/// Since CharacterVirtual instances are not registered anywhere, it is up to the application to test collision against relevant characters.
/// The characters could be stored in a tree structure to make this more efficient.
/// </summary>
public abstract class CharacterVsCharacterCollision
{
	/// <summary>
	/// Collide a character against other CharacterVirtuals.
	/// @param inCharacter The character to collide.
	/// @param inCenterOfMassTransform Center of mass transform for this character.
	/// @param inCollideShapeSettings Settings for the collision check.
	/// @param inBaseOffset All hit results will be returned relative to this offset, can be zero to get results in world position, but when you're testing far from the origin you get better precision by picking a position that's closer e.g. GetPosition() since floats are most accurate near the origin
	/// @param ioCollector Collision collector that receives the collision results.
	/// </summary>
	public abstract void CollideCharacter(CharacterVirtual inCharacter, RMat44Arg inCenterOfMassTransform, in CollideShapeSettings inCollideShapeSettings, RVec3Arg inBaseOffset, CollideShapeCollector ioCollector);

	/// <summary>
	/// Cast a character against other CharacterVirtuals.
	/// @param inCharacter The character to cast.
	/// @param inCenterOfMassTransform Center of mass transform for this character.
	/// @param inDirection Direction and length to cast in.
	/// @param inShapeCastSettings Settings for the shape cast.
	/// @param inBaseOffset All hit results will be returned relative to this offset, can be zero to get results in world position, but when you're testing far from the origin you get better precision by picking a position that's closer e.g. GetPosition() since floats are most accurate near the origin
	/// @param ioCollector Collision collector that receives the collision results.
	/// </summary>
	public abstract void CastCharacter(CharacterVirtual inCharacter, RMat44Arg inCenterOfMassTransform, Vec3Arg inDirection, in ShapeCastSettings inShapeCastSettings, RVec3Arg inBaseOffset, CastShapeCollector ioCollector);
}

/// <summary>
/// Simple collision checker that loops over all registered characters.
/// This is a brute force checking algorithm. If you have a lot of characters you may want to store your characters
/// in a hierarchical structure to make this more efficient.
/// Note that this is not thread safe, so make sure that only one CharacterVirtual is checking collision at a time.
/// </summary>
public class CharacterVsCharacterCollisionSimple : CharacterVsCharacterCollision
{
	/// <summary>
	/// Add a character to the list of characters to check collision against.
	/// </summary>
	public void Add(CharacterVirtual inCharacter) { mCharacters.Add(inCharacter); }

	/// <summary>
	/// Remove a character from the list of characters to check collision against.
	/// </summary>
	public void Remove(CharacterVirtual inCharacter)
	{
		// Array<CharacterVirtual *>::iterator i = std::find(mCharacters.begin(), mCharacters.end(), inCharacter);
		int i = mCharacters.IndexOf(inCharacter);
		if (i != -1)
			mCharacters.RemoveAt(i);
	}

	// See: CharacterVsCharacterCollision
	public override void CollideCharacter(CharacterVirtual inCharacter, RMat44Arg inCenterOfMassTransform, in CollideShapeSettings inCollideShapeSettings, RVec3Arg inBaseOffset, CollideShapeCollector ioCollector)
	{
		// Make shape 1 relative to inBaseOffset
		Mat44 transform1 = inCenterOfMassTransform.PostTranslated(-inBaseOffset).ToMat44();

		Shape shape1 = inCharacter.GetShape();
		CollideShapeSettings settings = inCollideShapeSettings;

		// Get bounds for character
		AABox bounds1 = shape1.GetWorldSpaceBounds(transform1, Vec3.sOne());

		// Iterate over all characters
		foreach (CharacterVirtual c in CollectionsMarshal.AsSpan(mCharacters)) // Port: a span, the list's enumerator is a call per element
			if (c != inCharacter
				&& !ioCollector.ShouldEarlyOut())
			{
				// Make shape 2 relative to inBaseOffset
				Mat44 transform2 = c.GetCenterOfMassTransform().PostTranslated(-inBaseOffset).ToMat44();

				// We need to add the padding of character 2 so that we will detect collision with its outer shell
				settings.mMaxSeparationDistance = inCollideShapeSettings.mMaxSeparationDistance + c.GetCharacterPadding();

				// Check if the bounding boxes of the characters overlap
				Shape shape2 = c.GetShape();
				AABox bounds2 = shape2.GetWorldSpaceBounds(transform2, Vec3.sOne());
				bounds2.ExpandBy(Vec3.sReplicate(settings.mMaxSeparationDistance));
				if (!bounds1.Overlaps(bounds2))
					continue;

				// Collector needs to know which character we're colliding with
				// The pointer is carried as a GCHandle value, valid for the duration of the collision call
				GCHandle other_character_handle = GCHandle.Alloc(c);
				try
				{
					ioCollector.SetUserData((uint64)(nint)GCHandle.ToIntPtr(other_character_handle));

					// Note that this collides against the character's shape without padding, this will be corrected for in CharacterVirtual::GetContactsAtPosition
					CollisionDispatch.sCollideShapeVsShape(shape1, shape2, Vec3.sOne(), Vec3.sOne(), transform1, transform2, new SubShapeIDCreator(), new SubShapeIDCreator(), settings, ioCollector);
				}
				finally
				{
					other_character_handle.Free();
				}
			}

		// Reset the user data
		ioCollector.SetUserData(0);
	}

	public override void CastCharacter(CharacterVirtual inCharacter, RMat44Arg inCenterOfMassTransform, Vec3Arg inDirection, in ShapeCastSettings inShapeCastSettings, RVec3Arg inBaseOffset, CastShapeCollector ioCollector)
	{
		// Convert shape cast relative to inBaseOffset
		Mat44 transform1 = inCenterOfMassTransform.PostTranslated(-inBaseOffset).ToMat44();
		ShapeCast shape_cast = new ShapeCast(inCharacter.GetShape(), Vec3.sOne(), transform1, inDirection);

		// Get world space bounds of the character in the form of center and extent
		Vec3 origin = shape_cast.mShapeWorldBounds.GetCenter();
		Vec3 extents = shape_cast.mShapeWorldBounds.GetExtent() + Vec3.sReplicate(inShapeCastSettings.mExtraConvexRadius);

		// Create a copy of the settings so we can modify it for each character we test against
		ShapeCastSettings cast_settings = inShapeCastSettings;

		// Iterate over all characters
		foreach (CharacterVirtual c in CollectionsMarshal.AsSpan(mCharacters)) // Port: a span, the list's enumerator is a call per element
			if (c != inCharacter
				&& !ioCollector.ShouldEarlyOut())
			{
				// Make shape 2 relative to inBaseOffset
				Mat44 transform2 = c.GetCenterOfMassTransform().PostTranslated(-inBaseOffset).ToMat44();

				// We need to add the padding of character 2 so that we will detect collision with its outer shell
				cast_settings.mExtraConvexRadius = inShapeCastSettings.mExtraConvexRadius + c.GetCharacterPadding();

				// Sweep bounding box of the character against the bounding box of the other character to see if they can collide
				Shape shape2 = c.GetShape();
				AABox bounds2 = shape2.GetWorldSpaceBounds(transform2, Vec3.sOne());
				bounds2.ExpandBy(extents + Vec3.sReplicate(c.GetCharacterPadding()));
				if (!RayAABoxHits(origin, inDirection, bounds2.mMin, bounds2.mMax))
					continue;

				// Collector needs to know which character we're colliding with
				// The pointer is carried as a GCHandle value, valid for the duration of the collision call
				GCHandle other_character_handle = GCHandle.Alloc(c);
				try
				{
					ioCollector.SetUserData((uint64)(nint)GCHandle.ToIntPtr(other_character_handle));

					// Note that this collides against the character's shape without padding, this will be corrected for in CharacterVirtual::ValidateMovement
					CollisionDispatch.sCastShapeVsShapeWorldSpace(shape_cast, cast_settings, shape2, Vec3.sOne(), new ShapeFilter(), transform2, new SubShapeIDCreator(), new SubShapeIDCreator(), ioCollector);
				}
				finally
				{
					other_character_handle.Free();
				}
			}

		// Reset the user data
		ioCollector.SetUserData(0);
	}

	/// <summary>The list of characters to check collision against</summary>
	public List<CharacterVirtual> mCharacters = new List<CharacterVirtual>();
}

/// <summary>
/// Runtime character object.
/// This object usually represents the player. Contrary to the Character class it doesn't use a rigid body but moves doing collision checks only (hence the name virtual).
/// The advantage of this is that you can determine when the character moves in the frame (usually this has to happen at a very particular point in the frame)
/// but the downside is that other objects don't see this virtual character. To make a CharacterVirtual visible to the simulation, you can optionally create an inner
/// rigid body through CharacterVirtualSettings::mInnerBodyShape. A CharacterVirtual is not tracked by the PhysicsSystem so you need to update it yourself. This also means
/// that a call to PhysicsSystem::SaveState will not save its state, you need to call CharacterVirtual::SaveState yourself.
/// </summary>
public class CharacterVirtual : CharacterBase, IDisposable
{
	/// <summary>
	/// Constructor
	/// @param inSettings The settings for the character
	/// @param inPosition Initial position for the character
	/// @param inRotation Initial rotation for the character (usually only around the up-axis)
	/// @param inUserData Application specific value
	/// @param inSystem Physics system that this character will be added to
	/// </summary>
	public CharacterVirtual(CharacterVirtualSettings inSettings, RVec3Arg inPosition, QuatArg inRotation, uint64 inUserData, PhysicsSystem inSystem) : base(inSettings, inSystem)
	{
		mID = inSettings.mID;
		mBackFaceMode = inSettings.mBackFaceMode;
		mPredictiveContactDistance = inSettings.mPredictiveContactDistance;
		mMaxCollisionIterations = inSettings.mMaxCollisionIterations;
		mMaxConstraintIterations = inSettings.mMaxConstraintIterations;
		mMinTimeRemaining = inSettings.mMinTimeRemaining;
		mCollisionTolerance = inSettings.mCollisionTolerance;
		mCharacterPadding = inSettings.mCharacterPadding;
		mMaxNumHits = inSettings.mMaxNumHits;
		mHitReductionCosMaxAngle = inSettings.mHitReductionCosMaxAngle;
		mPenetrationRecoverySpeed = inSettings.mPenetrationRecoverySpeed;
		mEnhancedInternalEdgeRemoval = inSettings.mEnhancedInternalEdgeRemoval;
		mShapeOffset = inSettings.mShapeOffset;
		mPosition = inPosition;
		mRotation = inRotation;
		mUserData = inUserData;

		JPH.Assert(!mID.IsInvalid());

		// Copy settings
		SetMaxStrength(inSettings.mMaxStrength);
		SetMass(inSettings.mMass);

		// Create an inner rigid body if requested
		if (inSettings.mInnerBodyShape != null)
		{
			BodyCreationSettings settings = new BodyCreationSettings(inSettings.mInnerBodyShape, GetInnerBodyPosition(), mRotation, EMotionType.Kinematic, inSettings.mInnerBodyLayer);
			settings.mAllowSleeping = false; // Disable sleeping so that we will receive sensor callbacks
			settings.mUserData = inUserData;

			Body inner_body;
			BodyInterface bi = inSystem.GetBodyInterface();
			if (inSettings.mInnerBodyIDOverride.IsInvalid())
				inner_body = bi.CreateBody(settings);
			else
				inner_body = bi.CreateBodyWithID(inSettings.mInnerBodyIDOverride, settings);
			if (inner_body != null)
			{
				mInnerBodyID = inner_body.GetID();
				bi.AddBody(mInnerBodyID, EActivation.Activate);
			}
		}
	}

	/// <summary>
	/// Constructor without user data
	/// </summary>
	public CharacterVirtual(CharacterVirtualSettings inSettings, RVec3Arg inPosition, QuatArg inRotation, PhysicsSystem inSystem) : this(inSettings, inPosition, inRotation, 0, inSystem) { }

	/// <summary>
	/// Destructor
	/// </summary>
	public void Dispose()
	{
		if (!mInnerBodyID.IsInvalid())
		{
			mSystem.GetBodyInterface().RemoveBody(mInnerBodyID);
			mSystem.GetBodyInterface().DestroyBody(mInnerBodyID);
		}
	}

	/// <summary>
	/// The ID of this character
	/// </summary>
	public ref readonly CharacterID GetID() { return ref mID; }

	/// <summary>
	/// Set the contact listener
	/// </summary>
	public void SetListener(CharacterContactListener inListener) { mListener = inListener; }

	/// <summary>
	/// Get the current contact listener
	/// </summary>
	public CharacterContactListener GetListener() { return mListener; }

	/// <summary>
	/// Set the character vs character collision interface
	/// </summary>
	public void SetCharacterVsCharacterCollision(CharacterVsCharacterCollision inCharacterVsCharacterCollision) { mCharacterVsCharacterCollision = inCharacterVsCharacterCollision; }

	/// <summary>
	/// Get the linear velocity of the character (m / s)
	/// </summary>
	public Vec3 GetLinearVelocity() { return mLinearVelocity; }

	/// <summary>
	/// Set the linear velocity of the character (m / s)
	/// </summary>
	public void SetLinearVelocity(Vec3Arg inLinearVelocity) { mLinearVelocity = inLinearVelocity; }

	/// <summary>
	/// Get the position of the character
	/// </summary>
	public RVec3 GetPosition() { return mPosition; }

	/// <summary>
	/// Set the position of the character
	/// </summary>
	public void SetPosition(RVec3Arg inPosition) { mPosition = inPosition; UpdateInnerBodyTransform(); }

	/// <summary>
	/// Get the rotation of the character
	/// </summary>
	public Quat GetRotation() { return mRotation; }

	/// <summary>
	/// Set the rotation of the character
	/// </summary>
	public void SetRotation(QuatArg inRotation) { mRotation = inRotation; UpdateInnerBodyTransform(); }

	// Get the center of mass position of the shape
	public RVec3 GetCenterOfMassPosition() { return mPosition + (mRotation * (mShapeOffset + mShape.GetCenterOfMass()) + mCharacterPadding * mUp); }

	/// <summary>
	/// Calculate the world transform of the character
	/// </summary>
	public RMat44 GetWorldTransform() { return RMat44.sRotationTranslation(mRotation, mPosition); }

	/// <summary>
	/// Calculates the transform for this character's center of mass
	/// </summary>
	public RMat44 GetCenterOfMassTransform() { return GetCenterOfMassTransform(mPosition, mRotation, mShape); }

	/// <summary>
	/// Character mass (kg)
	/// </summary>
	public float GetMass() { return mMass; }
	public void SetMass(float inMass) { mMass = inMass; }

	/// <summary>
	/// Maximum force with which the character can push other bodies (N)
	/// </summary>
	public float GetMaxStrength() { return mMaxStrength; }
	public void SetMaxStrength(float inMaxStrength) { mMaxStrength = inMaxStrength; }

	/// <summary>
	/// This value governs how fast a penetration will be resolved, 0 = nothing is resolved, 1 = everything in one update
	/// </summary>
	public float GetPenetrationRecoverySpeed() { return mPenetrationRecoverySpeed; }
	public void SetPenetrationRecoverySpeed(float inSpeed) { mPenetrationRecoverySpeed = inSpeed; }

	/// <summary>
	/// Set to indicate that extra effort should be made to try to remove ghost contacts (collisions with internal edges of a mesh). This is more expensive but makes bodies move smoother over a mesh with convex edges.
	/// </summary>
	public bool GetEnhancedInternalEdgeRemoval() { return mEnhancedInternalEdgeRemoval; }
	public void SetEnhancedInternalEdgeRemoval(bool inApply) { mEnhancedInternalEdgeRemoval = inApply; }

	/// <summary>
	/// Character padding
	/// </summary>
	public float GetCharacterPadding() { return mCharacterPadding; }

	/// <summary>
	/// Max num hits to collect in order to avoid excess of contact points collection
	/// </summary>
	public uint GetMaxNumHits() { return mMaxNumHits; }
	public void SetMaxNumHits(uint inMaxHits) { mMaxNumHits = inMaxHits; }

	/// <summary>
	/// Cos(angle) where angle is the maximum angle between two hits contact normals that are allowed to be merged during hit reduction. Default is around 2.5 degrees. Set to -1 to turn off.
	/// </summary>
	public float GetHitReductionCosMaxAngle() { return mHitReductionCosMaxAngle; }
	public void SetHitReductionCosMaxAngle(float inCosMaxAngle) { mHitReductionCosMaxAngle = inCosMaxAngle; }

	/// <summary>
	/// Returns if we exceeded the maximum number of hits during the last collision check and had to discard hits based on distance.
	/// This can be used to find areas that have too complex geometry for the character to navigate properly.
	/// To solve you can either increase the max number of hits or simplify the geometry. Note that the character simulation will
	/// try to do its best to select the most relevant contacts to avoid the character from getting stuck.
	/// </summary>
	public bool GetMaxHitsExceeded() { return mMaxHitsExceeded; }

	/// <summary>
	/// An extra offset applied to the shape in local space. This allows applying an extra offset to the shape in local space. Note that setting it on the fly can cause the shape to teleport into collision.
	/// </summary>
	public Vec3 GetShapeOffset() { return mShapeOffset; }
	public void SetShapeOffset(Vec3Arg inShapeOffset) { mShapeOffset = inShapeOffset; UpdateInnerBodyTransform(); }

	/// <summary>
	/// Access to the user data, can be used for anything by the application
	/// </summary>
	public uint64 GetUserData() { return mUserData; }
	public void SetUserData(uint64 inUserData)
	{
		mUserData = inUserData;

		if (!mInnerBodyID.IsInvalid())
			mSystem.GetBodyInterface().SetUserData(mInnerBodyID, inUserData);
	}

	/// <summary>
	/// Optional inner rigid body that proxies the character in the world. Can be used to update body properties.
	/// </summary>
	public BodyID GetInnerBodyID() { return mInnerBodyID; }

	/// <summary>
	/// This function can be called prior to calling Update() to convert a desired velocity into a velocity that won't make the character move further onto steep slopes.
	/// This velocity can then be set on the character using SetLinearVelocity()
	/// @param inDesiredVelocity Velocity to clamp against steep walls
	/// @return A new velocity vector that won't make the character move up steep slopes
	/// </summary>
	public Vec3 CancelVelocityTowardsSteepSlopes(Vec3Arg inDesiredVelocity)
	{
		// If we're not pushing against a steep slope, return the desired velocity
		// Note: This is important as WalkStairs overrides the ground state to OnGround when its first check fails but the second succeeds
		if (mGroundState == CharacterVirtual.EGroundState.OnGround
			|| mGroundState == CharacterVirtual.EGroundState.InAir)
			return inDesiredVelocity;

		Vec3 desired_velocity = inDesiredVelocity;
		foreach (CharacterContact c in mActiveContacts)
			if (c.mHadCollision
				&& !c.mWasDiscarded
				&& IsSlopeTooSteep(c.mSurfaceNormal))
			{
				// Note that we use the contact normal to allow for better sliding as the surface normal may be in the opposite direction of movement.
				Vec3 normal = c.mContactNormal;

				// Remove normal vertical component
				normal -= normal.Dot(mUp) * mUp;

				// Check if there is a horizontal component in the normal
				float normal_len_sq = normal.LengthSq();
				if (normal_len_sq > 1.0e-12f)
				{
					// Cancel horizontal movement in opposite direction
					float dot = normal.Dot(desired_velocity);
					if (dot < 0.0f)
						desired_velocity -= (dot * normal) / normal_len_sq;
				}
			}
		return desired_velocity;
	}

	/// <summary>
	/// This function is internally called by Update, WalkStairs, StickToFloor and ExtendedUpdate and is responsible for tracking if contacts are added, persisted or removed.
	/// If you want to do multiple operations on a character (e.g. first Update then WalkStairs), you can surround the code with a StartTrackingContactChanges and FinishTrackingContactChanges pair
	/// to only receive a single callback per contact on the CharacterContactListener. If you don't do this then you could for example receive a contact added callback during the Update and a
	/// contact persisted callback during WalkStairs.
	/// </summary>
	public void StartTrackingContactChanges()
	{
		// Check if we're starting for the first time
		if (++mTrackingContactChanges > 1)
			return;

		// No need to track anything if we don't have a listener
		JPH.Assert(mListenerContacts.empty());
		if (mListener == null)
			return;

		// Mark all current contacts as not seen
		mListenerContacts.reserve((uint32)mActiveContacts.Count);
		foreach (CharacterContact c in mActiveContacts)
			if (c.mHadCollision)
				mListenerContacts.insert((c, new ListenerContactValue()));
	}

	/// <summary>
	/// This call triggers contact removal callbacks and is used in conjunction with StartTrackingContactChanges.
	/// </summary>
	public void FinishTrackingContactChanges()
	{
		// Check if we have to do anything
		int count = --mTrackingContactChanges;
		JPH.Assert(count >= 0, "Called FinishTrackingContactChanges more times than StartTrackingContactChanges");
		if (count > 0)
			return;

		// No need to track anything if we don't have a listener
		if (mListener == null)
			return;

		// Since we can do multiple operations (e.g. Update followed by WalkStairs)
		// we can end up with contacts that were marked as active to the listener but that are
		// no longer in the active contact list. We go over all contacts and mark them again
		// to ensure that these lists are in sync.
		foreach (ref (CharacterContactKey, ListenerContactValue) c in mListenerContacts)
			c.Item2.mCount = 0;
		foreach (CharacterContact c in mActiveContacts)
			if (c.mHadCollision)
			{
				UnorderedMap<CharacterContactKey, ListenerContactValue>.iterator it = mListenerContacts.find(c);
				JPH.Assert(it != mListenerContacts.end());
				it.GetValue().Item2.mCount = 1;
			}

		// Call contact removal callbacks
		for (UnorderedMap<CharacterContactKey, ListenerContactValue>.iterator it = mListenerContacts.begin(); it != mListenerContacts.end(); ++it)
			if (it.GetValue().Item2.mCount == 0)
			{
				CharacterContactKey c = it.GetValue().Item1;
				if (!c.mCharacterIDB.IsInvalid())
					mListener.OnCharacterContactRemoved(this, c.mCharacterIDB, c.mSubShapeIDB);
				else
					mListener.OnContactRemoved(this, c.mBodyB, c.mSubShapeIDB);
			}
		mListenerContacts.ClearAndKeepMemory();
	}

	/// <summary>
	/// This is the main update function. It moves the character according to its current velocity (the character is similar to a kinematic body in the sense
	/// that you set the velocity and the character will follow unless collision is blocking the way). Note it's your own responsibility to apply gravity to the character velocity!
	/// Different surface materials (like ice) can be emulated by getting the ground material and adjusting the velocity and/or the max slope angle accordingly every frame.
	/// @param inDeltaTime Time step to simulate.
	/// @param inGravity Gravity vector (m/s^2). This gravity vector is only used when the character is standing on top of another object to apply downward force.
	/// @param inBroadPhaseLayerFilter Filter that is used to check if the character collides with something in the broadphase.
	/// @param inObjectLayerFilter Filter that is used to check if a character collides with a layer.
	/// @param inBodyFilter Filter that is used to check if a character collides with a body.
	/// @param inShapeFilter Filter that is used to check if a character collides with a subshape.
	/// @param inAllocator An allocator for temporary allocations. All memory will be freed by the time this function returns.
	/// </summary>
	public void Update(float inDeltaTime, Vec3Arg inGravity, BroadPhaseLayerFilter inBroadPhaseLayerFilter, ObjectLayerFilter inObjectLayerFilter, BodyFilter inBodyFilter, ShapeFilter inShapeFilter, TempAllocator inAllocator)
	{
		// If there's no delta time, we don't need to do anything
		if (inDeltaTime <= 0.0f)
			return;

#if JPH_DEBUG_RENDERER
		// Draw supporting volume pre movement
		if (sDrawSupportingVolume)
			DebugRenderer.sInstance.DrawPlane(mPosition - mSupportingVolume.GetConstant() * mSupportingVolume.GetNormal(), mSupportingVolume.GetNormal(), Color.sBlue, 1.0f);
#endif // JPH_DEBUG_RENDERER

		StartTrackingContactChanges();
		try
		{
			// Remember delta time for checking if we're supported by the ground
			mLastDeltaTime = inDeltaTime;

			// Slide the shape through the world
			MoveShape(ref mPosition, mLinearVelocity, inDeltaTime, mActiveContacts, inBroadPhaseLayerFilter, inObjectLayerFilter, inBodyFilter, inShapeFilter, inAllocator
#if JPH_DEBUG_RENDERER
				, sDrawConstraints
#endif // JPH_DEBUG_RENDERER
				);

			// Determine the object that we're standing on
			UpdateSupportingContact(false, inAllocator);

			// Ensure that the rigid body ends up at the new position
			UpdateInnerBodyTransform();

			// If we're on the ground
			if (!mGroundBodyID.IsInvalid() && mMass > 0.0f)
			{
				// Add the impulse to the ground due to gravity: P = F dt = M g dt
				float normal_dot_gravity = mGroundNormal.Dot(inGravity);
				if (normal_dot_gravity < 0.0f)
				{
					Vec3 world_impulse = -(mMass * normal_dot_gravity / inGravity.Length() * inDeltaTime) * inGravity;
					mSystem.GetBodyInterface().AddImpulse(mGroundBodyID, world_impulse, mGroundPosition);
				}
			}
		}
		finally
		{
			FinishTrackingContactChanges();
		}
	}

	/// <summary>
	/// This function will return true if the character has moved into a slope that is too steep (e.g. a vertical wall).
	/// You would call WalkStairs to attempt to step up stairs.
	/// @param inLinearVelocity The linear velocity that the player desired. This is used to determine if we're pushing into a step.
	/// </summary>
	public bool CanWalkStairs(Vec3Arg inLinearVelocity)
	{
		// We can only walk stairs if we're supported
		if (!IsSupported())
			return false;

		// Check if there's enough horizontal velocity to trigger a stair walk
		Vec3 horizontal_velocity = inLinearVelocity - inLinearVelocity.Dot(mUp) * mUp;
		if (horizontal_velocity.IsNearZero(1.0e-6f))
			return false;

		// Check contacts for steep slopes
		foreach (CharacterContact c in mActiveContacts)
			if (c.mHadCollision
				&& !c.mWasDiscarded
				&& c.mSurfaceNormal.Dot(horizontal_velocity - c.mLinearVelocity) < 0.0f // Pushing into the contact
				&& IsSlopeTooSteep(c.mSurfaceNormal)) // Slope too steep
				return true;

		return false;
	}

	/// <summary>
	/// When stair walking is needed, you can call the WalkStairs function to cast up, forward and down again to try to find a valid position
	/// @param inDeltaTime Time step to simulate.
	/// @param inStepUp The direction and distance to step up (this corresponds to the max step height)
	/// @param inStepForward The direction and distance to step forward after the step up
	/// @param inStepForwardTest When running at a high frequency, inStepForward can be very small and it's likely that you hit the side of the stairs on the way down. This could produce a normal that violates the max slope angle. If this happens, we test again using this distance from the up position to see if we find a valid slope.
	/// @param inStepDownExtra An additional translation that is added when stepping down at the end. Allows you to step further down than up. Set to zero if you don't want this. Should be in the opposite direction of up.
	/// @param inBroadPhaseLayerFilter Filter that is used to check if the character collides with something in the broadphase.
	/// @param inObjectLayerFilter Filter that is used to check if a character collides with a layer.
	/// @param inBodyFilter Filter that is used to check if a character collides with a body.
	/// @param inShapeFilter Filter that is used to check if a character collides with a subshape.
	/// @param inAllocator An allocator for temporary allocations. All memory will be freed by the time this function returns.
	/// @return true if the stair walk was successful
	/// </summary>
	public bool WalkStairs(float inDeltaTime, Vec3Arg inStepUp, Vec3Arg inStepForward, Vec3Arg inStepForwardTest, Vec3Arg inStepDownExtra, BroadPhaseLayerFilter inBroadPhaseLayerFilter, ObjectLayerFilter inObjectLayerFilter, BodyFilter inBodyFilter, ShapeFilter inShapeFilter, TempAllocator inAllocator)
	{
		StartTrackingContactChanges();
		try
		{
			// Move up. Note that we used ValidateMovement here so that we ignore initial collisions and character padding on the sides while moving up. This makes moving up a bit easier.
			Vec3 up = inStepUp;
			CharacterContact contact = new CharacterContact();
			List<CharacterContactKey> dummy_ignored_contacts = mDummyIgnoredContacts; // Port: a list that stays empty (only read by the cast), shared instead of allocated per call
			if (ValidateMovement(mPosition, up, out contact, dummy_ignored_contacts, inBroadPhaseLayerFilter, inObjectLayerFilter, inBodyFilter, inShapeFilter))
			{
				if (contact.mFraction < 1.0e-6f)
					return false; // No movement, cancel

				// Limit up movement to the first contact point
				up *= contact.mFraction;
			}
			RVec3 up_position = mPosition + up;

#if JPH_DEBUG_RENDERER
			// Draw sweep up
			if (sDrawWalkStairs)
				DebugRenderer.sInstance.DrawArrow(mPosition, up_position, Color.sWhite, 0.01f);
#endif // JPH_DEBUG_RENDERER

			// Collect normals of steep slopes that we would like to walk stairs on.
			// We need to do this before calling MoveShape because it will update mActiveContacts.
			Vec3 character_velocity = inStepForward / inDeltaTime;
			using var steep_slope_normals = new LocalList<Vec3>();
			steep_slope_normals.EnsureCapacity(mActiveContacts.Count);
			foreach (CharacterContact c in mActiveContacts)
				if (c.mHadCollision
					&& !c.mWasDiscarded
					&& c.mSurfaceNormal.Dot(character_velocity - c.mLinearVelocity) < 0.0f // Pushing into the contact
					&& IsSlopeTooSteep(c.mSurfaceNormal)) // Slope too steep
					steep_slope_normals.Add(c.mSurfaceNormal);
			if (steep_slope_normals.Count == 0)
				return false; // No steep slopes, cancel

			// Horizontal movement
			RVec3 new_position = up_position;
			MoveShape(ref new_position, character_velocity, inDeltaTime, null, inBroadPhaseLayerFilter, inObjectLayerFilter, inBodyFilter, inShapeFilter, inAllocator);
			Vec3 horizontal_movement = (Vec3)(new_position - up_position);
			float horizontal_movement_sq = horizontal_movement.LengthSq();
			if (horizontal_movement_sq < 1.0e-8f)
				return false; // No movement, cancel

			// Check if we made any progress towards any of the steep slopes, if not we just slid along the slope
			// so we need to cancel the stair walk or else we will move faster than we should as we've done
			// normal movement first and then stair walk.
			bool made_progress = false;
			float step_forward_length = inStepForward.Length();
			Vec3 step_forward_normalized = inStepForward / step_forward_length;
			for (int steep_index = 0; steep_index < steep_slope_normals.Count; steep_index++)
			{
				Vec3 normal = steep_slope_normals[steep_index];
				Vec3 direction = normal.Dot(mUp) * mUp - normal;
				float direction_len = direction.Length();
				if (direction_len > 1.0e-6f)
				{
					direction /= direction_len;
					if (direction.Dot(step_forward_normalized) > 0.707107f // If angle between forward and movement is more than 45 degrees we were mostly sliding
						&& direction.Dot(horizontal_movement) > 0.05f * step_forward_length) // If we did not achieve 5% of movement cancel too
					{
						made_progress = true;
						break;
					}
				}
			}
			if (!made_progress)
				return false;

#if JPH_DEBUG_RENDERER
			// Draw horizontal sweep
			if (sDrawWalkStairs)
				DebugRenderer.sInstance.DrawArrow(up_position, new_position, Color.sWhite, 0.01f);
#endif // JPH_DEBUG_RENDERER

			// Move down towards the floor.
			// Note that we travel the same amount down as we traveled up with the specified extra
			Vec3 down = -up + inStepDownExtra;
			if (!GetFirstContactForSweep(new_position, down, out contact, dummy_ignored_contacts, inBroadPhaseLayerFilter, inObjectLayerFilter, inBodyFilter, inShapeFilter))
				return false; // No floor found, we're in mid air, cancel stair walk
			RVec3 final_position = new_position + contact.mFraction * down;

			Vec3 surface_normal = contact.mSurfaceNormal;
			bool too_steep = IsSlopeTooSteep(surface_normal);

#if JPH_DEBUG_RENDERER
			// Draw sweep down
			if (sDrawWalkStairs)
			{
				Color color = too_steep? Color.sRed : Color.sWhite;
				DebugRenderer.sInstance.DrawArrow(new_position, final_position, color, 0.01f);
				DebugRenderer.sInstance.DrawArrow(contact.mPosition, contact.mPosition + contact.mSurfaceNormal, color, 0.01f);
				mShape.Draw(DebugRenderer.sInstance, GetCenterOfMassTransform(final_position, mRotation, mShape), Vec3.sOne(), color, false, true);
			}
#endif // JPH_DEBUG_RENDERER

			// Test for floor that will support the character
			if (too_steep)
			{
				// If no test position was provided, we cancel the stair walk
				if (inStepForwardTest.IsNearZero())
					return false;

				// Delta time may be very small, so it may be that we hit the edge of a step and the normal is too horizontal.
				// In order to judge if the floor is flat further along the sweep, we test again for a floor at inStepForwardTest
				// and check if the normal is valid there.
				RVec3 test_position = up_position;
				MoveShape(ref test_position, inStepForwardTest / inDeltaTime, inDeltaTime, null, inBroadPhaseLayerFilter, inObjectLayerFilter, inBodyFilter, inShapeFilter, inAllocator);
				float test_horizontal_movement_sq = ((Vec3)(test_position - up_position)).LengthSq();
				if (test_horizontal_movement_sq <= horizontal_movement_sq + 1.0e-8f)
					return false; // We didn't move any further than in the previous test

			#if JPH_DEBUG_RENDERER
				// Draw 2nd sweep horizontal
				if (sDrawWalkStairs)
					DebugRenderer.sInstance.DrawArrow(up_position, test_position, Color.sCyan, 0.01f);
			#endif // JPH_DEBUG_RENDERER

				// Then sweep down
				CharacterContact test_contact = new CharacterContact();
				if (!GetFirstContactForSweep(test_position, down, out test_contact, dummy_ignored_contacts, inBroadPhaseLayerFilter, inObjectLayerFilter, inBodyFilter, inShapeFilter))
					return false;

				surface_normal = test_contact.mSurfaceNormal;
				too_steep = IsSlopeTooSteep(surface_normal);

			#if JPH_DEBUG_RENDERER
				// Draw 2nd sweep down
				if (sDrawWalkStairs)
				{
					RVec3 debug_pos = test_position + test_contact.mFraction * down;
					Color color = too_steep? Color.sRed : Color.sCyan;
					DebugRenderer.sInstance.DrawArrow(test_position, debug_pos, color, 0.01f);
					DebugRenderer.sInstance.DrawArrow(test_contact.mPosition, test_contact.mPosition + test_contact.mSurfaceNormal, color, 0.01f);
					mShape.Draw(DebugRenderer.sInstance, GetCenterOfMassTransform(debug_pos, mRotation, mShape), Vec3.sOne(), color, false, true);
				}
			#endif // JPH_DEBUG_RENDERER

				if (too_steep)
					return false;
			}

			// If we don't gain any height compared to our contact then the stair walk is pointless
			if (((Vec3)(final_position - mPosition)).Dot(surface_normal) < 1.0e-4f)
				return false;

			// Move the character to the new location
			MoveToContact(final_position, contact, inBroadPhaseLayerFilter, inObjectLayerFilter, inBodyFilter, inShapeFilter, inAllocator);

			// Override ground state to 'on ground', it is possible that the contact normal is too steep, but in this case the inStepForwardTest has found a contact normal that is not too steep
			mGroundState = EGroundState.OnGround;

			return true;
		}
		finally
		{
			FinishTrackingContactChanges();
		}
	}

	/// <summary>
	/// This function can be used to artificially keep the character to the floor. Normally when a character is on a small step and starts moving horizontally, the character will
	/// lose contact with the floor because the initial vertical velocity is zero while the horizontal velocity is quite high. To prevent the character from losing contact with the floor,
	/// we do an additional collision check downwards and if we find the floor within a certain distance, we project the character onto the floor.
	/// @param inStepDown Max amount to project the character downwards (if no floor is found within this distance, the function will return false)
	/// @param inBroadPhaseLayerFilter Filter that is used to check if the character collides with something in the broadphase.
	/// @param inObjectLayerFilter Filter that is used to check if a character collides with a layer.
	/// @param inBodyFilter Filter that is used to check if a character collides with a body.
	/// @param inShapeFilter Filter that is used to check if a character collides with a subshape.
	/// @param inAllocator An allocator for temporary allocations. All memory will be freed by the time this function returns.
	/// @return True if the character was successfully projected onto the floor.
	/// </summary>
	public bool StickToFloor(Vec3Arg inStepDown, BroadPhaseLayerFilter inBroadPhaseLayerFilter, ObjectLayerFilter inObjectLayerFilter, BodyFilter inBodyFilter, ShapeFilter inShapeFilter, TempAllocator inAllocator)
	{
		StartTrackingContactChanges();
		try
		{
			// Try to find the floor
			CharacterContact contact = new CharacterContact();
			List<CharacterContactKey> dummy_ignored_contacts = mDummyIgnoredContacts; // Port: a list that stays empty (only read by the cast), shared instead of allocated per call
			if (!GetFirstContactForSweep(mPosition, inStepDown, out contact, dummy_ignored_contacts, inBroadPhaseLayerFilter, inObjectLayerFilter, inBodyFilter, inShapeFilter))
				return false; // If no floor found, don't update our position

			// Calculate new position
			RVec3 new_position = mPosition + contact.mFraction * inStepDown;

#if JPH_DEBUG_RENDERER
			// Draw sweep down
			if (sDrawStickToFloor)
			{
				DebugRenderer.sInstance.DrawArrow(mPosition, new_position, Color.sOrange, 0.01f);
				mShape.Draw(DebugRenderer.sInstance, GetCenterOfMassTransform(new_position, mRotation, mShape), Vec3.sOne(), Color.sOrange, false, true);
			}
#endif // JPH_DEBUG_RENDERER

			// Move the character to the new location
			MoveToContact(new_position, contact, inBroadPhaseLayerFilter, inObjectLayerFilter, inBodyFilter, inShapeFilter, inAllocator);
			return true;
		}
		finally
		{
			FinishTrackingContactChanges();
		}
	}

	/// <summary>
	/// Settings struct with settings for ExtendedUpdate
	/// </summary>
	public struct ExtendedUpdateSettings
	{
		public ExtendedUpdateSettings() { }

		/// <summary>See StickToFloor inStepDown parameter. Can be zero to turn off.</summary>
		public Vec3 mStickToFloorStepDown = new Vec3(0, -0.5f, 0);
		/// <summary>See WalkStairs inStepUp parameter. Can be zero to turn off.</summary>
		public Vec3 mWalkStairsStepUp = new Vec3(0, 0.4f, 0);
		/// <summary>See WalkStairs inStepForward parameter. Note that the parameter only indicates a magnitude, direction is taken from current velocity.</summary>
		public float mWalkStairsMinStepForward = 0.02f;
		/// <summary>See WalkStairs inStepForwardTest parameter. Note that the parameter only indicates a magnitude, direction is taken from current velocity.</summary>
		public float mWalkStairsStepForwardTest = 0.15f;
		/// <summary>Cos(angle) where angle is the maximum angle between the ground normal in the horizontal plane and the character forward vector where we're willing to adjust the step forward test towards the contact normal.</summary>
		public float mWalkStairsCosAngleForwardContact = Cos(DegreesToRadians(75.0f));
		/// <summary>See WalkStairs inStepDownExtra</summary>
		public Vec3 mWalkStairsStepDownExtra = Vec3.sZero();
	}

	/// <summary>
	/// This function combines Update, StickToFloor and WalkStairs. This function serves as an example of how these functions could be combined.
	/// Before calling, call SetLinearVelocity to update the horizontal/vertical speed of the character, typically this is:
	/// - When on OnGround and not moving away from ground: velocity = GetGroundVelocity() + horizontal speed as input by player + optional vertical jump velocity + delta time * gravity
	/// - Else: velocity = current vertical velocity + horizontal speed as input by player + delta time * gravity
	/// @param inDeltaTime Time step to simulate.
	/// @param inGravity Gravity vector (m/s^2). This gravity vector is only used when the character is standing on top of another object to apply downward force.
	/// @param inSettings A structure containing settings for the algorithm.
	/// @param inBroadPhaseLayerFilter Filter that is used to check if the character collides with something in the broadphase.
	/// @param inObjectLayerFilter Filter that is used to check if a character collides with a layer.
	/// @param inBodyFilter Filter that is used to check if a character collides with a body.
	/// @param inShapeFilter Filter that is used to check if a character collides with a subshape.
	/// @param inAllocator An allocator for temporary allocations. All memory will be freed by the time this function returns.
	/// </summary>
	public void ExtendedUpdate(float inDeltaTime, Vec3Arg inGravity, in ExtendedUpdateSettings inSettings, BroadPhaseLayerFilter inBroadPhaseLayerFilter, ObjectLayerFilter inObjectLayerFilter, BodyFilter inBodyFilter, ShapeFilter inShapeFilter, TempAllocator inAllocator)
	{
		StartTrackingContactChanges();
		try
		{
			// Update the velocity
			Vec3 desired_velocity = mLinearVelocity;
			mLinearVelocity = CancelVelocityTowardsSteepSlopes(desired_velocity);

			// Remember old position
			RVec3 old_position = mPosition;

			// Track if on ground before the update
			bool ground_to_air = IsSupported();

			// Update the character position (instant, do not have to wait for physics update)
			Update(inDeltaTime, inGravity, inBroadPhaseLayerFilter, inObjectLayerFilter, inBodyFilter, inShapeFilter, inAllocator);

			// ... and that we got into air after
			if (IsSupported())
				ground_to_air = false;

			// If stick to floor enabled and we're going from supported to not supported
			if (ground_to_air && !inSettings.mStickToFloorStepDown.IsNearZero())
			{
				// If we're not moving up, stick to the floor
				float velocity = ((Vec3)(mPosition - old_position)).Dot(mUp) / inDeltaTime;
				if (velocity <= 1.0e-6f)
					StickToFloor(inSettings.mStickToFloorStepDown, inBroadPhaseLayerFilter, inObjectLayerFilter, inBodyFilter, inShapeFilter, inAllocator);
			}

			// If walk stairs enabled
			if (!inSettings.mWalkStairsStepUp.IsNearZero())
			{
				// Calculate how much we wanted to move horizontally
				Vec3 desired_horizontal_step = desired_velocity * inDeltaTime;
				desired_horizontal_step -= desired_horizontal_step.Dot(mUp) * mUp;
				float desired_horizontal_step_len = desired_horizontal_step.Length();
				if (desired_horizontal_step_len > 0.0f)
				{
					// Calculate how much we moved horizontally
					Vec3 achieved_horizontal_step = (Vec3)(mPosition - old_position);
					achieved_horizontal_step -= achieved_horizontal_step.Dot(mUp) * mUp;

					// Only count movement in the direction of the desired movement
					// (otherwise we find it ok if we're sliding downhill while we're trying to climb uphill)
					Vec3 step_forward_normalized = desired_horizontal_step / desired_horizontal_step_len;
					achieved_horizontal_step = (0.0f < achieved_horizontal_step.Dot(step_forward_normalized) ? achieved_horizontal_step.Dot(step_forward_normalized) : 0.0f) * step_forward_normalized;
					float achieved_horizontal_step_len = achieved_horizontal_step.Length();

					// If we didn't move as far as we wanted and we're against a slope that's too steep
					if (achieved_horizontal_step_len + 1.0e-4f < desired_horizontal_step_len
						&& CanWalkStairs(desired_velocity))
					{
						// Find the contact that is most opposing our movement. Our extra walk stairs test is going to go in that direction instead
						// of the movement direction. This allows us to step up stairs if we're moving at a big angle along the stairs.
						Vec3 walk_stairs_direction = step_forward_normalized;
						float max_dot = inSettings.mWalkStairsCosAngleForwardContact; // Discard contacts that have an angle that is too big
						foreach (CharacterContact c in mActiveContacts)
							if (c.mHadCollision
								&& !c.mWasDiscarded
								&& c.mSurfaceNormal.Dot(desired_velocity - c.mLinearVelocity) < 0.0f // Pushing into the contact
								&& IsSlopeTooSteep(c.mSurfaceNormal)) // Slope too steep
							{
								// Remove vertical component of the surface normal and negate it so that it points in the direction of movement
								Vec3 test = c.mSurfaceNormal.Dot(mUp) * mUp - c.mSurfaceNormal;
								float test_len = test.Length();
								if (test_len > 1.0e-6f)
								{
									test /= test_len;
									float dot = test.Dot(step_forward_normalized);
									if (dot > max_dot)
									{
										walk_stairs_direction = test;
										max_dot = dot;
									}
								}
							}

						// Calculate how much we should step forward
						// Note that we clamp the step forward to a minimum distance. This is done because at very high frame rates the delta time
						// may be very small, causing a very small step forward. If the step becomes small enough, we may not move far enough
						// horizontally to actually end up at the top of the step.
						Vec3 step_forward = walk_stairs_direction * (inSettings.mWalkStairsMinStepForward < desired_horizontal_step_len - achieved_horizontal_step_len ? desired_horizontal_step_len - achieved_horizontal_step_len : inSettings.mWalkStairsMinStepForward);
						Vec3 step_forward_test = walk_stairs_direction * inSettings.mWalkStairsStepForwardTest;

						WalkStairs(inDeltaTime, inSettings.mWalkStairsStepUp, step_forward, step_forward_test, inSettings.mWalkStairsStepDownExtra, inBroadPhaseLayerFilter, inObjectLayerFilter, inBodyFilter, inShapeFilter, inAllocator);
					}
				}
			}
		}
		finally
		{
			FinishTrackingContactChanges();
		}
	}

	/// <summary>
	/// This function can be used after a character has teleported to determine the new contacts with the world.
	/// </summary>
	public void RefreshContacts(BroadPhaseLayerFilter inBroadPhaseLayerFilter, ObjectLayerFilter inObjectLayerFilter, BodyFilter inBodyFilter, ShapeFilter inShapeFilter, TempAllocator inAllocator)
	{
		// Determine the contacts
		List<CharacterContact> contacts = new List<CharacterContact>();
		contacts.EnsureCapacity((int)mMaxNumHits);
		GetContactsAtPosition(mPosition, mLinearVelocity.NormalizedOr(Vec3.sZero()), mShape, contacts, inBroadPhaseLayerFilter, inObjectLayerFilter, inBodyFilter, inShapeFilter);

		StoreActiveContacts(contacts, inAllocator);
	}

	/// <summary>
	/// Use the ground body ID to get an updated estimate of the ground velocity. This function can be used if the ground body has moved / changed velocity and you want a new estimate of the ground velocity.
	/// It will not perform collision detection, so is less accurate than RefreshContacts but a lot faster.
	/// </summary>
	public void UpdateGroundVelocity()
	{
		using var @lock = new BodyLockRead(mSystem.GetBodyLockInterface(), mGroundBodyID);
		if (@lock.SucceededAndIsInBroadPhase())
		{
			Body body = @lock.GetBody();

			// Get adjusted body velocity
			Vec3 linear_velocity, angular_velocity;
			GetAdjustedBodyVelocity(body, out linear_velocity, out angular_velocity);

			// Calculate the ground velocity
			mGroundVelocity = CalculateCharacterGroundVelocity(body.GetCenterOfMassPosition(), linear_velocity, angular_velocity, mLastDeltaTime);
		}
	}

	/// <summary>
	/// Switch the shape of the character (e.g. for stance).
	/// @param inShape The shape to switch to.
	/// @param inMaxPenetrationDepth When inMaxPenetrationDepth is not FLT_MAX, it checks if the new shape collides before switching shape. This is the max penetration we're willing to accept after the switch.
	/// @param inBroadPhaseLayerFilter Filter that is used to check if the character collides with something in the broadphase.
	/// @param inObjectLayerFilter Filter that is used to check if a character collides with a layer.
	/// @param inBodyFilter Filter that is used to check if a character collides with a body.
	/// @param inShapeFilter Filter that is used to check if a character collides with a subshape.
	/// @param inAllocator An allocator for temporary allocations. All memory will be freed by the time this function returns.
	/// @return Returns true if the switch succeeded.
	/// </summary>
	public bool SetShape(Shape inShape, float inMaxPenetrationDepth, BroadPhaseLayerFilter inBroadPhaseLayerFilter, ObjectLayerFilter inObjectLayerFilter, BodyFilter inBodyFilter, ShapeFilter inShapeFilter, TempAllocator inAllocator)
	{
		if (mShape == null || mSystem == null)
		{
			// It hasn't been initialized yet
			mShape = inShape;
			return true;
		}

		if (inShape != mShape && inShape != null)
		{
			if (inMaxPenetrationDepth < FLT_MAX)
			{
				// Check collision around the new shape
				List<CharacterContact> contacts = new List<CharacterContact>();
				contacts.EnsureCapacity((int)mMaxNumHits);
				GetContactsAtPosition(mPosition, mLinearVelocity.NormalizedOr(Vec3.sZero()), inShape, contacts, inBroadPhaseLayerFilter, inObjectLayerFilter, inBodyFilter, inShapeFilter);

				// Test if this results in penetration, if so cancel the transition
				foreach (CharacterContact c in contacts)
					if (c.mDistance < -inMaxPenetrationDepth
						&& !c.mIsSensorB)
						return false;

				StoreActiveContacts(contacts, inAllocator);
			}

			// Set new shape
			mShape = inShape;
		}

		return mShape == inShape;
	}

	/// <summary>
	/// Updates the shape of the inner rigid body. Should be called after a successful call to SetShape.
	/// </summary>
	public void SetInnerBodyShape(Shape inShape)
	{
		mSystem.GetBodyInterface().SetShape(mInnerBodyID, inShape, false, EActivation.DontActivate);
	}

	/// <summary>
	/// Get the transformed shape that represents the volume of the character, can be used for collision checks.
	/// </summary>
	public TransformedShape GetTransformedShape() { return new TransformedShape(GetCenterOfMassPosition(), mRotation, mShape, mInnerBodyID); }

	/// <summary>
	/// @brief Get all contacts for the character at a particular location.
	/// When colliding with another character virtual, this pointer will be provided through CollideShapeCollector::SetUserContext before adding a hit.
	/// @param inPosition Position to test, note that this position will be corrected for the character padding.
	/// @param inRotation Rotation at which to test the shape.
	/// @param inMovementDirection A hint in which direction the character is moving, will be used to calculate a proper normal.
	/// @param inMaxSeparationDistance How much distance around the character you want to report contacts in (can be 0 to match the character exactly).
	/// @param inShape Shape to test collision with.
	/// @param inBaseOffset All hit results will be returned relative to this offset, can be zero to get results in world position, but when you're testing far from the origin you get better precision by picking a position that's closer e.g. GetPosition() since floats are most accurate near the origin
	/// @param ioCollector Collision collector that receives the collision results.
	/// @param inBroadPhaseLayerFilter Filter that is used to check if the character collides with something in the broadphase.
	/// @param inObjectLayerFilter Filter that is used to check if a character collides with a layer.
	/// @param inBodyFilter Filter that is used to check if a character collides with a body.
	/// @param inShapeFilter Filter that is used to check if a character collides with a subshape.
	/// </summary>
	public void CheckCollision(RVec3Arg inPosition, QuatArg inRotation, Vec3Arg inMovementDirection, float inMaxSeparationDistance, Shape inShape, RVec3Arg inBaseOffset, CollideShapeCollector ioCollector, BroadPhaseLayerFilter inBroadPhaseLayerFilter, ObjectLayerFilter inObjectLayerFilter, BodyFilter inBodyFilter, ShapeFilter inShapeFilter)
	{
		// Query shape transform
		RMat44 transform = GetCenterOfMassTransform(inPosition, inRotation, inShape);

		// Settings for collide shape
		CollideShapeSettings settings = new CollideShapeSettings();
		settings.mBackFaceMode = mBackFaceMode;
		settings.mActiveEdgeMovementDirection = inMovementDirection;
		settings.mMaxSeparationDistance = mCharacterPadding + inMaxSeparationDistance;
		settings.mActiveEdgeMode = EActiveEdgeMode.CollideOnlyWithActive;

		// Body filter
		IgnoreSingleBodyFilterChained body_filter = new IgnoreSingleBodyFilterChained(mInnerBodyID, inBodyFilter);

		// Select the right function
		// Collide shape
				if (mEnhancedInternalEdgeRemoval)
			mSystem.GetNarrowPhaseQuery().CollideShapeWithInternalEdgeRemoval(inShape, Vec3.sOne(), transform, settings, inBaseOffset, ioCollector, inBroadPhaseLayerFilter, inObjectLayerFilter, body_filter, inShapeFilter);
		else
			mSystem.GetNarrowPhaseQuery().CollideShape(inShape, Vec3.sOne(), transform, settings, inBaseOffset, ioCollector, inBroadPhaseLayerFilter, inObjectLayerFilter, body_filter, inShapeFilter);

		// Also collide with other characters
		if (mCharacterVsCharacterCollision != null)
		{
			ioCollector.SetContext(new TransformedShape()); // We're no longer colliding with a transformed shape, reset
			mCharacterVsCharacterCollision.CollideCharacter(this, transform, settings, inBaseOffset, ioCollector);
		}
	}

	/// <summary>
	/// Get the character settings that can recreate this character
	/// </summary>
	public CharacterVirtualSettings GetCharacterVirtualSettings()
	{
		CharacterVirtualSettings settings = new CharacterVirtualSettings();
		settings.mUp = mUp;
		settings.mSupportingVolume = mSupportingVolume;
		settings.mMaxSlopeAngle = ACos(mCosMaxSlopeAngle);
		settings.mEnhancedInternalEdgeRemoval = mEnhancedInternalEdgeRemoval;
		settings.mShape = mShape;
		settings.mID = mID;
		settings.mMass = mMass;
		settings.mMaxStrength = mMaxStrength;
		settings.mShapeOffset = mShapeOffset;
		settings.mBackFaceMode = mBackFaceMode;
		settings.mPredictiveContactDistance = mPredictiveContactDistance;
		settings.mMaxCollisionIterations = mMaxCollisionIterations;
		settings.mMaxConstraintIterations = mMaxConstraintIterations;
		settings.mMinTimeRemaining = mMinTimeRemaining;
		settings.mCollisionTolerance = mCollisionTolerance;
		settings.mCharacterPadding = mCharacterPadding;
		settings.mMaxNumHits = mMaxNumHits;
		settings.mHitReductionCosMaxAngle = mHitReductionCosMaxAngle;
		settings.mPenetrationRecoverySpeed = mPenetrationRecoverySpeed;
		using var @lock = new BodyLockRead(mSystem.GetBodyLockInterface(), mInnerBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();
			settings.mInnerBodyShape = body.GetShape();
			settings.mInnerBodyIDOverride = body.GetID();
			settings.mInnerBodyLayer = body.GetObjectLayer();
		}
		return settings;
	}

	// Saving / restoring state for replay
	public override void SaveState(StateRecorder inStream)
	{
		base.SaveState(inStream);

		inStream.Write(mPosition);
		inStream.Write(mRotation);
		inStream.Write(mLinearVelocity);
		inStream.Write(mLastDeltaTime);
		inStream.Write(mMaxHitsExceeded);

		// Store contacts that had collision, we're using it at the beginning of the step in CancelVelocityTowardsSteepSlopes
		uint32 num_contacts = 0;
		foreach (CharacterContact c in mActiveContacts)
			if (c.mHadCollision)
				++num_contacts;
		inStream.Write(num_contacts);
		foreach (CharacterContact c in mActiveContacts)
			if (c.mHadCollision)
				c.SaveState(inStream);
	}

	public override void RestoreState(StateRecorder inStream)
	{
		base.RestoreState(inStream);

		inStream.Read(ref mPosition);
		inStream.Read(ref mRotation);
		inStream.Read(ref mLinearVelocity);
		inStream.Read(ref mLastDeltaTime);
		inStream.Read(ref mMaxHitsExceeded);

		// When validating remove contacts that don't have collision since we didn't save them
		if (inStream.IsValidating())
			for (int i = (int)mActiveContacts.Count - 1; i >= 0; --i)
				if (!mActiveContacts[i].mHadCollision)
					mActiveContacts.RemoveAt(i);

		uint32 num_contacts = (uint32)mActiveContacts.Count;
		inStream.Read(ref num_contacts);
		mActiveContacts.Resize((int)num_contacts);
		foreach (ref CharacterContact c in CollectionsMarshal.AsSpan(mActiveContacts))
			c.RestoreState(inStream);
	}

#if JPH_DEBUG_RENDERER
	/// <summary>Draw the current state of the constraints for iteration 0 when creating them</summary>
	public static bool sDrawConstraints = false;
	/// <summary>Draw the state of the walk stairs algorithm</summary>
	public static bool sDrawWalkStairs = false;
	/// <summary>Draw the state of the stick to floor algorithm</summary>
	public static bool sDrawStickToFloor = false;
	/// <summary>Draw the supporting volume plane</summary>
	public static bool sDrawSupportingVolume = false;
#endif

	// using TempContactList = Array<CharacterContact, STLTempAllocator<CharacterContact>>;
	// using ContactList = Array<CharacterContact>;

	/// <summary>
	/// Access to the internal list of contacts that the character has found.
	/// Note that only contacts that have their mHadCollision flag set are actual contacts.
	/// </summary>
	public List<CharacterContact> GetActiveContacts() { return mActiveContacts; }

	/// <summary>
	/// Check if the character is currently in contact with or has collided with another body in the last operation (e.g. Update or WalkStairs)
	/// </summary>
	public bool HasCollidedWith(in BodyID inBody)
	{
		foreach (CharacterContact c in mActiveContacts)
			if (c.mHadCollision && c.mBodyB == inBody)
				return true;
		return false;
	}

	/// <summary>
	/// Check if the character is currently in contact with or has collided with another character in the last time step (e.g. Update or WalkStairs)
	/// </summary>
	public bool HasCollidedWith(in CharacterID inCharacterID)
	{
		foreach (CharacterContact c in mActiveContacts)
			if (c.mHadCollision && c.mCharacterIDB == inCharacterID)
				return true;
		return false;
	}

	/// <summary>
	/// Check if the character is currently in contact with or has collided with another character in the last time step (e.g. Update or WalkStairs)
	/// </summary>
	public bool HasCollidedWith(CharacterVirtual inCharacter)
	{
		return HasCollidedWith(inCharacter.GetID());
	}

	// Port: the source passes lambdas as the template argument of the sort; the comparer is a struct so the sort is specialised for it (a lambda here is a delegate call per comparison, and one that captures allocates)
	private readonly struct ContactOrderingLess : ILess<CharacterContact>
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public bool Invoke(CharacterContact inLHS, CharacterContact inRHS) { return new ContactOrderingPredicate().Invoke(inLHS, inRHS); }
	}

	// Port: the lambda of SolveConstraints' sort as a struct comparer, see ContactOrderingLess
	private readonly ref struct ConstraintTimeOfImpactLess : ILess<int>
	{
		private readonly ReadOnlySpan<Constraint> mConstraints;

		public ConstraintTimeOfImpactLess(List<Constraint> inConstraints) { mConstraints = CollectionsMarshal.AsSpan(inConstraints); }

		public bool Invoke(int inLHS, int inRHS)
		{
			Constraint lhs = mConstraints[inLHS];
			Constraint rhs = mConstraints[inRHS];

			// If both constraints hit at t = 0 then order the one that will push the character furthest first
			// Note that because we add velocity to penetrating contacts, this will also resolve contacts that penetrate the most
			if (lhs.mTOI <= 0.0f && rhs.mTOI <= 0.0f)
				return lhs.mProjectedVelocity > rhs.mProjectedVelocity;

			// Then sort on time of impact
			if (lhs.mTOI != rhs.mTOI)
				return lhs.mTOI < rhs.mTOI;

			// As a tie breaker sort static first so it has the most influence
			return lhs.mContact.mMotionTypeB > rhs.mContact.mMotionTypeB;
		}
	}

	// Sorting predicate for making contact order deterministic
	private struct ContactOrderingPredicate
	{
		public readonly bool Invoke(in CharacterContact inLHS, in CharacterContact inRHS)
		{
			if (inLHS.mBodyB != inRHS.mBodyB)
				return inLHS.mBodyB < inRHS.mBodyB;

			if (inLHS.mCharacterIDB != inRHS.mCharacterIDB)
				return inLHS.mCharacterIDB < inRHS.mCharacterIDB;

			return inLHS.mSubShapeIDB.GetValue() < inRHS.mSubShapeIDB.GetValue();
		}
	}

	// using IgnoredContactList = Array<CharacterContactKey, STLTempAllocator<CharacterContactKey>>;

	// A constraint that limits the movement of the character
	private class Constraint
	{
		public Constraint() { }

		public Constraint(Constraint inRHS)
		{
			mContacts = inRHS.mContacts;
			mContactIndex = inRHS.mContactIndex;
			mTOI = inRHS.mTOI;
			mProjectedVelocity = inRHS.mProjectedVelocity;
			mLinearVelocity = inRHS.mLinearVelocity;
			mPlane = inRHS.mPlane;
			mIsSteepSlope = inRHS.mIsSteepSlope;
		}

		/// <summary>The list that holds the contact that this constraint was generated from</summary>
		public List<CharacterContact> mContacts;
		/// <summary>Index in mContacts of the contact that this constraint was generated from</summary>
		public int mContactIndex = -1;
		/// <summary>Contact that this constraint was generated from</summary>
		public ref CharacterContact mContact => ref CollectionsMarshal.AsSpan(mContacts)[mContactIndex];
		/// <summary>Calculated time of impact (can be negative if penetrating)</summary>
		public float mTOI;
		/// <summary>Velocity of the contact projected on the contact normal (negative if separating)</summary>
		public float mProjectedVelocity;
		/// <summary>Velocity of the contact (can contain a corrective velocity to resolve penetration)</summary>
		public Vec3 mLinearVelocity;
		/// <summary>Plane around the origin that describes how far we can displace (from the origin)</summary>
		public Plane mPlane;
		/// <summary>If this constraint belongs to a steep slope</summary>
		public bool mIsSteepSlope = false;
	}

	// using ConstraintList = Array<Constraint, STLTempAllocator<Constraint>>;

	// Collision collector that collects hits for CollideShape
	private class ContactCollector : CollideShapeCollector
	{
		public ContactCollector(PhysicsSystem inSystem, CharacterVirtual inCharacter, uint inMaxHits, float inHitReductionCosMaxAngle, Vec3Arg inUp, RVec3Arg inBaseOffset, List<CharacterContact> outContacts)
		{
			Init(inSystem, inCharacter, inMaxHits, inHitReductionCosMaxAngle, inUp, inBaseOffset, outContacts);
		}

		// Port: the collector is a stack object in the source; the character keeps one and sets it up again per query instead of allocating (see GetContactsAtPosition)
		public void Init(PhysicsSystem inSystem, CharacterVirtual inCharacter, uint inMaxHits, float inHitReductionCosMaxAngle, Vec3Arg inUp, RVec3Arg inBaseOffset, List<CharacterContact> outContacts)
		{
			Reset();
			SetContext(new TransformedShape());
			mOtherCharacter = null;
			mMaxHitsExceeded = false;
			mBaseOffset = inBaseOffset;
			mUp = inUp;
			mSystem = inSystem;
			mCharacter = inCharacter;
			mContacts = outContacts;
			mMaxHits = inMaxHits;
			mHitReductionCosMaxAngle = inHitReductionCosMaxAngle;
		}

		public override void SetUserData(uint64 inUserData)
		{
			// The user data is a GCHandle value set by CharacterVsCharacterCollisionSimple, 0 is nullptr
			mOtherCharacter = inUserData != 0 ? (CharacterVirtual)GCHandle.FromIntPtr((nint)inUserData).Target : null;
		}

		public override void AddHit(in CollideShapeResult inResult)
		{
			// If we exceed our contact limit, try to clean up near-duplicate contacts
			if (mContacts.Count == mMaxHits)
			{
				// Flag that we hit this code path
				mMaxHitsExceeded = true;

				// Check if we can do reduction
				if (mHitReductionCosMaxAngle > -1.0f)
				{
					// Loop all contacts and find similar contacts
					for (int i = (int)mContacts.Count - 1; i >= 0; --i)
					{
						ref CharacterContact contact_i = ref CollectionsMarshal.AsSpan(mContacts)[i];
						for (int j = i - 1; j >= 0; --j)
						{
							ref CharacterContact contact_j = ref CollectionsMarshal.AsSpan(mContacts)[j];
							if (contact_i.IsSameBody(contact_j)
								&& contact_i.mContactNormal.Dot(contact_j.mContactNormal) > mHitReductionCosMaxAngle) // Very similar contact normals
							{
								// Remove the contact with the biggest distance
								bool i_is_last = i == (int)mContacts.Count - 1;
								if (contact_i.mDistance > contact_j.mDistance)
								{
									// Remove i
									if (!i_is_last)
										contact_i = mContacts[^1];
									mContacts.RemoveAt(mContacts.Count - 1);

									// Break out of the loop, i is now an element that we already processed
									break;
								}
								else
								{
									// Remove j
									contact_j = mContacts[^1];
									mContacts.RemoveAt(mContacts.Count - 1);

									// If i was the last element, we just moved it into position j. Break out of the loop, we'll see it again later.
									if (i_is_last)
										break;
								}
							}
						}
					}
				}

				if (mContacts.Count == mMaxHits)
				{
					// There are still too many hits, give up!
					ForceEarlyOut();
					return;
				}
			}

			if (inResult.mBodyID2.IsInvalid())
			{
				// Assuming this is a hit against another character
				JPH.Assert(mOtherCharacter != null);

				// Create contact with other character
				mContacts.Add(new CharacterContact());
				ref CharacterContact contact = ref CollectionsMarshal.AsSpan(mContacts)[^1];
				sFillCharacterContactProperties(ref contact, mOtherCharacter, mBaseOffset, inResult.mContactPointOn2, inResult.mPenetrationAxis, inResult.mPenetrationDepth, inResult.mSubShapeID2);
				contact.mFraction = 0.0f;
			}
			else
			{
				// Create contact with other body
				using var @lock = new BodyLockRead(mSystem.GetBodyLockInterface(), inResult.mBodyID2);
				if (@lock.SucceededAndIsInBroadPhase())
				{
					mContacts.Add(new CharacterContact());
					ref CharacterContact contact = ref CollectionsMarshal.AsSpan(mContacts)[^1];
					TransformedShape context = GetContext();
					sFillContactProperties(mCharacter, ref contact, @lock.GetBody(), mUp, mBaseOffset, context, inResult.mContactPointOn2, inResult.mPenetrationAxis, inResult.mPenetrationDepth, inResult.mSubShapeID2, inResult.mBodyID2);
					contact.mFraction = 0.0f;
				}
			}
		}

		public RVec3 mBaseOffset;
		public Vec3 mUp;
		public PhysicsSystem mSystem;
		public CharacterVirtual mCharacter;
		public CharacterVirtual mOtherCharacter = null;
		public List<CharacterContact> mContacts;
		public uint mMaxHits;
		public float mHitReductionCosMaxAngle;
		public bool mMaxHitsExceeded = false;
	}

	// A collision collector that collects hits for CastShape
	private class ContactCastCollector : CastShapeCollector
	{
		public ContactCastCollector(PhysicsSystem inSystem, CharacterVirtual inCharacter, Vec3Arg inDisplacement, Vec3Arg inUp, List<CharacterContactKey> inIgnoredContacts, RVec3Arg inBaseOffset, ref CharacterContact outContact, bool IgnoreInitialOverlap)
		{
			Init(inSystem, inCharacter, inDisplacement, inUp, inIgnoredContacts, inBaseOffset, ref outContact, IgnoreInitialOverlap);
		}

		// Port: the collector is a stack object in the source; the character keeps one and sets it up again per query instead of allocating (see ValidateMovement)
		public void Init(PhysicsSystem inSystem, CharacterVirtual inCharacter, Vec3Arg inDisplacement, Vec3Arg inUp, List<CharacterContactKey> inIgnoredContacts, RVec3Arg inBaseOffset, ref CharacterContact outContact, bool IgnoreInitialOverlap)
		{
			Reset();
			SetContext(new TransformedShape());
			mOtherCharacter = null;
			mBaseOffset = inBaseOffset;
			mDisplacement = inDisplacement;
			mUp = inUp;
			mSystem = inSystem;
			mCharacter = inCharacter;
			mIgnoredContacts = inIgnoredContacts;
			mContact = outContact;
			this.IgnoreInitialOverlap = IgnoreInitialOverlap;
		}

		public override void SetUserData(uint64 inUserData)
		{
			// The user data is a GCHandle value set by CharacterVsCharacterCollisionSimple, 0 is nullptr
			mOtherCharacter = inUserData != 0 ? (CharacterVirtual)GCHandle.FromIntPtr((nint)inUserData).Target : null;
		}

		public override void AddHit(in ShapeCastResult inResult)
		{
			if (inResult.mFraction < mContact.mFraction // Since we're doing checks against the world and against characters, we may get a hit with a higher fraction than the previous hit
				&& (!IgnoreInitialOverlap || inResult.mFraction > 0.0f) // Ignore collisions at fraction = 0
				&& inResult.mPenetrationAxis.Dot(mDisplacement) > 0.0f) // Ignore penetrations that we're moving away from
			{
				// Test if this contact should be ignored
				foreach (CharacterContactKey c in CollectionsMarshal.AsSpan(mIgnoredContacts)) // Port: a span, the list's enumerator is a call per element
					if (c.mBodyB == inResult.mBodyID2 && c.mSubShapeIDB == inResult.mSubShapeID2)
						return;

				CharacterContact contact = new CharacterContact();

				if (inResult.mBodyID2.IsInvalid())
				{
					// Assuming this is a hit against another character
					JPH.Assert(mOtherCharacter != null);

					// Create contact with other character
					sFillCharacterContactProperties(ref contact, mOtherCharacter, mBaseOffset, inResult.mContactPointOn2, inResult.mPenetrationAxis, inResult.mPenetrationDepth, inResult.mSubShapeID2);
				}
				else
				{
					// Lock body only while we fetch contact properties
					using var @lock = new BodyLockRead(mSystem.GetBodyLockInterface(), inResult.mBodyID2);
					if (!@lock.SucceededAndIsInBroadPhase())
						return;

					// Sweeps don't result in OnContactAdded callbacks so we can ignore sensors here
					Body body = @lock.GetBody();
					if (body.IsSensor())
						return;

					// Convert the hit result into a contact
					TransformedShape context = GetContext();
					sFillContactProperties(mCharacter, ref contact, body, mUp, mBaseOffset, context, inResult.mContactPointOn2, inResult.mPenetrationAxis, inResult.mPenetrationDepth, inResult.mSubShapeID2, inResult.mBodyID2);
				}

				contact.mFraction = inResult.mFraction;

				// Check if the contact that will make us penetrate more than the allowed tolerance
				if (contact.mDistance + contact.mContactNormal.Dot(mDisplacement) < -mCharacter.mCollisionTolerance
					&& mCharacter.ValidateContact(contact))
				{
					mContact = contact;
					UpdateEarlyOutFraction(contact.mFraction);
				}
			}
		}

		// Non-type template parameter
		public bool IgnoreInitialOverlap;

		public RVec3 mBaseOffset;
		public Vec3 mDisplacement;
		public Vec3 mUp;
		public PhysicsSystem mSystem;
		public CharacterVirtual mCharacter;
		public CharacterVirtual mOtherCharacter = null;
		public List<CharacterContactKey> mIgnoredContacts;
		// The C++ holds a reference to the caller's contact, the callers copy mContact back after the cast
		public CharacterContact mContact = new CharacterContact();
	}

	// Helper function to convert a Jolt collision result into a contact
	// Port: takes the collector's context instead of the collector (a template parameter in the source), A generic over the collector classes is shared code that calls GetContext through interface dispatch.
	// The result arrives as the five fields it reads: a ShapeCastResult converts to a CollideShapeResult by copying its two 528-byte faces, a reference to the base class in the source.
	private static void sFillContactProperties(CharacterVirtual inCharacter, ref CharacterContact outContact, Body inBody, Vec3Arg inUp, RVec3Arg inBaseOffset, in TransformedShape inContext, Vec3Arg inContactPointOn2, Vec3Arg inPenetrationAxis, float inPenetrationDepth, in SubShapeID inSubShapeID2, BodyID inBodyID2)
	{
		// Get adjusted body velocity
		Vec3 linear_velocity, angular_velocity;
		inCharacter.GetAdjustedBodyVelocity(inBody, out linear_velocity, out angular_velocity);

		outContact.mPosition = inBaseOffset + inContactPointOn2;
		outContact.mLinearVelocity = linear_velocity + angular_velocity.Cross((Vec3)(outContact.mPosition - inBody.GetCenterOfMassPosition())); // Calculate point velocity
		outContact.mContactNormal = -inPenetrationAxis.NormalizedOr(Vec3.sZero());
		outContact.mSurfaceNormal = inContext.GetWorldSpaceSurfaceNormal(inSubShapeID2, outContact.mPosition);
		outContact.mIsBackFacingContact = outContact.mContactNormal.Dot(outContact.mSurfaceNormal) < -0.0174524f; // Allow a 1 degree slop, perpendicular is not backfacing
		if (outContact.mIsBackFacingContact)
			outContact.mSurfaceNormal = -outContact.mSurfaceNormal; // Flip surface normal if we're hitting a back face
		if (outContact.mContactNormal.Dot(inUp) > outContact.mSurfaceNormal.Dot(inUp))
			outContact.mSurfaceNormal = outContact.mContactNormal; // Replace surface normal with contact normal if the contact normal is pointing more upwards
		outContact.mDistance = -inPenetrationDepth;
		outContact.mBodyB = inBodyID2;
		outContact.mSubShapeIDB = inSubShapeID2;
		outContact.mMotionTypeB = inBody.GetMotionType();
		outContact.mIsSensorB = inBody.IsSensor();
		outContact.mUserData = inBody.GetUserData();
		outContact.mMaterial = inContext.GetMaterial(inSubShapeID2);
	}

	private static void sFillCharacterContactProperties(ref CharacterContact outContact, CharacterVirtual inOtherCharacter, RVec3Arg inBaseOffset, Vec3Arg inContactPointOn2, Vec3Arg inPenetrationAxis, float inPenetrationDepth, in SubShapeID inSubShapeID2)
	{
		outContact.mPosition = inBaseOffset + inContactPointOn2;
		outContact.mLinearVelocity = inOtherCharacter.GetLinearVelocity();
		outContact.mSurfaceNormal = outContact.mContactNormal = -inPenetrationAxis.NormalizedOr(Vec3.sZero());
		outContact.mDistance = -inPenetrationDepth;
		outContact.mCharacterIDB = inOtherCharacter.GetID();
		outContact.mCharacterB = inOtherCharacter;
		outContact.mSubShapeIDB = inSubShapeID2;
		outContact.mMotionTypeB = EMotionType.Kinematic; // Other character is kinematic, we can't directly move it
		outContact.mIsSensorB = false;
		outContact.mUserData = inOtherCharacter.GetUserData();
		outContact.mMaterial = PhysicsMaterial.sDefault;
	}

	// Move the shape from ioPosition and try to displace it by inVelocity * inDeltaTime, this will try to slide the shape along the world geometry
	private void MoveShape(ref RVec3 ioPosition, Vec3Arg inVelocity, float inDeltaTime, List<CharacterContact> outActiveContacts, BroadPhaseLayerFilter inBroadPhaseLayerFilter, ObjectLayerFilter inObjectLayerFilter, BodyFilter inBodyFilter, ShapeFilter inShapeFilter, TempAllocator inAllocator
#if JPH_DEBUG_RENDERER
		, bool inDrawConstraints = false
#endif // JPH_DEBUG_RENDERER
		)
	{
		Vec3 movement_direction = inVelocity.NormalizedOr(Vec3.sZero());

		// Port: the source's temp allocator hands out the lists' storage without clearing it, while a new List per iteration
		// allocates and zeroes mMaxNumHits contacts (tens of KB), so the lists are kept on the character and cleared per iteration
		List<CharacterContact> contacts = RentContacts((int)mMaxNumHits);
		List<CharacterContactKey> ignored_contacts = mScratchIgnoredContacts ?? new List<CharacterContactKey>();
		mScratchIgnoredContacts = null;
		List<Constraint> constraints = mScratchConstraints ?? new List<Constraint>();
		mScratchConstraints = null;

		float time_remaining = inDeltaTime;
		for (uint iteration = 0; iteration < mMaxCollisionIterations && time_remaining >= mMinTimeRemaining; iteration++)
		{
			// Determine contacts in the neighborhood
			contacts.Clear();
			GetContactsAtPosition(ioPosition, movement_direction, mShape, contacts, inBroadPhaseLayerFilter, inObjectLayerFilter, inBodyFilter, inShapeFilter);


			// Remove contacts with the same body that have conflicting normals
			ignored_contacts.Clear();
			ignored_contacts.EnsureCapacity(contacts.Count);
			RemoveConflictingContacts(contacts, ignored_contacts);

			// Convert contacts into constraints
			ReleaseConstraints(constraints);
			constraints.EnsureCapacity(contacts.Count * 2);
			DetermineConstraints(contacts, inDeltaTime, constraints);

#if JPH_DEBUG_RENDERER
			bool draw_constraints = inDrawConstraints && iteration == 0;
			if (draw_constraints)
			{
				foreach (Constraint c in constraints)
				{
					// Draw contact point
					DebugRenderer.sInstance.DrawMarker(c.mContact.mPosition, Color.sYellow, 0.05f);
					Vec3 dist_to_plane = -c.mPlane.GetConstant() * c.mPlane.GetNormal();

					// Draw arrow towards surface that we're hitting
					DebugRenderer.sInstance.DrawArrow(c.mContact.mPosition, c.mContact.mPosition - dist_to_plane, Color.sYellow, 0.05f);

					// Draw plane around the player position indicating the space that we can move
					DebugRenderer.sInstance.DrawPlane(mPosition + dist_to_plane, c.mPlane.GetNormal(), Color.sCyan, 1.0f);
					DebugRenderer.sInstance.DrawArrow(mPosition + dist_to_plane, mPosition + dist_to_plane + c.mContact.mSurfaceNormal, Color.sRed, 0.05f);
				}
			}
#endif // JPH_DEBUG_RENDERER

			// Solve the displacement using these constraints
			Vec3 displacement;
			float time_simulated;
			SolveConstraints(inVelocity, inDeltaTime, time_remaining, constraints, ignored_contacts, out time_simulated, out displacement, inAllocator
			#if JPH_DEBUG_RENDERER
				, draw_constraints
			#endif // JPH_DEBUG_RENDERER
				);

			// Store the contacts now that the colliding ones have been marked
			if (outActiveContacts != null)
				outActiveContacts.Assign(contacts);

			// Do a sweep to test if the path is really unobstructed
			CharacterContact cast_contact = new CharacterContact();
			if (ValidateMovement(ioPosition, displacement, out cast_contact, ignored_contacts, inBroadPhaseLayerFilter, inObjectLayerFilter, inBodyFilter, inShapeFilter))
			{
				displacement *= cast_contact.mFraction;
				time_simulated *= cast_contact.mFraction;
			}

			// Update the position
			ioPosition += displacement;
			time_remaining -= time_simulated;

			// If the displacement during this iteration was too small we assume we cannot further progress this update
			if (displacement.LengthSq() < 1.0e-8f)
				break;
		}

		// Port: hand the lists back for the next call
		contacts.Clear();
		ignored_contacts.Clear();
		ReleaseConstraints(constraints);
		mScratchContacts = contacts;
		mScratchIgnoredContacts = ignored_contacts;
		mScratchConstraints = constraints;
	}

	// Port: scratch lists (see MoveShape). A list is taken (the field is cleared) while in use so that a re-entrant call allocates its own
	private List<CharacterContact> RentContacts(int inCapacity)
	{
		List<CharacterContact> contacts = mScratchContacts ?? new List<CharacterContact>();
		mScratchContacts = null;
		contacts.Clear();
		contacts.EnsureCapacity(inCapacity);
		return contacts;
	}

	// Port: the source's Constraint is a struct in an array; as a class each one is an allocation, so they are recycled through a pool
	private Constraint RentConstraint()
	{
		int count = mConstraintPool.Count;
		if (count == 0)
			return new Constraint();
		Constraint constraint = mConstraintPool[count - 1];
		mConstraintPool.RemoveAt(count - 1);
		constraint.mContacts = null;
		constraint.mContactIndex = -1;
		constraint.mTOI = 0.0f;
		constraint.mProjectedVelocity = 0.0f;
		constraint.mLinearVelocity = default;
		constraint.mPlane = default;
		constraint.mIsSteepSlope = false;
		return constraint;
	}

	private void ReleaseConstraints(List<Constraint> ioConstraints)
	{
		mConstraintPool.AddRange(ioConstraints);
		ioConstraints.Clear();
	}

	private readonly List<Constraint> mConstraintPool = new List<Constraint>();
	private List<CharacterContact>? mScratchContacts;
	private List<CharacterContactKey>? mScratchIgnoredContacts;
	private List<Constraint>? mScratchConstraints;
	private readonly List<CharacterContactKey> mDummyIgnoredContacts = new List<CharacterContactKey>();
	private IgnoreSingleBodyFilterChained? mScratchBodyFilter;
	private ContactCollector? mScratchContactCollector;
	private ContactCastCollector? mScratchCastCollector;

	// Port: the body filter of a query is a stack object in the source; rented from the character instead of allocated per query, returned by the caller once the query has run
	private IgnoreSingleBodyFilterChained RentBodyFilter(BodyFilter inBodyFilter)
	{
		IgnoreSingleBodyFilterChained filter = mScratchBodyFilter;
		mScratchBodyFilter = null;
		if (filter == null)
			return new IgnoreSingleBodyFilterChained(mInnerBodyID, inBodyFilter);
		filter.Init(mInnerBodyID, inBodyFilter);
		return filter;
	}

	// Port: see RentBodyFilter
	private ContactCastCollector RentCastCollector(Vec3Arg inDisplacement, List<CharacterContactKey> inIgnoredContacts, RVec3Arg inBaseOffset, ref CharacterContact outContact, bool IgnoreInitialOverlap)
	{
		ContactCastCollector collector = mScratchCastCollector;
		mScratchCastCollector = null;
		if (collector == null)
			return new ContactCastCollector(mSystem, this, inDisplacement, mUp, inIgnoredContacts, inBaseOffset, ref outContact, IgnoreInitialOverlap);
		collector.Init(mSystem, this, inDisplacement, mUp, inIgnoredContacts, inBaseOffset, ref outContact, IgnoreInitialOverlap);
		return collector;
	}

	// Port: see RentBodyFilter
	private void ReturnCastScratch(IgnoreSingleBodyFilterChained inBodyFilter, ContactCastCollector inCollector)
	{
		inCollector.mIgnoredContacts = null; // The scratch collector does not hold on to the caller's list
		mScratchBodyFilter = inBodyFilter;
		mScratchCastCollector = inCollector;
	}

	// Ask the callback if inContact is a valid contact point
	private bool ValidateContact(in CharacterContact inContact)
	{
		if (mListener == null)
			return true;

		if (inContact.mCharacterB != null)
			return mListener.OnCharacterContactValidate(this, inContact);
		else
			return mListener.OnContactValidate(this, inContact);
	}

	// Trigger the contact callback for inContact and get the contact settings
	private void ContactAdded(in CharacterContact inContact, ref CharacterContactSettings ioSettings)
	{
		if (mListener != null)
		{
			// Check if we already know this contact
			UnorderedMap<CharacterContactKey, ListenerContactValue>.iterator it = mListenerContacts.find(inContact);
			if (it != mListenerContacts.end())
			{
				// Max 1 contact persisted callback
				if (++it.GetValue().Item2.mCount == 1)
				{
					if (inContact.mCharacterB != null)
						mListener.OnCharacterContactPersisted(this, inContact, ref ioSettings);
					else
						mListener.OnContactPersisted(this, inContact, ref ioSettings);
					it.GetValue().Item2.mSettings = ioSettings;
				}
				else
				{
					// Reuse the settings from the last call
					ioSettings = it.GetValue().Item2.mSettings;
				}
			}
			else
			{
				// New contact
				if (inContact.mCharacterB != null)
					mListener.OnCharacterContactAdded(this, inContact, ref ioSettings);
				else
					mListener.OnContactAdded(this, inContact, ref ioSettings);
				mListenerContacts.insert((new CharacterContactKey(inContact), new ListenerContactValue(ioSettings)));
			}
		}
	}

	// Tests the shape for collision around inPosition
	private void GetContactsAtPosition(RVec3Arg inPosition, Vec3Arg inMovementDirection, Shape inShape, List<CharacterContact> outContacts, BroadPhaseLayerFilter inBroadPhaseLayerFilter, ObjectLayerFilter inObjectLayerFilter, BodyFilter inBodyFilter, ShapeFilter inShapeFilter)
	{
		// Remove previous results
		outContacts.Clear();

		// Body filter
		// Port: the filter and collector are stack objects in the source, rented from the character here so a query does not allocate them
		IgnoreSingleBodyFilterChained body_filter = RentBodyFilter(inBodyFilter);

		// Collide shape
		ContactCollector collector = mScratchContactCollector;
		mScratchContactCollector = null;
		if (collector != null)
			collector.Init(mSystem, this, mMaxNumHits, mHitReductionCosMaxAngle, mUp, mPosition, outContacts);
		else
			collector = new ContactCollector(mSystem, this, mMaxNumHits, mHitReductionCosMaxAngle, mUp, mPosition, outContacts);
		CheckCollision(inPosition, mRotation, inMovementDirection, mPredictiveContactDistance, inShape, mPosition, collector, inBroadPhaseLayerFilter, inObjectLayerFilter, body_filter, inShapeFilter);
		mScratchBodyFilter = body_filter;

		// The broadphase bounding boxes will not be deterministic, which means that the order in which the contacts are received by the collector is not deterministic.
		// Therefore we need to sort the contacts to preserve determinism. Note that currently this will fail if we exceed mMaxNumHits hits.
		QuickSort(CollectionsMarshal.AsSpan(outContacts), 0, outContacts.Count, new ContactOrderingLess());

		// Flag if we exceeded the max number of hits
		mMaxHitsExceeded = collector.mMaxHitsExceeded;
		collector.mContacts = null; // Port: the scratch collector does not hold on to the caller's list
		mScratchContactCollector = collector;

		// Reduce distance to contact by padding to ensure we stay away from the object by a little margin
		// (this will make collision detection cheaper - especially for sweep tests as they won't hit the surface if we're properly sliding)
		foreach (ref CharacterContact c in CollectionsMarshal.AsSpan(outContacts))
		{
			c.mDistance -= mCharacterPadding;

			if (c.mCharacterB != null)
				c.mDistance -= c.mCharacterB.mCharacterPadding;
		}
	}

	// Remove penetrating contacts with the same body that have conflicting normals, leaving these will make the character mover get stuck
	private void RemoveConflictingContacts(List<CharacterContact> ioContacts, List<CharacterContactKey> outIgnoredContacts)
	{
		// Only use this algorithm if we're penetrating further than this (due to numerical precision issues we can always penetrate a little bit and we don't want to discard contacts if they just have a tiny penetration)
		// We do need to account for padding (see GetContactsAtPosition) that is removed from the contact distances, to compensate we add it to the cMinRequiredPenetration
		float cMinRequiredPenetration = 1.25f * mCharacterPadding;

		// Discard conflicting penetrating contacts
		for (size_t c1 = 0; c1 < (size_t)ioContacts.Count; c1++)
		{
			ref CharacterContact contact1 = ref CollectionsMarshal.AsSpan(ioContacts)[(int)c1];
			if (contact1.mDistance <= -cMinRequiredPenetration) // Only for penetrations
				for (size_t c2 = c1 + 1; c2 < (size_t)ioContacts.Count; c2++)
				{
					ref CharacterContact contact2 = ref CollectionsMarshal.AsSpan(ioContacts)[(int)c2];
					if (contact1.IsSameBody(contact2)
						&& contact2.mDistance <= -cMinRequiredPenetration // Only for penetrations
						&& contact1.mContactNormal.Dot(contact2.mContactNormal) < 0.0f) // Only opposing normals
					{
						// Discard contacts with the least amount of penetration
						if (contact1.mDistance < contact2.mDistance)
						{
							// Discard the 2nd contact
							outIgnoredContacts.Add(new CharacterContactKey(contact2));
							ioContacts.RemoveAt((int)c2);
							c2--;
						}
						else
						{
							// Discard the first contact
							outIgnoredContacts.Add(new CharacterContactKey(contact1));
							ioContacts.RemoveAt((int)c1);
							c1--;
							break;
						}
					}
				}
		}
	}

	// Convert contacts into constraints. The character is assumed to start at the origin and the constraints are planes around the origin that confine the movement of the character.
	private void DetermineConstraints(List<CharacterContact> inContacts, float inDeltaTime, List<Constraint> outConstraints)
	{
		for (int c_index = 0; c_index < inContacts.Count; c_index++)
		{
			ref CharacterContact c = ref CollectionsMarshal.AsSpan(inContacts)[c_index];
			Vec3 contact_velocity = c.mLinearVelocity;

			// Penetrating contact: Add a contact velocity that pushes the character out at the desired speed
			if (c.mDistance < 0.0f)
				contact_velocity -= c.mContactNormal * c.mDistance * mPenetrationRecoverySpeed / inDeltaTime;

			// Convert to a constraint
			Constraint constraint = RentConstraint();
			outConstraints.Add(constraint);
			constraint.mContacts = inContacts;
			constraint.mContactIndex = c_index;
			constraint.mLinearVelocity = contact_velocity;
			constraint.mPlane = new Plane(c.mContactNormal, c.mDistance);

			// Next check if the angle is too steep and if it is add an additional constraint that holds the character back
			if (IsSlopeTooSteep(c.mSurfaceNormal))
			{
				// Only take planes that point up.
				// Note that we use the contact normal to allow for better sliding as the surface normal may be in the opposite direction of movement.
				float dot = c.mContactNormal.Dot(mUp);
				if (dot > 1.0e-3f) // Add a little slack, if the normal is perfectly horizontal we already have our vertical plane.
				{
					// Mark the slope constraint as steep
					constraint.mIsSteepSlope = true;

					// Make horizontal normal
					Vec3 normal = (c.mContactNormal - dot * mUp).Normalized();

					// Create a secondary constraint that blocks horizontal movement
					Constraint vertical_constraint = RentConstraint();
					outConstraints.Add(vertical_constraint);
					vertical_constraint.mContacts = inContacts;
					vertical_constraint.mContactIndex = c_index;
					vertical_constraint.mLinearVelocity = c.mLinearVelocity.Dot(normal) * normal; // Project the contact velocity on the new normal so that both planes push at an equal rate. We ignore velocity added to push characters out of collision as that can get characters stuck if they are surrounded on all sides by steep slopes.
					vertical_constraint.mPlane = new Plane(normal, c.mDistance / normal.Dot(c.mContactNormal)); // Calculate the distance we have to travel horizontally to hit the contact plane
				}
			}
		}
	}

	// Use the constraints to solve the displacement of the character. This will slide the character on the planes around the origin for as far as possible.
	[SkipLocalsInit] // Port: the stack buffers below are not zeroed, Resize clears what it hands out and the other locals are assigned before use
	private void SolveConstraints(Vec3Arg inVelocity, float inDeltaTime, float inTimeRemaining, List<Constraint> ioConstraints, List<CharacterContactKey> ioIgnoredContacts, out float outTimeSimulated, out Vec3 outDisplacement, TempAllocator inAllocator
#if JPH_DEBUG_RENDERER
		, bool inDrawConstraints = false
#endif // JPH_DEBUG_RENDERER
		)
	{
		// If there are no constraints we can immediately move to our target
		if (ioConstraints.Count == 0)
		{
			outDisplacement = inVelocity * inTimeRemaining;
			outTimeSimulated = inTimeRemaining;
			return;
		}

		// Create array that holds the constraints in order of time of impact (sort will happen later)
		// Port: starts on the stack (the source's temp allocator is a bump allocator); a pool-backed list costs a thread-local pool rent and return per call
		using var sorted_constraints = new LocalList<int>(stackalloc int[128]);
		sorted_constraints.ResizeUninitialized(ioConstraints.Count); // Every element is written below
		for (size_t index = 0; index < (size_t)sorted_constraints.Count; index++)
			sorted_constraints[(int)index] = (int)index;

		// This is the velocity we use for the displacement, if we hit something it will be shortened
		Vec3 velocity = inVelocity;

		// Keep track of the last velocity that was applied to the character so that we can detect when the velocity reverses
		Vec3 last_velocity = inVelocity;

		// Start with no displacement
		outDisplacement = Vec3.sZero();
		outTimeSimulated = 0.0f;

		// These are the contacts that we hit previously without moving a significant distance
		using var previous_contacts = new LocalList<int>(stackalloc int[32]);
		previous_contacts.Resize((int)mMaxConstraintIterations);
		int num_previous_contacts = 0;

		// Loop for a max amount of iterations
		for (uint iteration = 0; iteration < mMaxConstraintIterations; iteration++)
		{
			// Calculate time of impact for all constraints
			foreach (Constraint c in CollectionsMarshal.AsSpan(ioConstraints)) // Port: a span, the list's enumerator is a call per element
			{
				// Project velocity on plane direction
				c.mProjectedVelocity = c.mPlane.GetNormal().Dot(c.mLinearVelocity - velocity);
				if (c.mProjectedVelocity < 1.0e-6f)
				{
					c.mTOI = FLT_MAX;
				}
				else
				{
					// Distance to plane
					float dist = c.mPlane.SignedDistance(outDisplacement);

					if (dist - c.mProjectedVelocity * inTimeRemaining > -1.0e-4f)
					{
						// Too little penetration, accept the movement
						c.mTOI = FLT_MAX;
					}
					else
					{
						// Calculate time of impact
						c.mTOI = (0.0f < dist / c.mProjectedVelocity ? dist / c.mProjectedVelocity : 0.0f);
					}
				}
			}

			// Sort constraints on proximity
			QuickSort(sorted_constraints.AsSpan(), 0, sorted_constraints.Count, new ConstraintTimeOfImpactLess(ioConstraints));

			// Find the first valid constraint
			int constraint = -1;
			for (int sorted_index = 0; sorted_index < sorted_constraints.Count; sorted_index++)
			{
				int c = sorted_constraints[sorted_index];

				// Take the first contact and see if we can reach it
				if (ioConstraints[c].mTOI >= inTimeRemaining)
				{
					// We can reach our goal!
					outDisplacement += velocity * inTimeRemaining;
					outTimeSimulated += inTimeRemaining;
					return;
				}

				// Test if this contact was discarded by the contact callback before
				if (ioConstraints[c].mContact.mWasDiscarded)
					continue;

				// Handle the contact
				if (!ioConstraints[c].mContact.mHadCollision
					&& !HandleContact(velocity, ioConstraints[c], inDeltaTime))
				{
					// Constraint should be ignored, remove it from the list
					ioConstraints[c].mContact.mWasDiscarded = true;

					// Mark it as ignored for ValidateMovement
					ioIgnoredContacts.Add(new CharacterContactKey(ioConstraints[c].mContact));
					continue;
				}

				// Cancel velocity of constraint if it cannot push the character
				if (!ioConstraints[c].mContact.mCanPushCharacter)
					ioConstraints[c].mLinearVelocity = Vec3.sZero();

				// We found the first constraint that we want to collide with
				constraint = c;
				break;
			}

			if (constraint == -1)
			{
				// All constraints were discarded, we can reach our goal!
				outDisplacement += velocity * inTimeRemaining;
				outTimeSimulated += inTimeRemaining;
				return;
			}

			// Move to the contact
			outDisplacement += velocity * ioConstraints[constraint].mTOI;
			inTimeRemaining -= ioConstraints[constraint].mTOI;
			outTimeSimulated += ioConstraints[constraint].mTOI;

			// If there's not enough time left to be simulated, bail
			if (inTimeRemaining < mMinTimeRemaining)
				return;

			// If we've moved significantly, clear all previous contacts
			if (ioConstraints[constraint].mTOI > 1.0e-4f)
				num_previous_contacts = 0;

			// Get the normal of the plane we're hitting
			Vec3 plane_normal = ioConstraints[constraint].mPlane.GetNormal();

			// If we're hitting a steep slope we cancel the velocity towards the slope first so that we don't end up sliding up the slope
			// (we may hit the slope before the vertical wall constraint we added which will result in a small movement up causing jitter in the character movement)
			if (ioConstraints[constraint].mIsSteepSlope)
			{
				// We're hitting a steep slope, create a vertical plane that blocks any further movement up the slope (note: not normalized)
				Vec3 vertical_plane_normal = plane_normal - plane_normal.Dot(mUp) * mUp;

				// Get the relative velocity between the character and the constraint
				Vec3 slope_relative_velocity = velocity - ioConstraints[constraint].mLinearVelocity;

				// Remove velocity towards the slope
				velocity = velocity - (slope_relative_velocity.Dot(vertical_plane_normal) < 0.0f ? slope_relative_velocity.Dot(vertical_plane_normal) : 0.0f) * vertical_plane_normal / vertical_plane_normal.LengthSq();
			}

			// Get the relative velocity between the character and the constraint
			Vec3 relative_velocity = velocity - ioConstraints[constraint].mLinearVelocity;

			// Calculate new velocity if we cancel the relative velocity in the normal direction
			Vec3 new_velocity = velocity - relative_velocity.Dot(plane_normal) * plane_normal;

			// Find the normal of the previous contact that we will violate the most if we move in this new direction
			float highest_penetration = 0.0f;
			int other_constraint = -1;
			for (int c = 0; c < num_previous_contacts; ++c)
				if (previous_contacts[c] != constraint)
				{
					// Calculate how much we will penetrate if we move in this direction
					Vec3 other_normal = ioConstraints[previous_contacts[c]].mPlane.GetNormal();
					float penetration = (ioConstraints[previous_contacts[c]].mLinearVelocity - new_velocity).Dot(other_normal);
					if (penetration > highest_penetration)
					{
						// We don't want parallel or anti-parallel normals as that will cause our cross product below to become zero. Slack is approx 10 degrees.
						float dot = other_normal.Dot(plane_normal);
						if (dot < 0.984f && dot > -0.984f)
						{
							highest_penetration = penetration;
							other_constraint = previous_contacts[c];
						}
					}

					// Cancel the constraint velocity in the other constraint plane's direction so that we won't try to apply it again and keep ping ponging between planes
					ioConstraints[constraint].mLinearVelocity -= (ioConstraints[constraint].mLinearVelocity.Dot(other_normal) < 0.0f ? ioConstraints[constraint].mLinearVelocity.Dot(other_normal) : 0.0f) * other_normal;

					// Cancel the other constraints velocity in this constraint plane's direction so that we won't try to apply it again and keep ping ponging between planes
					ioConstraints[previous_contacts[c]].mLinearVelocity -= (ioConstraints[previous_contacts[c]].mLinearVelocity.Dot(plane_normal) < 0.0f ? ioConstraints[previous_contacts[c]].mLinearVelocity.Dot(plane_normal) : 0.0f) * plane_normal;
				}

			// Check if we found a 2nd constraint
			if (other_constraint != -1)
			{
				// Calculate the sliding direction and project the new velocity onto that sliding direction
				Vec3 other_normal = ioConstraints[other_constraint].mPlane.GetNormal();
				Vec3 slide_dir = plane_normal.Cross(other_normal).Normalized();
				Vec3 velocity_in_slide_dir = new_velocity.Dot(slide_dir) * slide_dir;

				// Calculate the velocity of this constraint perpendicular to the slide direction
				Vec3 perpendicular_velocity = ioConstraints[constraint].mLinearVelocity - ioConstraints[constraint].mLinearVelocity.Dot(slide_dir) * slide_dir;

				// Calculate the velocity of the other constraint perpendicular to the slide direction
				Vec3 other_perpendicular_velocity = ioConstraints[other_constraint].mLinearVelocity - ioConstraints[other_constraint].mLinearVelocity.Dot(slide_dir) * slide_dir;

				// Add all components together
				new_velocity = velocity_in_slide_dir + perpendicular_velocity + other_perpendicular_velocity;
			}

			// Allow application to modify calculated velocity
			if (mListener != null)
			{
				if (ioConstraints[constraint].mContact.mCharacterB != null)
					mListener.OnCharacterContactSolve(this, ioConstraints[constraint].mContact.mCharacterB, ioConstraints[constraint].mContact.mSubShapeIDB, ioConstraints[constraint].mContact.mPosition, ioConstraints[constraint].mContact.mContactNormal, ioConstraints[constraint].mContact.mLinearVelocity, ioConstraints[constraint].mContact.mMaterial, velocity, ref new_velocity);
				else
					mListener.OnContactSolve(this, ioConstraints[constraint].mContact.mBodyB, ioConstraints[constraint].mContact.mSubShapeIDB, ioConstraints[constraint].mContact.mPosition, ioConstraints[constraint].mContact.mContactNormal, ioConstraints[constraint].mContact.mLinearVelocity, ioConstraints[constraint].mContact.mMaterial, velocity, ref new_velocity);
			}

#if JPH_DEBUG_RENDERER
			if (inDrawConstraints)
			{
				// Calculate where to draw
				RVec3 offset = mPosition + new Vec3(0, 0, 2.5f * (iteration + 1));

				// Draw constraint plane
				DebugRenderer.sInstance.DrawPlane(offset, ioConstraints[constraint].mPlane.GetNormal(), Color.sCyan, 1.0f);

				// Draw 2nd constraint plane
				if (other_constraint != -1)
					DebugRenderer.sInstance.DrawPlane(offset, ioConstraints[other_constraint].mPlane.GetNormal(), Color.sBlue, 1.0f);

				// Draw starting velocity
				DebugRenderer.sInstance.DrawArrow(offset, offset + velocity, Color.sGreen, 0.05f);

				// Draw resulting velocity
				DebugRenderer.sInstance.DrawArrow(offset, offset + new_velocity, Color.sRed, 0.05f);
			}
#endif // JPH_DEBUG_RENDERER

			// Update the velocity
			velocity = new_velocity;

			// Add the contact to the list so that next iteration we can avoid violating it again
			previous_contacts[num_previous_contacts] = constraint;
			num_previous_contacts++;

			// Check early out
			if (ioConstraints[constraint].mProjectedVelocity < 1.0e-8f // Constraint should not be pushing, otherwise there may be other constraints that are pushing us
				&& velocity.LengthSq() < 1.0e-8f) // There's not enough velocity left
				return;

			// If the constraint has velocity we accept the new velocity, otherwise check that we didn't reverse velocity
			if (!ioConstraints[constraint].mLinearVelocity.IsNearZero(1.0e-8f))
				last_velocity = ioConstraints[constraint].mLinearVelocity;
			else if (velocity.Dot(last_velocity) < 0.0f)
				return;
		}
	}

	// Get the velocity of a body adjusted by the contact listener
	private void GetAdjustedBodyVelocity(Body inBody, out Vec3 outLinearVelocity, out Vec3 outAngularVelocity)
	{
		// Get real velocity of body
		if (!inBody.IsStatic())
		{
			MotionProperties mp = inBody.GetMotionPropertiesUnchecked();
			outLinearVelocity = mp.GetLinearVelocity();
			outAngularVelocity = mp.GetAngularVelocity();
		}
		else
		{
			outLinearVelocity = outAngularVelocity = Vec3.sZero();
		}

		// Allow application to override
		if (mListener != null)
			mListener.OnAdjustBodyVelocity(this, inBody, ref outLinearVelocity, ref outAngularVelocity);
	}

	// Calculate the ground velocity of the character assuming it's standing on an object with specified linear and angular velocity and with specified center of mass.
	// Note that we don't just take the point velocity because a point on an object with angular velocity traces an arc,
	// so if you just take point velocity * delta time you get an error that accumulates over time
	private Vec3 CalculateCharacterGroundVelocity(RVec3Arg inCenterOfMass, Vec3Arg inLinearVelocity, Vec3Arg inAngularVelocity, float inDeltaTime)
	{
		// Get angular velocity
		float angular_velocity_len_sq = inAngularVelocity.LengthSq();
		if (angular_velocity_len_sq < 1.0e-12f)
			return inLinearVelocity;
		float angular_velocity_len = Sqrt(angular_velocity_len_sq);

		// Calculate the rotation that the object will make in the time step
		Quat rotation = Quat.sRotation(inAngularVelocity / angular_velocity_len, angular_velocity_len * inDeltaTime);

		// Calculate where the new character position will be
		RVec3 new_position = inCenterOfMass + rotation * (Vec3)(mPosition - inCenterOfMass);

		// Calculate the velocity
		return inLinearVelocity + (Vec3)(new_position - mPosition) / inDeltaTime;
	}

	// Handle contact with physics object that we're colliding against
	private bool HandleContact(Vec3Arg inVelocity, Constraint ioConstraint, float inDeltaTime)
	{
		ref CharacterContact contact = ref ioConstraint.mContact;

		// Validate the contact point
		if (!ValidateContact(contact))
			return false;

		// We collided
		contact.mHadCollision = true;

		// Send contact added event
		CharacterContactSettings settings = new CharacterContactSettings();
		ContactAdded(contact, ref settings);
		contact.mCanPushCharacter = settings.mCanPushCharacter;

		// We don't have any further interaction with sensors beyond an OnContactAdded notification
		if (contact.mIsSensorB)
			return false;

		// If body B cannot receive an impulse, we're done
		if (!settings.mCanReceiveImpulses || contact.mMotionTypeB != EMotionType.Dynamic)
			return true;

		// Lock the body we're colliding with
		using var @lock = new BodyLockWrite(mSystem.GetBodyLockInterface(), contact.mBodyB);
		if (!@lock.SucceededAndIsInBroadPhase())
			return false; // Body has been removed, we should not collide with it anymore
		Body body = @lock.GetBody();

		// Calculate the velocity that we want to apply at B so that it will start moving at the character's speed at the contact point
		const float cDamping = 0.9f;
		const float cPenetrationResolution = 0.4f;
		Vec3 relative_velocity = inVelocity - contact.mLinearVelocity;
		float projected_velocity = relative_velocity.Dot(contact.mContactNormal);
		float delta_velocity = -projected_velocity * cDamping - (0.0f < contact.mDistance ? 0.0f : contact.mDistance) * cPenetrationResolution / inDeltaTime;

		// Don't apply impulses if we're separating
		if (delta_velocity < 0.0f)
			return true;

		// Determine mass properties of the body we're colliding with
		MotionProperties motion_properties = body.GetMotionProperties();
		RVec3 center_of_mass = body.GetCenterOfMassPosition();
		Mat44 inverse_inertia = body.GetInverseInertia();
		float inverse_mass = motion_properties.GetInverseMass();

		// Calculate the inverse of the mass of body B as seen at the contact point in the direction of the contact normal
		Vec3 jacobian = ((Vec3)(contact.mPosition - center_of_mass)).Cross(contact.mContactNormal);
		float inv_effective_mass = inverse_inertia.Multiply3x3(jacobian).Dot(jacobian) + inverse_mass;

		// Impulse P = M dv
		float impulse = delta_velocity / inv_effective_mass;

		// Clamp the impulse according to the character strength, character strength is a force in newtons, P = F dt
		float max_impulse = mMaxStrength * inDeltaTime;
		impulse = (max_impulse < impulse ? max_impulse : impulse);

		// Calculate the world space impulse to apply
		Vec3 world_impulse = -impulse * contact.mContactNormal;

		// Cancel impulse in down direction (we apply gravity later)
		float impulse_dot_up = world_impulse.Dot(mUp);
		if (impulse_dot_up < 0.0f)
			world_impulse -= impulse_dot_up * mUp;

		// Now apply the impulse (body is already locked so we use the no-lock interface)
		mSystem.GetBodyInterfaceNoLock().AddImpulse(contact.mBodyB, world_impulse, contact.mPosition);
		return true;
	}

	private static bool sCorrectFractionForCharacterPadding<T>(Shape inShape, Mat44Arg inStart, Vec3Arg inDisplacement, Vec3Arg inScale, ref T inPolygon, ref float ioFraction) where T : ISupport, allows ref struct
	{
		if (inShape.GetType() == EShapeType.Convex)
		{
			// Get the support function for the shape we're casting
			ConvexShape convex_shape = JPH.sStaticCast<ConvexShape>(inShape);
			ConvexShape.SupportBuffer buffer = ConvexShape.SupportBuffer.sFromThreadPool();
			try
			{
				ConvexShape.Support support = convex_shape.GetSupportFunction(ConvexShape.ESupportMode.IncludeConvexRadius, ref buffer, inScale);

				// Cast the shape against the polygon
				System.Runtime.CompilerServices.Unsafe.SkipInit(out GJKClosestPoint gjk); gjk.Init(); // Port: the source leaves the simplex arrays uninitialised
				return gjk.CastShape(inStart, inDisplacement, cDefaultCollisionTolerance, ref support, ref inPolygon, ref ioFraction);
			}
			finally
			{
				buffer.Release(); // Port: end of scope of the C++ buffer
			}
		}
		else if (inShape.GetSubType() == EShapeSubType.RotatedTranslated)
		{
			RotatedTranslatedShape rt_shape = JPH.sStaticCast<RotatedTranslatedShape>(inShape);
			return sCorrectFractionForCharacterPadding(rt_shape.GetInnerShape(), inStart * Mat44.sRotation(rt_shape.GetRotation()), inDisplacement, rt_shape.TransformScale(inScale), ref inPolygon, ref ioFraction);
		}
		else if (inShape.GetSubType() == EShapeSubType.Scaled)
		{
			ScaledShape scaled_shape = JPH.sStaticCast<ScaledShape>(inShape);
			return sCorrectFractionForCharacterPadding(scaled_shape.GetInnerShape(), inStart, inDisplacement, inScale * scaled_shape.GetScale(), ref inPolygon, ref ioFraction);
		}
		else if (inShape.GetType() == EShapeType.Compound)
		{
			CompoundShape compound = JPH.sStaticCast<CompoundShape>(inShape);
			bool return_value = false;
			foreach (CompoundShape.SubShape sub_shape in compound.GetSubShapes())
				return_value |= sCorrectFractionForCharacterPadding(sub_shape.mShape, inStart * sub_shape.GetLocalTransformNoScale(inScale), inDisplacement, sub_shape.TransformScale(inScale), ref inPolygon, ref ioFraction);
			return return_value;
		}
		else
		{
			JPH.Assert(false, "Not supported yet!");
			return false;
		}
	}

	// Does a swept test of the shape from inPosition with displacement inDisplacement, returns true if there was a collision.
	// This sweeps to see if there is enough space for the character to move. Character padding is only applied in the movement direction of the character.
	// Ignores collisions when they already exist at the start of the movement.
	private bool ValidateMovement(RVec3Arg inPosition, Vec3Arg inDisplacement, out CharacterContact outContact, List<CharacterContactKey> inIgnoredContacts, BroadPhaseLayerFilter inBroadPhaseLayerFilter, ObjectLayerFilter inObjectLayerFilter, BodyFilter inBodyFilter, ShapeFilter inShapeFilter)
	{
		outContact = default;

		// Too small distance -> skip checking
		float displacement_len_sq = inDisplacement.LengthSq();
		if (displacement_len_sq < 1.0e-8f)
			return false;

		// Calculate start transform
		RMat44 start = GetCenterOfMassTransform(inPosition, mRotation, mShape);

		// Settings for the cast
		ShapeCastSettings settings = new ShapeCastSettings();
		settings.mBackFaceModeTriangles = mBackFaceMode;
		settings.mBackFaceModeConvex = EBackFaceMode.IgnoreBackFaces;
		settings.mActiveEdgeMode = EActiveEdgeMode.CollideOnlyWithActive;
		settings.mUseShrunkenShapeAndConvexRadius = true;
		settings.mReturnDeepestPoint = false;

		// Calculate how much extra fraction we need to add to the cast to account for the character padding
		float character_padding_fraction = mCharacterPadding / Sqrt(displacement_len_sq);

		// Body filter
		IgnoreSingleBodyFilterChained body_filter = RentBodyFilter(inBodyFilter);

		// Cast shape
		CharacterContact contact = new CharacterContact();
		contact.mFraction = 1.0f + character_padding_fraction;
		RVec3 base_offset = start.GetTranslation();
		ContactCastCollector collector = RentCastCollector(inDisplacement, inIgnoredContacts, base_offset, ref contact, true);
		collector.ResetEarlyOutFraction(contact.mFraction);
		RShapeCast shape_cast = new RShapeCast(mShape, Vec3.sOne(), start, inDisplacement);
		mSystem.GetNarrowPhaseQuery().CastShape(shape_cast, settings, base_offset, collector, inBroadPhaseLayerFilter, inObjectLayerFilter, body_filter, inShapeFilter);

		// Also collide with other characters
		if (mCharacterVsCharacterCollision != null)
		{
			collector.SetContext(new TransformedShape()); // We're no longer colliding with a transformed shape, reset
			mCharacterVsCharacterCollision.CastCharacter(this, start, inDisplacement, settings, base_offset, collector);
		}

		contact = collector.mContact;
		ReturnCastScratch(body_filter, collector);

		if (contact.mBodyB.IsInvalid() && contact.mCharacterIDB.IsInvalid())
			return false;

		// Store contact
		outContact = contact;

		TransformedShape ts = new TransformedShape();
		float character_padding = mCharacterPadding;
		if (outContact.mCharacterB != null)
		{
			// Create a transformed shape for the character
			RMat44 com = outContact.mCharacterB.GetCenterOfMassTransform();
			ts = new TransformedShape(com.GetTranslation(), com.GetQuaternion(), outContact.mCharacterB.GetShape(), new BodyID(), new SubShapeIDCreator());

			// We need to take the other character's padding into account as well
			character_padding += outContact.mCharacterB.mCharacterPadding;
		}
		else
		{
			// Create a transformed shape for the body
			ts = mSystem.GetBodyInterface().GetTransformedShape(outContact.mBodyB);
		}

		bool corrected = false;
		if (ts.mShape != null) // If body B has been removed between CastShape and GetTransformedShape, TransformedShape will be empty
		{
			// Fetch the face we're colliding with
			StaticArray<Vec3, Storage_32<Vec3>> face = new StaticArray<Vec3, Storage_32<Vec3>>();
			ts.GetSupportingFace(outContact.mSubShapeIDB, -outContact.mContactNormal, base_offset, ref face);

			if (face.Count >= 2)
			{
				// Inflate the colliding face by the character padding
				PolygonConvexSupport<StaticArray<Vec3, Storage_32<Vec3>>> polygon = new PolygonConvexSupport<StaticArray<Vec3, Storage_32<Vec3>>>(face);
				AddConvexRadius<PolygonConvexSupport<StaticArray<Vec3, Storage_32<Vec3>>>> add_cvx = new AddConvexRadius<PolygonConvexSupport<StaticArray<Vec3, Storage_32<Vec3>>>>(polygon, character_padding);

				// Correct fraction to hit this inflated face instead of the inner shape
				corrected = sCorrectFractionForCharacterPadding(mShape, start.GetRotation(), inDisplacement, Vec3.sOne(), ref add_cvx, ref outContact.mFraction);
			}
		}
		if (!corrected)
		{
			// When there's only a single contact point or when we were unable to correct the fraction,
			// we can just move the fraction back so that the character and its padding don't hit the contact point anymore
			outContact.mFraction = (0.0f < outContact.mFraction - character_padding_fraction ? outContact.mFraction - character_padding_fraction : 0.0f);
		}

		// Ensure that we never return a fraction that's bigger than 1 (which could happen due to float precision issues).
		outContact.mFraction = (1.0f < outContact.mFraction ? 1.0f : outContact.mFraction);

		return true;
	}

	// Does a swept test of the shape from inPosition with displacement inDisplacement, returns true if there was a collision.
	// This does a full sweep of character including character padding.
	// Includes collisions when they already exist at the start of the movement.
	private bool GetFirstContactForSweep(RVec3Arg inPosition, Vec3Arg inDisplacement, out CharacterContact outContact, List<CharacterContactKey> inIgnoredContacts, BroadPhaseLayerFilter inBroadPhaseLayerFilter, ObjectLayerFilter inObjectLayerFilter, BodyFilter inBodyFilter, ShapeFilter inShapeFilter)
	{
		outContact = default;

		// Calculate start transform
		RMat44 start = GetCenterOfMassTransform(inPosition, mRotation, mShape);

		// Settings for the cast
		ShapeCastSettings settings = new ShapeCastSettings();
		settings.mExtraConvexRadius = mCharacterPadding;
		settings.mBackFaceModeTriangles = mBackFaceMode;
		settings.mBackFaceModeConvex = EBackFaceMode.IgnoreBackFaces;
		settings.mActiveEdgeMode = EActiveEdgeMode.CollideOnlyWithActive;
		settings.mUseShrunkenShapeAndConvexRadius = true;
		settings.mReturnDeepestPoint = false;

		// Body filter
		IgnoreSingleBodyFilterChained body_filter = RentBodyFilter(inBodyFilter);

		// Cast shape
		CharacterContact contact = new CharacterContact();
		contact.mFraction = 1.0f + FLT_MIN;
		RVec3 base_offset = start.GetTranslation();
		ContactCastCollector collector = RentCastCollector(inDisplacement, inIgnoredContacts, base_offset, ref contact, false);
		RShapeCast shape_cast = new RShapeCast(mShape, Vec3.sOne(), start, inDisplacement);
		mSystem.GetNarrowPhaseQuery().CastShape(shape_cast, settings, base_offset, collector, inBroadPhaseLayerFilter, inObjectLayerFilter, body_filter, inShapeFilter);

		// Also collide with other characters
		if (mCharacterVsCharacterCollision != null)
		{
			collector.SetContext(new TransformedShape()); // We're no longer colliding with a transformed shape, reset
			mCharacterVsCharacterCollision.CastCharacter(this, start, inDisplacement, settings, base_offset, collector);
		}

		contact = collector.mContact;
		ReturnCastScratch(body_filter, collector);

		if (contact.mBodyB.IsInvalid() && contact.mCharacterIDB.IsInvalid())
			return false;

		// Store contact
		outContact = contact;
		return true;
	}

	// Store contacts so that we have proper ground information
	private void StoreActiveContacts(List<CharacterContact> inContacts, TempAllocator inAllocator)
	{
		StartTrackingContactChanges();

		mActiveContacts.Assign(inContacts);

		UpdateSupportingContact(true, inAllocator);

		FinishTrackingContactChanges();
	}

	// This function will determine which contacts are touching the character and will calculate the one that is supporting us
	private void UpdateSupportingContact(bool inSkipContactVelocityCheck, TempAllocator inAllocator)
	{
		// Flag contacts as having a collision if they're close enough but ignore contacts we're moving away from.
		// Note that if we did MoveShape before we want to preserve any contacts that it marked as colliding
		foreach (ref CharacterContact c in CollectionsMarshal.AsSpan(mActiveContacts))
			if (!c.mWasDiscarded
				&& !c.mHadCollision
				&& c.mDistance < mCollisionTolerance
				&& (inSkipContactVelocityCheck || c.mSurfaceNormal.Dot(mLinearVelocity - c.mLinearVelocity) <= 1.0e-4f))
			{
				if (ValidateContact(c))
				{
					CharacterContactSettings dummy = new CharacterContactSettings();
					ContactAdded(c, ref dummy);
					c.mHadCollision = true;
				}
				else
					c.mWasDiscarded = true;
			}

		// Calculate transform that takes us to character local space
		RMat44 inv_transform = RMat44.sInverseRotationTranslation(mRotation, mPosition);

		// Determine if we're supported or not
		int num_supported = 0;
		int num_sliding = 0;
		int num_avg_normal = 0;
		Vec3 avg_normal = Vec3.sZero();
		Vec3 avg_velocity = Vec3.sZero();
		int supporting_contact = -1;
		float max_cos_angle = -FLT_MAX;
		int deepest_contact = -1;
		float smallest_distance = FLT_MAX;
		for (int c_index = 0; c_index < mActiveContacts.Count; c_index++)
		{
			CharacterContact c = mActiveContacts[c_index];
			if (c.mHadCollision && !c.mWasDiscarded)
			{
				// Calculate the angle between the plane normal and the up direction
				float cos_angle = c.mSurfaceNormal.Dot(mUp);

				// Find the deepest contact
				if (c.mDistance < smallest_distance)
				{
					deepest_contact = c_index;
					smallest_distance = c.mDistance;
				}

				// If this contact is in front of our plane, we cannot be supported by it
				if (mSupportingVolume.SignedDistance((Vec3)(inv_transform * c.mPosition)) > 0.0f)
					continue;

				// Find the contact with the normal that is pointing most upwards and store it
				if (max_cos_angle < cos_angle)
				{
					supporting_contact = c_index;
					max_cos_angle = cos_angle;
				}

				// Check if this is a sliding or supported contact
				bool is_supported = mCosMaxSlopeAngle > cNoMaxSlopeAngle || cos_angle >= mCosMaxSlopeAngle;
				if (is_supported)
					num_supported++;
				else
					num_sliding++;

				// If the angle between the two is less than 85 degrees we also use it to calculate the average normal
				if (cos_angle >= 0.08f)
				{
					avg_normal += c.mSurfaceNormal;
					num_avg_normal++;

					// For static or dynamic objects or for contacts that don't support us just take the contact velocity
					if (c.mMotionTypeB != EMotionType.Kinematic || !is_supported)
						avg_velocity += c.mLinearVelocity;
					else
					{
						// For keyframed objects that support us calculate the velocity at our position rather than at the contact position so that we properly follow the object
						using var @lock = new BodyLockRead(mSystem.GetBodyLockInterface(), c.mBodyB);
						if (@lock.SucceededAndIsInBroadPhase())
						{
							Body body = @lock.GetBody();

							// Get adjusted body velocity
							Vec3 linear_velocity, angular_velocity;
							GetAdjustedBodyVelocity(body, out linear_velocity, out angular_velocity);

							// Calculate the ground velocity
							avg_velocity += CalculateCharacterGroundVelocity(body.GetCenterOfMassPosition(), linear_velocity, angular_velocity, mLastDeltaTime);
						}
						else
						{
							// Fall back to contact velocity
							avg_velocity += c.mLinearVelocity;
						}
					}
				}
			}
		}

		// Take either the most supporting contact or the deepest contact
		int best_contact = supporting_contact != -1? supporting_contact : deepest_contact;

		// Calculate average normal and velocity
		if (num_avg_normal >= 1)
		{
			mGroundNormal = avg_normal.Normalized();
			mGroundVelocity = avg_velocity / (float)num_avg_normal;
		}
		else if (best_contact != -1)
		{
			mGroundNormal = mActiveContacts[best_contact].mSurfaceNormal;
			mGroundVelocity = mActiveContacts[best_contact].mLinearVelocity;
		}
		else
		{
			mGroundNormal = Vec3.sZero();
			mGroundVelocity = Vec3.sZero();
		}

		// Copy contact properties
		if (best_contact != -1)
		{
			mGroundBodyID = mActiveContacts[best_contact].mBodyB;
			mGroundBodySubShapeID = mActiveContacts[best_contact].mSubShapeIDB;
			mGroundPosition = mActiveContacts[best_contact].mPosition;
			mGroundMaterial = mActiveContacts[best_contact].mMaterial;
			mGroundUserData = mActiveContacts[best_contact].mUserData;
		}
		else
		{
			mGroundBodyID = new BodyID();
			mGroundBodySubShapeID = new SubShapeID();
			mGroundPosition = RVec3.sZero();
			mGroundMaterial = PhysicsMaterial.sDefault;
			mGroundUserData = 0;
		}

		// Determine ground state
		if (num_supported > 0)
		{
			// We made contact with something that supports us
			mGroundState = EGroundState.OnGround;
		}
		else if (num_sliding > 0)
		{
			if ((mLinearVelocity - mActiveContacts[deepest_contact].mLinearVelocity).Dot(mUp) > 1.0e-4f)
			{
				// We cannot be on ground if we're moving upwards relative to the ground
				mGroundState = EGroundState.OnSteepGround;
			}
			else
			{
				// If we're sliding down, we may actually be standing on multiple sliding contacts in such a way that we can't slide off, in this case we're also supported

				// Convert the contacts into constraints
				List<CharacterContact> contacts = new List<CharacterContact>(mActiveContacts);
				List<Constraint> constraints = new List<Constraint>();
				constraints.EnsureCapacity(contacts.Count * 2);
				DetermineConstraints(contacts, mLastDeltaTime, constraints);

				// Solve the displacement using these constraints, this is used to check if we didn't move at all because we are supported
				Vec3 displacement;
				float time_simulated;
				List<CharacterContactKey> ignored_contacts = new List<CharacterContactKey>();
				ignored_contacts.EnsureCapacity(contacts.Count);
				SolveConstraints(-mUp, 1.0f, 1.0f, constraints, ignored_contacts, out time_simulated, out displacement, inAllocator);

				// If we're blocked then we're supported, otherwise we're sliding
				float min_required_displacement_sq = Square(0.6f * mLastDeltaTime);
				if (time_simulated < 0.001f || displacement.LengthSq() < min_required_displacement_sq)
					mGroundState = EGroundState.OnGround;
				else
					mGroundState = EGroundState.OnSteepGround;
			}
		}
		else
		{
			// Not supported by anything
			mGroundState = best_contact != -1? EGroundState.NotSupported : EGroundState.InAir;
		}
	}

	/// <summary>
	/// This function can be called after moving the character to a new colliding position
	/// </summary>
	private void MoveToContact(RVec3Arg inPosition, in CharacterContact inContact, BroadPhaseLayerFilter inBroadPhaseLayerFilter, ObjectLayerFilter inObjectLayerFilter, BodyFilter inBodyFilter, ShapeFilter inShapeFilter, TempAllocator inAllocator)
	{
		// Set the new position
		SetPosition(inPosition);

		// Trigger contact added callback
		CharacterContactSettings dummy = new CharacterContactSettings();
		ContactAdded(inContact, ref dummy);

		// Determine the contacts
		List<CharacterContact> contacts = RentContacts((int)mMaxNumHits + 1); // +1 because we can add one extra below
		GetContactsAtPosition(mPosition, mLinearVelocity.NormalizedOr(Vec3.sZero()), mShape, contacts, inBroadPhaseLayerFilter, inObjectLayerFilter, inBodyFilter, inShapeFilter);

		// Ensure that we mark inContact as colliding
		bool found_contact = false;
		foreach (ref CharacterContact c in CollectionsMarshal.AsSpan(contacts))
			if (c.IsSameBody(inContact)
				&& c.mSubShapeIDB == inContact.mSubShapeIDB)
			{
				c.mHadCollision = true;
				found_contact = true;
			}
		if (!found_contact)
		{
			contacts.Add(inContact);

			ref CharacterContact copy = ref CollectionsMarshal.AsSpan(contacts)[^1];
			copy.mHadCollision = true;
		}

		StoreActiveContacts(contacts, inAllocator);
		contacts.Clear();
		mScratchContacts = contacts;
		JPH.Assert(mGroundState != EGroundState.InAir);

		// Ensure that the rigid body ends up at the new position
		UpdateInnerBodyTransform();
	}

	// This function returns the actual center of mass of the shape, not corrected for the character padding
	private RMat44 GetCenterOfMassTransform(RVec3Arg inPosition, QuatArg inRotation, Shape inShape)
	{
		return RMat44.sRotationTranslation(inRotation, inPosition).PreTranslated(mShapeOffset + inShape.GetCenterOfMass()).PostTranslated(mCharacterPadding * mUp);
	}

	// This function returns the position of the inner rigid body
	private RVec3 GetInnerBodyPosition()
	{
		return mPosition + (mRotation * mShapeOffset + mCharacterPadding * mUp);
	}

	// Move the inner rigid body to the current position
	private void UpdateInnerBodyTransform()
	{
		if (!mInnerBodyID.IsInvalid())
			mSystem.GetBodyInterface().SetPositionAndRotation(mInnerBodyID, GetInnerBodyPosition(), mRotation, EActivation.DontActivate);
	}

	// ID
	private CharacterID mID = new CharacterID();

	// Our main listener for contacts
	private CharacterContactListener mListener = null;

	// Interface to detect collision between characters
	private CharacterVsCharacterCollision mCharacterVsCharacterCollision = null;

	// Movement settings
	private EBackFaceMode mBackFaceMode;											// When colliding with back faces, the character will not be able to move through back facing triangles. Use this if you have triangles that need to collide on both sides.
	private float mPredictiveContactDistance;								// How far to scan outside of the shape for predictive contacts. A value of 0 will most likely cause the character to get stuck as it cannot properly calculate a sliding direction anymore. A value that's too high will cause ghost collisions.
	private uint mMaxCollisionIterations;								// Max amount of collision loops
	private uint mMaxConstraintIterations;								// How often to try stepping in the constraint solving
	private float mMinTimeRemaining;										// Early out condition: If this much time is left to simulate we are done
	private float mCollisionTolerance;									// How far we're willing to penetrate geometry
	private float mCharacterPadding;										// How far we try to stay away from the geometry, this ensures that the sweep will hit as little as possible lowering the collision cost and reducing the risk of getting stuck
	private uint mMaxNumHits;											// Max num hits to collect in order to avoid excess of contact points collection
	private float mHitReductionCosMaxAngle;								// Cos(angle) where angle is the maximum angle between two hits contact normals that are allowed to be merged during hit reduction. Default is around 2.5 degrees. Set to -1 to turn off.
	private float mPenetrationRecoverySpeed;								// This value governs how fast a penetration will be resolved, 0 = nothing is resolved, 1 = everything in one update
	private bool mEnhancedInternalEdgeRemoval;							// Set to indicate that extra effort should be made to try to remove ghost contacts (collisions with internal edges of a mesh). This is more expensive but makes bodies move smoother over a mesh with convex edges.

	// Character mass (kg)
	private float mMass;

	// Maximum force with which the character can push other bodies (N)
	private float mMaxStrength;

	// An extra offset applied to the shape in local space. This allows applying an extra offset to the shape in local space.
	private Vec3 mShapeOffset = Vec3.sZero();

	// Current position (of the base, not the center of mass)
	private RVec3 mPosition = RVec3.sZero();

	// Current rotation (of the base, not of the center of mass)
	private Quat mRotation = Quat.sIdentity();

	// Current linear velocity
	private Vec3 mLinearVelocity = Vec3.sZero();

	// List of contacts that were active in the last frame
	private List<CharacterContact> mActiveContacts = new List<CharacterContact>();

	// Remembers how often we called StartTrackingContactChanges
	private int mTrackingContactChanges = 0;

	// View from a contact listener perspective on which contacts have been added/removed
	private struct ListenerContactValue
	{
		public ListenerContactValue() { }

		public ListenerContactValue(in CharacterContactSettings inSettings) { mSettings = inSettings; }

		public CharacterContactSettings mSettings = new CharacterContactSettings();
		public int mCount = 0;
	}

	// using ListenerContacts = UnorderedMap<CharacterContactKey, ListenerContactValue>;
	private UnorderedMap<CharacterContactKey, ListenerContactValue> mListenerContacts = new UnorderedMap<CharacterContactKey, ListenerContactValue>();

	// Remembers the delta time of the last update
	private float mLastDeltaTime = 1.0f / 60.0f;

	// Remember if we exceeded the maximum number of hits and had to remove similar contacts
	private bool mMaxHitsExceeded = false;

	// User data, can be used for anything by the application
	private uint64 mUserData = 0;

	// The inner rigid body that proxies the character in the world
	private BodyID mInnerBodyID = new BodyID();
}
