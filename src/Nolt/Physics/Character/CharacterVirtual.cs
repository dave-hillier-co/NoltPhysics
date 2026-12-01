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

	public CharacterVirtualSettings(CharacterVirtualSettings rhs) : base(rhs)
	{
		ID = rhs.ID;
		Mass = rhs.Mass;
		MaxStrength = rhs.MaxStrength;
		ShapeOffset = rhs.ShapeOffset;
		BackFaceMode = rhs.BackFaceMode;
		PredictiveContactDistance = rhs.PredictiveContactDistance;
		MaxCollisionIterations = rhs.MaxCollisionIterations;
		MaxConstraintIterations = rhs.MaxConstraintIterations;
		MinTimeRemaining = rhs.MinTimeRemaining;
		CollisionTolerance = rhs.CollisionTolerance;
		CharacterPadding = rhs.CharacterPadding;
		MaxNumHits = rhs.MaxNumHits;
		HitReductionCosMaxAngle = rhs.HitReductionCosMaxAngle;
		PenetrationRecoverySpeed = rhs.PenetrationRecoverySpeed;
		InnerBodyShape = rhs.InnerBodyShape;
		InnerBodyIDOverride = rhs.InnerBodyIDOverride;
		InnerBodyLayer = rhs.InnerBodyLayer;
	}

	/// <summary>
	/// ID to give to this character. This is used for deterministically sorting and as an identifier to represent the character in the contact removal callback.
	/// </summary>
	public CharacterID ID = CharacterID.NextCharacterID();

	/// <summary>
	/// Character mass (kg). Used to push down objects with gravity when the character is standing on top.
	/// </summary>
	public float Mass = 70.0f;

	/// <summary>
	/// Maximum force with which the character can push other bodies (N).
	/// </summary>
	public float MaxStrength = 100.0f;

	/// <summary>
	/// An extra offset applied to the shape in local space. This allows applying an extra offset to the shape in local space.
	/// </summary>
	public Vec3 ShapeOffset = Vec3.Zero();

	/// <summary>
	/// @name Movement settings
	/// When colliding with back faces, the character will not be able to move through back facing triangles. Use this if you have triangles that need to collide on both sides.
	/// </summary>
	public BackFaceMode BackFaceMode = BackFaceMode.CollideWithBackFaces;
	/// <summary>How far to scan outside of the shape for predictive contacts. A value of 0 will most likely cause the character to get stuck as it cannot properly calculate a sliding direction anymore. A value that's too high will cause ghost collisions.</summary>
	public float PredictiveContactDistance = 0.1f;
	/// <summary>Max amount of collision loops</summary>
	public uint MaxCollisionIterations = 5;
	/// <summary>How often to try stepping in the constraint solving</summary>
	public uint MaxConstraintIterations = 15;
	/// <summary>Early out condition: If this much time is left to simulate we are done</summary>
	public float MinTimeRemaining = 1.0e-4f;
	/// <summary>How far we're willing to penetrate geometry</summary>
	public float CollisionTolerance = 1.0e-3f;
	/// <summary>How far we try to stay away from the geometry, this ensures that the sweep will hit as little as possible lowering the collision cost and reducing the risk of getting stuck</summary>
	public float CharacterPadding = 0.02f;
	/// <summary>Max num hits to collect in order to avoid excess of contact points collection</summary>
	public uint MaxNumHits = 256;
	/// <summary>Cos(angle) where angle is the maximum angle between two hits contact normals that are allowed to be merged during hit reduction. Default is around 2.5 degrees. Set to -1 to turn off.</summary>
	public float HitReductionCosMaxAngle = 0.999f;
	/// <summary>This value governs how fast a penetration will be resolved, 0 = nothing is resolved, 1 = everything in one update</summary>
	public float PenetrationRecoverySpeed = 1.0f;

	/// <summary>
	/// This character can optionally have an inner rigid body. This rigid body can be used to give the character presence in the world. When set it means that:
	/// - Regular collision checks (e.g. NarrowPhaseQuery.CastRay) will collide with the rigid body (they cannot collide with CharacterVirtual since it is not added to the broad phase)
	/// - Regular contact callbacks will be called through the ContactListener (next to the ones that will be passed to the CharacterContactListener)
	/// - Fast moving objects of motion quality LinearCast will not be able to pass through the CharacterVirtual in 1 time step
	/// </summary>
	public Shape InnerBodyShape;

	/// <summary>
	/// For a deterministic simulation, it is important to have a deterministic body ID. When set and when InnerBodyShape is specified,
	/// the inner body will be created with this specified ID instead of a generated ID.
	/// </summary>
	public BodyID InnerBodyIDOverride = new();

	/// <summary>
	/// Layer that the inner rigid body will be added to
	/// </summary>
	public ObjectLayer InnerBodyLayer = 0;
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
	public bool CanPushCharacter = true;

	/// <summary>
	/// True when the virtual character can apply impulses (push) the body.
	/// Note that this only works against rigid bodies. Other CharacterVirtual objects can only be moved in their own update,
	/// so you must ensure that in their OnCharacterContactAdded CanPushCharacter is true.
	/// </summary>
	public bool CanReceiveImpulses = true;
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
		BodyB = new BodyID();
		CharacterIDB = new CharacterID();
		SubShapeIDB = new SubShapeID();
	}

	public CharacterContactKey(in CharacterContactKey contact)
	{
		BodyB = contact.BodyB;
		CharacterIDB = contact.CharacterIDB;
		SubShapeIDB = contact.SubShapeIDB;
	}

	public CharacterContactKey(in BodyID bodyB, in SubShapeID subShapeID)
	{
		BodyB = bodyB;
		CharacterIDB = new CharacterID();
		SubShapeIDB = subShapeID;
	}

	public CharacterContactKey(in CharacterID characterIDB, in SubShapeID subShapeID)
	{
		BodyB = new BodyID();
		CharacterIDB = characterIDB;
		SubShapeIDB = subShapeID;
	}

	// CharacterContactKey &operator = (const CharacterContactKey &inContact) = default;

	/// <summary>
	/// Checks if two contacts refer to the same body (or virtual character)
	/// </summary>
	public readonly bool IsSameBody(in CharacterContactKey other) => BodyB == other.BodyB && CharacterIDB == other.CharacterIDB;

	/// <summary>
	/// Equality operator
	/// </summary>
	public static bool operator ==(in CharacterContactKey lhs, in CharacterContactKey rhs) => lhs.BodyB == rhs.BodyB && lhs.CharacterIDB == rhs.CharacterIDB && lhs.SubShapeIDB == rhs.SubShapeIDB;

	public static bool operator !=(in CharacterContactKey lhs, in CharacterContactKey rhs) => !(lhs == rhs);

	public override readonly bool Equals(object obj) => obj is CharacterContactKey inRHS && this == inRHS;

	// Port: so that the hash table's default KeyEqual (std::equal_to) compares without boxing
	public readonly bool Equals(CharacterContactKey rhs) => this == rhs;

	public override readonly int GetHashCode() => (int)GetHash();

	/// <summary>
	/// Hash of this structure
	/// </summary>
	public readonly ulong GetHash() =>
		// static_assert(sizeof(BodyID) + sizeof(CharacterID) + sizeof(SubShapeID) == sizeof(CharacterContactKey), "No padding expected");
		HashBytes(in this);

	// Saving / restoring state for replay
	public readonly void SaveState(StateRecorder stream)
	{
		stream.Write(BodyB);
		stream.Write(CharacterIDB);
		stream.Write(SubShapeIDB);
	}

	public void RestoreState(StateRecorder stream)
	{
		stream.Read(ref BodyB);
		stream.Read(ref CharacterIDB);
		stream.Read(ref SubShapeIDB);
	}

	/// <summary>ID of body we're colliding with (if not invalid)</summary>
	public BodyID BodyB = new();
	/// <summary>Character we're colliding with (if not invalid)</summary>
	public CharacterID CharacterIDB = new();
	/// <summary>Sub shape ID of body or character we're colliding with</summary>
	public SubShapeID SubShapeIDB;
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
	public readonly bool IsSameBody(in CharacterContactKey other) => BodyB == other.BodyB && CharacterIDB == other.CharacterIDB;

	/// <summary>
	/// Equality operator
	/// </summary>
	public static bool operator ==(in CharacterContact lhs, in CharacterContact rhs) => lhs.BodyB == rhs.BodyB && lhs.CharacterIDB == rhs.CharacterIDB && lhs.SubShapeIDB == rhs.SubShapeIDB;

	public static bool operator !=(in CharacterContact lhs, in CharacterContact rhs) => !(lhs == rhs);

	public override readonly bool Equals(object obj) => obj is CharacterContact inRHS && this == inRHS;

	public override readonly int GetHashCode() => (int)GetHash();

	/// <summary>
	/// Hash of this structure
	/// </summary>
	public readonly ulong GetHash()
	{
		// static_assert(sizeof(BodyID) + sizeof(CharacterID) + sizeof(SubShapeID) == sizeof(CharacterContactKey), "No padding expected");
		CharacterContactKey key = this;
		return HashBytes(in key);
	}

	/// <summary>ID of body we're colliding with (if not invalid)</summary>
	public BodyID BodyB = new();
	/// <summary>Character we're colliding with (if not invalid)</summary>
	public CharacterID CharacterIDB = new();
	/// <summary>Sub shape ID of body or character we're colliding with</summary>
	public SubShapeID SubShapeIDB;

	public static implicit operator CharacterContactKey(in CharacterContact value)
	{
		CharacterContactKey outKey = new();
		outKey.BodyB = value.BodyB;
		outKey.CharacterIDB = value.CharacterIDB;
		outKey.SubShapeIDB = value.SubShapeIDB;
		return outKey;
	}

	// Members of CharacterContact

	public CharacterContact()
	{
		BodyB = new BodyID();
		CharacterIDB = new CharacterID();
		SubShapeIDB = new SubShapeID();
	}

	// Saving / restoring state for replay
	public readonly void SaveState(StateRecorder stream)
	{
		// CharacterContactKey::SaveState(inStream);
		stream.Write(BodyB);
		stream.Write(CharacterIDB);
		stream.Write(SubShapeIDB);

		stream.Write(Position);
		stream.Write(LinearVelocity);
		stream.Write(ContactNormal);
		stream.Write(SurfaceNormal);
		stream.Write(Distance);
		stream.Write(Fraction);
		stream.Write(MotionTypeB);
		stream.Write(IsSensorB);
		stream.Write(HadCollision);
		stream.Write(WasDiscarded);
		stream.Write(CanPushCharacter);
		// Cannot store pointers to character B, user data and material
	}

	public void RestoreState(StateRecorder stream)
	{
		// CharacterContactKey::RestoreState(inStream);
		stream.Read(ref BodyB);
		stream.Read(ref CharacterIDB);
		stream.Read(ref SubShapeIDB);

		stream.Read(ref Position);
		stream.Read(ref LinearVelocity);
		stream.Read(ref ContactNormal);
		stream.Read(ref SurfaceNormal);
		stream.Read(ref Distance);
		stream.Read(ref Fraction);
		stream.Read(ref MotionTypeB);
		stream.Read(ref IsSensorB);
		stream.Read(ref HadCollision);
		stream.Read(ref WasDiscarded);
		stream.Read(ref CanPushCharacter);
		CharacterB = null; // Cannot restore character B
		UserData = 0; // Cannot restore user data
		Material = PhysicsMaterial.Default; // Cannot restore material
	}

	/// <summary>Position where the character makes contact</summary>
	public RVec3 Position;
	/// <summary>Velocity of the contact point</summary>
	public Vec3 LinearVelocity;
	/// <summary>Contact normal, pointing towards the character</summary>
	public Vec3 ContactNormal;
	/// <summary>Surface normal of the contact. Has been flipped if the contact is back facing (IsBackFacingContact) and is equal to the contact normal if the contact normal is pointing up more.</summary>
	public Vec3 SurfaceNormal;
	/// <summary>Distance to the contact &lt;= 0 means that it is an actual contact, &gt; 0 means predictive</summary>
	public float Distance;
	/// <summary>Fraction along the path where this contact takes place</summary>
	public float Fraction;
	/// <summary>Motion type of B, used to determine the priority of the contact</summary>
	public MotionType MotionTypeB;
	/// <summary>If B is a sensor</summary>
	public bool IsSensorB;
	/// <summary>Character we're colliding with (if not nullptr). Note that this may be a dangling pointer when accessed through ActiveContacts, use CharacterIDB instead.</summary>
	public CharacterVirtual CharacterB = null;
	/// <summary>User data of B</summary>
	public ulong UserData;
	/// <summary>Material of B</summary>
	public PhysicsMaterial Material;
	/// <summary>If the character actually collided with the contact (can be false if a predictive contact never becomes a real one)</summary>
	public bool HadCollision = false;
	/// <summary>If the contact validate callback chose to discard this contact or when the body is a sensor</summary>
	public bool WasDiscarded = false;
	/// <summary>When true, the velocity of the contact point can push the character</summary>
	public bool CanPushCharacter = true;
	/// <summary>If this contact came from a back facing triangle / collision shape</summary>
	public bool IsBackFacingContact = false;
}

/// <summary>
/// This class receives callbacks when a virtual character hits something.
/// Once created, register it on a CharacterVirtual by using the character's SetListener method.
/// </summary>
public class CharacterContactListener
{
	/// <summary>
	/// Callback to adjust the velocity of a body as seen by the character. Can be adjusted to e.g. implement a conveyor belt or an inertial dampener system of a sci-fi space ship.
	/// Note that body2 is locked during the callback so you can read its properties freely.
	/// </summary>
	public virtual void OnAdjustBodyVelocity(CharacterVirtual character, Body body2, ref Vec3 linearVelocity, ref Vec3 angularVelocity) { /* Do nothing, the linear and angular velocity are already filled in */ }

	/// <summary>
	/// Checks if a character can collide with specified body. Return true if the contact is valid.
	/// </summary>
	public virtual bool OnContactValidate(CharacterVirtual character, in CharacterContact contact) => true;

	/// <summary>
	/// Called whenever the character collides with a body for the first time.
	/// </summary>
	/// <param name="character">Character that is being solved</param>
	/// <param name="contact">Contact that we're colliding against</param>
	/// <param name="settings">Settings returned by the contact callback to indicate how the character should behave</param>
	public virtual void OnContactAdded(CharacterVirtual character, in CharacterContact contact, ref CharacterContactSettings settings) { /* Default do nothing */ }

	/// <summary>
	/// Called whenever the character persists colliding with a body.
	/// </summary>
	/// <param name="character">Character that is being solved</param>
	/// <param name="contact">Contact that we're colliding against</param>
	/// <param name="settings">Settings returned by the contact callback to indicate how the character should behave</param>
	public virtual void OnContactPersisted(CharacterVirtual character, in CharacterContact contact, ref CharacterContactSettings settings) { /* Default do nothing */ }

	/// <summary>
	/// Called whenever the character loses contact with a body.
	/// Note that there is no guarantee that the body or its sub shape still exists at this point. The body may have been deleted since the last update.
	/// </summary>
	/// <param name="character">Character that is being solved</param>
	/// <param name="bodyID2">Body ID of body that is being hit</param>
	/// <param name="subShapeID2">Sub shape ID of shape that is being hit</param>
	public virtual void OnContactRemoved(CharacterVirtual character, in BodyID bodyID2, in SubShapeID subShapeID2) { /* Default do nothing */ }

	/// <summary>
	/// Same as OnContactValidate but when colliding with a CharacterVirtual
	/// </summary>
	public virtual bool OnCharacterContactValidate(CharacterVirtual character, in CharacterContact contact) => true;

	/// <summary>
	/// Same as OnContactAdded but when colliding with a CharacterVirtual
	/// </summary>
	public virtual void OnCharacterContactAdded(CharacterVirtual character, in CharacterContact contact, ref CharacterContactSettings settings) { /* Default do nothing */ }

	/// <summary>
	/// Same as OnContactPersisted but when colliding with a CharacterVirtual
	/// </summary>
	public virtual void OnCharacterContactPersisted(CharacterVirtual character, in CharacterContact contact, ref CharacterContactSettings settings) { /* Default do nothing */ }

	/// <summary>
	/// Same as OnContactRemoved but when colliding with a CharacterVirtual
	/// Note that otherCharacterID can be the ID of a character that has been deleted. This happens if the character was in contact with this character during the last update, but has been deleted since.
	/// </summary>
	public virtual void OnCharacterContactRemoved(CharacterVirtual character, in CharacterID otherCharacterID, in SubShapeID subShapeID2) { /* Default do nothing */ }

	/// <summary>
	/// Called whenever a contact is being used by the solver. Allows the listener to override the resulting character velocity (e.g. by preventing sliding along certain surfaces).
	/// </summary>
	/// <param name="character">Character that is being solved</param>
	/// <param name="bodyID2">Body ID of body that is being hit</param>
	/// <param name="subShapeID2">Sub shape ID of shape that is being hit</param>
	/// <param name="contactPosition">World space contact position</param>
	/// <param name="contactNormal">World space contact normal</param>
	/// <param name="contactVelocity">World space velocity of contact point (e.g. for a moving platform)</param>
	/// <param name="contactMaterial">Material of contact point</param>
	/// <param name="characterVelocity">World space velocity of the character prior to hitting this contact</param>
	/// <param name="newCharacterVelocity">Contains the calculated world space velocity of the character after hitting this contact, this velocity slides along the surface of the contact. Can be modified by the listener to provide an alternative velocity.</param>
	public virtual void OnContactSolve(CharacterVirtual character, in BodyID bodyID2, in SubShapeID subShapeID2, RVec3Arg contactPosition, Vec3 contactNormal, Vec3 contactVelocity, PhysicsMaterial contactMaterial, Vec3 characterVelocity, ref Vec3 newCharacterVelocity) { /* Default do nothing */ }

	/// <summary>
	/// Same as OnContactSolve but when colliding with a CharacterVirtual
	/// </summary>
	public virtual void OnCharacterContactSolve(CharacterVirtual character, CharacterVirtual otherCharacter, in SubShapeID subShapeID2, RVec3Arg contactPosition, Vec3 contactNormal, Vec3 contactVelocity, PhysicsMaterial contactMaterial, Vec3 characterVelocity, ref Vec3 newCharacterVelocity) { /* Default do nothing */ }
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
	/// </summary>
	/// <param name="character">The character to collide.</param>
	/// <param name="centerOfMassTransform">Center of mass transform for this character.</param>
	/// <param name="collideShapeSettings">Settings for the collision check.</param>
	/// <param name="baseOffset">All hit results will be returned relative to this offset, can be zero to get results in world position, but when you're testing far from the origin you get better precision by picking a position that's closer e.g. Position since floats are most accurate near the origin</param>
	/// <param name="collector">Collision collector that receives the collision results.</param>
	public abstract void CollideCharacter(CharacterVirtual character, RMat44Arg centerOfMassTransform, in CollideShapeSettings collideShapeSettings, RVec3Arg baseOffset, CollideShapeCollector collector);

	/// <summary>
	/// Cast a character against other CharacterVirtuals.
	/// </summary>
	/// <param name="character">The character to cast.</param>
	/// <param name="centerOfMassTransform">Center of mass transform for this character.</param>
	/// <param name="direction">Direction and length to cast in.</param>
	/// <param name="shapeCastSettings">Settings for the shape cast.</param>
	/// <param name="baseOffset">All hit results will be returned relative to this offset, can be zero to get results in world position, but when you're testing far from the origin you get better precision by picking a position that's closer e.g. Position since floats are most accurate near the origin</param>
	/// <param name="collector">Collision collector that receives the collision results.</param>
	public abstract void CastCharacter(CharacterVirtual character, RMat44Arg centerOfMassTransform, Vec3 direction, in ShapeCastSettings shapeCastSettings, RVec3Arg baseOffset, CastShapeCollector collector);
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
	public void Add(CharacterVirtual character) => Characters.Add(character);

	// Perf: the source passes a ShapeFilter temporary per character pair; one default filter serves every cast (this class is not thread safe)
	private readonly ShapeFilter _defaultShapeFilter = new();

	/// <summary>
	/// Remove a character from the list of characters to check collision against.
	/// </summary>
	public void Remove(CharacterVirtual character)
	{
		// Array<CharacterVirtual *>::iterator i = std::find(mCharacters.begin(), mCharacters.end(), inCharacter);
		int i = Characters.IndexOf(character);
		if (i != -1)
			Characters.RemoveAt(i);
	}

	// See: CharacterVsCharacterCollision
	public override void CollideCharacter(CharacterVirtual character, RMat44Arg centerOfMassTransform, in CollideShapeSettings collideShapeSettings, RVec3Arg baseOffset, CollideShapeCollector collector)
	{
		// Make shape 1 relative to baseOffset
		Mat44 transform1 = centerOfMassTransform.PostTranslated(-baseOffset).ToMat44();

		Shape shape1 = character.GetShape();
		CollideShapeSettings settings = collideShapeSettings;

		// Get bounds for character
		AABox bounds1 = shape1.GetWorldSpaceBounds(transform1, Vec3.One());

		// Iterate over all characters
		foreach (CharacterVirtual c in CollectionsMarshal.AsSpan(Characters)) // Port: a span, the list's enumerator is a call per element
			if (c != character
				&& !collector.ShouldEarlyOut())
			{
				// Make shape 2 relative to baseOffset
				Mat44 transform2 = c.GetCenterOfMassTransform().PostTranslated(-baseOffset).ToMat44();

				// We need to add the padding of character 2 so that we will detect collision with its outer shell
				settings.MaxSeparationDistance = collideShapeSettings.MaxSeparationDistance + c.CharacterPadding;

				// Check if the bounding boxes of the characters overlap
				Shape shape2 = c.GetShape();
				AABox bounds2 = shape2.GetWorldSpaceBounds(transform2, Vec3.One());
				bounds2.ExpandBy(Vec3.Replicate(settings.MaxSeparationDistance));
				if (!bounds1.Overlaps(bounds2))
					continue;

				// Collector needs to know which character we're colliding with
				// The pointer is carried as a GCHandle value, valid for the duration of the collision call
				GCHandle otherCharacterHandle = GCHandle.Alloc(c);
				try
				{
					collector.SetUserData((ulong)(nint)GCHandle.ToIntPtr(otherCharacterHandle));

					// Note that this collides against the character's shape without padding, this will be corrected for in CharacterVirtual.GetContactsAtPosition
					CollisionDispatch.CollideShapeVsShape(shape1, shape2, Vec3.One(), Vec3.One(), transform1, transform2, new SubShapeIDCreator(), new SubShapeIDCreator(), settings, collector);
				}
				finally
				{
					otherCharacterHandle.Free();
				}
			}

		// Reset the user data
		collector.SetUserData(0);
	}

	public override void CastCharacter(CharacterVirtual character, RMat44Arg centerOfMassTransform, Vec3 direction, in ShapeCastSettings shapeCastSettings, RVec3Arg baseOffset, CastShapeCollector collector)
	{
		// Convert shape cast relative to baseOffset
		Mat44 transform1 = centerOfMassTransform.PostTranslated(-baseOffset).ToMat44();
		ShapeCast shapeCast = new(character.GetShape(), Vec3.One(), transform1, direction);

		// Get world space bounds of the character in the form of center and extent
		Vec3 origin = shapeCast.ShapeWorldBounds.Center;
		Vec3 extents = shapeCast.ShapeWorldBounds.Extent + Vec3.Replicate(shapeCastSettings.ExtraConvexRadius);

		// Create a copy of the settings so we can modify it for each character we test against
		ShapeCastSettings castSettings = shapeCastSettings;

		// Iterate over all characters
		foreach (CharacterVirtual c in CollectionsMarshal.AsSpan(Characters)) // Port: a span, the list's enumerator is a call per element
			if (c != character
				&& !collector.ShouldEarlyOut())
			{
				// Make shape 2 relative to baseOffset
				Mat44 transform2 = c.GetCenterOfMassTransform().PostTranslated(-baseOffset).ToMat44();

				// We need to add the padding of character 2 so that we will detect collision with its outer shell
				castSettings.ExtraConvexRadius = shapeCastSettings.ExtraConvexRadius + c.CharacterPadding;

				// Sweep bounding box of the character against the bounding box of the other character to see if they can collide
				Shape shape2 = c.GetShape();
				AABox bounds2 = shape2.GetWorldSpaceBounds(transform2, Vec3.One());
				bounds2.ExpandBy(extents + Vec3.Replicate(c.CharacterPadding));
				if (!RayAABoxHits(origin, direction, bounds2.Min, bounds2.Max))
					continue;

				// Collector needs to know which character we're colliding with
				// The pointer is carried as a GCHandle value, valid for the duration of the collision call
				GCHandle otherCharacterHandle = GCHandle.Alloc(c);
				try
				{
					collector.SetUserData((ulong)(nint)GCHandle.ToIntPtr(otherCharacterHandle));

					// Note that this collides against the character's shape without padding, this will be corrected for in CharacterVirtual.ValidateMovement
					CollisionDispatch.CastShapeVsShapeWorldSpace(shapeCast, castSettings, shape2, Vec3.One(), _defaultShapeFilter, transform2, new SubShapeIDCreator(), new SubShapeIDCreator(), collector);
				}
				finally
				{
					otherCharacterHandle.Free();
				}
			}

		// Reset the user data
		collector.SetUserData(0);
	}

	/// <summary>The list of characters to check collision against</summary>
	public List<CharacterVirtual> Characters = new();
}

/// <summary>
/// Runtime character object.
/// This object usually represents the player. Contrary to the Character class it doesn't use a rigid body but moves doing collision checks only (hence the name virtual).
/// The advantage of this is that you can determine when the character moves in the frame (usually this has to happen at a very particular point in the frame)
/// but the downside is that other objects don't see this virtual character. To make a CharacterVirtual visible to the simulation, you can optionally create an inner
/// rigid body through CharacterVirtualSettings.InnerBodyShape. A CharacterVirtual is not tracked by the PhysicsSystem so you need to update it yourself. This also means
/// that a call to PhysicsSystem.SaveState will not save its state, you need to call CharacterVirtual.SaveState yourself.
/// </summary>
public class CharacterVirtual : CharacterBase, IDisposable
{
	/// <summary>
	/// Constructor
	/// </summary>
	/// <param name="inSettings">The settings for the character</param>
	/// <param name="position">Initial position for the character</param>
	/// <param name="rotation">Initial rotation for the character (usually only around the up-axis)</param>
	/// <param name="userData">Application specific value</param>
	/// <param name="system">Physics system that this character will be added to</param>
	public CharacterVirtual(CharacterVirtualSettings inSettings, RVec3Arg position, Quat rotation, ulong userData, PhysicsSystem system) : base(inSettings, system)
	{
		_id = inSettings.ID;
		_backFaceMode = inSettings.BackFaceMode;
		_predictiveContactDistance = inSettings.PredictiveContactDistance;
		_maxCollisionIterations = inSettings.MaxCollisionIterations;
		_maxConstraintIterations = inSettings.MaxConstraintIterations;
		_minTimeRemaining = inSettings.MinTimeRemaining;
		_collisionTolerance = inSettings.CollisionTolerance;
		_characterPadding = inSettings.CharacterPadding;
		_maxNumHits = inSettings.MaxNumHits;
		_hitReductionCosMaxAngle = inSettings.HitReductionCosMaxAngle;
		_penetrationRecoverySpeed = inSettings.PenetrationRecoverySpeed;
		_enhancedInternalEdgeRemoval = inSettings.EnhancedInternalEdgeRemoval;
		_shapeOffset = inSettings.ShapeOffset;
		_position = position;
		_rotation = rotation;
		_userData = userData;

		JPH.Assert(!_id.IsInvalid);

		// Copy settings
		MaxStrength = inSettings.MaxStrength;
		Mass = inSettings.Mass;

		// Create an inner rigid body if requested
		if (inSettings.InnerBodyShape != null)
		{
			BodyCreationSettings settings = new(inSettings.InnerBodyShape, InnerBodyPosition, _rotation, MotionType.Kinematic, inSettings.InnerBodyLayer);
			settings.AllowSleeping = false; // Disable sleeping so that we will receive sensor callbacks
			settings.UserData = userData;

			Body innerBody;
			BodyInterface bi = system.GetBodyInterface();
			if (inSettings.InnerBodyIDOverride.IsInvalid)
				innerBody = bi.CreateBody(settings);
			else
				innerBody = bi.CreateBodyWithID(inSettings.InnerBodyIDOverride, settings);
			if (innerBody != null)
			{
				_innerBodyID = innerBody.ID;
				bi.AddBody(_innerBodyID, Activation.Activate);
			}
		}
	}

	/// <summary>
	/// Constructor without user data
	/// </summary>
	public CharacterVirtual(CharacterVirtualSettings settings, RVec3Arg position, Quat rotation, PhysicsSystem system) : this(settings, position, rotation, 0, system) { }

	/// <summary>
	/// Destructor
	/// </summary>
	public void Dispose()
	{
		if (!_innerBodyID.IsInvalid)
		{
			mSystem.GetBodyInterface().RemoveBody(_innerBodyID);
			mSystem.GetBodyInterface().DestroyBody(_innerBodyID);
		}
	}

	/// <summary>
	/// The ID of this character
	/// </summary>
	public ref readonly CharacterID ID => ref _id;

	/// <summary>
	/// Set the contact listener
	/// </summary>
	public void SetListener(CharacterContactListener listener) => _listener = listener;

	/// <summary>
	/// Get the current contact listener
	/// </summary>
	public CharacterContactListener Listener => _listener;

	/// <summary>
	/// Set the character vs character collision interface
	/// </summary>
	public void SetCharacterVsCharacterCollision(CharacterVsCharacterCollision characterVsCharacterCollision) => _characterVsCharacterCollision = characterVsCharacterCollision;

	/// <summary>
	/// Get the linear velocity of the character (m / s)
	/// </summary>
	public Vec3 GetLinearVelocity() => _linearVelocity;

	/// <summary>
	/// Set the linear velocity of the character (m / s)
	/// </summary>
	public void SetLinearVelocity(Vec3 linearVelocity) => _linearVelocity = linearVelocity;

	/// <summary>
	/// Get the position of the character
	/// </summary>
	public RVec3 Position => _position;

	/// <summary>
	/// Set the position of the character
	/// </summary>
	public void SetPosition(RVec3Arg position) { _position = position; UpdateInnerBodyTransform(); }

	/// <summary>
	/// Get the rotation of the character
	/// </summary>
	public Quat Rotation => _rotation;

	/// <summary>
	/// Set the rotation of the character
	/// </summary>
	public void SetRotation(Quat rotation) { _rotation = rotation; UpdateInnerBodyTransform(); }

	// Get the center of mass position of the shape
	public RVec3 GetCenterOfMassPosition() => _position + (_rotation * (_shapeOffset + Shape.GetCenterOfMass()) + _characterPadding * Up);

	/// <summary>
	/// Calculate the world transform of the character
	/// </summary>
	public RMat44 GetWorldTransform() => RMat44.RotationTranslation(_rotation, _position);

	/// <summary>
	/// Calculates the transform for this character's center of mass
	/// </summary>
	public RMat44 GetCenterOfMassTransform() => GetCenterOfMassTransform(_position, _rotation, Shape);

	/// <summary>
	/// Character mass (kg)
	/// </summary>
	public float Mass { get => _mass; set => _mass = value; }

	/// <summary>
	/// Maximum force with which the character can push other bodies (N)
	/// </summary>
	public float MaxStrength { get => _maxStrength; set => _maxStrength = value; }

	/// <summary>
	/// This value governs how fast a penetration will be resolved, 0 = nothing is resolved, 1 = everything in one update
	/// </summary>
	public float PenetrationRecoverySpeed { get => _penetrationRecoverySpeed; set => _penetrationRecoverySpeed = value; }

	/// <summary>
	/// Set to indicate that extra effort should be made to try to remove ghost contacts (collisions with internal edges of a mesh). This is more expensive but makes bodies move smoother over a mesh with convex edges.
	/// </summary>
	public bool EnhancedInternalEdgeRemoval { get => _enhancedInternalEdgeRemoval; set => _enhancedInternalEdgeRemoval = value; }

	/// <summary>
	/// Character padding
	/// </summary>
	public float CharacterPadding => _characterPadding;

	/// <summary>
	/// Max num hits to collect in order to avoid excess of contact points collection
	/// </summary>
	public uint MaxNumHits { get => _maxNumHits; set => _maxNumHits = value; }

	/// <summary>
	/// Cos(angle) where angle is the maximum angle between two hits contact normals that are allowed to be merged during hit reduction. Default is around 2.5 degrees. Set to -1 to turn off.
	/// </summary>
	public float GetHitReductionCosMaxAngle() => _hitReductionCosMaxAngle;
	public void SetHitReductionCosMaxAngle(float cosMaxAngle) => _hitReductionCosMaxAngle = cosMaxAngle;

	/// <summary>
	/// Returns if we exceeded the maximum number of hits during the last collision check and had to discard hits based on distance.
	/// This can be used to find areas that have too complex geometry for the character to navigate properly.
	/// To solve you can either increase the max number of hits or simplify the geometry. Note that the character simulation will
	/// try to do its best to select the most relevant contacts to avoid the character from getting stuck.
	/// </summary>
	public bool GetMaxHitsExceeded() => _maxHitsExceeded;

	/// <summary>
	/// An extra offset applied to the shape in local space. This allows applying an extra offset to the shape in local space. Note that setting it on the fly can cause the shape to teleport into collision.
	/// </summary>
	public Vec3 ShapeOffset => _shapeOffset;
	public void SetShapeOffset(Vec3 shapeOffset) { _shapeOffset = shapeOffset; UpdateInnerBodyTransform(); }

	/// <summary>
	/// Access to the user data, can be used for anything by the application
	/// </summary>
	public ulong UserData => _userData;
	public void SetUserData(ulong userData)
	{
		_userData = userData;

		if (!_innerBodyID.IsInvalid)
			mSystem.GetBodyInterface().SetUserData(_innerBodyID, userData);
	}

	/// <summary>
	/// Optional inner rigid body that proxies the character in the world. Can be used to update body properties.
	/// </summary>
	public BodyID InnerBodyID => _innerBodyID;

	/// <summary>
	/// This function can be called prior to calling Update() to convert a desired velocity into a velocity that won't make the character move further onto steep slopes.
	/// This velocity can then be set on the character using SetLinearVelocity()
	/// </summary>
	/// <param name="desiredVelocity">Velocity to clamp against steep walls</param>
	/// <returns>A new velocity vector that won't make the character move up steep slopes</returns>
	public Vec3 CancelVelocityTowardsSteepSlopes(Vec3 desiredVelocity)
	{
		// If we're not pushing against a steep slope, return the desired velocity
		// Note: This is important as WalkStairs overrides the ground state to OnGround when its first check fails but the second succeeds
		if (mGroundState == CharacterVirtual.GroundState.OnGround
			|| mGroundState == CharacterVirtual.GroundState.InAir)
			return desiredVelocity;

		Vec3 desired_velocity = desiredVelocity;
		foreach (CharacterContact c in _activeContacts)
			if (c.HadCollision
				&& !c.WasDiscarded
				&& IsSlopeTooSteep(c.SurfaceNormal))
			{
				// Note that we use the contact normal to allow for better sliding as the surface normal may be in the opposite direction of movement.
				Vec3 normal = c.ContactNormal;

				// Remove normal vertical component
				normal -= normal.Dot(Up) * Up;

				// Check if there is a horizontal component in the normal
				float normalLenSq = normal.LengthSq();
				if (normalLenSq > 1.0e-12f)
				{
					// Cancel horizontal movement in opposite direction
					float dot = normal.Dot(desired_velocity);
					if (dot < 0.0f)
						desired_velocity -= (dot * normal) / normalLenSq;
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
		if (++_trackingContactChanges > 1)
			return;

		// No need to track anything if we don't have a listener
		JPH.Assert(_listenerContacts.empty());
		if (_listener == null)
			return;

		// Mark all current contacts as not seen
		_listenerContacts.reserve((uint)_activeContacts.Count);
		foreach (CharacterContact c in _activeContacts)
			if (c.HadCollision)
				_listenerContacts.insert((c, new ListenerContactValue()));
	}

	/// <summary>
	/// This call triggers contact removal callbacks and is used in conjunction with StartTrackingContactChanges.
	/// </summary>
	public void FinishTrackingContactChanges()
	{
		// Check if we have to do anything
		int count = --_trackingContactChanges;
		JPH.Assert(count >= 0, "Called FinishTrackingContactChanges more times than StartTrackingContactChanges");
		if (count > 0)
			return;

		// No need to track anything if we don't have a listener
		if (_listener == null)
			return;

		// Since we can do multiple operations (e.g. Update followed by WalkStairs)
		// we can end up with contacts that were marked as active to the listener but that are
		// no longer in the active contact list. We go over all contacts and mark them again
		// to ensure that these lists are in sync.
		foreach (ref (CharacterContactKey, ListenerContactValue) c in _listenerContacts)
			c.Item2.Count = 0;
		foreach (CharacterContact c in _activeContacts)
			if (c.HadCollision)
			{
				UnorderedMap<CharacterContactKey, ListenerContactValue>.iterator it = _listenerContacts.find(c);
				JPH.Assert(it != _listenerContacts.end());
				it.GetValue().Item2.Count = 1;
			}

		// Call contact removal callbacks
		for (UnorderedMap<CharacterContactKey, ListenerContactValue>.iterator it = _listenerContacts.begin(); it != _listenerContacts.end(); ++it)
			if (it.GetValue().Item2.Count == 0)
			{
				CharacterContactKey c = it.GetValue().Item1;
				if (!c.CharacterIDB.IsInvalid)
					_listener.OnCharacterContactRemoved(this, c.CharacterIDB, c.SubShapeIDB);
				else
					_listener.OnContactRemoved(this, c.BodyB, c.SubShapeIDB);
			}
		_listenerContacts.ClearAndKeepMemory();
	}

	/// <summary>
	/// This is the main update function. It moves the character according to its current velocity (the character is similar to a kinematic body in the sense
	/// that you set the velocity and the character will follow unless collision is blocking the way). Note it's your own responsibility to apply gravity to the character velocity!
	/// Different surface materials (like ice) can be emulated by getting the ground material and adjusting the velocity and/or the max slope angle accordingly every frame.
	/// </summary>
	/// <param name="deltaTime">Time step to simulate.</param>
	/// <param name="gravity">Gravity vector (m/s^2). This gravity vector is only used when the character is standing on top of another object to apply downward force.</param>
	/// <param name="broadPhaseLayerFilter">Filter that is used to check if the character collides with something in the broadphase.</param>
	/// <param name="objectLayerFilter">Filter that is used to check if a character collides with a layer.</param>
	/// <param name="bodyFilter">Filter that is used to check if a character collides with a body.</param>
	/// <param name="shapeFilter">Filter that is used to check if a character collides with a subshape.</param>
	/// <param name="allocator">An allocator for temporary allocations. All memory will be freed by the time this function returns.</param>
	public void Update(float deltaTime, Vec3 gravity, BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter, BodyFilter bodyFilter, ShapeFilter shapeFilter, TempAllocator allocator)
	{
		// If there's no delta time, we don't need to do anything
		if (deltaTime <= 0.0f)
			return;

#if JPH_DEBUG_RENDERER
		// Draw supporting volume pre movement
		if (DrawSupportingVolume)
			DebugRenderer.Instance.DrawPlane(_position - SupportingVolume.GetConstant() * SupportingVolume.GetNormal(), SupportingVolume.GetNormal(), Color.Blue, 1.0f);
#endif // JPH_DEBUG_RENDERER

		StartTrackingContactChanges();
		try
		{
			// Remember delta time for checking if we're supported by the ground
			_lastDeltaTime = deltaTime;

			// Slide the shape through the world
			MoveShape(ref _position, _linearVelocity, deltaTime, _activeContacts, broadPhaseLayerFilter, objectLayerFilter, bodyFilter, shapeFilter, allocator
#if JPH_DEBUG_RENDERER
				, DrawConstraints
#endif // JPH_DEBUG_RENDERER
				);

			// Determine the object that we're standing on
			UpdateSupportingContact(false, allocator);

			// Ensure that the rigid body ends up at the new position
			UpdateInnerBodyTransform();

			// If we're on the ground
			if (!GroundBodyID.IsInvalid && _mass > 0.0f)
			{
				// Add the impulse to the ground due to gravity: P = F dt = M g dt
				float normalDotGravity = GroundNormal.Dot(gravity);
				if (normalDotGravity < 0.0f)
				{
					Vec3 worldImpulse = -(_mass * normalDotGravity / gravity.Length() * deltaTime) * gravity;
					mSystem.GetBodyInterface().AddImpulse(GroundBodyID, worldImpulse, GroundPosition);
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
	/// </summary>
	/// <param name="linearVelocity">The linear velocity that the player desired. This is used to determine if we're pushing into a step.</param>
	public bool CanWalkStairs(Vec3 linearVelocity)
	{
		// We can only walk stairs if we're supported
		if (!IsSupported)
			return false;

		// Check if there's enough horizontal velocity to trigger a stair walk
		Vec3 horizontalVelocity = linearVelocity - linearVelocity.Dot(Up) * Up;
		if (horizontalVelocity.IsNearZero(1.0e-6f))
			return false;

		// Check contacts for steep slopes
		foreach (CharacterContact c in _activeContacts)
			if (c.HadCollision
				&& !c.WasDiscarded
				&& c.SurfaceNormal.Dot(horizontalVelocity - c.LinearVelocity) < 0.0f // Pushing into the contact
				&& IsSlopeTooSteep(c.SurfaceNormal)) // Slope too steep
				return true;

		return false;
	}

	/// <summary>
	/// When stair walking is needed, you can call the WalkStairs function to cast up, forward and down again to try to find a valid position
	/// </summary>
	/// <param name="deltaTime">Time step to simulate.</param>
	/// <param name="stepUp">The direction and distance to step up (this corresponds to the max step height)</param>
	/// <param name="stepForward">The direction and distance to step forward after the step up</param>
	/// <param name="stepForwardTest">When running at a high frequency, stepForward can be very small and it's likely that you hit the side of the stairs on the way down. This could produce a normal that violates the max slope angle. If this happens, we test again using this distance from the up position to see if we find a valid slope.</param>
	/// <param name="stepDownExtra">An additional translation that is added when stepping down at the end. Allows you to step further down than up. Set to zero if you don't want this. Should be in the opposite direction of up.</param>
	/// <param name="broadPhaseLayerFilter">Filter that is used to check if the character collides with something in the broadphase.</param>
	/// <param name="objectLayerFilter">Filter that is used to check if a character collides with a layer.</param>
	/// <param name="bodyFilter">Filter that is used to check if a character collides with a body.</param>
	/// <param name="shapeFilter">Filter that is used to check if a character collides with a subshape.</param>
	/// <param name="allocator">An allocator for temporary allocations. All memory will be freed by the time this function returns.</param>
	/// <returns>true if the stair walk was successful</returns>
	public bool WalkStairs(float deltaTime, Vec3 stepUp, Vec3 stepForward, Vec3 stepForwardTest, Vec3 stepDownExtra, BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter, BodyFilter bodyFilter, ShapeFilter shapeFilter, TempAllocator allocator)
	{
		StartTrackingContactChanges();
		try
		{
			// Move up. Note that we used ValidateMovement here so that we ignore initial collisions and character padding on the sides while moving up. This makes moving up a bit easier.
			Vec3 up = stepUp;
			CharacterContact contact = new();
			List<CharacterContactKey> dummyIgnoredContacts = _dummyIgnoredContacts; // Port: a list that stays empty (only read by the cast), shared instead of allocated per call
			if (ValidateMovement(_position, up, out contact, dummyIgnoredContacts, broadPhaseLayerFilter, objectLayerFilter, bodyFilter, shapeFilter))
			{
				if (contact.Fraction < 1.0e-6f)
					return false; // No movement, cancel

				// Limit up movement to the first contact point
				up *= contact.Fraction;
			}
			RVec3 upPosition = _position + up;

#if JPH_DEBUG_RENDERER
			// Draw sweep up
			if (DrawWalkStairs)
				DebugRenderer.Instance.DrawArrow(_position, upPosition, Color.White, 0.01f);
#endif // JPH_DEBUG_RENDERER

			// Collect normals of steep slopes that we would like to walk stairs on.
			// We need to do this before calling MoveShape because it will update _activeContacts.
			Vec3 characterVelocity = stepForward / deltaTime;
			using var steepSlopeNormals = new LocalList<Vec3>();
			steepSlopeNormals.EnsureCapacity(_activeContacts.Count);
			foreach (CharacterContact c in _activeContacts)
				if (c.HadCollision
					&& !c.WasDiscarded
					&& c.SurfaceNormal.Dot(characterVelocity - c.LinearVelocity) < 0.0f // Pushing into the contact
					&& IsSlopeTooSteep(c.SurfaceNormal)) // Slope too steep
					steepSlopeNormals.Add(c.SurfaceNormal);
			if (steepSlopeNormals.Count == 0)
				return false; // No steep slopes, cancel

			// Horizontal movement
			RVec3 newPosition = upPosition;
			MoveShape(ref newPosition, characterVelocity, deltaTime, null, broadPhaseLayerFilter, objectLayerFilter, bodyFilter, shapeFilter, allocator);
			Vec3 horizontalMovement = (Vec3)(newPosition - upPosition);
			float horizontalMovementSq = horizontalMovement.LengthSq();
			if (horizontalMovementSq < 1.0e-8f)
				return false; // No movement, cancel

			// Check if we made any progress towards any of the steep slopes, if not we just slid along the slope
			// so we need to cancel the stair walk or else we will move faster than we should as we've done
			// normal movement first and then stair walk.
			bool madeProgress = false;
			float stepForwardLength = stepForward.Length();
			Vec3 stepForwardNormalized = stepForward / stepForwardLength;
			for (int steepIndex = 0; steepIndex < steepSlopeNormals.Count; steepIndex++)
			{
				Vec3 normal = steepSlopeNormals[steepIndex];
				Vec3 direction = normal.Dot(Up) * Up - normal;
				float directionLen = direction.Length();
				if (directionLen > 1.0e-6f)
				{
					direction /= directionLen;
					if (direction.Dot(stepForwardNormalized) > 0.707107f // If angle between forward and movement is more than 45 degrees we were mostly sliding
						&& direction.Dot(horizontalMovement) > 0.05f * stepForwardLength) // If we did not achieve 5% of movement cancel too
					{
						madeProgress = true;
						break;
					}
				}
			}
			if (!madeProgress)
				return false;

#if JPH_DEBUG_RENDERER
			// Draw horizontal sweep
			if (DrawWalkStairs)
				DebugRenderer.Instance.DrawArrow(upPosition, newPosition, Color.White, 0.01f);
#endif // JPH_DEBUG_RENDERER

			// Move down towards the floor.
			// Note that we travel the same amount down as we traveled up with the specified extra
			Vec3 down = -up + stepDownExtra;
			if (!GetFirstContactForSweep(newPosition, down, out contact, dummyIgnoredContacts, broadPhaseLayerFilter, objectLayerFilter, bodyFilter, shapeFilter))
				return false; // No floor found, we're in mid air, cancel stair walk
			RVec3 finalPosition = newPosition + contact.Fraction * down;

			Vec3 surfaceNormal = contact.SurfaceNormal;
			bool tooSteep = IsSlopeTooSteep(surfaceNormal);

#if JPH_DEBUG_RENDERER
			// Draw sweep down
			if (DrawWalkStairs)
			{
				Color color = tooSteep? Color.Red : Color.White;
				DebugRenderer.Instance.DrawArrow(newPosition, finalPosition, color, 0.01f);
				DebugRenderer.Instance.DrawArrow(contact.Position, contact.Position + contact.SurfaceNormal, color, 0.01f);
				Shape.Draw(DebugRenderer.Instance, GetCenterOfMassTransform(finalPosition, _rotation, Shape), Vec3.One(), color, false, true);
			}
#endif // JPH_DEBUG_RENDERER

			// Test for floor that will support the character
			if (tooSteep)
			{
				// If no test position was provided, we cancel the stair walk
				if (stepForwardTest.IsNearZero())
					return false;

				// Delta time may be very small, so it may be that we hit the edge of a step and the normal is too horizontal.
				// In order to judge if the floor is flat further along the sweep, we test again for a floor at stepForwardTest
				// and check if the normal is valid there.
				RVec3 testPosition = upPosition;
				MoveShape(ref testPosition, stepForwardTest / deltaTime, deltaTime, null, broadPhaseLayerFilter, objectLayerFilter, bodyFilter, shapeFilter, allocator);
				float testHorizontalMovementSq = ((Vec3)(testPosition - upPosition)).LengthSq();
				if (testHorizontalMovementSq <= horizontalMovementSq + 1.0e-8f)
					return false; // We didn't move any further than in the previous test

			#if JPH_DEBUG_RENDERER
				// Draw 2nd sweep horizontal
				if (DrawWalkStairs)
					DebugRenderer.Instance.DrawArrow(upPosition, testPosition, Color.Cyan, 0.01f);
			#endif // JPH_DEBUG_RENDERER

				// Then sweep down
				CharacterContact testContact = new();
				if (!GetFirstContactForSweep(testPosition, down, out testContact, dummyIgnoredContacts, broadPhaseLayerFilter, objectLayerFilter, bodyFilter, shapeFilter))
					return false;

				surfaceNormal = testContact.SurfaceNormal;
				tooSteep = IsSlopeTooSteep(surfaceNormal);

			#if JPH_DEBUG_RENDERER
				// Draw 2nd sweep down
				if (DrawWalkStairs)
				{
					RVec3 debugPos = testPosition + testContact.Fraction * down;
					Color color = tooSteep? Color.Red : Color.Cyan;
					DebugRenderer.Instance.DrawArrow(testPosition, debugPos, color, 0.01f);
					DebugRenderer.Instance.DrawArrow(testContact.Position, testContact.Position + testContact.SurfaceNormal, color, 0.01f);
					Shape.Draw(DebugRenderer.Instance, GetCenterOfMassTransform(debugPos, _rotation, Shape), Vec3.One(), color, false, true);
				}
			#endif // JPH_DEBUG_RENDERER

				if (tooSteep)
					return false;
			}

			// If we don't gain any height compared to our contact then the stair walk is pointless
			if (((Vec3)(finalPosition - _position)).Dot(surfaceNormal) < 1.0e-4f)
				return false;

			// Move the character to the new location
			MoveToContact(finalPosition, contact, broadPhaseLayerFilter, objectLayerFilter, bodyFilter, shapeFilter, allocator);

			// Override ground state to 'on ground', it is possible that the contact normal is too steep, but in this case the stepForwardTest has found a contact normal that is not too steep
			mGroundState = GroundState.OnGround;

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
	/// </summary>
	/// <param name="stepDown">Max amount to project the character downwards (if no floor is found within this distance, the function will return false)</param>
	/// <param name="broadPhaseLayerFilter">Filter that is used to check if the character collides with something in the broadphase.</param>
	/// <param name="objectLayerFilter">Filter that is used to check if a character collides with a layer.</param>
	/// <param name="bodyFilter">Filter that is used to check if a character collides with a body.</param>
	/// <param name="shapeFilter">Filter that is used to check if a character collides with a subshape.</param>
	/// <param name="allocator">An allocator for temporary allocations. All memory will be freed by the time this function returns.</param>
	/// <returns>True if the character was successfully projected onto the floor.</returns>
	public bool StickToFloor(Vec3 stepDown, BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter, BodyFilter bodyFilter, ShapeFilter shapeFilter, TempAllocator allocator)
	{
		StartTrackingContactChanges();
		try
		{
			// Try to find the floor
			CharacterContact contact = new();
			List<CharacterContactKey> dummyIgnoredContacts = _dummyIgnoredContacts; // Port: a list that stays empty (only read by the cast), shared instead of allocated per call
			if (!GetFirstContactForSweep(_position, stepDown, out contact, dummyIgnoredContacts, broadPhaseLayerFilter, objectLayerFilter, bodyFilter, shapeFilter))
				return false; // If no floor found, don't update our position

			// Calculate new position
			RVec3 newPosition = _position + contact.Fraction * stepDown;

#if JPH_DEBUG_RENDERER
			// Draw sweep down
			if (DrawStickToFloor)
			{
				DebugRenderer.Instance.DrawArrow(_position, newPosition, Color.Orange, 0.01f);
				Shape.Draw(DebugRenderer.Instance, GetCenterOfMassTransform(newPosition, _rotation, Shape), Vec3.One(), Color.Orange, false, true);
			}
#endif // JPH_DEBUG_RENDERER

			// Move the character to the new location
			MoveToContact(newPosition, contact, broadPhaseLayerFilter, objectLayerFilter, bodyFilter, shapeFilter, allocator);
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

		/// <summary>See StickToFloor stepDown parameter. Can be zero to turn off.</summary>
		public Vec3 StickToFloorStepDown = new(0, -0.5f, 0);
		/// <summary>See WalkStairs stepUp parameter. Can be zero to turn off.</summary>
		public Vec3 WalkStairsStepUp = new(0, 0.4f, 0);
		/// <summary>See WalkStairs stepForward parameter. Note that the parameter only indicates a magnitude, direction is taken from current velocity.</summary>
		public float WalkStairsMinStepForward = 0.02f;
		/// <summary>See WalkStairs stepForwardTest parameter. Note that the parameter only indicates a magnitude, direction is taken from current velocity.</summary>
		public float WalkStairsStepForwardTest = 0.15f;
		/// <summary>Cos(angle) where angle is the maximum angle between the ground normal in the horizontal plane and the character forward vector where we're willing to adjust the step forward test towards the contact normal.</summary>
		public float WalkStairsCosAngleForwardContact = Cos(DegreesToRadians(75.0f));
		/// <summary>See WalkStairs stepDownExtra</summary>
		public Vec3 WalkStairsStepDownExtra = Vec3.Zero();
	}

	/// <summary>
	/// This function combines Update, StickToFloor and WalkStairs. This function serves as an example of how these functions could be combined.
	/// Before calling, call SetLinearVelocity to update the horizontal/vertical speed of the character, typically this is:
	/// - When on OnGround and not moving away from ground: velocity = GetGroundVelocity() + horizontal speed as input by player + optional vertical jump velocity + delta time * gravity
	/// - Else: velocity = current vertical velocity + horizontal speed as input by player + delta time * gravity
	/// </summary>
	/// <param name="deltaTime">Time step to simulate.</param>
	/// <param name="gravity">Gravity vector (m/s^2). This gravity vector is only used when the character is standing on top of another object to apply downward force.</param>
	/// <param name="settings">A structure containing settings for the algorithm.</param>
	/// <param name="broadPhaseLayerFilter">Filter that is used to check if the character collides with something in the broadphase.</param>
	/// <param name="objectLayerFilter">Filter that is used to check if a character collides with a layer.</param>
	/// <param name="bodyFilter">Filter that is used to check if a character collides with a body.</param>
	/// <param name="shapeFilter">Filter that is used to check if a character collides with a subshape.</param>
	/// <param name="allocator">An allocator for temporary allocations. All memory will be freed by the time this function returns.</param>
	public void ExtendedUpdate(float deltaTime, Vec3 gravity, in ExtendedUpdateSettings settings, BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter, BodyFilter bodyFilter, ShapeFilter shapeFilter, TempAllocator allocator)
	{
		StartTrackingContactChanges();
		try
		{
			// Update the velocity
			Vec3 desiredVelocity = _linearVelocity;
			_linearVelocity = CancelVelocityTowardsSteepSlopes(desiredVelocity);

			// Remember old position
			RVec3 oldPosition = _position;

			// Track if on ground before the update
			bool groundToAir = IsSupported;

			// Update the character position (instant, do not have to wait for physics update)
			Update(deltaTime, gravity, broadPhaseLayerFilter, objectLayerFilter, bodyFilter, shapeFilter, allocator);

			// ... and that we got into air after
			if (IsSupported)
				groundToAir = false;

			// If stick to floor enabled and we're going from supported to not supported
			if (groundToAir && !settings.StickToFloorStepDown.IsNearZero())
			{
				// If we're not moving up, stick to the floor
				float velocity = ((Vec3)(_position - oldPosition)).Dot(Up) / deltaTime;
				if (velocity <= 1.0e-6f)
					StickToFloor(settings.StickToFloorStepDown, broadPhaseLayerFilter, objectLayerFilter, bodyFilter, shapeFilter, allocator);
			}

			// If walk stairs enabled
			if (!settings.WalkStairsStepUp.IsNearZero())
			{
				// Calculate how much we wanted to move horizontally
				Vec3 desiredHorizontalStep = desiredVelocity * deltaTime;
				desiredHorizontalStep -= desiredHorizontalStep.Dot(Up) * Up;
				float desiredHorizontalStepLen = desiredHorizontalStep.Length();
				if (desiredHorizontalStepLen > 0.0f)
				{
					// Calculate how much we moved horizontally
					Vec3 achievedHorizontalStep = (Vec3)(_position - oldPosition);
					achievedHorizontalStep -= achievedHorizontalStep.Dot(Up) * Up;

					// Only count movement in the direction of the desired movement
					// (otherwise we find it ok if we're sliding downhill while we're trying to climb uphill)
					Vec3 stepForwardNormalized = desiredHorizontalStep / desiredHorizontalStepLen;
					achievedHorizontalStep = (0.0f < achievedHorizontalStep.Dot(stepForwardNormalized) ? achievedHorizontalStep.Dot(stepForwardNormalized) : 0.0f) * stepForwardNormalized;
					float achievedHorizontalStepLen = achievedHorizontalStep.Length();

					// If we didn't move as far as we wanted and we're against a slope that's too steep
					if (achievedHorizontalStepLen + 1.0e-4f < desiredHorizontalStepLen
						&& CanWalkStairs(desiredVelocity))
					{
						// Find the contact that is most opposing our movement. Our extra walk stairs test is going to go in that direction instead
						// of the movement direction. This allows us to step up stairs if we're moving at a big angle along the stairs.
						Vec3 walkStairsDirection = stepForwardNormalized;
						float maxDot = settings.WalkStairsCosAngleForwardContact; // Discard contacts that have an angle that is too big
						foreach (CharacterContact c in _activeContacts)
							if (c.HadCollision
								&& !c.WasDiscarded
								&& c.SurfaceNormal.Dot(desiredVelocity - c.LinearVelocity) < 0.0f // Pushing into the contact
								&& IsSlopeTooSteep(c.SurfaceNormal)) // Slope too steep
							{
								// Remove vertical component of the surface normal and negate it so that it points in the direction of movement
								Vec3 test = c.SurfaceNormal.Dot(Up) * Up - c.SurfaceNormal;
								float testLen = test.Length();
								if (testLen > 1.0e-6f)
								{
									test /= testLen;
									float dot = test.Dot(stepForwardNormalized);
									if (dot > maxDot)
									{
										walkStairsDirection = test;
										maxDot = dot;
									}
								}
							}

						// Calculate how much we should step forward
						// Note that we clamp the step forward to a minimum distance. This is done because at very high frame rates the delta time
						// may be very small, causing a very small step forward. If the step becomes small enough, we may not move far enough
						// horizontally to actually end up at the top of the step.
						Vec3 stepForward = walkStairsDirection * (settings.WalkStairsMinStepForward < desiredHorizontalStepLen - achievedHorizontalStepLen ? desiredHorizontalStepLen - achievedHorizontalStepLen : settings.WalkStairsMinStepForward);
						Vec3 stepForwardTest = walkStairsDirection * settings.WalkStairsStepForwardTest;

						WalkStairs(deltaTime, settings.WalkStairsStepUp, stepForward, stepForwardTest, settings.WalkStairsStepDownExtra, broadPhaseLayerFilter, objectLayerFilter, bodyFilter, shapeFilter, allocator);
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
	public void RefreshContacts(BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter, BodyFilter bodyFilter, ShapeFilter shapeFilter, TempAllocator allocator)
	{
		// Determine the contacts
		List<CharacterContact> contacts = new();
		contacts.EnsureCapacity((int)_maxNumHits);
		GetContactsAtPosition(_position, _linearVelocity.NormalizedOr(Vec3.Zero()), Shape, contacts, broadPhaseLayerFilter, objectLayerFilter, bodyFilter, shapeFilter);

		StoreActiveContacts(contacts, allocator);
	}

	/// <summary>
	/// Use the ground body ID to get an updated estimate of the ground velocity. This function can be used if the ground body has moved / changed velocity and you want a new estimate of the ground velocity.
	/// It will not perform collision detection, so is less accurate than RefreshContacts but a lot faster.
	/// </summary>
	public void UpdateGroundVelocity()
	{
		using var @lock = new BodyLockRead(mSystem.BodyLockInterface, GroundBodyID);
		if (@lock.SucceededAndIsInBroadPhase())
		{
			Body body = @lock.GetBody();

			// Get adjusted body velocity
			Vec3 linearVelocity, angularVelocity;
			GetAdjustedBodyVelocity(body, out linearVelocity, out angularVelocity);

			// Calculate the ground velocity
			GroundVelocity = CalculateCharacterGroundVelocity(body.GetCenterOfMassPosition(), linearVelocity, angularVelocity, _lastDeltaTime);
		}
	}

	/// <summary>
	/// Switch the shape of the character (e.g. for stance).
	/// </summary>
	/// <param name="shape">The shape to switch to.</param>
	/// <param name="maxPenetrationDepth">When maxPenetrationDepth is not FLT_MAX, it checks if the new shape collides before switching shape. This is the max penetration we're willing to accept after the switch.</param>
	/// <param name="broadPhaseLayerFilter">Filter that is used to check if the character collides with something in the broadphase.</param>
	/// <param name="objectLayerFilter">Filter that is used to check if a character collides with a layer.</param>
	/// <param name="bodyFilter">Filter that is used to check if a character collides with a body.</param>
	/// <param name="shapeFilter">Filter that is used to check if a character collides with a subshape.</param>
	/// <param name="allocator">An allocator for temporary allocations. All memory will be freed by the time this function returns.</param>
	/// <returns>Returns true if the switch succeeded.</returns>
	public bool SetShape(Shape shape, float maxPenetrationDepth, BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter, BodyFilter bodyFilter, ShapeFilter shapeFilter, TempAllocator allocator)
	{
		if (Shape == null || mSystem == null)
		{
			// It hasn't been initialized yet
			Shape = shape;
			return true;
		}

		if (shape != Shape && shape != null)
		{
			if (maxPenetrationDepth < FLT_MAX)
			{
				// Check collision around the new shape
				List<CharacterContact> contacts = new();
				contacts.EnsureCapacity((int)_maxNumHits);
				GetContactsAtPosition(_position, _linearVelocity.NormalizedOr(Vec3.Zero()), shape, contacts, broadPhaseLayerFilter, objectLayerFilter, bodyFilter, shapeFilter);

				// Test if this results in penetration, if so cancel the transition
				foreach (CharacterContact c in contacts)
					if (c.Distance < -maxPenetrationDepth
						&& !c.IsSensorB)
						return false;

				StoreActiveContacts(contacts, allocator);
			}

			// Set new shape
			Shape = shape;
		}

		return Shape == shape;
	}

	/// <summary>
	/// Updates the shape of the inner rigid body. Should be called after a successful call to SetShape.
	/// </summary>
	public void SetInnerBodyShape(Shape shape) => mSystem.GetBodyInterface().SetShape(_innerBodyID, shape, false, Activation.DontActivate);

	/// <summary>
	/// Get the transformed shape that represents the volume of the character, can be used for collision checks.
	/// </summary>
	public TransformedShape GetTransformedShape() => new TransformedShape(GetCenterOfMassPosition(), _rotation, Shape, _innerBodyID);

	/// <summary>
	/// @brief Get all contacts for the character at a particular location.
	/// When colliding with another character virtual, this pointer will be provided through CollideShapeCollector.SetUserData before adding a hit.
	/// </summary>
	/// <param name="position">Position to test, note that this position will be corrected for the character padding.</param>
	/// <param name="rotation">Rotation at which to test the shape.</param>
	/// <param name="movementDirection">A hint in which direction the character is moving, will be used to calculate a proper normal.</param>
	/// <param name="maxSeparationDistance">How much distance around the character you want to report contacts in (can be 0 to match the character exactly).</param>
	/// <param name="shape">Shape to test collision with.</param>
	/// <param name="baseOffset">All hit results will be returned relative to this offset, can be zero to get results in world position, but when you're testing far from the origin you get better precision by picking a position that's closer e.g. Position since floats are most accurate near the origin</param>
	/// <param name="collector">Collision collector that receives the collision results.</param>
	/// <param name="broadPhaseLayerFilter">Filter that is used to check if the character collides with something in the broadphase.</param>
	/// <param name="objectLayerFilter">Filter that is used to check if a character collides with a layer.</param>
	/// <param name="bodyFilter">Filter that is used to check if a character collides with a body.</param>
	/// <param name="shapeFilter">Filter that is used to check if a character collides with a subshape.</param>
	public void CheckCollision(RVec3Arg position, Quat rotation, Vec3 movementDirection, float maxSeparationDistance, Shape shape, RVec3Arg baseOffset, CollideShapeCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter, BodyFilter bodyFilter, ShapeFilter shapeFilter)
	{
		// Query shape transform
		RMat44 transform = GetCenterOfMassTransform(position, rotation, shape);

		// Settings for collide shape
		CollideShapeSettings settings = new();
		settings.BackFaceMode = _backFaceMode;
		settings.ActiveEdgeMovementDirection = movementDirection;
		settings.MaxSeparationDistance = _characterPadding + maxSeparationDistance;
		settings.ActiveEdgeMode = ActiveEdgeMode.CollideOnlyWithActive;

		// Body filter
		IgnoreSingleBodyFilterChained body_filter = new(_innerBodyID, bodyFilter);

		// Select the right function
		// Collide shape
				if (_enhancedInternalEdgeRemoval)
			mSystem.GetNarrowPhaseQuery().CollideShapeWithInternalEdgeRemoval(shape, Vec3.One(), transform, settings, baseOffset, collector, broadPhaseLayerFilter, objectLayerFilter, body_filter, shapeFilter);
		else
			mSystem.GetNarrowPhaseQuery().CollideShape(shape, Vec3.One(), transform, settings, baseOffset, collector, broadPhaseLayerFilter, objectLayerFilter, body_filter, shapeFilter);

		// Also collide with other characters
		if (_characterVsCharacterCollision != null)
		{
			collector.SetContext(new TransformedShape()); // We're no longer colliding with a transformed shape, reset
			_characterVsCharacterCollision.CollideCharacter(this, transform, settings, baseOffset, collector);
		}
	}

	/// <summary>
	/// Get the character settings that can recreate this character
	/// </summary>
	public CharacterVirtualSettings GetCharacterVirtualSettings()
	{
		CharacterVirtualSettings settings = new();
		settings.Up = Up;
		settings.SupportingVolume = SupportingVolume;
		settings.MaxSlopeAngle = ACos(CosMaxSlopeAngle);
		settings.EnhancedInternalEdgeRemoval = _enhancedInternalEdgeRemoval;
		settings.Shape = Shape;
		settings.ID = _id;
		settings.Mass = _mass;
		settings.MaxStrength = _maxStrength;
		settings.ShapeOffset = _shapeOffset;
		settings.BackFaceMode = _backFaceMode;
		settings.PredictiveContactDistance = _predictiveContactDistance;
		settings.MaxCollisionIterations = _maxCollisionIterations;
		settings.MaxConstraintIterations = _maxConstraintIterations;
		settings.MinTimeRemaining = _minTimeRemaining;
		settings.CollisionTolerance = _collisionTolerance;
		settings.CharacterPadding = _characterPadding;
		settings.MaxNumHits = _maxNumHits;
		settings.HitReductionCosMaxAngle = _hitReductionCosMaxAngle;
		settings.PenetrationRecoverySpeed = _penetrationRecoverySpeed;
		using var @lock = new BodyLockRead(mSystem.BodyLockInterface, _innerBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();
			settings.InnerBodyShape = body.GetShape();
			settings.InnerBodyIDOverride = body.ID;
			settings.InnerBodyLayer = body.GetObjectLayer();
		}
		return settings;
	}

	// Saving / restoring state for replay
	public override void SaveState(StateRecorder stream)
	{
		base.SaveState(stream);

		stream.Write(_position);
		stream.Write(_rotation);
		stream.Write(_linearVelocity);
		stream.Write(_lastDeltaTime);
		stream.Write(_maxHitsExceeded);

		// Store contacts that had collision, we're using it at the beginning of the step in CancelVelocityTowardsSteepSlopes
		uint numContacts = 0;
		foreach (CharacterContact c in _activeContacts)
			if (c.HadCollision)
				++numContacts;
		stream.Write(numContacts);
		foreach (CharacterContact c in _activeContacts)
			if (c.HadCollision)
				c.SaveState(stream);
	}

	public override void RestoreState(StateRecorder stream)
	{
		base.RestoreState(stream);

		stream.Read(ref _position);
		stream.Read(ref _rotation);
		stream.Read(ref _linearVelocity);
		stream.Read(ref _lastDeltaTime);
		stream.Read(ref _maxHitsExceeded);

		// When validating remove contacts that don't have collision since we didn't save them
		if (stream.IsValidating)
			for (int i = (int)_activeContacts.Count - 1; i >= 0; --i)
				if (!_activeContacts[i].HadCollision)
					_activeContacts.RemoveAt(i);

		uint numContacts = (uint)_activeContacts.Count;
		stream.Read(ref numContacts);
		_activeContacts.Resize((int)numContacts);
		foreach (ref CharacterContact c in CollectionsMarshal.AsSpan(_activeContacts))
			c.RestoreState(stream);
	}

#if JPH_DEBUG_RENDERER
	/// <summary>Draw the current state of the constraints for iteration 0 when creating them</summary>
	public static bool DrawConstraints = false;
	/// <summary>Draw the state of the walk stairs algorithm</summary>
	public static bool DrawWalkStairs = false;
	/// <summary>Draw the state of the stick to floor algorithm</summary>
	public static bool DrawStickToFloor = false;
	/// <summary>Draw the supporting volume plane</summary>
	public static bool DrawSupportingVolume = false;
#endif

	/// <summary>
	/// Access to the internal list of contacts that the character has found.
	/// Note that only contacts that have their HadCollision flag set are actual contacts.
	/// </summary>
	public List<CharacterContact> ActiveContacts => _activeContacts;

	/// <summary>
	/// Check if the character is currently in contact with or has collided with another body in the last operation (e.g. Update or WalkStairs)
	/// </summary>
	public bool HasCollidedWith(in BodyID body)
	{
		foreach (CharacterContact c in _activeContacts)
			if (c.HadCollision && c.BodyB == body)
				return true;
		return false;
	}

	/// <summary>
	/// Check if the character is currently in contact with or has collided with another character in the last time step (e.g. Update or WalkStairs)
	/// </summary>
	public bool HasCollidedWith(in CharacterID characterID)
	{
		foreach (CharacterContact c in _activeContacts)
			if (c.HadCollision && c.CharacterIDB == characterID)
				return true;
		return false;
	}

	/// <summary>
	/// Check if the character is currently in contact with or has collided with another character in the last time step (e.g. Update or WalkStairs)
	/// </summary>
	public bool HasCollidedWith(CharacterVirtual character) => HasCollidedWith(character.ID);

	// Port: the source passes lambdas as the template argument of the sort; the comparer is a struct so the sort is specialised for it (a lambda here is a delegate call per comparison, and one that captures allocates)
	private readonly struct ContactOrderingLess : ILess<CharacterContact>
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public bool Invoke(CharacterContact lhs, CharacterContact rhs) => new ContactOrderingPredicate().Invoke(lhs, rhs);
	}

	// Port: the lambda of SolveConstraints' sort as a struct comparer, see ContactOrderingLess
	private readonly ref struct ConstraintTimeOfImpactLess : ILess<int>
	{
		private readonly ReadOnlySpan<Constraint> _constraints;

		public ConstraintTimeOfImpactLess(List<Constraint> constraints) { _constraints = CollectionsMarshal.AsSpan(constraints); }

		public bool Invoke(int inLHS, int inRHS)
		{
			Constraint lhs = _constraints[inLHS];
			Constraint rhs = _constraints[inRHS];

			// If both constraints hit at t = 0 then order the one that will push the character furthest first
			// Note that because we add velocity to penetrating contacts, this will also resolve contacts that penetrate the most
			if (lhs.TOI <= 0.0f && rhs.TOI <= 0.0f)
				return lhs.ProjectedVelocity > rhs.ProjectedVelocity;

			// Then sort on time of impact
			if (lhs.TOI != rhs.TOI)
				return lhs.TOI < rhs.TOI;

			// As a tie breaker sort static first so it has the most influence
			return lhs.Contact.MotionTypeB > rhs.Contact.MotionTypeB;
		}
	}

	// Sorting predicate for making contact order deterministic
	private struct ContactOrderingPredicate
	{
		public readonly bool Invoke(in CharacterContact lhs, in CharacterContact rhs)
		{
			if (lhs.BodyB != rhs.BodyB)
				return lhs.BodyB < rhs.BodyB;

			if (lhs.CharacterIDB != rhs.CharacterIDB)
				return lhs.CharacterIDB < rhs.CharacterIDB;

			return lhs.SubShapeIDB.Value < rhs.SubShapeIDB.Value;
		}
	}

	// A constraint that limits the movement of the character
	private class Constraint
	{
		public Constraint() { }

		public Constraint(Constraint rhs)
		{
			Contacts = rhs.Contacts;
			ContactIndex = rhs.ContactIndex;
			TOI = rhs.TOI;
			ProjectedVelocity = rhs.ProjectedVelocity;
			LinearVelocity = rhs.LinearVelocity;
			Plane = rhs.Plane;
			IsSteepSlope = rhs.IsSteepSlope;
		}

		/// <summary>The list that holds the contact that this constraint was generated from</summary>
		public List<CharacterContact> Contacts;
		/// <summary>Index in mContacts of the contact that this constraint was generated from</summary>
		public int ContactIndex = -1;
		/// <summary>Contact that this constraint was generated from</summary>
		public ref CharacterContact Contact => ref CollectionsMarshal.AsSpan(Contacts)[ContactIndex];
		/// <summary>Calculated time of impact (can be negative if penetrating)</summary>
		public float TOI;
		/// <summary>Velocity of the contact projected on the contact normal (negative if separating)</summary>
		public float ProjectedVelocity;
		/// <summary>Velocity of the contact (can contain a corrective velocity to resolve penetration)</summary>
		public Vec3 LinearVelocity;
		/// <summary>Plane around the origin that describes how far we can displace (from the origin)</summary>
		public Plane Plane;
		/// <summary>If this constraint belongs to a steep slope</summary>
		public bool IsSteepSlope = false;
	}

	// Collision collector that collects hits for CollideShape
	private class ContactCollector : CollideShapeCollector
	{
		public ContactCollector(PhysicsSystem system, CharacterVirtual character, uint maxHits, float hitReductionCosMaxAngle, Vec3 up, RVec3Arg baseOffset, List<CharacterContact> contacts)
		{
			Init(system, character, maxHits, hitReductionCosMaxAngle, up, baseOffset, contacts);
		}

		// Port: the collector is a stack object in the source; the character keeps one and sets it up again per query instead of allocating (see GetContactsAtPosition)
		public void Init(PhysicsSystem system, CharacterVirtual character, uint maxHits, float hitReductionCosMaxAngle, Vec3 up, RVec3Arg baseOffset, List<CharacterContact> contacts)
		{
			Reset();
			SetContext(new TransformedShape());
			OtherCharacter = null;
			MaxHitsExceeded = false;
			BaseOffset = baseOffset;
			Up = up;
			System = system;
			Character = character;
			Contacts = contacts;
			MaxHits = maxHits;
			HitReductionCosMaxAngle = hitReductionCosMaxAngle;
		}

		public override void SetUserData(ulong userData) =>
			// The user data is a GCHandle value set by CharacterVsCharacterCollisionSimple, 0 is nullptr
			OtherCharacter = userData != 0 ? (CharacterVirtual)GCHandle.FromIntPtr((nint)userData).Target : null;

		public override void AddHit(in CollideShapeResult result)
		{
			// If we exceed our contact limit, try to clean up near-duplicate contacts
			if (Contacts.Count == MaxHits)
			{
				// Flag that we hit this code path
				MaxHitsExceeded = true;

				// Check if we can do reduction
				if (HitReductionCosMaxAngle > -1.0f)
				{
					// Loop all contacts and find similar contacts
					for (int i = (int)Contacts.Count - 1; i >= 0; --i)
					{
						ref CharacterContact contactI = ref CollectionsMarshal.AsSpan(Contacts)[i];
						for (int j = i - 1; j >= 0; --j)
						{
							ref CharacterContact contactJ = ref CollectionsMarshal.AsSpan(Contacts)[j];
							if (contactI.IsSameBody(contactJ)
								&& contactI.ContactNormal.Dot(contactJ.ContactNormal) > HitReductionCosMaxAngle) // Very similar contact normals
							{
								// Remove the contact with the biggest distance
								bool iIsLast = i == (int)Contacts.Count - 1;
								if (contactI.Distance > contactJ.Distance)
								{
									// Remove i
									if (!iIsLast)
										contactI = Contacts[^1];
									Contacts.RemoveAt(Contacts.Count - 1);

									// Break out of the loop, i is now an element that we already processed
									break;
								}
								else
								{
									// Remove j
									contactJ = Contacts[^1];
									Contacts.RemoveAt(Contacts.Count - 1);

									// If i was the last element, we just moved it into position j. Break out of the loop, we'll see it again later.
									if (iIsLast)
										break;
								}
							}
						}
					}
				}

				if (Contacts.Count == MaxHits)
				{
					// There are still too many hits, give up!
					ForceEarlyOut();
					return;
				}
			}

			if (result.BodyID2.IsInvalid)
			{
				// Assuming this is a hit against another character
				JPH.Assert(OtherCharacter != null);

				// Create contact with other character
				Contacts.Add(new CharacterContact());
				ref CharacterContact contact = ref CollectionsMarshal.AsSpan(Contacts)[^1];
				FillCharacterContactProperties(ref contact, OtherCharacter, BaseOffset, result.ContactPointOn2, result.PenetrationAxis, result.PenetrationDepth, result.SubShapeID2);
				contact.Fraction = 0.0f;
			}
			else
			{
				// Create contact with other body
				using var @lock = new BodyLockRead(System.BodyLockInterface, result.BodyID2);
				if (@lock.SucceededAndIsInBroadPhase())
				{
					Contacts.Add(new CharacterContact());
					ref CharacterContact contact = ref CollectionsMarshal.AsSpan(Contacts)[^1];
					TransformedShape context = GetContext();
					FillContactProperties(Character, ref contact, @lock.GetBody(), Up, BaseOffset, context, result.ContactPointOn2, result.PenetrationAxis, result.PenetrationDepth, result.SubShapeID2, result.BodyID2);
					contact.Fraction = 0.0f;
				}
			}
		}

		public RVec3 BaseOffset;
		public Vec3 Up;
		public PhysicsSystem System;
		public CharacterVirtual Character;
		public CharacterVirtual OtherCharacter = null;
		public List<CharacterContact> Contacts;
		public uint MaxHits;
		public float HitReductionCosMaxAngle;
		public bool MaxHitsExceeded = false;
	}

	// A collision collector that collects hits for CastShape
	private class ContactCastCollector : CastShapeCollector
	{
		public ContactCastCollector(PhysicsSystem system, CharacterVirtual character, Vec3 displacement, Vec3 up, List<CharacterContactKey> ignoredContacts, RVec3Arg baseOffset, ref CharacterContact contact, bool IgnoreInitialOverlap)
		{
			Init(system, character, displacement, up, ignoredContacts, baseOffset, ref contact, IgnoreInitialOverlap);
		}

		// Port: the collector is a stack object in the source; the character keeps one and sets it up again per query instead of allocating (see ValidateMovement)
		public void Init(PhysicsSystem system, CharacterVirtual character, Vec3 displacement, Vec3 up, List<CharacterContactKey> ignoredContacts, RVec3Arg baseOffset, ref CharacterContact contact, bool IgnoreInitialOverlap)
		{
			Reset();
			SetContext(new TransformedShape());
			OtherCharacter = null;
			BaseOffset = baseOffset;
			Displacement = displacement;
			Up = up;
			System = system;
			Character = character;
			IgnoredContacts = ignoredContacts;
			Contact = contact;
			this.IgnoreInitialOverlap = IgnoreInitialOverlap;
		}

		public override void SetUserData(ulong userData) =>
			// The user data is a GCHandle value set by CharacterVsCharacterCollisionSimple, 0 is nullptr
			OtherCharacter = userData != 0 ? (CharacterVirtual)GCHandle.FromIntPtr((nint)userData).Target : null;

		public override void AddHit(in ShapeCastResult result)
		{
			if (result.Fraction < Contact.Fraction // Since we're doing checks against the world and against characters, we may get a hit with a higher fraction than the previous hit
				&& (!IgnoreInitialOverlap || result.Fraction > 0.0f) // Ignore collisions at fraction = 0
				&& result.PenetrationAxis.Dot(Displacement) > 0.0f) // Ignore penetrations that we're moving away from
			{
				// Test if this contact should be ignored
				foreach (CharacterContactKey c in CollectionsMarshal.AsSpan(IgnoredContacts)) // Port: a span, the list's enumerator is a call per element
					if (c.BodyB == result.BodyID2 && c.SubShapeIDB == result.SubShapeID2)
						return;

				CharacterContact contact = new();

				if (result.BodyID2.IsInvalid)
				{
					// Assuming this is a hit against another character
					JPH.Assert(OtherCharacter != null);

					// Create contact with other character
					FillCharacterContactProperties(ref contact, OtherCharacter, BaseOffset, result.ContactPointOn2, result.PenetrationAxis, result.PenetrationDepth, result.SubShapeID2);
				}
				else
				{
					// Lock body only while we fetch contact properties
					using var @lock = new BodyLockRead(System.BodyLockInterface, result.BodyID2);
					if (!@lock.SucceededAndIsInBroadPhase())
						return;

					// Sweeps don't result in OnContactAdded callbacks so we can ignore sensors here
					Body body = @lock.GetBody();
					if (body.IsSensor())
						return;

					// Convert the hit result into a contact
					TransformedShape context = GetContext();
					FillContactProperties(Character, ref contact, body, Up, BaseOffset, context, result.ContactPointOn2, result.PenetrationAxis, result.PenetrationDepth, result.SubShapeID2, result.BodyID2);
				}

				contact.Fraction = result.Fraction;

				// Check if the contact that will make us penetrate more than the allowed tolerance
				if (contact.Distance + contact.ContactNormal.Dot(Displacement) < -Character._collisionTolerance
					&& Character.ValidateContact(contact))
				{
					Contact = contact;
					UpdateEarlyOutFraction(contact.Fraction);
				}
			}
		}

		// Non-type template parameter
		public bool IgnoreInitialOverlap;

		public RVec3 BaseOffset;
		public Vec3 Displacement;
		public Vec3 Up;
		public PhysicsSystem System;
		public CharacterVirtual Character;
		public CharacterVirtual OtherCharacter = null;
		public List<CharacterContactKey> IgnoredContacts;
		// The C++ holds a reference to the caller's contact, the callers copy mContact back after the cast
		public CharacterContact Contact = new();
	}

	// Helper function to convert a Jolt collision result into a contact
	// Port: takes the collector's context instead of the collector (a template parameter in the source), A generic over the collector classes is shared code that calls GetContext through interface dispatch.
	// The result arrives as the five fields it reads: a ShapeCastResult converts to a CollideShapeResult by copying its two 528-byte faces, a reference to the base class in the source.
	private static void FillContactProperties(CharacterVirtual character, ref CharacterContact contact, Body body, Vec3 up, RVec3Arg baseOffset, in TransformedShape context, Vec3 contactPointOn2, Vec3 penetrationAxis, float penetrationDepth, in SubShapeID subShapeID2, BodyID bodyID2)
	{
		// Get adjusted body velocity
		Vec3 linearVelocity, angularVelocity;
		character.GetAdjustedBodyVelocity(body, out linearVelocity, out angularVelocity);

		contact.Position = baseOffset + contactPointOn2;
		contact.LinearVelocity = linearVelocity + angularVelocity.Cross((Vec3)(contact.Position - body.GetCenterOfMassPosition())); // Calculate point velocity
		contact.ContactNormal = -penetrationAxis.NormalizedOr(Vec3.Zero());
		contact.SurfaceNormal = context.GetWorldSpaceSurfaceNormal(subShapeID2, contact.Position);
		contact.IsBackFacingContact = contact.ContactNormal.Dot(contact.SurfaceNormal) < -0.0174524f; // Allow a 1 degree slop, perpendicular is not backfacing
		if (contact.IsBackFacingContact)
			contact.SurfaceNormal = -contact.SurfaceNormal; // Flip surface normal if we're hitting a back face
		if (contact.ContactNormal.Dot(up) > contact.SurfaceNormal.Dot(up))
			contact.SurfaceNormal = contact.ContactNormal; // Replace surface normal with contact normal if the contact normal is pointing more upwards
		contact.Distance = -penetrationDepth;
		contact.BodyB = bodyID2;
		contact.SubShapeIDB = subShapeID2;
		contact.MotionTypeB = body.GetMotionType();
		contact.IsSensorB = body.IsSensor();
		contact.UserData = body.UserData;
		contact.Material = context.GetMaterial(subShapeID2);
	}

	private static void FillCharacterContactProperties(ref CharacterContact contact, CharacterVirtual otherCharacter, RVec3Arg baseOffset, Vec3 contactPointOn2, Vec3 penetrationAxis, float penetrationDepth, in SubShapeID subShapeID2)
	{
		contact.Position = baseOffset + contactPointOn2;
		contact.LinearVelocity = otherCharacter.GetLinearVelocity();
		contact.SurfaceNormal = contact.ContactNormal = -penetrationAxis.NormalizedOr(Vec3.Zero());
		contact.Distance = -penetrationDepth;
		contact.CharacterIDB = otherCharacter.ID;
		contact.CharacterB = otherCharacter;
		contact.SubShapeIDB = subShapeID2;
		contact.MotionTypeB = MotionType.Kinematic; // Other character is kinematic, we can't directly move it
		contact.IsSensorB = false;
		contact.UserData = otherCharacter.UserData;
		contact.Material = PhysicsMaterial.Default;
	}

	// Move the shape from position and try to displace it by velocity * deltaTime, this will try to slide the shape along the world geometry
	private void MoveShape(ref RVec3 position, Vec3 velocity, float deltaTime, List<CharacterContact> activeContacts, BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter, BodyFilter bodyFilter, ShapeFilter shapeFilter, TempAllocator allocator
#if JPH_DEBUG_RENDERER
		, bool drawConstraints = false
#endif // JPH_DEBUG_RENDERER
		)
	{
		Vec3 movementDirection = velocity.NormalizedOr(Vec3.Zero());

		// Port: the source's temp allocator hands out the lists' storage without clearing it, while a new List per iteration
		// allocates and zeroes _maxNumHits contacts (tens of KB), so the lists are kept on the character and cleared per iteration
		List<CharacterContact> contacts = RentContacts((int)_maxNumHits);
		List<CharacterContactKey> ignoredContacts = _scratchIgnoredContacts ?? new List<CharacterContactKey>();
		_scratchIgnoredContacts = null;
		List<Constraint> constraints = _scratchConstraints ?? new List<Constraint>();
		_scratchConstraints = null;

		float timeRemaining = deltaTime;
		for (uint iteration = 0; iteration < _maxCollisionIterations && timeRemaining >= _minTimeRemaining; iteration++)
		{
			// Determine contacts in the neighborhood
			contacts.Clear();
			GetContactsAtPosition(position, movementDirection, Shape, contacts, broadPhaseLayerFilter, objectLayerFilter, bodyFilter, shapeFilter);


			// Remove contacts with the same body that have conflicting normals
			ignoredContacts.Clear();
			ignoredContacts.EnsureCapacity(contacts.Count);
			RemoveConflictingContacts(contacts, ignoredContacts);

			// Convert contacts into constraints
			ReleaseConstraints(constraints);
			constraints.EnsureCapacity(contacts.Count * 2);
			DetermineConstraints(contacts, deltaTime, constraints);

#if JPH_DEBUG_RENDERER
			bool draw_constraints = drawConstraints && iteration == 0;
			if (draw_constraints)
			{
				foreach (Constraint c in constraints)
				{
					// Draw contact point
					DebugRenderer.Instance.DrawMarker(c.Contact.Position, Color.Yellow, 0.05f);
					Vec3 distToPlane = -c.Plane.GetConstant() * c.Plane.GetNormal();

					// Draw arrow towards surface that we're hitting
					DebugRenderer.Instance.DrawArrow(c.Contact.Position, c.Contact.Position - distToPlane, Color.Yellow, 0.05f);

					// Draw plane around the player position indicating the space that we can move
					DebugRenderer.Instance.DrawPlane(_position + distToPlane, c.Plane.GetNormal(), Color.Cyan, 1.0f);
					DebugRenderer.Instance.DrawArrow(_position + distToPlane, _position + distToPlane + c.Contact.SurfaceNormal, Color.Red, 0.05f);
				}
			}
#endif // JPH_DEBUG_RENDERER

			// Solve the displacement using these constraints
			Vec3 displacement;
			float timeSimulated;
			SolveConstraints(velocity, deltaTime, timeRemaining, constraints, ignoredContacts, out timeSimulated, out displacement, allocator
			#if JPH_DEBUG_RENDERER
				, draw_constraints
			#endif // JPH_DEBUG_RENDERER
				);

			// Store the contacts now that the colliding ones have been marked
			activeContacts?.Assign(contacts);

			// Do a sweep to test if the path is really unobstructed
			CharacterContact castContact = new();
			if (ValidateMovement(position, displacement, out castContact, ignoredContacts, broadPhaseLayerFilter, objectLayerFilter, bodyFilter, shapeFilter))
			{
				displacement *= castContact.Fraction;
				timeSimulated *= castContact.Fraction;
			}

			// Update the position
			position += displacement;
			timeRemaining -= timeSimulated;

			// If the displacement during this iteration was too small we assume we cannot further progress this update
			if (displacement.LengthSq() < 1.0e-8f)
				break;
		}

		// Port: hand the lists back for the next call
		contacts.Clear();
		ignoredContacts.Clear();
		ReleaseConstraints(constraints);
		_scratchContacts = contacts;
		_scratchIgnoredContacts = ignoredContacts;
		_scratchConstraints = constraints;
	}

	// Port: scratch lists (see MoveShape). A list is taken (the field is cleared) while in use so that a re-entrant call allocates its own
	private List<CharacterContact> RentContacts(int capacity)
	{
		List<CharacterContact> contacts = _scratchContacts ?? new List<CharacterContact>();
		_scratchContacts = null;
		contacts.Clear();
		contacts.EnsureCapacity(capacity);
		return contacts;
	}

	// Port: the source's Constraint is a struct in an array; as a class each one is an allocation, so they are recycled through a pool
	private Constraint RentConstraint()
	{
		int count = _constraintPool.Count;
		if (count == 0)
			return new Constraint();
		Constraint constraint = _constraintPool[count - 1];
		_constraintPool.RemoveAt(count - 1);
		constraint.Contacts = null;
		constraint.ContactIndex = -1;
		constraint.TOI = 0.0f;
		constraint.ProjectedVelocity = 0.0f;
		constraint.LinearVelocity = default;
		constraint.Plane = default;
		constraint.IsSteepSlope = false;
		return constraint;
	}

	private void ReleaseConstraints(List<Constraint> constraints)
	{
		_constraintPool.AddRange(constraints);
		constraints.Clear();
	}

	private readonly List<Constraint> _constraintPool = new();
	private List<CharacterContact>? _scratchContacts;
	private List<CharacterContact>? _scratchSupportContacts;
	private List<CharacterContactKey>? _scratchIgnoredContacts;
	private List<Constraint>? _scratchConstraints;
	private readonly List<CharacterContactKey> _dummyIgnoredContacts = new();
	private IgnoreSingleBodyFilterChained? _scratchBodyFilter;
	private ContactCollector? _scratchContactCollector;
	private ContactCastCollector? _scratchCastCollector;

	// Port: the body filter of a query is a stack object in the source; rented from the character instead of allocated per query, returned by the caller once the query has run
	private IgnoreSingleBodyFilterChained RentBodyFilter(BodyFilter bodyFilter)
	{
		IgnoreSingleBodyFilterChained filter = _scratchBodyFilter;
		_scratchBodyFilter = null;
		if (filter == null)
			return new IgnoreSingleBodyFilterChained(_innerBodyID, bodyFilter);
		filter.Init(_innerBodyID, bodyFilter);
		return filter;
	}

	// Port: see RentBodyFilter
	private ContactCastCollector RentCastCollector(Vec3 displacement, List<CharacterContactKey> ignoredContacts, RVec3Arg baseOffset, ref CharacterContact contact, bool IgnoreInitialOverlap)
	{
		ContactCastCollector collector = _scratchCastCollector;
		_scratchCastCollector = null;
		if (collector == null)
			return new ContactCastCollector(mSystem, this, displacement, Up, ignoredContacts, baseOffset, ref contact, IgnoreInitialOverlap);
		collector.Init(mSystem, this, displacement, Up, ignoredContacts, baseOffset, ref contact, IgnoreInitialOverlap);
		return collector;
	}

	// Port: see RentBodyFilter
	private void ReturnCastScratch(IgnoreSingleBodyFilterChained bodyFilter, ContactCastCollector collector)
	{
		collector.IgnoredContacts = null; // The scratch collector does not hold on to the caller's list
		_scratchBodyFilter = bodyFilter;
		_scratchCastCollector = collector;
	}

	// Ask the callback if contact is a valid contact point
	private bool ValidateContact(in CharacterContact contact)
	{
		if (_listener == null)
			return true;

		if (contact.CharacterB != null)
			return _listener.OnCharacterContactValidate(this, contact);
		else
			return _listener.OnContactValidate(this, contact);
	}

	// Trigger the contact callback for contact and get the contact settings
	private void ContactAdded(in CharacterContact contact, ref CharacterContactSettings settings)
	{
		if (_listener != null)
		{
			// Check if we already know this contact
			UnorderedMap<CharacterContactKey, ListenerContactValue>.iterator it = _listenerContacts.find(contact);
			if (it != _listenerContacts.end())
			{
				// Max 1 contact persisted callback
				if (++it.GetValue().Item2.Count == 1)
				{
					if (contact.CharacterB != null)
						_listener.OnCharacterContactPersisted(this, contact, ref settings);
					else
						_listener.OnContactPersisted(this, contact, ref settings);
					it.GetValue().Item2.Settings = settings;
				}
				else
				{
					// Reuse the settings from the last call
					settings = it.GetValue().Item2.Settings;
				}
			}
			else
			{
				// New contact
				if (contact.CharacterB != null)
					_listener.OnCharacterContactAdded(this, contact, ref settings);
				else
					_listener.OnContactAdded(this, contact, ref settings);
				_listenerContacts.insert((new CharacterContactKey(contact), new ListenerContactValue(settings)));
			}
		}
	}

	// Tests the shape for collision around position
	private void GetContactsAtPosition(RVec3Arg position, Vec3 movementDirection, Shape shape, List<CharacterContact> contacts, BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter, BodyFilter bodyFilter, ShapeFilter shapeFilter)
	{
		// Remove previous results
		contacts.Clear();

		// Body filter
		// Port: the filter and collector are stack objects in the source, rented from the character here so a query does not allocate them
		IgnoreSingleBodyFilterChained body_filter = RentBodyFilter(bodyFilter);

		// Collide shape
		ContactCollector collector = _scratchContactCollector;
		_scratchContactCollector = null;
		if (collector != null)
			collector.Init(mSystem, this, _maxNumHits, _hitReductionCosMaxAngle, Up, _position, contacts);
		else
			collector = new ContactCollector(mSystem, this, _maxNumHits, _hitReductionCosMaxAngle, Up, _position, contacts);
		CheckCollision(position, _rotation, movementDirection, _predictiveContactDistance, shape, _position, collector, broadPhaseLayerFilter, objectLayerFilter, body_filter, shapeFilter);
		_scratchBodyFilter = body_filter;

		// The broadphase bounding boxes will not be deterministic, which means that the order in which the contacts are received by the collector is not deterministic.
		// Therefore we need to sort the contacts to preserve determinism. Note that currently this will fail if we exceed _maxNumHits hits.
		QuickSort(CollectionsMarshal.AsSpan(contacts), 0, contacts.Count, new ContactOrderingLess());

		// Flag if we exceeded the max number of hits
		_maxHitsExceeded = collector.MaxHitsExceeded;
		collector.Contacts = null; // Port: the scratch collector does not hold on to the caller's list
		_scratchContactCollector = collector;

		// Reduce distance to contact by padding to ensure we stay away from the object by a little margin
		// (this will make collision detection cheaper - especially for sweep tests as they won't hit the surface if we're properly sliding)
		foreach (ref CharacterContact c in CollectionsMarshal.AsSpan(contacts))
		{
			c.Distance -= _characterPadding;

			if (c.CharacterB != null)
				c.Distance -= c.CharacterB._characterPadding;
		}
	}

	// Remove penetrating contacts with the same body that have conflicting normals, leaving these will make the character mover get stuck
	private void RemoveConflictingContacts(List<CharacterContact> contacts, List<CharacterContactKey> ignoredContacts)
	{
		// Only use this algorithm if we're penetrating further than this (due to numerical precision issues we can always penetrate a little bit and we don't want to discard contacts if they just have a tiny penetration)
		// We do need to account for padding (see GetContactsAtPosition) that is removed from the contact distances, to compensate we add it to the cMinRequiredPenetration
		float minRequiredPenetration = 1.25f * _characterPadding;

		// Discard conflicting penetrating contacts
		for (nuint c1 = 0; c1 < (nuint)contacts.Count; c1++)
		{
			ref CharacterContact contact1 = ref CollectionsMarshal.AsSpan(contacts)[(int)c1];
			if (contact1.Distance <= -minRequiredPenetration) // Only for penetrations
				for (nuint c2 = c1 + 1; c2 < (nuint)contacts.Count; c2++)
				{
					ref CharacterContact contact2 = ref CollectionsMarshal.AsSpan(contacts)[(int)c2];
					if (contact1.IsSameBody(contact2)
						&& contact2.Distance <= -minRequiredPenetration // Only for penetrations
						&& contact1.ContactNormal.Dot(contact2.ContactNormal) < 0.0f) // Only opposing normals
					{
						// Discard contacts with the least amount of penetration
						if (contact1.Distance < contact2.Distance)
						{
							// Discard the 2nd contact
							ignoredContacts.Add(new CharacterContactKey(contact2));
							contacts.RemoveAt((int)c2);
							c2--;
						}
						else
						{
							// Discard the first contact
							ignoredContacts.Add(new CharacterContactKey(contact1));
							contacts.RemoveAt((int)c1);
							c1--;
							break;
						}
					}
				}
		}
	}

	// Convert contacts into constraints. The character is assumed to start at the origin and the constraints are planes around the origin that confine the movement of the character.
	private void DetermineConstraints(List<CharacterContact> contacts, float deltaTime, List<Constraint> constraints)
	{
		for (int cIndex = 0; cIndex < contacts.Count; cIndex++)
		{
			ref CharacterContact c = ref CollectionsMarshal.AsSpan(contacts)[cIndex];
			Vec3 contactVelocity = c.LinearVelocity;

			// Penetrating contact: Add a contact velocity that pushes the character out at the desired speed
			if (c.Distance < 0.0f)
				contactVelocity -= c.ContactNormal * c.Distance * _penetrationRecoverySpeed / deltaTime;

			// Convert to a constraint
			Constraint constraint = RentConstraint();
			constraints.Add(constraint);
			constraint.Contacts = contacts;
			constraint.ContactIndex = cIndex;
			constraint.LinearVelocity = contactVelocity;
			constraint.Plane = new Plane(c.ContactNormal, c.Distance);

			// Next check if the angle is too steep and if it is add an additional constraint that holds the character back
			if (IsSlopeTooSteep(c.SurfaceNormal))
			{
				// Only take planes that point up.
				// Note that we use the contact normal to allow for better sliding as the surface normal may be in the opposite direction of movement.
				float dot = c.ContactNormal.Dot(Up);
				if (dot > 1.0e-3f) // Add a little slack, if the normal is perfectly horizontal we already have our vertical plane.
				{
					// Mark the slope constraint as steep
					constraint.IsSteepSlope = true;

					// Make horizontal normal
					Vec3 normal = (c.ContactNormal - dot * Up).Normalized();

					// Create a secondary constraint that blocks horizontal movement
					Constraint verticalConstraint = RentConstraint();
					constraints.Add(verticalConstraint);
					verticalConstraint.Contacts = contacts;
					verticalConstraint.ContactIndex = cIndex;
					verticalConstraint.LinearVelocity = c.LinearVelocity.Dot(normal) * normal; // Project the contact velocity on the new normal so that both planes push at an equal rate. We ignore velocity added to push characters out of collision as that can get characters stuck if they are surrounded on all sides by steep slopes.
					verticalConstraint.Plane = new Plane(normal, c.Distance / normal.Dot(c.ContactNormal)); // Calculate the distance we have to travel horizontally to hit the contact plane
				}
			}
		}
	}

	// Use the constraints to solve the displacement of the character. This will slide the character on the planes around the origin for as far as possible.
	[SkipLocalsInit] // Port: the stack buffers below are not zeroed, Resize clears what it hands out and the other locals are assigned before use
	private void SolveConstraints(Vec3 inVelocity, float deltaTime, float timeRemaining, List<Constraint> constraints, List<CharacterContactKey> ignoredContacts, out float timeSimulated, out Vec3 displacement, TempAllocator allocator
#if JPH_DEBUG_RENDERER
		, bool drawConstraints = false
#endif // JPH_DEBUG_RENDERER
		)
	{
		// If there are no constraints we can immediately move to our target
		if (constraints.Count == 0)
		{
			displacement = inVelocity * timeRemaining;
			timeSimulated = timeRemaining;
			return;
		}

		// Create array that holds the constraints in order of time of impact (sort will happen later)
		// Port: starts on the stack (the source's temp allocator is a bump allocator); a pool-backed list costs a thread-local pool rent and return per call
		using var sortedConstraints = new LocalList<int>(stackalloc int[128]);
		sortedConstraints.ResizeUninitialized(constraints.Count); // Every element is written below
		for (nuint index = 0; index < (nuint)sortedConstraints.Count; index++)
			sortedConstraints[(int)index] = (int)index;

		// This is the velocity we use for the displacement, if we hit something it will be shortened
		Vec3 velocity = inVelocity;

		// Keep track of the last velocity that was applied to the character so that we can detect when the velocity reverses
		Vec3 lastVelocity = inVelocity;

		// Start with no displacement
		displacement = Vec3.Zero();
		timeSimulated = 0.0f;

		// These are the contacts that we hit previously without moving a significant distance
		using var previousContacts = new LocalList<int>(stackalloc int[32]);
		previousContacts.Resize((int)_maxConstraintIterations);
		int numPreviousContacts = 0;

		// Loop for a max amount of iterations
		for (uint iteration = 0; iteration < _maxConstraintIterations; iteration++)
		{
			// Calculate time of impact for all constraints
			foreach (Constraint c in CollectionsMarshal.AsSpan(constraints)) // Port: a span, the list's enumerator is a call per element
			{
				// Project velocity on plane direction
				c.ProjectedVelocity = c.Plane.GetNormal().Dot(c.LinearVelocity - velocity);
				if (c.ProjectedVelocity < 1.0e-6f)
				{
					c.TOI = FLT_MAX;
				}
				else
				{
					// Distance to plane
					float dist = c.Plane.SignedDistance(displacement);

					if (dist - c.ProjectedVelocity * timeRemaining > -1.0e-4f)
					{
						// Too little penetration, accept the movement
						c.TOI = FLT_MAX;
					}
					else
					{
						// Calculate time of impact
						c.TOI = (0.0f < dist / c.ProjectedVelocity ? dist / c.ProjectedVelocity : 0.0f);
					}
				}
			}

			// Sort constraints on proximity
			QuickSort(sortedConstraints.AsSpan(), 0, sortedConstraints.Count, new ConstraintTimeOfImpactLess(constraints));

			// Find the first valid constraint
			int constraint = -1;
			for (int sortedIndex = 0; sortedIndex < sortedConstraints.Count; sortedIndex++)
			{
				int c = sortedConstraints[sortedIndex];

				// Take the first contact and see if we can reach it
				if (constraints[c].TOI >= timeRemaining)
				{
					// We can reach our goal!
					displacement += velocity * timeRemaining;
					timeSimulated += timeRemaining;
					return;
				}

				// Test if this contact was discarded by the contact callback before
				if (constraints[c].Contact.WasDiscarded)
					continue;

				// Handle the contact
				if (!constraints[c].Contact.HadCollision
					&& !HandleContact(velocity, constraints[c], deltaTime))
				{
					// Constraint should be ignored, remove it from the list
					constraints[c].Contact.WasDiscarded = true;

					// Mark it as ignored for ValidateMovement
					ignoredContacts.Add(new CharacterContactKey(constraints[c].Contact));
					continue;
				}

				// Cancel velocity of constraint if it cannot push the character
				if (!constraints[c].Contact.CanPushCharacter)
					constraints[c].LinearVelocity = Vec3.Zero();

				// We found the first constraint that we want to collide with
				constraint = c;
				break;
			}

			if (constraint == -1)
			{
				// All constraints were discarded, we can reach our goal!
				displacement += velocity * timeRemaining;
				timeSimulated += timeRemaining;
				return;
			}

			// Move to the contact
			displacement += velocity * constraints[constraint].TOI;
			timeRemaining -= constraints[constraint].TOI;
			timeSimulated += constraints[constraint].TOI;

			// If there's not enough time left to be simulated, bail
			if (timeRemaining < _minTimeRemaining)
				return;

			// If we've moved significantly, clear all previous contacts
			if (constraints[constraint].TOI > 1.0e-4f)
				numPreviousContacts = 0;

			// Get the normal of the plane we're hitting
			Vec3 planeNormal = constraints[constraint].Plane.GetNormal();

			// If we're hitting a steep slope we cancel the velocity towards the slope first so that we don't end up sliding up the slope
			// (we may hit the slope before the vertical wall constraint we added which will result in a small movement up causing jitter in the character movement)
			if (constraints[constraint].IsSteepSlope)
			{
				// We're hitting a steep slope, create a vertical plane that blocks any further movement up the slope (note: not normalized)
				Vec3 verticalPlaneNormal = planeNormal - planeNormal.Dot(Up) * Up;

				// Get the relative velocity between the character and the constraint
				Vec3 slopeRelativeVelocity = velocity - constraints[constraint].LinearVelocity;

				// Remove velocity towards the slope
				velocity -= (slopeRelativeVelocity.Dot(verticalPlaneNormal) < 0.0f ? slopeRelativeVelocity.Dot(verticalPlaneNormal) : 0.0f) * verticalPlaneNormal / verticalPlaneNormal.LengthSq();
			}

			// Get the relative velocity between the character and the constraint
			Vec3 relativeVelocity = velocity - constraints[constraint].LinearVelocity;

			// Calculate new velocity if we cancel the relative velocity in the normal direction
			Vec3 newVelocity = velocity - relativeVelocity.Dot(planeNormal) * planeNormal;

			// Find the normal of the previous contact that we will violate the most if we move in this new direction
			float highestPenetration = 0.0f;
			int otherConstraint = -1;
			for (int c = 0; c < numPreviousContacts; ++c)
				if (previousContacts[c] != constraint)
				{
					// Calculate how much we will penetrate if we move in this direction
					Vec3 otherNormal = constraints[previousContacts[c]].Plane.GetNormal();
					float penetration = (constraints[previousContacts[c]].LinearVelocity - newVelocity).Dot(otherNormal);
					if (penetration > highestPenetration)
					{
						// We don't want parallel or anti-parallel normals as that will cause our cross product below to become zero. Slack is approx 10 degrees.
						float dot = otherNormal.Dot(planeNormal);
						if (dot < 0.984f && dot > -0.984f)
						{
							highestPenetration = penetration;
							otherConstraint = previousContacts[c];
						}
					}

					// Cancel the constraint velocity in the other constraint plane's direction so that we won't try to apply it again and keep ping ponging between planes
					constraints[constraint].LinearVelocity -= (constraints[constraint].LinearVelocity.Dot(otherNormal) < 0.0f ? constraints[constraint].LinearVelocity.Dot(otherNormal) : 0.0f) * otherNormal;

					// Cancel the other constraints velocity in this constraint plane's direction so that we won't try to apply it again and keep ping ponging between planes
					constraints[previousContacts[c]].LinearVelocity -= (constraints[previousContacts[c]].LinearVelocity.Dot(planeNormal) < 0.0f ? constraints[previousContacts[c]].LinearVelocity.Dot(planeNormal) : 0.0f) * planeNormal;
				}

			// Check if we found a 2nd constraint
			if (otherConstraint != -1)
			{
				// Calculate the sliding direction and project the new velocity onto that sliding direction
				Vec3 otherNormal = constraints[otherConstraint].Plane.GetNormal();
				Vec3 slideDir = planeNormal.Cross(otherNormal).Normalized();
				Vec3 velocityInSlideDir = newVelocity.Dot(slideDir) * slideDir;

				// Calculate the velocity of this constraint perpendicular to the slide direction
				Vec3 perpendicularVelocity = constraints[constraint].LinearVelocity - constraints[constraint].LinearVelocity.Dot(slideDir) * slideDir;

				// Calculate the velocity of the other constraint perpendicular to the slide direction
				Vec3 otherPerpendicularVelocity = constraints[otherConstraint].LinearVelocity - constraints[otherConstraint].LinearVelocity.Dot(slideDir) * slideDir;

				// Add all components together
				newVelocity = velocityInSlideDir + perpendicularVelocity + otherPerpendicularVelocity;
			}

			// Allow application to modify calculated velocity
			if (_listener != null)
			{
				if (constraints[constraint].Contact.CharacterB != null)
					_listener.OnCharacterContactSolve(this, constraints[constraint].Contact.CharacterB, constraints[constraint].Contact.SubShapeIDB, constraints[constraint].Contact.Position, constraints[constraint].Contact.ContactNormal, constraints[constraint].Contact.LinearVelocity, constraints[constraint].Contact.Material, velocity, ref newVelocity);
				else
					_listener.OnContactSolve(this, constraints[constraint].Contact.BodyB, constraints[constraint].Contact.SubShapeIDB, constraints[constraint].Contact.Position, constraints[constraint].Contact.ContactNormal, constraints[constraint].Contact.LinearVelocity, constraints[constraint].Contact.Material, velocity, ref newVelocity);
			}

#if JPH_DEBUG_RENDERER
			if (drawConstraints)
			{
				// Calculate where to draw
				RVec3 offset = _position + new Vec3(0, 0, 2.5f * (iteration + 1));

				// Draw constraint plane
				DebugRenderer.Instance.DrawPlane(offset, constraints[constraint].Plane.GetNormal(), Color.Cyan, 1.0f);

				// Draw 2nd constraint plane
				if (otherConstraint != -1)
					DebugRenderer.Instance.DrawPlane(offset, constraints[otherConstraint].Plane.GetNormal(), Color.Blue, 1.0f);

				// Draw starting velocity
				DebugRenderer.Instance.DrawArrow(offset, offset + velocity, Color.Green, 0.05f);

				// Draw resulting velocity
				DebugRenderer.Instance.DrawArrow(offset, offset + newVelocity, Color.Red, 0.05f);
			}
#endif // JPH_DEBUG_RENDERER

			// Update the velocity
			velocity = newVelocity;

			// Add the contact to the list so that next iteration we can avoid violating it again
			previousContacts[numPreviousContacts] = constraint;
			numPreviousContacts++;

			// Check early out
			if (constraints[constraint].ProjectedVelocity < 1.0e-8f // Constraint should not be pushing, otherwise there may be other constraints that are pushing us
				&& velocity.LengthSq() < 1.0e-8f) // There's not enough velocity left
				return;

			// If the constraint has velocity we accept the new velocity, otherwise check that we didn't reverse velocity
			if (!constraints[constraint].LinearVelocity.IsNearZero(1.0e-8f))
				lastVelocity = constraints[constraint].LinearVelocity;
			else if (velocity.Dot(lastVelocity) < 0.0f)
				return;
		}
	}

	// Get the velocity of a body adjusted by the contact listener
	private void GetAdjustedBodyVelocity(Body body, out Vec3 linearVelocity, out Vec3 angularVelocity)
	{
		// Get real velocity of body
		if (!body.IsStatic)
		{
			MotionProperties mp = body.MotionPropertiesUnchecked;
			linearVelocity = mp.GetLinearVelocity();
			angularVelocity = mp.GetAngularVelocity();
		}
		else
		{
			linearVelocity = angularVelocity = Vec3.Zero();
		}

		// Allow application to override
		_listener?.OnAdjustBodyVelocity(this, body, ref linearVelocity, ref angularVelocity);
	}

	// Calculate the ground velocity of the character assuming it's standing on an object with specified linear and angular velocity and with specified center of mass.
	// Note that we don't just take the point velocity because a point on an object with angular velocity traces an arc,
	// so if you just take point velocity * delta time you get an error that accumulates over time
	private Vec3 CalculateCharacterGroundVelocity(RVec3Arg centerOfMass, Vec3 linearVelocity, Vec3 angularVelocity, float deltaTime)
	{
		// Get angular velocity
		float angularVelocityLenSq = angularVelocity.LengthSq();
		if (angularVelocityLenSq < 1.0e-12f)
			return linearVelocity;
		float angularVelocityLen = Sqrt(angularVelocityLenSq);

		// Calculate the rotation that the object will make in the time step
		Quat rotation = Quat.Rotation(angularVelocity / angularVelocityLen, angularVelocityLen * deltaTime);

		// Calculate where the new character position will be
		RVec3 newPosition = centerOfMass + rotation * (Vec3)(_position - centerOfMass);

		// Calculate the velocity
		return linearVelocity + (Vec3)(newPosition - _position) / deltaTime;
	}

	// Handle contact with physics object that we're colliding against
	private bool HandleContact(Vec3 velocity, Constraint constraint, float deltaTime)
	{
		ref CharacterContact contact = ref constraint.Contact;

		// Validate the contact point
		if (!ValidateContact(contact))
			return false;

		// We collided
		contact.HadCollision = true;

		// Send contact added event
		CharacterContactSettings settings = new();
		ContactAdded(contact, ref settings);
		contact.CanPushCharacter = settings.CanPushCharacter;

		// We don't have any further interaction with sensors beyond an OnContactAdded notification
		if (contact.IsSensorB)
			return false;

		// If body B cannot receive an impulse, we're done
		if (!settings.CanReceiveImpulses || contact.MotionTypeB != MotionType.Dynamic)
			return true;

		// Lock the body we're colliding with
		using var @lock = new BodyLockWrite(mSystem.BodyLockInterface, contact.BodyB);
		if (!@lock.SucceededAndIsInBroadPhase())
			return false; // Body has been removed, we should not collide with it anymore
		Body body = @lock.GetBody();

		// Calculate the velocity that we want to apply at B so that it will start moving at the character's speed at the contact point
		const float Damping = 0.9f;
		const float PenetrationResolution = 0.4f;
		Vec3 relativeVelocity = velocity - contact.LinearVelocity;
		float projectedVelocity = relativeVelocity.Dot(contact.ContactNormal);
		float deltaVelocity = -projectedVelocity * Damping - (0.0f < contact.Distance ? 0.0f : contact.Distance) * PenetrationResolution / deltaTime;

		// Don't apply impulses if we're separating
		if (deltaVelocity < 0.0f)
			return true;

		// Determine mass properties of the body we're colliding with
		MotionProperties motionProperties = body.GetMotionProperties();
		RVec3 centerOfMass = body.GetCenterOfMassPosition();
		Mat44 inverseInertia = body.GetInverseInertia();
		float inverseMass = motionProperties.GetInverseMass();

		// Calculate the inverse of the mass of body B as seen at the contact point in the direction of the contact normal
		Vec3 jacobian = ((Vec3)(contact.Position - centerOfMass)).Cross(contact.ContactNormal);
		float invEffectiveMass = inverseInertia.Multiply3x3(jacobian).Dot(jacobian) + inverseMass;

		// Impulse P = M dv
		float impulse = deltaVelocity / invEffectiveMass;

		// Clamp the impulse according to the character strength, character strength is a force in newtons, P = F dt
		float maxImpulse = _maxStrength * deltaTime;
		impulse = (maxImpulse < impulse ? maxImpulse : impulse);

		// Calculate the world space impulse to apply
		Vec3 worldImpulse = -impulse * contact.ContactNormal;

		// Cancel impulse in down direction (we apply gravity later)
		float impulseDotUp = worldImpulse.Dot(Up);
		if (impulseDotUp < 0.0f)
			worldImpulse -= impulseDotUp * Up;

		// Now apply the impulse (body is already locked so we use the no-lock interface)
		mSystem.BodyInterfaceNoLock.AddImpulse(contact.BodyB, worldImpulse, contact.Position);
		return true;
	}

	private static bool CorrectFractionForCharacterPadding<T>(Shape shape, Mat44 start, Vec3 displacement, Vec3 scale, ref T polygon, ref float fraction) where T : ISupport, allows ref struct
	{
		if (shape.Type == ShapeType.Convex)
		{
			// Get the support function for the shape we're casting
			ConvexShape convexShape = JPH.StaticCast<ConvexShape>(shape);
			ConvexShape.SupportBuffer buffer = ConvexShape.SupportBuffer.FromThreadPool();
			try
			{
				ConvexShape.Support support = convexShape.GetSupportFunction(ConvexShape.SupportMode.IncludeConvexRadius, ref buffer, scale);

				// Cast the shape against the polygon
				System.Runtime.CompilerServices.Unsafe.SkipInit(out GJKClosestPoint gjk); gjk.Init(); // Port: the source leaves the simplex arrays uninitialised
				return gjk.CastShape(start, displacement, DefaultCollisionTolerance, ref support, ref polygon, ref fraction);
			}
			finally
			{
				buffer.Release(); // Port: end of scope of the C++ buffer
			}
		}
		else if (shape.SubType == ShapeSubType.RotatedTranslated)
		{
			RotatedTranslatedShape rtShape = JPH.StaticCast<RotatedTranslatedShape>(shape);
			return CorrectFractionForCharacterPadding(rtShape.GetInnerShape(), start * Mat44.Rotation(rtShape.Rotation), displacement, rtShape.TransformScale(scale), ref polygon, ref fraction);
		}
		else if (shape.SubType == ShapeSubType.Scaled)
		{
			ScaledShape scaledShape = JPH.StaticCast<ScaledShape>(shape);
			return CorrectFractionForCharacterPadding(scaledShape.GetInnerShape(), start, displacement, scale * scaledShape.Scale, ref polygon, ref fraction);
		}
		else if (shape.Type == ShapeType.Compound)
		{
			CompoundShape compound = JPH.StaticCast<CompoundShape>(shape);
			bool returnValue = false;
			foreach (CompoundShape.SubShape subShape in compound.GetSubShapes())
				returnValue |= CorrectFractionForCharacterPadding(subShape.Shape, start * subShape.GetLocalTransformNoScale(scale), displacement, subShape.TransformScale(scale), ref polygon, ref fraction);
			return returnValue;
		}
		else
		{
			JPH.Assert(false, "Not supported yet!");
			return false;
		}
	}

	// Does a swept test of the shape from position with displacement displacement, returns true if there was a collision.
	// This sweeps to see if there is enough space for the character to move. Character padding is only applied in the movement direction of the character.
	// Ignores collisions when they already exist at the start of the movement.
	private bool ValidateMovement(RVec3Arg position, Vec3 displacement, out CharacterContact outContact, List<CharacterContactKey> ignoredContacts, BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter, BodyFilter bodyFilter, ShapeFilter shapeFilter)
	{
		outContact = default;

		// Too small distance -> skip checking
		float displacementLenSq = displacement.LengthSq();
		if (displacementLenSq < 1.0e-8f)
			return false;

		// Calculate start transform
		RMat44 start = GetCenterOfMassTransform(position, _rotation, Shape);

		// Settings for the cast
		ShapeCastSettings settings = new();
		settings.BackFaceModeTriangles = _backFaceMode;
		settings.BackFaceModeConvex = BackFaceMode.IgnoreBackFaces;
		settings.ActiveEdgeMode = ActiveEdgeMode.CollideOnlyWithActive;
		settings.UseShrunkenShapeAndConvexRadius = true;
		settings.ReturnDeepestPoint = false;

		// Calculate how much extra fraction we need to add to the cast to account for the character padding
		float characterPaddingFraction = _characterPadding / Sqrt(displacementLenSq);

		// Body filter
		IgnoreSingleBodyFilterChained body_filter = RentBodyFilter(bodyFilter);

		// Cast shape
		CharacterContact contact = new();
		contact.Fraction = 1.0f + characterPaddingFraction;
		RVec3 baseOffset = start.GetTranslation();
		ContactCastCollector collector = RentCastCollector(displacement, ignoredContacts, baseOffset, ref contact, true);
		collector.ResetEarlyOutFraction(contact.Fraction);
		RShapeCast shapeCast = new(Shape, Vec3.One(), start, displacement);
		mSystem.GetNarrowPhaseQuery().CastShape(shapeCast, settings, baseOffset, collector, broadPhaseLayerFilter, objectLayerFilter, body_filter, shapeFilter);

		// Also collide with other characters
		if (_characterVsCharacterCollision != null)
		{
			collector.SetContext(new TransformedShape()); // We're no longer colliding with a transformed shape, reset
			_characterVsCharacterCollision.CastCharacter(this, start, displacement, settings, baseOffset, collector);
		}

		contact = collector.Contact;
		ReturnCastScratch(body_filter, collector);

		if (contact.BodyB.IsInvalid && contact.CharacterIDB.IsInvalid)
			return false;

		// Store contact
		outContact = contact;

		TransformedShape ts = new();
		float characterPadding = _characterPadding;
		if (outContact.CharacterB != null)
		{
			// Create a transformed shape for the character
			RMat44 com = outContact.CharacterB.GetCenterOfMassTransform();
			ts = new TransformedShape(com.GetTranslation(), com.GetQuaternion(), outContact.CharacterB.GetShape(), new BodyID(), new SubShapeIDCreator());

			// We need to take the other character's padding into account as well
			characterPadding += outContact.CharacterB._characterPadding;
		}
		else
		{
			// Create a transformed shape for the body
			ts = mSystem.GetBodyInterface().GetTransformedShape(outContact.BodyB);
		}

		bool corrected = false;
		if (ts.Shape != null) // If body B has been removed between CastShape and GetTransformedShape, TransformedShape will be empty
		{
			// Fetch the face we're colliding with
			StaticArray<Vec3, Storage_32<Vec3>> face = new();
			ts.GetSupportingFace(outContact.SubShapeIDB, -outContact.ContactNormal, baseOffset, ref face);

			if (face.Count >= 2)
			{
				// Inflate the colliding face by the character padding
				PolygonConvexSupport<StaticArray<Vec3, Storage_32<Vec3>>> polygon = new(in face);
				AddConvexRadius<PolygonConvexSupport<StaticArray<Vec3, Storage_32<Vec3>>>> addCvx = new(polygon, characterPadding);

				// Correct fraction to hit this inflated face instead of the inner shape
				corrected = CorrectFractionForCharacterPadding(Shape, start.GetRotation(), displacement, Vec3.One(), ref addCvx, ref outContact.Fraction);
			}
		}
		if (!corrected)
		{
			// When there's only a single contact point or when we were unable to correct the fraction,
			// we can just move the fraction back so that the character and its padding don't hit the contact point anymore
			outContact.Fraction = (0.0f < outContact.Fraction - characterPaddingFraction ? outContact.Fraction - characterPaddingFraction : 0.0f);
		}

		// Ensure that we never return a fraction that's bigger than 1 (which could happen due to float precision issues).
		outContact.Fraction = (1.0f < outContact.Fraction ? 1.0f : outContact.Fraction);

		return true;
	}

	// Does a swept test of the shape from position with displacement displacement, returns true if there was a collision.
	// This does a full sweep of character including character padding.
	// Includes collisions when they already exist at the start of the movement.
	private bool GetFirstContactForSweep(RVec3Arg position, Vec3 displacement, out CharacterContact outContact, List<CharacterContactKey> ignoredContacts, BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter, BodyFilter bodyFilter, ShapeFilter shapeFilter)
	{
		outContact = default;

		// Calculate start transform
		RMat44 start = GetCenterOfMassTransform(position, _rotation, Shape);

		// Settings for the cast
		ShapeCastSettings settings = new();
		settings.ExtraConvexRadius = _characterPadding;
		settings.BackFaceModeTriangles = _backFaceMode;
		settings.BackFaceModeConvex = BackFaceMode.IgnoreBackFaces;
		settings.ActiveEdgeMode = ActiveEdgeMode.CollideOnlyWithActive;
		settings.UseShrunkenShapeAndConvexRadius = true;
		settings.ReturnDeepestPoint = false;

		// Body filter
		IgnoreSingleBodyFilterChained body_filter = RentBodyFilter(bodyFilter);

		// Cast shape
		CharacterContact contact = new();
		contact.Fraction = 1.0f + FLT_MIN;
		RVec3 baseOffset = start.GetTranslation();
		ContactCastCollector collector = RentCastCollector(displacement, ignoredContacts, baseOffset, ref contact, false);
		RShapeCast shapeCast = new(Shape, Vec3.One(), start, displacement);
		mSystem.GetNarrowPhaseQuery().CastShape(shapeCast, settings, baseOffset, collector, broadPhaseLayerFilter, objectLayerFilter, body_filter, shapeFilter);

		// Also collide with other characters
		if (_characterVsCharacterCollision != null)
		{
			collector.SetContext(new TransformedShape()); // We're no longer colliding with a transformed shape, reset
			_characterVsCharacterCollision.CastCharacter(this, start, displacement, settings, baseOffset, collector);
		}

		contact = collector.Contact;
		ReturnCastScratch(body_filter, collector);

		if (contact.BodyB.IsInvalid && contact.CharacterIDB.IsInvalid)
			return false;

		// Store contact
		outContact = contact;
		return true;
	}

	// Store contacts so that we have proper ground information
	private void StoreActiveContacts(List<CharacterContact> contacts, TempAllocator allocator)
	{
		StartTrackingContactChanges();

		_activeContacts.Assign(contacts);

		UpdateSupportingContact(true, allocator);

		FinishTrackingContactChanges();
	}

	// This function will determine which contacts are touching the character and will calculate the one that is supporting us
	private void UpdateSupportingContact(bool skipContactVelocityCheck, TempAllocator allocator)
	{
		// Flag contacts as having a collision if they're close enough but ignore contacts we're moving away from.
		// Note that if we did MoveShape before we want to preserve any contacts that it marked as colliding
		foreach (ref CharacterContact c in CollectionsMarshal.AsSpan(_activeContacts))
			if (!c.WasDiscarded
				&& !c.HadCollision
				&& c.Distance < _collisionTolerance
				&& (skipContactVelocityCheck || c.SurfaceNormal.Dot(_linearVelocity - c.LinearVelocity) <= 1.0e-4f))
			{
				if (ValidateContact(c))
				{
					CharacterContactSettings dummy = new();
					ContactAdded(c, ref dummy);
					c.HadCollision = true;
				}
				else
					c.WasDiscarded = true;
			}

		// Calculate transform that takes us to character local space
		RMat44 invTransform = RMat44.InverseRotationTranslation(_rotation, _position);

		// Determine if we're supported or not
		int numSupported = 0;
		int numSliding = 0;
		int numAvgNormal = 0;
		Vec3 avgNormal = Vec3.Zero();
		Vec3 avgVelocity = Vec3.Zero();
		int supportingContact = -1;
		float maxCosAngle = -FLT_MAX;
		int deepestContact = -1;
		float smallestDistance = FLT_MAX;
		for (int cIndex = 0; cIndex < _activeContacts.Count; cIndex++)
		{
			CharacterContact c = _activeContacts[cIndex];
			if (c.HadCollision && !c.WasDiscarded)
			{
				// Calculate the angle between the plane normal and the up direction
				float cosAngle = c.SurfaceNormal.Dot(Up);

				// Find the deepest contact
				if (c.Distance < smallestDistance)
				{
					deepestContact = cIndex;
					smallestDistance = c.Distance;
				}

				// If this contact is in front of our plane, we cannot be supported by it
				if (SupportingVolume.SignedDistance((Vec3)(invTransform * c.Position)) > 0.0f)
					continue;

				// Find the contact with the normal that is pointing most upwards and store it
				if (maxCosAngle < cosAngle)
				{
					supportingContact = cIndex;
					maxCosAngle = cosAngle;
				}

				// Check if this is a sliding or supported contact
				bool isSupported = CosMaxSlopeAngle > NoMaxSlopeAngle || cosAngle >= CosMaxSlopeAngle;
				if (isSupported)
					numSupported++;
				else
					numSliding++;

				// If the angle between the two is less than 85 degrees we also use it to calculate the average normal
				if (cosAngle >= 0.08f)
				{
					avgNormal += c.SurfaceNormal;
					numAvgNormal++;

					// For static or dynamic objects or for contacts that don't support us just take the contact velocity
					if (c.MotionTypeB != MotionType.Kinematic || !isSupported)
						avgVelocity += c.LinearVelocity;
					else
					{
						// For keyframed objects that support us calculate the velocity at our position rather than at the contact position so that we properly follow the object
						using var @lock = new BodyLockRead(mSystem.BodyLockInterface, c.BodyB);
						if (@lock.SucceededAndIsInBroadPhase())
						{
							Body body = @lock.GetBody();

							// Get adjusted body velocity
							Vec3 linearVelocity, angularVelocity;
							GetAdjustedBodyVelocity(body, out linearVelocity, out angularVelocity);

							// Calculate the ground velocity
							avgVelocity += CalculateCharacterGroundVelocity(body.GetCenterOfMassPosition(), linearVelocity, angularVelocity, _lastDeltaTime);
						}
						else
						{
							// Fall back to contact velocity
							avgVelocity += c.LinearVelocity;
						}
					}
				}
			}
		}

		// Take either the most supporting contact or the deepest contact
		int bestContact = supportingContact != -1? supportingContact : deepestContact;

		// Calculate average normal and velocity
		if (numAvgNormal >= 1)
		{
			GroundNormal = avgNormal.Normalized();
			GroundVelocity = avgVelocity / (float)numAvgNormal;
		}
		else if (bestContact != -1)
		{
			GroundNormal = _activeContacts[bestContact].SurfaceNormal;
			GroundVelocity = _activeContacts[bestContact].LinearVelocity;
		}
		else
		{
			GroundNormal = Vec3.Zero();
			GroundVelocity = Vec3.Zero();
		}

		// Copy contact properties
		if (bestContact != -1)
		{
			GroundBodyID = _activeContacts[bestContact].BodyB;
			GroundBodySubShapeID = _activeContacts[bestContact].SubShapeIDB;
			GroundPosition = _activeContacts[bestContact].Position;
			GroundMaterial = _activeContacts[bestContact].Material;
			GroundUserData = _activeContacts[bestContact].UserData;
		}
		else
		{
			GroundBodyID = new BodyID();
			GroundBodySubShapeID = new SubShapeID();
			GroundPosition = RVec3.Zero();
			GroundMaterial = PhysicsMaterial.Default;
			GroundUserData = 0;
		}

		// Determine ground state
		if (numSupported > 0)
		{
			// We made contact with something that supports us
			mGroundState = GroundState.OnGround;
		}
		else if (numSliding > 0)
		{
			if ((_linearVelocity - _activeContacts[deepestContact].LinearVelocity).Dot(Up) > 1.0e-4f)
			{
				// We cannot be on ground if we're moving upwards relative to the ground
				mGroundState = GroundState.OnSteepGround;
			}
			else
			{
				// If we're sliding down, we may actually be standing on multiple sliding contacts in such a way that we can't slide off, in this case we're also supported

				// Convert the contacts into constraints
				// Port: the source copies into lists from its temp allocator; the character's scratch lists (see MoveShape) take their place
				// (its own list: the callers of StoreActiveContacts hold the shared one)
				List<CharacterContact> contacts = _scratchSupportContacts ?? new List<CharacterContact>();
				_scratchSupportContacts = null;
				contacts.AddRange(_activeContacts);
				List<Constraint> constraints = _scratchConstraints ?? new List<Constraint>();
				_scratchConstraints = null;
				constraints.EnsureCapacity(contacts.Count * 2);
				DetermineConstraints(contacts, _lastDeltaTime, constraints);

				// Solve the displacement using these constraints, this is used to check if we didn't move at all because we are supported
				Vec3 displacement;
				float timeSimulated;
				List<CharacterContactKey> ignoredContacts = _scratchIgnoredContacts ?? new List<CharacterContactKey>();
				_scratchIgnoredContacts = null;
				ignoredContacts.EnsureCapacity(contacts.Count);
				SolveConstraints(-Up, 1.0f, 1.0f, constraints, ignoredContacts, out timeSimulated, out displacement, allocator);

				contacts.Clear();
				ignoredContacts.Clear();
				ReleaseConstraints(constraints);
				_scratchSupportContacts = contacts;
				_scratchIgnoredContacts = ignoredContacts;
				_scratchConstraints = constraints;

				// If we're blocked then we're supported, otherwise we're sliding
				float minRequiredDisplacementSq = Square(0.6f * _lastDeltaTime);
				if (timeSimulated < 0.001f || displacement.LengthSq() < minRequiredDisplacementSq)
					mGroundState = GroundState.OnGround;
				else
					mGroundState = GroundState.OnSteepGround;
			}
		}
		else
		{
			// Not supported by anything
			mGroundState = bestContact != -1? GroundState.NotSupported : GroundState.InAir;
		}
	}

	/// <summary>
	/// This function can be called after moving the character to a new colliding position
	/// </summary>
	private void MoveToContact(RVec3Arg position, in CharacterContact contact, BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter, BodyFilter bodyFilter, ShapeFilter shapeFilter, TempAllocator allocator)
	{
		// Set the new position
		SetPosition(position);

		// Trigger contact added callback
		CharacterContactSettings dummy = new();
		ContactAdded(contact, ref dummy);

		// Determine the contacts
		List<CharacterContact> contacts = RentContacts((int)_maxNumHits + 1); // +1 because we can add one extra below
		GetContactsAtPosition(_position, _linearVelocity.NormalizedOr(Vec3.Zero()), Shape, contacts, broadPhaseLayerFilter, objectLayerFilter, bodyFilter, shapeFilter);

		// Ensure that we mark contact as colliding
		bool foundContact = false;
		foreach (ref CharacterContact c in CollectionsMarshal.AsSpan(contacts))
			if (c.IsSameBody(contact)
				&& c.SubShapeIDB == contact.SubShapeIDB)
			{
				c.HadCollision = true;
				foundContact = true;
			}
		if (!foundContact)
		{
			contacts.Add(contact);

			ref CharacterContact copy = ref CollectionsMarshal.AsSpan(contacts)[^1];
			copy.HadCollision = true;
		}

		StoreActiveContacts(contacts, allocator);
		contacts.Clear();
		_scratchContacts = contacts;
		JPH.Assert(mGroundState != GroundState.InAir);

		// Ensure that the rigid body ends up at the new position
		UpdateInnerBodyTransform();
	}

	// This function returns the actual center of mass of the shape, not corrected for the character padding
	private RMat44 GetCenterOfMassTransform(RVec3Arg position, Quat rotation, Shape shape) => RMat44.RotationTranslation(rotation, position).PreTranslated(_shapeOffset + shape.GetCenterOfMass()).PostTranslated(_characterPadding * Up);

	// This function returns the position of the inner rigid body
	private RVec3 InnerBodyPosition => _position + (_rotation * _shapeOffset + _characterPadding * Up);

	// Move the inner rigid body to the current position
	private void UpdateInnerBodyTransform()
	{
		if (!_innerBodyID.IsInvalid)
			mSystem.GetBodyInterface().SetPositionAndRotation(_innerBodyID, InnerBodyPosition, _rotation, Activation.DontActivate);
	}

	// ID
	private CharacterID _id = new();

	// Our main listener for contacts
	private CharacterContactListener _listener = null;

	// Interface to detect collision between characters
	private CharacterVsCharacterCollision _characterVsCharacterCollision = null;

	// Movement settings
	private readonly BackFaceMode _backFaceMode;											// When colliding with back faces, the character will not be able to move through back facing triangles. Use this if you have triangles that need to collide on both sides.
	private readonly float _predictiveContactDistance;								// How far to scan outside of the shape for predictive contacts. A value of 0 will most likely cause the character to get stuck as it cannot properly calculate a sliding direction anymore. A value that's too high will cause ghost collisions.
	private readonly uint _maxCollisionIterations;								// Max amount of collision loops
	private readonly uint _maxConstraintIterations;								// How often to try stepping in the constraint solving
	private readonly float _minTimeRemaining;										// Early out condition: If this much time is left to simulate we are done
	private readonly float _collisionTolerance;									// How far we're willing to penetrate geometry
	private readonly float _characterPadding;										// How far we try to stay away from the geometry, this ensures that the sweep will hit as little as possible lowering the collision cost and reducing the risk of getting stuck
	private uint _maxNumHits;											// Max num hits to collect in order to avoid excess of contact points collection
	private float _hitReductionCosMaxAngle;								// Cos(angle) where angle is the maximum angle between two hits contact normals that are allowed to be merged during hit reduction. Default is around 2.5 degrees. Set to -1 to turn off.
	private float _penetrationRecoverySpeed;								// This value governs how fast a penetration will be resolved, 0 = nothing is resolved, 1 = everything in one update
	private bool _enhancedInternalEdgeRemoval;							// Set to indicate that extra effort should be made to try to remove ghost contacts (collisions with internal edges of a mesh). This is more expensive but makes bodies move smoother over a mesh with convex edges.

	// Character mass (kg)
	private float _mass;

	// Maximum force with which the character can push other bodies (N)
	private float _maxStrength;

	// An extra offset applied to the shape in local space. This allows applying an extra offset to the shape in local space.
	private Vec3 _shapeOffset = Vec3.Zero();

	// Current position (of the base, not the center of mass)
	private RVec3 _position = RVec3.Zero();

	// Current rotation (of the base, not of the center of mass)
	private Quat _rotation = Quat.Identity();

	// Current linear velocity
	private Vec3 _linearVelocity = Vec3.Zero();

	// List of contacts that were active in the last frame
	private readonly List<CharacterContact> _activeContacts = new();

	// Remembers how often we called StartTrackingContactChanges
	private int _trackingContactChanges = 0;

	// View from a contact listener perspective on which contacts have been added/removed
	private struct ListenerContactValue
	{
		public ListenerContactValue() { }

		public ListenerContactValue(in CharacterContactSettings settings) { Settings = settings; }

		public CharacterContactSettings Settings = new();
		public int Count = 0;
	}

	private readonly UnorderedMap<CharacterContactKey, ListenerContactValue> _listenerContacts = new();

	// Remembers the delta time of the last update
	private float _lastDeltaTime = 1.0f / 60.0f;

	// Remember if we exceeded the maximum number of hits and had to remove similar contacts
	private bool _maxHitsExceeded = false;

	// User data, can be used for anything by the application
	private ulong _userData = 0;

	// The inner rigid body that proxies the character in the world
	private BodyID _innerBodyID = new();
}
