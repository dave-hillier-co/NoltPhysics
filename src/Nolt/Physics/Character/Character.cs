// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Contains the configuration of a character
/// </summary>
public class CharacterSettings : CharacterBaseSettings
{
	/// <summary>
	/// Constructor
	/// </summary>
	// Default constructor: the memberwise copy constructor below suppresses the implicit one
	public CharacterSettings() { }

	// Memberwise copy constructor (source: CharacterSettings(const CharacterSettings &) = default)
	public CharacterSettings(CharacterSettings rhs) : base(rhs)
	{
		mLayer = rhs.mLayer;
		mMass = rhs.mMass;
		mFriction = rhs.mFriction;
		mGravityFactor = rhs.mGravityFactor;
		mAllowedDOFs = rhs.mAllowedDOFs;
	}

	// CharacterSettings &operator = (const CharacterSettings &) = default;

	/// <summary>
	/// Layer that this character will be added to
	/// </summary>
	public ObjectLayer mLayer = 0;

	/// <summary>
	/// Mass of the character
	/// </summary>
	public float mMass = 80.0f;

	/// <summary>
	/// Friction for the character
	/// </summary>
	public float mFriction = 0.2f;

	/// <summary>
	/// Value to multiply gravity with for this character
	/// </summary>
	public float mGravityFactor = 1.0f;

	/// <summary>
	/// Allowed degrees of freedom for this character
	/// </summary>
	public EAllowedDOFs mAllowedDOFs = EAllowedDOFs.TranslationX | EAllowedDOFs.TranslationY | EAllowedDOFs.TranslationZ;
}

/// <summary>
/// Runtime character object.
/// This object usually represents the player or a humanoid AI. It uses a single rigid body,
/// usually with a capsule shape to simulate movement and collision for the character.
/// The character is a keyframed object, the application controls it by setting the velocity.
/// </summary>
public class Character : CharacterBase, IDisposable
{
	/// <summary>
	/// Constructor
	/// @param inSettings The settings for the character
	/// @param inPosition Initial position for the character
	/// @param inRotation Initial rotation for the character (usually only around Y)
	/// @param inUserData Application specific value
	/// @param inSystem Physics system that this character will be added to later
	/// </summary>
	public Character(CharacterSettings inSettings, RVec3Arg position, QuatArg rotation, uint64 userData, PhysicsSystem system) :
		base(inSettings, system)
	{
		mLayer = inSettings.mLayer;

		// Construct rigid body
		BodyCreationSettings settings = new(mShape, position, rotation, EMotionType.Dynamic, mLayer);
		settings.mAllowedDOFs = inSettings.mAllowedDOFs;
		settings.mEnhancedInternalEdgeRemoval = inSettings.mEnhancedInternalEdgeRemoval;
		settings.mOverrideMassProperties = EOverrideMassProperties.MassAndInertiaProvided;
		settings.mMassPropertiesOverride.mMass = inSettings.mMass;
		settings.mFriction = inSettings.mFriction;
		settings.mGravityFactor = inSettings.mGravityFactor;
		settings.mUserData = userData;
		Body? body = mSystem.GetBodyInterface().CreateBody(settings);
		if (body != null)
			mBodyID = body.GetID();
	}

	/// <summary>
	/// Destructor
	/// </summary>
	public void Dispose() =>
		// Destroy the body
		mSystem.GetBodyInterface().DestroyBody(mBodyID);

	/// <summary>
	/// Add bodies and constraints to the system and optionally activate the bodies
	/// </summary>
	public void AddToPhysicsSystem(EActivation activationMode = EActivation.Activate, bool lockBodies = true) => sCharacterGetBodyInterface(mSystem, lockBodies).AddBody(mBodyID, activationMode);

	/// <summary>
	/// Remove bodies and constraints from the system
	/// </summary>
	public void RemoveFromPhysicsSystem(bool lockBodies = true) => sCharacterGetBodyInterface(mSystem, lockBodies).RemoveBody(mBodyID);

	/// <summary>
	/// Wake up the character
	/// </summary>
	public void Activate(bool lockBodies = true) => sCharacterGetBodyInterface(mSystem, lockBodies).ActivateBody(mBodyID);

	// Collector that finds the hit with the normal that is the most 'up' (local class of PostSimulation, hoisted)
	private class PostSimulation_MyCollector : CollideShapeCollector
	{
		// Constructor
		public PostSimulation_MyCollector(Vec3Arg up, RVec3 baseOffset) { mBaseOffset = baseOffset; mUp = up; }

		// See: CollectorType::AddHit
		public override void AddHit(in CollideShapeResult result)
		{
			Vec3 normal = -result.mPenetrationAxis.Normalized();
			float dot = normal.Dot(mUp);
			if (dot > mBestDot) // Find the hit that is most aligned with the up vector
			{
				mGroundBodyID = result.mBodyID2;
				mGroundBodySubShapeID = result.mSubShapeID2;
				mGroundPosition = mBaseOffset + result.mContactPointOn2;
				mGroundNormal = normal;
				mBestDot = dot;
			}
		}

		public BodyID mGroundBodyID = new();
		public SubShapeID mGroundBodySubShapeID;
		public RVec3 mGroundPosition = RVec3.sZero();
		public Vec3 mGroundNormal = Vec3.sZero();

		private RVec3 mBaseOffset;
		private Vec3 mUp;
		private float mBestDot = -FLT_MAX;
	}

	/// <summary>
	/// Needs to be called after every PhysicsSystem::Update
	/// @param inMaxSeparationDistance Max distance between the floor and the character to still consider the character standing on the floor
	/// @param inLockBodies If the collision query should use the locking body interface (true) or the non locking body interface (false)
	/// </summary>
	public void PostSimulation(float maxSeparationDistance, bool lockBodies = true)
	{
		// Get character position, rotation and velocity
		RVec3 char_pos = new();
		Quat char_rot = new();
		Vec3 char_vel = new();
		{
			using var @lock = new BodyLockRead(sCharacterGetBodyLockInterface(mSystem, lockBodies), mBodyID);
			if (!@lock.Succeeded())
				return;
			Body body = @lock.GetBody();
			char_pos = body.GetPosition();
			char_rot = body.GetRotation();
			char_vel = body.GetLinearVelocity();
		}

		// Collide shape
		PostSimulation_MyCollector collector = new(mUp, char_pos);
		CheckCollision(char_pos, char_rot, char_vel, maxSeparationDistance, mShape, char_pos, collector, lockBodies);

		// Copy results
		mGroundBodyID = collector.mGroundBodyID;
		mGroundBodySubShapeID = collector.mGroundBodySubShapeID;
		mGroundPosition = collector.mGroundPosition;
		mGroundNormal = collector.mGroundNormal;

		// Get additional data from body
		{
			using var @lock = new BodyLockRead(sCharacterGetBodyLockInterface(mSystem, lockBodies), mGroundBodyID);
			if (@lock.Succeeded())
			{
				Body body = @lock.GetBody();

				// Update ground state
				RMat44 inv_transform = RMat44.sInverseRotationTranslation(char_rot, char_pos);
				if (mSupportingVolume.SignedDistance((Vec3)(inv_transform * mGroundPosition)) > 0.0f)
					mGroundState = EGroundState.NotSupported;
				else if (IsSlopeTooSteep(mGroundNormal))
					mGroundState = EGroundState.OnSteepGround;
				else
					mGroundState = EGroundState.OnGround;

				// Copy other body properties
				mGroundMaterial = body.GetShape().GetMaterial(mGroundBodySubShapeID);
				mGroundVelocity = body.GetPointVelocity(mGroundPosition);
				mGroundUserData = body.GetUserData();
			}
			else
			{
				mGroundState = EGroundState.InAir;
				mGroundMaterial = PhysicsMaterial.sDefault;
				mGroundVelocity = Vec3.sZero();
				mGroundUserData = 0;
			}
		}
	}

	/// <summary>
	/// Control the velocity of the character
	/// </summary>
	public void SetLinearAndAngularVelocity(Vec3Arg linearVelocity, Vec3Arg angularVelocity, bool lockBodies = true) => sCharacterGetBodyInterface(mSystem, lockBodies).SetLinearAndAngularVelocity(mBodyID, linearVelocity, angularVelocity);

	/// <summary>
	/// Get the linear velocity of the character (m / s)
	/// </summary>
	public Vec3 GetLinearVelocity(bool lockBodies = true) => sCharacterGetBodyInterface(mSystem, lockBodies).GetLinearVelocity(mBodyID);

	/// <summary>
	/// Set the linear velocity of the character (m / s)
	/// </summary>
	public void SetLinearVelocity(Vec3Arg linearVelocity, bool lockBodies = true) => sCharacterGetBodyInterface(mSystem, lockBodies).SetLinearVelocity(mBodyID, linearVelocity);

	/// <summary>
	/// Add world space linear velocity to current velocity (m / s)
	/// </summary>
	public void AddLinearVelocity(Vec3Arg linearVelocity, bool lockBodies = true) => sCharacterGetBodyInterface(mSystem, lockBodies).AddLinearVelocity(mBodyID, linearVelocity);

	/// <summary>
	/// Add impulse to the center of mass of the character
	/// </summary>
	public void AddImpulse(Vec3Arg impulse, bool lockBodies = true) => sCharacterGetBodyInterface(mSystem, lockBodies).AddImpulse(mBodyID, impulse);

	/// <summary>
	/// Get the body associated with this character
	/// </summary>
	public BodyID GetBodyID() => mBodyID;

	/// <summary>
	/// Get position / rotation of the body
	/// </summary>
	public void GetPositionAndRotation(out RVec3 position, out Quat rotation, bool lockBodies = true) => sCharacterGetBodyInterface(mSystem, lockBodies).GetPositionAndRotation(mBodyID, out position, out rotation);

	/// <summary>
	/// Set the position / rotation of the body, optionally activating it.
	/// </summary>
	public void SetPositionAndRotation(RVec3Arg position, QuatArg rotation, EActivation activationMode = EActivation.Activate, bool lockBodies = true) => sCharacterGetBodyInterface(mSystem, lockBodies).SetPositionAndRotation(mBodyID, position, rotation, activationMode);

	/// <summary>
	/// Get the position of the character
	/// </summary>
	public RVec3 GetPosition(bool lockBodies = true) => sCharacterGetBodyInterface(mSystem, lockBodies).GetPosition(mBodyID);

	/// <summary>
	/// Set the position of the character, optionally activating it.
	/// </summary>
	public void SetPosition(RVec3Arg position, EActivation activationMode = EActivation.Activate, bool lockBodies = true) => sCharacterGetBodyInterface(mSystem, lockBodies).SetPosition(mBodyID, position, activationMode);

	/// <summary>
	/// Get the rotation of the character
	/// </summary>
	public Quat GetRotation(bool lockBodies = true) => sCharacterGetBodyInterface(mSystem, lockBodies).GetRotation(mBodyID);

	/// <summary>
	/// Set the rotation of the character, optionally activating it.
	/// </summary>
	public void SetRotation(QuatArg rotation, EActivation activationMode = EActivation.Activate, bool lockBodies = true) => sCharacterGetBodyInterface(mSystem, lockBodies).SetRotation(mBodyID, rotation, activationMode);

	/// <summary>
	/// Position of the center of mass of the underlying rigid body
	/// </summary>
	public RVec3 GetCenterOfMassPosition(bool lockBodies = true) => sCharacterGetBodyInterface(mSystem, lockBodies).GetCenterOfMassPosition(mBodyID);

	/// <summary>
	/// Calculate the world transform of the character
	/// </summary>
	public RMat44 GetWorldTransform(bool lockBodies = true) => sCharacterGetBodyInterface(mSystem, lockBodies).GetWorldTransform(mBodyID);

	/// <summary>
	/// Get the layer of the character
	/// </summary>
	public ObjectLayer GetLayer() => mLayer;

	/// <summary>
	/// Update the layer of the character
	/// </summary>
	public void SetLayer(ObjectLayer layer, bool lockBodies = true)
	{
		mLayer = layer;

		sCharacterGetBodyInterface(mSystem, lockBodies).SetObjectLayer(mBodyID, layer);
	}

	// Collector that checks if there is anything in the way while switching to inShape (local class of SetShape, hoisted)
	private class SetShape_MyCollector : CollideShapeCollector
	{
		// Constructor
		public SetShape_MyCollector(float maxPenetrationDepth) { mMaxPenetrationDepth = maxPenetrationDepth; }

		// See: CollectorType::AddHit
		public override void AddHit(in CollideShapeResult result)
		{
			if (result.mPenetrationDepth > mMaxPenetrationDepth)
			{
				mHadCollision = true;
				ForceEarlyOut();
			}
		}

		public float mMaxPenetrationDepth;
		public bool mHadCollision = false;
	}

	/// <summary>
	/// Switch the shape of the character (e.g. for stance). When inMaxPenetrationDepth is not FLT_MAX, it checks
	/// if the new shape collides before switching shape. Returns true if the switch succeeded.
	/// </summary>
	public bool SetShape(Shape shape, float maxPenetrationDepth, bool lockBodies = true)
	{
		if (maxPenetrationDepth < FLT_MAX)
		{
			// Test if anything is in the way of switching
			RVec3 char_pos = GetPosition(lockBodies);
			SetShape_MyCollector collector = new(maxPenetrationDepth);
			CheckCollision(shape, 0.0f, char_pos, collector, lockBodies);
			if (collector.mHadCollision)
				return false;
		}

		// Switch the shape
		mShape = shape;
		sCharacterGetBodyInterface(mSystem, lockBodies).SetShape(mBodyID, mShape, false, EActivation.Activate);
		return true;
	}

	/// <summary>
	/// Get the transformed shape that represents the volume of the character, can be used for collision checks.
	/// </summary>
	public TransformedShape GetTransformedShape(bool lockBodies = true) => sCharacterGetBodyInterface(mSystem, lockBodies).GetTransformedShape(mBodyID);

	/// <summary>
	/// @brief Get all contacts for the character at a particular location
	/// @param inPosition Position to test.
	/// @param inRotation Rotation at which to test the shape.
	/// @param inMovementDirection A hint in which direction the character is moving, will be used to calculate a proper normal.
	/// @param inMaxSeparationDistance How much distance around the character you want to report contacts in (can be 0 to match the character exactly).
	/// @param inShape Shape to test collision with.
	/// @param inBaseOffset All hit results will be returned relative to this offset, can be zero to get results in world position, but when you're testing far from the origin you get better precision by picking a position that's closer e.g. GetPosition() since floats are most accurate near the origin
	/// @param ioCollector Collision collector that receives the collision results.
	/// @param inLockBodies If the collision query should use the locking body interface (true) or the non locking body interface (false)
	/// </summary>
	public void CheckCollision(RVec3Arg position, QuatArg rotation, Vec3Arg movementDirection, float maxSeparationDistance, Shape shape, RVec3Arg baseOffset, CollideShapeCollector collector, bool lockBodies = true)
	{
		// Calculate center of mass transform
		RMat44 center_of_mass = RMat44.sRotationTranslation(rotation, position).PreTranslated(shape.GetCenterOfMass());

		CheckCollision(center_of_mass, movementDirection, maxSeparationDistance, shape, baseOffset, collector, lockBodies);
	}

	/// <summary>
	/// Get the character settings that can recreate this character
	/// </summary>
	public CharacterSettings GetCharacterSettings(bool lockBodies = true)
	{
		using var @lock = new BodyLockRead(sCharacterGetBodyLockInterface(mSystem, lockBodies), mBodyID);
		JPH.Assert(@lock.Succeeded());
		Body body = @lock.GetBody();

		CharacterSettings settings = new();
		settings.mUp = mUp;
		settings.mSupportingVolume = mSupportingVolume;
		settings.mMaxSlopeAngle = ACos(mCosMaxSlopeAngle);
		settings.mEnhancedInternalEdgeRemoval = body.GetEnhancedInternalEdgeRemoval();
		settings.mShape = mShape;
		settings.mLayer = mLayer;
		MotionProperties mp = body.GetMotionProperties();
		settings.mMass = 1.0f / mp.GetInverseMass();
		settings.mFriction = body.GetFriction();
		settings.mGravityFactor = mp.GetGravityFactor();
		settings.mAllowedDOFs = mp.GetAllowedDOFs();
		return settings;
	}

	// Ignore sensors and my own body (local class of CheckCollision, hoisted)
	private class CheckCollision_CharacterBodyFilter : IgnoreSingleBodyFilter
	{
		public CheckCollision_CharacterBodyFilter(in BodyID bodyID) : base(bodyID) { }

		public override bool ShouldCollideLocked(Body body) => !body.IsSensor();
	}

	/// <summary>
	/// Check collisions between inShape and the world using the center of mass transform
	/// </summary>
	private void CheckCollision(RMat44Arg centerOfMassTransform, Vec3Arg movementDirection, float maxSeparationDistance, Shape shape, RVec3Arg baseOffset, CollideShapeCollector collector, bool lockBodies)
	{
		// Create query broadphase layer filter
		DefaultBroadPhaseLayerFilter broadphase_layer_filter = mSystem.GetDefaultBroadPhaseLayerFilter(mLayer);

		// Create query object layer filter
		DefaultObjectLayerFilter object_layer_filter = mSystem.GetDefaultLayerFilter(mLayer);

		CheckCollision_CharacterBodyFilter body_filter = new(mBodyID);

		// Settings for collide shape
		CollideShapeSettings settings = new();
		settings.mMaxSeparationDistance = maxSeparationDistance;
		settings.mActiveEdgeMode = EActiveEdgeMode.CollideOnlyWithActive;
		settings.mActiveEdgeMovementDirection = movementDirection;
		settings.mBackFaceMode = EBackFaceMode.IgnoreBackFaces;

		sCharacterGetNarrowPhaseQuery(mSystem, lockBodies).CollideShape(shape, Vec3.sOne(), centerOfMassTransform, settings, baseOffset, collector, broadphase_layer_filter, object_layer_filter, body_filter);
	}

	/// <summary>
	/// Check collisions between inShape and the world using the current position / rotation of the character
	/// </summary>
	private void CheckCollision(Shape shape, float maxSeparationDistance, RVec3Arg baseOffset, CollideShapeCollector collector, bool lockBodies)
	{
		// Determine position and velocity of body
		RMat44 query_transform = new();
		Vec3 velocity = new();
		{
			using var @lock = new BodyLockRead(sCharacterGetBodyLockInterface(mSystem, lockBodies), mBodyID);
			if (!@lock.Succeeded())
				return;

			Body body = @lock.GetBody();

			// Correct the center of mass transform for the difference between the old and new center of mass shape
			query_transform = body.GetCenterOfMassTransform().PreTranslated(shape.GetCenterOfMass() - mShape.GetCenterOfMass());
			velocity = body.GetLinearVelocity();
		}

		CheckCollision(query_transform, velocity, maxSeparationDistance, shape, baseOffset, collector, lockBodies);
	}

	/// <summary>
	/// The body of this character
	/// </summary>
	private BodyID mBodyID = new();

	/// <summary>
	/// The layer the body is in
	/// </summary>
	private ObjectLayer mLayer;

	// Static helpers from the source file, private to the unit
	private static BodyLockInterface sCharacterGetBodyLockInterface(PhysicsSystem system, bool lockBodies) => lockBodies ? (BodyLockInterface)system.GetBodyLockInterface() : (BodyLockInterface)system.GetBodyLockInterfaceNoLock();

	private static BodyInterface sCharacterGetBodyInterface(PhysicsSystem system, bool lockBodies) => lockBodies ? system.GetBodyInterface() : system.GetBodyInterfaceNoLock();

	private static NarrowPhaseQuery sCharacterGetNarrowPhaseQuery(PhysicsSystem system, bool lockBodies) => lockBodies ? system.GetNarrowPhaseQuery() : system.GetNarrowPhaseQueryNoLock();
}
