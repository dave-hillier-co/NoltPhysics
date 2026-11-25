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
	public CharacterSettings(CharacterSettings inRHS) : base(inRHS)
	{
		mLayer = inRHS.mLayer;
		mMass = inRHS.mMass;
		mFriction = inRHS.mFriction;
		mGravityFactor = inRHS.mGravityFactor;
		mAllowedDOFs = inRHS.mAllowedDOFs;
	}

	// PORT-TODO(other): operator = (const CharacterSettings &) = default; C# assignment on a class copies the reference, not the fields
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
	public Character(CharacterSettings inSettings, RVec3Arg inPosition, QuatArg inRotation, uint64 inUserData, PhysicsSystem inSystem) :
		base(inSettings, inSystem)
	{
		mLayer = inSettings.mLayer;

		// Construct rigid body
		BodyCreationSettings settings = new BodyCreationSettings(mShape, inPosition, inRotation, EMotionType.Dynamic, mLayer);
		settings.mAllowedDOFs = inSettings.mAllowedDOFs;
		settings.mEnhancedInternalEdgeRemoval = inSettings.mEnhancedInternalEdgeRemoval;
		settings.mOverrideMassProperties = EOverrideMassProperties.MassAndInertiaProvided;
		settings.mMassPropertiesOverride.mMass = inSettings.mMass;
		settings.mFriction = inSettings.mFriction;
		settings.mGravityFactor = inSettings.mGravityFactor;
		settings.mUserData = inUserData;
		Body? body = mSystem.GetBodyInterface().CreateBody(settings);
		if (body != null)
			mBodyID = body.GetID();
	}

	/// <summary>
	/// Destructor
	/// </summary>
	// PORT-TODO(destructor): C++ virtual destructor with a body; now Dispose() on IDisposable
	public void Dispose()
	{
		// Destroy the body
		mSystem.GetBodyInterface().DestroyBody(mBodyID);
	}

	/// <summary>
	/// Add bodies and constraints to the system and optionally activate the bodies
	/// </summary>
	public void AddToPhysicsSystem(EActivation inActivationMode = EActivation.Activate, bool inLockBodies = true)
	{
		sCharacterGetBodyInterface(mSystem, inLockBodies).AddBody(mBodyID, inActivationMode);
	}

	/// <summary>
	/// Remove bodies and constraints from the system
	/// </summary>
	public void RemoveFromPhysicsSystem(bool inLockBodies = true)
	{
		sCharacterGetBodyInterface(mSystem, inLockBodies).RemoveBody(mBodyID);
	}

	/// <summary>
	/// Wake up the character
	/// </summary>
	public void Activate(bool inLockBodies = true)
	{
		sCharacterGetBodyInterface(mSystem, inLockBodies).ActivateBody(mBodyID);
	}

	// Collector that finds the hit with the normal that is the most 'up' (local class of PostSimulation, hoisted)
	private class PostSimulation_MyCollector : CollideShapeCollector
	{
		// Constructor
		public PostSimulation_MyCollector(Vec3Arg inUp, RVec3 inBaseOffset) { mBaseOffset = inBaseOffset; mUp = inUp; }

		// See: CollectorType::AddHit
		public override void AddHit(in CollideShapeResult inResult)
		{
			Vec3 normal = -inResult.mPenetrationAxis.Normalized();
			float dot = normal.Dot(mUp);
			if (dot > mBestDot) // Find the hit that is most aligned with the up vector
			{
				mGroundBodyID = inResult.mBodyID2;
				mGroundBodySubShapeID = inResult.mSubShapeID2;
				mGroundPosition = mBaseOffset + inResult.mContactPointOn2;
				mGroundNormal = normal;
				mBestDot = dot;
			}
		}

		public BodyID mGroundBodyID;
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
	public void PostSimulation(float inMaxSeparationDistance, bool inLockBodies = true)
	{
		// Get character position, rotation and velocity
		RVec3 char_pos = new RVec3();
		Quat char_rot = new Quat();
		Vec3 char_vel = new Vec3();
		{
			using var lock = new BodyLockRead(sCharacterGetBodyLockInterface(mSystem, inLockBodies), mBodyID);
			if (!lock.Succeeded())
				return;
			Body body = lock.GetBody();
			char_pos = body.GetPosition();
			char_rot = body.GetRotation();
			char_vel = body.GetLinearVelocity();
		}

		// Collide shape
		PostSimulation_MyCollector collector = new PostSimulation_MyCollector(mUp, char_pos);
		// PORT-TODO(type): the collector is a derived CollideShapeCollector passed by reference; C# ref needs the exact parameter type
		CheckCollision(char_pos, char_rot, char_vel, inMaxSeparationDistance, mShape, char_pos, ref collector, inLockBodies);

		// Copy results
		mGroundBodyID = collector.mGroundBodyID;
		mGroundBodySubShapeID = collector.mGroundBodySubShapeID;
		mGroundPosition = collector.mGroundPosition;
		mGroundNormal = collector.mGroundNormal;

		// Get additional data from body
		{
			using var lock = new BodyLockRead(sCharacterGetBodyLockInterface(mSystem, inLockBodies), mGroundBodyID);
			if (lock.Succeeded())
			{
				Body body = lock.GetBody();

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
	public void SetLinearAndAngularVelocity(Vec3Arg inLinearVelocity, Vec3Arg inAngularVelocity, bool inLockBodies = true)
	{
		sCharacterGetBodyInterface(mSystem, inLockBodies).SetLinearAndAngularVelocity(mBodyID, inLinearVelocity, inAngularVelocity);
	}

	/// <summary>
	/// Get the linear velocity of the character (m / s)
	/// </summary>
	public Vec3 GetLinearVelocity(bool inLockBodies = true)
	{
		return sCharacterGetBodyInterface(mSystem, inLockBodies).GetLinearVelocity(mBodyID);
	}

	/// <summary>
	/// Set the linear velocity of the character (m / s)
	/// </summary>
	public void SetLinearVelocity(Vec3Arg inLinearVelocity, bool inLockBodies = true)
	{
		sCharacterGetBodyInterface(mSystem, inLockBodies).SetLinearVelocity(mBodyID, inLinearVelocity);
	}

	/// <summary>
	/// Add world space linear velocity to current velocity (m / s)
	/// </summary>
	public void AddLinearVelocity(Vec3Arg inLinearVelocity, bool inLockBodies = true)
	{
		sCharacterGetBodyInterface(mSystem, inLockBodies).AddLinearVelocity(mBodyID, inLinearVelocity);
	}

	/// <summary>
	/// Add impulse to the center of mass of the character
	/// </summary>
	public void AddImpulse(Vec3Arg inImpulse, bool inLockBodies = true)
	{
		sCharacterGetBodyInterface(mSystem, inLockBodies).AddImpulse(mBodyID, inImpulse);
	}

	/// <summary>
	/// Get the body associated with this character
	/// </summary>
	public BodyID GetBodyID() { return mBodyID; }

	/// <summary>
	/// Get position / rotation of the body
	/// </summary>
	public void GetPositionAndRotation(out RVec3 outPosition, out Quat outRotation, bool inLockBodies = true)
	{
		sCharacterGetBodyInterface(mSystem, inLockBodies).GetPositionAndRotation(mBodyID, outPosition, outRotation);
	}

	/// <summary>
	/// Set the position / rotation of the body, optionally activating it.
	/// </summary>
	public void SetPositionAndRotation(RVec3Arg inPosition, QuatArg inRotation, EActivation inActivationMode = EActivation.Activate, bool inLockBodies = true)
	{
		sCharacterGetBodyInterface(mSystem, inLockBodies).SetPositionAndRotation(mBodyID, inPosition, inRotation, inActivationMode);
	}

	/// <summary>
	/// Get the position of the character
	/// </summary>
	public RVec3 GetPosition(bool inLockBodies = true)
	{
		return sCharacterGetBodyInterface(mSystem, inLockBodies).GetPosition(mBodyID);
	}

	/// <summary>
	/// Set the position of the character, optionally activating it.
	/// </summary>
	public void SetPosition(RVec3Arg inPosition, EActivation inActivationMode = EActivation.Activate, bool inLockBodies = true)
	{
		sCharacterGetBodyInterface(mSystem, inLockBodies).SetPosition(mBodyID, inPosition, inActivationMode);
	}

	/// <summary>
	/// Get the rotation of the character
	/// </summary>
	public Quat GetRotation(bool inLockBodies = true)
	{
		return sCharacterGetBodyInterface(mSystem, inLockBodies).GetRotation(mBodyID);
	}

	/// <summary>
	/// Set the rotation of the character, optionally activating it.
	/// </summary>
	public void SetRotation(QuatArg inRotation, EActivation inActivationMode = EActivation.Activate, bool inLockBodies = true)
	{
		sCharacterGetBodyInterface(mSystem, inLockBodies).SetRotation(mBodyID, inRotation, inActivationMode);
	}

	/// <summary>
	/// Position of the center of mass of the underlying rigid body
	/// </summary>
	public RVec3 GetCenterOfMassPosition(bool inLockBodies = true)
	{
		return sCharacterGetBodyInterface(mSystem, inLockBodies).GetCenterOfMassPosition(mBodyID);
	}

	/// <summary>
	/// Calculate the world transform of the character
	/// </summary>
	public RMat44 GetWorldTransform(bool inLockBodies = true)
	{
		return sCharacterGetBodyInterface(mSystem, inLockBodies).GetWorldTransform(mBodyID);
	}

	/// <summary>
	/// Get the layer of the character
	/// </summary>
	public ObjectLayer GetLayer() { return mLayer; }

	/// <summary>
	/// Update the layer of the character
	/// </summary>
	public void SetLayer(ObjectLayer inLayer, bool inLockBodies = true)
	{
		mLayer = inLayer;

		sCharacterGetBodyInterface(mSystem, inLockBodies).SetObjectLayer(mBodyID, inLayer);
	}

	// Collector that checks if there is anything in the way while switching to inShape (local class of SetShape, hoisted)
	private class SetShape_MyCollector : CollideShapeCollector
	{
		// Constructor
		public SetShape_MyCollector(float inMaxPenetrationDepth) { mMaxPenetrationDepth = inMaxPenetrationDepth; }

		// See: CollectorType::AddHit
		public override void AddHit(in CollideShapeResult inResult)
		{
			if (inResult.mPenetrationDepth > mMaxPenetrationDepth)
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
	public bool SetShape(Shape inShape, float inMaxPenetrationDepth, bool inLockBodies = true)
	{
		if (inMaxPenetrationDepth < FLT_MAX)
		{
			// Test if anything is in the way of switching
			RVec3 char_pos = GetPosition(inLockBodies);
			SetShape_MyCollector collector = new SetShape_MyCollector(inMaxPenetrationDepth);
			// PORT-TODO(type): the collector is a derived CollideShapeCollector passed by reference; C# ref needs the exact parameter type
			CheckCollision(inShape, 0.0f, char_pos, ref collector, inLockBodies);
			if (collector.mHadCollision)
				return false;
		}

		// Switch the shape
		mShape = inShape;
		sCharacterGetBodyInterface(mSystem, inLockBodies).SetShape(mBodyID, mShape, false, EActivation.Activate);
		return true;
	}

	/// <summary>
	/// Get the transformed shape that represents the volume of the character, can be used for collision checks.
	/// </summary>
	public TransformedShape GetTransformedShape(bool inLockBodies = true)
	{
		return sCharacterGetBodyInterface(mSystem, inLockBodies).GetTransformedShape(mBodyID);
	}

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
	public void CheckCollision(RVec3Arg inPosition, QuatArg inRotation, Vec3Arg inMovementDirection, float inMaxSeparationDistance, Shape inShape, RVec3Arg inBaseOffset, ref CollideShapeCollector ioCollector, bool inLockBodies = true)
	{
		// Calculate center of mass transform
		RMat44 center_of_mass = RMat44.sRotationTranslation(inRotation, inPosition).PreTranslated(inShape.GetCenterOfMass());

		CheckCollision(center_of_mass, inMovementDirection, inMaxSeparationDistance, inShape, inBaseOffset, ref ioCollector, inLockBodies);
	}

	/// <summary>
	/// Get the character settings that can recreate this character
	/// </summary>
	public CharacterSettings GetCharacterSettings(bool inLockBodies = true)
	{
		using var lock = new BodyLockRead(sCharacterGetBodyLockInterface(mSystem, inLockBodies), mBodyID);
		JPH.Assert(lock.Succeeded());
		Body body = lock.GetBody();

		CharacterSettings settings = new CharacterSettings();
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
		// PORT-TODO(other): inherited constructor of IgnoreSingleBodyFilter; signature taken from the call site
		public CheckCollision_CharacterBodyFilter(BodyID inBodyID) : base(inBodyID) { }

		public override bool ShouldCollideLocked(Body inBody)
		{
			return !inBody.IsSensor();
		}
	}

	/// <summary>
	/// Check collisions between inShape and the world using the center of mass transform
	/// </summary>
	private void CheckCollision(RMat44Arg inCenterOfMassTransform, Vec3Arg inMovementDirection, float inMaxSeparationDistance, Shape inShape, RVec3Arg inBaseOffset, ref CollideShapeCollector ioCollector, bool inLockBodies)
	{
		// Create query broadphase layer filter
		DefaultBroadPhaseLayerFilter broadphase_layer_filter = mSystem.GetDefaultBroadPhaseLayerFilter(mLayer);

		// Create query object layer filter
		DefaultObjectLayerFilter object_layer_filter = mSystem.GetDefaultLayerFilter(mLayer);

		CheckCollision_CharacterBodyFilter body_filter = new CheckCollision_CharacterBodyFilter(mBodyID);

		// Settings for collide shape
		CollideShapeSettings settings = new CollideShapeSettings();
		settings.mMaxSeparationDistance = inMaxSeparationDistance;
		settings.mActiveEdgeMode = EActiveEdgeMode.CollideOnlyWithActive;
		settings.mActiveEdgeMovementDirection = inMovementDirection;
		settings.mBackFaceMode = EBackFaceMode.IgnoreBackFaces;

		sCharacterGetNarrowPhaseQuery(mSystem, inLockBodies).CollideShape(inShape, Vec3.sOne(), inCenterOfMassTransform, settings, inBaseOffset, ioCollector, broadphase_layer_filter, object_layer_filter, body_filter);
	}

	/// <summary>
	/// Check collisions between inShape and the world using the current position / rotation of the character
	/// </summary>
	private void CheckCollision(Shape inShape, float inMaxSeparationDistance, RVec3Arg inBaseOffset, ref CollideShapeCollector ioCollector, bool inLockBodies)
	{
		// Determine position and velocity of body
		RMat44 query_transform = new RMat44();
		Vec3 velocity = new Vec3();
		{
			using var lock = new BodyLockRead(sCharacterGetBodyLockInterface(mSystem, inLockBodies), mBodyID);
			if (!lock.Succeeded())
				return;

			Body body = lock.GetBody();

			// Correct the center of mass transform for the difference between the old and new center of mass shape
			query_transform = body.GetCenterOfMassTransform().PreTranslated(inShape.GetCenterOfMass() - mShape.GetCenterOfMass());
			velocity = body.GetLinearVelocity();
		}

		CheckCollision(query_transform, velocity, inMaxSeparationDistance, inShape, inBaseOffset, ref ioCollector, inLockBodies);
	}

	/// <summary>
	/// The body of this character
	/// </summary>
	private BodyID mBodyID;

	/// <summary>
	/// The layer the body is in
	/// </summary>
	private ObjectLayer mLayer;

	// Static helpers from the source file, private to the unit
	private static BodyLockInterface sCharacterGetBodyLockInterface(PhysicsSystem inSystem, bool inLockBodies)
	{
		return inLockBodies ? (BodyLockInterface)inSystem.GetBodyLockInterface() : (BodyLockInterface)inSystem.GetBodyLockInterfaceNoLock();
	}

	private static BodyInterface sCharacterGetBodyInterface(PhysicsSystem inSystem, bool inLockBodies)
	{
		return inLockBodies ? inSystem.GetBodyInterface() : inSystem.GetBodyInterfaceNoLock();
	}

	private static NarrowPhaseQuery sCharacterGetNarrowPhaseQuery(PhysicsSystem inSystem, bool inLockBodies)
	{
		return inLockBodies ? inSystem.GetNarrowPhaseQuery() : inSystem.GetNarrowPhaseQueryNoLock();
	}
}
