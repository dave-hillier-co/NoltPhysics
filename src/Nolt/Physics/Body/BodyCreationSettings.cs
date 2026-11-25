// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Enum used in BodyCreationSettings to indicate how mass and inertia should be calculated
/// </summary>
public enum EOverrideMassProperties : uint8
{
	/// <summary>
	/// Tells the system to calculate the mass and inertia based on density
	/// </summary>
	CalculateMassAndInertia,

	/// <summary>
	/// Tells the system to take the mass from mMassPropertiesOverride and to calculate the inertia based on density of the shapes and to scale it to the provided mass
	/// </summary>
	CalculateInertia,

	/// <summary>
	/// Tells the system to take the mass and inertia from mMassPropertiesOverride
	/// </summary>
	MassAndInertiaProvided
}

/// <summary>
/// Settings for constructing a rigid body
/// </summary>
public class BodyCreationSettings
{
	/// <summary>
	/// Constructor
	/// </summary>
	public BodyCreationSettings() { }

	public BodyCreationSettings(ShapeSettings? inShape, RVec3Arg inPosition, QuatArg inRotation, EMotionType inMotionType, ObjectLayer inObjectLayer)
	{
		mPosition = inPosition;
		mRotation = inRotation;
		mObjectLayer = inObjectLayer;
		mMotionType = inMotionType;
		mShape = inShape;
	}

	public BodyCreationSettings(Shape? inShape, RVec3Arg inPosition, QuatArg inRotation, EMotionType inMotionType, ObjectLayer inObjectLayer)
	{
		mPosition = inPosition;
		mRotation = inRotation;
		mObjectLayer = inObjectLayer;
		mMotionType = inMotionType;
		mShapePtr = inShape;
	}

	/// <summary>
	/// Memberwise copy (the implicit C++ copy constructor)
	/// </summary>
	public BodyCreationSettings(BodyCreationSettings inRHS)
	{
		mPosition = inRHS.mPosition;
		mRotation = inRHS.mRotation;
		mLinearVelocity = inRHS.mLinearVelocity;
		mAngularVelocity = inRHS.mAngularVelocity;
		mUserData = inRHS.mUserData;
		mObjectLayer = inRHS.mObjectLayer;
		mCollisionGroup = inRHS.mCollisionGroup;
		mMotionType = inRHS.mMotionType;
		mAllowedDOFs = inRHS.mAllowedDOFs;
		mAllowDynamicOrKinematic = inRHS.mAllowDynamicOrKinematic;
		mIsSensor = inRHS.mIsSensor;
		mCollideKinematicVsNonDynamic = inRHS.mCollideKinematicVsNonDynamic;
		mUseManifoldReduction = inRHS.mUseManifoldReduction;
		mApplyGyroscopicForce = inRHS.mApplyGyroscopicForce;
		mMotionQuality = inRHS.mMotionQuality;
		mEnhancedInternalEdgeRemoval = inRHS.mEnhancedInternalEdgeRemoval;
		mAllowSleeping = inRHS.mAllowSleeping;
		mFriction = inRHS.mFriction;
		mRestitution = inRHS.mRestitution;
		mLinearDamping = inRHS.mLinearDamping;
		mAngularDamping = inRHS.mAngularDamping;
		mMaxLinearVelocity = inRHS.mMaxLinearVelocity;
		mMaxAngularVelocity = inRHS.mMaxAngularVelocity;
		mGravityFactor = inRHS.mGravityFactor;
		mNumVelocityStepsOverride = inRHS.mNumVelocityStepsOverride;
		mNumPositionStepsOverride = inRHS.mNumPositionStepsOverride;
		mOverrideMassProperties = inRHS.mOverrideMassProperties;
		mInertiaMultiplier = inRHS.mInertiaMultiplier;
		mMassPropertiesOverride = inRHS.mMassPropertiesOverride;
		mShape = inRHS.mShape;
		mShapePtr = inRHS.mShapePtr;
	}

	/// <summary>
	/// Memberwise assignment (the implicit C++ copy assignment operator), for assigning into a derived class's base subobject
	/// </summary>
	public void CopyFrom(BodyCreationSettings inRHS)
	{
		mPosition = inRHS.mPosition;
		mRotation = inRHS.mRotation;
		mLinearVelocity = inRHS.mLinearVelocity;
		mAngularVelocity = inRHS.mAngularVelocity;
		mUserData = inRHS.mUserData;
		mObjectLayer = inRHS.mObjectLayer;
		mCollisionGroup = inRHS.mCollisionGroup;
		mMotionType = inRHS.mMotionType;
		mAllowedDOFs = inRHS.mAllowedDOFs;
		mAllowDynamicOrKinematic = inRHS.mAllowDynamicOrKinematic;
		mIsSensor = inRHS.mIsSensor;
		mCollideKinematicVsNonDynamic = inRHS.mCollideKinematicVsNonDynamic;
		mUseManifoldReduction = inRHS.mUseManifoldReduction;
		mApplyGyroscopicForce = inRHS.mApplyGyroscopicForce;
		mMotionQuality = inRHS.mMotionQuality;
		mEnhancedInternalEdgeRemoval = inRHS.mEnhancedInternalEdgeRemoval;
		mAllowSleeping = inRHS.mAllowSleeping;
		mFriction = inRHS.mFriction;
		mRestitution = inRHS.mRestitution;
		mLinearDamping = inRHS.mLinearDamping;
		mAngularDamping = inRHS.mAngularDamping;
		mMaxLinearVelocity = inRHS.mMaxLinearVelocity;
		mMaxAngularVelocity = inRHS.mMaxAngularVelocity;
		mGravityFactor = inRHS.mGravityFactor;
		mNumVelocityStepsOverride = inRHS.mNumVelocityStepsOverride;
		mNumPositionStepsOverride = inRHS.mNumPositionStepsOverride;
		mOverrideMassProperties = inRHS.mOverrideMassProperties;
		mInertiaMultiplier = inRHS.mInertiaMultiplier;
		mMassPropertiesOverride = inRHS.mMassPropertiesOverride;
		mShape = inRHS.mShape;
		mShapePtr = inRHS.mShapePtr;
	}

	/// <summary>
	/// Test if two BodyCreationSettings are equal
	/// </summary>
	public static bool operator ==(BodyCreationSettings inLHS, BodyCreationSettings inRHS)
	{
		return inLHS.mPosition == inRHS.mPosition
			&& inLHS.mRotation == inRHS.mRotation
			&& inLHS.mLinearVelocity == inRHS.mLinearVelocity
			&& inLHS.mAngularVelocity == inRHS.mAngularVelocity
			&& inLHS.mUserData == inRHS.mUserData
			&& inLHS.mObjectLayer == inRHS.mObjectLayer
			&& inLHS.mCollisionGroup == inRHS.mCollisionGroup
			&& inLHS.mMotionType == inRHS.mMotionType
			&& inLHS.mAllowedDOFs == inRHS.mAllowedDOFs
			&& inLHS.mAllowDynamicOrKinematic == inRHS.mAllowDynamicOrKinematic
			&& inLHS.mIsSensor == inRHS.mIsSensor
			&& inLHS.mCollideKinematicVsNonDynamic == inRHS.mCollideKinematicVsNonDynamic
			&& inLHS.mUseManifoldReduction == inRHS.mUseManifoldReduction
			&& inLHS.mApplyGyroscopicForce == inRHS.mApplyGyroscopicForce
			&& inLHS.mMotionQuality == inRHS.mMotionQuality
			&& inLHS.mEnhancedInternalEdgeRemoval == inRHS.mEnhancedInternalEdgeRemoval
			&& inLHS.mAllowSleeping == inRHS.mAllowSleeping
			&& inLHS.mFriction == inRHS.mFriction
			&& inLHS.mRestitution == inRHS.mRestitution
			&& inLHS.mLinearDamping == inRHS.mLinearDamping
			&& inLHS.mAngularDamping == inRHS.mAngularDamping
			&& inLHS.mMaxLinearVelocity == inRHS.mMaxLinearVelocity
			&& inLHS.mMaxAngularVelocity == inRHS.mMaxAngularVelocity
			&& inLHS.mGravityFactor == inRHS.mGravityFactor
			&& inLHS.mNumVelocityStepsOverride == inRHS.mNumVelocityStepsOverride
			&& inLHS.mNumPositionStepsOverride == inRHS.mNumPositionStepsOverride
			&& inLHS.mOverrideMassProperties == inRHS.mOverrideMassProperties
			&& inLHS.mInertiaMultiplier == inRHS.mInertiaMultiplier
			&& inLHS.mMassPropertiesOverride == inRHS.mMassPropertiesOverride
			&& inLHS.mShape == inRHS.mShape
			&& inLHS.mShapePtr == inRHS.mShapePtr;
	}

	/// <summary>
	/// Test if two BodyCreationSettings are not equal
	/// </summary>
	public static bool operator !=(BodyCreationSettings inLHS, BodyCreationSettings inRHS)
	{
		return !(inLHS == inRHS);
	}

	public override bool Equals(object? inObject)
	{
		return inObject is BodyCreationSettings other && this == other;
	}

	public override int GetHashCode()
	{
		throw new NotSupportedException();
	}

	/// <summary>
	/// Access to the shape settings object. This contains serializable (non-runtime optimized) information about the Shape.
	/// </summary>
	public ShapeSettings? GetShapeSettings()
	{
		return mShape;
	}

	public void SetShapeSettings(ShapeSettings? inShape)
	{
		mShape = inShape;
		mShapePtr = null;
	}

	/// <summary>
	/// Convert ShapeSettings object into a Shape object. This will free the ShapeSettings object and make the object ready for runtime. Serialization is no longer possible after this.
	/// </summary>
	public Result<Shape> ConvertShapeSettings()
	{
		// If we already have a shape, return it
		if (mShapePtr != null)
		{
			mShape = null;

			Result<Shape> existing_result = new Result<Shape>();
			existing_result.Set(mShapePtr);
			return existing_result;
		}

		// Check if we have shape settings
		if (mShape == null)
		{
			Result<Shape> error_result = new Result<Shape>();
			error_result.SetError("No shape present!");
			return error_result;
		}

		// Create the shape
		Result<Shape> result = mShape.Create();
		if (result.IsValid())
			mShapePtr = result.Get();
		mShape = null;
		return result;
	}

	/// <summary>
	/// Access to the run-time shape object. Will convert from ShapeSettings object if needed.
	/// </summary>
	public Shape? GetShape()
	{
		// If we already have a shape, return it
		if (mShapePtr != null)
			return mShapePtr;

		// Check if we have shape settings
		if (mShape == null)
			return null;

		// Create the shape
		Result<Shape> result = mShape.Create();
		if (result.IsValid())
			return result.Get();

		Trace("Error: %s", result.GetError());
		JPH.Assert(false, "An error occurred during shape creation. Use ConvertShapeSettings() to convert the shape and get the error!");
		return null;
	}

	public void SetShape(Shape? inShape)
	{
		mShapePtr = inShape;
		mShape = null;
	}

	/// <summary>
	/// Check if the mass properties of this body will be calculated (only relevant for kinematic or dynamic objects that need a MotionProperties object)
	/// </summary>
	public bool HasMassProperties()
	{
		return mAllowDynamicOrKinematic || mMotionType != EMotionType.Static;
	}

	/// <summary>
	/// Calculate (or return when overridden) the mass and inertia for this body
	/// </summary>
	public MassProperties GetMassProperties()
	{
		// Calculate mass properties
		MassProperties mass_properties = new MassProperties();
		switch (mOverrideMassProperties)
		{
		case EOverrideMassProperties.CalculateMassAndInertia:
			mass_properties = GetShape().GetMassProperties();
			mass_properties.mInertia *= mInertiaMultiplier;
			mass_properties.mInertia[3, 3] = 1.0f;
			break;
		case EOverrideMassProperties.CalculateInertia:
			mass_properties = GetShape().GetMassProperties();
			mass_properties.ScaleToMass(mMassPropertiesOverride.mMass);
			mass_properties.mInertia *= mInertiaMultiplier;
			mass_properties.mInertia[3, 3] = 1.0f;
			break;
		case EOverrideMassProperties.MassAndInertiaProvided:
			mass_properties = mMassPropertiesOverride;
			break;
		}
		return mass_properties;
	}

	/// <summary>
	/// Saves the state of this object in binary form to inStream. Doesn't store the shape nor the group filter.
	/// </summary>
	public void SaveBinaryState(StreamOut inStream)
	{
		inStream.Write(mPosition);
		inStream.Write(mRotation);
		inStream.Write(mLinearVelocity);
		inStream.Write(mAngularVelocity);
		mCollisionGroup.SaveBinaryState(inStream);
		inStream.Write(mObjectLayer);
		inStream.Write(mMotionType);
		inStream.Write(mAllowedDOFs);
		inStream.Write(mAllowDynamicOrKinematic);
		inStream.Write(mIsSensor);
		inStream.Write(mCollideKinematicVsNonDynamic);
		inStream.Write(mUseManifoldReduction);
		inStream.Write(mApplyGyroscopicForce);
		inStream.Write(mMotionQuality);
		inStream.Write(mEnhancedInternalEdgeRemoval);
		inStream.Write(mAllowSleeping);
		inStream.Write(mFriction);
		inStream.Write(mRestitution);
		inStream.Write(mLinearDamping);
		inStream.Write(mAngularDamping);
		inStream.Write(mMaxLinearVelocity);
		inStream.Write(mMaxAngularVelocity);
		inStream.Write(mGravityFactor);
		inStream.Write(mNumVelocityStepsOverride);
		inStream.Write(mNumPositionStepsOverride);
		inStream.Write(mOverrideMassProperties);
		inStream.Write(mInertiaMultiplier);
		mMassPropertiesOverride.SaveBinaryState(inStream);
	}

	/// <summary>
	/// Restore the state of this object from inStream. Doesn't restore the shape nor the group filter.
	/// </summary>
	public void RestoreBinaryState(StreamIn inStream)
	{
		inStream.Read(ref mPosition);
		inStream.Read(ref mRotation);
		inStream.Read(ref mLinearVelocity);
		inStream.Read(ref mAngularVelocity);
		mCollisionGroup.RestoreBinaryState(inStream);
		inStream.Read(ref mObjectLayer);
		inStream.Read(ref mMotionType);
		inStream.Read(ref mAllowedDOFs);
		inStream.Read(ref mAllowDynamicOrKinematic);
		inStream.Read(ref mIsSensor);
		inStream.Read(ref mCollideKinematicVsNonDynamic);
		inStream.Read(ref mUseManifoldReduction);
		inStream.Read(ref mApplyGyroscopicForce);
		inStream.Read(ref mMotionQuality);
		inStream.Read(ref mEnhancedInternalEdgeRemoval);
		inStream.Read(ref mAllowSleeping);
		inStream.Read(ref mFriction);
		inStream.Read(ref mRestitution);
		inStream.Read(ref mLinearDamping);
		inStream.Read(ref mAngularDamping);
		inStream.Read(ref mMaxLinearVelocity);
		inStream.Read(ref mMaxAngularVelocity);
		inStream.Read(ref mGravityFactor);
		inStream.Read(ref mNumVelocityStepsOverride);
		inStream.Read(ref mNumPositionStepsOverride);
		inStream.Read(ref mOverrideMassProperties);
		inStream.Read(ref mInertiaMultiplier);
		mMassPropertiesOverride.RestoreBinaryState(inStream);
	}

	// using GroupFilterToIDMap = StreamUtils::ObjectToIDMap<GroupFilter>;
	// using IDToGroupFilterMap = StreamUtils::IDToObjectMap<GroupFilter>;
	// using ShapeToIDMap = Shape::ShapeToIDMap;
	// using IDToShapeMap = Shape::IDToShapeMap;
	// using MaterialToIDMap = StreamUtils::ObjectToIDMap<PhysicsMaterial>;
	// using IDToMaterialMap = StreamUtils::IDToObjectMap<PhysicsMaterial>;

	/// <summary>
	/// Save body creation settings, its shape, materials and group filter. Pass in an empty map in ioShapeMap / ioMaterialMap / ioGroupFilterMap or reuse the same map while saving multiple shapes to the same stream in order to avoid writing duplicates.
	/// Pass nullptr to ioShapeMap and ioMaterial map to skip saving shapes
	/// Pass nullptr to ioGroupFilterMap to skip saving group filters
	/// </summary>
	public void SaveWithChildren(StreamOut inStream, Dictionary<Shape, uint32>? ioShapeMap, Dictionary<PhysicsMaterial, uint32>? ioMaterialMap, Dictionary<GroupFilter, uint32>? ioGroupFilterMap)
	{
		// Save creation settings
		SaveBinaryState(inStream);

		// Save shape
		if (ioShapeMap != null && ioMaterialMap != null)
			GetShape().SaveWithChildren(inStream, ref ioShapeMap, ref ioMaterialMap);
		else
			inStream.Write(~(uint32)0);

		// Save group filter
		StreamUtils.SaveObjectReference(inStream, mCollisionGroup.GetGroupFilter(), ioGroupFilterMap);
	}

	// using BCSResult = Result<BodyCreationSettings>;

	/// <summary>
	/// Restore body creation settings, its shape, materials and group filter. Pass in an empty map in ioShapeMap / ioMaterialMap / ioGroupFilterMap or reuse the same map while reading multiple shapes from the same stream in order to restore duplicates.
	/// </summary>
	public static Result<BodyCreationSettings> sRestoreWithChildren(StreamIn inStream, ref List<Shape> ioShapeMap, ref List<PhysicsMaterial> ioMaterialMap, ref List<GroupFilter> ioGroupFilterMap)
	{
		Result<BodyCreationSettings> result = new Result<BodyCreationSettings>();

		// Read creation settings
		BodyCreationSettings settings = new BodyCreationSettings();
		settings.RestoreBinaryState(inStream);
		if (inStream.IsEOF() || inStream.IsFailed())
		{
			result.SetError("Error reading body creation settings");
			return result;
		}

		// Read shape
		Result<Shape> shape_result = Shape.sRestoreWithChildren(inStream, ref ioShapeMap, ref ioMaterialMap);
		if (shape_result.HasError())
		{
			result.SetError(shape_result.GetError());
			return result;
		}
		settings.SetShape(shape_result.Get());

		// Read group filter
		Result<GroupFilter> gfresult = StreamUtils.RestoreObjectReference(inStream, ref ioGroupFilterMap);
		if (gfresult.HasError())
		{
			result.SetError(gfresult.GetError());
			return result;
		}
		settings.mCollisionGroup.SetGroupFilter(gfresult.Get());

		result.Set(settings);
		return result;
	}

	// @name Collision settings

	/// <summary>
	/// Position of the body (not of the center of mass)
	/// </summary>
	[Serialize(0)]
	public RVec3 mPosition = RVec3.sZero();

	/// <summary>
	/// Rotation of the body
	/// </summary>
	[Serialize(1)]
	public Quat mRotation = Quat.sIdentity();

	/// <summary>
	/// World space linear velocity of the center of mass (m/s)
	/// </summary>
	[Serialize(2)]
	public Vec3 mLinearVelocity = Vec3.sZero();

	/// <summary>
	/// World space angular velocity (rad/s)
	/// </summary>
	[Serialize(3)]
	public Vec3 mAngularVelocity = Vec3.sZero();

	/// <summary>
	/// User data value (can be used by application)
	/// </summary>
	[Serialize(4)]
	public uint64 mUserData = 0;

	/// <summary>
	/// The collision layer this body belongs to (determines if two objects can collide)
	/// </summary>
	[Serialize(7)]
	public ObjectLayer mObjectLayer = 0;

	/// <summary>
	/// The collision group this body belongs to (determines if two objects can collide)
	/// </summary>
	[Serialize(6)]
	public CollisionGroup mCollisionGroup = new CollisionGroup();

	// @name Simulation properties

	/// <summary>
	/// Motion type, determines if the object is static, dynamic or kinematic
	/// </summary>
	[Serialize(8)]
	public EMotionType mMotionType = EMotionType.Dynamic;

	/// <summary>
	/// Which degrees of freedom this body has (can be used to limit simulation to 2D)
	/// </summary>
	[Serialize(9)]
	public EAllowedDOFs mAllowedDOFs = EAllowedDOFs.All;

	/// <summary>
	/// When this body is created as static, this setting tells the system to create a MotionProperties object so that the object can be switched to kinematic or dynamic
	/// </summary>
	[Serialize(10)]
	public bool mAllowDynamicOrKinematic = false;

	/// <summary>
	/// If this body is a sensor. A sensor will receive collision callbacks, but will not cause any collision responses and can be used as a trigger volume. See description at Body::SetIsSensor.
	/// </summary>
	[Serialize(11)]
	public bool mIsSensor = false;

	/// <summary>
	/// If kinematic objects can generate contact points against other kinematic or static objects. See description at Body::SetCollideKinematicVsNonDynamic.
	/// </summary>
	[Serialize(12, "mSensorDetectsStatic")] // This is the old name to keep backwards compatibility
	public bool mCollideKinematicVsNonDynamic = false;

	/// <summary>
	/// If this body should use manifold reduction (see description at Body::SetUseManifoldReduction)
	/// </summary>
	[Serialize(13)]
	public bool mUseManifoldReduction = true;

	/// <summary>
	/// Set to indicate that the gyroscopic force should be applied to this body (aka Dzhanibekov effect, see https://en.wikipedia.org/wiki/Tennis_racket_theorem)
	/// </summary>
	[Serialize(14)]
	public bool mApplyGyroscopicForce = false;

	/// <summary>
	/// Motion quality, or how well it detects collisions when it has a high velocity
	/// </summary>
	[Serialize(15)]
	public EMotionQuality mMotionQuality = EMotionQuality.Discrete;

	/// <summary>
	/// Set to indicate that extra effort should be made to try to remove ghost contacts (collisions with internal edges of a mesh). This is more expensive but makes bodies move smoother over a mesh with convex edges.
	/// </summary>
	[Serialize(16)]
	public bool mEnhancedInternalEdgeRemoval = false;

	/// <summary>
	/// If this body can go to sleep or not
	/// </summary>
	[Serialize(17)]
	public bool mAllowSleeping = true;

	/// <summary>
	/// Friction of the body (dimensionless number, usually between 0 and 1, 0 = no friction, 1 = friction force equals force that presses the two bodies together). Note that bodies can have negative friction but the combined friction (see PhysicsSystem::SetCombineFriction) should never go below zero.
	/// </summary>
	[Serialize(18)]
	public float mFriction = 0.2f;

	/// <summary>
	/// Restitution of body (dimensionless number, usually between 0 and 1, 0 = completely inelastic collision response, 1 = completely elastic collision response). Note that bodies can have negative restitution but the combined restitution (see PhysicsSystem::SetCombineRestitution) should never go below zero.
	/// </summary>
	[Serialize(19)]
	public float mRestitution = 0.0f;

	/// <summary>
	/// Linear damping: dv/dt = -c * v. c. Value should be zero or positive and is usually close to 0.
	/// </summary>
	[Serialize(20)]
	public float mLinearDamping = 0.05f;

	/// <summary>
	/// Angular damping: dw/dt = -c * w. c. Value should be zero or positive and is usually close to 0.
	/// </summary>
	[Serialize(21)]
	public float mAngularDamping = 0.05f;

	/// <summary>
	/// Maximum linear velocity that this body can reach (m/s)
	/// </summary>
	[Serialize(22)]
	public float mMaxLinearVelocity = 500.0f;

	/// <summary>
	/// Maximum angular velocity that this body can reach (rad/s)
	/// </summary>
	[Serialize(23)]
	public float mMaxAngularVelocity = 0.25f * JPH_PI * 60.0f;

	/// <summary>
	/// Value to multiply gravity with for this body
	/// </summary>
	[Serialize(24)]
	public float mGravityFactor = 1.0f;

	/// <summary>
	/// Used only when this body is dynamic and colliding. Override for the number of solver velocity iterations to run, 0 means use the default in PhysicsSettings::mNumVelocitySteps. The number of iterations to use is the max of all contacts and constraints in the island.
	/// </summary>
	[Serialize(25)]
	public uint mNumVelocityStepsOverride = 0;

	/// <summary>
	/// Used only when this body is dynamic and colliding. Override for the number of solver position iterations to run, 0 means use the default in PhysicsSettings::mNumPositionSteps. The number of iterations to use is the max of all contacts and constraints in the island.
	/// </summary>
	[Serialize(26)]
	public uint mNumPositionStepsOverride = 0;

	// @name Mass properties of the body (by default calculated by the shape)

	/// <summary>
	/// Determines how mMassPropertiesOverride will be used
	/// </summary>
	[Serialize(27)]
	public EOverrideMassProperties mOverrideMassProperties = EOverrideMassProperties.CalculateMassAndInertia;

	/// <summary>
	/// When calculating the inertia (not when it is provided) the calculated inertia will be multiplied by this value
	/// </summary>
	[Serialize(28)]
	public float mInertiaMultiplier = 1.0f;

	/// <summary>
	/// Contains replacement mass settings which override the automatically calculated values
	/// </summary>
	[Serialize(29)]
	public MassProperties mMassPropertiesOverride = new MassProperties();

	/// <summary>
	/// Collision volume for the body. Shape settings, can be serialized. Mutually exclusive with mShapePtr
	/// </summary>
	[Serialize(5)]
	private ShapeSettings? mShape;

	/// <summary>
	/// Actual shape, cannot be serialized. Mutually exclusive with mShape
	/// </summary>
	private Shape? mShapePtr;
}
