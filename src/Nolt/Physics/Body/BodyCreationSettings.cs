// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Enum used in BodyCreationSettings to indicate how mass and inertia should be calculated
/// </summary>
public enum OverrideMassProperties : byte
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

	public BodyCreationSettings(ShapeSettings? shape, RVec3Arg position, Quat rotation, MotionType motionType, ObjectLayer objectLayer)
	{
		Position = position;
		Rotation = rotation;
		mObjectLayer = objectLayer;
		MotionType = motionType;
		_shape = shape;
	}

	public BodyCreationSettings(Shape? shape, RVec3Arg position, Quat rotation, MotionType motionType, ObjectLayer objectLayer)
	{
		Position = position;
		Rotation = rotation;
		mObjectLayer = objectLayer;
		MotionType = motionType;
		_shapePtr = shape;
	}

	/// <summary>
	/// Memberwise copy (the implicit C++ copy constructor)
	/// </summary>
	public BodyCreationSettings(BodyCreationSettings rhs)
	{
		Position = rhs.Position;
		Rotation = rhs.Rotation;
		LinearVelocity = rhs.LinearVelocity;
		AngularVelocity = rhs.AngularVelocity;
		UserData = rhs.UserData;
		mObjectLayer = rhs.mObjectLayer;
		CollisionGroup = rhs.CollisionGroup;
		MotionType = rhs.MotionType;
		AllowedDOFs = rhs.AllowedDOFs;
		AllowDynamicOrKinematic = rhs.AllowDynamicOrKinematic;
		IsSensor = rhs.IsSensor;
		CollideKinematicVsNonDynamic = rhs.CollideKinematicVsNonDynamic;
		UseManifoldReduction = rhs.UseManifoldReduction;
		ApplyGyroscopicForce = rhs.ApplyGyroscopicForce;
		MotionQuality = rhs.MotionQuality;
		EnhancedInternalEdgeRemoval = rhs.EnhancedInternalEdgeRemoval;
		AllowSleeping = rhs.AllowSleeping;
		Friction = rhs.Friction;
		Restitution = rhs.Restitution;
		LinearDamping = rhs.LinearDamping;
		AngularDamping = rhs.AngularDamping;
		MaxLinearVelocity = rhs.MaxLinearVelocity;
		MaxAngularVelocity = rhs.MaxAngularVelocity;
		GravityFactor = rhs.GravityFactor;
		NumVelocityStepsOverride = rhs.NumVelocityStepsOverride;
		NumPositionStepsOverride = rhs.NumPositionStepsOverride;
		OverrideMassProperties = rhs.OverrideMassProperties;
		InertiaMultiplier = rhs.InertiaMultiplier;
		MassPropertiesOverride = rhs.MassPropertiesOverride;
		_shape = rhs._shape;
		_shapePtr = rhs._shapePtr;
	}

	/// <summary>
	/// Memberwise assignment (the implicit C++ copy assignment operator), for assigning into a derived class's base subobject
	/// </summary>
	public void CopyFrom(BodyCreationSettings rhs)
	{
		Position = rhs.Position;
		Rotation = rhs.Rotation;
		LinearVelocity = rhs.LinearVelocity;
		AngularVelocity = rhs.AngularVelocity;
		UserData = rhs.UserData;
		mObjectLayer = rhs.mObjectLayer;
		CollisionGroup = rhs.CollisionGroup;
		MotionType = rhs.MotionType;
		AllowedDOFs = rhs.AllowedDOFs;
		AllowDynamicOrKinematic = rhs.AllowDynamicOrKinematic;
		IsSensor = rhs.IsSensor;
		CollideKinematicVsNonDynamic = rhs.CollideKinematicVsNonDynamic;
		UseManifoldReduction = rhs.UseManifoldReduction;
		ApplyGyroscopicForce = rhs.ApplyGyroscopicForce;
		MotionQuality = rhs.MotionQuality;
		EnhancedInternalEdgeRemoval = rhs.EnhancedInternalEdgeRemoval;
		AllowSleeping = rhs.AllowSleeping;
		Friction = rhs.Friction;
		Restitution = rhs.Restitution;
		LinearDamping = rhs.LinearDamping;
		AngularDamping = rhs.AngularDamping;
		MaxLinearVelocity = rhs.MaxLinearVelocity;
		MaxAngularVelocity = rhs.MaxAngularVelocity;
		GravityFactor = rhs.GravityFactor;
		NumVelocityStepsOverride = rhs.NumVelocityStepsOverride;
		NumPositionStepsOverride = rhs.NumPositionStepsOverride;
		OverrideMassProperties = rhs.OverrideMassProperties;
		InertiaMultiplier = rhs.InertiaMultiplier;
		MassPropertiesOverride = rhs.MassPropertiesOverride;
		_shape = rhs._shape;
		_shapePtr = rhs._shapePtr;
	}

	/// <summary>
	/// Test if two BodyCreationSettings are equal
	/// </summary>
	public static bool operator ==(BodyCreationSettings lhs, BodyCreationSettings rhs)
	{
		return lhs.Position == rhs.Position
			&& lhs.Rotation == rhs.Rotation
			&& lhs.LinearVelocity == rhs.LinearVelocity
			&& lhs.AngularVelocity == rhs.AngularVelocity
			&& lhs.UserData == rhs.UserData
			&& lhs.mObjectLayer == rhs.mObjectLayer
			&& lhs.CollisionGroup == rhs.CollisionGroup
			&& lhs.MotionType == rhs.MotionType
			&& lhs.AllowedDOFs == rhs.AllowedDOFs
			&& lhs.AllowDynamicOrKinematic == rhs.AllowDynamicOrKinematic
			&& lhs.IsSensor == rhs.IsSensor
			&& lhs.CollideKinematicVsNonDynamic == rhs.CollideKinematicVsNonDynamic
			&& lhs.UseManifoldReduction == rhs.UseManifoldReduction
			&& lhs.ApplyGyroscopicForce == rhs.ApplyGyroscopicForce
			&& lhs.MotionQuality == rhs.MotionQuality
			&& lhs.EnhancedInternalEdgeRemoval == rhs.EnhancedInternalEdgeRemoval
			&& lhs.AllowSleeping == rhs.AllowSleeping
			&& lhs.Friction == rhs.Friction
			&& lhs.Restitution == rhs.Restitution
			&& lhs.LinearDamping == rhs.LinearDamping
			&& lhs.AngularDamping == rhs.AngularDamping
			&& lhs.MaxLinearVelocity == rhs.MaxLinearVelocity
			&& lhs.MaxAngularVelocity == rhs.MaxAngularVelocity
			&& lhs.GravityFactor == rhs.GravityFactor
			&& lhs.NumVelocityStepsOverride == rhs.NumVelocityStepsOverride
			&& lhs.NumPositionStepsOverride == rhs.NumPositionStepsOverride
			&& lhs.OverrideMassProperties == rhs.OverrideMassProperties
			&& lhs.InertiaMultiplier == rhs.InertiaMultiplier
			&& lhs.MassPropertiesOverride == rhs.MassPropertiesOverride
			&& lhs._shape == rhs._shape
			&& lhs._shapePtr == rhs._shapePtr;
	}

	/// <summary>
	/// Test if two BodyCreationSettings are not equal
	/// </summary>
	public static bool operator !=(BodyCreationSettings lhs, BodyCreationSettings rhs) => !(lhs == rhs);

	public override bool Equals(object? inObject) => inObject is BodyCreationSettings other && this == other;

	public override int GetHashCode() => throw new NotSupportedException();

	/// <summary>
	/// Access to the shape settings object. This contains serializable (non-runtime optimized) information about the Shape.
	/// </summary>
	public ShapeSettings? GetShapeSettings() => _shape;

	public void SetShapeSettings(ShapeSettings? shape)
	{
		_shape = shape;
		_shapePtr = null;
	}

	/// <summary>
	/// Convert ShapeSettings object into a Shape object. This will free the ShapeSettings object and make the object ready for runtime. Serialization is no longer possible after this.
	/// </summary>
	public Result<Shape> ConvertShapeSettings()
	{
		// If we already have a shape, return it
		if (_shapePtr != null)
		{
			_shape = null;

			Result<Shape> existingResult = new();
			existingResult.Set(_shapePtr);
			return existingResult;
		}

		// Check if we have shape settings
		if (_shape == null)
		{
			Result<Shape> errorResult = new();
			errorResult.SetError("No shape present!");
			return errorResult;
		}

		// Create the shape
		Result<Shape> result = _shape.Create();
		if (result.IsValid())
			_shapePtr = result.Get();
		_shape = null;
		return result;
	}

	/// <summary>
	/// Access to the run-time shape object. Will convert from ShapeSettings object if needed.
	/// </summary>
	public Shape? GetShape()
	{
		// If we already have a shape, return it
		if (_shapePtr != null)
			return _shapePtr;

		// Check if we have shape settings
		if (_shape == null)
			return null;

		// Create the shape
		Result<Shape> result = _shape.Create();
		if (result.IsValid())
			return result.Get();

		Trace($"Error: {result.GetError()}");
		JPH.Assert(false, "An error occurred during shape creation. Use ConvertShapeSettings() to convert the shape and get the error!");
		return null;
	}

	public void SetShape(Shape? shape)
	{
		_shapePtr = shape;
		_shape = null;
	}

	/// <summary>
	/// Check if the mass properties of this body will be calculated (only relevant for kinematic or dynamic objects that need a MotionProperties object)
	/// </summary>
	public bool HasMassProperties() => AllowDynamicOrKinematic || MotionType != MotionType.Static;

	/// <summary>
	/// Calculate (or return when overridden) the mass and inertia for this body
	/// </summary>
	public MassProperties GetMassProperties()
	{
		// Calculate mass properties
		MassProperties massProperties = new();
		switch (OverrideMassProperties)
		{
		case OverrideMassProperties.CalculateMassAndInertia:
			massProperties = GetShape().GetMassProperties();
			massProperties.Inertia *= InertiaMultiplier;
			massProperties.Inertia[3, 3] = 1.0f;
			break;
		case OverrideMassProperties.CalculateInertia:
			massProperties = GetShape().GetMassProperties();
			massProperties.ScaleToMass(MassPropertiesOverride.Mass);
			massProperties.Inertia *= InertiaMultiplier;
			massProperties.Inertia[3, 3] = 1.0f;
			break;
		case OverrideMassProperties.MassAndInertiaProvided:
			massProperties = MassPropertiesOverride;
			break;
		}
		return massProperties;
	}

	/// <summary>
	/// Saves the state of this object in binary form to inStream. Doesn't store the shape nor the group filter.
	/// </summary>
	public void SaveBinaryState(StreamOut stream)
	{
		stream.Write(Position);
		stream.Write(Rotation);
		stream.Write(LinearVelocity);
		stream.Write(AngularVelocity);
		CollisionGroup.SaveBinaryState(stream);
		stream.Write(mObjectLayer);
		stream.Write(MotionType);
		stream.Write(AllowedDOFs);
		stream.Write(AllowDynamicOrKinematic);
		stream.Write(IsSensor);
		stream.Write(CollideKinematicVsNonDynamic);
		stream.Write(UseManifoldReduction);
		stream.Write(ApplyGyroscopicForce);
		stream.Write(MotionQuality);
		stream.Write(EnhancedInternalEdgeRemoval);
		stream.Write(AllowSleeping);
		stream.Write(Friction);
		stream.Write(Restitution);
		stream.Write(LinearDamping);
		stream.Write(AngularDamping);
		stream.Write(MaxLinearVelocity);
		stream.Write(MaxAngularVelocity);
		stream.Write(GravityFactor);
		stream.Write(NumVelocityStepsOverride);
		stream.Write(NumPositionStepsOverride);
		stream.Write(OverrideMassProperties);
		stream.Write(InertiaMultiplier);
		MassPropertiesOverride.SaveBinaryState(stream);
	}

	/// <summary>
	/// Restore the state of this object from inStream. Doesn't restore the shape nor the group filter.
	/// </summary>
	public void RestoreBinaryState(StreamIn stream)
	{
		stream.Read(ref Position);
		stream.Read(ref Rotation);
		stream.Read(ref LinearVelocity);
		stream.Read(ref AngularVelocity);
		CollisionGroup.RestoreBinaryState(stream);
		stream.Read(ref mObjectLayer);
		stream.Read(ref MotionType);
		stream.Read(ref AllowedDOFs);
		stream.Read(ref AllowDynamicOrKinematic);
		stream.Read(ref IsSensor);
		stream.Read(ref CollideKinematicVsNonDynamic);
		stream.Read(ref UseManifoldReduction);
		stream.Read(ref ApplyGyroscopicForce);
		stream.Read(ref MotionQuality);
		stream.Read(ref EnhancedInternalEdgeRemoval);
		stream.Read(ref AllowSleeping);
		stream.Read(ref Friction);
		stream.Read(ref Restitution);
		stream.Read(ref LinearDamping);
		stream.Read(ref AngularDamping);
		stream.Read(ref MaxLinearVelocity);
		stream.Read(ref MaxAngularVelocity);
		stream.Read(ref GravityFactor);
		stream.Read(ref NumVelocityStepsOverride);
		stream.Read(ref NumPositionStepsOverride);
		stream.Read(ref OverrideMassProperties);
		stream.Read(ref InertiaMultiplier);
		MassPropertiesOverride.RestoreBinaryState(stream);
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
	public void SaveWithChildren(StreamOut stream, Dictionary<Shape, uint>? shapeMap, Dictionary<PhysicsMaterial, uint>? materialMap, Dictionary<GroupFilter, uint>? groupFilterMap)
	{
		// Save creation settings
		SaveBinaryState(stream);

		// Save shape
		if (shapeMap != null && materialMap != null)
			GetShape().SaveWithChildren(stream, ref shapeMap, ref materialMap);
		else
			stream.Write(~(uint)0);

		// Save group filter
		StreamUtils.SaveObjectReference(stream, CollisionGroup.GetGroupFilter(), groupFilterMap);
	}

	// using BCSResult = Result<BodyCreationSettings>;

	/// <summary>
	/// Restore body creation settings, its shape, materials and group filter. Pass in an empty map in ioShapeMap / ioMaterialMap / ioGroupFilterMap or reuse the same map while reading multiple shapes from the same stream in order to restore duplicates.
	/// </summary>
	public static Result<BodyCreationSettings> RestoreWithChildren(StreamIn stream, ref List<Shape> shapeMap, ref List<PhysicsMaterial> materialMap, ref List<GroupFilter> groupFilterMap)
	{
		Result<BodyCreationSettings> result = new();

		// Read creation settings
		BodyCreationSettings settings = new();
		settings.RestoreBinaryState(stream);
		if (stream.IsEOF() || stream.IsFailed())
		{
			result.SetError("Error reading body creation settings");
			return result;
		}

		// Read shape
		Result<Shape> shapeResult = Shape.RestoreWithChildren(stream, ref shapeMap, ref materialMap);
		if (shapeResult.HasError())
		{
			result.SetError(shapeResult.GetError());
			return result;
		}
		settings.SetShape(shapeResult.Get());

		// Read group filter
		Result<GroupFilter> gfresult = StreamUtils.RestoreObjectReference(stream, ref groupFilterMap);
		if (gfresult.HasError())
		{
			result.SetError(gfresult.GetError());
			return result;
		}
		settings.CollisionGroup.SetGroupFilter(gfresult.Get());

		result.Set(settings);
		return result;
	}

	// @name Collision settings

	/// <summary>
	/// Position of the body (not of the center of mass)
	/// </summary>
	[Serialize(0, "mPosition")]
	public RVec3 Position = RVec3.Zero();

	/// <summary>
	/// Rotation of the body
	/// </summary>
	[Serialize(1, "mRotation")]
	public Quat Rotation = Quat.Identity();

	/// <summary>
	/// World space linear velocity of the center of mass (m/s)
	/// </summary>
	[Serialize(2, "mLinearVelocity")]
	public Vec3 LinearVelocity = Vec3.Zero();

	/// <summary>
	/// World space angular velocity (rad/s)
	/// </summary>
	[Serialize(3, "mAngularVelocity")]
	public Vec3 AngularVelocity = Vec3.Zero();

	/// <summary>
	/// User data value (can be used by application)
	/// </summary>
	[Serialize(4, "mUserData")]
	public ulong UserData = 0;

	/// <summary>
	/// The collision layer this body belongs to (determines if two objects can collide)
	/// </summary>
	[Serialize(7)]
	public ObjectLayer mObjectLayer = 0;

	/// <summary>
	/// The collision group this body belongs to (determines if two objects can collide)
	/// </summary>
	[Serialize(6, "mCollisionGroup")]
	public CollisionGroup CollisionGroup = new();

	// @name Simulation properties

	/// <summary>
	/// Motion type, determines if the object is static, dynamic or kinematic
	/// </summary>
	[Serialize(8, "mMotionType")]
	public MotionType MotionType = MotionType.Dynamic;

	/// <summary>
	/// Which degrees of freedom this body has (can be used to limit simulation to 2D)
	/// </summary>
	[Serialize(9, "mAllowedDOFs")]
	public AllowedDOFs AllowedDOFs = AllowedDOFs.All;

	/// <summary>
	/// When this body is created as static, this setting tells the system to create a MotionProperties object so that the object can be switched to kinematic or dynamic
	/// </summary>
	[Serialize(10, "mAllowDynamicOrKinematic")]
	public bool AllowDynamicOrKinematic = false;

	/// <summary>
	/// If this body is a sensor. A sensor will receive collision callbacks, but will not cause any collision responses and can be used as a trigger volume. See description at Body::SetIsSensor.
	/// </summary>
	[Serialize(11, "mIsSensor")]
	public bool IsSensor = false;

	/// <summary>
	/// If kinematic objects can generate contact points against other kinematic or static objects. See description at Body::SetCollideKinematicVsNonDynamic.
	/// </summary>
	[Serialize(12, "mSensorDetectsStatic")] // This is the old name to keep backwards compatibility
	public bool CollideKinematicVsNonDynamic = false;

	/// <summary>
	/// If this body should use manifold reduction (see description at Body::SetUseManifoldReduction)
	/// </summary>
	[Serialize(13, "mUseManifoldReduction")]
	public bool UseManifoldReduction = true;

	/// <summary>
	/// Set to indicate that the gyroscopic force should be applied to this body (aka Dzhanibekov effect, see https://en.wikipedia.org/wiki/Tennis_racket_theorem)
	/// </summary>
	[Serialize(14, "mApplyGyroscopicForce")]
	public bool ApplyGyroscopicForce = false;

	/// <summary>
	/// Motion quality, or how well it detects collisions when it has a high velocity
	/// </summary>
	[Serialize(15, "mMotionQuality")]
	public MotionQuality MotionQuality = MotionQuality.Discrete;

	/// <summary>
	/// Set to indicate that extra effort should be made to try to remove ghost contacts (collisions with internal edges of a mesh). This is more expensive but makes bodies move smoother over a mesh with convex edges.
	/// </summary>
	[Serialize(16, "mEnhancedInternalEdgeRemoval")]
	public bool EnhancedInternalEdgeRemoval = false;

	/// <summary>
	/// If this body can go to sleep or not
	/// </summary>
	[Serialize(17, "mAllowSleeping")]
	public bool AllowSleeping = true;

	/// <summary>
	/// Friction of the body (dimensionless number, usually between 0 and 1, 0 = no friction, 1 = friction force equals force that presses the two bodies together). Note that bodies can have negative friction but the combined friction (see PhysicsSystem::SetCombineFriction) should never go below zero.
	/// </summary>
	[Serialize(18, "mFriction")]
	public float Friction = 0.2f;

	/// <summary>
	/// Restitution of body (dimensionless number, usually between 0 and 1, 0 = completely inelastic collision response, 1 = completely elastic collision response). Note that bodies can have negative restitution but the combined restitution (see PhysicsSystem::SetCombineRestitution) should never go below zero.
	/// </summary>
	[Serialize(19, "mRestitution")]
	public float Restitution = 0.0f;

	/// <summary>
	/// Linear damping: dv/dt = -c * v. c. Value should be zero or positive and is usually close to 0.
	/// </summary>
	[Serialize(20, "mLinearDamping")]
	public float LinearDamping = 0.05f;

	/// <summary>
	/// Angular damping: dw/dt = -c * w. c. Value should be zero or positive and is usually close to 0.
	/// </summary>
	[Serialize(21, "mAngularDamping")]
	public float AngularDamping = 0.05f;

	/// <summary>
	/// Maximum linear velocity that this body can reach (m/s)
	/// </summary>
	[Serialize(22, "mMaxLinearVelocity")]
	public float MaxLinearVelocity = 500.0f;

	/// <summary>
	/// Maximum angular velocity that this body can reach (rad/s)
	/// </summary>
	[Serialize(23, "mMaxAngularVelocity")]
	public float MaxAngularVelocity = 0.25f * JPH_PI * 60.0f;

	/// <summary>
	/// Value to multiply gravity with for this body
	/// </summary>
	[Serialize(24, "mGravityFactor")]
	public float GravityFactor = 1.0f;

	/// <summary>
	/// Used only when this body is dynamic and colliding. Override for the number of solver velocity iterations to run, 0 means use the default in PhysicsSettings::mNumVelocitySteps. The number of iterations to use is the max of all contacts and constraints in the island.
	/// </summary>
	[Serialize(25, "mNumVelocityStepsOverride")]
	public uint NumVelocityStepsOverride = 0;

	/// <summary>
	/// Used only when this body is dynamic and colliding. Override for the number of solver position iterations to run, 0 means use the default in PhysicsSettings::mNumPositionSteps. The number of iterations to use is the max of all contacts and constraints in the island.
	/// </summary>
	[Serialize(26, "mNumPositionStepsOverride")]
	public uint NumPositionStepsOverride = 0;

	// @name Mass properties of the body (by default calculated by the shape)

	/// <summary>
	/// Determines how mMassPropertiesOverride will be used
	/// </summary>
	[Serialize(27, "mOverrideMassProperties")]
	public OverrideMassProperties OverrideMassProperties = OverrideMassProperties.CalculateMassAndInertia;

	/// <summary>
	/// When calculating the inertia (not when it is provided) the calculated inertia will be multiplied by this value
	/// </summary>
	[Serialize(28, "mInertiaMultiplier")]
	public float InertiaMultiplier = 1.0f;

	/// <summary>
	/// Contains replacement mass settings which override the automatically calculated values
	/// </summary>
	[Serialize(29, "mMassPropertiesOverride")]
	public MassProperties MassPropertiesOverride = new();

	/// <summary>
	/// Collision volume for the body. Shape settings, can be serialized. Mutually exclusive with mShapePtr
	/// </summary>
	[Serialize(5, "mShape")]
	private ShapeSettings? _shape;

	/// <summary>
	/// Actual shape, cannot be serialized. Mutually exclusive with mShape
	/// </summary>
	private Shape? _shapePtr;
}
