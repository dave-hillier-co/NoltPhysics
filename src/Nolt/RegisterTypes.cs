// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public static partial class JPH
{
	/// <summary>
	/// Internal helper function
	/// </summary>
	public static bool VerifyJoltVersionIDInternal(uint64 inVersionID)
	{
		return inVersionID == JPH_VERSION_ID;
	}

	/// <summary>
	/// This function can be used to verify the library ABI is compatible with your
	/// application.
	/// Use it in this way: `assert(VerifyJoltVersionID());`.
	/// Returns `false` if the library used is not compatible with your app.
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool VerifyJoltVersionID()
	{
		return VerifyJoltVersionIDInternal(JPH_VERSION_ID);
	}

	/// <summary>
	/// Internal helper function
	/// </summary>
	public static void RegisterTypesInternal(uint64 inVersionID)
	{
		// Version check
		if (!VerifyJoltVersionIDInternal(inVersionID))
		{
			Trace("Version mismatch, make sure you compile the client code with the same Jolt version and compiler definitions!");
			uint64 mismatch = JPH_VERSION_ID ^ inVersionID;
			if ((mismatch & 0xffffff) != 0)
				Trace("Client reported version %d.%d.%d, library version is %d.%d.%d.",
					(inVersionID >> 16) & 0xff, (inVersionID >> 8) & 0xff, inVersionID & 0xff,
					JPH_VERSION_MAJOR, JPH_VERSION_MINOR, JPH_VERSION_PATCH);
			var check_bit = (int inBit, string inLabel) => { if ((mismatch & ((uint64)1 << (inBit + 23))) != 0) Trace("Mismatching define %s.", inLabel); };
			check_bit(1, "JPH_DOUBLE_PRECISION");
			check_bit(2, "JPH_CROSS_PLATFORM_DETERMINISTIC");
			check_bit(3, "JPH_FLOATING_POINT_EXCEPTIONS_ENABLED");
			check_bit(4, "JPH_PROFILE_ENABLED");
			check_bit(5, "JPH_EXTERNAL_PROFILE");
			check_bit(6, "JPH_DEBUG_RENDERER");
			check_bit(7, "JPH_DISABLE_TEMP_ALLOCATOR");
			check_bit(8, "JPH_DISABLE_CUSTOM_ALLOCATOR");
			check_bit(9, "JPH_OBJECT_LAYER_BITS");
			check_bit(10, "JPH_OBJECT_LAYER_BITS");
			check_bit(11, "JPH_ENABLE_ASSERTS");
			check_bit(12, "JPH_OBJECT_STREAM");
			Environment.FailFast(null);
		}


		JPH.Assert(Factory.sInstance != null, "Need to create a factory first!");

		// Initialize dispatcher
		CollisionDispatch.sInit();

		// Register base classes first so that we can specialize them later
		CompoundShape.sRegister();
		ConvexShape.sRegister();

		// Register compounds before others so that we can specialize them later (register them in reverse order of collision complexity)
		MutableCompoundShape.sRegister();
		StaticCompoundShape.sRegister();

		// Leaf classes
		TriangleShape.sRegister();
		PlaneShape.sRegister();
		SphereShape.sRegister();
		BoxShape.sRegister();
		CapsuleShape.sRegister();
		TaperedCapsuleShape.sRegister();
		CylinderShape.sRegister();
		TaperedCylinderShape.sRegister();
		MeshShape.sRegister();
		ConvexHullShape.sRegister();
		HeightFieldShape.sRegister();
		SoftBodyShape.sRegister();

		// Register these last because their collision functions are simple so we want to execute them first (register them in reverse order of collision complexity)
		RotatedTranslatedShape.sRegister();
		OffsetCenterOfMassShape.sRegister();
		ScaledShape.sRegister();
		EmptyShape.sRegister();

		// Create list of all types
		System.Type[] types = {
			typeof(SkeletalAnimation),
			typeof(Skeleton),
			typeof(CompoundShapeSettings),
			typeof(StaticCompoundShapeSettings),
			typeof(MutableCompoundShapeSettings),
			typeof(TriangleShapeSettings),
			typeof(PlaneShapeSettings),
			typeof(SphereShapeSettings),
			typeof(BoxShapeSettings),
			typeof(CapsuleShapeSettings),
			typeof(TaperedCapsuleShapeSettings),
			typeof(CylinderShapeSettings),
			typeof(TaperedCylinderShapeSettings),
			typeof(ScaledShapeSettings),
			typeof(MeshShapeSettings),
			typeof(ConvexHullShapeSettings),
			typeof(HeightFieldShapeSettings),
			typeof(RotatedTranslatedShapeSettings),
			typeof(OffsetCenterOfMassShapeSettings),
			typeof(EmptyShapeSettings),
			typeof(RagdollSettings),
			typeof(PointConstraintSettings),
			typeof(SixDOFConstraintSettings),
			typeof(SliderConstraintSettings),
			typeof(SwingTwistConstraintSettings),
			typeof(DistanceConstraintSettings),
			typeof(HingeConstraintSettings),
			typeof(FixedConstraintSettings),
			typeof(ConeConstraintSettings),
			typeof(PathConstraintSettings),
			typeof(VehicleConstraintSettings),
			typeof(WheeledVehicleControllerSettings),
			typeof(WheelSettingsWV),
			typeof(TrackedVehicleControllerSettings),
			typeof(WheelSettingsTV),
			typeof(MotorcycleControllerSettings),
			typeof(PathConstraintPath),
			typeof(PathConstraintPathHermite),
			typeof(RackAndPinionConstraintSettings),
			typeof(GearConstraintSettings),
			typeof(PulleyConstraintSettings),
			typeof(MotorSettings),
			typeof(PhysicsScene),
			typeof(PhysicsMaterial),
			typeof(PhysicsMaterialSimple),
			typeof(GroupFilter),
			typeof(GroupFilterTable),
			typeof(BodyCreationSettings),
			typeof(SoftBodyCreationSettings)
		};

		// Register them all
		Factory.sInstance.Register(types);

		// Initialize default physics material
		if (PhysicsMaterial.sDefault == null)
			PhysicsMaterial.sDefault = new PhysicsMaterialSimple("Default", Color.sGrey);
	}

	/// <summary>
	/// Register all physics types with the factory and install their collision handlers with the CollisionDispatch class.
	/// If you have your own custom shape types you probably need to register their handlers with the CollisionDispatch before calling this function.
	/// If you implement your own default material (PhysicsMaterial::sDefault) make sure to initialize it before this function or else this function will create one for you.
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static void RegisterTypes()
	{
		RegisterTypesInternal(JPH_VERSION_ID);
	}

	/// <summary>
	/// Unregisters all types with the factory and cleans up the default material
	/// </summary>
	public static void UnregisterTypes()
	{
		// Unregister all types
		if (Factory.sInstance != null)
			Factory.sInstance.Clear();

		// Delete default physics material
		PhysicsMaterial.sDefault = null;
	}
}
