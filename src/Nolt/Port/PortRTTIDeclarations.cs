// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

// Hand-written. The declarations of the library's serializable types: the C# counterpart of every JPH_IMPLEMENT_SERIALIZABLE_*
// in the source (including those of TypeDeclarations.cpp), plus the base classes, the structs and classes held by attributes and
// the inline arrays among them, which the object stream reaches through the [Serialize] fields. See PortRTTI.
// A unit test (PortRTTIDeclarationTests) checks that every type of the library with [Serialize] fields is listed here.

namespace Nolt;

public static partial class PortRTTI
{
	private static void sDeclareLibraryTypes()
	{
		// Classes and structs, with their base classes and the types their attributes hold
		Declare<AABox>();
		Declare<BodyCreationSettings>();
		Declare<BoxShapeSettings>();
		Declare<CapsuleShapeSettings>();
		Declare<CollisionGroup>();
		Declare<Color>();
		Declare<CompoundShapeSettings>();
		Declare<CompoundShapeSettings.SubShapeSettings>();
		Declare<ConeConstraintSettings>();
		Declare<ConstraintSettings>();
		Declare<ConvexHullShapeSettings>();
		Declare<ConvexShapeSettings>();
		Declare<CylinderShapeSettings>();
		Declare<DecoratedShapeSettings>();
		Declare<DistanceConstraintSettings>();
		Declare<EmptyShapeSettings>();
		Declare<FixedConstraintSettings>();
		Declare<GearConstraintSettings>();
		Declare<GroupFilter>();
		Declare<GroupFilterTable>();
		Declare<HeightFieldShapeSettings>();
		Declare<HingeConstraintSettings>();
		Declare<IndexedTriangle>();
		Declare<IndexedTriangleNoMaterial>();
		Declare<LinearCurve>();
		Declare<LinearCurve.Point>();
		Declare<MassProperties>();
		Declare<MeshShapeSettings>();
		Declare<MotorcycleControllerSettings>();
		Declare<MotorSettings>();
		Declare<MutableCompoundShapeSettings>();
		Declare<OffsetCenterOfMassShapeSettings>();
		Declare<PathConstraintPath>();
		Declare<PathConstraintPathHermite>();
		Declare<PathConstraintPathHermite.Point>();
		Declare<PathConstraintSettings>();
		Declare<PhysicsMaterial>();
		Declare<PhysicsMaterialSimple>();
		Declare<PhysicsScene>();
		Declare<PhysicsScene.ConnectedConstraint>();
		Declare<Plane>();
		Declare<PlaneShapeSettings>();
		Declare<PointConstraintSettings>();
		Declare<PulleyConstraintSettings>();
		Declare<RackAndPinionConstraintSettings>();
		Declare<RagdollSettings>();
		Declare<RagdollSettings.AdditionalConstraint>();
		Declare<RagdollSettings.Part>();
		Declare<RagdollSettings.PartVector>();
		Declare<RotatedTranslatedShapeSettings>();
		Declare<ScaledShapeSettings>();
		Declare<SerializableObject>();
		Declare<ShapeSettings>();
		Declare<SixDOFConstraintSettings>();
		Declare<SkeletalAnimation>();
		Declare<SkeletalAnimation.AnimatedJoint>();
		Declare<SkeletalAnimation.JointState>();
		Declare<SkeletalAnimation.Keyframe>();
		Declare<Skeleton>();
		Declare<Skeleton.Joint>();
		Declare<SliderConstraintSettings>();
		Declare<SoftBodyCreationSettings>();
		Declare<SoftBodySharedSettings>();
		Declare<SoftBodySharedSettings.DihedralBend>();
		Declare<SoftBodySharedSettings.Edge>();
		Declare<SoftBodySharedSettings.Face>();
		Declare<SoftBodySharedSettings.InvBind>();
		Declare<SoftBodySharedSettings.LRA>();
		Declare<SoftBodySharedSettings.RodBendTwist>();
		Declare<SoftBodySharedSettings.RodStretchShear>();
		Declare<SoftBodySharedSettings.Skinned>();
		Declare<SoftBodySharedSettings.SkinWeight>();
		Declare<SoftBodySharedSettings.Vertex>();
		Declare<SoftBodySharedSettings.Volume>();
		Declare<SphereShapeSettings>();
		Declare<SpringSettings>();
		Declare<StaticCompoundShapeSettings>();
		Declare<SwingTwistConstraintSettings>();
		Declare<TaperedCapsuleShapeSettings>();
		Declare<TaperedCylinderShapeSettings>();
		Declare<TrackedVehicleControllerSettings>();
		Declare<Triangle>();
		Declare<TriangleShapeSettings>();
		Declare<TwoBodyConstraintSettings>();
		Declare<VehicleAntiRollBar>();
		Declare<VehicleConstraintSettings>();
		Declare<VehicleControllerSettings>();
		Declare<VehicleDifferentialSettings>();
		Declare<VehicleEngineSettings>();
		Declare<VehicleTrackSettings>();
		Declare<VehicleTransmissionSettings>();
		Declare<WheeledVehicleControllerSettings>();
		Declare<WheelSettings>();
		Declare<WheelSettingsTV>();
		Declare<WheelSettingsWV>();

		// Inline arrays (T[N] members of serializable structs)
		DeclareInlineArray<IndexedTriangle.mIdx_Array>();
		DeclareInlineArray<IndexedTriangleNoMaterial.mIdx_Array>();
		DeclareInlineArray<RagdollSettings.AdditionalConstraint.mBodyIdx_Array>();
		DeclareInlineArray<SoftBodySharedSettings.DihedralBend.mVertex_Array>();
		DeclareInlineArray<SoftBodySharedSettings.Edge.mVertex_Array>();
		DeclareInlineArray<SoftBodySharedSettings.Face.mVertex_Array>();
		DeclareInlineArray<SoftBodySharedSettings.LRA.mVertex_Array>();
		DeclareInlineArray<SoftBodySharedSettings.RodBendTwist.mRod_Array>();
		DeclareInlineArray<SoftBodySharedSettings.RodStretchShear.mVertex_Array>();
		DeclareInlineArray<SoftBodySharedSettings.Skinned.mWeights_Array>();
		DeclareInlineArray<SoftBodySharedSettings.Volume.mVertex_Array>();
		DeclareInlineArray<Triangle.mV_Array>();
	}
}
