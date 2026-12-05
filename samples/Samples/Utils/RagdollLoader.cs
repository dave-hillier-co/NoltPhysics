// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Forward declarations in the header (namespace JPH):
// class RagdollSettings;
// enum class EMotionType : uint8;

public enum EConstraintOverride
{
	TypeFixed,
	TypePoint,
	TypeHinge,
	TypeSlider,
	TypeCone,
	TypeRagdoll,
}

public struct RagdollLoader
{
	/// <summary>
	/// Load a ragdoll from an ObjectStream file
	/// </summary>
	public static RagdollSettings? sLoad(string inFileName, MotionType inMotionType, EConstraintOverride inConstraintOverride = EConstraintOverride.TypeRagdoll)
	{
		// Read the ragdoll
		RagdollSettings? ragdoll = null;
		using var stream = new AssetStream(inFileName);
		if (!ObjectStreamIn.sReadObject(stream.Get(), out ragdoll))
			FatalError("Unable to read ragdoll");

		foreach (RagdollSettings.Part p in ragdoll.Parts)
		{
			// Update motion type
			p.MotionType = inMotionType;

			// Override layer
			p.mObjectLayer = Layers.MOVING;

			// Create new constraint
			SwingTwistConstraintSettings? original = p.ToParent as SwingTwistConstraintSettings;
			if (original != null)
				switch (inConstraintOverride)
				{
				case EConstraintOverride.TypeFixed:
					{
						FixedConstraintSettings settings = new FixedConstraintSettings();
						settings.Point1 = settings.Point2 = original.Position1;
						p.ToParent = settings;
						break;
					}

				case EConstraintOverride.TypePoint:
					{
						PointConstraintSettings settings = new PointConstraintSettings();
						settings.Point1 = settings.Point2 = original.Position1;
						p.ToParent = settings;
						break;
					}

				case EConstraintOverride.TypeHinge:
					{
						HingeConstraintSettings settings = new HingeConstraintSettings();
						settings.Point1 = original.Position1;
						settings.HingeAxis1 = original.PlaneAxis1;
						settings.NormalAxis1 = original.TwistAxis1;
						settings.Point2 = original.Position2;
						settings.HingeAxis2 = original.PlaneAxis2;
						settings.NormalAxis2 = original.TwistAxis2;
						settings.LimitsMin = -original.NormalHalfConeAngle;
						settings.LimitsMax = original.NormalHalfConeAngle;
						settings.MaxFrictionTorque = original.MaxFrictionTorque;
						settings.MotorSettings = original.SwingMotorSettings;
						p.ToParent = settings;
						break;
					}

				case EConstraintOverride.TypeSlider:
					{
						SliderConstraintSettings settings = new SliderConstraintSettings();
						settings.Point1 = settings.Point2 = original.Position1;
						settings.SliderAxis1 = settings.SliderAxis2 = original.TwistAxis1;
						settings.NormalAxis1 = settings.NormalAxis2 = original.TwistAxis1.GetNormalizedPerpendicular();
						settings.LimitsMin = -1.0f;
						settings.LimitsMax = 1.0f;
						settings.MaxFrictionForce = original.MaxFrictionTorque;
						settings.MotorSettings = original.SwingMotorSettings;
						p.ToParent = settings;
						break;
					}

				case EConstraintOverride.TypeCone:
					{
						ConeConstraintSettings settings = new ConeConstraintSettings();
						settings.Point1 = original.Position1;
						settings.TwistAxis1 = original.TwistAxis1;
						settings.Point2 = original.Position2;
						settings.TwistAxis2 = original.TwistAxis2;
						settings.HalfConeAngle = original.NormalHalfConeAngle;
						p.ToParent = settings;
						break;
					}

				case EConstraintOverride.TypeRagdoll:
					break;
				}
		}

		// Initialize the skeleton
		ragdoll.GetSkeleton().CalculateParentJointIndices();

		// Stabilize the constraints of the ragdoll
		ragdoll.Stabilize();

		// Optional: Calculate constraint priorities to give more priority to the root
		ragdoll.CalculateConstraintPriorities();

		// Calculate body <-> constraint map
		ragdoll.CalculateBodyIndexToConstraintIndex();
		ragdoll.CalculateConstraintIndexToBodyIdxPair();

		return ragdoll;
	}

	/// <summary>
	/// Create a ragdoll from code
	/// </summary>
	public static RagdollSettings sCreate()
	{
		// Create skeleton
		Skeleton skeleton = new Skeleton();
		uint lower_body = skeleton.AddJoint("LowerBody");
		uint mid_body = skeleton.AddJoint("MidBody", (int)lower_body);
		uint upper_body = skeleton.AddJoint("UpperBody", (int)mid_body);
		/*uint head =*/ skeleton.AddJoint("Head", (int)upper_body);
		uint upper_arm_l = skeleton.AddJoint("UpperArmL", (int)upper_body);
		uint upper_arm_r = skeleton.AddJoint("UpperArmR", (int)upper_body);
		/*uint lower_arm_l =*/ skeleton.AddJoint("LowerArmL", (int)upper_arm_l);
		/*uint lower_arm_r =*/ skeleton.AddJoint("LowerArmR", (int)upper_arm_r);
		uint upper_leg_l = skeleton.AddJoint("UpperLegL", (int)lower_body);
		uint upper_leg_r = skeleton.AddJoint("UpperLegR", (int)lower_body);
		/*uint lower_leg_l =*/ skeleton.AddJoint("LowerLegL", (int)upper_leg_l);
		/*uint lower_leg_r =*/ skeleton.AddJoint("LowerLegR", (int)upper_leg_r);

		// Create shapes for limbs
		Shape[] shapes = {
			new CapsuleShape(0.15f, 0.10f),		// Lower Body
			new CapsuleShape(0.15f, 0.10f),		// Mid Body
			new CapsuleShape(0.15f, 0.10f),		// Upper Body
			new CapsuleShape(0.075f, 0.10f),	// Head
			new CapsuleShape(0.15f, 0.06f),		// Upper Arm L
			new CapsuleShape(0.15f, 0.06f),		// Upper Arm R
			new CapsuleShape(0.15f, 0.05f),		// Lower Arm L
			new CapsuleShape(0.15f, 0.05f),		// Lower Arm R
			new CapsuleShape(0.2f, 0.075f),		// Upper Leg L
			new CapsuleShape(0.2f, 0.075f),		// Upper Leg R
			new CapsuleShape(0.2f, 0.06f),		// Lower Leg L
			new CapsuleShape(0.2f, 0.06f),		// Lower Leg R
		};

		// Positions of body parts in world space
		RVec3[] positions = {
			new RVec3(0, 1.15f, 0),					// Lower Body
			new RVec3(0, 1.35f, 0),					// Mid Body
			new RVec3(0, 1.55f, 0),					// Upper Body
			new RVec3(0, 1.825f, 0),				// Head
			new RVec3(-0.425f, 1.55f, 0),			// Upper Arm L
			new RVec3(0.425f, 1.55f, 0),			// Upper Arm R
			new RVec3(-0.8f, 1.55f, 0),				// Lower Arm L
			new RVec3(0.8f, 1.55f, 0),				// Lower Arm R
			new RVec3(-0.15f, 0.8f, 0),				// Upper Leg L
			new RVec3(0.15f, 0.8f, 0),				// Upper Leg R
			new RVec3(-0.15f, 0.3f, 0),				// Lower Leg L
			new RVec3(0.15f, 0.3f, 0),				// Lower Leg R
		};

		// Rotations of body parts in world space
		Quat[] rotations = {
			Quat.Rotation(Vec3.AxisZ(), 0.5f * JPH_PI),		 // Lower Body
			Quat.Rotation(Vec3.AxisZ(), 0.5f * JPH_PI),		 // Mid Body
			Quat.Rotation(Vec3.AxisZ(), 0.5f * JPH_PI),		 // Upper Body
			Quat.Identity(),									 // Head
			Quat.Rotation(Vec3.AxisZ(), 0.5f * JPH_PI),		 // Upper Arm L
			Quat.Rotation(Vec3.AxisZ(), 0.5f * JPH_PI),		 // Upper Arm R
			Quat.Rotation(Vec3.AxisZ(), 0.5f * JPH_PI),		 // Lower Arm L
			Quat.Rotation(Vec3.AxisZ(), 0.5f * JPH_PI),		 // Lower Arm R
			Quat.Identity(),									 // Upper Leg L
			Quat.Identity(),									 // Upper Leg R
			Quat.Identity(),									 // Lower Leg L
			Quat.Identity()									 // Lower Leg R
		};

		// World space constraint positions
		RVec3[] constraint_positions = {
			RVec3.Zero(),				// Lower Body (unused, there's no parent)
			new RVec3(0, 1.25f, 0),			// Mid Body
			new RVec3(0, 1.45f, 0),			// Upper Body
			new RVec3(0, 1.65f, 0),			// Head
			new RVec3(-0.225f, 1.55f, 0),	// Upper Arm L
			new RVec3(0.225f, 1.55f, 0),	// Upper Arm R
			new RVec3(-0.65f, 1.55f, 0),	// Lower Arm L
			new RVec3(0.65f, 1.55f, 0),		// Lower Arm R
			new RVec3(-0.15f, 1.05f, 0),	// Upper Leg L
			new RVec3(0.15f, 1.05f, 0),		// Upper Leg R
			new RVec3(-0.15f, 0.55f, 0),	// Lower Leg L
			new RVec3(0.15f, 0.55f, 0),		// Lower Leg R
		};

		// World space twist axis directions
		Vec3[] twist_axis = {
			Vec3.Zero(),				// Lower Body (unused, there's no parent)
			Vec3.AxisY(),				// Mid Body
			Vec3.AxisY(),				// Upper Body
			Vec3.AxisY(),				// Head
			-Vec3.AxisX(),			// Upper Arm L
			Vec3.AxisX(),				// Upper Arm R
			-Vec3.AxisX(),			// Lower Arm L
			Vec3.AxisX(),				// Lower Arm R
			-Vec3.AxisY(),			// Upper Leg L
			-Vec3.AxisY(),			// Upper Leg R
			-Vec3.AxisY(),			// Lower Leg L
			-Vec3.AxisY(),			// Lower Leg R
		};

		// Constraint limits
		float[] twist_angle = {
			0.0f,		// Lower Body (unused, there's no parent)
			5.0f,		// Mid Body
			5.0f,		// Upper Body
			90.0f,		// Head
			45.0f,		// Upper Arm L
			45.0f,		// Upper Arm R
			45.0f,		// Lower Arm L
			45.0f,		// Lower Arm R
			45.0f,		// Upper Leg L
			45.0f,		// Upper Leg R
			45.0f,		// Lower Leg L
			45.0f,		// Lower Leg R
		};

		float[] normal_angle = {
			0.0f,		// Lower Body (unused, there's no parent)
			10.0f,		// Mid Body
			10.0f,		// Upper Body
			45.0f,		// Head
			90.0f,		// Upper Arm L
			90.0f,		// Upper Arm R
			0.0f,		// Lower Arm L
			0.0f,		// Lower Arm R
			45.0f,		// Upper Leg L
			45.0f,		// Upper Leg R
			0.0f,		// Lower Leg L
			0.0f,		// Lower Leg R
		};

		float[] plane_angle = {
			0.0f,		// Lower Body (unused, there's no parent)
			10.0f,		// Mid Body
			10.0f,		// Upper Body
			45.0f,		// Head
			45.0f,		// Upper Arm L
			45.0f,		// Upper Arm R
			90.0f,		// Lower Arm L
			90.0f,		// Lower Arm R
			45.0f,		// Upper Leg L
			45.0f,		// Upper Leg R
			60.0f,		// Lower Leg L (cheating here, a knee is not symmetric, we should have rotated the twist axis)
			60.0f,		// Lower Leg R
		};

		// Create ragdoll settings
		RagdollSettings settings = new RagdollSettings();
		settings.Skeleton = skeleton;
		settings.Parts.Resize(skeleton.JointCount);
		for (int p = 0; p < skeleton.JointCount; ++p)
		{
			RagdollSettings.Part part = settings.Parts[p];
			part.SetShape(shapes[p]);
			part.Position = positions[p];
			part.Rotation = rotations[p];
			part.MotionType = MotionType.Dynamic;
			part.mObjectLayer = Layers.MOVING;

			// First part is the root, doesn't have a parent and doesn't have a constraint
			if (p > 0)
			{
				SwingTwistConstraintSettings constraint = new SwingTwistConstraintSettings();
				constraint.DrawConstraintSize = 0.1f;
				constraint.Position1 = constraint.Position2 = constraint_positions[p];
				constraint.TwistAxis1 = constraint.TwistAxis2 = twist_axis[p];
				constraint.PlaneAxis1 = constraint.PlaneAxis2 = Vec3.AxisZ();
				constraint.TwistMinAngle = -DegreesToRadians(twist_angle[p]);
				constraint.TwistMaxAngle = DegreesToRadians(twist_angle[p]);
				constraint.NormalHalfConeAngle = DegreesToRadians(normal_angle[p]);
				constraint.PlaneHalfConeAngle = DegreesToRadians(plane_angle[p]);
				part.ToParent = constraint;
			}
		}

		// Optional: Stabilize the inertia of the limbs
		settings.Stabilize();

		// Optional: Calculate constraint priorities to give more priority to the root
		settings.CalculateConstraintPriorities();

		// Disable parent child collisions so that we don't get collisions between constrained bodies
		settings.DisableParentChildCollisions();

		// Calculate the map needed for GetBodyIndexToConstraintIndex()
		settings.CalculateBodyIndexToConstraintIndex();

		return settings;
	}
}
