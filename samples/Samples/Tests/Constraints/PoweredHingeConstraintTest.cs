// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

public class PoweredHingeConstraintTest : Test
{
	[SkipLocalsInit]
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// Create group filter
		GroupFilterTable group_filter = new GroupFilterTable();

		// Create box
		float box_size = 4.0f;
		Shape box = new BoxShape(Vec3.Replicate(0.5f * box_size));

		RVec3 body1_position = new RVec3(0, 10, 0);
		Body body1 = mBodyInterface.CreateBody(new BodyCreationSettings(box, body1_position, Quat.Identity(), MotionType.Static, Layers.NON_MOVING));
		body1.SetCollisionGroup(new CollisionGroup(group_filter, 0, 0));
		mBodyInterface.AddBody(body1.ID, Activation.DontActivate);

		RVec3 body2_position = body1_position + new Vec3(box_size, 0, 0);
		Body body2 = mBodyInterface.CreateBody(new BodyCreationSettings(box, body2_position, Quat.Identity(), MotionType.Dynamic, Layers.MOVING));
		body2.SetCollisionGroup(new CollisionGroup(group_filter, 0, 0));
		body2.GetMotionProperties().SetLinearDamping(0.0f);
		body2.GetMotionProperties().SetAngularDamping(0.0f);
		body2.SetAllowSleeping(false);
		mBodyInterface.AddBody(body2.ID, Activation.Activate);

		RVec3 constraint_position = body1_position + new Vec3(0.5f * box_size, 0, 0.5f * box_size);

		HingeConstraintSettings settings = new HingeConstraintSettings();
		settings.Point1 = settings.Point2 = constraint_position;
		settings.HingeAxis1 = settings.HingeAxis2 = Vec3.AxisY();
		settings.NormalAxis1 = settings.NormalAxis2 = Vec3.AxisX();
		mConstraint = (HingeConstraint)settings.Create(body1, body2);
		mPhysicsSystem.AddConstraint(mConstraint);

		// Calculate inertia of body 2 as seen from the constraint
		MassProperties body2_inertia_from_constraint;
		Unsafe.SkipInit(out body2_inertia_from_constraint);
		body2_inertia_from_constraint.Mass = 1.0f / body2.GetMotionProperties().GetInverseMass();
		body2_inertia_from_constraint.Inertia = body2.GetMotionProperties().GetLocalSpaceInverseInertia().Inversed3x3();
		body2_inertia_from_constraint.Translate((Vec3)(body2_position - constraint_position));
		mInertiaBody2AsSeenFromConstraint = (body2_inertia_from_constraint.Inertia * Vec3.AxisY()).Length();
	}

	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		// Torque = Inertia * Angular Acceleration (alpha)
		ref MotorSettings motor_settings = ref mConstraint.GetMotorSettings();
		motor_settings.SetTorqueLimit(mInertiaBody2AsSeenFromConstraint * sMaxAngularAcceleration);
		mConstraint.SetMotorState(sMotorState);
		mConstraint.TargetAngularVelocity = sTargetAngularVelocity;
		mConstraint.SetTargetAngle(sTargetAngle);
		mConstraint.MaxFrictionTorque = mInertiaBody2AsSeenFromConstraint * sMaxFrictionAngularAcceleration;
		switch (sSpringMode)
		{
		case SpringMode.FrequencyAndDamping:
			motor_settings.SpringSettings.Mode = SpringMode.FrequencyAndDamping;
			motor_settings.SpringSettings.Frequency = sFrequency;
			motor_settings.SpringSettings.Damping = sDampingRatio;
			break;

		case SpringMode.StiffnessAndDamping:
			motor_settings.SpringSettings.Mode = SpringMode.StiffnessAndDamping;
			motor_settings.SpringSettings.Frequency = mInertiaBody2AsSeenFromConstraint * sStiffness; // Make sStiffness mass independent to avoid having to work with really large numbers
			motor_settings.SpringSettings.Damping = mInertiaBody2AsSeenFromConstraint * sDamping;
			break;

		case SpringMode.MassNormalizedStiffnessAndDamping:
			motor_settings.SpringSettings.Mode = SpringMode.MassNormalizedStiffnessAndDamping;
			motor_settings.SpringSettings.Frequency = sStiffness;
			motor_settings.SpringSettings.Damping = sDamping;
			break;
		}

		// Draw state
		float angle = mConstraint.GetCurrentAngle();
		float velocity = mConstraint.GetBody2().GetAngularVelocity().GetY();
		mDebugRenderer.DrawText3D(mConstraint.GetBody2().GetPosition(), string.Create(CultureInfo.InvariantCulture, $"Angle: {(double)RadiansToDegrees(angle):F1} deg, Velocity: {(double)RadiansToDegrees(velocity):F1} deg/s"), Color.White, 1.0f);
	}

	public override bool HasSettingsMenu() { return true; }

	public override void CreateSettingsMenu(DebugUI inUI, UIElement inSubMenu)
	{
		inUI.CreateComboBox(inSubMenu, "Motor", [ "Off", "Velocity", "Position", "PositionAndVelocity" ], (int)sMotorState, (int inItem) => { sMotorState = (MotorState)inItem; });
		inUI.CreateSlider(inSubMenu, "Target Angle (deg)", RadiansToDegrees(sTargetAngle), -180.0f, 180.0f, 1.0f, (float inValue) => { sTargetAngle = DegreesToRadians(inValue); });
		inUI.CreateSlider(inSubMenu, "Target Angular Velocity (deg/s)", RadiansToDegrees(sTargetAngularVelocity), -90.0f, 90.0f, 1.0f, (float inValue) => { sTargetAngularVelocity = DegreesToRadians(inValue); });
		inUI.CreateSlider(inSubMenu, "Max Angular Acceleration (deg/s^2)", RadiansToDegrees(sMaxAngularAcceleration), 0.0f, 3600.0f, 10.0f, (float inValue) => { sMaxAngularAcceleration = DegreesToRadians(inValue); });
		inUI.CreateComboBox(inSubMenu, "SpringMode", [ "FrequencyAndDamping", "StiffnessAndDamping", "NormStiffAndDamp" ], (int)sSpringMode, (int inItem) => { sSpringMode = (SpringMode)inItem; });
		inUI.CreateSlider(inSubMenu, "Frequency (Hz)", sFrequency, 0.0f, 20.0f, 0.1f, (float inValue) => { sFrequency = inValue; });
		inUI.CreateSlider(inSubMenu, "Damping Ratio", sDampingRatio, 0.0f, 2.0f, 0.01f, (float inValue) => { sDamping = inValue; });
		inUI.CreateSlider(inSubMenu, "Stiffness", sStiffness, 0.0f, 200.0f, 0.1f, (float inValue) => { sStiffness = inValue; });
		inUI.CreateSlider(inSubMenu, "Damping", sDamping, 0.0f, 100.0f, 0.1f, (float inValue) => { sDamping = inValue; });
		inUI.CreateSlider(inSubMenu, "Max Friction Angular Acceleration (deg/s^2)", RadiansToDegrees(sMaxFrictionAngularAcceleration), 0.0f, 90.0f, 1.0f, (float inValue) => { sMaxFrictionAngularAcceleration = DegreesToRadians(inValue); });
	}

	private static MotorState sMotorState = MotorState.Velocity;
	private static float sTargetAngle = 0.0f;
	private static float sTargetAngularVelocity = DegreesToRadians(25);
	private static float sMaxAngularAcceleration = DegreesToRadians(3600.0f);
	private static float sMaxFrictionAngularAcceleration = 0.0f;
	private static SpringMode sSpringMode = SpringMode.FrequencyAndDamping;
	private static float sFrequency = 2.0f;
	private static float sDampingRatio = 1.0f;
	private static float sStiffness = 150.0f;
	private static float sDamping = 25.0f;

	private HingeConstraint mConstraint = null;
	private float mInertiaBody2AsSeenFromConstraint;
}
