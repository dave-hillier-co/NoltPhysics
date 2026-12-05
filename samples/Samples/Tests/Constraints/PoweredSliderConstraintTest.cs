// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

public class PoweredSliderConstraintTest : Test
{
	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// Create group filter
		GroupFilterTable group_filter = new GroupFilterTable();

		// Create box
		float box_size = 4.0f;
		Shape box = new BoxShape(Vec3.Replicate(0.5f * box_size));

		RVec3 position = new RVec3(0, 10, 0);
		Body body1 = mBodyInterface.CreateBody(new BodyCreationSettings(box, position, Quat.Identity(), MotionType.Static, Layers.NON_MOVING));
		body1.SetCollisionGroup(new CollisionGroup(group_filter, 0, 0));
		mBodyInterface.AddBody(body1.ID, Activation.DontActivate);

		position += new Vec3(box_size + 10.0f, 0, 0);

		mBody2 = mBodyInterface.CreateBody(new BodyCreationSettings(box, position, Quat.Identity(), MotionType.Dynamic, Layers.MOVING));
		mBody2.SetCollisionGroup(new CollisionGroup(group_filter, 0, 0));
		mBody2.GetMotionProperties().SetLinearDamping(0.0f);
		mBody2.SetAllowSleeping(false);
		mBodyInterface.AddBody(mBody2.ID, Activation.Activate);

		SliderConstraintSettings settings = new SliderConstraintSettings();
		settings.AutoDetectPoint = true;
		settings.SetSliderAxis(Vec3.AxisX());
		settings.LimitsMin = -5.0f;
		settings.LimitsMax = 100.0f;
		mConstraint = (SliderConstraint)settings.Create(body1, mBody2);
		mPhysicsSystem.AddConstraint(mConstraint);
	}

	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		ref MotorSettings motor_settings = ref mConstraint.GetMotorSettings();
		motor_settings.SetForceLimit(sMaxMotorAcceleration / mBody2.GetMotionProperties().GetInverseMass()); // F = m * a
		motor_settings.SpringSettings.Frequency = sFrequency;
		motor_settings.SpringSettings.Damping = sDamping;
		mConstraint.SetMotorState(sMotorState);
		mConstraint.TargetVelocity = sTargetVelocity;
		mConstraint.SetTargetPosition(sTargetPosition);
		mConstraint.MaxFrictionForce = sMaxFrictionAcceleration / mBody2.GetMotionProperties().GetInverseMass();
		switch (sSpringMode)
		{
		case SpringMode.FrequencyAndDamping:
			motor_settings.SpringSettings.Mode = SpringMode.FrequencyAndDamping;
			motor_settings.SpringSettings.Frequency = sFrequency;
			motor_settings.SpringSettings.Damping = sDampingRatio;
			break;

		case SpringMode.StiffnessAndDamping:
			motor_settings.SpringSettings.Mode = SpringMode.StiffnessAndDamping;
			motor_settings.SpringSettings.Frequency = sStiffness / mBody2.GetMotionProperties().GetInverseMass(); // Make sStiffness mass independent to avoid having to work with really large numbers
			motor_settings.SpringSettings.Damping = sDamping / mBody2.GetMotionProperties().GetInverseMass();
			break;

		case SpringMode.MassNormalizedStiffnessAndDamping:
			motor_settings.SpringSettings.Mode = SpringMode.MassNormalizedStiffnessAndDamping;
			motor_settings.SpringSettings.Frequency = sStiffness;
			motor_settings.SpringSettings.Damping = sDamping;
			break;
		}

		// Draw state
		float position = mConstraint.GetCurrentPosition();
		float velocity = mConstraint.GetBody2().GetLinearVelocity().GetX();
		mDebugRenderer.DrawText3D(mConstraint.GetBody2().GetPosition(), string.Create(CultureInfo.InvariantCulture, $"Position: {(double)position:F1}, Velocity: {(double)velocity:F1} m/s"), Color.White, 1.0f);
	}

	public override bool HasSettingsMenu()
	{
		return true;
	}

	public override void CreateSettingsMenu(DebugUI inUI, UIElement inSubMenu)
	{
		inUI.CreateComboBox(inSubMenu, "Motor", ["Off", "Velocity", "Position", "PositionAndVelocity"], (int)sMotorState, (int inItem) => { sMotorState = (MotorState)inItem; });
		inUI.CreateSlider(inSubMenu, "Target Position (m)", sTargetPosition, -5.0f, 20.0f, 0.1f, (float inValue) => { sTargetPosition = inValue; });
		inUI.CreateSlider(inSubMenu, "Target Velocity (m/s)", sTargetVelocity, -10.0f, 10.0f, 0.1f, (float inValue) => { sTargetVelocity = inValue; });
		inUI.CreateSlider(inSubMenu, "Max Acceleration (m/s^2)", sMaxMotorAcceleration, 0.0f, 250.0f, 1.0f, (float inValue) => { sMaxMotorAcceleration = inValue; });
		inUI.CreateComboBox(inSubMenu, "SpringMode", ["FrequencyAndDamping", "StiffnessAndDamping", "NormStiffAndDamp"], (int)sSpringMode, (int inItem) => { sSpringMode = (SpringMode)inItem; });
		inUI.CreateSlider(inSubMenu, "Frequency (Hz)", sFrequency, 0.0f, 20.0f, 0.1f, (float inValue) => { sFrequency = inValue; });
		inUI.CreateSlider(inSubMenu, "Damping Ratio", sDampingRatio, 0.0f, 2.0f, 0.01f, (float inValue) => { sDamping = inValue; });
		inUI.CreateSlider(inSubMenu, "Stiffness", sStiffness, 0.0f, 200.0f, 0.1f, (float inValue) => { sStiffness = inValue; });
		inUI.CreateSlider(inSubMenu, "Damping", sDamping, 0.0f, 100.0f, 0.1f, (float inValue) => { sDamping = inValue; });
		inUI.CreateSlider(inSubMenu, "Max Friction Acceleration (m/s^2)", sMaxFrictionAcceleration, 0.0f, 10.0f, 0.1f, (float inValue) => { sMaxFrictionAcceleration = inValue; });
	}

	private static MotorState sMotorState = MotorState.Velocity;
	private static float sTargetPosition = 0.0f;
	private static float sTargetVelocity = 1.0f;
	private static float sMaxMotorAcceleration = 250.0f;
	private static float sMaxFrictionAcceleration = 0.0f;
	private static SpringMode sSpringMode = SpringMode.FrequencyAndDamping;
	private static float sFrequency = 2.0f;
	private static float sDampingRatio = 1.0f;
	private static float sStiffness = 150.0f;
	private static float sDamping = 25.0f;

	private Body? mBody2 = null;
	private SliderConstraint? mConstraint = null;
}
