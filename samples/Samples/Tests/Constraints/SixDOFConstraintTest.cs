// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class SixDOFConstraintTest : Test
{
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// Convert limits to settings class
		for (int i = 0; i < (int)SixDOFConstraintSettings.Axis.Num; ++i)
			if (sEnableLimits[i])
				sSettings.SetLimitedAxis((SixDOFConstraintSettings.Axis)i, sLimitMin[i], sLimitMax[i]);
			else
				sSettings.MakeFreeAxis((SixDOFConstraintSettings.Axis)i);

		// Create group filter
		GroupFilterTable group_filter = new GroupFilterTable();

		// Create box
		float half_box_height = 1.5f;
		RVec3 position = new RVec3(0, 25, 0);
		BoxShape box = new BoxShape(new Vec3(0.5f, half_box_height, 0.25f));

		// Create static body
		Body body1 = mBodyInterface.CreateBody(new BodyCreationSettings(box, position, Quat.Identity(), MotionType.Static, Layers.NON_MOVING));
		body1.SetCollisionGroup(new CollisionGroup(group_filter, 0, 0));
		mBodyInterface.AddBody(body1.ID, Activation.DontActivate);

		// Create dynamic body
		Body body2 = mBodyInterface.CreateBody(new BodyCreationSettings(box, position - new Vec3(0, 2.0f * half_box_height, 0), Quat.Identity(), MotionType.Dynamic, Layers.MOVING));
		body2.SetCollisionGroup(new CollisionGroup(group_filter, 0, 0));
		body2.SetAllowSleeping(false);
		mBodyInterface.AddBody(body2.ID, Activation.Activate);

		// Set constraint position
		sSettings.Position1 = sSettings.Position2 = position - new Vec3(0, half_box_height, 0);

		// Set force limits
		for (int i = 0; i < 3; ++i)
			sSettings.mMotorSettings[i].SetForceLimit(sMaxMotorAcceleration / body2.GetMotionProperties().GetInverseMass());

		// Create constraint
		mConstraint = (SixDOFConstraint)sSettings.Create(body1, body2);
		mPhysicsSystem.AddConstraint(mConstraint);
	}

	public override void GetInitialCamera(ref CameraState ioState)
	{
		ioState.mPos = new RVec3(4, 30, 4);
		ioState.mForward = new Vec3(-1, -1, -1).Normalized();
	}

	public override bool HasSettingsMenu() { return true; }

	public override void CreateSettingsMenu(DebugUI inUI, UIElement inSubMenu)
	{
		List<string> labels = ["Translation X", "Translation Y", "Translation Z", "Rotation X", "Rotation Y", "Rotation Z"];
		List<string> motor_states = ["Off", "Velocity", "Position", "PositionAndVelocity"];
		List<string> swing_types = ["Cone", "Pyramid"];

		inUI.CreateTextButton(inSubMenu, "Configuration Settings (Limits)", () => {
			UIElement configuration_settings = inUI.CreateMenu();

			inUI.CreateComboBox(configuration_settings, "Swing Type", swing_types, (int)sSettings.SwingType, (int inItem) => { sSettings.SwingType = (SwingType)inItem; });

			for (int i_loop = 0; i_loop < 3; ++i_loop)
			{
				int i = i_loop;
				inUI.CreateCheckBox(configuration_settings, "Enable Limits " + labels[i], sEnableLimits[i], (UICheckBox.EState inState) => { sEnableLimits[i] = inState == UICheckBox.STATE_CHECKED; });
				inUI.CreateSlider(configuration_settings, "Limit Min", sLimitMin[i], -5.0f, 5.0f, 0.1f, (float inValue) => { sLimitMin[i] = inValue; });
				inUI.CreateSlider(configuration_settings, "Limit Max", sLimitMax[i], -5.0f, 5.0f, 0.1f, (float inValue) => { sLimitMax[i] = inValue; });
				inUI.CreateSlider(configuration_settings, "Limit Frequency (Hz)", sSettings.LimitsSpringSettings[i].Frequency, 0.0f, 20.0f, 0.1f, (float inValue) => { sSettings.LimitsSpringSettings[i].Frequency = inValue; });
				inUI.CreateSlider(configuration_settings, "Limit Damping", sSettings.LimitsSpringSettings[i].Damping, 0.0f, 2.0f, 0.01f, (float inValue) => { sSettings.LimitsSpringSettings[i].Damping = inValue; });
			}

			for (int i_loop = 3; i_loop < 6; ++i_loop)
			{
				int i = i_loop;
				inUI.CreateCheckBox(configuration_settings, "Enable Limits " + labels[i], sEnableLimits[i], (UICheckBox.EState inState) => { sEnableLimits[i] = inState == UICheckBox.STATE_CHECKED; });
				inUI.CreateSlider(configuration_settings, "Limit Min", RadiansToDegrees(sLimitMin[i]), -180.0f, 180.0f, 1.0f, (float inValue) => { sLimitMin[i] = DegreesToRadians(inValue); });
				inUI.CreateSlider(configuration_settings, "Limit Max", RadiansToDegrees(sLimitMax[i]), -180.0f, 180.0f, 1.0f, (float inValue) => { sLimitMax[i] = DegreesToRadians(inValue); });
			}

			inUI.CreateTextButton(configuration_settings, "Accept Changes", () => { RestartTest(); });

			inUI.ShowMenu(configuration_settings);
		});

		inUI.CreateTextButton(inSubMenu, "Configuration Settings (Other)", () => {
			UIElement configuration_settings = inUI.CreateMenu();

			for (int i_loop = 0; i_loop < 6; ++i_loop)
			{
				int i = i_loop;
				inUI.CreateSlider(configuration_settings, "Max Friction " + labels[i], sSettings.MaxFriction[i], 0.0f, 500.0f, 1.0f, (float inValue) => { sSettings.MaxFriction[i] = inValue; });
			}

			for (int i_loop = 0; i_loop < 6; ++i_loop)
			{
				int i = i_loop;
				inUI.CreateSlider(configuration_settings, "Motor Frequency " + labels[i] + " (Hz)", sSettings.mMotorSettings[i].SpringSettings.Frequency, 0.0f, 20.0f, 0.1f, (float inValue) => { sSettings.mMotorSettings[i].SpringSettings.Frequency = inValue; });
			}

			for (int i_loop = 0; i_loop < 6; ++i_loop)
			{
				int i = i_loop;
				inUI.CreateSlider(configuration_settings, "Motor Damping " + labels[i], sSettings.mMotorSettings[i].SpringSettings.Damping, 0.0f, 2.0f, 0.01f, (float inValue) => { sSettings.mMotorSettings[i].SpringSettings.Damping = inValue; });
			}

			inUI.CreateSlider(configuration_settings, "Motor Max Acceleration (m/s^2)", sMaxMotorAcceleration, 0.0f, 250.0f, 1.0f, (float inValue) => { sMaxMotorAcceleration = inValue; });

			inUI.CreateTextButton(configuration_settings, "Accept Changes", () => { RestartTest(); });

			inUI.ShowMenu(configuration_settings);
		});

		inUI.CreateTextButton(inSubMenu, "Runtime Settings", () => {
			UIElement runtime_settings = inUI.CreateMenu();

			for (int i_loop = 0; i_loop < 3; ++i_loop)
			{
				int i = i_loop;
				SixDOFConstraintSettings.Axis axis = (SixDOFConstraintSettings.Axis)((int)SixDOFConstraintSettings.Axis.TranslationX + i);

				UIComboBox combo = inUI.CreateComboBox(runtime_settings, "Motor " + labels[i], motor_states, (int)mConstraint.GetMotorState(axis), (int inItem) => { mConstraint.SetMotorState(axis, (MotorState)inItem); });
				combo.SetDisabled(sSettings.IsFixedAxis(axis));

				UISlider velocity = inUI.CreateSlider(runtime_settings, "Target Velocity", mConstraint.TargetVelocityCS[(uint)i], -10.0f, 10.0f, 0.1f, (float inValue) => {
					Vec3 v = mConstraint.TargetVelocityCS;
					v.SetComponent((uint)i, inValue);
					mConstraint.TargetVelocityCS = v; });
				velocity.SetDisabled(sSettings.IsFixedAxis(axis));

				UISlider position = inUI.CreateSlider(runtime_settings, "Target Position", mConstraint.TargetPositionCS[(uint)i], -10.0f, 10.0f, 0.1f, (float inValue) => {
					Vec3 v = mConstraint.TargetPositionCS;
					v.SetComponent((uint)i, inValue);
					mConstraint.TargetPositionCS = v; });
				position.SetDisabled(sSettings.IsFixedAxis(axis));
			}

			for (int i_loop = 0; i_loop < 3; ++i_loop)
			{
				int i = i_loop;
				SixDOFConstraintSettings.Axis axis = (SixDOFConstraintSettings.Axis)((int)SixDOFConstraintSettings.Axis.RotationX + i);

				inUI.CreateComboBox(runtime_settings, "Motor " + labels[(int)axis], motor_states, (int)mConstraint.GetMotorState(axis), (int inItem) => { mConstraint.SetMotorState(axis, (MotorState)inItem); });

				inUI.CreateSlider(runtime_settings, "Target Velocity", RadiansToDegrees(mConstraint.TargetAngularVelocityCS[(uint)i]), -90.0f, 90.0f, 1.0f, (float inValue) => {
					Vec3 v = mConstraint.TargetAngularVelocityCS;
					v.SetComponent((uint)i, DegreesToRadians(inValue));
					mConstraint.TargetAngularVelocityCS = v; });

				inUI.CreateSlider(runtime_settings, "Target Position", RadiansToDegrees(mTargetOrientationCS[(uint)i]), -180.0f, 180.0f, 1.0f, (float inValue) => {
					mTargetOrientationCS.SetComponent((uint)i, DegreesToRadians(Clamp(inValue, -179.99f, 179.99f))); // +/- 180 degrees is ambiguous, so add a little bit of a margin
					mConstraint.SetTargetOrientationCS(Quat.EulerAngles(mTargetOrientationCS)); });
			}

			inUI.ShowMenu(runtime_settings);
		});
	}

	// using SettingsRef = Ref<SixDOFConstraintSettings>;
	// using EAxis = SixDOFConstraintSettings::EAxis;

	private static float[] sLimitMin = [0, 0, 0, 0, 0, 0];
	private static float[] sLimitMax = [0, 0, 0, 0, 0, 0];
	private static bool[] sEnableLimits = [true, true, true, true, true, true];

	private static SixDOFConstraintSettings sSettings_settings = new SixDOFConstraintSettings();
	private static SixDOFConstraintSettings sSettings = ((System.Func<SixDOFConstraintSettings>)(() =>
	{
		sSettings_settings.AxisX1 = sSettings_settings.AxisX2 = -Vec3.AxisY();
		sSettings_settings.AxisY1 = sSettings_settings.AxisY2 = Vec3.AxisZ();
		for (int i = 0; i < 6; ++i)
			sSettings_settings.mMotorSettings[i] = new MotorSettings(10.0f, 2.0f);
		return sSettings_settings;
	}))();

	private static float sMaxMotorAcceleration = 250.0f;

	private Vec3 mTargetOrientationCS = Vec3.Zero();

	private SixDOFConstraint mConstraint;
}
