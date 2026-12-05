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
		for (int i = 0; i < (int)SixDOFConstraintSettings.EAxis.Num; ++i)
			if (sEnableLimits[i])
				sSettings.SetLimitedAxis((SixDOFConstraintSettings.EAxis)i, sLimitMin[i], sLimitMax[i]);
			else
				sSettings.MakeFreeAxis((SixDOFConstraintSettings.EAxis)i);

		// Create group filter
		GroupFilterTable group_filter = new GroupFilterTable();

		// Create box
		float half_box_height = 1.5f;
		RVec3 position = new RVec3(0, 25, 0);
		BoxShape box = new BoxShape(new Vec3(0.5f, half_box_height, 0.25f));

		// Create static body
		Body body1 = mBodyInterface.CreateBody(new BodyCreationSettings(box, position, Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING));
		body1.SetCollisionGroup(new CollisionGroup(group_filter, 0, 0));
		mBodyInterface.AddBody(body1.GetID(), EActivation.DontActivate);

		// Create dynamic body
		Body body2 = mBodyInterface.CreateBody(new BodyCreationSettings(box, position - new Vec3(0, 2.0f * half_box_height, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING));
		body2.SetCollisionGroup(new CollisionGroup(group_filter, 0, 0));
		body2.SetAllowSleeping(false);
		mBodyInterface.AddBody(body2.GetID(), EActivation.Activate);

		// Set constraint position
		sSettings.mPosition1 = sSettings.mPosition2 = position - new Vec3(0, half_box_height, 0);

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

	// PORT-TODO(type): inUI is a pointer to a struct kind that the lambdas below capture by value; a C# lambda cannot capture a ref parameter
	public override void CreateSettingsMenu(ref DebugUI inUI, UIElement inSubMenu)
	{
		List<string> labels = ["Translation X", "Translation Y", "Translation Z", "Rotation X", "Rotation Y", "Rotation Z"];
		List<string> motor_states = ["Off", "Velocity", "Position", "PositionAndVelocity"];
		List<string> swing_types = ["Cone", "Pyramid"];

		inUI.CreateTextButton(inSubMenu, "Configuration Settings (Limits)", () => {
			UIElement configuration_settings = inUI.CreateMenu();

			inUI.CreateComboBox(configuration_settings, "Swing Type", swing_types, (int)sSettings.mSwingType, (int inItem) => { sSettings.mSwingType = (ESwingType)inItem; });

			// PORT-TODO(other): the lambdas in this loop capture the loop variable i by value in C++; C# captures the one shared loop variable
			for (int i = 0; i < 3; ++i)
			{
				inUI.CreateCheckBox(configuration_settings, "Enable Limits " + labels[i], sEnableLimits[i], (UICheckBox.EState inState) => { sEnableLimits[i] = inState == UICheckBox.STATE_CHECKED; });
				inUI.CreateSlider(configuration_settings, "Limit Min", sLimitMin[i], -5.0f, 5.0f, 0.1f, (float inValue) => { sLimitMin[i] = inValue; });
				inUI.CreateSlider(configuration_settings, "Limit Max", sLimitMax[i], -5.0f, 5.0f, 0.1f, (float inValue) => { sLimitMax[i] = inValue; });
				inUI.CreateSlider(configuration_settings, "Limit Frequency (Hz)", sSettings.mLimitsSpringSettings[i].mFrequency, 0.0f, 20.0f, 0.1f, (float inValue) => { sSettings.mLimitsSpringSettings[i].mFrequency = inValue; });
				inUI.CreateSlider(configuration_settings, "Limit Damping", sSettings.mLimitsSpringSettings[i].mDamping, 0.0f, 2.0f, 0.01f, (float inValue) => { sSettings.mLimitsSpringSettings[i].mDamping = inValue; });
			}

			// PORT-TODO(other): the lambdas in this loop capture the loop variable i by value in C++; C# captures the one shared loop variable
			for (int i = 3; i < 6; ++i)
			{
				inUI.CreateCheckBox(configuration_settings, "Enable Limits " + labels[i], sEnableLimits[i], (UICheckBox.EState inState) => { sEnableLimits[i] = inState == UICheckBox.STATE_CHECKED; });
				inUI.CreateSlider(configuration_settings, "Limit Min", RadiansToDegrees(sLimitMin[i]), -180.0f, 180.0f, 1.0f, (float inValue) => { sLimitMin[i] = DegreesToRadians(inValue); });
				inUI.CreateSlider(configuration_settings, "Limit Max", RadiansToDegrees(sLimitMax[i]), -180.0f, 180.0f, 1.0f, (float inValue) => { sLimitMax[i] = DegreesToRadians(inValue); });
			}

			inUI.CreateTextButton(configuration_settings, "Accept Changes", () => { RestartTest(); });

			inUI.ShowMenu(configuration_settings);
		});

		inUI.CreateTextButton(inSubMenu, "Configuration Settings (Other)", () => {
			UIElement configuration_settings = inUI.CreateMenu();

			// PORT-TODO(other): the lambdas in this loop capture the loop variable i by value in C++; C# captures the one shared loop variable
			for (int i = 0; i < 6; ++i)
				inUI.CreateSlider(configuration_settings, "Max Friction " + labels[i], sSettings.mMaxFriction[i], 0.0f, 500.0f, 1.0f, (float inValue) => { sSettings.mMaxFriction[i] = inValue; });

			// PORT-TODO(other): the lambda in this loop captures the loop variable i by value in C++; C# captures the one shared loop variable
			for (int i = 0; i < 6; ++i)
				inUI.CreateSlider(configuration_settings, "Motor Frequency " + labels[i] + " (Hz)", sSettings.mMotorSettings[i].mSpringSettings.mFrequency, 0.0f, 20.0f, 0.1f, (float inValue) => { sSettings.mMotorSettings[i].mSpringSettings.mFrequency = inValue; });

			// PORT-TODO(other): the lambda in this loop captures the loop variable i by value in C++; C# captures the one shared loop variable
			for (int i = 0; i < 6; ++i)
				inUI.CreateSlider(configuration_settings, "Motor Damping " + labels[i], sSettings.mMotorSettings[i].mSpringSettings.mDamping, 0.0f, 2.0f, 0.01f, (float inValue) => { sSettings.mMotorSettings[i].mSpringSettings.mDamping = inValue; });

			inUI.CreateSlider(configuration_settings, "Motor Max Acceleration (m/s^2)", sMaxMotorAcceleration, 0.0f, 250.0f, 1.0f, (float inValue) => { sMaxMotorAcceleration = inValue; });

			inUI.CreateTextButton(configuration_settings, "Accept Changes", () => { RestartTest(); });

			inUI.ShowMenu(configuration_settings);
		});

		inUI.CreateTextButton(inSubMenu, "Runtime Settings", () => {
			UIElement runtime_settings = inUI.CreateMenu();

			// PORT-TODO(other): the lambdas in this loop capture the loop variable i by value in C++; C# captures the one shared loop variable
			for (int i = 0; i < 3; ++i)
			{
				SixDOFConstraintSettings.EAxis axis = (SixDOFConstraintSettings.EAxis)((int)SixDOFConstraintSettings.EAxis.TranslationX + i);

				UIComboBox combo = inUI.CreateComboBox(runtime_settings, "Motor " + labels[i], motor_states, (int)mConstraint.GetMotorState(axis), (int inItem) => { mConstraint.SetMotorState(axis, (EMotorState)inItem); });
				combo.SetDisabled(sSettings.IsFixedAxis(axis));

				UISlider velocity = inUI.CreateSlider(runtime_settings, "Target Velocity", mConstraint.GetTargetVelocityCS()[i], -10.0f, 10.0f, 0.1f, (float inValue) => {
					Vec3 v = mConstraint.GetTargetVelocityCS();
					v.SetComponent(i, inValue);
					mConstraint.SetTargetVelocityCS(v); });
				velocity.SetDisabled(sSettings.IsFixedAxis(axis));

				UISlider position = inUI.CreateSlider(runtime_settings, "Target Position", mConstraint.GetTargetPositionCS()[i], -10.0f, 10.0f, 0.1f, (float inValue) => {
					Vec3 v = mConstraint.GetTargetPositionCS();
					v.SetComponent(i, inValue);
					mConstraint.SetTargetPositionCS(v); });
				position.SetDisabled(sSettings.IsFixedAxis(axis));
			}

			// PORT-TODO(other): the lambdas in this loop capture the loop variable i by value in C++; C# captures the one shared loop variable
			for (int i = 0; i < 3; ++i)
			{
				SixDOFConstraintSettings.EAxis axis = (SixDOFConstraintSettings.EAxis)((int)SixDOFConstraintSettings.EAxis.RotationX + i);

				inUI.CreateComboBox(runtime_settings, "Motor " + labels[(int)axis], motor_states, (int)mConstraint.GetMotorState(axis), (int inItem) => { mConstraint.SetMotorState(axis, (EMotorState)inItem); });

				inUI.CreateSlider(runtime_settings, "Target Velocity", RadiansToDegrees(mConstraint.GetTargetAngularVelocityCS()[i]), -90.0f, 90.0f, 1.0f, (float inValue) => {
					Vec3 v = mConstraint.GetTargetAngularVelocityCS();
					v.SetComponent(i, DegreesToRadians(inValue));
					mConstraint.SetTargetAngularVelocityCS(v); });

				inUI.CreateSlider(runtime_settings, "Target Position", RadiansToDegrees(mTargetOrientationCS[i]), -180.0f, 180.0f, 1.0f, (float inValue) => {
					mTargetOrientationCS.SetComponent(i, DegreesToRadians(Clamp(inValue, -179.99f, 179.99f))); // +/- 180 degrees is ambiguous, so add a little bit of a margin
					mConstraint.SetTargetOrientationCS(Quat.sEulerAngles(mTargetOrientationCS)); });
			}

			inUI.ShowMenu(runtime_settings);
		});
	}

	// using SettingsRef = Ref<SixDOFConstraintSettings>;
	// using EAxis = SixDOFConstraintSettings::EAxis;

	private static float[] sLimitMin = [0, 0, 0, 0, 0, 0];
	private static float[] sLimitMax = [0, 0, 0, 0, 0, 0];
	private static bool[] sEnableLimits = [true, true, true, true, true, true];

	// PORT-TODO(other): the source's function-local static of the initialiser lambda has no function name; it takes the name of the static member it initialises
	private static SixDOFConstraintSettings sSettings_settings = new SixDOFConstraintSettings();
	private static SixDOFConstraintSettings sSettings = (() =>
	{
		sSettings_settings.mAxisX1 = sSettings_settings.mAxisX2 = -Vec3.sAxisY();
		sSettings_settings.mAxisY1 = sSettings_settings.mAxisY2 = Vec3.sAxisZ();
		for (int i = 0; i < 6; ++i)
			sSettings_settings.mMotorSettings[i] = new MotorSettings(10.0f, 2.0f);
		return sSettings_settings;
	})();

	private static float sMaxMotorAcceleration = 250.0f;

	private Vec3 mTargetOrientationCS = Vec3.sZero();

	private SixDOFConstraint mConstraint;
}
