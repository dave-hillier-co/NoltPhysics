// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class PoweredSwingTwistConstraintTest : Test
{
	private static Vec3[] sBodyRotation = [Vec3.Zero(), Vec3.Zero()];
	private static MotorState sSwingMotorState = MotorState.Velocity;
	private static MotorState sTwistMotorState = MotorState.Velocity;
	private static Vec3 sTargetVelocityCS = new Vec3(DegreesToRadians(90), 0, 0);
	private static Vec3 sTargetOrientationCS = Vec3.Zero();
	private static float sMaxAngularAcceleration = DegreesToRadians(36000.0f);
	private static float sMaxFrictionAngularAcceleration = 0.0f;
	private static float sNormalHalfConeAngle = DegreesToRadians(60);
	private static float sPlaneHalfConeAngle = DegreesToRadians(45);
	private static float sTwistMinAngle = DegreesToRadians(-180);
	private static float sTwistMaxAngle = DegreesToRadians(180);
	private static float sFrequency = 10.0f;
	private static float sDamping = 2.0f;

	private SwingTwistConstraint? mConstraint = null;
	private float mInertiaBody2AsSeenFromConstraint;

	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// Create group filter
		GroupFilterTable group_filter = new GroupFilterTable();

		float half_box_height = 1.5f;
		Shape box = new BoxShape(new Vec3(0.25f, half_box_height, 0.5f));
		Quat body1_rotation = Quat.EulerAngles(sBodyRotation[0]);
		Quat body2_rotation = Quat.EulerAngles(sBodyRotation[1]) * body1_rotation;

		RVec3 body1_position = new RVec3(0, 20, 0);
		Body body1 = mBodyInterface.CreateBody(new BodyCreationSettings(box, body1_position, body1_rotation, MotionType.Static, Layers.NON_MOVING));
		body1.SetCollisionGroup(new CollisionGroup(group_filter, 0, 0));
		mBodyInterface.AddBody(body1.ID, Activation.DontActivate);

		RVec3 constraint_position = body1_position + body1_rotation * new Vec3(0, -half_box_height, 0);

		RVec3 body2_position = constraint_position + body2_rotation * new Vec3(0, -half_box_height, 0);
		Body body2 = mBodyInterface.CreateBody(new BodyCreationSettings(box, body2_position, body2_rotation, MotionType.Dynamic, Layers.MOVING));
		body2.SetCollisionGroup(new CollisionGroup(group_filter, 0, 0));
		body2.GetMotionProperties().SetLinearDamping(0.0f);
		body2.GetMotionProperties().SetAngularDamping(0.0f);
		body2.SetAllowSleeping(false);
		mBodyInterface.AddBody(body2.ID, Activation.Activate);

		SwingTwistConstraintSettings settings = new SwingTwistConstraintSettings();
		settings.NormalHalfConeAngle = sNormalHalfConeAngle;
		settings.PlaneHalfConeAngle = sPlaneHalfConeAngle;
		settings.TwistMinAngle = sTwistMinAngle;
		settings.TwistMaxAngle = sTwistMaxAngle;

		settings.Position1 = settings.Position2 = constraint_position;
		settings.TwistAxis1 = settings.TwistAxis2 = -body1_rotation.RotateAxisY();
		settings.PlaneAxis1 = settings.PlaneAxis2 = body1_rotation.RotateAxisX();

		mConstraint = (SwingTwistConstraint)settings.Create(body1, body2);
		mPhysicsSystem.AddConstraint(mConstraint);

		// Calculate inertia along the axis of the box, so that the acceleration of the motor / friction are correct for twist
		Mat44 body2_inertia = body2.GetMotionProperties().GetLocalSpaceInverseInertia().Inversed3x3();
		mInertiaBody2AsSeenFromConstraint = (body2_inertia * Vec3.AxisY()).Length();
	}

	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		// Torque = Inertia * Angular Acceleration (alpha)
		mConstraint.MaxFrictionTorque = mInertiaBody2AsSeenFromConstraint * sMaxFrictionAngularAcceleration;

		mConstraint.SetNormalHalfConeAngle(sNormalHalfConeAngle);
		mConstraint.SetPlaneHalfConeAngle(sPlaneHalfConeAngle);
		mConstraint.SetTwistMinAngle(sTwistMinAngle);
		mConstraint.SetTwistMaxAngle(sTwistMaxAngle);

		mConstraint.SetSwingMotorState(sSwingMotorState);
		mConstraint.SetTwistMotorState(sTwistMotorState);
		mConstraint.TargetAngularVelocityCS = sTargetVelocityCS;
		mConstraint.SetTargetOrientationCS(Quat.EulerAngles(sTargetOrientationCS));

		ref MotorSettings swing = ref mConstraint.SwingMotorSettings;
		swing.SetTorqueLimit(mInertiaBody2AsSeenFromConstraint * sMaxAngularAcceleration);
		swing.SpringSettings.Frequency = sFrequency;
		swing.SpringSettings.Damping = sDamping;

		ref MotorSettings twist = ref mConstraint.TwistMotorSettings;
		twist.SetTorqueLimit(mInertiaBody2AsSeenFromConstraint * sMaxAngularAcceleration);
		twist.SpringSettings.Frequency = sFrequency;
		twist.SpringSettings.Damping = sDamping;
	}

	public override void GetInitialCamera(ref CameraState ioState)
	{
		ioState.mPos = new RVec3(4, 25, 4);
		ioState.mForward = new Vec3(-1, -1, -1).Normalized();
	}

	public override bool HasSettingsMenu()
	{
		return true;
	}

	public override void CreateSettingsMenu(DebugUI inUI, UIElement inSubMenu)
	{
		List<string> axis_label = ["X", "Y", "Z"];
		List<string> constraint_label = ["Twist", "Plane", "Normal"];

		inUI.CreateTextButton(inSubMenu, "Configuration Settings", () => {
			UIElement configuration_settings = inUI.CreateMenu();

			for (int body = 0; body < 2; ++body)
				for (int axis = 0; axis < 3; ++axis)
				{
					int captured_body = body;
					int captured_axis = axis;
					inUI.CreateSlider(configuration_settings, "Body " + ConvertToString(body + 1) + " Rotation " + axis_label[axis] + " (deg)", RadiansToDegrees(sBodyRotation[body][(uint)axis]), -180.0f, 180.0f, 1.0f, (float inValue) => { sBodyRotation[captured_body].SetComponent((uint)captured_axis, DegreesToRadians(inValue)); });
				}

			inUI.CreateTextButton(configuration_settings, "Accept Changes", () => { RestartTest(); });

			inUI.ShowMenu(configuration_settings);
		});

		inUI.CreateTextButton(inSubMenu, "Runtime Settings", () => {
			UIElement runtime_settings = inUI.CreateMenu();

			inUI.CreateSlider(runtime_settings, "Min Twist Angle (deg)", RadiansToDegrees(sTwistMinAngle), -180.0f, 180.0f, 1.0f, (float inValue) => { sTwistMinAngle = DegreesToRadians(inValue); });
			inUI.CreateSlider(runtime_settings, "Max Twist Angle (deg)", RadiansToDegrees(sTwistMaxAngle), -180.0f, 180.0f, 1.0f, (float inValue) => { sTwistMaxAngle = DegreesToRadians(inValue); });
			inUI.CreateSlider(runtime_settings, "Normal Half Cone Angle (deg)", RadiansToDegrees(sNormalHalfConeAngle), 0.0f, 180.0f, 1.0f, (float inValue) => { sNormalHalfConeAngle = DegreesToRadians(inValue); });
			inUI.CreateSlider(runtime_settings, "Plane Half Cone Angle (deg)", RadiansToDegrees(sPlaneHalfConeAngle), 0.0f, 180.0f, 1.0f, (float inValue) => { sPlaneHalfConeAngle = DegreesToRadians(inValue); });

			inUI.CreateComboBox(runtime_settings, "Swing Motor", ["Off", "Velocity", "Position", "PositionAndVelocity"], (int)sSwingMotorState, (int inItem) => { sSwingMotorState = (MotorState)inItem; });
			inUI.CreateComboBox(runtime_settings, "Twist Motor", ["Off", "Velocity", "Position", "PositionAndVelocity"], (int)sTwistMotorState, (int inItem) => { sTwistMotorState = (MotorState)inItem; });

			for (int i = 0; i < 3; ++i)
			{
				int captured_i = i;
				inUI.CreateSlider(runtime_settings, "Target Angular Velocity " + constraint_label[i] + " (deg/s)", RadiansToDegrees(sTargetVelocityCS[(uint)i]), -90.0f, 90.0f, 1.0f, (float inValue) => { sTargetVelocityCS.SetComponent((uint)captured_i, DegreesToRadians(inValue)); });
			}

			for (int i = 0; i < 3; ++i)
			{
				int captured_i = i;
				inUI.CreateSlider(runtime_settings, "Target Angle " + constraint_label[i] + " (deg)", RadiansToDegrees(sTargetOrientationCS[(uint)i]), -180, 180.0f, 1.0f, (float inValue) => {
					sTargetOrientationCS.SetComponent((uint)captured_i, DegreesToRadians(Clamp(inValue, -179.99f, 179.99f))); // +/- 180 degrees is ambiguous, so add a little bit of a margin
				});
			}

			inUI.CreateSlider(runtime_settings, "Max Angular Acceleration (deg/s^2)", RadiansToDegrees(sMaxAngularAcceleration), 0.0f, 36000.0f, 100.0f, (float inValue) => { sMaxAngularAcceleration = DegreesToRadians(inValue); });
			inUI.CreateSlider(runtime_settings, "Frequency (Hz)", sFrequency, 0.0f, 20.0f, 0.1f, (float inValue) => { sFrequency = inValue; });
			inUI.CreateSlider(runtime_settings, "Damping", sDamping, 0.0f, 2.0f, 0.01f, (float inValue) => { sDamping = inValue; });
			inUI.CreateSlider(runtime_settings, "Max Friction Angular Acceleration (deg/s^2)", RadiansToDegrees(sMaxFrictionAngularAcceleration), 0.0f, 900.0f, 1.0f, (float inValue) => { sMaxFrictionAngularAcceleration = DegreesToRadians(inValue); });

			inUI.ShowMenu(runtime_settings);
		});
	}
}
