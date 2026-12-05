// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class PathConstraintTest : Test
{
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		{
			// Create spiral path
			PathConstraintPathHermite path = new PathConstraintPathHermite();
			Vec3 normal = new Vec3(0, 1, 0);
			List<Vec3> positions = new List<Vec3>();
			for (float a = -0.1f * JPH_PI; a < 4.0f * JPH_PI; a += 0.1f * JPH_PI)
				positions.Add(new Vec3(5.0f * Cos(a), -a, 5.0f * Sin(a)));
			for (int i = 1; i < (int)(positions.Count - 1); ++i)
			{
				Vec3 tangent = 0.5f * (positions[i + 1] - positions[i - 1]);
				path.AddPoint(positions[i], tangent, normal);
			}
			mPaths[0] = path;

			// Dynamic base plate to which the path attaches
			Body body1 = mBodyInterface.CreateBody(new BodyCreationSettings(new BoxShape(new Vec3(5, 0.5f, 5)), new RVec3(-10, 1, 0), Quat.Identity(), MotionType.Dynamic, Layers.MOVING));
			mBodyInterface.AddBody(body1.ID, Activation.Activate);

			// Dynamic body attached to the path
			Body body2 = mBodyInterface.CreateBody(new BodyCreationSettings(new BoxShape(new Vec3(0.5f, 1.0f, 2.0f)), new RVec3(-5, 15, 0), Quat.Identity(), MotionType.Dynamic, Layers.MOVING));
			body2.SetAllowSleeping(false);
			mBodyInterface.AddBody(body2.ID, Activation.Activate);

			// Create path constraint
			PathConstraintSettings settings = new PathConstraintSettings();
			settings.Path = path;
			settings.PathPosition = new Vec3(0, 15, 0);
			settings.RotationConstraintType = sOrientationType;
			mConstraints[0] = (PathConstraint)settings.Create(body1, body2);
			mPhysicsSystem.AddConstraint(mConstraints[0]);
		}

		{
			// Create circular path
			PathConstraintPathHermite path = new PathConstraintPathHermite();
			path.IsLooping = true;
			Vec3 normal = new Vec3(0, 1, 0);
			List<Vec3> positions = new List<Vec3>();
			for (int i = -1; i < 11; ++i)
			{
				float a = 2.0f * JPH_PI * i / 10.0f;
				positions.Add(new Vec3(5.0f * Cos(a), 0.0f, 5.0f * Sin(a)));
			}
			for (int i = 1; i < (int)(positions.Count - 1); ++i)
			{
				Vec3 tangent = 0.5f * (positions[i + 1] - positions[i - 1]);
				path.AddPoint(positions[i], tangent, normal);
			}
			mPaths[1] = path;

			// Dynamic base plate to which the path attaches
			Body body1 = mBodyInterface.CreateBody(new BodyCreationSettings(new BoxShape(new Vec3(5, 0.5f, 5)), new RVec3(10, 1, 0), Quat.Identity(), MotionType.Dynamic, Layers.MOVING));
			mBodyInterface.AddBody(body1.ID, Activation.Activate);

			// Dynamic body attached to the path
			Body body2 = mBodyInterface.CreateBody(new BodyCreationSettings(new BoxShape(new Vec3(0.5f, 1.0f, 2.0f)), new RVec3(15, 5, 0), Quat.Identity(), MotionType.Dynamic, Layers.MOVING));
			body2.SetAllowSleeping(false);
			mBodyInterface.AddBody(body2.ID, Activation.Activate);

			// Create path constraint
			PathConstraintSettings settings = new PathConstraintSettings();
			settings.Path = path;
			settings.PathPosition = new Vec3(0, 5, 0);
			settings.PathRotation = Quat.Rotation(Vec3.AxisX(), -0.1f * JPH_PI);
			settings.RotationConstraintType = sOrientationType;
			mConstraints[1] = (PathConstraint)settings.Create(body1, body2);
			mPhysicsSystem.AddConstraint(mConstraints[1]);
		}

	}

	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		foreach (PathConstraint c in mConstraints)
		{
			ref MotorSettings motor_settings = ref c.PositionMotorSettings;
			motor_settings.SetForceLimit(sMaxMotorAcceleration / c.GetBody2().GetMotionProperties().GetInverseMass()); // F = m * a
			motor_settings.SpringSettings.Frequency = sFrequency;
			motor_settings.SpringSettings.Damping = sDamping;
			c.MaxFrictionForce = sMaxFrictionAcceleration / c.GetBody2().GetMotionProperties().GetInverseMass();
		}
	}

	public override bool HasSettingsMenu() { return true; }

	private static List<string> CreateSettingsMenu_constraint_types = ["Free", "Tangent", "Normal", "Binormal", "Path", "Full"];

	public override void CreateSettingsMenu(DebugUI inUI, UIElement inSubMenu)
	{
		inUI.CreateTextButton(inSubMenu, "Configuration Settings", () => {
			UIElement configuration_settings = inUI.CreateMenu();
			inUI.CreateComboBox(configuration_settings, "Rotation Constraint", CreateSettingsMenu_constraint_types, (int)sOrientationType, (int inItem) => { sOrientationType = (PathRotationConstraintType)inItem; });
			inUI.CreateTextButton(configuration_settings, "Accept Changes", () => { RestartTest(); });
			inUI.ShowMenu(configuration_settings);
		});

		inUI.CreateTextButton(inSubMenu, "Runtime Settings", () => {
			UIElement runtime_settings = inUI.CreateMenu();
			inUI.CreateComboBox(runtime_settings, "Motor", ["Off", "Velocity", "Position", "PositionAndVelocity"], (int)mConstraints[0].PositionMotorState, (int inItem) => { foreach (PathConstraint c in mConstraints) c.SetPositionMotorState((MotorState)inItem); });
			inUI.CreateSlider(runtime_settings, "Target Velocity (m/s)", mConstraints[0].TargetVelocity, -10.0f, 10.0f, 0.1f, (float inValue) => { foreach (PathConstraint c in mConstraints) c.TargetVelocity = inValue; });
			inUI.CreateSlider(runtime_settings, "Target Path Fraction", mConstraints[0].TargetPathFraction, 0, mPaths[0].GetPathMaxFraction(), 0.1f, (float inValue) => { foreach (PathConstraint c in mConstraints) c.SetTargetPathFraction(inValue); });
			inUI.CreateSlider(runtime_settings, "Max Acceleration (m/s^2)", sMaxMotorAcceleration, 0.0f, 100.0f, 1.0f, (float inValue) => { sMaxMotorAcceleration = inValue; });
			inUI.CreateSlider(runtime_settings, "Frequency (Hz)", sFrequency, 0.0f, 20.0f, 0.1f, (float inValue) => { sFrequency = inValue; });
			inUI.CreateSlider(runtime_settings, "Damping", sDamping, 0.0f, 2.0f, 0.01f, (float inValue) => { sDamping = inValue; });
			inUI.CreateSlider(runtime_settings, "Max Friction Acceleration (m/s^2)", sMaxFrictionAcceleration, 0.0f, 10.0f, 0.1f, (float inValue) => { sMaxFrictionAcceleration = inValue; });
			inUI.ShowMenu(runtime_settings);
		});

		inUI.ShowMenu(inSubMenu);
	}

	private PathConstraintPath[] mPaths = new PathConstraintPath[2];
	private PathConstraint[] mConstraints = new PathConstraint[2];

	private static float sMaxMotorAcceleration = 20.0f;
	private static float sMaxFrictionAcceleration = 0.0f;
	private static float sFrequency = 2.0f;
	private static float sDamping = 1.0f;
	/// <summary>
	/// The orientation constraint type for the path constraint
	/// </summary>
	private static PathRotationConstraintType sOrientationType = PathRotationConstraintType.Free;
}
