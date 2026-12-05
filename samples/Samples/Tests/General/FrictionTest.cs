// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

internal class FrictionTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Bodies with varying friction.";
	}

	// See: Test
	public override void Initialize()
	{
		if (sSelectedScene == 0)
		{
			// Test a ramp with different friction values

			// Floor
			Body floor = mBodyInterface.CreateBody(new BodyCreationSettings(new BoxShape(new Vec3(100.0f, 1.0f, 100.0f), 0.0f), RVec3.Zero(), Quat.Rotation(Vec3.AxisX(), 0.25f * JPH_PI), MotionType.Static, Layers.NON_MOVING));
			floor.SetFriction(1.0f);
			mBodyInterface.AddBody(floor.ID, Activation.DontActivate);

			Shape box = new BoxShape(new Vec3(2.0f, 2.0f, 2.0f));
			Shape sphere = new SphereShape(2.0f);

			// Bodies with increasing friction
			for (int i = 0; i <= 10; ++i)
			{
				Body body = mBodyInterface.CreateBody(new BodyCreationSettings(box, new RVec3(-50.0f + i * 10.0f, 55.0f, -50.0f), Quat.Rotation(Vec3.AxisX(), 0.25f * JPH_PI), MotionType.Dynamic, Layers.MOVING));
				body.SetFriction(0.1f * i);
				mBodyInterface.AddBody(body.ID, Activation.Activate);
				SetBodyLabel(body.ID, string.Create(CultureInfo.InvariantCulture, $"Friction: {(double)body.Friction:F1}"));
			}

			for (int i = 0; i <= 10; ++i)
			{
				Body body = mBodyInterface.CreateBody(new BodyCreationSettings(sphere, new RVec3(-50.0f + i * 10.0f, 47.0f, -40.0f), Quat.Rotation(Vec3.AxisX(), 0.25f * JPH_PI), MotionType.Dynamic, Layers.MOVING));
				body.SetFriction(0.1f * i);
				mBodyInterface.AddBody(body.ID, Activation.Activate);
				SetBodyLabel(body.ID, string.Create(CultureInfo.InvariantCulture, $"Friction: {(double)body.Friction:F1}"));
			}
		}
		else
		{
			// Test that continous impulses in a direction tied to the body will not cause the body to rotate

			// Floor
			Body floor = mBodyInterface.CreateBody(new BodyCreationSettings(new BoxShape(new Vec3(100.0f, 1.0f, 100.0f), 0.0f), RVec3.Zero(), Quat.Identity(), MotionType.Static, Layers.NON_MOVING));
			floor.SetFriction(1.0f);
			mBodyInterface.AddBody(floor.ID, Activation.DontActivate);

			Shape box = new BoxShape(new Vec3(3.0f, 2.0f, 2.0f));

			// Bodies with increasing friction
			for (int i = 0; i <= 10; ++i)
			{
				Body body = mBodyInterface.CreateBody(new BodyCreationSettings(box, new RVec3(-50.0f + i * 10.0f, 2.999f, -50.0f), Quat.Rotation(Vec3.AxisY(), 0.25f * JPH_PI), MotionType.Dynamic, Layers.MOVING));
				body.SetFriction(0.1f * i);
				mBodyInterface.AddBody(body.ID, Activation.Activate);
				mBodies.Add(body);
			}
		}
	}

	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		if (sSelectedScene == 1)
			foreach (Body body in mBodies)
			{
				mBodyInterface.AddImpulse(body.ID, body.GetRotation() * new Vec3(0, 0, 0.15f) / body.GetMotionProperties().GetInverseMass());
				SetBodyLabel(body.ID, string.Create(CultureInfo.InvariantCulture, $"Friction: {(double)body.Friction:F1}, x {(double)body.GetPosition().GetX():F1}, orientation {(double)RadiansToDegrees(body.GetRotation().GetRotationAngle(Vec3.AxisY())):F6}"));
			}
	}

	// Optional settings menu
	public override bool HasSettingsMenu() { return true; }

	public override void CreateSettingsMenu(DebugUI inUI, UIElement inSubMenu)
	{
		inUI.CreateTextButton(inSubMenu, "Select Scene", () => {
			UIElement scene_name = inUI.CreateMenu();
			for (uint i = 0; i < (uint)sScenes.Length; ++i)
			{
				uint scene_index = i;
				inUI.CreateTextButton(scene_name, sScenes[i], () => { sSelectedScene = (int)scene_index; RestartTest(); });
			}
			inUI.ShowMenu(scene_name);
		});
	}

	private static readonly string[] sScenes =
	{
		"Ramp",
		"Continuous Impulses"
	};

	private static int sSelectedScene = 0;

	private List<Body> mBodies = new List<Body>();
}
