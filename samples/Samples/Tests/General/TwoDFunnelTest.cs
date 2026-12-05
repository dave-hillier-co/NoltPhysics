// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2022 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class TwoDFunnelTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Shows how to create a 2D simulation.";
	}

	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		Shape wall = new BoxShape(new Vec3(0.1f, 10, 1));

		// 2D funnel
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(wall, new RVec3(-12, 8, -5), Quat.Rotation(Vec3.AxisZ(), 0.2f * JPH_PI), MotionType.Static, Layers.NON_MOVING), Activation.DontActivate);
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(wall, new RVec3(12, 8, -5), Quat.Rotation(Vec3.AxisZ(), -0.2f * JPH_PI), MotionType.Static, Layers.NON_MOVING), Activation.DontActivate);

		// Shapes falling in 2D funnel
		Shape[] shapes = {
			new SphereShape(0.5f),
			new BoxShape(Vec3.Replicate(0.5f)),
			new CapsuleShape(0.2f, 0.3f)
		};
		BodyCreationSettings bcs = new BodyCreationSettings(shapes[0], RVec3.Zero(), Quat.Identity(), MotionType.Dynamic, Layers.MOVING);
		bcs.AllowedDOFs = AllowedDOFs.Plane2D;
		for (int x = 0; x < 20; ++x)
			for (int y = 0; y < 10; ++y)
			{
				bcs.SetShape(shapes[(x * y) % shapes.Length]);
				bcs.Position = new RVec3(-(Real)10.0 + x, (Real)10.0 + y, -(Real)5.0);
				mBodyInterface.CreateAndAddBody(bcs, Activation.Activate);
			}
	}
}
