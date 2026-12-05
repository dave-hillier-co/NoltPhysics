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
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(wall, new RVec3(-12, 8, -5), Quat.sRotation(Vec3.sAxisZ(), 0.2f * JPH_PI), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(wall, new RVec3(12, 8, -5), Quat.sRotation(Vec3.sAxisZ(), -0.2f * JPH_PI), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Shapes falling in 2D funnel
		// PORT-TODO(memory): fixed-size local array of a class kind; rule 10a needs an [InlineArray] struct or stackalloc, which class elements do not allow
		Shape[] shapes = {
			new SphereShape(0.5f),
			new BoxShape(Vec3.sReplicate(0.5f)),
			new CapsuleShape(0.2f, 0.3f)
		};
		BodyCreationSettings bcs = new BodyCreationSettings(shapes[0], RVec3.sZero(), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
		bcs.mAllowedDOFs = EAllowedDOFs.Plane2D;
		for (int x = 0; x < 20; ++x)
			for (int y = 0; y < 10; ++y)
			{
				bcs.SetShape(shapes[(x * y) % size(shapes)]);
				bcs.mPosition = new RVec3(-(Real)10.0 + x, (Real)10.0 + y, -(Real)5.0);
				mBodyInterface.CreateAndAddBody(bcs, EActivation.Activate);
			}
	}
}
