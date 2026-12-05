// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class SphereShapeTest : Test
{
	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// Create different sized spheres
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new SphereShape(1.0f), new RVec3(0, 10, 0), Quat.Identity(), MotionType.Dynamic, Layers.MOVING), Activation.Activate);

		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new SphereShape(2.0f), new RVec3(0, 10, 10), Quat.Identity(), MotionType.Dynamic, Layers.MOVING), Activation.Activate);

		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new SphereShape(0.5f), new RVec3(0, 10, 20), Quat.Identity(), MotionType.Dynamic, Layers.MOVING), Activation.Activate);

		// Tower of spheres
		for (int i = 0; i < 10; ++i)
			mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new SphereShape(0.5f), new RVec3(10, 10 + 1.5f * i, 0), Quat.Rotation(Vec3.AxisZ(), 0.25f * JPH_PI), MotionType.Dynamic, Layers.MOVING), Activation.Activate);
	}
}
