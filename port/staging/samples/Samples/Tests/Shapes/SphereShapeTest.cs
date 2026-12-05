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
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new SphereShape(1.0f), new RVec3(0, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new SphereShape(2.0f), new RVec3(0, 10, 10), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new SphereShape(0.5f), new RVec3(0, 10, 20), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

		// Tower of spheres
		for (int i = 0; i < 10; ++i)
			mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new SphereShape(0.5f), new RVec3(10, 10 + 1.5f * i, 0), Quat.sRotation(Vec3.sAxisZ(), 0.25f * JPH_PI), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);
	}
}
