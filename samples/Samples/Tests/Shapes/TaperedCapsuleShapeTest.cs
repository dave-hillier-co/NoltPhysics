// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

internal class TaperedCapsuleShapeTest : Test
{
	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		ShapeSettings big_taperedcapsule = new TaperedCapsuleShapeSettings(2.0f, 1.0f, 3.0f);
		ShapeSettings big_taperedcapsule2 = new TaperedCapsuleShapeSettings(2.0f, 3.0f, 1.0f);

		// Tapered capsule on outer sphere
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(big_taperedcapsule, new RVec3(0, 10, 0), Quat.Identity(), MotionType.Dynamic, Layers.MOVING), Activation.Activate);

		// Tapered capsule on other outer sphere
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(big_taperedcapsule2, new RVec3(10, 10, 0), Quat.Identity(), MotionType.Dynamic, Layers.MOVING), Activation.Activate);

		// Tapered capsule on side
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(big_taperedcapsule, new RVec3(20, 10, 0), Quat.Rotation(Vec3.AxisX(), 0.5f * JPH_PI), MotionType.Dynamic, Layers.MOVING), Activation.Activate);

		ShapeSettings long_taperedcapsule = new TaperedCapsuleShapeSettings(5, 0.5f, 1.0f);

		// Tower of tapered capsules
		for (int i = 0; i < 10; ++i)
		{
			for (int j = 0; j < 2; ++j)
			{
				RVec3 position;
				Quat rotation;
				if ((i & 1) != 0)
				{
					position = new RVec3(-4.0f + 8.0f * j, 2.0f + 3.0f * i, -20.0f);
					rotation = Quat.Rotation(Vec3.AxisX(), 0.5f * JPH_PI + (j & 1) * JPH_PI);
				}
				else
				{
					position = new RVec3(0, 2.0f + 3.0f * i, -20.0f - 4.0f + 8.0f * j);
					rotation = Quat.Rotation(Vec3.AxisZ(), 0.5f * JPH_PI + (j & 1) * JPH_PI);
				}
				mBodyInterface.CreateAndAddBody(new BodyCreationSettings(long_taperedcapsule, position, rotation, MotionType.Dynamic, Layers.MOVING), Activation.Activate);
			}
		}
	}
}
