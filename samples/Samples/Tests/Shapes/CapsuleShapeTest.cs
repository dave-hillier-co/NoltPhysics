// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

internal class CapsuleShapeTest : Test
{
	// See: Test
	[SkipLocalsInit]
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		Shape big_capsule = new CapsuleShape(2.5f, 2);

		// Capsule on outer sphere
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(big_capsule, new RVec3(0, 10, 0), Quat.Identity(), MotionType.Dynamic, Layers.MOVING), Activation.Activate);

		// Capsule on cylinder
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(big_capsule, new RVec3(10, 10, 0), Quat.Rotation(Vec3.AxisX(), 0.5f * JPH_PI), MotionType.Dynamic, Layers.MOVING), Activation.Activate);

		Shape long_capsule = new CapsuleShape(5, 1);

		// Tower of capsules
		for (int i = 0; i < 10; ++i)
		{
			for (int j = 0; j < 2; ++j)
			{
				RVec3 position;
				Unsafe.SkipInit(out position);
				Quat rotation;
				Unsafe.SkipInit(out rotation);
				if ((i & 1) != 0)
				{
					position = new RVec3(-4.0f + 8.0f * j, 2.0f + 3.0f * i, -20.0f);
					rotation = Quat.Rotation(Vec3.AxisX(), 0.5f * JPH_PI);
				}
				else
				{
					position = new RVec3(0, 2.0f + 3.0f * i, -20.0f - 4.0f + 8.0f * j);
					rotation = Quat.Rotation(Vec3.AxisZ(), 0.5f * JPH_PI);
				}
				mBodyInterface.CreateAndAddBody(new BodyCreationSettings(long_capsule, position, rotation, MotionType.Dynamic, Layers.MOVING), Activation.Activate);
			}
		}
	}
}
