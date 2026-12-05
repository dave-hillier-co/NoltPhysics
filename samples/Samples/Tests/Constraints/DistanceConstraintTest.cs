// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

internal class DistanceConstraintTest : Test
{
	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		float half_cylinder_height = 2.5f;

		// Variation 0: Fixed distance
		// Variation 1: Min/max distance
		for (int variation = 0; variation < 2; ++variation)
		{
			// Bodies attached through distance constraints
			Quat rotation = Quat.Rotation(Vec3.AxisZ(), 0.5f * JPH_PI);
			RVec3 position = new RVec3(0, 75, 10.0f * variation);
			Body top = mBodyInterface.CreateBody(new BodyCreationSettings(new CapsuleShape(half_cylinder_height, 1), position, rotation, MotionType.Static, Layers.NON_MOVING));
			mBodyInterface.AddBody(top.ID, Activation.DontActivate);

			Body prev = top;
			for (int i = 1; i < 15; ++i)
			{
				position += new Vec3(5.0f + 2.0f * half_cylinder_height, 0, 0);

				Body segment = mBodyInterface.CreateBody(new BodyCreationSettings(new CapsuleShape(half_cylinder_height, 1), position, rotation, MotionType.Dynamic, Layers.MOVING));
				mBodyInterface.AddBody(segment.ID, Activation.Activate);

				DistanceConstraintSettings settings = new DistanceConstraintSettings();
				settings.Point1 = position - new Vec3(5.0f + half_cylinder_height, 0, 0);
				settings.Point2 = position - new Vec3(half_cylinder_height, 0, 0);

				if (variation == 1)
				{
					// Default distance is 5, override min/max range
					settings.MinDistance = 4.0f;
					settings.MaxDistance = 8.0f;
				}

				mPhysicsSystem.AddConstraint(settings.Create(prev, segment));

				prev = segment;
			}
		}
	}
}
