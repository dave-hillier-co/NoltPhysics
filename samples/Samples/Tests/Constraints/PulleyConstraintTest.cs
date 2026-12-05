// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2022 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Demonstrates the pulley constraint
internal class PulleyConstraintTest : Test
{
	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// Variation 0: Max length (rope)
		// Variation 1: Fixed length (rigid rod)
		// Variation 2: Min/max length
		// Variation 3: With ratio (block and tackle)
		for (int variation = 0; variation < 4; ++variation)
		{
			RVec3 position1 = new RVec3(-10, 10, -10.0f * variation);
			Body body1 = mBodyInterface.CreateBody(new BodyCreationSettings(new BoxShape(Vec3.Replicate(0.5f)), position1, Quat.Identity(), MotionType.Dynamic, Layers.MOVING));
			mBodyInterface.AddBody(body1.ID, Activation.Activate);

			RVec3 position2 = new RVec3(10, 10, -10.0f * variation);
			Body body2 = mBodyInterface.CreateBody(new BodyCreationSettings(new BoxShape(Vec3.Replicate(0.5f)), position2, Quat.Identity(), MotionType.Dynamic, Layers.MOVING));
			mBodyInterface.AddBody(body2.ID, Activation.Activate);

			PulleyConstraintSettings settings = new PulleyConstraintSettings();
			settings.BodyPoint1 = position1 + new Vec3(0, 0.5f, 0); // Connect at the top of the block
			settings.BodyPoint2 = position2 + new Vec3(0, 0.5f, 0);
			settings.FixedPoint1 = settings.BodyPoint1 + new Vec3(0, 10, 0);
			settings.FixedPoint2 = settings.BodyPoint2 + new Vec3(0, 10, 0);

			switch (variation)
			{
			case 0:
				// Can't extend but can contract
				break;

			case 1:
				// Fixed size
				settings.MinLength = settings.MaxLength = -1;
				break;

			case 2:
				// With range
				settings.MinLength = 18.0f;
				settings.MaxLength = 22.0f;
				break;

			case 3:
				// With ratio
				settings.Ratio = 4.0f;
				break;
			}

			mPhysicsSystem.AddConstraint(settings.Create(body1, body2));
		}
	}
}
