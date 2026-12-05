// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class ConeConstraintTest : Test
{
	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		float half_cylinder_height = 2.5f;

		const int cChainLength = 5;

		// Build a collision group filter that disables collision between adjacent bodies
		GroupFilterTable group_filter = new GroupFilterTable(cChainLength);
		for (uint32 i = 0; i < cChainLength - 1; ++i)
			group_filter.DisableCollision(i, i + 1);

		// Bodies attached through cone constraints
		for (int j = 0; j < 2; ++j)
		{
			Body? prev = null;
			Quat rotation = Quat.sRotation(Vec3.sAxisZ(), 0.5f * JPH_PI);
			RVec3 position = new RVec3(0, 20.0f, 10.0f * j);
			for (int i = 0; i < cChainLength; ++i)
			{
				position += new Vec3(2.0f * half_cylinder_height, 0, 0);

				Body segment = mBodyInterface.CreateBody(new BodyCreationSettings(new CapsuleShape(half_cylinder_height, 1), position, Quat.sRotation(Vec3.sAxisX(), 0.25f * JPH_PI * i) * rotation, i == 0 ? EMotionType.Static : EMotionType.Dynamic, i == 0 ? Layers.NON_MOVING : Layers.MOVING));
				segment.SetCollisionGroup(new CollisionGroup(group_filter, (uint32)j, (uint32)i));
				mBodyInterface.AddBody(segment.GetID(), EActivation.Activate);

				if (prev != null)
				{
					ConeConstraintSettings settings = new ConeConstraintSettings();
					settings.mPoint1 = settings.mPoint2 = position + new Vec3(-half_cylinder_height, 0, 0);
					settings.mTwistAxis1 = settings.mTwistAxis2 = new Vec3(1, 0, 0);
					if (j == 0)
						settings.mHalfConeAngle = 0.0f;
					else
						settings.mHalfConeAngle = DegreesToRadians(20);

					mPhysicsSystem.AddConstraint(settings.Create(prev, segment));
				}

				prev = segment;
			}
		}
	}
}
