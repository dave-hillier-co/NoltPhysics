// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

internal class PointConstraintTest : Test
{
	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		float half_cylinder_height = 2.5f;

		const int cChainLength = 15;

		// Build a collision group filter that disables collision between adjacent bodies
		GroupFilterTable group_filter = new GroupFilterTable(cChainLength);
		for (uint32 i = 0; i < cChainLength - 1; ++i)
			group_filter.DisableCollision(i, i + 1);

		// Bodies attached through point constraints
		Quat rotation = Quat.sRotation(Vec3.sAxisZ(), 0.5f * JPH_PI);
		RVec3 position = new RVec3(0, 50, 0);
		Body top = mBodyInterface.CreateBody(new BodyCreationSettings(new CapsuleShape(half_cylinder_height, 1), position, rotation, EMotionType.Static, Layers.NON_MOVING));
		top.SetCollisionGroup(new CollisionGroup(group_filter, 0, 0));
		mBodyInterface.AddBody(top.GetID(), EActivation.DontActivate);

		Body prev = top;
		for (int i = 1; i < cChainLength; ++i)
		{
			position += new Vec3(2.0f * half_cylinder_height, 0, 0);

			Body segment = mBodyInterface.CreateBody(new BodyCreationSettings(new CapsuleShape(half_cylinder_height, 1), position, rotation, EMotionType.Dynamic, Layers.MOVING));
			segment.SetCollisionGroup(new CollisionGroup(group_filter, 0, (uint32)i));
			mBodyInterface.AddBody(segment.GetID(), EActivation.Activate);

			PointConstraintSettings settings = new PointConstraintSettings();
			settings.mPoint1 = settings.mPoint2 = position + new Vec3(-half_cylinder_height, 0, 0);
			mPhysicsSystem.AddConstraint(settings.Create(prev, segment));

			prev = segment;
		}
	}
}
