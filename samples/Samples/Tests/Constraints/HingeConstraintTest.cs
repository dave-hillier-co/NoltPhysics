// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class HingeConstraintTest : Test
{
	// See: Test
	[SkipLocalsInit]
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		float box_size = 4.0f;
		Shape box = new BoxShape(Vec3.Replicate(0.5f * box_size));

		int cChainLength = 15;
		float cMinAngle = DegreesToRadians(-10.0f);
		float cMaxAngle = DegreesToRadians(20.0f);

		// Build a collision group filter that disables collision between adjacent bodies
		GroupFilterTable group_filter = new GroupFilterTable((uint32)cChainLength);
		for (uint32 i = 0; i < cChainLength - 1; ++i)
			group_filter.DisableCollision(i, i + 1);

		// Bodies attached through hinge constraints
		for (int randomness = 0; randomness < 2; ++randomness)
		{
			uint32 group_id = (uint32)randomness;

			RVec3 position = new RVec3(0, 50, -randomness * 20.0f);
			Body top = mBodyInterface.CreateBody(new BodyCreationSettings(box, position, Quat.Identity(), MotionType.Static, Layers.NON_MOVING));
			top.SetCollisionGroup(new CollisionGroup(group_filter, group_id, 0));
			mBodyInterface.AddBody(top.ID, Activation.DontActivate);

			var random = new Mt19937();
			var displacement = new UniformRealDistribution<float>(-1.0f, 1.0f);

			Body prev = top;
			for (int i = 1; i < cChainLength; ++i)
			{
				Quat rotation;
				Unsafe.SkipInit(out rotation);
				if (randomness == 0)
				{
					position += new Vec3(box_size, 0, 0);
					rotation = Quat.Identity();
				}
				else
				{
					position += new Vec3(box_size + MathF.Abs(displacement.Invoke(random)), displacement.Invoke(random), displacement.Invoke(random));
					rotation = Quat.Random(random);
				}

				Body segment = mBodyInterface.CreateBody(new BodyCreationSettings(box, position, rotation, MotionType.Dynamic, Layers.MOVING));
				segment.SetCollisionGroup(new CollisionGroup(group_filter, group_id, (uint32)i));
				mBodyInterface.AddBody(segment.ID, Activation.Activate);

				HingeConstraintSettings settings = new HingeConstraintSettings();
				if ((i & 1) == 0)
				{
					settings.Point1 = settings.Point2 = position + new Vec3(-0.5f * box_size, 0, 0.5f * box_size);
					settings.HingeAxis1 = settings.HingeAxis2 = Vec3.AxisY();
					settings.NormalAxis1 = settings.NormalAxis2 = Vec3.AxisX();
				}
				else
				{
					settings.Point1 = settings.Point2 = position + new Vec3(-0.5f * box_size, -0.5f * box_size, 0);
					settings.HingeAxis1 = settings.HingeAxis2 = Vec3.AxisZ();
					settings.NormalAxis1 = settings.NormalAxis2 = Vec3.AxisX();
				}
				settings.LimitsMin = cMinAngle;
				settings.LimitsMax = cMaxAngle;
				mPhysicsSystem.AddConstraint(settings.Create(prev, segment));

				prev = segment;
			}
		}

		{
			// Two bodies connected with a hard hinge
			Body body1 = mBodyInterface.CreateBody(new BodyCreationSettings(new BoxShape(Vec3.One()), new RVec3(4, 5, 0), Quat.Identity(), MotionType.Static, Layers.NON_MOVING));
			body1.SetCollisionGroup(new CollisionGroup(group_filter, 0, 0));
			mBodyInterface.AddBody(body1.ID, Activation.DontActivate);
			Body body2 = mBodyInterface.CreateBody(new BodyCreationSettings(new BoxShape(Vec3.One()), new RVec3(6, 5, 0), Quat.Identity(), MotionType.Dynamic, Layers.MOVING));
			body2.SetCollisionGroup(new CollisionGroup(group_filter, 0, 1));
			mBodyInterface.AddBody(body2.ID, Activation.Activate);

			HingeConstraintSettings hinge = new HingeConstraintSettings();
			hinge.Point1 = hinge.Point2 = new RVec3(5, 4, 0);
			hinge.HingeAxis1 = hinge.HingeAxis2 = Vec3.AxisZ();
			hinge.NormalAxis1 = hinge.NormalAxis2 = Vec3.AxisY();
			hinge.LimitsMin = DegreesToRadians(-10.0f);
			hinge.LimitsMax = DegreesToRadians(110.0f);
			mPhysicsSystem.AddConstraint(hinge.Create(body1, body2));
		}

		{
			// Two bodies connected with a soft hinge
			Body body1 = mBodyInterface.CreateBody(new BodyCreationSettings(new BoxShape(Vec3.One()), new RVec3(10, 5, 0), Quat.Identity(), MotionType.Static, Layers.NON_MOVING));
			body1.SetCollisionGroup(new CollisionGroup(group_filter, 0, 0));
			mBodyInterface.AddBody(body1.ID, Activation.DontActivate);
			Body body2 = mBodyInterface.CreateBody(new BodyCreationSettings(new BoxShape(Vec3.One()), new RVec3(12, 5, 0), Quat.Identity(), MotionType.Dynamic, Layers.MOVING));
			body2.SetCollisionGroup(new CollisionGroup(group_filter, 0, 1));
			mBodyInterface.AddBody(body2.ID, Activation.Activate);

			HingeConstraintSettings hinge = new HingeConstraintSettings();
			hinge.Point1 = hinge.Point2 = new RVec3(11, 4, 0);
			hinge.HingeAxis1 = hinge.HingeAxis2 = Vec3.AxisZ();
			hinge.NormalAxis1 = hinge.NormalAxis2 = Vec3.AxisY();
			hinge.LimitsMin = DegreesToRadians(-10.0f);
			hinge.LimitsMax = DegreesToRadians(110.0f);
			hinge.LimitsSpringSettings.Frequency = 1.0f;
			hinge.LimitsSpringSettings.Damping = 0.5f;
			mPhysicsSystem.AddConstraint(hinge.Create(body1, body2));
		}
	}
}
