// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class SliderConstraintTest : Test
{
	// See: Test
	[SkipLocalsInit]
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		const int cChainLength = 10;

		// Create group filter
		GroupFilterTable group_filter = new GroupFilterTable(cChainLength);
		for (uint32 i = 0; i < cChainLength - 1; ++i)
			group_filter.DisableCollision(i, i + 1);
		uint32 group_id = 0;

		// Create box
		float box_size = 4.0f;
		Shape box = new BoxShape(Vec3.Replicate(0.5f * box_size));

		// Bodies attached through slider constraints
		for (int randomness = 0; randomness < 2; ++randomness)
		{
			RVec3 position = new RVec3(0, 25.0f, -randomness * 20.0f);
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
				Vec3 slider_axis;
				Unsafe.SkipInit(out slider_axis);
				if (randomness == 0)
				{
					position += new Vec3(box_size, 0, 0);
					rotation = Quat.Identity();
					slider_axis = Quat.Rotation(Vec3.AxisZ(), -DegreesToRadians(10)).RotateAxisX();
				}
				else
				{
					position += new Vec3(box_size + MathF.Abs(displacement.Invoke(random)), displacement.Invoke(random), displacement.Invoke(random));
					rotation = Quat.Random(random);
					slider_axis = Quat.Rotation(Vec3.AxisY(), displacement.Invoke(random) * DegreesToRadians(20)) * Quat.Rotation(Vec3.AxisZ(), -DegreesToRadians(10)).RotateAxisX();
				}

				Body segment = mBodyInterface.CreateBody(new BodyCreationSettings(box, position, rotation, MotionType.Dynamic, Layers.MOVING));
				segment.SetCollisionGroup(new CollisionGroup(group_filter, group_id, (uint32)i));
				mBodyInterface.AddBody(segment.ID, Activation.Activate);

				SliderConstraintSettings settings = new SliderConstraintSettings();
				settings.AutoDetectPoint = true;
				settings.SetSliderAxis(slider_axis);
				settings.LimitsMin = -5.0f;
				settings.LimitsMax = 10.0f;
				mPhysicsSystem.AddConstraint(settings.Create(prev, segment));

				prev = segment;
			}

			group_id++;
		}

		{
			// Two light bodies attached to a heavy body (gives issues if the wrong anchor point is chosen)
			Body light1 = mBodyInterface.CreateBody(new BodyCreationSettings(new BoxShape(Vec3.Replicate(0.1f)), new RVec3(-5.0f, 7.0f, -5.2f), Quat.Identity(), MotionType.Dynamic, Layers.MOVING));
			light1.SetCollisionGroup(new CollisionGroup(group_filter, group_id, 0));
			mBodyInterface.AddBody(light1.ID, Activation.Activate);
			Body heavy = mBodyInterface.CreateBody(new BodyCreationSettings(new BoxShape(Vec3.Replicate(5.0f)), new RVec3(-5.0f, 7.0f, 0.0f), Quat.Identity(), MotionType.Dynamic, Layers.MOVING));
			heavy.SetCollisionGroup(new CollisionGroup(group_filter, group_id, 1));
			mBodyInterface.AddBody(heavy.ID, Activation.Activate);
			Body light2 = mBodyInterface.CreateBody(new BodyCreationSettings(new BoxShape(Vec3.Replicate(0.1f)), new RVec3(-5.0f, 7.0f, 5.2f), Quat.Identity(), MotionType.Dynamic, Layers.MOVING));
			light2.SetCollisionGroup(new CollisionGroup(group_filter, group_id, 2));
			mBodyInterface.AddBody(light2.ID, Activation.Activate);
			++group_id;

			// Note: This violates the recommendation that body 1 is heavier than body 2, therefore this constraint will not work well (the rotation constraint will not be solved accurately)
			SliderConstraintSettings slider1 = new SliderConstraintSettings();
			slider1.AutoDetectPoint = true;
			slider1.SetSliderAxis(Vec3.AxisZ());
			slider1.LimitsMin = 0.0f;
			slider1.LimitsMax = 1.0f;
			mPhysicsSystem.AddConstraint(slider1.Create(light1, heavy));

			// This constraint has the heavy body as body 1 so will work fine
			SliderConstraintSettings slider2 = new SliderConstraintSettings();
			slider2.AutoDetectPoint = true;
			slider2.SetSliderAxis(Vec3.AxisZ());
			slider2.LimitsMin = 0.0f;
			slider2.LimitsMax = 1.0f;
			mPhysicsSystem.AddConstraint(slider2.Create(heavy, light2));
		}

		{
			// Two bodies vertically stacked with a slider constraint
			Body vert1 = mBodyInterface.CreateBody(new BodyCreationSettings(new BoxShape(Vec3.One()), new RVec3(5, 9, 0), Quat.Identity(), MotionType.Dynamic, Layers.MOVING));
			vert1.SetCollisionGroup(new CollisionGroup(group_filter, group_id, 0));
			mBodyInterface.AddBody(vert1.ID, Activation.Activate);
			Body vert2 = mBodyInterface.CreateBody(new BodyCreationSettings(new BoxShape(Vec3.One()), new RVec3(5, 3, 0), Quat.Identity(), MotionType.Dynamic, Layers.MOVING));
			vert2.SetCollisionGroup(new CollisionGroup(group_filter, group_id, 1));
			mBodyInterface.AddBody(vert2.ID, Activation.Activate);
			++group_id;

			SliderConstraintSettings slider = new SliderConstraintSettings();
			slider.AutoDetectPoint = true;
			slider.SetSliderAxis(Vec3.AxisY());
			slider.LimitsMin = 0.0f;
			slider.LimitsMax = 2.0f;
			mPhysicsSystem.AddConstraint(slider.Create(vert1, vert2));
		}

		{
			// Two bodies vertically stacked with a slider constraint using soft limits
			Body vert1 = mBodyInterface.CreateBody(new BodyCreationSettings(new BoxShape(Vec3.One()), new RVec3(10, 9, 0), Quat.Identity(), MotionType.Dynamic, Layers.MOVING));
			vert1.SetCollisionGroup(new CollisionGroup(group_filter, group_id, 0));
			mBodyInterface.AddBody(vert1.ID, Activation.Activate);
			Body vert2 = mBodyInterface.CreateBody(new BodyCreationSettings(new BoxShape(Vec3.One()), new RVec3(10, 3, 0), Quat.Identity(), MotionType.Dynamic, Layers.MOVING));
			vert2.SetCollisionGroup(new CollisionGroup(group_filter, group_id, 1));
			mBodyInterface.AddBody(vert2.ID, Activation.Activate);
			++group_id;

			SliderConstraintSettings slider = new SliderConstraintSettings();
			slider.AutoDetectPoint = true;
			slider.SetSliderAxis(Vec3.AxisY());
			slider.LimitsMin = 0.0f;
			slider.LimitsMax = 2.0f;
			slider.LimitsSpringSettings.Frequency = 1.0f;
			slider.LimitsSpringSettings.Damping = 0.5f;
			mPhysicsSystem.AddConstraint(slider.Create(vert1, vert2));
		}
	}
}
