// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

internal class ConstraintSingularityTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Starts constraints in a configuration where there are multiple directions to move in to satisfy the constraint.";
	}

	// See: Test
	[SkipLocalsInit]
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		float box_size = 4.0f;
		Shape box = new BoxShape(Vec3.Replicate(0.5f * box_size));

		const int num_constraint_types = 2;
		const int num_configurations = 4;

		// Create group filter
		GroupFilterTable group_filter = new GroupFilterTable();
		uint32 group_id = 0;

		for (int constraint_type = 0; constraint_type < num_constraint_types; ++constraint_type)
			for (int configuration = 0; configuration < num_configurations; ++configuration)
			{
				RVec3 test_position = new RVec3(10.0f * constraint_type, 10.0f + 10.0f * configuration, 0);

				Body body1 = mBodyInterface.CreateBody(new BodyCreationSettings(box, test_position, Quat.Identity(), MotionType.Static, Layers.NON_MOVING));
				body1.SetCollisionGroup(new CollisionGroup(group_filter, group_id, 0));
				mBodyInterface.AddBody(body1.ID, Activation.DontActivate);

				Body body2 = mBodyInterface.CreateBody(new BodyCreationSettings(box, test_position + new Vec3(box_size, 0, 0), Quat.Identity(), MotionType.Dynamic, Layers.MOVING));
				body2.SetCollisionGroup(new CollisionGroup(group_filter, group_id, 0));
				mBodyInterface.AddBody(body2.ID, Activation.Activate);

				Constraint constraint;
				switch (constraint_type)
				{
				case 0:
					{
						HingeConstraintSettings settings = new HingeConstraintSettings();
						settings.Point1 = settings.Point2 = test_position + new Vec3(0.5f * box_size, 0, 0.5f * box_size);
						settings.HingeAxis1 = settings.HingeAxis2 = Vec3.AxisY();
						settings.NormalAxis1 = settings.NormalAxis2 = Vec3.AxisX();
						settings.LimitsMin = -0.01f;
						settings.LimitsMax = 0.01f;
						constraint = settings.Create(body1, body2);
						break;
					}

				default:
					{
						FixedConstraintSettings settings = new FixedConstraintSettings();
						settings.AutoDetectPoint = true;
						constraint = settings.Create(body1, body2);
						break;
					}
				}

				mPhysicsSystem.AddConstraint(constraint);

				Unsafe.SkipInit(out RVec3 position);
				Unsafe.SkipInit(out Quat orientation);
				switch (configuration)
				{
				case 0:
					position = test_position + new Vec3(0, 0, box_size);
					orientation = Quat.Rotation(Vec3.AxisY(), DegreesToRadians(180.0f));
					break;

				case 1:
					position = test_position + new Vec3(0, 0, box_size);
					orientation = Quat.Rotation(Vec3.AxisY(), DegreesToRadians(-90.0f)) * Quat.Rotation(Vec3.AxisX(), DegreesToRadians(180.0f));
					break;

				case 2:
					position = test_position + new Vec3(box_size, 0, 0);
					orientation = Quat.Rotation(Vec3.AxisY(), DegreesToRadians(90.0f)) * Quat.Rotation(Vec3.AxisZ(), DegreesToRadians(90.0f));
					break;

				default:
					JPH.Assert(configuration == 3);
					position = test_position + new Vec3(-box_size, 0, 0);
					orientation = Quat.Rotation(Vec3.AxisY(), DegreesToRadians(90.0f)) * Quat.Rotation(Vec3.AxisZ(), DegreesToRadians(90.0f));
					break;
				}

				mBodyInterface.SetPositionAndRotation(body2.ID, position, orientation, Activation.DontActivate);

				++group_id;
			}
	}
}
