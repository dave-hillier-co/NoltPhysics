// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

public class ConstraintPriorityTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return	"Tests constraint priority system to demonstrate that the order of solving can have an effect on the simulation.\n" +
				"Solving the root first will make the system stiffer.";
	}

	// See: Test
	public override void Initialize()
	{
		float box_size = 1.0f;
		Shape box = new BoxShape(new Vec3(0.5f * box_size, 0.2f, 0.2f));

		const int num_bodies = 20;

		// Bodies attached through fixed constraints
		for (int priority = 0; priority < 2; ++priority)
		{
			RVec3 position = new RVec3(0, 10.0f, 0.2f * priority);
			Body top = mBodyInterface.CreateBody(new BodyCreationSettings(box, position, Quat.Identity(), MotionType.Static, Layers.NON_MOVING));
			mBodyInterface.AddBody(top.ID, Activation.DontActivate);

			Body prev = top;
			for (int i = 1; i < num_bodies; ++i)
			{
				position += new Vec3(box_size, 0, 0);

				Body segment = mBodyInterface.CreateBody(new BodyCreationSettings(box, position, Quat.Identity(), MotionType.Dynamic, Layers.NON_MOVING)); // Putting all bodies in the NON_MOVING layer so they won't collide
				mBodyInterface.AddBody(segment.ID, Activation.Activate);

				FixedConstraintSettings settings = new FixedConstraintSettings();
				settings.AutoDetectPoint = true;
				settings.ConstraintPriority = (uint)(priority == 0 ? i : num_bodies - i); // Priority is reversed for one chain compared to the other
				Constraint c = settings.Create(prev, segment);
				mPhysicsSystem.AddConstraint(c);
				mConstraints.Add((FixedConstraint)c);

				prev = segment;
			}
		}
	}

	public override void PostPhysicsUpdate(float inDeltaTime)
	{
		foreach (FixedConstraint c in mConstraints)
			mDebugRenderer.DrawText3D(0.5f * (c.GetBody1().GetCenterOfMassPosition() + c.GetBody2().GetCenterOfMassPosition()), string.Create(CultureInfo.InvariantCulture, $"Priority: {c.ConstraintPriority}"), Color.White, 0.2f);
	}

	private List<FixedConstraint> mConstraints = new List<FixedConstraint>();
}
