// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class KinematicTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Tests kinematic objects against a pile of dynamic boxes.";
	}

	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// Wall
		Shape box_shape = new BoxShape(new Vec3(1.0f, 1.0f, 1.0f));
		for (int i = 0; i < 3; ++i)
			for (int j = i / 2; j < 10 - (i + 1) / 2; ++j)
			{
				RVec3 position = new RVec3(-10.0f + j * 2.0f + ((i & 1) != 0 ? 1.0f : 0.0f), 1.0f + i * 2.0f, 0);
				mBodyInterface.CreateAndAddBody(new BodyCreationSettings(box_shape, position, Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.DontActivate);
			}

		// Kinematic object
		for (int i = 0; i < 2; ++i)
		{
			mKinematic[i] = mBodyInterface.CreateBody(new BodyCreationSettings(new SphereShape(1.0f), new RVec3(-10.0f, 2.0f, i == 0 ? 5.0f : -5.0f), Quat.sIdentity(), EMotionType.Kinematic, Layers.MOVING));
			mBodyInterface.AddBody(mKinematic[i].GetID(), EActivation.Activate);
		}
	}

	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		for (int i = 0; i < 2; ++i)
		{
			RVec3 com = mKinematic[i].GetCenterOfMassPosition();
			if (com.GetZ() >= 5.0f)
				mKinematic[i].SetLinearVelocity(new Vec3(2.0f, 0, -10.0f));
			else if (com.GetZ() <= -5.0f)
				mKinematic[i].SetLinearVelocity(new Vec3(2.0f, 0, 10.0f));
		}
	}

	// PORT-TODO(other): Body *mKinematic[2] is a fixed-size array of references; the rules want an [InlineArray(2)] struct, which the brief does not name
	private Body[] mKinematic = new Body[2];
}
