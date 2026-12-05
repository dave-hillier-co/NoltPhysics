// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class StackTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Stacks a number of boxes to see if the simulation is stable.";
	}

	// See: Test
	[SkipLocalsInit]
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		Shape box_shape = new BoxShape(new Vec3(0.5f, 1.0f, 2.0f));

		// Dynamic body stack
		for (int i = 0; i < 10; ++i)
		{
			Quat rotation;
			Unsafe.SkipInit(out rotation);
			if ((i & 1) != 0)
				rotation = Quat.sRotation(Vec3.sAxisY(), 0.5f * JPH_PI);
			else
				rotation = Quat.sIdentity();
			mBodyInterface.CreateAndAddBody(new BodyCreationSettings(box_shape, new RVec3(10, 1.0f + i * 2.1f, 0), rotation, EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);
		}
	}
}
