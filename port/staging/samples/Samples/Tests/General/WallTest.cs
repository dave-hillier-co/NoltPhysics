// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class WallTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Tests a large pile of boxes to check stacking and performance behavior.";
	}

	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		Shape box_shape = new BoxShape(new Vec3(1.0f, 1.0f, 1.0f));

		// Wall
		for (int i = 0; i < 10; ++i)
			for (int j = i / 2; j < 50 - (i + 1) / 2; ++j)
			{
				RVec3 position = new RVec3(-50 + j * 2.0f + ((i & 1) != 0 ? 1.0f : 0.0f), 1.0f + i * 3.0f, 0);
				mBodyInterface.CreateAndAddBody(new BodyCreationSettings(box_shape, position, Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);
			}
	}
}
