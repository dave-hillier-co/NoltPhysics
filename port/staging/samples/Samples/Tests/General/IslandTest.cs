// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class IslandTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Creates a number of disjoint piles of blocks to see if the islands are properly determined and that the simulation spreads them out over multiple CPUs.";
	}

	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		Shape box_shape = new BoxShape(new Vec3(1.0f, 1.0f, 1.0f));

		// Walls
		for (int i = 0; i < 10; ++i)
			for (int j = i / 2; j < 10 - (i + 1) / 2; ++j)
				for (int k = 0; k < 8; ++k)
				{
					RVec3 position = new RVec3(-10 + j * 2.0f + ((i & 1) != 0 ? 1.0f : 0.0f), 1.0f + i * 2.0f, 8.0f * (k - 4));
					mBodyInterface.CreateAndAddBody(new BodyCreationSettings(box_shape, position, Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);
				}
	}
}
