// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class EmptyShapeTest : Test
{
	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// Empty shape
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new EmptyShape(), RVec3(0, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);
	}
}
