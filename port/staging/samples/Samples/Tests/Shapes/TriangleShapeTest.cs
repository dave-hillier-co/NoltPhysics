// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class TriangleShapeTest : Test
{

	// See: Test
	public override void Initialize()
	{
		// Single triangle
		TriangleShape triangle_shape = new TriangleShape(new Vec3(-10, -1, 0), new Vec3(0, 1, 10), new Vec3(10, -2, -10), 0.01f);
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(triangle_shape, RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Create a box above the triangle
		Shape box_shape = new BoxShape(new Vec3(0.2f, 0.2f, 0.4f), 0.01f);
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(box_shape, new RVec3(0, 5, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);
	}
}
