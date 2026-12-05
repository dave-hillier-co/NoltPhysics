// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class BigVsSmallTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "A small box falling on a big triangle to test for numerical precision errors.";
	}

	// See: Test
	public override void Initialize()
	{
		// Create a big triangle
		TriangleList triangles = new TriangleList();
		triangles.push_back(new Triangle(new Float3(-100, 0, 0), new Float3(0, 0, 100), new Float3(100, 0, -100)));
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new MeshShapeSettings(triangles), RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// A small box
		Body body = mBodyInterface.CreateBody(new BodyCreationSettings(new BoxShape(new Vec3(0.1f, 0.1f, 0.1f)), new RVec3(0, 1.0f, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING));
		body.SetAllowSleeping(false);
		mBodyInterface.AddBody(body.GetID(), EActivation.Activate);
	}
}
