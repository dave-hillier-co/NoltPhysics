// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class ScaledCylinderShapeTest : Test
{
	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// Create cylinder
		CylinderShape cylinder_shape = new CylinderShape(3.0f, 2.0f);

		// Original shape
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(cylinder_shape, new RVec3(-20, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

		// Uniformly scaled shape
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShape(cylinder_shape, Vec3.sReplicate(0.25f)), new RVec3(-10, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

		// Non-uniform scaled shape
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShape(cylinder_shape, new Vec3(0.25f, 0.5f, 0.25f)), new RVec3(0, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

		// Flipped in 2 axis
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShape(cylinder_shape, new Vec3(-1.5f, -0.5f, 1.5f)), new RVec3(10, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

		// Inside out
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShape(cylinder_shape, new Vec3(-0.25f, 1.5f, 0.25f)), new RVec3(20, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);
	}
}
