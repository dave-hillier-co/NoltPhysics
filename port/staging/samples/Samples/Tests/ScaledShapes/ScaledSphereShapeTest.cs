// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

internal class ScaledSphereShapeTest : Test
{
	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// Create sphere
		SphereShape sphere_shape = new SphereShape(2.0f);

		// Original shape
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(sphere_shape, new RVec3(-20, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

		// Uniformly scaled shape < 1
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShape(sphere_shape, Vec3.sReplicate(0.25f)), new RVec3(-10, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

		// Uniformly scaled shape > 1
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShape(sphere_shape, Vec3.sReplicate(2.0f)), new RVec3(0, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

		// Flipped in 2 axis
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShape(sphere_shape, new Vec3(-0.25f, 0.25f, -0.25f)), new RVec3(10, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

		// Inside out
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShape(sphere_shape, Vec3.sReplicate(-0.25f)), new RVec3(20, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);
	}
}
