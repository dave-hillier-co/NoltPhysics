// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class ScaledTaperedCylinderShapeTest : Test
{
	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// Create tapered cylinder
		Shape tapered_cylinder_shape = new TaperedCylinderShapeSettings(2.0f, 0.75f, 1.25f).Create().Get();

		// Original shape
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(tapered_cylinder_shape, new RVec3(-20, 10, 0), Quat.Identity(), MotionType.Dynamic, Layers.MOVING), Activation.Activate);

		// Uniformly scaled shape
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShape(tapered_cylinder_shape, Vec3.Replicate(0.25f)), new RVec3(-10, 10, 0), Quat.Identity(), MotionType.Dynamic, Layers.MOVING), Activation.Activate);

		// Non-uniform scaled shape
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShape(tapered_cylinder_shape, new Vec3(0.25f, 0.5f, 0.25f)), new RVec3(0, 10, 0), Quat.Identity(), MotionType.Dynamic, Layers.MOVING), Activation.Activate);

		// Flipped in 2 axis
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShape(tapered_cylinder_shape, new Vec3(-1.5f, -0.5f, 1.5f)), new RVec3(10, 10, 0), Quat.Identity(), MotionType.Dynamic, Layers.MOVING), Activation.Activate);

		// Inside out
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShape(tapered_cylinder_shape, new Vec3(-0.25f, 1.5f, 0.25f)), new RVec3(20, 10, 0), Quat.Identity(), MotionType.Dynamic, Layers.MOVING), Activation.Activate);
	}
}
