// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class ScaledPlaneShapeTest : Test
{
	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		ShapeSettings plane_shape = new PlaneShapeSettings(new Plane(new Vec3(0.1f, 1.0f, 0.1f).Normalized(), -0.5f), null, 5.0f);

		// Original shape
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(plane_shape, new RVec3(-60, 10, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Uniformly scaled shape < 1
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShapeSettings(plane_shape, Vec3.sReplicate(0.5f)), new RVec3(-40, 10, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Uniformly scaled shape > 1
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShapeSettings(plane_shape, Vec3.sReplicate(1.5f)), new RVec3(-20, 10, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Non-uniform scaled shape
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShapeSettings(plane_shape, new Vec3(0.5f, 1.0f, 1.5f)), new RVec3(0, 10, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Flipped in 2 axis
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShapeSettings(plane_shape, new Vec3(-0.5f, 1.0f, -1.5f)), new RVec3(20, 10, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Inside out
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShapeSettings(plane_shape, new Vec3(-0.5f, 1.0f, 1.5f)), new RVec3(40, 10, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Upside down
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShapeSettings(plane_shape, new Vec3(0.5f, -1.0f, 1.5f)), new RVec3(60, 10, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Create a number of balls above the planes
		Shape sphere_shape = new SphereShape(0.2f);
		Shape box_shape = new BoxShape(new Vec3(0.2f, 0.2f, 0.4f), 0.01f);
		for (int i = 0; i < 7; ++i)
			for (int j = 0; j < 5; ++j)
				mBodyInterface.CreateAndAddBody(new BodyCreationSettings(((j & 1) != 0) ? box_shape : sphere_shape, new RVec3(-60.0f + 20.0f * i, 15.0f + 0.5f * j, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);
	}
}
