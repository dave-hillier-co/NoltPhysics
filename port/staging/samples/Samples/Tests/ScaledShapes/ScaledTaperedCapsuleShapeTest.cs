// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class ScaledTaperedCapsuleShapeTest : Test
{

	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// Create tapered capsule
		ShapeSettings tapered_capsule_shape = new TaperedCapsuleShapeSettings(2.0f, 0.75f, 1.25f);

		// Original shape
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(tapered_capsule_shape, new RVec3(-20, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

		// Uniformly scaled shape < 1
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShapeSettings(tapered_capsule_shape, Vec3.sReplicate(0.25f)), new RVec3(-10, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

		// Uniformly scaled shape > 1
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShapeSettings(tapered_capsule_shape, Vec3.sReplicate(2.0f)), new RVec3(0, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

		// Flipped in 2 axis
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShapeSettings(tapered_capsule_shape, new Vec3(-1.5f, -1.5f, 1.5f)), new RVec3(10, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

		// Inside out
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShapeSettings(tapered_capsule_shape, Vec3.sReplicate(-0.75f)), new RVec3(20, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);
	}
}
