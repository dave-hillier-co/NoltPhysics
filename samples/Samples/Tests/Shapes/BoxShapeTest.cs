// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

internal class BoxShapeTest : Test
{
	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// Different sized boxes
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(20, 1, 1)), new RVec3(0, 10, 0), Quat.Identity(), MotionType.Dynamic, Layers.MOVING), Activation.Activate);

		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(2, 3, 4)), new RVec3(0, 10, 10), Quat.Rotation(Vec3.AxisZ(), 0.25f * JPH_PI), MotionType.Dynamic, Layers.MOVING), Activation.Activate);

		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(0.5f, 0.75f, 1.0f)), new RVec3(0, 10, 20), Quat.Rotation(Vec3.AxisX(), 0.25f * JPH_PI) * Quat.Rotation(Vec3.AxisZ(), 0.25f * JPH_PI), MotionType.Dynamic, Layers.MOVING), Activation.Activate);
	}
}
