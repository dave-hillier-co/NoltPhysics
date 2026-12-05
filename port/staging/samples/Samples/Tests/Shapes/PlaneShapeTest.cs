// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class PlaneShapeTest : Test
{
	// See: Test
	public override void Initialize()
	{
		// Create a plane as floor
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new PlaneShape(new Plane(new Vec3(0.1f, 1.0f, 0.0f).Normalized(), 1.0f), null, 100), new RVec3(0, 0, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Add some shapes
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new SphereShape(0.5f), new RVec3(0, 1, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(Vec3.sReplicate(0.5f)), new RVec3(2, 1, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);
	}
}
