// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class ContactManifoldTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Spawns objects at an angle to test if the contact manifold is calculated correctly.";
	}

	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		Shape big_box = new BoxShape(new Vec3(4, 4, 4), 0.0f);
		Shape capsule = new CapsuleShape(5, 2);
		Shape long_box = new BoxShape(new Vec3(2, 7, 2));

		for (int i = 0; i < 3; ++i)
			for (int j = 0; j < 2; ++j)
			{
				// Create a box
				mBodyInterface.CreateAndAddBody(new BodyCreationSettings(big_box, new RVec3(-20.0f + i * 10.0f, 4, -20.0f + j * 40.0f), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

				// Place a dynamic body on it
				mBodyInterface.CreateAndAddBody(new BodyCreationSettings(j == 0 ? capsule : long_box, new RVec3(-20.0f + i * 10.0f, 12, -5.0f + i * 5.0f - 20.0f + j * 40.0f), Quat.sRotation(Vec3.sAxisY(), 0.1f * JPH_PI) * Quat.sRotation(Vec3.sAxisX(), 0.5f * JPH_PI), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);
			}
	}
}
