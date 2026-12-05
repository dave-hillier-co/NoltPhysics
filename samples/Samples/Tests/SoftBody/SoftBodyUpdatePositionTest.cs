// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class SoftBodyUpdatePositionTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return	"This test tests soft bodies with and without 'update position' and 'make rotation identity'.\n" +
				"The labels of the bodies that don't update their position will stay in place.\n" +
				"If you turn on 'Draw Bounding Boxes' then you will see that the cubes that with 'make rotation identity' have a smaller bounding box.";
	}

	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// Bodies with various settings for 'make rotation identity' and 'update position'
		SoftBodyCreationSettings sphere = new SoftBodyCreationSettings(SoftBodySharedSettings.CreateCube(5, 0.5f), RVec3.Zero(), Quat.Rotation(Vec3.Replicate(1.0f / Sqrt(3.0f)), 0.25f * JPH_PI), Layers.MOVING);

		for (int update_position = 0; update_position < 2; ++update_position)
			for (int make_rotation_identity = 0; make_rotation_identity < 2; ++make_rotation_identity)
			{
				sphere.Position = new RVec3(update_position * 10.0f, 10.0f, make_rotation_identity * 10.0f);
				sphere.UpdatePosition = update_position != 0;
				sphere.MakeRotationIdentity = make_rotation_identity != 0;
				BodyID id = mBodyInterface.CreateAndAddSoftBody(sphere, Activation.Activate);
				SetBodyLabel(id, $"UpdatePosition: {(update_position != 0 ? "On" : "Off")}\nMakeRotationIdentity: {(make_rotation_identity != 0 ? "On" : "Off")}");
			}
	}
}
