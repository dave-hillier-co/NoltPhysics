// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

public class SoftBodyFrictionTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Tests soft bodies with various values for friction. Note that this has very little effect.";
	}

	// See: Test
	public override void Initialize()
	{
		// Floor
		Body floor = CreateFloor();
		floor.SetFriction(1.0f);

		// Bodies with increasing friction
		SoftBodySharedSettings sphere_settings = SoftBodyCreator.CreateSphere();
		foreach (ref SoftBodySharedSettings.Vertex v in CollectionsMarshal.AsSpan(sphere_settings.Vertices))
			v.Velocity = new Float3(0, 0, 10);
		SoftBodyCreationSettings sphere = new SoftBodyCreationSettings(sphere_settings, RVec3.Zero(), Quat.Identity(), Layers.MOVING);
		sphere.Pressure = 2000.0f;

		for (int i = 0; i <= 10; ++i)
		{
			sphere.Position = new RVec3(-50.0f + i * 10.0f, 1.0f, 0);
			sphere.Friction = 0.1f * i;
			BodyID id = mBodyInterface.CreateAndAddSoftBody(sphere, Activation.Activate);
			SetBodyLabel(id, string.Create(CultureInfo.InvariantCulture, $"Friction: {(double)sphere.Friction:F1}"));
		}

		SoftBodySharedSettings cube_settings = SoftBodySharedSettings.CreateCube(5, 0.5f);
		foreach (ref SoftBodySharedSettings.Vertex v in CollectionsMarshal.AsSpan(cube_settings.Vertices))
			v.Velocity = new Float3(0, 0, 10);
		SoftBodyCreationSettings cube = new SoftBodyCreationSettings(cube_settings, RVec3.Zero(), Quat.Identity(), Layers.MOVING);

		for (int i = 0; i <= 10; ++i)
		{
			cube.Position = new RVec3(-50.0f + i * 10.0f, 1.0f, -5.0f);
			cube.Friction = 0.1f * i;
			BodyID id = mBodyInterface.CreateAndAddSoftBody(cube, Activation.Activate);
			SetBodyLabel(id, string.Create(CultureInfo.InvariantCulture, $"Friction: {(double)cube.Friction:F1}"));
		}
	}
}
