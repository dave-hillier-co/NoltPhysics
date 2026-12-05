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
		foreach (ref SoftBodySharedSettings.Vertex v in CollectionsMarshal.AsSpan(sphere_settings.mVertices))
			v.mVelocity = new Float3(0, 0, 10);
		SoftBodyCreationSettings sphere = new SoftBodyCreationSettings(sphere_settings, RVec3.sZero(), Quat.sIdentity(), Layers.MOVING);
		sphere.mPressure = 2000.0f;

		for (int i = 0; i <= 10; ++i)
		{
			sphere.mPosition = new RVec3(-50.0f + i * 10.0f, 1.0f, 0);
			sphere.mFriction = 0.1f * i;
			BodyID id = mBodyInterface.CreateAndAddSoftBody(sphere, EActivation.Activate);
			SetBodyLabel(id, string.Create(CultureInfo.InvariantCulture, $"Friction: {(double)sphere.mFriction:F1}"));
		}

		SoftBodySharedSettings cube_settings = SoftBodySharedSettings.sCreateCube(5, 0.5f);
		foreach (ref SoftBodySharedSettings.Vertex v in CollectionsMarshal.AsSpan(cube_settings.mVertices))
			v.mVelocity = new Float3(0, 0, 10);
		SoftBodyCreationSettings cube = new SoftBodyCreationSettings(cube_settings, RVec3.sZero(), Quat.sIdentity(), Layers.MOVING);

		for (int i = 0; i <= 10; ++i)
		{
			cube.mPosition = new RVec3(-50.0f + i * 10.0f, 1.0f, -5.0f);
			cube.mFriction = 0.1f * i;
			BodyID id = mBodyInterface.CreateAndAddSoftBody(cube, EActivation.Activate);
			SetBodyLabel(id, string.Create(CultureInfo.InvariantCulture, $"Friction: {(double)cube.mFriction:F1}"));
		}
	}
}
