// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

public class SoftBodyRestitutionTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Tests soft bodies with various values for restitution. Note that this has very little effect.";
	}

	// See: Test
	public override void Initialize()
	{
		// Floor
		Body floor = CreateFloor();
		floor.SetRestitution(0.0f);

		// Bodies with increasing restitution
		SoftBodyCreationSettings sphere = new SoftBodyCreationSettings(SoftBodyCreator.CreateSphere(1.0f, 10, 20, SoftBodySharedSettings.BendType.None, new SoftBodySharedSettings.VertexAttributes(1.0e-4f, 1.0e-4f, 1.0e-3f)), RVec3.Zero(), Quat.Identity(), Layers.MOVING);
		sphere.Pressure = 2000.0f;

		for (int i = 0; i <= 10; ++i)
		{
			sphere.Position = new RVec3(-50.0f + i * 10.0f, 10.0f, 0);
			sphere.Restitution = 0.1f * i;
			BodyID id = mBodyInterface.CreateAndAddSoftBody(sphere, Activation.Activate);
			SetBodyLabel(id, string.Create(CultureInfo.InvariantCulture, $"Restitution: {(double)sphere.Restitution:F1}"));
		}

		SoftBodyCreationSettings cube = new SoftBodyCreationSettings(SoftBodySharedSettings.CreateCube(5, 0.5f), RVec3.Zero(), Quat.Identity(), Layers.MOVING);

		for (int i = 0; i <= 10; ++i)
		{
			cube.Position = new RVec3(-50.0f + i * 10.0f, 10.0f, -5.0f);
			cube.Restitution = 0.1f * i;
			BodyID id = mBodyInterface.CreateAndAddSoftBody(cube, Activation.Activate);
			SetBodyLabel(id, string.Create(CultureInfo.InvariantCulture, $"Restitution: {(double)cube.Restitution:F1}"));
		}
	}
}
