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
		SoftBodyCreationSettings sphere = new SoftBodyCreationSettings(SoftBodyCreator.CreateSphere(), RVec3.sZero(), Quat.sIdentity(), Layers.MOVING);
		sphere.mPressure = 2000.0f;

		for (int i = 0; i <= 10; ++i)
		{
			sphere.mPosition = new RVec3(-50.0f + i * 10.0f, 10.0f, 0);
			sphere.mRestitution = 0.1f * i;
			BodyID id = mBodyInterface.CreateAndAddSoftBody(sphere, EActivation.Activate);
			SetBodyLabel(id, StringFormat(string.Create(CultureInfo.InvariantCulture, $"Restitution: {(double)sphere.mRestitution:F1}")));
		}

		SoftBodyCreationSettings cube = new SoftBodyCreationSettings(SoftBodySharedSettings.sCreateCube(5, 0.5f), RVec3.sZero(), Quat.sIdentity(), Layers.MOVING);

		for (int i = 0; i <= 10; ++i)
		{
			cube.mPosition = new RVec3(-50.0f + i * 10.0f, 10.0f, -5.0f);
			cube.mRestitution = 0.1f * i;
			BodyID id = mBodyInterface.CreateAndAddSoftBody(cube, EActivation.Activate);
			SetBodyLabel(id, StringFormat(string.Create(CultureInfo.InvariantCulture, $"Restitution: {(double)cube.mRestitution:F1}")));
		}
	}
}
