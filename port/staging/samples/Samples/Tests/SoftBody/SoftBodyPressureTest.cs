// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

public class SoftBodyPressureTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Tests soft bodies with various values for internal pressure.";
	}

	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// Bodies with increasing pressure
		SoftBodyCreationSettings sphere = new SoftBodyCreationSettings(SoftBodyCreator.CreateSphere(2.0f), RVec3.sZero(), Quat.sIdentity(), Layers.MOVING);

		for (int i = 0; i <= 10; ++i)
		{
			sphere.mPosition = new RVec3(-50.0f + i * 10.0f, 10.0f, 0);
			sphere.mPressure = 1000.0f * i;
			BodyID id = mBodyInterface.CreateAndAddSoftBody(sphere, EActivation.Activate);
			SetBodyLabel(id, string.Create(CultureInfo.InvariantCulture, $"Pressure: {FormatG((double)sphere.mPressure, 6)}"));
		}
	}
}
