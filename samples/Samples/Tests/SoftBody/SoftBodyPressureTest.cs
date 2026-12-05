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
		SoftBodyCreationSettings sphere = new SoftBodyCreationSettings(SoftBodyCreator.CreateSphere(2.0f, 10, 20, SoftBodySharedSettings.BendType.None, new SoftBodySharedSettings.VertexAttributes(1.0e-4f, 1.0e-4f, 1.0e-3f)), RVec3.Zero(), Quat.Identity(), Layers.MOVING);

		for (int i = 0; i <= 10; ++i)
		{
			sphere.Position = new RVec3(-50.0f + i * 10.0f, 10.0f, 0);
			sphere.Pressure = 1000.0f * i;
			BodyID id = mBodyInterface.CreateAndAddSoftBody(sphere, Activation.Activate);
			SetBodyLabel(id, string.Create(CultureInfo.InvariantCulture, $"Pressure: {FormatG((double)sphere.Pressure, 6)}"));
		}
	}
}
