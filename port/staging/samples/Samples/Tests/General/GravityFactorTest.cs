// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

public class GravityFactorTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Bodies with varying gravity factor.";
	}

	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		Shape box = new BoxShape(new Vec3(2.0f, 2.0f, 2.0f));

		// Bodies with increasing gravity fraction
		for (int i = 0; i <= 10; ++i)
		{
			Body body = mBodyInterface.CreateBody(new BodyCreationSettings(box, new RVec3(-50.0f + i * 10.0f, 25.0f, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING));
			body.GetMotionProperties().SetGravityFactor(0.1f * i);
			mBodyInterface.AddBody(body.GetID(), EActivation.Activate);
			SetBodyLabel(body.GetID(), string.Create(CultureInfo.InvariantCulture, $"Gravity: {(double)body.GetMotionProperties().GetGravityFactor():F1}"));
		}
	}
}
