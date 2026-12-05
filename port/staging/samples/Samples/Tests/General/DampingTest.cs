// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

public class DampingTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Tests various values for linear and angular damping.";
	}

	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		Shape sphere = new SphereShape(2.0f);

		// Bodies with increasing damping
		for (int i = 0; i <= 10; ++i)
		{
			Body body = mBodyInterface.CreateBody(new BodyCreationSettings(sphere, new RVec3(-50.0f + i * 10.0f, 2.0f, -80.0f), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING));
			body.GetMotionProperties().SetAngularDamping(0.0f);
			body.GetMotionProperties().SetLinearDamping(0.1f * i);
			body.SetLinearVelocity(new Vec3(0, 0, 10));
			mBodyInterface.AddBody(body.GetID(), EActivation.Activate);
			SetBodyLabel(body.GetID(), string.Create(CultureInfo.InvariantCulture, $"Linear damping: {(double)body.GetMotionProperties().GetLinearDamping():F1}"));
		}

		for (int i = 0; i <= 10; ++i)
		{
			Body body = mBodyInterface.CreateBody(new BodyCreationSettings(sphere, new RVec3(-50.0f + i * 10.0f, 2.0f, -90.0f), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING));
			body.GetMotionProperties().SetLinearDamping(0.0f);
			body.GetMotionProperties().SetAngularDamping(0.1f * i);
			body.SetAngularVelocity(new Vec3(0, 10, 0));
			mBodyInterface.AddBody(body.GetID(), EActivation.Activate);
			SetBodyLabel(body.GetID(), string.Create(CultureInfo.InvariantCulture, $"Angular damping: {(double)body.GetMotionProperties().GetAngularDamping():F1}"));
		}
	}
}
