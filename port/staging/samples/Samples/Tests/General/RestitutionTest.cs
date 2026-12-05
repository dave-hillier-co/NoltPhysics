// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

public class RestitutionTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Bodies with varying restitutions.";
	}

	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		Shape sphere = new SphereShape(2.0f);
		Shape box = new BoxShape(new Vec3(2.0f, 2.0f, 2.0f));

		// Bodies with increasing restitution
		for (int i = 0; i <= 10; ++i)
		{
			BodyCreationSettings settings = new BodyCreationSettings(sphere, new RVec3(-50.0f + i * 10.0f, 20.0f, -20.0f), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
			settings.mRestitution = 0.1f * i;
			settings.mLinearDamping = 0.0f;
			BodyID id = mBodyInterface.CreateAndAddBody(settings, EActivation.Activate);
			SetBodyLabel(id, StringFormat(string.Create(CultureInfo.InvariantCulture, $"Restitution: {(double)settings.mRestitution:F1}")));
		}

		for (int i = 0; i <= 10; ++i)
		{
			BodyCreationSettings settings = new BodyCreationSettings(box, new RVec3(-50.0f + i * 10.0f, 20.0f, 20.0f), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
			settings.mRestitution = 0.1f * i;
			settings.mLinearDamping = 0.0f;
			BodyID id = mBodyInterface.CreateAndAddBody(settings, EActivation.Activate);
			SetBodyLabel(id, StringFormat(string.Create(CultureInfo.InvariantCulture, $"Restitution: {(double)settings.mRestitution:F1}")));
		}
	}

	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		// Draw a line to show the initial height of the bodies
		mDebugRenderer.DrawLine(new RVec3(-55.0f, 20.0f, -20.0f), new RVec3(55.0f, 20.0f, -20.0f), Color.sGreen);
		mDebugRenderer.DrawLine(new RVec3(-55.0f, 20.0f, 20.0f), new RVec3(55.0f, 20.0f, 20.0f), Color.sGreen);
	}
}
