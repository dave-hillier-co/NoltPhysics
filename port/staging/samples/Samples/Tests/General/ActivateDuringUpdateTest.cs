// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class ActivateDuringUpdateTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return	"Three initially colliding boxes where only 1 is awake and has a high velocity.\n" +
				"The 2nd and 3rd box should wake up at the same time and not pass through each other.";
	}

	// Initialize the test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		BodyCreationSettings settings = new BodyCreationSettings();
		settings.SetShape(new BoxShape(Vec3.sReplicate(0.5f)));
		settings.mMotionType = EMotionType.Dynamic;
		settings.mObjectLayer = Layers.MOVING;

		const int cNumBodies = 3;
		const float cPenetrationSlop = mPhysicsSystem.GetPhysicsSettings().mPenetrationSlop;

		for (int i = 0; i < cNumBodies; ++i)
		{
			settings.mPosition = new RVec3(i * (1.0f - cPenetrationSlop), 2.0f, 0);
			BodyID body_id = mBodyInterface.CreateBody(settings).GetID();
			mBodyInterface.AddBody(body_id, EActivation.DontActivate);
			if (i == 0)
				mBodyInterface.SetLinearVelocity(body_id, new Vec3(500, 0, 0));
		}

		for (int i = 0; i < cNumBodies; ++i)
		{
			settings.mPosition = new RVec3(i * (1.0f - cPenetrationSlop), 2.0f, 2.0f);
			BodyID body_id = mBodyInterface.CreateBody(settings).GetID();
			mBodyInterface.AddBody(body_id, EActivation.DontActivate);
			if (i == cNumBodies - 1)
				mBodyInterface.SetLinearVelocity(body_id, new Vec3(-500, 0, 0));
		}
	}
}
