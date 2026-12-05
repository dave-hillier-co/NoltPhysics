// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class SoftBodyKinematicTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Shows how to make a soft body vertex kinematic and control it.";
	}

	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// A sphere
		SoftBodySharedSettings sphere_settings = SoftBodyCreator.CreateSphere();
		sphere_settings.mVertices[0].mInvMass = 0.0f;
		sphere_settings.mVertices[0].mVelocity = new Float3(0, 0, 5);
		SoftBodyCreationSettings sphere = new SoftBodyCreationSettings(sphere_settings, new RVec3(0, 5, 0), Quat.sIdentity(), Layers.MOVING);
		sphere.mPressure = 2000.0f;
		mSphereID = mBodyInterface.CreateAndAddSoftBody(sphere, EActivation.Activate);
	}

	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		// Update the velocity of the first vertex
		using var body_lock = new BodyLockWrite(mPhysicsSystem.GetBodyLockInterface(), mSphereID);
		if (body_lock.Succeeded())
		{
			Body body = body_lock.GetBody();
			SoftBodyMotionProperties mp = (SoftBodyMotionProperties)body.GetMotionProperties();
			RVec3 com = body.GetCenterOfMassPosition();
			if (com.GetZ() >= 10.0f)
				mp.GetVertex(0).mVelocity = new Vec3(0, 0, -5);
			else if (com.GetZ() <= -10.0f)
				mp.GetVertex(0).mVelocity = new Vec3(0, 0, 5);
		}
	}

	private BodyID mSphereID = new BodyID();
}
