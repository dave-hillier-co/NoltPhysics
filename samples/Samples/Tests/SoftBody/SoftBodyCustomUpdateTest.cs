// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class SoftBodyCustomUpdateTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Shows how you can update a soft body outside of the main physics simulation step.";
	}

	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// Create a body but do not add it to the physics system (we're updating it ourselves)
		SoftBodyCreationSettings sphere = new SoftBodyCreationSettings(SoftBodyCreator.CreateSphere(1.0f, 10, 20, SoftBodySharedSettings.BendType.None, new SoftBodySharedSettings.VertexAttributes(1.0e-4f, 1.0e-4f, 1.0e-3f)), new RVec3(0, 5, 0), Quat.Identity(), Layers.MOVING);
		sphere.Pressure = 2000.0f;
		mBody = mBodyInterface.CreateSoftBody(sphere);
	}

	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		// Note that passing a variable delta time results in differences in behavior, usually you want to have a fixed time step.
		// For this demo we'll just clamp the delta time to 1/60th of a second and allow behavioral changes due to frame rate fluctuations.
		float dt = (1.0f / 60.0f < inParams.mDeltaTime ? 1.0f / 60.0f : inParams.mDeltaTime);

		// Call the update now
		SoftBodyMotionProperties mp = (SoftBodyMotionProperties)mBody.GetMotionProperties();
		mp.CustomUpdate(dt, mBody, mPhysicsSystem);

#if JPH_DEBUG_RENDERER
		// Draw it as well since it's not added to the world
		mBody.GetShape().Draw(mDebugRenderer, mBody.GetCenterOfMassTransform(), Vec3.One(), Color.White, false, false);
#else
		// Draw the vertices
		RMat44 com = mBody.GetCenterOfMassTransform();
		foreach (ref readonly SoftBodyVertex v in CollectionsMarshal.AsSpan(mp.Vertices))
			mDebugRenderer.DrawMarker(com * v.mPosition, Color.sRed, 0.1f);
#endif // JPH_DEBUG_RENDERER
	}

	private Body mBody;
}
