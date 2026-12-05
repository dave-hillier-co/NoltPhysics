// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// PORT-TODO(type): the source derives from Test and SoftBodyContactListener; C# allows one base class and SoftBodyContactListener is a class in the port, so it cannot be an interface base. The second base is omitted and SetSoftBodyContactListener(this) and the override below need the listener resolved.
internal class SoftBodyVsFastMovingTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Shows interaction between a fast moving (CCD) object and a soft body.";
	}

	// See: Test
	public override void Initialize()
	{
		// Install contact listener for soft bodies
		mPhysicsSystem.SetSoftBodyContactListener(this);

		// Floor
		CreateFloor();

		// Create sphere moving towards the cloth
		BodyCreationSettings bcs = new BodyCreationSettings(new SphereShape(1.0f), new RVec3(-2, 20, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
		bcs.mMotionQuality = EMotionQuality.LinearCast;
		bcs.mOverrideMassProperties = EOverrideMassProperties.CalculateInertia;
		bcs.mMassPropertiesOverride.mMass = 25.0f;
		bcs.mLinearVelocity = new Vec3(0, -250, 0);
		mBodyInterface.CreateAndAddBody(bcs, EActivation.Activate);

		// Create cloth that's fixated at the corners
		SoftBodyCreationSettings cloth = new SoftBodyCreationSettings(SoftBodyCreator.CreateClothWithFixatedCorners(), new RVec3(0, 15, 0), Quat.sRotation(Vec3.sAxisX(), 0.1f * JPH_PI) * Quat.sRotation(Vec3.sAxisY(), 0.25f * JPH_PI), Layers.MOVING);
		cloth.mUpdatePosition = false; // Don't update the position of the cloth as it is fixed to the world
		cloth.mMakeRotationIdentity = false; // Test explicitly checks if soft bodies with a rotation collide with shapes properly
		mBodyInterface.CreateAndAddSoftBody(cloth, EActivation.Activate);

		// Create another body with a higher ID than the cloth
		bcs.mPosition = new RVec3(2, 20, 0);
		mBodyInterface.CreateAndAddBody(bcs, EActivation.Activate);
	}

	// See: SoftBodyContactListener
	public override void OnSoftBodyContactAdded(Body inSoftBody, in SoftBodyManifold inManifold)
	{
		// Draw contacts
		RMat44 com = inSoftBody.GetCenterOfMassTransform();
		foreach (SoftBodyVertex vertex in inManifold.GetVertices())
			if (inManifold.HasContact(vertex))
			{
				RVec3 position = com * inManifold.GetLocalContactPoint(vertex);
				Vec3 normal = inManifold.GetContactNormal(vertex);
				mDebugRenderer.DrawMarker(position, Color.sRed, 0.1f);
				mDebugRenderer.DrawArrow(position, position + normal, Color.sGreen, 0.1f);
			}
	}
}
