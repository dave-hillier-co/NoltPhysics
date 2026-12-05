// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

internal class SoftBodyVsFastMovingTest : Test
{
	// The source's second base class SoftBodyContactListener: C# has one base class, so a nested listener forwards to this test
	private sealed class ContactListener : SoftBodyContactListener
	{
		private readonly SoftBodyVsFastMovingTest mTest;

		public ContactListener(SoftBodyVsFastMovingTest inTest)
		{
			mTest = inTest;
		}

		public override void OnSoftBodyContactAdded(Body inSoftBody, in SoftBodyManifold inManifold)
		{
			mTest.OnSoftBodyContactAdded(inSoftBody, inManifold);
		}
	}

	// Description of the test
	public override string GetDescription()
	{
		return "Shows interaction between a fast moving (CCD) object and a soft body.";
	}

	// See: Test
	public override void Initialize()
	{
		// Install contact listener for soft bodies
		mPhysicsSystem.SetSoftBodyContactListener(new ContactListener(this));

		// Floor
		CreateFloor();

		// Create sphere moving towards the cloth
		BodyCreationSettings bcs = new BodyCreationSettings(new SphereShape(1.0f), new RVec3(-2, 20, 0), Quat.Identity(), MotionType.Dynamic, Layers.MOVING);
		bcs.MotionQuality = MotionQuality.LinearCast;
		bcs.OverrideMassProperties = OverrideMassProperties.CalculateInertia;
		bcs.MassPropertiesOverride.Mass = 25.0f;
		bcs.LinearVelocity = new Vec3(0, -250, 0);
		mBodyInterface.CreateAndAddBody(bcs, Activation.Activate);

		// Create cloth that's fixated at the corners
		SoftBodyCreationSettings cloth = new SoftBodyCreationSettings(SoftBodyCreator.CreateClothWithFixatedCorners(), new RVec3(0, 15, 0), Quat.Rotation(Vec3.AxisX(), 0.1f * JPH_PI) * Quat.Rotation(Vec3.AxisY(), 0.25f * JPH_PI), Layers.MOVING);
		cloth.UpdatePosition = false; // Don't update the position of the cloth as it is fixed to the world
		cloth.MakeRotationIdentity = false; // Test explicitly checks if soft bodies with a rotation collide with shapes properly
		mBodyInterface.CreateAndAddSoftBody(cloth, Activation.Activate);

		// Create another body with a higher ID than the cloth
		bcs.Position = new RVec3(2, 20, 0);
		mBodyInterface.CreateAndAddBody(bcs, Activation.Activate);
	}

	// See: SoftBodyContactListener
	public void OnSoftBodyContactAdded(Body inSoftBody, in SoftBodyManifold inManifold)
	{
		// Draw contacts
		RMat44 com = inSoftBody.GetCenterOfMassTransform();
		foreach (SoftBodyVertex vertex in inManifold.Vertices)
			if (inManifold.HasContact(vertex))
			{
				RVec3 position = com * inManifold.GetLocalContactPoint(vertex);
				Vec3 normal = inManifold.GetContactNormal(vertex);
				mDebugRenderer.DrawMarker(position, Color.Red, 0.1f);
				mDebugRenderer.DrawArrow(position, position + normal, Color.Green, 0.1f);
			}
	}
}
