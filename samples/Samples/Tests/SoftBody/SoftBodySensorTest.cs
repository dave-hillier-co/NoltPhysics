// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

internal class SoftBodySensorTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Shows interaction between a soft body and a sensor.";
	}

	// See: Test
	public override void Initialize()
	{
		// Install contact listener for soft bodies
		mPhysicsSystem.SetSoftBodyContactListener(new ContactListener(this));

		// Floor
		CreateFloor();

		// Create cloth that's fixated at the corners
		SoftBodyCreationSettings cloth = new SoftBodyCreationSettings(SoftBodyCreator.CreateClothWithFixatedCorners(), new RVec3(0, 10.0f, 0), Quat.Identity(), Layers.MOVING);
		mBodyInterface.CreateAndAddSoftBody(cloth, Activation.Activate);

		// Some sensors to detect the cloth
		BodyCreationSettings cylinder_sensor = new BodyCreationSettings(new TaperedCylinderShapeSettings(4.0f, 1.0f, 2.0f), new RVec3(0, 6, 0), Quat.Rotation(Vec3.AxisX(), 0.5f * JPH_PI), MotionType.Static, Layers.SENSOR);
		cylinder_sensor.IsSensor = true;
		mBodyInterface.CreateAndAddBody(cylinder_sensor, Activation.DontActivate);

		BodyCreationSettings sphere_sensor = new BodyCreationSettings(new SphereShape(4.0f), new RVec3(4, 5, 0), Quat.Identity(), MotionType.Static, Layers.SENSOR);
		sphere_sensor.IsSensor = true;
		mBodyInterface.CreateAndAddBody(sphere_sensor, Activation.DontActivate);

		// Sphere that falls on the cloth to check that we don't ignore this collision
		BodyCreationSettings bcs = new BodyCreationSettings(new SphereShape(1.0f), new RVec3(0, 15, 0), Quat.Identity(), MotionType.Dynamic, Layers.MOVING);
		bcs.OverrideMassProperties = OverrideMassProperties.CalculateInertia;
		bcs.MassPropertiesOverride.Mass = 500.0f;
		mBodyInterface.CreateAndAddBody(bcs, Activation.Activate);
	}

	// See: SoftBodyContactListener
	public void OnSoftBodyContactAdded(Body inSoftBody, in SoftBodyManifold inManifold)
	{
		// Draw the vertices that are in contact
		RMat44 com = inSoftBody.GetCenterOfMassTransform();
		foreach (SoftBodyVertex v in inManifold.Vertices)
			if (inManifold.HasContact(v))
				DebugRenderer.Instance.DrawMarker(com * v.Position, Color.Green, 0.1f);

		// Draw the sensors that are in contact with the soft body
		for (uint i = 0; i < inManifold.NumSensorContacts; ++i)
		{
			BodyID sensor_id = inManifold.GetSensorContactBodyID(i);
			using var @lock = new BodyLockRead(mPhysicsSystem.GetBodyLockInterfaceNoLock(), sensor_id); // Can't lock in a callback
			if (@lock.SucceededAndIsInBroadPhase())
			{
				AABox bounds = @lock.GetBody().WorldSpaceBounds;
				DebugRenderer.Instance.DrawWireBox(bounds, Color.Green);
			}
		}
	}

	// C# has a single base class, so the SoftBodyContactListener base of the C++ test is a forwarding listener
	private sealed class ContactListener : SoftBodyContactListener
	{
		private readonly SoftBodySensorTest mTest;

		public ContactListener(SoftBodySensorTest inTest)
		{
			mTest = inTest;
		}

		public override void OnSoftBodyContactAdded(Body inSoftBody, in SoftBodyManifold inManifold)
		{
			mTest.OnSoftBodyContactAdded(inSoftBody, inManifold);
		}
	}
}
