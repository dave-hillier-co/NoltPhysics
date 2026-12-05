// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// PORT-TODO(type): derives from Test and SoftBodyContactListener; the brief lists SoftBodyContactListener as a class, so the interface rule does not apply and the second base is not written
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
		mPhysicsSystem.SetSoftBodyContactListener(this);

		// Floor
		CreateFloor();

		// Create cloth that's fixated at the corners
		SoftBodyCreationSettings cloth = new SoftBodyCreationSettings(SoftBodyCreator.CreateClothWithFixatedCorners(), new RVec3(0, 10.0f, 0), Quat.sIdentity(), Layers.MOVING);
		mBodyInterface.CreateAndAddSoftBody(cloth, EActivation.Activate);

		// Some sensors to detect the cloth
		BodyCreationSettings cylinder_sensor = new BodyCreationSettings(new TaperedCylinderShapeSettings(4.0f, 1.0f, 2.0f), new RVec3(0, 6, 0), Quat.sRotation(Vec3.sAxisX(), 0.5f * JPH_PI), EMotionType.Static, Layers.SENSOR);
		cylinder_sensor.mIsSensor = true;
		mBodyInterface.CreateAndAddBody(cylinder_sensor, EActivation.DontActivate);

		BodyCreationSettings sphere_sensor = new BodyCreationSettings(new SphereShape(4.0f), new RVec3(4, 5, 0), Quat.sIdentity(), EMotionType.Static, Layers.SENSOR);
		sphere_sensor.mIsSensor = true;
		mBodyInterface.CreateAndAddBody(sphere_sensor, EActivation.DontActivate);

		// Sphere that falls on the cloth to check that we don't ignore this collision
		BodyCreationSettings bcs = new BodyCreationSettings(new SphereShape(1.0f), new RVec3(0, 15, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
		bcs.mOverrideMassProperties = EOverrideMassProperties.CalculateInertia;
		bcs.mMassPropertiesOverride.mMass = 500.0f;
		mBodyInterface.CreateAndAddBody(bcs, EActivation.Activate);
	}

	// See: SoftBodyContactListener
	public override void OnSoftBodyContactAdded(Body inSoftBody, in SoftBodyManifold inManifold)
	{
		// Draw the vertices that are in contact
		RMat44 com = inSoftBody.GetCenterOfMassTransform();
		// PORT-TODO(other): const reference iteration over a struct element; the brief gives no element reference rule for the container returned by GetVertices
		foreach (SoftBodyVertex v in inManifold.GetVertices())
			if (inManifold.HasContact(v))
				DebugRenderer.sInstance.DrawMarker(com * v.mPosition, Color.sGreen, 0.1f);

		// Draw the sensors that are in contact with the soft body
		for (uint i = 0; i < inManifold.GetNumSensorContacts(); ++i)
		{
			BodyID sensor_id = inManifold.GetSensorContactBodyID(i);
			using var @lock = new BodyLockRead(mPhysicsSystem.GetBodyLockInterfaceNoLock(), sensor_id); // Can't lock in a callback
			if (@lock.SucceededAndIsInBroadPhase())
			{
				AABox bounds = @lock.GetBody().GetWorldSpaceBounds();
				DebugRenderer.sInstance.DrawWireBox(bounds, Color.sGreen);
			}
		}
	}
}
