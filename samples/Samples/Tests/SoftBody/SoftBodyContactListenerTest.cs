// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

internal class SoftBodyContactListenerTest : Test
{
	// Deviation: C# has one base class, so the SoftBodyContactListener base is a nested listener that forwards to this test
	private sealed class Listener : SoftBodyContactListener
	{
		public Listener(SoftBodyContactListenerTest inTest)
		{
			mTest = inTest;
		}

		public override SoftBodyValidateResult OnSoftBodyContactValidate(Body inSoftBody, Body inOtherBody, ref SoftBodyContactSettings ioSettings)
		{
			return mTest.OnSoftBodyContactValidate(inSoftBody, inOtherBody, ref ioSettings);
		}

		public override void OnSoftBodyContactAdded(Body inSoftBody, in SoftBodyManifold inManifold)
		{
			mTest.OnSoftBodyContactAdded(inSoftBody, inManifold);
		}

		private readonly SoftBodyContactListenerTest mTest;
	}

	// Description of the test
	public override string GetDescription()
	{
		return "Shows how to use contact listeners for soft bodies to affect the simulation.";
	}

	// See: Test
	public override void Initialize()
	{
		// Install contact listener for soft bodies
		mPhysicsSystem.SetSoftBodyContactListener(new Listener(this));

		// Floor
		CreateFloor();

		// Start the 1st cycle
		StartCycle();
	}

	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		mTime += inParams.mDeltaTime;
		if (mTime > 2.5f)
		{
			// Next cycle
			mCycle = (mCycle + 1) % 10;
			mTime = 0.0f;

			// Remove the old scene
			mBodyInterface.RemoveBody(mOtherBodyID);
			mBodyInterface.DestroyBody(mOtherBodyID);
			mBodyInterface.RemoveBody(mSoftBodyID);
			mBodyInterface.DestroyBody(mSoftBodyID);

			// Start the new
			StartCycle();
		}

		UpdateLabel();
	}

	public override void GetInitialCamera(ref CameraState ioState)
	{
		ioState.mPos = new RVec3(15, 10, 15);
	}

	// Test is not deterministic as it creates/removes bodies in a way that's not compatible with the determinism check
	public override bool IsDeterministic()
	{
		return false;
	}

	// See: SoftBodyContactListener
	public SoftBodyValidateResult OnSoftBodyContactValidate(Body inSoftBody, Body inOtherBody, ref SoftBodyContactSettings ioSettings)
	{
		switch (mCycle)
		{
		case 0:
			// Normal
			return SoftBodyValidateResult.AcceptContact;

		case 1:
			// Makes the sphere 10x as heavy
			ioSettings.InvMassScale2 = 0.1f;
			ioSettings.InvInertiaScale2 = 0.1f;
			return SoftBodyValidateResult.AcceptContact;

		case 2:
			// Makes the cloth 10x as heavy
			ioSettings.InvMassScale1 = 0.1f;
			return SoftBodyValidateResult.AcceptContact;

		case 3:
			// Makes the sphere have infinite mass
			ioSettings.InvMassScale2 = 0.0f;
			ioSettings.InvInertiaScale2 = 0.0f;
			return SoftBodyValidateResult.AcceptContact;

		case 4:
			// Makes the cloth have infinite mass
			ioSettings.InvMassScale1 = 0.0f;
			return SoftBodyValidateResult.AcceptContact;

		case 5:
			// Sensor contact
			ioSettings.IsSensor = true;
			return SoftBodyValidateResult.AcceptContact;

		case 6:
			// No contacts
			return SoftBodyValidateResult.RejectContact;

		case 7:
			// Kinematic sphere
			return SoftBodyValidateResult.AcceptContact;

		case 8:
			// Kinematic sphere, cloth infinite mass
			ioSettings.InvMassScale1 = 0.0f;
			return SoftBodyValidateResult.AcceptContact;

		case 9:
			// Kinematic sphere, sensor contact
			ioSettings.IsSensor = true;
			return SoftBodyValidateResult.AcceptContact;

		default:
			// No contacts
			return SoftBodyValidateResult.RejectContact;
		}
	}

	public void OnSoftBodyContactAdded(Body inSoftBody, in SoftBodyManifold inManifold)
	{
		// Draw contacts
		RMat44 com = inSoftBody.GetCenterOfMassTransform();
		foreach (ref readonly SoftBodyVertex vertex in CollectionsMarshal.AsSpan(inManifold.Vertices))
			if (inManifold.HasContact(vertex))
			{
				RVec3 position = com * inManifold.GetLocalContactPoint(vertex);
				Vec3 normal = inManifold.GetContactNormal(vertex);
				mDebugRenderer.DrawMarker(position, Color.Red, 0.1f);
				mDebugRenderer.DrawArrow(position, position + normal, Color.Green, 0.1f);
			}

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

	private void UpdateLabel()
	{
		// Draw current state
		string[] cycle_names = { "Accept contact", "Sphere 10x mass", "Cloth 10x mass", "Sphere infinite mass", "Cloth infinite mass", "Sensor contact", "Reject contact", "Kinematic Sphere", "Kinematic Sphere, cloth infinite mass", "Kinematic sphere, sensor contact", "Kinematic Sphere, reject contact" };
		SetBodyLabel(mOtherBodyID, cycle_names[mCycle]);
	}

	private void StartCycle()
	{
		// Create the cloth
		SoftBodySharedSettings cloth_settings = SoftBodyCreator.CreateClothWithFixatedCorners(15, 15, 0.75f);

		// Create cloth that's fixated at the corners
		SoftBodyCreationSettings cloth = new SoftBodyCreationSettings(cloth_settings, new RVec3(0, 5, 0), Quat.Rotation(Vec3.AxisY(), 0.25f * JPH_PI), Layers.MOVING);
		cloth.UpdatePosition = false; // Don't update the position of the cloth as it is fixed to the world
		cloth.MakeRotationIdentity = false; // Test explicitly checks if soft bodies with a rotation collide with shapes properly
		mSoftBodyID = mBodyInterface.CreateAndAddSoftBody(cloth, Activation.Activate);

		// If we want a kinematic sphere
		bool kinematic = mCycle > 6;

		// Create sphere
		BodyCreationSettings bcs = new BodyCreationSettings(new SphereShape(1.0f), new RVec3(0, 7, 0), Quat.Identity(), kinematic ? MotionType.Kinematic : MotionType.Dynamic, Layers.MOVING);
		bcs.OverrideMassProperties = OverrideMassProperties.CalculateInertia;
		bcs.MassPropertiesOverride.Mass = 100.0f;
		if (kinematic)
			bcs.LinearVelocity = new Vec3(0, -2.5f, 0);
		mOtherBodyID = mBodyInterface.CreateAndAddBody(bcs, Activation.Activate);

		UpdateLabel();
	}

	private float mTime = 0.0f;
	private int mCycle = 0;
	private BodyID mSoftBodyID = new BodyID();
	private BodyID mOtherBodyID = new BodyID();
}
