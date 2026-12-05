// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// PORT-TODO(type): SoftBodyContactListener is a second base class; C# has one base class and the brief lists it as a class, not an interface
internal class SoftBodyContactListenerTest : Test, SoftBodyContactListener
{
	// Description of the test
	public override string GetDescription()
	{
		return "Shows how to use contact listeners for soft bodies to affect the simulation.";
	}

	// See: Test
	public override void Initialize()
	{
		// Install contact listener for soft bodies
		mPhysicsSystem.SetSoftBodyContactListener(this);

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
	public override SoftBodyValidateResult OnSoftBodyContactValidate(Body inSoftBody, Body inOtherBody, ref SoftBodyContactSettings ioSettings)
	{
		switch (mCycle)
		{
		case 0:
			// Normal
			return SoftBodyValidateResult.AcceptContact;

		case 1:
			// Makes the sphere 10x as heavy
			ioSettings.mInvMassScale2 = 0.1f;
			ioSettings.mInvInertiaScale2 = 0.1f;
			return SoftBodyValidateResult.AcceptContact;

		case 2:
			// Makes the cloth 10x as heavy
			ioSettings.mInvMassScale1 = 0.1f;
			return SoftBodyValidateResult.AcceptContact;

		case 3:
			// Makes the sphere have infinite mass
			ioSettings.mInvMassScale2 = 0.0f;
			ioSettings.mInvInertiaScale2 = 0.0f;
			return SoftBodyValidateResult.AcceptContact;

		case 4:
			// Makes the cloth have infinite mass
			ioSettings.mInvMassScale1 = 0.0f;
			return SoftBodyValidateResult.AcceptContact;

		case 5:
			// Sensor contact
			ioSettings.mIsSensor = true;
			return SoftBodyValidateResult.AcceptContact;

		case 6:
			// No contacts
			return SoftBodyValidateResult.RejectContact;

		case 7:
			// Kinematic sphere
			return SoftBodyValidateResult.AcceptContact;

		case 8:
			// Kinematic sphere, cloth infinite mass
			ioSettings.mInvMassScale1 = 0.0f;
			return SoftBodyValidateResult.AcceptContact;

		case 9:
			// Kinematic sphere, sensor contact
			ioSettings.mIsSensor = true;
			return SoftBodyValidateResult.AcceptContact;

		default:
			// No contacts
			return SoftBodyValidateResult.RejectContact;
		}
	}

	public override void OnSoftBodyContactAdded(Body inSoftBody, in SoftBodyManifold inManifold)
	{
		// Draw contacts
		RMat44 com = inSoftBody.GetCenterOfMassTransform();
		// PORT-TODO(other): const reference to a struct element; the element reference rule for SoftBodyManifold is not in the brief
		foreach (SoftBodyVertex vertex in inManifold.GetVertices())
			if (inManifold.HasContact(vertex))
			{
				RVec3 position = com * inManifold.GetLocalContactPoint(vertex);
				Vec3 normal = inManifold.GetContactNormal(vertex);
				mDebugRenderer.DrawMarker(position, Color.sRed, 0.1f);
				mDebugRenderer.DrawArrow(position, position + normal, Color.sGreen, 0.1f);
			}

		// Draw the sensors that are in contact with the soft body
		for (uint i = 0; i < inManifold.GetNumSensorContacts(); ++i)
		{
			BodyID sensor_id = inManifold.GetSensorContactBodyID(i);
			// PORT-TODO(memory): BodyLockRead is a class local in a per-contact callback; the reuse rule needs a per-thread instance and reset that this brief does not name
			using var @lock = new BodyLockRead(mPhysicsSystem.GetBodyLockInterfaceNoLock(), sensor_id); // Can't lock in a callback
			if (@lock.SucceededAndIsInBroadPhase())
			{
				AABox bounds = @lock.GetBody().GetWorldSpaceBounds();
				DebugRenderer.sInstance.DrawWireBox(bounds, Color.sGreen);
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
		SoftBodyCreationSettings cloth = new SoftBodyCreationSettings(cloth_settings, new RVec3(0, 5, 0), Quat.sRotation(Vec3.sAxisY(), 0.25f * JPH_PI), Layers.MOVING);
		cloth.mUpdatePosition = false; // Don't update the position of the cloth as it is fixed to the world
		cloth.mMakeRotationIdentity = false; // Test explicitly checks if soft bodies with a rotation collide with shapes properly
		mSoftBodyID = mBodyInterface.CreateAndAddSoftBody(cloth, EActivation.Activate);

		// If we want a kinematic sphere
		bool kinematic = mCycle > 6;

		// Create sphere
		BodyCreationSettings bcs = new BodyCreationSettings(new SphereShape(1.0f), new RVec3(0, 7, 0), Quat.sIdentity(), kinematic ? EMotionType.Kinematic : EMotionType.Dynamic, Layers.MOVING);
		bcs.mOverrideMassProperties = EOverrideMassProperties.CalculateInertia;
		bcs.mMassPropertiesOverride.mMass = 100.0f;
		if (kinematic)
			bcs.mLinearVelocity = new Vec3(0, -2.5f, 0);
		mOtherBodyID = mBodyInterface.CreateAndAddBody(bcs, EActivation.Activate);

		UpdateLabel();
	}

	private float mTime = 0.0f;
	private int mCycle = 0;
	private BodyID mSoftBodyID = new BodyID();
	private BodyID mOtherBodyID = new BodyID();
}
