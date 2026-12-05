// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

// PORT-TODO(type): ModifyMassTest derives from Test and from ContactListener; neither is a C# interface here, so the ContactListener base is not expressed
public class ModifyMassTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return	"Uses a contact listener to modify the mass of bodies per contacting body pair.\n" +
				"Can be used to e.g. make a dynamic body respond normally to one body and appear to have infinite mass for another.";
	}

	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// Create two spheres on a collision course
		BodyCreationSettings bcs = new BodyCreationSettings(new SphereShape(1.0f), RVec3.sZero(), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
		bcs.mRestitution = 1.0f;
		mBodies[0] = mBodyInterface.CreateAndAddBody(bcs, EActivation.Activate);
		mBodies[1] = mBodyInterface.CreateAndAddBody(bcs, EActivation.Activate);
		ResetBodies(0);
		UpdateLabels();
	}

	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		const float cTimeBetweenTests = 2.0f;

		int old_cycle = (int)(mTime / cTimeBetweenTests);
		mTime += inParams.mDeltaTime;
		int new_cycle = (int)(mTime / cTimeBetweenTests);
		if (old_cycle != new_cycle)
			ResetBodies(new_cycle);

		UpdateLabels();
	}

	public override void SaveState(StateRecorder inStream)
	{
		base.SaveState(inStream);

		inStream.Write(mTime);
	}

	public override void RestoreState(StateRecorder inStream)
	{
		base.RestoreState(inStream);

		inStream.Read(ref mTime);
	}

	// If this test implements a contact listener, it should be returned here
	public override ContactListener GetContactListener()
	{
		return this;
	}

	// See: ContactListener
	public override void OnContactAdded(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
	{
		// We're only concerned with dynamic bodies (floor gets normal collision response)
		if (!inBody1.IsDynamic() || !inBody2.IsDynamic())
			return;

		// Override the mass of body 1
		float scale1 = sGetInvMassScale(inBody1);
		ioSettings.mInvMassScale1 = scale1;
		ioSettings.mInvInertiaScale1 = scale1;

		// Override the mass of body 2
		float scale2 = sGetInvMassScale(inBody2);
		ioSettings.mInvMassScale2 = scale2;
		ioSettings.mInvInertiaScale2 = scale2;
	}

	public override void OnContactPersisted(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
	{
		OnContactAdded(inBody1, inBody2, inManifold, ref ioSettings);
	}

	// Get the scale factor for a body based on its user data
	private static float sGetInvMassScale(Body inBody)
	{
		uint64 ud = inBody.GetUserData();
		int index = (int)(((ud & 1) != 0 ? (ud >> 1) : (ud >> 3)) & 0b11);
		Span<float> mass_overrides = [1.0f, 0.0f, 0.5f, 2.0f];
		return mass_overrides[index];
	}

	// Reset the bodies to their initial states
	private void ResetBodies(int inCycle)
	{
		mBodyInterface.SetPositionAndRotation(mBodies[0], RVec3(-5, 5, 0), Quat.sIdentity(), EActivation.Activate);
		mBodyInterface.SetLinearAndAngularVelocity(mBodies[0], Vec3(10, 0, 0), Vec3.sZero());
		mBodyInterface.SetUserData(mBodies[0], (uint64)(inCycle << 1));

		mBodyInterface.SetPositionAndRotation(mBodies[1], RVec3(5, 5, 0), Quat.sIdentity(), EActivation.Activate);
		mBodyInterface.SetLinearAndAngularVelocity(mBodies[1], Vec3(-10, 0, 0), Vec3.sZero());
		mBodyInterface.SetUserData(mBodies[1], (uint64)((inCycle << 1) + 1));
	}

	// Update the labels on the bodies
	private void UpdateLabels()
	{
		foreach (BodyID id in mBodies)
		{
			using var body_lock = new BodyLockRead(mPhysicsSystem.GetBodyLockInterface(), id);
			if (body_lock.Succeeded())
			{
				Body body = body_lock.GetBody();
				SetBodyLabel(id, StringFormat(string.Create(CultureInfo.InvariantCulture, $"Inv mass scale: {(double)sGetInvMassScale(body):F1}\nVelocity X: {(double)body.GetLinearVelocity().GetX():F1}")));
			}
		}
	}

	private float mTime = 0.0f;

	private BodyID[] mBodies = [new BodyID(), new BodyID()];
}
