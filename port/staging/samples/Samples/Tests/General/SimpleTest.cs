// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class SimpleTest : Test, IDisposable
{
	// Description of the test
	public override string GetDescription()
	{
		return "Very basic test that just drops a few objects on the floor.";
	}

	// Destructor
	// PORT-TODO(destructor): the destructor unregistered the activation listener; Dispose() must run where the test is destroyed
	public void Dispose()
	{
		// Unregister activation listener
		mPhysicsSystem.SetBodyActivationListener(null);
	}

	// See: Test
	public override void Initialize()
	{
		// Register activation listener
		mPhysicsSystem.SetBodyActivationListener(mBodyActivationListener);

		// Floor
		CreateFloor();

		Shape box_shape = new BoxShape(new Vec3(0.5f, 1.0f, 2.0f));

		// Dynamic body 1
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(box_shape, new RVec3(0, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

		// Dynamic body 2
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(box_shape, new RVec3(5, 10, 0), Quat.sRotation(Vec3.sAxisX(), 0.25f * JPH_PI), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

		// Dynamic body 3
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new SphereShape(2.0f), new RVec3(10, 10, 0), Quat.sRotation(Vec3.sAxisX(), 0.25f * JPH_PI), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);
	}

	// A demo of the activation listener
	private class Listener : BodyActivationListener
	{
		public override void OnBodyActivated(in BodyID inBodyID, uint64 inBodyUserData)
		{
			Trace($"Body {inBodyID.GetIndex()} activated");
		}

		public override void OnBodyDeactivated(in BodyID inBodyID, uint64 inBodyUserData)
		{
			Trace($"Body {inBodyID.GetIndex()} deactivated");
		}
	}

	private Listener mBodyActivationListener = new Listener();
}
