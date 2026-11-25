// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class StepListenerTest
{
	// Custom step listener that keeps track how often it has been called
	public class TestStepListener : PhysicsStepListener
	{
		public override void OnStep(in PhysicsStepListenerContext inContext)
		{
			CHECK(inContext.mDeltaTime == mExpectedDeltaTime);
			CHECK(inContext.mIsFirstStep == ((Volatile.Read(ref mCount) % mExpectedSteps) == 0));
			int new_count = Interlocked.Add(ref mCount, 1) - 1 + 1;
			CHECK(inContext.mIsLastStep == ((new_count % mExpectedSteps) == 0));
		}

		public int mCount = 0;
		public int mExpectedSteps;
		public float mExpectedDeltaTime = 0.0f;
	}

	// Perform the actual listener test with a variable amount of collision steps
	private static void DoTest(int inCollisionSteps)
	{
		PhysicsTestContext c = new PhysicsTestContext(1.0f / 60.0f, inCollisionSteps);

		// Initialize and add listeners
		// PORT-TODO(other): C++ default-constructs each array element; new T[N] leaves the elements null until they are constructed
		TestStepListener[] listeners = new TestStepListener[10];
		foreach (TestStepListener l in listeners)
		{
			l.mExpectedDeltaTime = 1.0f / 60.0f / inCollisionSteps;
			l.mExpectedSteps = inCollisionSteps;
		}
		foreach (TestStepListener l in listeners)
			c.GetSystem().AddStepListener(l);

		// Stepping without delta time should not trigger step listeners
		c.SimulateNoDeltaTime();
		foreach (TestStepListener l in listeners)
			CHECK(Volatile.Read(ref l.mCount) == 0);

		// Stepping with delta time should call the step listeners as they can activate bodies
		c.SimulateSingleStep();
		foreach (TestStepListener l in listeners)
			CHECK(Volatile.Read(ref l.mCount) == inCollisionSteps);

		// Adding an active body should have no effect, step listeners should still be called
		c.CreateBox(RVec3.sZero(), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, Vec3.sOne());

		// Step the simulation
		c.SimulateSingleStep();
		foreach (TestStepListener l in listeners)
			CHECK(Volatile.Read(ref l.mCount) == 2 * inCollisionSteps);

		// Unregister all listeners
		foreach (TestStepListener l in listeners)
			c.GetSystem().RemoveStepListener(l);

		// Step the simulation
		c.SimulateSingleStep();

		// Check that no further callbacks were triggered
		foreach (TestStepListener l in listeners)
			CHECK(Volatile.Read(ref l.mCount) == 2 * inCollisionSteps);
	}

	// Test the step listeners with a single collision step
	[Fact]
	public void TestStepListener1()
	{
		DoTest(1);
	}

	// Test the step listeners with two collision steps
	[Fact]
	public void TestStepListener2()
	{
		DoTest(2);
	}

	// Test the step listeners with four collision steps
	[Fact]
	public void TestStepListener4()
	{
		DoTest(4);
	}

	// Activate a body in a step listener
	private class TestActivateInStepListener_MyStepListener : PhysicsStepListener
	{
		public TestActivateInStepListener_MyStepListener(in BodyID inBodyID, BodyInterface inBodyInterface)
		{
			mBodyInterface = inBodyInterface;
			mBodyID = inBodyID;
		}

		public override void OnStep(in PhysicsStepListenerContext inContext)
		{
			if (inContext.mIsFirstStep)
			{
				// We activate the body and set a velocity in the first step
				CHECK(!mBodyInterface.IsActive(mBodyID));
				mBodyInterface.SetLinearVelocity(mBodyID, TestActivateInStepListener_cVelocity);
				CHECK(mBodyInterface.IsActive(mBodyID));
			}
			else
			{
				// In the second step, the body should already have been activated
				CHECK(mBodyInterface.IsActive(mBodyID));
			}
		}

		private BodyInterface mBodyInterface;
		private BodyID mBodyID;
	}

	private static readonly Vec3 TestActivateInStepListener_cVelocity = new Vec3(10.0f, 0, 0);

	[Fact]
	public void TestActivateInStepListener()
	{
		PhysicsTestContext c = new PhysicsTestContext(1.0f / 60.0f, 2);
		c.ZeroGravity();

		// Create a box
		Body body = c.CreateBox(RVec3.sZero(), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, Vec3.sOne(), EActivation.DontActivate);
		body.GetMotionProperties().SetLinearDamping(0.0f);
		BodyID body_id = body.GetID();

		TestActivateInStepListener_MyStepListener listener = new TestActivateInStepListener_MyStepListener(body_id, c.GetSystem().GetBodyInterfaceNoLock());
		c.GetSystem().AddStepListener(listener);

		c.SimulateSingleStep();

		BodyInterface bi = c.GetBodyInterface();
		CHECK(bi.IsActive(body_id));
		CHECK(bi.GetLinearVelocity(body_id) == TestActivateInStepListener_cVelocity);
		CHECK(bi.GetPosition(body_id) == (RVec3)(c.GetDeltaTime() * TestActivateInStepListener_cVelocity));
	}
}
