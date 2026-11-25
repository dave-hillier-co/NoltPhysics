// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class SensorTests
{
	// using LogEntry = LoggingContactListener::LogEntry;
	// using EType = LoggingContactListener::EType;

	[Fact]
	public void TestDynamicVsSensor()
	{
		PhysicsTestContext c = new PhysicsTestContext();
		c.ZeroGravity();

		// Register listener
		LoggingContactListener listener = new LoggingContactListener();
		c.GetSystem().SetContactListener(listener);

		// Sensor
		BodyCreationSettings sensor_settings = new BodyCreationSettings(new BoxShape(Vec3.sReplicate(1)), RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, Layers.SENSOR);
		sensor_settings.mIsSensor = true;
		BodyID sensor_id = c.GetBodyInterface().CreateAndAddBody(sensor_settings, EActivation.DontActivate);

		// Dynamic body moving downwards
		Body dynamic = c.CreateBox(new RVec3(0, 2, 0), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, Vec3.sReplicate(0.5f));
		dynamic.SetLinearVelocity(new Vec3(0, -1, 0));

		// After a single step the dynamic object should not have touched the sensor yet
		c.SimulateSingleStep();
		CHECK(listener.GetEntryCount() == 0);

		// After half a second and one step we should be touching the sensor
		c.Simulate(0.5f + c.GetStepDeltaTime());
		CHECK(listener.Contains(LoggingContactListener.EType.Add, dynamic.GetID(), sensor_id));
		listener.Clear();

		// The next step we require that the contact persists
		c.SimulateSingleStep();
		CHECK(listener.Contains(LoggingContactListener.EType.Persist, dynamic.GetID(), sensor_id));
		CHECK(!listener.Contains(LoggingContactListener.EType.Remove, dynamic.GetID(), sensor_id));
		listener.Clear();

		// After 3 more seconds we should have left the sensor at the bottom side
		c.Simulate(3.0f);
		CHECK(listener.Contains(LoggingContactListener.EType.Remove, dynamic.GetID(), sensor_id));
		CHECK_APPROX_EQUAL(dynamic.GetPosition(), new RVec3(0, -1.5f - 3.0f * c.GetDeltaTime(), 0), 1.0e-4f);
	}

	[Fact]
	public void TestKinematicVsSensor()
	{
		PhysicsTestContext c = new PhysicsTestContext();

		// Register listener
		LoggingContactListener listener = new LoggingContactListener();
		c.GetSystem().SetContactListener(listener);

		// Sensor
		BodyCreationSettings sensor_settings = new BodyCreationSettings(new BoxShape(Vec3.sReplicate(1)), RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, Layers.SENSOR);
		sensor_settings.mIsSensor = true;
		BodyID sensor_id = c.GetBodyInterface().CreateAndAddBody(sensor_settings, EActivation.DontActivate);

		// Kinematic body moving downwards
		Body kinematic = c.CreateBox(new RVec3(0, 2, 0), Quat.sIdentity(), EMotionType.Kinematic, EMotionQuality.Discrete, Layers.MOVING, Vec3.sReplicate(0.5f));
		kinematic.SetLinearVelocity(new Vec3(0, -1, 0));

		// After a single step the kinematic object should not have touched the sensor yet
		c.SimulateSingleStep();
		CHECK(listener.GetEntryCount() == 0);

		// After half a second and one step we should be touching the sensor
		c.Simulate(0.5f + c.GetStepDeltaTime());
		CHECK(listener.Contains(LoggingContactListener.EType.Add, kinematic.GetID(), sensor_id));
		listener.Clear();

		// The next step we require that the contact persists
		c.SimulateSingleStep();
		CHECK(listener.Contains(LoggingContactListener.EType.Persist, kinematic.GetID(), sensor_id));
		CHECK(!listener.Contains(LoggingContactListener.EType.Remove, kinematic.GetID(), sensor_id));
		listener.Clear();

		// After 3 more seconds we should have left the sensor at the bottom side
		c.Simulate(3.0f);
		CHECK(listener.Contains(LoggingContactListener.EType.Remove, kinematic.GetID(), sensor_id));
		CHECK_APPROX_EQUAL(kinematic.GetPosition(), new RVec3(0, -1.5f - 3.0f * c.GetDeltaTime(), 0), 1.0e-4f);
	}

	[Fact]
	public void TestKinematicVsKinematicSensor()
	{
		// Same as TestKinematicVsSensor but with the sensor being an active kinematic body

		PhysicsTestContext c = new PhysicsTestContext();

		// Register listener
		LoggingContactListener listener = new LoggingContactListener();
		c.GetSystem().SetContactListener(listener);

		// Kinematic sensor
		BodyCreationSettings sensor_settings = new BodyCreationSettings(new BoxShape(Vec3.sReplicate(1)), RVec3.sZero(), Quat.sIdentity(), EMotionType.Kinematic, Layers.SENSOR);
		sensor_settings.mIsSensor = true;
		BodyID sensor_id = c.GetBodyInterface().CreateAndAddBody(sensor_settings, EActivation.Activate);

		// Kinematic body moving downwards
		Body kinematic = c.CreateBox(new RVec3(0, 2, 0), Quat.sIdentity(), EMotionType.Kinematic, EMotionQuality.Discrete, Layers.MOVING, Vec3.sReplicate(0.5f));
		kinematic.SetLinearVelocity(new Vec3(0, -1, 0));

		// After a single step the kinematic object should not have touched the sensor yet
		c.SimulateSingleStep();
		CHECK(listener.GetEntryCount() == 0);

		// After half a second and one step we should be touching the sensor
		c.Simulate(0.5f + c.GetStepDeltaTime());
		CHECK(listener.Contains(LoggingContactListener.EType.Add, kinematic.GetID(), sensor_id));
		listener.Clear();

		// The next step we require that the contact persists
		c.SimulateSingleStep();
		CHECK(listener.Contains(LoggingContactListener.EType.Persist, kinematic.GetID(), sensor_id));
		CHECK(!listener.Contains(LoggingContactListener.EType.Remove, kinematic.GetID(), sensor_id));
		listener.Clear();

		// After 3 more seconds we should have left the sensor at the bottom side
		c.Simulate(3.0f);
		CHECK(listener.Contains(LoggingContactListener.EType.Remove, kinematic.GetID(), sensor_id));
		CHECK_APPROX_EQUAL(kinematic.GetPosition(), new RVec3(0, -1.5f - 3.0f * c.GetDeltaTime(), 0), 1.0e-4f);
	}

	[Fact]
	public void TestKinematicVsKinematicSensorReversed()
	{
		// Same as TestKinematicVsKinematicSensor but with bodies created in reverse order (this matters for Body::sFindCollidingPairsCanCollide because MotionProperties::mIndexInActiveBodies is swapped between the bodies)

		PhysicsTestContext c = new PhysicsTestContext();

		// Register listener
		LoggingContactListener listener = new LoggingContactListener();
		c.GetSystem().SetContactListener(listener);

		// Kinematic body moving downwards
		Body kinematic = c.CreateBox(new RVec3(0, 2, 0), Quat.sIdentity(), EMotionType.Kinematic, EMotionQuality.Discrete, Layers.MOVING, Vec3.sReplicate(0.5f));
		kinematic.SetLinearVelocity(new Vec3(0, -1, 0));

		// Kinematic sensor
		BodyCreationSettings sensor_settings = new BodyCreationSettings(new BoxShape(Vec3.sReplicate(1)), RVec3.sZero(), Quat.sIdentity(), EMotionType.Kinematic, Layers.SENSOR);
		sensor_settings.mIsSensor = true;
		BodyID sensor_id = c.GetBodyInterface().CreateAndAddBody(sensor_settings, EActivation.Activate);

		// After a single step the kinematic object should not have touched the sensor yet
		c.SimulateSingleStep();
		CHECK(listener.GetEntryCount() == 0);

		// After half a second and one step we should be touching the sensor
		c.Simulate(0.5f + c.GetStepDeltaTime());
		CHECK(listener.Contains(LoggingContactListener.EType.Add, kinematic.GetID(), sensor_id));
		listener.Clear();

		// The next step we require that the contact persists
		c.SimulateSingleStep();
		CHECK(listener.Contains(LoggingContactListener.EType.Persist, kinematic.GetID(), sensor_id));
		CHECK(!listener.Contains(LoggingContactListener.EType.Remove, kinematic.GetID(), sensor_id));
		listener.Clear();

		// After 3 more seconds we should have left the sensor at the bottom side
		c.Simulate(3.0f);
		CHECK(listener.Contains(LoggingContactListener.EType.Remove, kinematic.GetID(), sensor_id));
		CHECK_APPROX_EQUAL(kinematic.GetPosition(), new RVec3(0, -1.5f - 3.0f * c.GetDeltaTime(), 0), 1.0e-4f);
	}

	[Fact]
	public void TestDynamicSleepingVsStaticSensor()
	{
		PhysicsTestContext c = new PhysicsTestContext();

		// Register listener
		LoggingContactListener listener = new LoggingContactListener();
		c.GetSystem().SetContactListener(listener);

		// Sensor
		BodyCreationSettings sensor_settings = new BodyCreationSettings(new BoxShape(Vec3.sReplicate(1)), RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, Layers.SENSOR);
		sensor_settings.mIsSensor = true;
		Body sensor = c.GetBodyInterface().CreateBody(sensor_settings);
		c.GetBodyInterface().AddBody(sensor.GetID(), EActivation.DontActivate);

		// Floor
		Body floor = c.CreateFloor();

		// Dynamic body on floor (make them penetrate)
		Body dynamic = c.CreateBox(new RVec3(0, 0.5f - c.GetSystem().GetPhysicsSettings().mMaxPenetrationDistance, 0), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, Vec3.sReplicate(0.5f), EActivation.DontActivate);

		// After a single step (because the object is sleeping) there should not be a contact
		c.SimulateSingleStep();
		CHECK(listener.GetEntryCount() == 0);

		// The dynamic object should not be part of an island
		CHECK(!sensor.IsActive());
		CHECK(dynamic.GetMotionProperties().GetIslandIndexInternal() == Body.cInactiveIndex);

		// Activate the body
		c.GetBodyInterface().ActivateBody(dynamic.GetID());

		// After a single step we should have detected the collision with the floor and the sensor
		c.SimulateSingleStep();
		CHECK(listener.GetEntryCount() == 4);
		CHECK(listener.Contains(LoggingContactListener.EType.Validate, floor.GetID(), dynamic.GetID()));
		CHECK(listener.Contains(LoggingContactListener.EType.Add, floor.GetID(), dynamic.GetID()));
		CHECK(listener.Contains(LoggingContactListener.EType.Validate, sensor.GetID(), dynamic.GetID()));
		CHECK(listener.Contains(LoggingContactListener.EType.Add, sensor.GetID(), dynamic.GetID()));
		listener.Clear();

		// The dynamic object should be part of an island now
		CHECK(!sensor.IsActive());
		CHECK(dynamic.GetMotionProperties().GetIslandIndexInternal() != Body.cInactiveIndex);

		// After a second the body should have gone to sleep and the contacts should have been removed
		c.Simulate(1.0f);
		CHECK(!dynamic.IsActive());
		CHECK(listener.Contains(LoggingContactListener.EType.Remove, floor.GetID(), dynamic.GetID()));
		CHECK(listener.Contains(LoggingContactListener.EType.Remove, sensor.GetID(), dynamic.GetID()));

		// The dynamic object should not be part of an island
		CHECK(!sensor.IsActive());
		CHECK(dynamic.GetMotionProperties().GetIslandIndexInternal() == Body.cInactiveIndex);
	}

	[Fact]
	public void TestDynamicSleepingVsKinematicSensor()
	{
		PhysicsTestContext c = new PhysicsTestContext();

		// Register listener
		LoggingContactListener listener = new LoggingContactListener();
		c.GetSystem().SetContactListener(listener);

		// Kinematic sensor that is active (so will keep detecting contacts with sleeping bodies)
		BodyCreationSettings sensor_settings = new BodyCreationSettings(new BoxShape(Vec3.sReplicate(1)), RVec3.sZero(), Quat.sIdentity(), EMotionType.Kinematic, Layers.SENSOR);
		sensor_settings.mIsSensor = true;
		Body sensor = c.GetBodyInterface().CreateBody(sensor_settings);
		c.GetBodyInterface().AddBody(sensor.GetID(), EActivation.Activate);

		// Floor
		Body floor = c.CreateFloor();

		// Dynamic body on floor (make them penetrate)
		Body dynamic = c.CreateBox(new RVec3(0, 0.5f - c.GetSystem().GetPhysicsSettings().mMaxPenetrationDistance, 0), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, Vec3.sReplicate(0.5f), EActivation.DontActivate);

		// After a single step, there should be a contact with the sensor only (the sensor is active)
		c.SimulateSingleStep();
		CHECK(listener.GetEntryCount() == 2);
		CHECK(listener.Contains(LoggingContactListener.EType.Validate, sensor.GetID(), dynamic.GetID()));
		CHECK(listener.Contains(LoggingContactListener.EType.Add, sensor.GetID(), dynamic.GetID()));
		listener.Clear();

		// The sensor should be in its own island
		CHECK(sensor.GetMotionProperties().GetIslandIndexInternal() != Body.cInactiveIndex);
		CHECK(dynamic.GetMotionProperties().GetIslandIndexInternal() == Body.cInactiveIndex);

		// The second step, the contact with the sensor should have persisted
		c.SimulateSingleStep();
		CHECK(listener.GetEntryCount() == 1);
		CHECK(listener.Contains(LoggingContactListener.EType.Persist, sensor.GetID(), dynamic.GetID()));
		listener.Clear();

		// The sensor should still be in its own island
		CHECK(sensor.GetMotionProperties().GetIslandIndexInternal() != Body.cInactiveIndex);
		CHECK(dynamic.GetMotionProperties().GetIslandIndexInternal() == Body.cInactiveIndex);

		// Activate the body
		c.GetBodyInterface().ActivateBody(dynamic.GetID());

		// After a single step we should have detected collision with the floor and the collision with the sensor should have persisted
		c.SimulateSingleStep();
		CHECK(listener.GetEntryCount() == 3);
		CHECK(listener.Contains(LoggingContactListener.EType.Validate, floor.GetID(), dynamic.GetID()));
		CHECK(listener.Contains(LoggingContactListener.EType.Add, floor.GetID(), dynamic.GetID()));
		CHECK(listener.Contains(LoggingContactListener.EType.Persist, sensor.GetID(), dynamic.GetID()));
		listener.Clear();

		// The sensor should not be part of the same island as the dynamic body (they won't interact, so this is not needed)
		CHECK(sensor.GetMotionProperties().GetIslandIndexInternal() != Body.cInactiveIndex);
		CHECK(dynamic.GetMotionProperties().GetIslandIndexInternal() != Body.cInactiveIndex);
		CHECK(sensor.GetMotionProperties().GetIslandIndexInternal() != dynamic.GetMotionProperties().GetIslandIndexInternal());

		// After another step we should have persisted the collision with the floor and sensor
		c.SimulateSingleStep();
		CHECK(listener.GetEntryCount() >= 2); // Depending on if we used the contact cache or not there will be validate callbacks too
		CHECK(listener.Contains(LoggingContactListener.EType.Persist, floor.GetID(), dynamic.GetID()));
		CHECK(!listener.Contains(LoggingContactListener.EType.Remove, floor.GetID(), dynamic.GetID()));
		CHECK(listener.Contains(LoggingContactListener.EType.Persist, sensor.GetID(), dynamic.GetID()));
		CHECK(!listener.Contains(LoggingContactListener.EType.Remove, sensor.GetID(), dynamic.GetID()));
		listener.Clear();

		// The same islands as the previous step should have been created
		CHECK(sensor.GetMotionProperties().GetIslandIndexInternal() != Body.cInactiveIndex);
		CHECK(dynamic.GetMotionProperties().GetIslandIndexInternal() != Body.cInactiveIndex);
		CHECK(sensor.GetMotionProperties().GetIslandIndexInternal() != dynamic.GetMotionProperties().GetIslandIndexInternal());

		// After a second the body should have gone to sleep and the contacts with the floor should have been removed, but not with the sensor
		c.Simulate(1.0f);
		CHECK(!dynamic.IsActive());
		CHECK(listener.Contains(LoggingContactListener.EType.Remove, floor.GetID(), dynamic.GetID()));
		CHECK(!listener.Contains(LoggingContactListener.EType.Remove, sensor.GetID(), dynamic.GetID()));
	}

	[Fact]
	public void TestSensorVsSensor()
	{
		for (int test = 0; test < 2; ++test)
		{
			bool sensor_detects_sensor = test == 1;

			PhysicsTestContext c = new PhysicsTestContext();

			// Register listener
			LoggingContactListener listener = new LoggingContactListener();
			c.GetSystem().SetContactListener(listener);

			// Depending on the iteration we either place the sensor in the moving layer which means it will collide with other sensors
			// or we put it in the sensor layer which means it won't collide with other sensors
			ObjectLayer layer = sensor_detects_sensor ? Layers.MOVING : Layers.SENSOR;

			// Sensor 1
			BodyCreationSettings sensor_settings = new BodyCreationSettings(new BoxShape(Vec3.sReplicate(1)), RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, layer);
			sensor_settings.mIsSensor = true;
			BodyID sensor_id1 = c.GetBodyInterface().CreateAndAddBody(sensor_settings, EActivation.DontActivate);

			// Sensor 2 moving downwards
			sensor_settings.mMotionType = EMotionType.Kinematic;
			sensor_settings.mPosition = new RVec3(0, 3, 0);
			sensor_settings.mIsSensor = true;
			sensor_settings.mLinearVelocity = new Vec3(0, -2, 0);
			BodyID sensor_id2 = c.GetBodyInterface().CreateAndAddBody(sensor_settings, EActivation.Activate);

			// After a single step the sensors should not touch yet
			c.SimulateSingleStep();
			CHECK(listener.GetEntryCount() == 0);

			// After half a second and one step the sensors should be touching
			c.Simulate(0.5f + c.GetDeltaTime());
			if (sensor_detects_sensor)
				CHECK(listener.Contains(LoggingContactListener.EType.Add, sensor_id1, sensor_id2));
			else
				CHECK(listener.GetEntryCount() == 0);
			listener.Clear();

			// The next step we require that the contact persists
			c.SimulateSingleStep();
			if (sensor_detects_sensor)
			{
				CHECK(listener.Contains(LoggingContactListener.EType.Persist, sensor_id1, sensor_id2));
				CHECK(!listener.Contains(LoggingContactListener.EType.Remove, sensor_id1, sensor_id2));
			}
			else
				CHECK(listener.GetEntryCount() == 0);
			listener.Clear();

			// After 2 more seconds we should have left the sensor at the bottom side
			c.Simulate(2.0f);
			if (sensor_detects_sensor)
				CHECK(listener.Contains(LoggingContactListener.EType.Remove, sensor_id1, sensor_id2));
			else
				CHECK(listener.GetEntryCount() == 0);
			CHECK_APPROX_EQUAL(c.GetBodyInterface().GetPosition(sensor_id2), sensor_settings.mPosition + sensor_settings.mLinearVelocity * (2.5f + 3.0f * c.GetDeltaTime()), 1.0e-4f);
		}
	}

	// Hoisted from the local class SensorOverridingListener in TestContactListenerMakesSensor
	private class TestContactListenerMakesSensor_SensorOverridingListener : LoggingContactListener
	{
		public override void OnContactAdded(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
		{
			base.OnContactAdded(inBody1, inBody2, inManifold, ioSettings);

			JPH.Assert(ioSettings.mIsSensor == false);
			if (inBody1.GetID() == mBodyThatSeesSensorID || inBody2.GetID() == mBodyThatSeesSensorID)
				ioSettings.mIsSensor = true;
		}

		public override void OnContactPersisted(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
		{
			base.OnContactPersisted(inBody1, inBody2, inManifold, ioSettings);

			JPH.Assert(ioSettings.mIsSensor == false);
			if (inBody1.GetID() == mBodyThatSeesSensorID || inBody2.GetID() == mBodyThatSeesSensorID)
				ioSettings.mIsSensor = true;
		}

		public BodyID mBodyThatSeesSensorID;
	}

	[Fact]
	public void TestContactListenerMakesSensor()
	{
		PhysicsTestContext c = new PhysicsTestContext();
		c.ZeroGravity();

		// Register listener
		TestContactListenerMakesSensor_SensorOverridingListener listener = new TestContactListenerMakesSensor_SensorOverridingListener();
		c.GetSystem().SetContactListener(listener);

		// Body that will appear as a sensor to one object and as static to another
		BodyID static_id = c.GetBodyInterface().CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(5, 1, 5)), RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Dynamic body moving down that will do a normal collision
		Body dynamic1 = c.CreateBox(new RVec3(-2, 2, 0), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, Vec3.sReplicate(0.5f));
		dynamic1.SetAllowSleeping(false);
		dynamic1.SetLinearVelocity(new Vec3(0, -1, 0));

		// Dynamic body moving down that will only see the static object as a sensor
		Body dynamic2 = c.CreateBox(new RVec3(2, 2, 0), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, Vec3.sReplicate(0.5f));
		dynamic2.SetAllowSleeping(false);
		dynamic2.SetLinearVelocity(new Vec3(0, -1, 0));
		listener.mBodyThatSeesSensorID = dynamic2.GetID();

		// After a single step the dynamic object should not have touched the sensor yet
		c.SimulateSingleStep();
		CHECK(listener.GetEntryCount() == 0);

		// After half a second both bodies should be touching the sensor
		c.Simulate(0.5f);
		CHECK(listener.Contains(LoggingContactListener.EType.Add, dynamic1.GetID(), static_id));
		CHECK(listener.Contains(LoggingContactListener.EType.Add, dynamic2.GetID(), static_id));
		listener.Clear();

		// The next step we require that the contact persists
		c.SimulateSingleStep();
		CHECK(listener.Contains(LoggingContactListener.EType.Persist, dynamic1.GetID(), static_id));
		CHECK(!listener.Contains(LoggingContactListener.EType.Remove, dynamic1.GetID(), static_id));
		CHECK(listener.Contains(LoggingContactListener.EType.Persist, dynamic2.GetID(), static_id));
		CHECK(!listener.Contains(LoggingContactListener.EType.Remove, dynamic2.GetID(), static_id));
		listener.Clear();

		// After 3 more seconds one body should be resting on the static body, the other should have fallen through
		c.Simulate(3.0f + c.GetDeltaTime());
		CHECK(listener.Contains(LoggingContactListener.EType.Persist, dynamic1.GetID(), static_id));
		CHECK(!listener.Contains(LoggingContactListener.EType.Remove, dynamic1.GetID(), static_id));
		CHECK(listener.Contains(LoggingContactListener.EType.Remove, dynamic2.GetID(), static_id));
		CHECK_APPROX_EQUAL(dynamic1.GetPosition(), new RVec3(-2, 1.5f, 0), 5.0e-3f);
		CHECK_APPROX_EQUAL(dynamic2.GetPosition(), new RVec3(2, -1.5f - 3.0f * c.GetDeltaTime(), 0), 1.0e-4f);
	}

	// Hoisted from the local class SensorOverridingListener in TestContactListenerMakesSensorCCD
	private class TestContactListenerMakesSensorCCD_SensorOverridingListener : LoggingContactListener
	{
		public override void OnContactAdded(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
		{
			base.OnContactAdded(inBody1, inBody2, inManifold, ioSettings);

			JPH.Assert(ioSettings.mIsSensor == false);
			if (inBody1.GetID() == mBodyThatBecomesSensor || inBody2.GetID() == mBodyThatBecomesSensor)
				ioSettings.mIsSensor = true;
		}

		public override void OnContactPersisted(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
		{
			base.OnContactPersisted(inBody1, inBody2, inManifold, ioSettings);

			JPH.Assert(ioSettings.mIsSensor == false);
			if (inBody1.GetID() == mBodyThatBecomesSensor || inBody2.GetID() == mBodyThatBecomesSensor)
				ioSettings.mIsSensor = true;
		}

		public BodyID mBodyThatBecomesSensor;
	}

	[Fact]
	public void TestContactListenerMakesSensorCCD()
	{
		PhysicsTestContext c = new PhysicsTestContext();
		c.ZeroGravity();

		float cPenetrationSlop = c.GetSystem().GetPhysicsSettings().mPenetrationSlop;

		// Register listener
		TestContactListenerMakesSensorCCD_SensorOverridingListener listener = new TestContactListenerMakesSensorCCD_SensorOverridingListener();
		c.GetSystem().SetContactListener(listener);

		// Body that blocks the path
		BodyID static_id = c.GetBodyInterface().CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(0.1f, 10, 10)), RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Dynamic body moving to the static object that will do a normal CCD collision
		RVec3 dynamic1_pos = new RVec3(-0.5f, 2, 0);
		Vec3 initial_velocity = new Vec3(500, 0, 0);
		Body dynamic1 = c.CreateBox(dynamic1_pos, Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.LinearCast, Layers.MOVING, Vec3.sReplicate(0.1f));
		dynamic1.SetAllowSleeping(false);
		dynamic1.SetLinearVelocity(initial_velocity);
		dynamic1.SetRestitution(1.0f);

		// Dynamic body moving through the static object that will become a sensor an thus pass through
		RVec3 dynamic2_pos = new RVec3(-0.5f, -2, 0);
		Body dynamic2 = c.CreateBox(dynamic2_pos, Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.LinearCast, Layers.MOVING, Vec3.sReplicate(0.1f));
		dynamic2.SetAllowSleeping(false);
		dynamic2.SetLinearVelocity(initial_velocity);
		dynamic2.SetRestitution(1.0f);
		listener.mBodyThatBecomesSensor = dynamic2.GetID();

		// After a single step the we should have contact added callbacks for both bodies
		c.SimulateSingleStep();
		CHECK(listener.Contains(LoggingContactListener.EType.Add, dynamic1.GetID(), static_id));
		CHECK(listener.Contains(LoggingContactListener.EType.Add, dynamic2.GetID(), static_id));
		listener.Clear();
		CHECK_APPROX_EQUAL(dynamic1.GetPosition(), dynamic1_pos + new RVec3(0.3f + cPenetrationSlop, 0, 0), 1.0e-4f); // Dynamic 1 should have moved to the surface of the static body
		CHECK_APPROX_EQUAL(dynamic2.GetPosition(), dynamic2_pos + initial_velocity * c.GetDeltaTime(), 1.0e-4f); // Dynamic 2 should have passed through the static body because it became a sensor

		// The next step the sensor should have its contact removed and the CCD body should have its contact persisted because it starts penetrating
		c.SimulateSingleStep();
		CHECK(listener.Contains(LoggingContactListener.EType.Persist, dynamic1.GetID(), static_id));
		CHECK(listener.Contains(LoggingContactListener.EType.Remove, dynamic2.GetID(), static_id));
		listener.Clear();

		// The next step all contacts have been removed
		c.SimulateSingleStep();
		CHECK(listener.Contains(LoggingContactListener.EType.Remove, dynamic1.GetID(), static_id));
		listener.Clear();
	}

	// Hoisted from the local enum class EUserData in TestSensorVsSubShapes
	private enum TestSensorVsSubShapes_EUserData
	{
		Bottom,
		Middle,
		Top,
	};

	// Hoisted from the local struct Expected in TestSensorVsSubShapes
	private struct TestSensorVsSubShapes_Expected
	{

		public LoggingContactListener.EType		mType;
		public TestSensorVsSubShapes_EUserData	mUserData;
	};

	[Fact]
	public void TestSensorVsSubShapes()
	{
		PhysicsTestContext c = new PhysicsTestContext();
		BodyInterface bi = c.GetBodyInterface();

		// Register listener
		LoggingContactListener listener = new LoggingContactListener();
		c.GetSystem().SetContactListener(listener);

		// Create sensor
		BodyCreationSettings sensor_settings = new BodyCreationSettings(new BoxShape(Vec3.sReplicate(5.0f)), new RVec3(0, 10, 0), Quat.sIdentity(), EMotionType.Static, Layers.SENSOR);
		sensor_settings.mIsSensor = true;
		BodyID sensor_id = bi.CreateAndAddBody(sensor_settings, EActivation.DontActivate);

		// We will be testing if we receive callbacks from the individual sub shapes

		// Create compound with 3 sub shapes
		StaticCompoundShapeSettings shape_settings = new StaticCompoundShapeSettings();
		BoxShapeSettings shape1 = new BoxShapeSettings(Vec3.sReplicate(0.4f));
		shape1.mUserData = (uint64)TestSensorVsSubShapes_EUserData.Bottom;
		BoxShapeSettings shape2 = new BoxShapeSettings(Vec3.sReplicate(0.4f));
		shape2.mUserData = (uint64)TestSensorVsSubShapes_EUserData.Middle;
		BoxShapeSettings shape3 = new BoxShapeSettings(Vec3.sReplicate(0.4f));
		shape3.mUserData = (uint64)TestSensorVsSubShapes_EUserData.Top;
		shape_settings.AddShape(new Vec3(0, -1.0f, 0), Quat.sIdentity(), shape1);
		shape_settings.AddShape(new Vec3(0, 0.0f, 0), Quat.sIdentity(), shape2);
		shape_settings.AddShape(new Vec3(0, 1.0f, 0), Quat.sIdentity(), shape3);
		BodyCreationSettings compound_body_settings = new BodyCreationSettings(shape_settings, new RVec3(0, 20, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
		compound_body_settings.mUseManifoldReduction = false; // Turn off manifold reduction for this body so that we can get proper callbacks for individual sub shapes
		BodyID compound_body = bi.CreateAndAddBody(compound_body_settings, EActivation.Activate);

		// Simulate until the body passes the origin
		while (bi.GetPosition(compound_body).GetY() > 0.0f)
			c.SimulateSingleStep();

		// The expected events
		TestSensorVsSubShapes_Expected[] expected = new TestSensorVsSubShapes_Expected[]
		{
			new TestSensorVsSubShapes_Expected { mType = LoggingContactListener.EType.Add, mUserData = TestSensorVsSubShapes_EUserData.Bottom },
			new TestSensorVsSubShapes_Expected { mType = LoggingContactListener.EType.Add, mUserData = TestSensorVsSubShapes_EUserData.Middle },
			new TestSensorVsSubShapes_Expected { mType = LoggingContactListener.EType.Add, mUserData = TestSensorVsSubShapes_EUserData.Top },
			new TestSensorVsSubShapes_Expected { mType = LoggingContactListener.EType.Remove, mUserData = TestSensorVsSubShapes_EUserData.Bottom },
			new TestSensorVsSubShapes_Expected { mType = LoggingContactListener.EType.Remove, mUserData = TestSensorVsSubShapes_EUserData.Middle },
			new TestSensorVsSubShapes_Expected { mType = LoggingContactListener.EType.Remove, mUserData = TestSensorVsSubShapes_EUserData.Top }
		};
		// Source pointers next and end become indices into expected
		int next = 0;
		int end = expected.Length;

		// Loop over events that we received
		for (size_t e = 0; e < listener.GetEntryCount(); ++e)
		{
			LoggingContactListener.LogEntry entry = listener.GetEntry(e);

			// Only interested in adds/removes
			if (entry.mType != LoggingContactListener.EType.Add && entry.mType != LoggingContactListener.EType.Remove)
				continue;

			// Check if we have more expected events
			if (next >= end)
			{
				CHECK(false);
				break;
			}

			// Check if it is of expected type
			CHECK(entry.mType == expected[next].mType);
			CHECK(entry.mBody1 == sensor_id);
			CHECK(entry.mManifold.mSubShapeID1 == new SubShapeID());
			CHECK(entry.mBody2 == compound_body);
			TestSensorVsSubShapes_EUserData user_data = (TestSensorVsSubShapes_EUserData)bi.GetShape(compound_body).GetSubShapeUserData(entry.mManifold.mSubShapeID2);
			CHECK(user_data == expected[next].mUserData);

			// Next expected event
			++next;
		}

		// Check all expected events received
		CHECK(next == end);
	}

	[Fact]
	public void TestSensorVsStatic()
	{
		PhysicsTestContext c = new PhysicsTestContext();

		// Register listener
		LoggingContactListener listener = new LoggingContactListener();
		c.GetSystem().SetContactListener(listener);

		// Static body 1
		Body static1 = c.CreateSphere(RVec3.sZero(), 1.0f, EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, EActivation.DontActivate);

		// Sensor
		BodyCreationSettings sensor_settings = new BodyCreationSettings(new BoxShape(Vec3.sReplicate(1)), RVec3.sZero(), Quat.sIdentity(), EMotionType.Kinematic, Layers.MOVING); // Put in layer that collides with static
		sensor_settings.mIsSensor = true;
		Body sensor = c.GetBodyInterface().CreateBody(sensor_settings);
		BodyID sensor_id = sensor.GetID();
		c.GetBodyInterface().AddBody(sensor_id, EActivation.Activate);

		// Static body 2 (created after sensor to force higher body ID)
		Body static2 = c.CreateSphere(RVec3.sZero(), 1.0f, EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, EActivation.DontActivate);

		// After a step we should not detect the static bodies
		c.SimulateSingleStep();
		CHECK(listener.GetEntryCount() == 0);
		listener.Clear();

		// Start detecting static
		sensor.SetCollideKinematicVsNonDynamic(true);

		// After a single step we should detect both static bodies
		c.SimulateSingleStep();
		CHECK(listener.GetEntryCount() == 4); // Should also contain validates
		CHECK(listener.Contains(LoggingContactListener.EType.Add, static1.GetID(), sensor_id));
		CHECK(listener.Contains(LoggingContactListener.EType.Add, static2.GetID(), sensor_id));
		listener.Clear();

		// Stop detecting static
		sensor.SetCollideKinematicVsNonDynamic(false);

		// After a single step we should stop detecting both static bodies
		c.SimulateSingleStep();
		CHECK(listener.GetEntryCount() == 2);
		CHECK(listener.Contains(LoggingContactListener.EType.Remove, static1.GetID(), sensor_id));
		CHECK(listener.Contains(LoggingContactListener.EType.Remove, static2.GetID(), sensor_id));
		listener.Clear();
	}

	private static void sCollideBodyVsBodyAll(Body inBody1, Body inBody2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, ref CollideShapeSettings ioCollideShapeSettings, ref CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
		// Override the back face mode so we get hits with all triangles
		ioCollideShapeSettings.mBackFaceMode = EBackFaceMode.CollideWithBackFaces;
		PhysicsSystem.sDefaultSimCollideBodyVsBody(inBody1, inBody2, inCenterOfMassTransform1, inCenterOfMassTransform2, ioCollideShapeSettings, ioCollector, inShapeFilter);
	}

	private static void sCollideBodyVsBodyPerBody(Body inBody1, Body inBody2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, ref CollideShapeSettings ioCollideShapeSettings, ref CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
		// Max 1 hit per body pair
		AnyHitCollisionCollector<CollideShapeCollector> collector = new AnyHitCollisionCollector<CollideShapeCollector>();
		SubShapeIDCreator part1 = new SubShapeIDCreator();
		SubShapeIDCreator part2 = new SubShapeIDCreator();
		CollisionDispatch.sCollideShapeVsShape(inBody1.GetShape(), inBody2.GetShape(), Vec3.sOne(), Vec3.sOne(), inCenterOfMassTransform1, inCenterOfMassTransform2, part1, part2, ioCollideShapeSettings, collector);
		if (collector.HadHit())
			ioCollector.AddHit(collector.mHit);
	}

	private static void sCollideBodyVsBodyPerLeaf(Body inBody1, Body inBody2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, ref CollideShapeSettings ioCollideShapeSettings, ref CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
		// Max 1 hit per leaf shape pair
		SubShapeIDCreator part1 = new SubShapeIDCreator();
		SubShapeIDCreator part2 = new SubShapeIDCreator();
		CollideShapeVsShapePerLeaf<AnyHitCollisionCollector<CollideShapeCollector>>(inBody1.GetShape(), inBody2.GetShape(), Vec3.sOne(), Vec3.sOne(), inCenterOfMassTransform1, inCenterOfMassTransform2, part1, part2, ioCollideShapeSettings, ioCollector, inShapeFilter);
	}

	[Fact]
	public void TestSimCollideBodyVsBody()
	{
		// Create pyramid with flat top
		MeshShapeSettings pyramid = new MeshShapeSettings();
		// PORT-TODO(type): brace initialiser of mTriangleVertices (Array<Float3>); the type map has no entry for Array
		pyramid.mTriangleVertices = new Array<Float3> { new Float3(1, 0, 1), new Float3(1, 0, -1), new Float3(-1, 0, -1), new Float3(-1, 0, 1), new Float3(0.1f, 1, 0.1f), new Float3(0.1f, 1, -0.1f), new Float3(-0.1f, 1, -0.1f), new Float3(-0.1f, 1, 0.1f) };
		// PORT-TODO(type): brace initialiser of mIndexedTriangles (Array<IndexedTriangle>); the type map has no entry for Array
		pyramid.mIndexedTriangles = new Array<IndexedTriangle> { new IndexedTriangle(0, 1, 4), new IndexedTriangle(4, 1, 5), new IndexedTriangle(1, 2, 5), new IndexedTriangle(2, 6, 5), new IndexedTriangle(2, 3, 6), new IndexedTriangle(3, 7, 6), new IndexedTriangle(3, 0, 7), new IndexedTriangle(0, 4, 7), new IndexedTriangle(4, 5, 6), new IndexedTriangle(4, 6, 7) };

		// Create floor of many pyramids
		StaticCompoundShapeSettings compound = new StaticCompoundShapeSettings();
		for (int x = -10; x <= 10; ++x)
			for (int z = -10; z <= 10; ++z)
				compound.AddShape(new Vec3(x * 2.0f, 0, z * 2.0f), Quat.sIdentity(), pyramid);

		for (int type = 0; type < 3; ++type)
		{
			PhysicsTestContext c = new PhysicsTestContext();

			// Register listener
			LoggingContactListener listener = new LoggingContactListener();
			c.GetSystem().SetContactListener(listener);

			// Create floor
			BodyID floor_id = c.GetBodyInterface().CreateAndAddBody(new BodyCreationSettings(compound, RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

			// A kinematic sensor that also detects static bodies
			// Note that the size has been picked so that it is slightly smaller than 11 x 11 pyramids and incorporates all triangles in those pyramids
			BodyCreationSettings sensor_settings = new BodyCreationSettings(new BoxShape(Vec3.sReplicate(10.99f)), new RVec3(0, 5, 0), Quat.sIdentity(), EMotionType.Kinematic, Layers.MOVING); // Put in a layer that collides with static
			sensor_settings.mIsSensor = true;
			sensor_settings.mCollideKinematicVsNonDynamic = true;
			sensor_settings.mUseManifoldReduction = false;
			BodyID sensor_id = c.GetBodyInterface().CreateAndAddBody(sensor_settings, EActivation.Activate);

			// Select the body vs body collision function
			switch (type)
			{
			case 0:
				c.GetSystem().SetSimCollideBodyVsBody(sCollideBodyVsBodyAll);
				break;

			case 1:
				c.GetSystem().SetSimCollideBodyVsBody(sCollideBodyVsBodyPerLeaf);
				break;

			case 2:
				c.GetSystem().SetSimCollideBodyVsBody(sCollideBodyVsBodyPerBody);
				break;
			}

			// Trigger collision callbacks
			c.SimulateSingleStep();

			// Count the number of hits that were detected
			size_t count = 0;
			for (size_t i = 0; i < listener.GetEntryCount(); ++i)
			{
				LoggingContactListener.LogEntry entry = listener.GetEntry(i);
				if (entry.mType == LoggingContactListener.EType.Add && entry.mBody1 == floor_id && entry.mBody2 == sensor_id)
					++count;
			}

			// Check that we received the number of hits that we expected
			switch (type)
			{
			case 0:
				// All hits
				CHECK(count == 11 * 11 * pyramid.mIndexedTriangles.size());
				break;

			case 1:
				// Only 1 per sub shape
				CHECK(count == 11 * 11);
				break;

			case 2:
				// Only 1 per body pair
				CHECK(count == 1);
				break;
			}
		}
	}
}
