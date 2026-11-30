// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class ContactListenerTests
{
	// Gravity vector
	private static readonly Vec3 Gravity = new(0.0f, -9.81f, 0.0f);

	// using LogEntry = LoggingContactListener::LogEntry;
	// using EType = LoggingContactListener::EType;

	// Let a sphere bounce on the floor with restitution = 1
	[Fact]
	public void TestContactListenerElastic()
	{
		PhysicsTestContext c = new();

		const float SimulationTime = 1.0f;
		RVec3 distanceTraveled = c.PredictPosition(RVec3.Zero(), Vec3.Zero(), Gravity, SimulationTime);
		const float FloorHitEpsilon = 1.0e-4f; // Apply epsilon so that we're sure that the collision algorithm will find a collision
		RVec3 floorHitPos = new(0.0f, 1.0f - FloorHitEpsilon, 0.0f); // Sphere with radius 1 will hit floor when 1 above the floor
		RVec3 initialPos = floorHitPos - distanceTraveled;
		float penetrationSlop = c.GetSystem().GetPhysicsSettings().PenetrationSlop;

		// Register listener
		LoggingContactListener listener = new();
		c.GetSystem().SetContactListener(listener);

		// Create sphere
		Body floor = c.CreateFloor();
		Body body = c.CreateSphere(initialPos, 1.0f, MotionType.Dynamic, MotionQuality.Discrete, Layers.MOVING);
		body.SetRestitution(1.0f);
		CHECK(floor.GetID() < body.GetID());

		// Simulate until at floor
		c.Simulate(SimulationTime);

		// Assert collision not yet processed
		CHECK(listener.GetEntryCount() == 0);

		// Simulate one more step to process the collision
		c.Simulate(c.GetDeltaTime());

		// We expect a validate and a contact point added message
		CHECK(listener.GetEntryCount() == 2);
		if (listener.GetEntryCount() == 2)
		{
			// Check validate callback
			ref readonly LoggingContactListener.LogEntry validate = ref listener.GetEntry(0);
			CHECK(validate.Type == LoggingContactListener.EType.Validate);
			CHECK(validate.Body1 == body.GetID()); // Dynamic body should always be the 1st
			CHECK(validate.Body2 == floor.GetID());

			// Check add contact callback
			ref readonly LoggingContactListener.LogEntry addContact = ref listener.GetEntry(1);
			CHECK(addContact.Type == LoggingContactListener.EType.Add);
			CHECK(addContact.Body1 == floor.GetID()); // Lowest ID should be first
			CHECK(addContact.Manifold.SubShapeID1.GetValue() == new SubShapeID().GetValue()); // Floor doesn't have any sub shapes
			CHECK(addContact.Body2 == body.GetID()); // Highest ID should be second
			CHECK(addContact.Manifold.SubShapeID2.GetValue() == new SubShapeID().GetValue()); // Sphere doesn't have any sub shapes
			CHECK_APPROX_EQUAL(addContact.Manifold.WorldSpaceNormal, Vec3.AxisY()); // Normal should move body 2 out of collision
			CHECK(addContact.Manifold.RelativeContactPointsOn1.size() == 1);
			CHECK(addContact.Manifold.RelativeContactPointsOn2.size() == 1);
			CHECK(addContact.Manifold.GetWorldSpaceContactPointOn1(0).IsClose(RVec3.Zero(), Square(penetrationSlop)));
			CHECK(addContact.Manifold.GetWorldSpaceContactPointOn2(0).IsClose(RVec3.Zero(), Square(penetrationSlop)));
		}
		listener.Clear();

		// Simulate same time, with a fully elastic body we should reach the initial position again
		c.Simulate(SimulationTime);

		// We should only have a remove contact point
		CHECK(listener.GetEntryCount() == 1);
		if (listener.GetEntryCount() == 1)
		{
			// Check remove contact callback
			ref readonly LoggingContactListener.LogEntry remove = ref listener.GetEntry(0);
			CHECK(remove.Type == LoggingContactListener.EType.Remove);
			CHECK(remove.Body1 == floor.GetID()); // Lowest ID should be first
			CHECK(remove.Body2 == body.GetID()); // Highest ID should be second
		}
	}

	// Let a sphere fall on the floor with restitution = 0, then give it horizontal velocity, then take it away from the floor
	[Fact]
	public void TestContactListenerInelastic()
	{
		PhysicsTestContext c = new();

		const float SimulationTime = 1.0f;
		RVec3 distanceTraveled = c.PredictPosition(RVec3.Zero(), Vec3.Zero(), Gravity, SimulationTime);
		const float FloorHitEpsilon = 1.0e-4f; // Apply epsilon so that we're sure that the collision algorithm will find a collision
		RVec3 floorHitPos = new(0.0f, 1.0f - FloorHitEpsilon, 0.0f); // Sphere with radius 1 will hit floor when 1 above the floor
		RVec3 initialPos = floorHitPos - distanceTraveled;
		float penetrationSlop = c.GetSystem().GetPhysicsSettings().PenetrationSlop;

		// Register listener
		LoggingContactListener listener = new();
		c.GetSystem().SetContactListener(listener);

		// Create sphere
		Body floor = c.CreateFloor();
		Body body = c.CreateSphere(initialPos, 1.0f, MotionType.Dynamic, MotionQuality.Discrete, Layers.MOVING);
		body.SetRestitution(0.0f);
		body.SetAllowSleeping(false);
		CHECK(floor.GetID() < body.GetID());

		// Simulate until at floor
		c.Simulate(SimulationTime);

		// Assert collision not yet processed
		CHECK(listener.GetEntryCount() == 0);

		// Simulate one more step to process the collision
		c.Simulate(c.GetDeltaTime());
		CHECK_APPROX_EQUAL(body.GetPosition(), floorHitPos, penetrationSlop);

		// We expect a validate and a contact point added message
		CHECK(listener.GetEntryCount() == 2);
		if (listener.GetEntryCount() == 2)
		{
			// Check validate callback
			ref readonly LoggingContactListener.LogEntry validate = ref listener.GetEntry(0);
			CHECK(validate.Type == LoggingContactListener.EType.Validate);
			CHECK(validate.Body1 == body.GetID()); // Dynamic body should always be the 1st
			CHECK(validate.Body2 == floor.GetID());

			// Check add contact callback
			ref readonly LoggingContactListener.LogEntry addContact = ref listener.GetEntry(1);
			CHECK(addContact.Type == LoggingContactListener.EType.Add);
			CHECK(addContact.Body1 == floor.GetID()); // Lowest ID first
			CHECK(addContact.Manifold.SubShapeID1.GetValue() == new SubShapeID().GetValue()); // Floor doesn't have any sub shapes
			CHECK(addContact.Body2 == body.GetID()); // Highest ID second
			CHECK(addContact.Manifold.SubShapeID2.GetValue() == new SubShapeID().GetValue()); // Sphere doesn't have any sub shapes
			CHECK_APPROX_EQUAL(addContact.Manifold.WorldSpaceNormal, Vec3.AxisY()); // Normal should move body 2 out of collision
			CHECK(addContact.Manifold.RelativeContactPointsOn1.size() == 1);
			CHECK(addContact.Manifold.RelativeContactPointsOn2.size() == 1);
			CHECK(addContact.Manifold.GetWorldSpaceContactPointOn1(0).IsClose(RVec3.Zero(), Square(penetrationSlop)));
			CHECK(addContact.Manifold.GetWorldSpaceContactPointOn2(0).IsClose(RVec3.Zero(), Square(penetrationSlop)));
		}
		listener.Clear();

		// Simulate 10 steps
		c.Simulate(10 * c.GetDeltaTime());
		CHECK_APPROX_EQUAL(body.GetPosition(), floorHitPos, penetrationSlop);

		// We're not moving, we should have persisted contacts only
		CHECK(listener.GetEntryCount() == 10);
		for (nuint i = 0; i < listener.GetEntryCount(); ++i)
		{
			// Check persist callback
			ref readonly LoggingContactListener.LogEntry persistContact = ref listener.GetEntry(i);
			CHECK(persistContact.Type == LoggingContactListener.EType.Persist);
			CHECK(persistContact.Body1 == floor.GetID()); // Lowest ID first
			CHECK(persistContact.Manifold.SubShapeID1.GetValue() == new SubShapeID().GetValue()); // Floor doesn't have any sub shapes
			CHECK(persistContact.Body2 == body.GetID()); // Highest ID second
			CHECK(persistContact.Manifold.SubShapeID2.GetValue() == new SubShapeID().GetValue()); // Sphere doesn't have any sub shapes
			CHECK_APPROX_EQUAL(persistContact.Manifold.WorldSpaceNormal, Vec3.AxisY()); // Normal should move body 2 out of collision
			CHECK(persistContact.Manifold.RelativeContactPointsOn1.size() == 1);
			CHECK(persistContact.Manifold.RelativeContactPointsOn2.size() == 1);
			CHECK(persistContact.Manifold.GetWorldSpaceContactPointOn1(0).IsClose(RVec3.Zero(), Square(penetrationSlop)));
			CHECK(persistContact.Manifold.GetWorldSpaceContactPointOn2(0).IsClose(RVec3.Zero(), Square(penetrationSlop)));
		}
		listener.Clear();

		// Make the body able to go to sleep
		body.SetAllowSleeping(true);

		// Let the body go to sleep
		c.Simulate(1.0f);
		CHECK_APPROX_EQUAL(body.GetPosition(), floorHitPos, penetrationSlop);

		// Check it went to sleep and that we received a contact removal callback
		CHECK(!body.IsActive());
		CHECK(listener.GetEntryCount() > 0);
		for (nuint i = 0; i < listener.GetEntryCount(); ++i)
		{
			// Check persist / removed callbacks
			ref readonly LoggingContactListener.LogEntry entry = ref listener.GetEntry(i);
			CHECK(entry.Body1 == floor.GetID());
			CHECK(entry.Body2 == body.GetID());
			CHECK(entry.Type == ((i == listener.GetEntryCount() - 1) ? LoggingContactListener.EType.Remove : LoggingContactListener.EType.Persist)); // The last entry should remove the contact as the body went to sleep
		}
		listener.Clear();

		// Wake the body up again
		c.GetBodyInterface().ActivateBody(body.GetID());
		CHECK(body.IsActive());

		// Simulate 1 time step to detect the collision with the floor again
		c.SimulateSingleStep();

		// Check that the contact got readded
		CHECK(listener.GetEntryCount() == 2);
		CHECK(listener.Contains(LoggingContactListener.EType.Validate, floor.GetID(), body.GetID()));
		CHECK(listener.Contains(LoggingContactListener.EType.Add, floor.GetID(), body.GetID()));
		listener.Clear();

		// Prevent body from going to sleep again
		body.SetAllowSleeping(false);

		// Make the sphere move horizontal
		body.SetLinearVelocity(Vec3.AxisX());

		// Simulate 10 steps
		c.Simulate(10 * c.GetDeltaTime());

		// We should have 10 persisted contacts events
		int validateCount = 0;
		int persisted = 0;
		for (nuint i = 0; i < listener.GetEntryCount(); ++i)
		{
			ref readonly LoggingContactListener.LogEntry entry = ref listener.GetEntry(i);
			switch (entry.Type)
			{
			case LoggingContactListener.EType.Validate:
				++validateCount;
				break;

			case LoggingContactListener.EType.Persist:
				// Check persist callback
				CHECK(entry.Body1 == floor.GetID()); // Lowest ID first
				CHECK(entry.Manifold.SubShapeID1.GetValue() == new SubShapeID().GetValue()); // Floor doesn't have any sub shapes
				CHECK(entry.Body2 == body.GetID()); // Highest ID second
				CHECK(entry.Manifold.SubShapeID2.GetValue() == new SubShapeID().GetValue()); // Sphere doesn't have any sub shapes
				CHECK_APPROX_EQUAL(entry.Manifold.WorldSpaceNormal, Vec3.AxisY()); // Normal should move body 2 out of collision
				CHECK(entry.Manifold.RelativeContactPointsOn1.size() == 1);
				CHECK(entry.Manifold.RelativeContactPointsOn2.size() == 1);
				CHECK(MathF.Abs(entry.Manifold.GetWorldSpaceContactPointOn1(0).GetY()) < penetrationSlop);
				CHECK(MathF.Abs(entry.Manifold.GetWorldSpaceContactPointOn2(0).GetY()) < penetrationSlop);
				++persisted;
				break;

			case LoggingContactListener.EType.Add:
			case LoggingContactListener.EType.Remove:
			default:
				CHECK(false); // Unexpected event
				break;
			}
		}
		CHECK(validateCount <= 10); // We may receive extra validate callbacks when the object is moving
		CHECK(persisted == 10);
		listener.Clear();

		// Move the sphere away from the floor
		c.GetBodyInterface().SetPosition(body.GetID(), initialPos, Activation.Activate);

		// Simulate 10 steps
		c.Simulate(10 * c.GetDeltaTime());

		// We should only have a remove contact point
		CHECK(listener.GetEntryCount() == 1);
		if (listener.GetEntryCount() == 1)
		{
			// Check remove contact callback
			ref readonly LoggingContactListener.LogEntry remove = ref listener.GetEntry(0);
			CHECK(remove.Type == LoggingContactListener.EType.Remove);
			CHECK(remove.Body1 == floor.GetID()); // Lowest ID first
			CHECK(remove.Body2 == body.GetID()); // Highest ID second
		}
	}

	private class TestWereBodiesInContact_ContactListenerImpl : ContactListener
	{
		public TestWereBodiesInContact_ContactListenerImpl(PhysicsSystem system)
		{
			System = system;
		}

		public override void OnContactAdded(Body body1, Body body2, in ContactManifold manifold, ref ContactSettings settings) => ++Added;

		public override void OnContactRemoved(in SubShapeIDPair subShapePair)
		{
			++Removed;
			WasInContact = System.WereBodiesInContact(subShapePair.GetBody1ID(), subShapePair.GetBody2ID());
			CHECK(WasInContact == System.WereBodiesInContact(subShapePair.GetBody2ID(), subShapePair.GetBody1ID())); // Returned value should be the same regardless of order
		}

		public int GetAddCount() => Added - Removed;

		public void Reset()
		{
			Added = 0;
			Removed = 0;
			WasInContact = false;
		}

		public PhysicsSystem System;

		public int Added = 0;

		public int Removed = 0;
		public bool WasInContact = false;
	}

	[Fact]
	public void TestWereBodiesInContact()
	{
		for (int sign = -1; sign <= 1; sign += 2)
		{
			PhysicsTestContext c = new();

			PhysicsSystem s = c.GetSystem();
			BodyInterface bi = c.GetBodyInterface();

			Body floor = c.CreateFloor();

			// Two spheres at a distance so that when one sphere leaves the floor the body can still be touching the floor with the other sphere
			StaticCompoundShapeSettings compoundShape = new();
			compoundShape.AddShape(new Vec3(-2, 0, 0), Quat.Identity(), new SphereShape(1));
			compoundShape.AddShape(new Vec3(2, 0, 0), Quat.Identity(), new SphereShape(1));
			Body body = bi.CreateBody(new BodyCreationSettings(compoundShape, new RVec3(0, 0.999f, 0), Quat.Identity(), MotionType.Dynamic, Layers.MOVING));
			bi.AddBody(body.GetID(), Activation.Activate);

			// Set listener
			TestWereBodiesInContact_ContactListenerImpl listener = new(s);
			s.SetContactListener(listener);

			// If the simulation hasn't run yet, we can't be in contact
			CHECK(!s.WereBodiesInContact(floor.GetID(), body.GetID()));

			// Step the simulation to allow detecting the contact
			c.SimulateSingleStep();

			// Should be in contact now
			CHECK(s.WereBodiesInContact(floor.GetID(), body.GetID()));
			CHECK(s.WereBodiesInContact(body.GetID(), floor.GetID()));
			CHECK(listener.GetAddCount() == 1);
			listener.Reset();

			// Impulse on one side
			bi.AddImpulse(body.GetID(), new Vec3(0, 10000, 0), new RVec3((Real)(-sign * 2), 0, 0));
			c.SimulateSingleStep(); // One step to detach from the ground (but starts penetrating so will not send a remove callback)
			CHECK(listener.GetAddCount() == 0);
			c.SimulateSingleStep(); // One step to get contact remove callback

			// Should still be in contact
			// Note that we may get a remove and an add callback because manifold reduction has combined the collision with both spheres into 1 contact manifold.
			// At that point it has to select one of the sub shapes for the contact and if that sub shape no longer collides we get a remove for this sub shape and then an add callback for the other sub shape.
			CHECK(s.WereBodiesInContact(floor.GetID(), body.GetID()));
			CHECK(s.WereBodiesInContact(body.GetID(), floor.GetID()));
			CHECK(listener.GetAddCount() == 0);
			CHECK((listener.Removed == 0 || listener.WasInContact));
			listener.Reset();

			// Impulse on the other side
			bi.AddImpulse(body.GetID(), new Vec3(0, 10000, 0), new RVec3((Real)(sign * 2), 0, 0));
			c.SimulateSingleStep(); // One step to detach from the ground (but starts penetrating so will not send a remove callback)
			CHECK(listener.GetAddCount() == 0);
			c.SimulateSingleStep(); // One step to get contact remove callback

			// Should no longer be in contact
			CHECK(!s.WereBodiesInContact(floor.GetID(), body.GetID()));
			CHECK(!s.WereBodiesInContact(body.GetID(), floor.GetID()));
			CHECK(listener.GetAddCount() == -1);
			CHECK((listener.Removed == 1 && !listener.WasInContact));
		}
	}

	private class TestSurfaceVelocity_ContactListenerImpl : ContactListener
	{
		public TestSurfaceVelocity_ContactListenerImpl(Body floor, Body box)
		{
			Floor = floor;
			Box = box;
		}

		public override void OnContactAdded(Body body1, Body body2, in ContactManifold manifold, ref ContactSettings settings)
		{
			// Ensure that the body order is as expected
			JPH.Assert(body1.GetID() == Floor.GetID() || body2.GetID() == Box.GetID());

			// Calculate the relative surface velocity
			settings.RelativeLinearSurfaceVelocity = -(body1.GetRotation() * LocalSpaceLinearVelocity);
			settings.RelativeAngularSurfaceVelocity = -(body1.GetRotation() * LocalSpaceAngularVelocity);
		}

		public override void OnContactPersisted(Body body1, Body body2, in ContactManifold manifold, ref ContactSettings settings) => OnContactAdded(body1, body2, manifold, ref settings);

		public Body Floor;
		public Body Box;
		public Vec3 LocalSpaceLinearVelocity;
		public Vec3 LocalSpaceAngularVelocity;
	}

	[Fact]
	public void TestSurfaceVelocity()
	{
		PhysicsTestContext c = new();

		Body floor = c.CreateBox(new RVec3(0, -1, 0), Quat.Rotation(Vec3.AxisY(), DegreesToRadians(10.0f)), MotionType.Static, MotionQuality.Discrete, Layers.NON_MOVING, new Vec3(100.0f, 1.0f, 100.0f));
		floor.SetFriction(1.0f);

		for (int iteration = 0; iteration < 2; ++iteration)
		{
			Body box = c.CreateBox(new RVec3(0, 0.999f, 0), Quat.Rotation(Vec3.AxisY(), DegreesToRadians(30.0f)), MotionType.Dynamic, MotionQuality.Discrete, Layers.MOVING, Vec3.One());
			box.SetFriction(1.0f);

			// Set listener
			TestSurfaceVelocity_ContactListenerImpl listener = new(floor, box);
			c.GetSystem().SetContactListener(listener);

			// Set linear velocity or angular velocity depending on the iteration
			listener.LocalSpaceLinearVelocity = iteration == 0 ? new Vec3(0, 0, -2.0f) : Vec3.Zero();
			listener.LocalSpaceAngularVelocity = iteration == 0 ? Vec3.Zero() : new Vec3(0, DegreesToRadians(30.0f), 0);

			// Simulate
			c.Simulate(5.0f);

			// Check that the box is moving with the correct linear/angular velocity
			CHECK_APPROX_EQUAL(box.GetLinearVelocity(), floor.GetRotation() * listener.LocalSpaceLinearVelocity, 0.005f);
			CHECK_APPROX_EQUAL(box.GetAngularVelocity(), floor.GetRotation() * listener.LocalSpaceAngularVelocity, 2.0e-4f);
		}
	}

	private static float GetInvMassScale(Body body)
	{
		ulong ud = body.GetUserData();
		int index = (int)(((ud & 1) != 0 ? (ud >> 1) : (ud >> 3)) & 0b11);
		float[] massOverrides = new float[] { 1.0f, 0.0f, 0.5f, 2.0f };
		return massOverrides[index];
	}

	private class TestMassOverride_ContactListenerImpl : ContactListener
	{
		public override void OnContactAdded(Body body1, Body body2, in ContactManifold manifold, ref ContactSettings settings)
		{
			// Override the mass of body 1
			float scale1 = GetInvMassScale(body1);
			settings.InvMassScale1 = scale1;
			settings.InvInertiaScale1 = scale1;

			// Override the mass of body 2
			float scale2 = GetInvMassScale(body2);
			settings.InvMassScale2 = scale2;
			settings.InvInertiaScale2 = scale2;
		}

		public override void OnContactPersisted(Body body1, Body body2, in ContactManifold manifold, ref ContactSettings settings) => OnContactAdded(body1, body2, manifold, ref settings);
	}

	[Fact]
	public void TestMassOverride()
	{
		for (MotionType m1 = MotionType.Static; m1 <= MotionType.Dynamic; m1 = (MotionType)((int)m1 + 1))
			for (MotionType m2 = MotionType.Static; m2 <= MotionType.Dynamic; m2 = (MotionType)((int)m2 + 1))
				if (m1 != MotionType.Static || m2 != MotionType.Static)
					for (int i = 0; i < 16; ++i)
					{
						PhysicsTestContext c = new();
						c.ZeroGravity();

						float initialVelocity1 = m1 != MotionType.Static ? 3.0f : 0.0f;
						float initialVelocity2 = m2 != MotionType.Static ? -4.0f : 0.0f;

						// Create two spheres on a collision course
						BodyCreationSettings bcs = new(new SphereShape(1.0f), RVec3.Zero(), Quat.Identity(), m1, m1 != MotionType.Static ? Layers.MOVING : Layers.NON_MOVING);
						bcs.OverrideMassProperties = OverrideMassProperties.CalculateInertia;
						bcs.MassPropertiesOverride.Mass = 1.0f;
						bcs.Restitution = 1.0f;
						bcs.LinearDamping = 0.0f;
						bcs.Position = new RVec3(-2, 0, 0);
						bcs.LinearVelocity = new Vec3(initialVelocity1, 0, 0);
						bcs.UserData = (ulong)(i << 1);
						Body body1 = c.GetBodyInterface().CreateBody(bcs);
						c.GetBodyInterface().AddBody(body1.GetID(), Activation.Activate);

						bcs.MotionType = m2;
						bcs.mObjectLayer = m2 != MotionType.Static ? Layers.MOVING : Layers.NON_MOVING;
						bcs.MassPropertiesOverride.Mass = 2.0f;
						bcs.Position = new RVec3(2, 0, 0);
						bcs.LinearVelocity = new Vec3(initialVelocity2, 0, 0);
						bcs.UserData++;
						Body body2 = c.GetBodyInterface().CreateBody(bcs);
						c.GetBodyInterface().AddBody(body2.GetID(), Activation.Activate);

						// Set listener
						TestMassOverride_ContactListenerImpl listener = new();
						c.GetSystem().SetContactListener(listener);

						// Simulate
						c.Simulate(1.0f);

						// Calculate resulting inverse mass
						float invM1 = body1.GetMotionType() == MotionType.Dynamic ? GetInvMassScale(body1) * body1.GetMotionProperties().GetInverseMass() : 0.0f;
						float invM2 = body2.GetMotionType() == MotionType.Dynamic ? GetInvMassScale(body2) * body2.GetMotionProperties().GetInverseMass() : 0.0f;

						float v1, v2;
						if (invM1 == 0.0f && invM2 == 0.0f)
						{
							// If both bodies became kinematic they will pass through each other
							v1 = initialVelocity1;
							v2 = initialVelocity2;
						}
						else
						{
							// Calculate resulting velocity using conservation of momentum and energy
							// See: https://en.wikipedia.org/wiki/Elastic_collision where m1 = 1 / inv_m1 and m2 = 1 / inv_m2
							v1 = (2.0f * invM1 * initialVelocity2 + (invM2 - invM1) * initialVelocity1) / (invM1 + invM2);
							v2 = (2.0f * invM2 * initialVelocity1 + (invM1 - invM2) * initialVelocity2) / (invM1 + invM2);
						}

						// Check that the spheres move according to their overridden masses
						CHECK_APPROX_EQUAL(body1.GetLinearVelocity(), new Vec3(v1, 0, 0));
						CHECK_APPROX_EQUAL(body2.GetLinearVelocity(), new Vec3(v2, 0, 0));
					}
	}

	private class TestInfiniteMassOverride_ContactListenerImpl : ContactListener
	{
		public TestInfiniteMassOverride_ContactListenerImpl(in BodyID bodyID)
		{
			_bodyID = bodyID;
		}

		public override void OnContactAdded(Body body1, Body body2, in ContactManifold manifold, ref ContactSettings settings)
		{
			if (_bodyID == body1.GetID())
			{
				settings.InvInertiaScale1 = 0.0f;
				settings.InvMassScale1 = 0.0f;
			}
			else if (_bodyID == body2.GetID())
			{
				settings.InvInertiaScale2 = 0.0f;
				settings.InvMassScale2 = 0.0f;
			}
		}

		public override void OnContactPersisted(Body body1, Body body2, in ContactManifold manifold, ref ContactSettings settings) => OnContactAdded(body1, body2, manifold, ref settings);

		private BodyID _bodyID = new();
	}

	[Fact]
	public void TestInfiniteMassOverride()
	{
		foreach (bool doSwap in new bool[] { false, true })
			foreach (MotionQuality quality in new MotionQuality[] { MotionQuality.Discrete, MotionQuality.LinearCast })
			{
				PhysicsTestContext c = new();
				c.ZeroGravity();

				// Create a box
				RVec3 initialBoxPos = new(0, 2, 0);
				BodyCreationSettings boxSettings = new(new BoxShape(Vec3.Replicate(2)), initialBoxPos, Quat.Identity(), MotionType.Dynamic, Layers.MOVING);
				boxSettings.OverrideMassProperties = OverrideMassProperties.CalculateInertia;
				boxSettings.MassPropertiesOverride.Mass = 1.0f;

				// Create a sphere
				BodyCreationSettings sphereSettings = new(new SphereShape(2), new RVec3(30, 2, 0), Quat.Identity(), MotionType.Dynamic, Layers.MOVING);
				sphereSettings.LinearVelocity = new Vec3(-100, 0, 0);
				sphereSettings.OverrideMassProperties = OverrideMassProperties.CalculateInertia;
				sphereSettings.MassPropertiesOverride.Mass = 10.0f;
				sphereSettings.Restitution = 0.1f;
				sphereSettings.LinearDamping = 0.0f;
				sphereSettings.MotionQuality = quality;

				BodyID boxId, sphereId;
				if (doSwap)
				{
					// Swap the bodies so that the contact listener will receive the bodies in the opposite order
					sphereId = c.GetBodyInterface().CreateAndAddBody(sphereSettings, Activation.Activate);
					boxId = c.GetBodyInterface().CreateAndAddBody(boxSettings, Activation.Activate);
				}
				else
				{
					boxId = c.GetBodyInterface().CreateAndAddBody(boxSettings, Activation.Activate);
					sphereId = c.GetBodyInterface().CreateAndAddBody(sphereSettings, Activation.Activate);
				}

				// Add listener that will make the box have infinite mass
				TestInfiniteMassOverride_ContactListenerImpl listener = new(boxId);
				c.GetSystem().SetContactListener(listener);

				// Simulate
				const float SimulationTime = 0.3f;
				c.Simulate(SimulationTime);

				// Check that the box didn't move
				BodyInterface bi = c.GetBodyInterface();
				CHECK(bi.GetPosition(boxId) == initialBoxPos);
				CHECK(bi.GetLinearVelocity(boxId) == Vec3.Zero());
				CHECK(bi.GetAngularVelocity(boxId) == Vec3.Zero());

				// Check that the sphere bounced off the box
				CHECK_APPROX_EQUAL(bi.GetLinearVelocity(sphereId), -sphereSettings.LinearVelocity * sphereSettings.Restitution);
			}
	}

	[Fact]
	public void TestCollideKinematicVsNonDynamic()
	{
		for (MotionType m1 = MotionType.Static; m1 <= MotionType.Dynamic; m1 = (MotionType)((int)m1 + 1))
			for (int allow1 = 0; allow1 < 2; ++allow1)
				for (int active1 = 0; active1 < 2; ++active1)
					for (MotionType m2 = MotionType.Static; m2 <= MotionType.Dynamic; m2 = (MotionType)((int)m2 + 1))
						for (int allow2 = 0; allow2 < 2; ++allow2)
							for (int active2 = 0; active2 < 2; ++active2)
								if ((m1 != MotionType.Static && active1 != 0) || (m2 != MotionType.Static && active2 != 0))
								{
									PhysicsTestContext c = new();
									c.ZeroGravity();

									Vec3 initialVelocity1 = new(m1 != MotionType.Static && active1 != 0 ? 1.0f : 0.0f, 0, 0);
									Vec3 initialVelocity2 = new(m2 != MotionType.Static && active2 != 0 ? -1.0f : 0.0f, 0, 0);

									// Create two spheres that are colliding initially
									BodyCreationSettings bcs = new(new SphereShape(1.0f), RVec3.Zero(), Quat.Identity(), m1, m1 != MotionType.Static ? Layers.MOVING : Layers.NON_MOVING);
									bcs.Position = new RVec3((Real)(-0.5), 0, 0);
									bcs.LinearVelocity = initialVelocity1;
									bcs.CollideKinematicVsNonDynamic = allow1 != 0;
									Body body1 = c.GetBodyInterface().CreateBody(bcs);
									c.GetBodyInterface().AddBody(body1.GetID(), active1 != 0 ? Activation.Activate : Activation.DontActivate);

									bcs.MotionType = m2;
									bcs.mObjectLayer = m2 != MotionType.Static ? Layers.MOVING : Layers.NON_MOVING;
									bcs.Position = new RVec3((Real)(0.5), 0, 0);
									bcs.LinearVelocity = initialVelocity2;
									bcs.CollideKinematicVsNonDynamic = allow2 != 0;
									Body body2 = c.GetBodyInterface().CreateBody(bcs);
									c.GetBodyInterface().AddBody(body2.GetID(), active2 != 0 ? Activation.Activate : Activation.DontActivate);

									// Set listener
									LoggingContactListener listener = new();
									c.GetSystem().SetContactListener(listener);

									// Step
									c.SimulateSingleStep();

									if ((allow1 != 0 || allow2 != 0) // In this case we always get a callback
										|| (m1 == MotionType.Dynamic || m2 == MotionType.Dynamic)) // Otherwise we only get a callback when one of the bodies is dynamic
									{
										// Check that we received a callback
										CHECK(listener.GetEntryCount() == 2);
										CHECK(listener.Contains(LoggingContactListener.EType.Validate, body1.GetID(), body2.GetID()));
										CHECK(listener.Contains(LoggingContactListener.EType.Add, body1.GetID(), body2.GetID()));
									}
									else
									{
										// No collision events should have been received
										CHECK(listener.GetEntryCount() == 0);
									}

									// Velocities should only change if the body is dynamic
									if (m1 == MotionType.Dynamic)
									{
										CHECK(body1.GetLinearVelocity() != initialVelocity1);
										CHECK(body1.IsActive());
									}
									else
										CHECK(body1.GetLinearVelocity() == initialVelocity1);

									if (m2 == MotionType.Dynamic)
									{
										CHECK(body2.GetLinearVelocity() != initialVelocity2);
										CHECK(body2.IsActive());
									}
									else
										CHECK(body2.GetLinearVelocity() == initialVelocity2);
								}
	}

	// Test that an update with zero delta time doesn't generate contact callbacks
	[Fact]
	public void TestZeroDeltaTime()
	{
		PhysicsTestContext c = new();

		// Register listener
		LoggingContactListener listener = new();
		c.GetSystem().SetContactListener(listener);

		// Create a sphere that intersects with the floor
		Body floor = c.CreateFloor();
		Body body1 = c.CreateSphere(RVec3.Zero(), 1.0f, MotionType.Dynamic, MotionQuality.Discrete, Layers.MOVING);

		// Step with zero delta time
		c.GetSystem().Update(0.0f, 1, c.GetTempAllocator(), c.GetJobSystem());

		// No callbacks should trigger when delta time is zero
		CHECK(listener.GetEntryCount() == 0);

		// Simulate for 1 step
		c.SimulateSingleStep();

		// We expect a validate and a contact point added message
		CHECK(listener.GetEntryCount() == 2);
		CHECK(listener.Contains(LoggingContactListener.EType.Validate, floor.GetID(), body1.GetID()));
		CHECK(listener.Contains(LoggingContactListener.EType.Add, floor.GetID(), body1.GetID()));
		listener.Clear();

		// Create a 2nd sphere that intersects with the floor
		Body body2 = c.CreateSphere(new RVec3(4, 0, 0), 1.0f, MotionType.Dynamic, MotionQuality.Discrete, Layers.MOVING);

		// Step with zero delta time
		c.GetSystem().Update(0.0f, 1, c.GetTempAllocator(), c.GetJobSystem());

		// No callbacks should trigger when delta time is zero
		CHECK(listener.GetEntryCount() == 0);

		// Simulate for 1 step
		c.SimulateSingleStep();

		// We expect callbacks for both bodies now
		CHECK(listener.GetEntryCount() == 4);
		CHECK(listener.Contains(LoggingContactListener.EType.Validate, floor.GetID(), body1.GetID()));
		CHECK(listener.Contains(LoggingContactListener.EType.Persist, floor.GetID(), body1.GetID()));
		CHECK(listener.Contains(LoggingContactListener.EType.Validate, floor.GetID(), body2.GetID()));
		CHECK(listener.Contains(LoggingContactListener.EType.Add, floor.GetID(), body2.GetID()));
	}
}
