// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class PhysicsTests
{
	// Gravity vector
	private static readonly Vec3 cGravity = new(0.0f, -9.81f, 0.0f);

	// Test the test framework's helper functions
	[Fact]
	public void TestPhysicsTestContext()
	{
		// Test that the Symplectic Euler integrator is close enough to the real value
		float simulationTime = 2.0f;

		// For position: x = x0 + v0 * t + 1/2 * a * t^2
		RVec3 initialPos = new(0.0f, 10.0f, 0.0f);
		PhysicsTestContext c = new();
		RVec3 simulatedPos = c.PredictPosition(initialPos, Vec3.sZero(), cGravity, simulationTime);
		RVec3 integratedPosition = initialPos + 0.5f * cGravity * Square(simulationTime);
		CHECK_APPROX_EQUAL(integratedPosition, simulatedPos, 0.2f);

		// For rotation
		Quat initialRot = Quat.sRotation(Vec3.sAxisY(), 0.1f);
		Vec3 angularAcceleration = new(0.0f, 2.0f, 0.0f);
		Quat simulatedRot = c.PredictOrientation(initialRot, Vec3.sZero(), angularAcceleration, simulationTime);
		Vec3 integratedAcceleration = 0.5f * angularAcceleration * Square(simulationTime);
		float integratedAccelerationLen = integratedAcceleration.Length();
		Quat integratedRot = Quat.sRotation(integratedAcceleration / integratedAccelerationLen, integratedAccelerationLen) * initialRot;
		CHECK_APPROX_EQUAL(integratedRot, simulatedRot, 0.02f);
	}

	[Fact]
	public void TestPhysicsBodyLock()
	{
		PhysicsTestContext c = new();

		// Check that we cannot lock the invalid body ID
		{
			using var @lock = new BodyLockRead(c.GetSystem().GetBodyLockInterface(), new BodyID());
			CHECK_FALSE(@lock.Succeeded());
			CHECK_FALSE(@lock.SucceededAndIsInBroadPhase());
		}

		BodyID body1Id = new();
		{
			// Create a box
			Body body1 = c.CreateBox(RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, EMotionQuality.Discrete, 0, Vec3.sOne());
			body1Id = body1.GetID();
			CHECK(body1Id.GetIndex() == 0);
			CHECK(body1Id.GetSequenceNumber() == 1);

			// Create another box
			Body body2 = c.CreateBox(RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, EMotionQuality.Discrete, 0, Vec3.sOne());
			BodyID body2Id = body2.GetID();
			CHECK(body2Id.GetIndex() == 1);
			CHECK(body2Id.GetSequenceNumber() == 1);

			// Check that we can lock the first box
			{
				using var lock1 = new BodyLockRead(c.GetSystem().GetBodyLockInterface(), body1Id);
				CHECK(lock1.Succeeded());
				CHECK(lock1.SucceededAndIsInBroadPhase());

				// Unlock automatically on going out of scope
			}

			// Check that we can lock the first box
			{
				using var lock1 = new BodyLockRead(c.GetSystem().GetBodyLockInterface(), body1Id);
				CHECK(lock1.Succeeded());
				CHECK(lock1.SucceededAndIsInBroadPhase());

				// Release the lock early
				lock1.ReleaseLock();
				CHECK(!lock1.Succeeded());
				CHECK(!lock1.SucceededAndIsInBroadPhase());
			}

			// Remove the first box
			c.GetSystem().GetBodyInterface().RemoveBody(body1Id);

			// Check that we can lock the first box
			{
				using var lock1 = new BodyLockWrite(c.GetSystem().GetBodyLockInterface(), body1Id);
				CHECK(lock1.Succeeded());
				CHECK_FALSE(lock1.SucceededAndIsInBroadPhase());
			}

			// Destroy the first box
			c.GetSystem().GetBodyInterface().DestroyBody(body1Id);

			// Check that we can not lock the body anymore
			{
				using var lock1 = new BodyLockWrite(c.GetSystem().GetBodyLockInterface(), body1Id);
				CHECK_FALSE(lock1.Succeeded());
				CHECK_FALSE(lock1.SucceededAndIsInBroadPhase());
			}
		}

		// Create another box
		Body body3 = c.CreateBox(RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, EMotionQuality.Discrete, 0, Vec3.sOne());
		BodyID body3Id = body3.GetID();
		CHECK(body3Id.GetIndex() == 0); // Check index reused
		CHECK(body3Id.GetSequenceNumber() == 2); // Check sequence number changed

		// Check that we can lock it
		{
			using var lock3 = new BodyLockRead(c.GetSystem().GetBodyLockInterface(), body3Id);
			CHECK(lock3.Succeeded());
			CHECK(lock3.SucceededAndIsInBroadPhase());
		}

		// Check that we can't lock the old body with the same body index anymore
		{
			using var lock1 = new BodyLockRead(c.GetSystem().GetBodyLockInterface(), body1Id);
			CHECK_FALSE(lock1.Succeeded());
			CHECK_FALSE(lock1.SucceededAndIsInBroadPhase());
		}
	}

	[Fact]
	public void TestPhysicsBodyLockMulti()
	{
		PhysicsTestContext c = new();

		// Check that we cannot lock the invalid body ID
		{
			BodyID[] bodies = { new(), new() };
			using var @lock = new BodyLockMultiRead(c.GetSystem().GetBodyLockInterface(), bodies);
			CHECK(@lock.GetBody(0) == null);
			CHECK(@lock.GetBody(1) == null);
		}

		{
			// Create two bodies
			Body body1 = c.CreateBox(RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, EMotionQuality.Discrete, 0, Vec3.sOne());
			Body body2 = c.CreateBox(RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, EMotionQuality.Discrete, 0, Vec3.sOne());
			BodyID[] bodies = { body1.GetID(), body2.GetID() };

			{
				// Lock the bodies
				using var @lock = new BodyLockMultiWrite(c.GetSystem().GetBodyLockInterface(), bodies);
				CHECK(@lock.GetBody(0) == body1);
				CHECK(@lock.GetBody(1) == body2);

				// Unlock automatically on going out of scope
			}

			{
				// Lock the bodies
				using var @lock = new BodyLockMultiWrite(c.GetSystem().GetBodyLockInterface(), bodies);
				CHECK(@lock.GetNumBodies() == 2);
				CHECK(@lock.GetBody(0) == body1);
				CHECK(@lock.GetBody(1) == body2);

				// Release the locks early
				@lock.ReleaseLocks();
				CHECK(@lock.GetNumBodies() == 0);
			}

			// Destroy body 1
			c.GetSystem().GetBodyInterface().RemoveBody(bodies[0]);
			c.GetSystem().GetBodyInterface().DestroyBody(bodies[0]);

			{
				// Lock the bodies
				using var @lock = new BodyLockMultiRead(c.GetSystem().GetBodyLockInterface(), bodies);
				CHECK(@lock.GetBody(0) == null);
				CHECK(@lock.GetBody(1) == body2);
			}
		}
	}

	[Fact]
	public void TestPhysicsBodyID()
	{
		{
			BodyID bodyId = new(0);
			CHECK(bodyId.GetIndex() == 0);
			CHECK(bodyId.GetSequenceNumber() == 0);
		}

		{
			BodyID bodyId = new(~BodyID.cBroadPhaseBit);
			CHECK(bodyId.GetIndex() == BodyID.cMaxBodyIndex);
			CHECK(bodyId.GetSequenceNumber() == BodyID.cMaxSequenceNumber);
		}
	}

	[Fact]
	public void TestPhysicsBodyIDSequenceNumber()
	{
		PhysicsTestContext c = new();
		BodyInterface bi = c.GetBodyInterface();

		// Create a body and check it's id
		BodyID body0Id = c.CreateBox(RVec3.sZero(), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, new Vec3(1, 1, 1)).GetID();
		CHECK(body0Id == new BodyID(0, 1)); // Body 0, sequence number 1

		// Check that the sequence numbers aren't reused until after 256 iterations
		for (int seqNo = 1; seqNo < 258; ++seqNo)
		{
			BodyID body1Id = c.CreateBox(RVec3.sZero(), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, new Vec3(1, 1, 1)).GetID();
			CHECK(body1Id == new BodyID(1, (uint8)seqNo)); // Body 1

			bi.RemoveBody(body1Id);
			bi.DestroyBody(body1Id);
		}

		bi.RemoveBody(body0Id);
		bi.DestroyBody(body0Id);
	}

	[Fact]
	public void TestPhysicsBodyIDOverride()
	{
		PhysicsTestContext c = new();
		BodyInterface bi = c.GetBodyInterface();

		// Dummy creation settings
		BodyCreationSettings bc = new(new BoxShape(Vec3.sOne()), RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING);

		// Create a body
		Body b1 = bi.CreateBody(bc);
		CHECK(b1.GetID() == new BodyID(0, 1));

		// Create body with same ID and same sequence number
		Body b2 = bi.CreateBodyWithID(new BodyID(0, 1), bc);
		CHECK(b2 == null);

		// Create body with same ID and different sequence number
		b2 = bi.CreateBodyWithID(new BodyID(0, 2), bc);
		CHECK(b2 == null);

		// Destroy the first body
		bi.DestroyBody(b1.GetID());

		// Create a body with a custom ID and a high sequence number
		b1 = bi.CreateBodyWithID(new BodyID(0, 10), bc);
		CHECK(b1.GetID() == new BodyID(0, 10));

		// Destroy it again
		bi.DestroyBody(b1.GetID());

		// Create another body in the normal way and check that we reuse the body index but that its sequence number got updated
		b1 = bi.CreateBody(bc);
		CHECK(b1.GetID() == new BodyID(0, 11));

		// Create body with different ID (leave 1 open slot)
		b2 = bi.CreateBodyWithoutID(bc); // Using syntax that allows separation of allocation and assigning an ID
		CHECK(b2 != null);
		CHECK(b2.GetID().IsInvalid());
		bi.AssignBodyID(b2, new BodyID(2, 1));
		CHECK(b2.GetID() == new BodyID(2, 1));

		// Create another body and check that the open slot is returned
		Body b3 = bi.CreateBody(bc);
		CHECK(b3.GetID() == new BodyID(1, 1));

		// Create another body and check that we do not hand out the body with specified ID
		Body b4 = bi.CreateBody(bc);
		CHECK(b4.GetID() == new BodyID(3, 1));

		// Delete and recreate body 4
		CHECK(bi.CreateBodyWithID(new BodyID(3, 1), bc) == null);
		bi.DestroyBody(b4.GetID());
		b4 = bi.CreateBodyWithID(new BodyID(3, 1), bc);
		CHECK(b4 != null);
		CHECK(b4.GetID() == new BodyID(3, 1));

		// Destroy 1st body
		CHECK(bi.UnassignBodyID(b1.GetID()) == b1); // Use syntax that allows separation of unassigning and deallocation
		CHECK(b1.GetID().IsInvalid());
		bi.DestroyBodyWithoutID(b1);

		// Clean up remaining bodies
		bi.DestroyBody(b2.GetID());
		bi.DestroyBody(b3.GetID());
		bi.DestroyBody(b4.GetID());

		// Recreate body 1
		b1 = bi.CreateBodyWithID(new BodyID(0, 1), bc);
		CHECK(b1 != null);
		CHECK(b1.GetID() == new BodyID(0, 1));

		// Destroy last body
		bi.DestroyBody(b1.GetID());
	}

	[Fact]
	public void TestPhysicsBodyUserData()
	{
		PhysicsTestContext c = new();
		BodyInterface bi = c.GetBodyInterface();

		// Create a body and pass user data through the creation settings
		BodyCreationSettings bodySettings = new(new BoxShape(Vec3.sOne()), RVec3.sZero(), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
		bodySettings.mUserData = 0x1234567887654321;
		Body body = bi.CreateBody(bodySettings);
		CHECK(body.GetUserData() == 0x1234567887654321);

		// Change the user data
		body.SetUserData(0x5678123443218765);
		CHECK(body.GetUserData() == 0x5678123443218765);

		// Convert back to body settings
		BodyCreationSettings bodySettings2 = body.GetBodyCreationSettings();
		CHECK(bodySettings2.mUserData == 0x5678123443218765);
	}

	[Fact]
	public void TestPhysicsConstraintUserData()
	{
		PhysicsTestContext c = new();

		// Create a body
		Body body = c.CreateBox(RVec3.sZero(), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, Vec3.sOne());

		// Create constraint with user data
		PointConstraintSettings constraintSettings = new();
		constraintSettings.mUserData = 0x1234567887654321;
		Constraint constraint = constraintSettings.Create(body, Body.sFixedToWorld);
		CHECK(constraint.GetUserData() == 0x1234567887654321);

		// Change the user data
		constraint.SetUserData(0x5678123443218765);
		CHECK(constraint.GetUserData() == 0x5678123443218765);

		// Convert back to constraint settings
		ConstraintSettings constraintSettings2 = constraint.GetConstraintSettings();
		CHECK(constraintSettings2.mUserData == 0x5678123443218765);
	}

	[Fact]
	public void TestPhysicsPosition()
	{
		PhysicsTestContext c = new();
		BodyInterface bi = c.GetBodyInterface();

		// Translate / rotate the box
		Vec3 boxPos = new(1, 2, 3);
		Quat boxRotation = Quat.sRotation(Vec3.sAxisX(), 0.25f * JPH_PI);

		// Translate / rotate the body
		RVec3 bodyPos = new(4, 5, 6);
		Quat bodyRotation = Quat.sRotation(Vec3.sAxisY(), 0.3f * JPH_PI);
		RMat44 bodyTransform = RMat44.sRotationTranslation(bodyRotation, bodyPos);
		RMat44 comTransform = bodyTransform * Mat44.sTranslation(boxPos);

		// Create body
		BodyCreationSettings bodySettings = new(new RotatedTranslatedShapeSettings(boxPos, boxRotation, new BoxShape(Vec3.sOne())), bodyPos, bodyRotation, EMotionType.Static, Layers.NON_MOVING);
		Body body = bi.CreateBody(bodySettings);

		// Check that the correct positions / rotations are reported
		CHECK_APPROX_EQUAL(body.GetPosition(), bodyPos);
		CHECK_APPROX_EQUAL(body.GetRotation(), bodyRotation);
		CHECK_APPROX_EQUAL(body.GetWorldTransform(), bodyTransform);
		CHECK_APPROX_EQUAL(body.GetCenterOfMassPosition(), comTransform.GetTranslation());
		CHECK_APPROX_EQUAL(body.GetCenterOfMassTransform(), comTransform);
		CHECK_APPROX_EQUAL(body.GetInverseCenterOfMassTransform(), comTransform.InversedRotationTranslation(), 1.0e-5f);
	}

	[Fact]
	public void TestPhysicsOverrideMassAndInertia()
	{
		PhysicsTestContext c = new();
		BodyInterface bi = c.GetBodyInterface();

		float density = 1234.0f;
		Vec3 boxExtent = new(2.0f, 4.0f, 6.0f);
		float expectedMass = boxExtent.GetX() * boxExtent.GetY() * boxExtent.GetZ() * density;
		// See: https://en.wikipedia.org/wiki/List_of_moments_of_inertia
		Vec3 squaredExtents = new(Square(boxExtent.GetY()) + Square(boxExtent.GetZ()), Square(boxExtent.GetX()) + Square(boxExtent.GetZ()), Square(boxExtent.GetX()) + Square(boxExtent.GetY()));
		Vec3 expectedInertiaDiagonal = expectedMass / 12.0f * squaredExtents;

		BoxShapeSettings shapeSettings = new(0.5f * boxExtent);
		shapeSettings.SetDensity(density);

		BodyCreationSettings bodySettings = new(shapeSettings, RVec3.sZero(), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);

		// Create body as is
		Body b1 = bi.CreateBody(bodySettings);
		CHECK_APPROX_EQUAL(b1.GetMotionProperties().GetInverseMass(), 1.0f / expectedMass);
		CHECK_APPROX_EQUAL(b1.GetMotionProperties().GetInertiaRotation(), Quat.sIdentity());
		CHECK_APPROX_EQUAL(b1.GetMotionProperties().GetInverseInertiaDiagonal(), expectedInertiaDiagonal.Reciprocal());

		// Scale the mass and check that the mass and inertia are correct
		float newMass = 2.0f;
		b1.GetMotionProperties().ScaleToMass(newMass);
		Vec3 newExpectedInertiaDiagonal = newMass / 12.0f * squaredExtents;
		CHECK_APPROX_EQUAL(b1.GetMotionProperties().GetInverseMass(), 1.0f / newMass);
		CHECK_APPROX_EQUAL(b1.GetMotionProperties().GetInertiaRotation(), Quat.sIdentity());
		CHECK_APPROX_EQUAL(b1.GetMotionProperties().GetInverseInertiaDiagonal(), newExpectedInertiaDiagonal.Reciprocal());

		// Override only the mass
		float overriddenMass = 13.0f;
		Vec3 overriddenMassInertiaDiagonal = overriddenMass / 12.0f * squaredExtents;

		bodySettings.mOverrideMassProperties = EOverrideMassProperties.CalculateInertia;
		bodySettings.mMassPropertiesOverride.mMass = overriddenMass;
		Body b2 = bi.CreateBody(bodySettings);
		CHECK_APPROX_EQUAL(b2.GetMotionProperties().GetInverseMass(), 1.0f / overriddenMass);
		CHECK_APPROX_EQUAL(b2.GetMotionProperties().GetInertiaRotation(), Quat.sIdentity());
		CHECK_APPROX_EQUAL(b2.GetMotionProperties().GetInverseInertiaDiagonal(), overriddenMassInertiaDiagonal.Reciprocal());

		// Override both the mass and inertia
		Vec3 overriddenInertiaDiagonal = new(3.0f, 2.0f, 1.0f); // From big to small so that MassProperties::DecomposePrincipalMomentsOfInertia returns the same rotation as we put in
		Quat overriddenInertiaRotation = Quat.sRotation(new Vec3(1, 1, 1).Normalized(), 0.1f * JPH_PI);

		bodySettings.mOverrideMassProperties = EOverrideMassProperties.MassAndInertiaProvided;
		bodySettings.mMassPropertiesOverride.mInertia = Mat44.sRotation(overriddenInertiaRotation) * Mat44.sScale(overriddenInertiaDiagonal) * Mat44.sRotation(overriddenInertiaRotation.Inversed());
		Body b3 = bi.CreateBody(bodySettings);
		CHECK_APPROX_EQUAL(b3.GetMotionProperties().GetInverseMass(), 1.0f / overriddenMass);
		CHECK_APPROX_EQUAL(b3.GetMotionProperties().GetInertiaRotation(), overriddenInertiaRotation);
		CHECK_APPROX_EQUAL(b3.GetMotionProperties().GetInverseInertiaDiagonal(), overriddenInertiaDiagonal.Reciprocal());
	}

	// Test that small but valid inertia is not replaced by the fallback inertia (see: #2220)
	[Fact]
	public void TestPhysicsSmallInertia()
	{
		PhysicsTestContext c = new();
		BodyInterface bi = c.GetBodyInterface();

		// A cylinder of 9 mm high with a radius of 5 mm and a mass of 4 g
		float halfHeight = 0.0045f;
		float radius = 0.005f;
		float mass = 0.004f;
		float inertiaXZ = mass * (3.0f * Square(radius) + Square(2.0f * halfHeight)) / 12.0f;
		float inertiaY = 0.5f * mass * Square(radius);
		Vec3 expectedInertiaDiagonal = new(inertiaXZ, inertiaY, inertiaXZ);

		// Calculate inertia of the cylinder
		BodyCreationSettings bodySettings = new(new CylinderShapeSettings(halfHeight, radius, 0.2f * radius), RVec3.sZero(), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
		bodySettings.mOverrideMassProperties = EOverrideMassProperties.CalculateInertia;
		bodySettings.mMassPropertiesOverride.mMass = mass;
		Body b1 = bi.CreateBody(bodySettings);
		CHECK_APPROX_EQUAL(b1.GetMotionProperties().GetInverseMass(), 1.0f / mass);
		CHECK_APPROX_EQUAL(b1.GetMotionProperties().GetLocalSpaceInverseInertia() * Mat44.sScale(expectedInertiaDiagonal), Mat44.sIdentity(), 1.0e-5f);

		// Provide the inertia directly (values similar to a finger link of a robot hand)
		float overriddenMass = 0.01f;
		Vec3 overriddenInertiaDiagonal = new(3.0e-7f, 2.0e-7f, 1.0e-7f);
		bodySettings.mOverrideMassProperties = EOverrideMassProperties.MassAndInertiaProvided;
		bodySettings.mMassPropertiesOverride.mMass = overriddenMass;
		bodySettings.mMassPropertiesOverride.mInertia = Mat44.sScale(overriddenInertiaDiagonal);
		Body b2 = bi.CreateBody(bodySettings);
		CHECK_APPROX_EQUAL(b2.GetMotionProperties().GetInverseMass(), 1.0f / overriddenMass);
		CHECK_APPROX_EQUAL(b2.GetMotionProperties().GetLocalSpaceInverseInertia() * Mat44.sScale(overriddenInertiaDiagonal), Mat44.sIdentity(), 1.0e-5f);

		// Degenerate inertia should still fall back to the inertia of a sphere with radius 1
		bodySettings.mMassPropertiesOverride.mInertia = Mat44.sScale(1.0e-12f * overriddenMass);
		Body b3 = bi.CreateBody(bodySettings);
		CHECK_APPROX_EQUAL(b3.GetMotionProperties().GetInverseInertiaDiagonal(), Vec3.sReplicate(2.5f / overriddenMass));
		CHECK_APPROX_EQUAL(b3.GetMotionProperties().GetInertiaRotation(), Quat.sIdentity());
	}

	// Test a box free falling under gravity
	private static void TestPhysicsFreeFallImpl(ref PhysicsTestContext context)
	{
		RVec3 initialPos = new(0.0f, 10.0f, 0.0f);
		float simulationTime = 2.0f;

		// Create box
		Body body = context.CreateBox(initialPos, Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, new Vec3(1, 1, 1));
		CHECK_APPROX_EQUAL(initialPos, body.GetPosition());
		CHECK_APPROX_EQUAL(Vec3.sZero(), body.GetLinearVelocity());

		context.Simulate(simulationTime);

		// Test resulting velocity (due to gravity)
		CHECK_APPROX_EQUAL(simulationTime * cGravity, body.GetLinearVelocity(), 1.0e-4f);

		// Test resulting position
		RVec3 expectedPos = context.PredictPosition(initialPos, Vec3.sZero(), cGravity, simulationTime);
		CHECK_APPROX_EQUAL(expectedPos, body.GetPosition());
	}

	[Fact]
	public void TestPhysicsFreeFall()
	{
		PhysicsTestContext c1 = new(1.0f / 60.0f, 1);
		TestPhysicsFreeFallImpl(ref c1);

		PhysicsTestContext c2 = new(2.0f / 60.0f, 2);
		TestPhysicsFreeFallImpl(ref c2);

		PhysicsTestContext c4 = new(4.0f / 60.0f, 4);
		TestPhysicsFreeFallImpl(ref c4);
	}

	// Test acceleration of a box with force applied
	private static void TestPhysicsApplyForceImpl(ref PhysicsTestContext context)
	{
		RVec3 initialPos = new(0.0f, 10.0f, 0.0f);
		Vec3 acceleration = new(2.0f, 0.0f, 0.0f);
		float simulationTime = 2.0f;

		// Create box
		Body body = context.CreateBox(initialPos, Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, new Vec3(1, 1, 1));
		CHECK_APPROX_EQUAL(initialPos, body.GetPosition());
		CHECK_APPROX_EQUAL(Vec3.sZero(), body.GetLinearVelocity());

		// Validate mass
		float mass = Cubed(2.0f) * 1000.0f; // Density * Volume
		CHECK_APPROX_EQUAL(1.0f / mass, body.GetMotionProperties().GetInverseMass());

		// Simulate while applying force
		context.Simulate(simulationTime, () => body.AddForce(mass * acceleration));

		// Test resulting velocity (due to gravity and applied force)
		CHECK_APPROX_EQUAL(simulationTime * (cGravity + acceleration), body.GetLinearVelocity(), 1.0e-4f);

		// Test resulting position
		RVec3 expectedPos = context.PredictPosition(initialPos, Vec3.sZero(), cGravity + acceleration, simulationTime);
		CHECK_APPROX_EQUAL(expectedPos, body.GetPosition());
	}

	[Fact]
	public void TestPhysicsApplyForce()
	{
		PhysicsTestContext c1 = new(1.0f / 60.0f, 1);
		TestPhysicsApplyForceImpl(ref c1);

		PhysicsTestContext c2 = new(2.0f / 60.0f, 2);
		TestPhysicsApplyForceImpl(ref c2);

		PhysicsTestContext c4 = new(4.0f / 60.0f, 4);
		TestPhysicsApplyForceImpl(ref c4);
	}

	// Test angular acceleration for a box by applying torque every frame
	private static void TestPhysicsApplyTorqueImpl(ref PhysicsTestContext context)
	{
		RVec3 initialPos = new(0.0f, 10.0f, 0.0f);
		Vec3 angularAcceleration = new(0.0f, 2.0f, 0.0f);
		float simulationTime = 2.0f;

		// Create box
		Body body = context.CreateBox(initialPos, Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, new Vec3(1, 1, 1));
		CHECK_APPROX_EQUAL(Quat.sIdentity(), body.GetRotation());
		CHECK_APPROX_EQUAL(Vec3.sZero(), body.GetAngularVelocity());

		// Validate mass and inertia
		float mass = Cubed(2.0f) * 1000.0f; // Density * Volume
		CHECK_APPROX_EQUAL(1.0f / mass, body.GetMotionProperties().GetInverseMass());
		float inertia = mass * 8.0f / 12.0f; // See: https://en.wikipedia.org/wiki/List_of_moments_of_inertia
		CHECK_APPROX_EQUAL(Mat44.sScale(1.0f / inertia), body.GetMotionProperties().GetLocalSpaceInverseInertia());

		// Simulate while applying torque
		context.Simulate(simulationTime, () => body.AddTorque(inertia * angularAcceleration));

		// Get resulting angular velocity
		CHECK_APPROX_EQUAL(simulationTime * angularAcceleration, body.GetAngularVelocity(), 1.0e-4f);

		// Test resulting rotation
		Quat expectedRot = context.PredictOrientation(Quat.sIdentity(), Vec3.sZero(), angularAcceleration, simulationTime);
		CHECK_APPROX_EQUAL(expectedRot, body.GetRotation(), 1.0e-4f);
	}

	[Fact]
	public void TestPhysicsApplyTorque()
	{
		PhysicsTestContext c1 = new(1.0f / 60.0f, 1);
		TestPhysicsApplyTorqueImpl(ref c1);

		PhysicsTestContext c2 = new(2.0f / 60.0f, 2);
		TestPhysicsApplyTorqueImpl(ref c2);

		PhysicsTestContext c4 = new(4.0f / 60.0f, 4);
		TestPhysicsApplyTorqueImpl(ref c4);
	}

	// Let a sphere bounce on the floor with restitution = 1
	private static void TestPhysicsCollisionElasticImpl(ref PhysicsTestContext context, bool GravityThroughAddForce)
	{
		float simulationTime = 1.0f;
		RVec3 distanceTraveled = context.PredictPosition(RVec3.sZero(), Vec3.sZero(), cGravity, simulationTime);
		float floorHitEpsilon = 1.0e-4f; // Apply epsilon so that we're sure that the collision algorithm will find a collision
		RVec3 floorHitPos = new(0.0f, 1.0f - floorHitEpsilon, 0.0f); // Sphere with radius 1 will hit floor when 1 above the floor
		RVec3 initialPos = floorHitPos - distanceTraveled;

		// Cancel normal gravity and apply it through AddForce if requested
		if (GravityThroughAddForce)
			context.ZeroGravity();

		// Create sphere
		context.CreateFloor();
		Body body = context.CreateSphere(initialPos, 1.0f, EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING);
		body.SetRestitution(1.0f);

		// Callback to apply gravity
		var applyCustomGravity = () => {
				if (GravityThroughAddForce)
				{
					CHECK(body.GetAccumulatedForce() == Vec3.sZero()); // Should have been reset after the step
					body.AddForce(cGravity / body.GetMotionProperties().GetInverseMass());
				}
				_ = body;
			};

		// Simulate until at floor
		context.Simulate(simulationTime, applyCustomGravity);
		CHECK_APPROX_EQUAL(floorHitPos, body.GetPosition());

		// Assert collision not yet processed
		CHECK_APPROX_EQUAL(simulationTime * cGravity, body.GetLinearVelocity(), 1.0e-4f);

		// Simulate one more step to process the collision
		applyCustomGravity();
		context.SimulateSingleStep();

		// Assert that collision is processed and velocity is reversed (which is required for a fully elastic collision).
		float subStepDeltaTime = context.GetStepDeltaTime();
		float remainingStepTime = context.GetDeltaTime() - context.GetStepDeltaTime();
		Vec3 reflectedVelocityAfterSubStep = -simulationTime * cGravity;
		Vec3 reflectedVelocityAfterFullStep = reflectedVelocityAfterSubStep + remainingStepTime * cGravity;
		CHECK_APPROX_EQUAL(reflectedVelocityAfterFullStep, body.GetLinearVelocity(), 1.0e-4f);

		// Body should have bounced back
		RVec3 posAfterBounceSubStep = floorHitPos + reflectedVelocityAfterSubStep * subStepDeltaTime;
		RVec3 posAfterBounceFullStep = context.PredictPosition(posAfterBounceSubStep, reflectedVelocityAfterSubStep, cGravity, remainingStepTime);
		CHECK_APPROX_EQUAL(posAfterBounceFullStep, body.GetPosition());

		// Simulate same time minus one step, with a fully elastic body we should reach the initial position again
		RVec3 expectedPos = context.PredictPosition(posAfterBounceFullStep, reflectedVelocityAfterFullStep, cGravity, simulationTime - context.GetDeltaTime());
		context.Simulate(simulationTime - context.GetDeltaTime(), applyCustomGravity);
		CHECK_APPROX_EQUAL(expectedPos, body.GetPosition(), 1.0e-5f);
		CHECK_APPROX_EQUAL(expectedPos, initialPos, 1.0e-5f);

		// If we do one more step, we should be going down again
		RVec3 preStepPos = body.GetPosition();
		CHECK(body.GetLinearVelocity().GetY() > 0.0f);
		applyCustomGravity();
		context.SimulateSingleStep();
		CHECK(body.GetLinearVelocity().GetY() < 1.0e-6f);
		CHECK(body.GetPosition().GetY() < preStepPos.GetY() + 1.0e-6f);
	}

	[Fact]
	public void TestPhysicsCollisionElastic()
	{
		PhysicsTestContext c1 = new(1.0f / 60.0f, 1);
		TestPhysicsCollisionElasticImpl(ref c1, false);

		PhysicsTestContext c2 = new(2.0f / 60.0f, 2);
		TestPhysicsCollisionElasticImpl(ref c2, false);

		PhysicsTestContext c4 = new(4.0f / 60.0f, 4);
		TestPhysicsCollisionElasticImpl(ref c4, false);

		PhysicsTestContext c5 = new(1.0f / 60.0f, 1);
		TestPhysicsCollisionElasticImpl(ref c5, true);

		PhysicsTestContext c6 = new(2.0f / 60.0f, 2);
		TestPhysicsCollisionElasticImpl(ref c6, true);

		PhysicsTestContext c7 = new(4.0f / 60.0f, 4);
		TestPhysicsCollisionElasticImpl(ref c7, true);
	}

	// Let a sphere with restitution 0.9 bounce on the floor
	[Fact]
	public void TestPhysicsCollisionPartiallyElastic()
	{
		PhysicsTestContext c = new();
		c.CreateFloor();

		// Create sphere
		RVec3 initialPos = new(0, 10, 0);
		float restitution = 0.9f;
		float radius = 2.0f;
		Body body = c.CreateSphere(initialPos, radius, EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING);
		body.SetRestitution(restitution);

		// Simple simulation to compare with the actual simulation
		RVec3 pos = initialPos;
		Vec3 vel = Vec3.sZero();
		float dt = c.GetDeltaTime();
		float penetrationSlop = c.GetSystem().GetPhysicsSettings().mPenetrationSlop;
		for (int i = 0; i < 1000; ++i)
		{
			// Simple simulation
			Real penetration = radius - pos.GetY();
			if (penetration > -penetrationSlop && vel.GetY() < 0.0f)
				vel = -restitution * vel;
			else
				vel += cGravity * dt;
			pos += vel * dt;

			// Actual step
			c.SimulateSingleStep();

			// Compare simulations
			CHECK_APPROX_EQUAL(pos, body.GetPosition(), 1.0e-5f);
			CHECK_APPROX_EQUAL(vel, body.GetLinearVelocity(), 1.0e-5f);
		}
	}

	// 2 spheres bounce with restitution = 1, tests we don't correct for gravity in a perpendicular direction to gravity
	private static void TestPhysicsCollisionElasticDynamicImpl(ref PhysicsTestContext context)
	{
		// Create spheres
		Body sphere1 = context.CreateSphere(new RVec3(-2, 0, 0), 1.0f, EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING);
		sphere1.SetRestitution(1.0f);
		sphere1.SetLinearVelocity(new Vec3(5, 0, 0));

		Body sphere2 = context.CreateSphere(new RVec3(2, 0, 0), 1.0f, EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING);
		sphere2.SetRestitution(1.0f);
		sphere2.SetLinearVelocity(new Vec3(-10, 0, 0));

		// Simulate
		float simulationTime = 1.0f;
		context.Simulate(simulationTime);

		// Check that velocities match that of a fully elastic collision
		CHECK_APPROX_EQUAL(new Vec3(-10, 0, 0) + simulationTime * cGravity, sphere1.GetLinearVelocity(), 1.0e-5f);
		CHECK_APPROX_EQUAL(new Vec3(5, 0, 0) + simulationTime * cGravity, sphere2.GetLinearVelocity(), 1.0e-5f);
	}

	[Fact]
	public void TestPhysicsCollisionElasticDynamic()
	{
		PhysicsTestContext c1 = new(1.0f / 60.0f, 1);
		TestPhysicsCollisionElasticDynamicImpl(ref c1);

		PhysicsTestContext c2 = new(2.0f / 60.0f, 2);
		TestPhysicsCollisionElasticDynamicImpl(ref c2);

		PhysicsTestContext c4 = new(4.0f / 60.0f, 4);
		TestPhysicsCollisionElasticDynamicImpl(ref c4);
	}

	// Let a sphere bounce on the floor with restitution = 0
	private static void TestPhysicsCollisionInelasticImpl(ref PhysicsTestContext context)
	{
		float simulationTime = 1.0f;
		RVec3 distanceTraveled = context.PredictPosition(RVec3.sZero(), Vec3.sZero(), cGravity, simulationTime);
		float floorHitEpsilon = 1.0e-4f; // Apply epsilon so that we're sure that the collision algorithm will find a collision
		RVec3 floorHitPos = new(0.0f, 1.0f - floorHitEpsilon, 0.0f); // Sphere with radius 1 will hit floor when 1 above the floor
		RVec3 initialPos = floorHitPos - distanceTraveled;

		// Create sphere
		context.CreateFloor();
		Body body = context.CreateSphere(initialPos, 1.0f, EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING);
		body.SetRestitution(0.0f);

		// Simulate until at floor
		context.Simulate(simulationTime);
		CHECK_APPROX_EQUAL(floorHitPos, body.GetPosition());

		// Assert collision not yet processed
		CHECK_APPROX_EQUAL(simulationTime * cGravity, body.GetLinearVelocity(), 1.0e-4f);

		// Simulate one more step to process the collision
		context.SimulateSingleStep();

		// Assert that all velocity was lost in the collision
		CHECK_APPROX_EQUAL(Vec3.sZero(), body.GetLinearVelocity(), 1.0e-4f);

		// Assert that we're on the floor
		CHECK_APPROX_EQUAL(floorHitPos, body.GetPosition(), 1.0e-4f);

		// Simulate some more to validate that we remain on the floor
		context.Simulate(simulationTime);
		CHECK_APPROX_EQUAL(Vec3.sZero(), body.GetLinearVelocity(), 1.0e-4f);
		CHECK_APPROX_EQUAL(floorHitPos, body.GetPosition(), 1.0e-4f);
	}

	[Fact]
	public void TestPhysicsCollisionInelastic()
	{
		PhysicsTestContext c1 = new(1.0f / 60.0f, 1);
		TestPhysicsCollisionInelasticImpl(ref c1);

		PhysicsTestContext c2 = new(2.0f / 60.0f, 2);
		TestPhysicsCollisionInelasticImpl(ref c2);

		PhysicsTestContext c4 = new(4.0f / 60.0f, 4);
		TestPhysicsCollisionInelasticImpl(ref c4);
	}

	[Fact]
	public void TestMinVelocityForRestitution()
	{
		for (int i = 0; i < 2; ++i)
		{
			// Create a context
			PhysicsTestContext c = new();
			c.ZeroGravity();

			Body sphere1 = c.CreateSphere(new RVec3(0, -2, 0), 1.0f, EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING);
			sphere1.SetRestitution(1.0f);
			sphere1.SetLinearVelocity(new Vec3(0, 1, 0));

			Body sphere2 = c.CreateSphere(new RVec3(0, +2, 0), 1.0f, EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING);
			sphere2.SetRestitution(1.0f);
			sphere2.SetLinearVelocity(Vec3.sZero());

			Vec3 expected1 = new(), expected2 = new();
			PhysicsSettings s = c.GetSystem().GetPhysicsSettings();
			if (i == 0)
			{
				// Make the minimum velocity for restitution bigger than the speed of the sphere
				s.mMinVelocityForRestitution = 1.01f;

				// Non elastic collision will make both spheres move at half speed
				expected1 = expected2 = 0.5f * sphere1.GetLinearVelocity();
			}
			else
			{
				// Make the minimum velocity for restitution smaller than the speed of the sphere
				s.mMinVelocityForRestitution = 0.99f;

				// Elastic collision will transfer all velocity to sphere 2
				expected1 = Vec3.sZero();
				expected2 = sphere1.GetLinearVelocity();
			}
			c.GetSystem().SetPhysicsSettings(s);

			c.Simulate(2.5f);

			CHECK_APPROX_EQUAL(sphere1.GetLinearVelocity(), expected1);
			CHECK_APPROX_EQUAL(sphere2.GetLinearVelocity(), expected2);
		}
	}


	// Test a box moving kinematically
	private static void TestPhysicsMoveKinematicImpl(ref PhysicsTestContext context)
	{
		int numSteps = 60;

		// Create box
		Body body = context.CreateBox(RVec3.sZero(), Quat.sIdentity(), EMotionType.Kinematic, EMotionQuality.Discrete, Layers.MOVING, new Vec3(1, 1, 1));

		UnitTestRandom random = new();
		for (int i = 0; i < 10; ++i)
		{
			// Remember old position
			Quat oldRotation = body.GetRotation();
			RVec3 oldPosition = body.GetPosition();

			// Move to new spot
			RVec3 position = Vec3.sRandom(random) * 5.0f;
			Quat rotation = Quat.sRandom(random);
			context.GetBodyInterface().MoveKinematic(body.GetID(), position, rotation, context.GetDeltaTime() * numSteps);

			// Simulate cNumSteps
			for (int j = 0; j < numSteps; ++j)
			{
				context.SimulateSingleStep();

				// Check intermediate position
				float fraction = (float)(j + 1) / (float)numSteps;
				RVec3 expectedPos = oldPosition + (position - oldPosition) * fraction;
				CHECK_APPROX_EQUAL(body.GetPosition(), expectedPos, 1.0e-4f);

				// Check intermediate rotation
				Quat expectedRot = oldRotation.SLERP(rotation, fraction);
				CHECK_APPROX_EQUAL(body.GetRotation(), expectedRot, 1.0e-5f);
			}

			// Check arrived
			CHECK_APPROX_EQUAL(body.GetPosition(), position, 1.0e-4f);
			CHECK_APPROX_EQUAL(body.GetRotation(), rotation, 1.0e-5f);
		}
	}

	[Fact]
	public void TestPhysicsMoveKinematic()
	{
		PhysicsTestContext c1 = new(1.0f / 60.0f, 1);
		TestPhysicsMoveKinematicImpl(ref c1);

		PhysicsTestContext c2 = new(2.0f / 60.0f, 2);
		TestPhysicsMoveKinematicImpl(ref c2);

		PhysicsTestContext c4 = new(4.0f / 60.0f, 4);
		TestPhysicsMoveKinematicImpl(ref c4);
	}

	// Let box intersect with floor by cPenetrationSlop. It should not move, this is the maximum penetration allowed.
	private static void TestPhysicsPenetrationSlop1Impl(ref PhysicsTestContext context)
	{
		float penetrationSlop = context.GetSystem().GetPhysicsSettings().mPenetrationSlop;
		float simulationTime = 1.0f;
		RVec3 initialPos = new(0.0f, 1.0f - penetrationSlop, 0.0f);

		// Create box, penetrating with floor
		context.CreateFloor();
		Body body = context.CreateBox(initialPos, Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, new Vec3(1, 1, 1));

		// Simulate
		context.Simulate(simulationTime);

		// Test slop not resolved
		CHECK_APPROX_EQUAL(initialPos, body.GetPosition(), 1.0e-5f);
		CHECK_APPROX_EQUAL(Vec3.sZero(), body.GetLinearVelocity());
		CHECK_APPROX_EQUAL(Vec3.sZero(), body.GetAngularVelocity());
	}

	[Fact]
	public void TestPhysicsPenetrationSlop1()
	{
		PhysicsTestContext c1 = new(1.0f / 60.0f, 1);
		TestPhysicsPenetrationSlop1Impl(ref c1);

		PhysicsTestContext c2 = new(2.0f / 60.0f, 2);
		TestPhysicsPenetrationSlop1Impl(ref c2);

		PhysicsTestContext c4 = new(4.0f / 60.0f, 4);
		TestPhysicsPenetrationSlop1Impl(ref c4);
	}

	// Let box intersect with floor with more than cPenetrationSlop. It should be resolved by SolvePositionConstraint until interpenetration is cPenetrationSlop.
	private static void TestPhysicsPenetrationSlop2Impl(ref PhysicsTestContext context)
	{
		float penetrationSlop = context.GetSystem().GetPhysicsSettings().mPenetrationSlop;
		float simulationTime = 1.0f;
		RVec3 initialPos = new(0.0f, 1.0f - 2.0f * penetrationSlop, 0.0f);
		RVec3 finalPos = new(0.0f, 1.0f - penetrationSlop, 0.0f);

		// Create box, penetrating with floor
		context.CreateFloor();
		Body body = context.CreateBox(initialPos, Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, new Vec3(1, 1, 1));

		// Simulate
		context.Simulate(simulationTime);

		// Test resolved until slop
		CHECK_APPROX_EQUAL(finalPos, body.GetPosition(), 1.0e-5f);
		CHECK_APPROX_EQUAL(Vec3.sZero(), body.GetLinearVelocity());
		CHECK_APPROX_EQUAL(Vec3.sZero(), body.GetAngularVelocity());
	}

	[Fact]
	public void TestPhysicsPenetrationSlop2()
	{
		PhysicsTestContext c1 = new(1.0f / 60.0f, 1);
		TestPhysicsPenetrationSlop2Impl(ref c1);

		PhysicsTestContext c2 = new(2.0f / 60.0f, 2);
		TestPhysicsPenetrationSlop2Impl(ref c2);

		PhysicsTestContext c4 = new(4.0f / 60.0f, 4);
		TestPhysicsPenetrationSlop2Impl(ref c4);
	}

	// Let box intersect with floor with less than cPenetrationSlop. Body should not move because SolveVelocityConstraint should reset velocity.
	private static void TestPhysicsPenetrationSlop3Impl(ref PhysicsTestContext context)
	{
		float penetrationSlop = context.GetSystem().GetPhysicsSettings().mPenetrationSlop;
		float simulationTime = 1.0f;
		RVec3 initialPos = new(0.0f, 1.0f - 0.1f * penetrationSlop, 0.0f);

		// Create box, penetrating with floor
		context.CreateFloor();
		Body body = context.CreateBox(initialPos, Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, new Vec3(1, 1, 1));

		// Simulate
		context.Simulate(simulationTime);

		// Test body remained static
		CHECK_APPROX_EQUAL(initialPos, body.GetPosition(), 1.0e-5f);
		CHECK_APPROX_EQUAL(Vec3.sZero(), body.GetLinearVelocity());
		CHECK_APPROX_EQUAL(Vec3.sZero(), body.GetAngularVelocity());
	}

	[Fact]
	public void TestPhysicsPenetrationSlop3()
	{
		PhysicsTestContext c1 = new(1.0f / 60.0f, 1);
		TestPhysicsPenetrationSlop3Impl(ref c1);

		PhysicsTestContext c2 = new(2.0f / 60.0f, 2);
		TestPhysicsPenetrationSlop3Impl(ref c2);

		PhysicsTestContext c4 = new(4.0f / 60.0f, 4);
		TestPhysicsPenetrationSlop3Impl(ref c4);
	}

	[Fact]
	public void TestPhysicsOutsideOfSpeculativeContactDistance()
	{
		PhysicsTestContext c = new();
		Body floor = c.CreateFloor();
		c.ZeroGravity();

		LoggingContactListener contactListener = new();
		c.GetSystem().SetContactListener(contactListener);

		// Create a box and a sphere just outside the speculative contact distance
		float speculativeContactDistance = c.GetSystem().GetPhysicsSettings().mSpeculativeContactDistance;
		float distanceAboveFloor = 1.1f * speculativeContactDistance;
		RVec3 initialPosBox = new(0, 1.0f + distanceAboveFloor, 0.0f);
		RVec3 initialPosSphere = initialPosBox + new Vec3(5, 0, 0);

		// Make it move 1 m per step down
		Vec3 velocity = new(0, -1.0f / c.GetDeltaTime(), 0);

		Body box = c.CreateBox(initialPosBox, Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, new Vec3(1, 1, 1));
		box.SetLinearVelocity(velocity);

		Body sphere = c.CreateSphere(initialPosSphere, 1.0f, EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING);
		sphere.SetLinearVelocity(velocity);

		// Simulate a step
		c.SimulateSingleStep();

		// Check that it is now penetrating the floor (collision should not have been detected as it is a discrete body and there was no collision initially)
		CHECK(contactListener.GetEntryCount() == 0);
		CHECK_APPROX_EQUAL(box.GetPosition(), initialPosBox + velocity * c.GetDeltaTime());
		CHECK_APPROX_EQUAL(sphere.GetPosition(), initialPosSphere + velocity * c.GetDeltaTime());

		// Simulate a step
		c.SimulateSingleStep();

		// Check that the contacts are detected now
		CHECK(contactListener.GetEntryCount() == 4); // 2 validates and 2 contacts
		CHECK(contactListener.Contains(LoggingContactListener.EType.Validate, box.GetID(), floor.GetID()));
		CHECK(contactListener.Contains(LoggingContactListener.EType.Add, box.GetID(), floor.GetID()));
		CHECK(contactListener.Contains(LoggingContactListener.EType.Validate, sphere.GetID(), floor.GetID()));
		CHECK(contactListener.Contains(LoggingContactListener.EType.Add, sphere.GetID(), floor.GetID()));
	}

	[Fact]
	public void TestPhysicsInsideSpeculativeContactDistanceNoRestitution()
	{
		PhysicsTestContext c = new();
		Body floor = c.CreateFloor();
		c.ZeroGravity();

		LoggingContactListener contactListener = new();
		c.GetSystem().SetContactListener(contactListener);

		// Create a box and a sphere just inside the speculative contact distance
		float speculativeContactDistance = c.GetSystem().GetPhysicsSettings().mSpeculativeContactDistance;
		float distanceAboveFloor = 0.9f * speculativeContactDistance;
		RVec3 initialPosBox = new(0, 1.0f + distanceAboveFloor, 0.0f);
		RVec3 initialPosSphere = initialPosBox + new Vec3(5, 0, 0);

		// Make it move 1 m per step down
		Vec3 velocity = new(0, -1.0f / c.GetDeltaTime(), 0);

		Body box = c.CreateBox(initialPosBox, Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, new Vec3(1, 1, 1));
		box.SetLinearVelocity(velocity);

		Body sphere = c.CreateSphere(initialPosSphere, 1.0f, EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING);
		sphere.SetLinearVelocity(velocity);

		// Simulate a step
		c.SimulateSingleStep();

		// Check that it is now on the floor and that 2 collisions have been detected
		CHECK(contactListener.GetEntryCount() == 4); // 2 validates and 2 contacts
		CHECK(contactListener.Contains(LoggingContactListener.EType.Validate, box.GetID(), floor.GetID()));
		CHECK(contactListener.Contains(LoggingContactListener.EType.Add, box.GetID(), floor.GetID()));
		CHECK(contactListener.Contains(LoggingContactListener.EType.Validate, sphere.GetID(), floor.GetID()));
		CHECK(contactListener.Contains(LoggingContactListener.EType.Add, sphere.GetID(), floor.GetID()));
		contactListener.Clear();

		// Velocity should have been reduced to exactly hit the floor in this step
		Vec3 expectedVelocity = new(0, -distanceAboveFloor / c.GetDeltaTime(), 0);

		// Box collision is less accurate than sphere as it hits with 4 corners so there's some floating point precision loss in the calculation
		CHECK_APPROX_EQUAL(box.GetPosition(), new RVec3(0, 1, 0), 1.0e-3f);
		CHECK_APPROX_EQUAL(box.GetLinearVelocity(), expectedVelocity, 0.05f);
		CHECK_APPROX_EQUAL(box.GetAngularVelocity(), Vec3.sZero(), 1.0e-2f);

		// Sphere has only 1 contact point so is much more accurate
		CHECK_APPROX_EQUAL(sphere.GetPosition(), new RVec3(5, 1, 0));
		CHECK_APPROX_EQUAL(sphere.GetLinearVelocity(), expectedVelocity, 1.0e-4f);
		CHECK_APPROX_EQUAL(sphere.GetAngularVelocity(), Vec3.sZero(), 1.0e-4f);

		// Simulate a step
		c.SimulateSingleStep();

		// Check that the contacts persisted
		CHECK(contactListener.GetEntryCount() >= 2); // 2 persist and possibly 2 validates depending on if the cache got reused
		CHECK(contactListener.Contains(LoggingContactListener.EType.Persist, box.GetID(), floor.GetID()));
		CHECK(contactListener.Contains(LoggingContactListener.EType.Persist, sphere.GetID(), floor.GetID()));

		// Box should have come to rest
		CHECK_APPROX_EQUAL(box.GetPosition(), new RVec3(0, 1, 0), 1.0e-3f);
		CHECK_APPROX_EQUAL(box.GetLinearVelocity(), Vec3.sZero(), 0.05f);
		CHECK_APPROX_EQUAL(box.GetAngularVelocity(), Vec3.sZero(), 1.0e-2f);

		// Sphere should have come to rest
		CHECK_APPROX_EQUAL(sphere.GetPosition(), new RVec3(5, 1, 0), 1.0e-4f);
		CHECK_APPROX_EQUAL(sphere.GetLinearVelocity(), Vec3.sZero(), 1.0e-4f);
		CHECK_APPROX_EQUAL(sphere.GetAngularVelocity(), Vec3.sZero(), 1.0e-4f);
	}

	[Fact]
	public void TestPhysicsInsideSpeculativeContactDistanceWithRestitution()
	{
		PhysicsTestContext c = new();
		Body floor = c.CreateFloor();
		c.ZeroGravity();

		LoggingContactListener contactListener = new();
		c.GetSystem().SetContactListener(contactListener);

		// Create a box and a sphere just inside the speculative contact distance
		float speculativeContactDistance = c.GetSystem().GetPhysicsSettings().mSpeculativeContactDistance;
		float distanceAboveFloor = 0.9f * speculativeContactDistance;
		RVec3 initialPosBox = new(0, 1.0f + distanceAboveFloor, 0.0f);
		RVec3 initialPosSphere = initialPosBox + new Vec3(5, 0, 0);

		// Make it move 1 m per step down
		Vec3 velocity = new(0, -1.0f / c.GetDeltaTime(), 0);

		Body box = c.CreateBox(initialPosBox, Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, new Vec3(1, 1, 1));
		box.SetLinearVelocity(velocity);
		box.SetRestitution(1.0f);

		Body sphere = c.CreateSphere(initialPosSphere, 1.0f, EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING);
		sphere.SetLinearVelocity(velocity);
		sphere.SetRestitution(1.0f);

		// Simulate a step
		c.SimulateSingleStep();

		// Check that it has triggered contact points and has bounced from it's initial position (effectively traveling the extra distance to the floor and back for free)
		CHECK(contactListener.GetEntryCount() == 4); // 2 validates and 2 contacts
		CHECK(contactListener.Contains(LoggingContactListener.EType.Validate, box.GetID(), floor.GetID()));
		CHECK(contactListener.Contains(LoggingContactListener.EType.Add, box.GetID(), floor.GetID()));
		CHECK(contactListener.Contains(LoggingContactListener.EType.Validate, sphere.GetID(), floor.GetID()));
		CHECK(contactListener.Contains(LoggingContactListener.EType.Add, sphere.GetID(), floor.GetID()));
		contactListener.Clear();

		// Box collision is less accurate than sphere as it hits with 4 corners so there's some floating point precision loss in the calculation
		CHECK_APPROX_EQUAL(box.GetPosition(), initialPosBox - velocity * c.GetDeltaTime(), 0.01f);
		CHECK_APPROX_EQUAL(box.GetLinearVelocity(), -velocity, 0.1f);
		CHECK_APPROX_EQUAL(box.GetAngularVelocity(), Vec3.sZero(), 0.02f);

		// Sphere has only 1 contact point so is much more accurate
		CHECK_APPROX_EQUAL(sphere.GetPosition(), initialPosSphere - velocity * c.GetDeltaTime(), 1.0e-5f);
		CHECK_APPROX_EQUAL(sphere.GetLinearVelocity(), -velocity, 2.0e-4f);
		CHECK_APPROX_EQUAL(sphere.GetAngularVelocity(), Vec3.sZero(), 2.0e-4f);

		// Simulate a step
		c.SimulateSingleStep();

		// Check that all contact points are removed
		CHECK(contactListener.GetEntryCount() == 2); // 2 removes
		CHECK(contactListener.Contains(LoggingContactListener.EType.Remove, box.GetID(), floor.GetID()));
		CHECK(contactListener.Contains(LoggingContactListener.EType.Remove, sphere.GetID(), floor.GetID()));
	}

	[Fact]
	public void TestPhysicsInsideSpeculativeContactDistanceNoHit()
	{
		PhysicsTestContext c = new();
		Body floor = c.CreateFloor();
		floor.SetRestitution(1.0f);
		c.ZeroGravity();

		// Turn off the minimum velocity for restitution, our velocity is lower than the default
		PhysicsSettings settings = c.GetSystem().GetPhysicsSettings();
		settings.mMinVelocityForRestitution = 0.0f;
		c.GetSystem().SetPhysicsSettings(settings);

		LoggingContactListener contactListener = new();
		c.GetSystem().SetContactListener(contactListener);

		// Create a sphere inside speculative contact distance from the ground
		float speculativeContactDistance = c.GetSystem().GetPhysicsSettings().mSpeculativeContactDistance;
		float distanceAboveFloor = 0.9f * speculativeContactDistance;
		RVec3 initialPosSphere = new(0, 1.0f + distanceAboveFloor, 0.0f);

		// Make it move slow enough so that it will not touch the floor in 1 time step
		Vec3 velocity = new(0, -0.9f * distanceAboveFloor / c.GetDeltaTime(), 0);

		Body sphere = c.CreateSphere(initialPosSphere, 1.0f, EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING);
		sphere.SetLinearVelocity(velocity);
		sphere.SetRestitution(1.0f);
		sphere.GetMotionProperties().SetLinearDamping(0.0f);

		// Simulate a step
		c.SimulateSingleStep();

		// Check that it has triggered contact points from the speculative contacts
		CHECK(contactListener.GetEntryCount() == 2);
		CHECK(contactListener.Contains(LoggingContactListener.EType.Validate, sphere.GetID(), floor.GetID()));
		CHECK(contactListener.Contains(LoggingContactListener.EType.Add, sphere.GetID(), floor.GetID()));
		contactListener.Clear();

		// Check that sphere didn't actually change velocity (it hasn't actually interacted with the floor, the speculative contact was not an actual contact)
		CHECK(sphere.GetLinearVelocity() == velocity);

		// Simulate a step
		c.SimulateSingleStep();

		// Check again that it triggered contact points
		CHECK(contactListener.GetEntryCount() == 2);
		CHECK(contactListener.Contains(LoggingContactListener.EType.Validate, sphere.GetID(), floor.GetID()));
		CHECK(contactListener.Contains(LoggingContactListener.EType.Persist, sphere.GetID(), floor.GetID()));
		contactListener.Clear();

		// It should have bounced back up and inverted velocity due to restitution being 1
		CHECK_APPROX_EQUAL(-sphere.GetLinearVelocity(), velocity);
	}

	[Fact]
	public void TestPhysicsInsideSpeculativeContactDistanceSensor()
	{
		PhysicsTestContext c = new();
		Body floor = c.CreateFloor();
		c.ZeroGravity();

		LoggingContactListener contactListener = new();
		c.GetSystem().SetContactListener(contactListener);

		// Create a sphere sensor just inside the speculative contact distance
		float speculativeContactDistance = c.GetSystem().GetPhysicsSettings().mSpeculativeContactDistance;
		float radius = 1.0f;
		float distanceAboveFloor = 0.9f * speculativeContactDistance;
		RVec3 initialPosSphere = new(5, radius + distanceAboveFloor, 0);

		// Make it move 1 m per step down
		Vec3 velocity = new(0, -1.0f / c.GetDeltaTime(), 0);

		Body sphere = c.CreateSphere(initialPosSphere, radius, EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING);
		sphere.SetIsSensor(true);
		sphere.SetLinearVelocity(velocity);

		// Simulate a step
		c.SimulateSingleStep();

		CHECK(contactListener.GetEntryCount() == 0); // We're inside the speculative contact distance but we're a sensor so we shouldn't trigger any contacts

		// Simulate a step
		c.SimulateSingleStep();

		// Check that we're now actually intersecting
		CHECK(contactListener.GetEntryCount() == 2); // 1 validates and 1 contact
		CHECK(contactListener.Contains(LoggingContactListener.EType.Validate, sphere.GetID(), floor.GetID()));
		CHECK(contactListener.Contains(LoggingContactListener.EType.Add, sphere.GetID(), floor.GetID()));
		contactListener.Clear();

		// Sensor should not be affected by the floor
		CHECK_APPROX_EQUAL(sphere.GetPosition(), initialPosSphere + 2.0f * c.GetDeltaTime() * velocity);
		CHECK_APPROX_EQUAL(sphere.GetLinearVelocity(), velocity);
		CHECK_APPROX_EQUAL(sphere.GetAngularVelocity(), Vec3.sZero());
	}

	[Fact]
	public void TestPhysicsInsideSpeculativeContactDistanceMovingAway()
	{
		PhysicsTestContext c = new();
		Body floor = c.CreateFloor();
		c.ZeroGravity();

		LoggingContactListener contactListener = new();
		c.GetSystem().SetContactListener(contactListener);

		// Create a box and a sphere just inside the speculative contact distance
		float speculativeContactDistance = c.GetSystem().GetPhysicsSettings().mSpeculativeContactDistance;
		float distanceAboveFloor = 0.9f * speculativeContactDistance;
		RVec3 initialPosBox = new(0, 1.0f + distanceAboveFloor, 0.0f);
		RVec3 initialPosSphere = initialPosBox + new Vec3(5, 0, 0);

		// Make it move 1 m per step up
		Vec3 velocity = new(0, 1.0f / c.GetDeltaTime(), 0);

		Body box = c.CreateBox(initialPosBox, Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, new Vec3(1, 1, 1));
		box.SetLinearVelocity(velocity);
		box.SetRestitution(1.0f);

		Body sphere = c.CreateSphere(initialPosSphere, 1.0f, EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING);
		sphere.SetLinearVelocity(velocity);
		sphere.SetRestitution(1.0f);

		// Simulate a step
		c.SimulateSingleStep();

		// Check that it has triggered contact points (note that this is wrong since the object never touched the floor but that's the downside of the speculative contacts -> you'll get an incorrect collision callback)
		CHECK(contactListener.GetEntryCount() == 4); // 2 validates and 2 contacts
		CHECK(contactListener.Contains(LoggingContactListener.EType.Validate, box.GetID(), floor.GetID()));
		CHECK(contactListener.Contains(LoggingContactListener.EType.Add, box.GetID(), floor.GetID()));
		CHECK(contactListener.Contains(LoggingContactListener.EType.Validate, sphere.GetID(), floor.GetID()));
		CHECK(contactListener.Contains(LoggingContactListener.EType.Add, sphere.GetID(), floor.GetID()));
		contactListener.Clear();

		// Box should have moved unimpeded
		CHECK_APPROX_EQUAL(box.GetPosition(), initialPosBox + velocity * c.GetDeltaTime());
		CHECK_APPROX_EQUAL(box.GetLinearVelocity(), velocity);
		CHECK_APPROX_EQUAL(box.GetAngularVelocity(), Vec3.sZero());

		// Sphere should have moved unimpeded
		CHECK_APPROX_EQUAL(sphere.GetPosition(), initialPosSphere + velocity * c.GetDeltaTime());
		CHECK_APPROX_EQUAL(sphere.GetLinearVelocity(), velocity);
		CHECK_APPROX_EQUAL(sphere.GetAngularVelocity(), Vec3.sZero());

		// Simulate a step
		c.SimulateSingleStep();

		// Check that all contact points are removed
		CHECK(contactListener.GetEntryCount() == 2); // 2 removes
		CHECK(contactListener.Contains(LoggingContactListener.EType.Remove, box.GetID(), floor.GetID()));
		CHECK(contactListener.Contains(LoggingContactListener.EType.Remove, sphere.GetID(), floor.GetID()));
	}

	private static void TestPhysicsActivationDeactivationImpl(ref PhysicsTestContext context)
	{
		float penetrationSlop = context.GetSystem().GetPhysicsSettings().mPenetrationSlop;

		// Install activation listener
		LoggingBodyActivationListener activationListener = new();
		context.GetSystem().SetBodyActivationListener(activationListener);

		// Create floor
		Body floor = context.CreateBox(new RVec3(0, -1, 0), Quat.sIdentity(), EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, new Vec3(100, 1, 100));
		CHECK(!floor.IsActive());

		// Create inactive box
		Body box = context.CreateBox(new RVec3(0, 5, 0), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, Vec3.sReplicate(0.5f), EActivation.DontActivate);
		CHECK(!box.IsActive());
		CHECK(activationListener.GetEntryCount() == 0);

		// Box should not activate by itself
		context.Simulate(1.0f);
		CHECK(box.GetPosition() == new RVec3(0, 5, 0));
		CHECK(!box.IsActive());
		CHECK(activationListener.GetEntryCount() == 0);

		// Activate the body and validate it is active now
		context.GetBodyInterface().ActivateBody(box.GetID());
		CHECK(box.IsActive());
		CHECK(box.GetLinearVelocity().IsNearZero());
		CHECK(activationListener.GetEntryCount() == 1);
		CHECK(activationListener.Contains(LoggingBodyActivationListener.EType.Activated, box.GetID()));
		activationListener.Clear();

		// Do a single step and check that the body is still active and has gained some velocity
		context.SimulateSingleStep();
		CHECK(box.IsActive());
		CHECK(activationListener.GetEntryCount() == 0);
		CHECK(!box.GetLinearVelocity().IsNearZero());

		// Simulate 5 seconds and check it has settled on the floor and is no longer active
		context.Simulate(5.0f);
		CHECK_APPROX_EQUAL(box.GetPosition(), new RVec3(0, 0.5f, 0), 1.1f * penetrationSlop);
		CHECK_APPROX_EQUAL(box.GetLinearVelocity(), Vec3.sZero());
		CHECK_APPROX_EQUAL(box.GetAngularVelocity(), Vec3.sZero());
		CHECK(!box.IsActive());
		CHECK(activationListener.GetEntryCount() == 1);
		CHECK(activationListener.Contains(LoggingBodyActivationListener.EType.Deactivated, box.GetID()));
	}

	[Fact]
	public void TestPhysicsActivationDeactivation()
	{
		PhysicsTestContext c1 = new(1.0f / 60.0f, 1);
		TestPhysicsActivationDeactivationImpl(ref c1);

		PhysicsTestContext c2 = new(2.0f / 60.0f, 2);
		TestPhysicsActivationDeactivationImpl(ref c2);

		PhysicsTestContext c4 = new(4.0f / 60.0f, 4);
		TestPhysicsActivationDeactivationImpl(ref c4);
	}

	// A test that checks that a row of penetrating boxes will all activate and handle collision in 1 frame so that active bodies cannot tunnel through inactive bodies
	private static void TestPhysicsActivateDuringStepImpl(ref PhysicsTestContext context, bool reverseCreate)
	{
		float penetrationSlop = context.GetSystem().GetPhysicsSettings().mPenetrationSlop;
		int numBodies = 10;
		float boxExtent = 0.5f;

		PhysicsSystem system = context.GetSystem();
		BodyInterface bi = context.GetBodyInterface();

		LoggingBodyActivationListener activationListener = new();
		system.SetBodyActivationListener(activationListener);

		LoggingContactListener contactListener = new();
		system.SetContactListener(contactListener);

		// Create a row of penetrating boxes. Since some of the algorithms rely on body index, we create them normally and reversed to test both cases
		BodyIDVector bodyIds = new();
		if (reverseCreate)
			for (int i = numBodies - 1; i >= 0; --i)
				bodyIds.Insert(0, context.CreateBox(new RVec3(i * (2.0f * boxExtent - penetrationSlop), 0, 0), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, Vec3.sReplicate(boxExtent), EActivation.DontActivate).GetID());
		else
			for (int i = 0; i < numBodies; ++i)
				bodyIds.Add(context.CreateBox(new RVec3(i * (2.0f * boxExtent - penetrationSlop), 0, 0), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, Vec3.sReplicate(0.5f), EActivation.DontActivate).GetID());

		// Test that nothing is active yet
		CHECK(activationListener.GetEntryCount() == 0);
		CHECK(contactListener.GetEntryCount() == 0);
		foreach (BodyID id in bodyIds)
			CHECK(!bi.IsActive(id));

		// Activate the left most box and give it a velocity that is high enough to make it tunnel through the second box in a single step
		bi.SetLinearVelocity(bodyIds[0], new Vec3(500, 0, 0));

		// Test that only the left most box is active
		CHECK(activationListener.GetEntryCount() == 1);
		CHECK(contactListener.GetEntryCount() == 0);
		CHECK(bi.IsActive(bodyIds[0]));
		CHECK(activationListener.Contains(LoggingBodyActivationListener.EType.Activated, bodyIds[0]));
		for (int i = 1; i < numBodies; ++i)
			CHECK(!bi.IsActive(bodyIds[i]));
		activationListener.Clear();

		// Step the world
		context.SimulateSingleStep();

		// Other bodies should now be awake and each body should only collide with its neighbor
		CHECK(activationListener.GetEntryCount() == (size_t)(numBodies - 1));
		CHECK(contactListener.GetEntryCount() == (size_t)(2 * (numBodies - 1)));

		for (int i = 0; i < numBodies; ++i)
		{
			BodyID id = bodyIds[i];

			// Check body is active
			CHECK(bi.IsActive(id));

			// Check that body moved to the right
			CHECK(bi.GetPosition(id).GetX() > i * (2.0f * boxExtent - penetrationSlop));
		}

		for (int i = 1; i < numBodies; ++i)
		{
			BodyID id1 = bodyIds[i - 1];
			BodyID id2 = bodyIds[i];

			// Check that we received activation events for each body
			CHECK(activationListener.Contains(LoggingBodyActivationListener.EType.Activated, id2));

			// Check that we received a validate and an add for each body pair
			int validate = contactListener.Find(LoggingContactListener.EType.Validate, id1, id2);
			CHECK(validate >= 0);
			int add = contactListener.Find(LoggingContactListener.EType.Add, id1, id2);
			CHECK(add >= 0);
			CHECK(add > validate);

			// Check that bodies did not tunnel through each other
			CHECK(bi.GetPosition(id1).GetX() < bi.GetPosition(id2).GetX());
		}
	}

	[Fact]
	public void TestPhysicsActivateDuringStep()
	{
		PhysicsTestContext c = new();
		TestPhysicsActivateDuringStepImpl(ref c, false);

		PhysicsTestContext c2 = new();
		TestPhysicsActivateDuringStepImpl(ref c2, true);
	}

	[Fact]
	public void TestPhysicsBroadPhaseLayers()
	{
		PhysicsTestContext c = new();
		BodyInterface bi = c.GetBodyInterface();

		// Reduce slop
		PhysicsSettings settings = c.GetSystem().GetPhysicsSettings();
		settings.mPenetrationSlop = 0.0f;
		c.GetSystem().SetPhysicsSettings(settings);

		// Create static floor
		c.CreateFloor();

		// Create MOVING boxes
		Body moving1 = c.CreateBox(new RVec3(0, 1, 0), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, Vec3.sReplicate(0.5f), EActivation.Activate);
		Body moving2 = c.CreateBox(new RVec3(0, 2, 0), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, Vec3.sReplicate(0.5f), EActivation.Activate);

		// Create HQ_DEBRIS boxes
		Body hqDebris1 = c.CreateBox(new RVec3(0, 3, 0), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.HQ_DEBRIS, Vec3.sReplicate(0.5f), EActivation.Activate);
		Body hqDebris2 = c.CreateBox(new RVec3(0, 4, 0), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.HQ_DEBRIS, Vec3.sReplicate(0.5f), EActivation.Activate);

		// Create LQ_DEBRIS boxes
		Body lqDebris1 = c.CreateBox(new RVec3(0, 5, 0), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.LQ_DEBRIS, Vec3.sReplicate(0.5f), EActivation.Activate);
		Body lqDebris2 = c.CreateBox(new RVec3(0, 6, 0), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.LQ_DEBRIS, Vec3.sReplicate(0.5f), EActivation.Activate);

		// Check layers
		CHECK(moving1.GetObjectLayer() == Layers.MOVING);
		CHECK(moving2.GetObjectLayer() == Layers.MOVING);
		CHECK(hqDebris1.GetObjectLayer() == Layers.HQ_DEBRIS);
		CHECK(hqDebris2.GetObjectLayer() == Layers.HQ_DEBRIS);
		CHECK(lqDebris1.GetObjectLayer() == Layers.LQ_DEBRIS);
		CHECK(lqDebris2.GetObjectLayer() == Layers.LQ_DEBRIS);
		CHECK(moving1.GetBroadPhaseLayer() == BroadPhaseLayers.MOVING);
		CHECK(moving2.GetBroadPhaseLayer() == BroadPhaseLayers.MOVING);
		CHECK(hqDebris1.GetBroadPhaseLayer() == BroadPhaseLayers.MOVING);
		CHECK(hqDebris2.GetBroadPhaseLayer() == BroadPhaseLayers.MOVING);
		CHECK(lqDebris1.GetBroadPhaseLayer() == BroadPhaseLayers.LQ_DEBRIS);
		CHECK(lqDebris2.GetBroadPhaseLayer() == BroadPhaseLayers.LQ_DEBRIS);

		// Simulate the boxes falling
		c.Simulate(5.0f);

		// Everything should sleep
		CHECK_FALSE(moving1.IsActive());
		CHECK_FALSE(moving2.IsActive());
		CHECK_FALSE(hqDebris1.IsActive());
		CHECK_FALSE(hqDebris2.IsActive());
		CHECK_FALSE(lqDebris1.IsActive());
		CHECK_FALSE(lqDebris2.IsActive());

		// MOVING boxes should have stacked
		float slop = 0.02f;
		CHECK_APPROX_EQUAL(moving1.GetPosition(), new RVec3(0, 0.5f, 0), slop);
		CHECK_APPROX_EQUAL(moving2.GetPosition(), new RVec3(0, 1.5f, 0), slop);

		// HQ_DEBRIS boxes should have stacked on MOVING boxes but don't collide with each other
		CHECK_APPROX_EQUAL(hqDebris1.GetPosition(), new RVec3(0, 2.5f, 0), slop);
		CHECK_APPROX_EQUAL(hqDebris2.GetPosition(), new RVec3(0, 2.5f, 0), slop);

		// LQ_DEBRIS should have fallen through all but the floor
		CHECK_APPROX_EQUAL(lqDebris1.GetPosition(), new RVec3(0, 0.5f, 0), slop);
		CHECK_APPROX_EQUAL(lqDebris2.GetPosition(), new RVec3(0, 0.5f, 0), slop);

		// Now change HQ_DEBRIS to LQ_DEBRIS
		bi.SetObjectLayer(hqDebris1.GetID(), Layers.LQ_DEBRIS);
		bi.SetObjectLayer(hqDebris2.GetID(), Layers.LQ_DEBRIS);
		bi.ActivateBody(hqDebris1.GetID());
		bi.ActivateBody(hqDebris2.GetID());

		// Check layers
		CHECK(moving1.GetObjectLayer() == Layers.MOVING);
		CHECK(moving2.GetObjectLayer() == Layers.MOVING);
		CHECK(hqDebris1.GetObjectLayer() == Layers.LQ_DEBRIS);
		CHECK(hqDebris2.GetObjectLayer() == Layers.LQ_DEBRIS);
		CHECK(lqDebris1.GetObjectLayer() == Layers.LQ_DEBRIS);
		CHECK(lqDebris2.GetObjectLayer() == Layers.LQ_DEBRIS);
		CHECK(moving1.GetBroadPhaseLayer() == BroadPhaseLayers.MOVING);
		CHECK(moving2.GetBroadPhaseLayer() == BroadPhaseLayers.MOVING);
		CHECK(hqDebris1.GetBroadPhaseLayer() == BroadPhaseLayers.LQ_DEBRIS);
		CHECK(hqDebris2.GetBroadPhaseLayer() == BroadPhaseLayers.LQ_DEBRIS);
		CHECK(lqDebris1.GetBroadPhaseLayer() == BroadPhaseLayers.LQ_DEBRIS);
		CHECK(lqDebris2.GetBroadPhaseLayer() == BroadPhaseLayers.LQ_DEBRIS);

		// Simulate again
		c.Simulate(5.0f);

		// Everything should sleep
		CHECK_FALSE(moving1.IsActive());
		CHECK_FALSE(moving2.IsActive());
		CHECK_FALSE(hqDebris1.IsActive());
		CHECK_FALSE(hqDebris2.IsActive());
		CHECK_FALSE(lqDebris1.IsActive());
		CHECK_FALSE(lqDebris2.IsActive());

		// MOVING boxes should have stacked
		CHECK_APPROX_EQUAL(moving1.GetPosition(), new RVec3(0, 0.5f, 0), slop);
		CHECK_APPROX_EQUAL(moving2.GetPosition(), new RVec3(0, 1.5f, 0), slop);

		// HQ_DEBRIS (now LQ_DEBRIS) boxes have fallen through all but the floor
		CHECK_APPROX_EQUAL(hqDebris1.GetPosition(), new RVec3(0, 0.5f, 0), slop);
		CHECK_APPROX_EQUAL(hqDebris2.GetPosition(), new RVec3(0, 0.5f, 0), slop);

		// LQ_DEBRIS should have fallen through all but the floor
		CHECK_APPROX_EQUAL(lqDebris1.GetPosition(), new RVec3(0, 0.5f, 0), slop);
		CHECK_APPROX_EQUAL(lqDebris2.GetPosition(), new RVec3(0, 0.5f, 0), slop);

		// Now change MOVING to HQ_DEBRIS (this doesn't change the broadphase layer so avoids adding/removing bodies)
		bi.SetObjectLayer(moving1.GetID(), Layers.HQ_DEBRIS);
		bi.SetObjectLayer(moving2.GetID(), Layers.HQ_DEBRIS);
		bi.ActivateBody(moving1.GetID());
		bi.ActivateBody(moving2.GetID());

		// Check layers
		CHECK(moving1.GetObjectLayer() == Layers.HQ_DEBRIS);
		CHECK(moving2.GetObjectLayer() == Layers.HQ_DEBRIS);
		CHECK(hqDebris1.GetObjectLayer() == Layers.LQ_DEBRIS);
		CHECK(hqDebris2.GetObjectLayer() == Layers.LQ_DEBRIS);
		CHECK(lqDebris1.GetObjectLayer() == Layers.LQ_DEBRIS);
		CHECK(lqDebris2.GetObjectLayer() == Layers.LQ_DEBRIS);
		CHECK(moving1.GetBroadPhaseLayer() == BroadPhaseLayers.MOVING); // Broadphase layer didn't change
		CHECK(moving2.GetBroadPhaseLayer() == BroadPhaseLayers.MOVING);
		CHECK(hqDebris1.GetBroadPhaseLayer() == BroadPhaseLayers.LQ_DEBRIS);
		CHECK(hqDebris2.GetBroadPhaseLayer() == BroadPhaseLayers.LQ_DEBRIS);
		CHECK(lqDebris1.GetBroadPhaseLayer() == BroadPhaseLayers.LQ_DEBRIS);
		CHECK(lqDebris2.GetBroadPhaseLayer() == BroadPhaseLayers.LQ_DEBRIS);

		// Simulate again
		c.Simulate(5.0f);

		// Everything should sleep
		CHECK_FALSE(moving1.IsActive());
		CHECK_FALSE(moving2.IsActive());
		CHECK_FALSE(hqDebris1.IsActive());
		CHECK_FALSE(hqDebris2.IsActive());
		CHECK_FALSE(lqDebris1.IsActive());
		CHECK_FALSE(lqDebris2.IsActive());

		// MOVING boxes now also fall through
		CHECK_APPROX_EQUAL(moving1.GetPosition(), new RVec3(0, 0.5f, 0), slop);
		CHECK_APPROX_EQUAL(moving2.GetPosition(), new RVec3(0, 0.5f, 0), slop);

		// HQ_DEBRIS (now LQ_DEBRIS) boxes have fallen through all but the floor
		CHECK_APPROX_EQUAL(hqDebris1.GetPosition(), new RVec3(0, 0.5f, 0), slop);
		CHECK_APPROX_EQUAL(hqDebris2.GetPosition(), new RVec3(0, 0.5f, 0), slop);

		// LQ_DEBRIS should have fallen through all but the floor
		CHECK_APPROX_EQUAL(lqDebris1.GetPosition(), new RVec3(0, 0.5f, 0), slop);
		CHECK_APPROX_EQUAL(lqDebris2.GetPosition(), new RVec3(0, 0.5f, 0), slop);
	}

	[Fact]
	public void TestMultiplePhysicsSystems()
	{
		PhysicsTestContext c1 = new();
		c1.ZeroGravity();
		PhysicsTestContext c2 = new();
		c2.ZeroGravity();

		RVec3 box1Position = new(1.0f, 2.0f, 3.0f);
		Body box1 = c1.CreateBox(box1Position, Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, Vec3.sOne(), EActivation.Activate);

		RVec3 box2Position = new(4.0f, 5.0f, 6.0f);
		Body box2 = c2.CreateBox(box2Position, Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, Vec3.sOne(), EActivation.Activate);

		Vec3 box1Velocity = new(1.0f, 0, 0);
		Vec3 box2Velocity = new(2.0f, 0, 0);
		{
			// This tests if we can lock bodies from multiple physics systems (normally locking 2 bodies at the same time without using BodyLockMultiWrite would trigger an assert)
			using var lock1 = new BodyLockWrite(c1.GetSystem().GetBodyLockInterface(), box1.GetID());
			using var lock2 = new BodyLockWrite(c2.GetSystem().GetBodyLockInterface(), box2.GetID());

			CHECK(lock1.GetBody().GetPosition() == box1Position);
			CHECK(lock2.GetBody().GetPosition() == box2Position);

			lock1.GetBody().SetLinearVelocity(box1Velocity);
			lock2.GetBody().SetLinearVelocity(box2Velocity);
		}

		float time = 1.0f;
		c1.Simulate(time);
		c2.Simulate(time);

		{
			using var lock1 = new BodyLockRead(c1.GetSystem().GetBodyLockInterface(), box1.GetID());
			using var lock2 = new BodyLockRead(c2.GetSystem().GetBodyLockInterface(), box2.GetID());

			// Check that the bodies in the different systems updated correctly
			CHECK_APPROX_EQUAL(lock1.GetBody().GetPosition(), box1Position + box1Velocity * time, 1.0e-5f);
			CHECK_APPROX_EQUAL(lock2.GetBody().GetPosition(), box2Position + box2Velocity * time, 1.0e-5f);
		}
	}

	[Fact]
	public void TestOutOfBodies()
	{
		// Create a context with space for a single body
		PhysicsTestContext c = new(1.0f / 60.0f, 1, 0, 1);

		BodyInterface bi = c.GetBodyInterface();

		// First body
		Body b1 = bi.CreateBody(new BodyCreationSettings(new SphereShape(1.0f), RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING));
		CHECK(b1 != null);

		// Second body should fail
		Body b2 = bi.CreateBody(new BodyCreationSettings(new SphereShape(1.0f), RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING));
		CHECK(b2 == null);

		// Free first body
		bi.DestroyBody(b1.GetID());

		// Second body creation should succeed
		b2 = bi.CreateBody(new BodyCreationSettings(new SphereShape(1.0f), RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING));
		CHECK(b2 != null);

		// Clean up
		bi.DestroyBody(b2.GetID());
	}

	private static int sStackFullMsgs = 0;
	private static int sOtherMsgs = 0;
	private static void sStackFullTrace(string message)
	{
		if (message.Contains("Stack full", StringComparison.Ordinal))
			++sStackFullMsgs;
		else
			++sOtherMsgs;
	}

	[Fact]
	public void TestAddSingleBodies()
	{
		PhysicsTestContext c = new(1.0f / 60.0f, 1, 0);

		BodyInterface bi = c.GetBodyInterface();
		PhysicsSystem sys = c.GetSystem();

		int maxBodies = 128;

		// Add individual bodies in a way that will create an inefficient broad phase and will trigger a warning on query
		Shape sphere = new SphereShape(1.0f);
		bi.CreateAndAddBody(new BodyCreationSettings(sphere, RVec3.sZero(), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate); // Leave this body
		for (int repeat = 0; repeat < 10; ++repeat)
		{
			// Create cMaxBodies - 1 bodies
			BodyIDVector bodyIds = new();
			for (int i = 0; i < maxBodies - 1; ++i)
				bodyIds.Add(bi.CreateAndAddBody(new BodyCreationSettings(sphere, RVec3.sZero(), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate));

			// In all but the last iteration, remove the bodies again
			if (repeat < 9)
				foreach (BodyID id in bodyIds)
				{
					bi.DeactivateBody(id);
					bi.RemoveBody(id);
					bi.DestroyBody(id);
				}
		}

		// Override the trace function to count how many times we get a "Stack full" message
		TraceFunction oldTrace = Trace;
		sStackFullMsgs = 0;
		sOtherMsgs = 0;
		Trace = sStackFullTrace;

		// Cast a ray
		AllHitCollisionCollector<RayCastResult, CollisionCollectorTraitsCastRay> rayCollector = new();
		sys.GetNarrowPhaseQuery().CastRay(new RRayCast(new RVec3(-2, 0, 0), new Vec3(2, 0, 0)), new RayCastSettings(), rayCollector);

		// Find colliding pairs
		BodyIDVector activeBodies = new();
		sys.GetActiveBodies(EBodyType.RigidBody, ref activeBodies);
		AllHitCollisionCollector<BodyPair, CollisionCollectorTraitsCollideShape> bodyPairCollector = new();
		BodyPairCollector bodyPairCollectorBase = bodyPairCollector;
		((BroadPhase)sys.GetBroadPhaseQuery()).FindCollidingPairs(CollectionsMarshal.AsSpan(activeBodies), 0.0f, sys.GetObjectVsBroadPhaseLayerFilter(), sys.GetObjectLayerPairFilter(), ref bodyPairCollectorBase);

		// Restore the old trace function
		Trace = oldTrace;

		// Assert that we got a "Stack full" message when asserts are enabled
	#if JPH_ENABLE_ASSERTS
		CHECK(sStackFullMsgs == 1);
	#else
		CHECK(sStackFullMsgs == 0);
	#endif
		CHECK(sOtherMsgs == 0);

		// Assert that we hit all bodies
		CHECK(rayCollector.mHits.Count == maxBodies);
		CHECK(bodyPairCollector.mHits.Count == maxBodies * (maxBodies - 1) / 2);
	}

	[Fact]
	public void TestOutOfContactConstraints()
	{
		// Create a context with space for 8 constraints
		PhysicsTestContext c = new(1.0f / 60.0f, 1, 0, 1024, 4096, 8);

		c.CreateFloor();

		// The first 8 boxes should be fine
		for (int i = 0; i < 8; ++i)
			c.CreateBox(new RVec3((Real)3.0 * i, (Real)0.9, 0), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, Vec3.sOne(), EActivation.Activate);

		// Step
		EPhysicsUpdateError errors = c.SimulateSingleStep();
		CHECK(errors == EPhysicsUpdateError.None);

		// Adding one more box should introduce an error
		c.CreateBox(new RVec3((Real)24.0, (Real)0.9, 0), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, Vec3.sOne(), EActivation.Activate);

		// Step
		{
#if JPH_ENABLE_ASSERTS
			using var expectAssert = new ExpectAssert(1);
#endif
			errors = c.SimulateSingleStep();
		}
		CHECK((errors & EPhysicsUpdateError.ContactConstraintsFull) != EPhysicsUpdateError.None);
	}

	[Fact]
	public void TestFriction()
	{
		float frictionFloor = 0.9f;
		float frictionBox = 0.8f;
		float combinedFriction = Sqrt(frictionFloor * frictionBox);

		for (float angle = 0; angle < 360.0f; angle += 30.0f)
		{
			// Create a context with space for 8 constraints
			PhysicsTestContext c = new(1.0f / 60.0f, 1, 0, 1024, 4096, 8);

			// Create floor
			Body floor = c.CreateFloor();
			floor.SetFriction(frictionFloor);

			// Create box with a velocity that will make it slide over the floor (making sure it intersects a little bit initially)
			BodyCreationSettings boxSettings = new(new BoxShape(Vec3.sOne()), new RVec3(0, (Real)0.999, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
			boxSettings.mFriction = frictionBox;
			boxSettings.mLinearDamping = 0;
			boxSettings.mLinearVelocity = new Vec3(Sin(DegreesToRadians(angle)), 0, Cos(DegreesToRadians(angle))) * 20.0f;
			Body box = c.GetBodyInterface().CreateBody(boxSettings);
			c.GetBodyInterface().AddBody(box.GetID(), EActivation.Activate);

			// We know that the friction force equals the normal force times the friction coefficient
			float frictionAcceleration = combinedFriction * c.GetSystem().GetGravity().Length();

			// Simulate
			Vec3 velocity = boxSettings.mLinearVelocity;
			RVec3 position = boxSettings.mPosition;
			for (int i = 0; i < 60; ++i)
			{
				c.SimulateSingleStep();

				// Integrate our own simulation
				velocity -= velocity.Normalized() * frictionAcceleration * c.GetDeltaTime();
				position += velocity * c.GetDeltaTime();
			}

			// Note that the result is not very accurate so we need quite a high tolerance
			CHECK_APPROX_EQUAL(box.GetCenterOfMassPosition(), position, 1.0e-2f);
			CHECK_APPROX_EQUAL(box.GetRotation(), boxSettings.mRotation, 1.0e-2f);
			CHECK_APPROX_EQUAL(box.GetLinearVelocity(), velocity, 2.0e-2f);
			CHECK_APPROX_EQUAL(box.GetAngularVelocity(), Vec3.sZero(), 1.0e-2f);
		}
	}

	[Fact]
	public void TestAngularFriction()
	{
		float frictionFloor = 0.2f;
		float frictionBox = 0.3f;
		float combinedFriction = Sqrt(frictionFloor * frictionBox);

		// Create a context with space for 8 constraints
		PhysicsTestContext c = new(1.0f / 60.0f, 1, 0, 1024, 4096, 8);

		// Create floor
		Body floor = c.CreateFloor();
		floor.SetFriction(frictionFloor);

		// Create box with an angular velocity that will make it rotate on the floor (making sure it intersects a little bit initially)
		RVec3 initialPosition = new(10, (Real)0.999, 10);
		BodyCreationSettings boxSettings = new(new BoxShape(Vec3.sOne()), initialPosition, Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
		boxSettings.mFriction = frictionBox;
		boxSettings.mAngularDamping = 0;
		boxSettings.mAngularVelocity = new Vec3(0, 10, 0);
		Body box = c.GetBodyInterface().CreateBody(boxSettings);
		c.GetBodyInterface().AddBody(box.GetID(), EActivation.Activate);

		// Force that the box exerts on the floor
		float contactForce = c.GetSystem().GetGravity().Length() / box.GetMotionProperties().GetInverseMass();

		// Assuming we apply friction at each contact point (the corners of the box). The angular friction torque will be this:
		float distanceToContactPoint = Sqrt(2.0f);
		float frictionTorque = combinedFriction * distanceToContactPoint * contactForce;

		// And then we can calculate the acceleration
		Vec3 frictionAngularAcceleration = new(0, box.GetInverseInertia()[2, 2] * frictionTorque, 0);

		// Simulate
		Vec3 angularVelocity = boxSettings.mAngularVelocity;
		Quat rotation = boxSettings.mRotation;
		for (int i = 0; i < 60; ++i)
		{
			c.SimulateSingleStep();

			// Integrate our own simulation
			angularVelocity -= frictionAngularAcceleration * c.GetDeltaTime();
			float angularVelocityLen = angularVelocity.Length();
			rotation = (Quat.sRotation(angularVelocity / angularVelocityLen, angularVelocityLen * c.GetDeltaTime()) * rotation).Normalized();
		}

		CHECK(angularVelocity.GetY() >= 0.0f); // Check that we are slowing down but haven't reversed direction yet
		CHECK(angularVelocity.GetY() < 5.0f); // Check that we lost significant speed

		// Note that the result is not very accurate so we need quite a high tolerance
		CHECK_APPROX_EQUAL(box.GetCenterOfMassPosition(), initialPosition, 1.0e-4f);
		CHECK_APPROX_EQUAL(box.GetRotation(), rotation, 2.0e-3f);
		CHECK_APPROX_EQUAL(box.GetLinearVelocity(), Vec3.sZero(), 4.0e-4f);
		CHECK_APPROX_EQUAL(box.GetAngularVelocity(), angularVelocity, 5.0e-3f);
	}

	// This test checks friction vs speculative contact points. A ball bouncing on the floor will have speculative contact points.
	// These speculative contact points should not be applied to a point outside the shape.
	[Fact]
	public void TestFrictionVsSpeculativeContactPoint()
	{
		PhysicsTestContext c = new();
		BodyInterface bi = c.GetBodyInterface();

		// Create floor
		Body floor = c.CreateFloor();
		floor.SetRestitution(0.8f);
		floor.SetFriction(0.5f);

		// Create a sphere rolling over the floor
		float radius = 0.1f;
		float v0 = 2.0f;
		BodyCreationSettings bcs = new(new SphereShape(radius), new RVec3(0, radius, 1), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
		bcs.mRestitution = 0.8f;
		bcs.mFriction = 0.5f;
		bcs.mLinearVelocity = new Vec3(v0, 0, 0);
		bcs.mLinearDamping = 0.0f;
		bcs.mAngularDamping = 0.0f;
		BodyID id1 = bi.CreateAndAddBody(bcs, EActivation.Activate);

		// Create a sphere initially bouncing on the floor and eventually rolling over the floor
		bcs.mPosition = new RVec3(0, 1.35f, -1.0f);
		BodyID id2 = bi.CreateAndAddBody(bcs, EActivation.Activate);

		c.Simulate(5.0f);

		// Assuming the sphere will eventually roll without slipping so that w1 = v1 / r
		// and that the impulse at the friction point will lead to this through I * w1 = m * r * (v0 - v1)
		// with I = 2 / 5 * m * r^2 (inertia of a solid sphere) this leads to
		// 2 / 5 * m * r^2 * w1 = m * r * (v0 - v1)
		// 2 / 5 * r * w1 = v0 - v1
		// 2 / 5 * v1 = v0 - v1
		// v1 = 5 / 7 * v0
		float expectedV1 = (5.0f / 7.0f) * v0;
		float expectedW1 = expectedV1 / radius;

		// Test that both spheres have reached this velocity after some time
		Vec3 v1 = new(), w1 = new(), v2 = new(), w2 = new();
		bi.GetLinearAndAngularVelocity(id1, out v1, out w1);
		bi.GetLinearAndAngularVelocity(id2, out v2, out w2);
		CHECK_APPROX_EQUAL(v1, new Vec3(expectedV1, 0, 0), 2.0e-4f * expectedV1); // 0.02% error
		CHECK_APPROX_EQUAL(w1, new Vec3(0, 0, -expectedW1), 2.0e-4f * expectedW1);
		CHECK_APPROX_EQUAL(v2, new Vec3(expectedV1, 0, 0), 2.0e-4f * expectedV1);
		CHECK_APPROX_EQUAL(w2, new Vec3(0, 0, -expectedW1), 2.0e-4f * expectedW1);
	}

	[Fact]
	public void TestAllowedDOFs()
	{
		for (uint allowedDofs = 1; allowedDofs <= 0b111111; ++allowedDofs)
		{
			// Create a context
			PhysicsTestContext c = new();
			c.ZeroGravity();

			// Create box
			RVec3 initialPosition = new(1, 2, 3);
			Quat initialRotation = Quat.sRotation(Vec3.sReplicate(Sqrt(1.0f / 3.0f)), DegreesToRadians(20.0f));
			ShapeRefC boxShape = new BoxShape(new Vec3(0.3f, 0.5f, 0.7f));
			BodyCreationSettings boxSettings = new(boxShape, initialPosition, initialRotation, EMotionType.Dynamic, Layers.MOVING);
			boxSettings.mLinearDamping = 0;
			boxSettings.mAngularDamping = 0;
			boxSettings.mAllowedDOFs = (EAllowedDOFs)allowedDofs;
			Body box = c.GetBodyInterface().CreateBody(boxSettings);
			c.GetBodyInterface().AddBody(box.GetID(), EActivation.Activate);

			// Apply a force and torque in 3D
			Vec3 force = new(100000, 110000, 120000);
			box.AddForce(force);
			Vec3 torque = new(13000, 14000, 15000);
			box.AddTorque(torque);

			// Simulate
			c.SimulateSingleStep();

			// Cancel components that should not be allowed by the allowed DOFs
			Vec3 linearLock = Vec3.sOne(), angularLock = Vec3.sOne();
			for (uint axis = 0; axis < 3; ++axis)
			{
				if ((allowedDofs & (uint)(1 << (int)axis)) == 0)
					linearLock.SetComponent(axis, 0.0f);

				if ((allowedDofs & (uint)(0b1000 << (int)axis)) == 0)
					angularLock.SetComponent(axis, 0.0f);
			}

			// Check resulting linear velocity
			MassProperties mp = boxShape.GetMassProperties();
			Vec3 expectedLinearVelocity = linearLock * (force / mp.mMass * c.GetDeltaTime());
			CHECK((linearLock == Vec3.sZero() || expectedLinearVelocity.Length() > 1.0f)); // Just to check that we applied a high enough force
			CHECK_APPROX_EQUAL(box.GetLinearVelocity(), expectedLinearVelocity);
			RVec3 expectedPosition = initialPosition + expectedLinearVelocity * c.GetDeltaTime();
			CHECK_APPROX_EQUAL(box.GetPosition(), expectedPosition);

			// Check resulting angular velocity
			Mat44 invInertia = Mat44.sRotation(initialRotation) * mp.mInertia.Inversed3x3() * Mat44.sRotation(initialRotation.Conjugated());
			invInertia = Mat44.sScale(angularLock) * invInertia * Mat44.sScale(angularLock); // Clear row and column for locked axes
			Vec3 expectedAngularVelocity = invInertia * torque * c.GetDeltaTime();
			CHECK((angularLock == Vec3.sZero() || expectedAngularVelocity.Length() > 1.0f)); // Just to check that we applied a high enough torque
			CHECK_APPROX_EQUAL(box.GetAngularVelocity(), expectedAngularVelocity);
			float expectedAngularVelocityLen = expectedAngularVelocity.Length();
			Quat expectedRotation = expectedAngularVelocityLen > 0.0f? Quat.sRotation(expectedAngularVelocity / expectedAngularVelocityLen, expectedAngularVelocityLen * c.GetDeltaTime()) * initialRotation : initialRotation;
			CHECK_APPROX_EQUAL(box.GetRotation(), expectedRotation);
		}
	}

	[Fact]
	public void TestAllowedDOFsVsCollision()
	{
		PhysicsTestContext c = new();
		Body floor = c.CreateFloor();
		floor.SetFriction(1.0f);

		LoggingContactListener contactListener = new();
		c.GetSystem().SetContactListener(contactListener);

		// Create box that can only rotate around Y that intersects with the floor
		RVec3 initialPosition = new(0, 0.99f, 0);
		BodyCreationSettings boxSettings = new(new BoxShape(Vec3.sOne()), initialPosition, Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
		boxSettings.mAllowedDOFs = EAllowedDOFs.RotationY;
		boxSettings.mAngularDamping = 0.0f; // No damping to make the calculation for expected angular velocity simple
		boxSettings.mOverrideMassProperties = EOverrideMassProperties.CalculateInertia;
		boxSettings.mMassPropertiesOverride.mMass = 1.0f;
		boxSettings.mFriction = 1.0f; // High friction so that if the collision is processed, we'll slow down the rotation
		Body body = c.GetBodyInterface().CreateBody(boxSettings);
		c.GetBodyInterface().AddBody(body.GetID(), EActivation.Activate);

		// Make the box rotate around Y
		Vec3 torque = new(0, 100.0f, 0);
		body.AddTorque(torque);

		// Simulate a step, this will make the box collide with the floor but should not result in the floor stopping the body
		// but will cause the effective mass of the contact to become infinite so is a test if we are properly ignoring the contact in this case
		c.SimulateSingleStep();

		// Check that we did detect the collision
		CHECK(contactListener.Contains(LoggingContactListener.EType.Add, floor.GetID(), body.GetID()));

		// Check that we have the correct angular velocity
		Vec3 expectedAngularVelocity = torque * c.GetDeltaTime() * body.GetInverseInertia()[1, 1];
		CHECK_APPROX_EQUAL(body.GetAngularVelocity(), expectedAngularVelocity);
		CHECK(body.GetLinearVelocity() == Vec3.sZero());
		CHECK(body.GetPosition() == initialPosition);
	}

	[Fact]
	public void TestAllowedDOFsVsSmallRotation()
	{
		PhysicsTestContext c = new();
		Body floor = c.CreateFloor();
		floor.SetFriction(1.0f);

		float penetrationSlop = c.GetSystem().GetPhysicsSettings().mPenetrationSlop;
		RVec3 initialPos = new(0, (Real)0.5 - penetrationSlop, 0);

		// Introduce a slight rotation around the X axis (which has been frozen by EAllowedDOFs).
		// This creates a very tiny (denormalized float) effective mass for the angular friction component.
		// Inverting this effective mass will make it INF and cause a FP exception if not handled properly.
		BodyCreationSettings bcs = new(new BoxShape(Vec3.sReplicate(0.5f)), initialPos, new Quat(1.0e-20f, 0, 0, 1.0f), EMotionType.Dynamic, Layers.MOVING);
		bcs.mAllowedDOFs = EAllowedDOFs.Plane2D;
		bcs.mLinearVelocity = new Vec3(0, -1, 0);
		bcs.mFriction = 1.0f;
		BodyID id = c.GetBodyInterface().CreateAndAddBody(bcs, EActivation.Activate);

		c.SimulateSingleStep();

		// Check not moved
		CHECK_APPROX_EQUAL(c.GetBodyInterface().GetPosition(id), initialPos, 1.0e-5f);
		CHECK_APPROX_EQUAL(c.GetBodyInterface().GetLinearVelocity(id), Vec3.sZero(), 1.0e-3f);
	}

	private class TestSelectiveStateSaveAndRestore_MyFilter : StateRecorderFilter
	{
		public bool ShouldSaveBody(in BodyID bodyID) => mIgnoreBodies.IndexOf(bodyID) == -1;

		public override bool ShouldSaveBody(Body body) => ShouldSaveBody(body.GetID());

		public override bool ShouldSaveContact(in BodyID body1, in BodyID body2) => ShouldSaveBody(body1) && ShouldSaveBody(body2);

		public List<BodyID> mIgnoreBodies = new();
	}

	[Fact]
	public void TestSelectiveStateSaveAndRestore()
	{
		for (int mode = 0; mode < 2; mode++)
		{
			PhysicsTestContext c = new();

			Vec3 gravity = c.GetSystem().GetGravity();
			Vec3 upsideDownGravity = -gravity;

			// Create the ground.
			Body ground = c.CreateFloor();

			// Create two sets of bodies that each overlap
			Body box1 = c.CreateBox(new RVec3(0, 1, 0), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, Vec3.sOne(), EActivation.Activate);
			Body sphere1 = c.CreateSphere(new RVec3(0, 1, 0.1f), 1.0f, EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, EActivation.Activate);

			Body box2 = c.CreateBox(new RVec3(5, 1, 0), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, Vec3.sOne(), EActivation.Activate);
			Body sphere2 = c.CreateSphere(new RVec3(5, 1, 0.1f), 1.0f, EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, EActivation.Activate);

			// Store the absolute initial state, that will be used for the final test.
			StateRecorderImpl absoluteInitialState = new();
			c.GetSystem().SaveState(absoluteInitialState);

			EStateRecorderState stateToSave = EStateRecorderState.All;
			TestSelectiveStateSaveAndRestore_MyFilter filter = new();
			if (mode == 1)
			{
				// Don't save the global state
				stateToSave = EStateRecorderState.All ^ EStateRecorderState.Global;

				// Don't save some bodies
				filter.mIgnoreBodies.Add(ground.GetID());
				filter.mIgnoreBodies.Add(box2.GetID());
				filter.mIgnoreBodies.Add(sphere2.GetID());
			}

			// Store the initial transform.
			RMat44 initialBox1Transform = box1.GetWorldTransform();
			RMat44 initialSphere1Transform = sphere1.GetWorldTransform();
			RMat44 initialBox2Transform = box2.GetWorldTransform();
			RMat44 initialSphere2Transform = sphere2.GetWorldTransform();

			// Save partial state
			StateRecorderImpl initialState = new();
			c.GetSystem().SaveState(initialState, stateToSave, filter);

			// Simulate for 2 seconds
			c.Simulate(2.0f);

			// The bodies should have moved and come to rest
			RMat44 intermediateBox1Transform = box1.GetWorldTransform();
			RMat44 intermediateSphere1Transform = sphere1.GetWorldTransform();
			RMat44 intermediateBox2Transform = box2.GetWorldTransform();
			RMat44 intermediateSphere2Transform = sphere2.GetWorldTransform();
			CHECK(intermediateBox1Transform != initialBox1Transform);
			CHECK(intermediateSphere1Transform != initialSphere1Transform);
			CHECK(intermediateBox2Transform != initialBox2Transform);
			CHECK(intermediateSphere2Transform != initialSphere2Transform);
			CHECK(!box1.IsActive());
			CHECK(!sphere1.IsActive());
			CHECK(!box2.IsActive());
			CHECK(!sphere2.IsActive());

			// Save the intermediate state.
			StateRecorderImpl intermediateState = new();
			c.GetSystem().SaveState(intermediateState, stateToSave, filter);

			// Change the gravity.
			c.GetSystem().SetGravity(upsideDownGravity);

			// Restore the initial state.
			c.GetSystem().RestoreState(initialState);

			// Make sure the state is properly set back to the initial state.
			CHECK(box1.GetWorldTransform() == initialBox1Transform);
			CHECK(sphere1.GetWorldTransform() == initialSphere1Transform);
			CHECK(box1.IsActive());
			CHECK(sphere1.IsActive());
			if (mode == 0)
			{
				// Make sure the gravity is restored.
				CHECK(c.GetSystem().GetGravity() == gravity);

				// The second set of bodies should have been restored as well
				CHECK(box2.GetWorldTransform() == initialBox2Transform);
				CHECK(sphere2.GetWorldTransform() == initialSphere2Transform);
				CHECK(box2.IsActive());
				CHECK(sphere2.IsActive());
			}
			else
			{
				// Make sure the gravity is NOT restored.
				CHECK(c.GetSystem().GetGravity() == upsideDownGravity);
				c.GetSystem().SetGravity(gravity);

				// The second set of bodies should NOT have been restored
				CHECK(box2.GetWorldTransform() == intermediateBox2Transform);
				CHECK(sphere2.GetWorldTransform() == intermediateSphere2Transform);
				CHECK(!box2.IsActive());
				CHECK(!sphere2.IsActive());

				// Apply a velocity to the second set of bodies to make sure they are active again
				c.GetBodyInterface().SetLinearVelocity(box2.GetID(), new Vec3(0, 0, 0.1f));
				c.GetBodyInterface().SetLinearVelocity(sphere2.GetID(), new Vec3(0, 0, 0.1f));
			}

			// Simulate for 2 seconds - again
			c.Simulate(2.0f);

			// The first set of bodies have been saved and should have returned to the same positions again
			CHECK(box1.GetWorldTransform() == intermediateBox1Transform);
			CHECK(sphere1.GetWorldTransform() == intermediateSphere1Transform);
			CHECK(!box1.IsActive());
			CHECK(!sphere1.IsActive());
			if (mode == 0)
			{
				// The second set of bodies have been saved and should have returned to the same positions again
				CHECK(box2.GetWorldTransform() == intermediateBox2Transform);
				CHECK(sphere2.GetWorldTransform() == intermediateSphere2Transform);
				CHECK(!box2.IsActive());
				CHECK(!sphere2.IsActive());
			}
			else
			{
				// The second set of bodies have not been saved and should have moved on
				CHECK(box2.GetWorldTransform() != intermediateBox2Transform);
				CHECK(sphere2.GetWorldTransform() != intermediateSphere2Transform);
				CHECK(!box2.IsActive());
				CHECK(sphere2.IsActive()); // The sphere keeps rolling
			}

			// Save the final state
			StateRecorderImpl finalState = new();
			c.GetSystem().SaveState(finalState, stateToSave, filter);

			// Compare the states to make sure they are the same
			CHECK(finalState.IsEqual(intermediateState));

			// Now restore the absolute initial state and make sure all the
			// bodies are being active and ready to be processed again
			c.GetSystem().RestoreState(absoluteInitialState);

			CHECK(box1.GetWorldTransform() == initialBox1Transform);
			CHECK(sphere1.GetWorldTransform() == initialSphere1Transform);
			CHECK(box2.GetWorldTransform() == initialBox2Transform);
			CHECK(sphere2.GetWorldTransform() == initialSphere2Transform);
			CHECK(box1.IsActive());
			CHECK(sphere1.IsActive());
			CHECK(box2.IsActive());
			CHECK(sphere2.IsActive());

			// Save the state of a single body
			StateRecorderImpl singleBody = new();
			c.GetSystem().SaveBodyState(box2, singleBody);

			// Simulate for 2 seconds - again
			c.Simulate(2.0f);

			// We should have reached the same state as before
			CHECK(box1.GetWorldTransform() == intermediateBox1Transform);
			CHECK(sphere1.GetWorldTransform() == intermediateSphere1Transform);
			CHECK(box2.GetWorldTransform() == intermediateBox2Transform);
			CHECK(sphere2.GetWorldTransform() == intermediateSphere2Transform);
			CHECK(!box1.IsActive());
			CHECK(!sphere1.IsActive());
			CHECK(!box2.IsActive());
			CHECK(!sphere2.IsActive());

			// Restore the single body
			c.GetSystem().RestoreBodyState(box2, singleBody);

			// Only that body should have been restored
			CHECK(box1.GetWorldTransform() == intermediateBox1Transform);
			CHECK(sphere1.GetWorldTransform() == intermediateSphere1Transform);
			CHECK(box2.GetWorldTransform() == initialBox2Transform);
			CHECK(sphere2.GetWorldTransform() == intermediateSphere2Transform);
			CHECK(!box1.IsActive());
			CHECK(!sphere1.IsActive());
			CHECK(box2.IsActive());
			CHECK(!sphere2.IsActive());
		}
	}

	private class TestMultiPartRestoreState_MyFilter : StateRecorderFilter
	{
		public TestMultiPartRestoreState_MyFilter(List<BodyID> storedBodies) { mStoredBodies = storedBodies; }
		public static implicit operator TestMultiPartRestoreState_MyFilter(List<BodyID> v) => new(v);

		public bool ShouldSaveBody(in BodyID bodyID) => mStoredBodies.IndexOf(bodyID) != -1;

		public override bool ShouldSaveBody(Body body)
		{
			if (ShouldSaveBody(body.GetID()))
			{
				++mNumBodies;
				return true;
			}
			return false;
		}

		public override bool ShouldSaveContact(in BodyID body1, in BodyID body2)
		{
			if (ShouldSaveBody(body1) || ShouldSaveBody(body2))
			{
				++mNumContacts;
				return true;
			}
			return false;
		}

		public List<BodyID> mStoredBodies;
		public int mNumBodies = 0;
		public int mNumContacts = 0;
	}

	[Fact]
	public void TestMultiPartRestoreState()
	{
		PhysicsTestContext c = new();
		c.CreateFloor();

		// Create 1st set of moving bodies
		int numMoving1 = 10;
		List<BodyID> moving1 = new();
		for (int i = 0; i < numMoving1; ++i)
			moving1.Add(c.CreateSphere(new RVec3(0, 2.0f + 2.0f * i, 0.01f * i), 1.0f, EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, EActivation.Activate).GetID());

		// Create 2nd set of moving bodies, note that although the bodies overlap with the 1st set, they don't collide because of their layer.
		// We need to create disjoint sets for restoring in parts to work.
		int numMoving2 = 12;
		List<BodyID> moving2 = new();
		for (int i = 0; i < numMoving2; ++i)
			moving2.Add(c.CreateSphere(new RVec3(1.0f, 2.0f + 2.0f * i, 0.01f * i), 1.0f, EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING2, EActivation.Activate).GetID());

		// Simulate for a short while to get some contacts
		c.Simulate(2.0f);

		// Save full snapshot
		StateRecorderImpl initialState = new();
		c.GetSystem().SaveState(initialState);

		// Save everything relating to 1st set of bodies
		TestMultiPartRestoreState_MyFilter filter1 = new(moving1);
		StateRecorderImpl state1 = new();
		c.GetSystem().SaveState(state1, EStateRecorderState.All, filter1);
		CHECK(filter1.mNumBodies == numMoving1);
		CHECK(filter1.mNumContacts > numMoving1 / 2); // Many bodies should be in contact now, if not we're not testing contact restoring
		CHECK(state1.GetDataSize() < initialState.GetDataSize()); // Should be smaller than the full state

		// Save everything relating to 2nd set of bodies
		TestMultiPartRestoreState_MyFilter filter2 = new(moving2);
		StateRecorderImpl state2 = new();
		c.GetSystem().SaveState(state2, EStateRecorderState.Bodies | EStateRecorderState.Contacts, filter2);
		CHECK(filter2.mNumBodies == numMoving2);
		CHECK(filter2.mNumContacts > numMoving2 / 2);
		CHECK(state2.GetDataSize() < initialState.GetDataSize());

		// Simulate for 2 seconds
		c.Simulate(2.0f);

		// Save result
		StateRecorderImpl finalState = new();
		c.GetSystem().SaveState(finalState);

		// Restore the initial state in parts
		state1.SetIsLastPart(false);
		c.GetSystem().RestoreState(state1);
		c.GetSystem().RestoreState(state2);

		// Verify we're back to the first state
		StateRecorderImpl verify1 = new();
		c.GetSystem().SaveState(verify1);
		CHECK(initialState.IsEqual(verify1));

		// Simulate for 2 seconds again
		c.Simulate(2.0f);

		// Check we end up in the final state again
		StateRecorderImpl verify2 = new();
		c.GetSystem().SaveState(verify2);
		CHECK(finalState.IsEqual(verify2));
	}

	// This tests that when switching UseManifoldReduction on/off we get the correct contact callbacks
	[Fact]
	public void TestSwitchUseManifoldReduction()
	{
		PhysicsTestContext c = new();

		// Install listener
		LoggingContactListener contactListener = new();
		c.GetSystem().SetContactListener(contactListener);

		// Create floor
		Body floor = c.CreateFloor();

		// Create a compound with 4 boxes
		BoxShape boxShape = new(Vec3.sReplicate(2));
		StaticCompoundShapeSettings shapeSettings = new();
		shapeSettings.AddShape(new Vec3(5, 0, 0), Quat.sIdentity(), boxShape);
		shapeSettings.AddShape(new Vec3(-5, 0, 0), Quat.sIdentity(), boxShape);
		shapeSettings.AddShape(new Vec3(0, 0, 5), Quat.sIdentity(), boxShape);
		shapeSettings.AddShape(new Vec3(0, 0, -5), Quat.sIdentity(), boxShape);
		StaticCompoundShape compoundShape = (StaticCompoundShape)shapeSettings.Create().Get();
		SubShapeID[] subShapeIds = {
			compoundShape.GetSubShapeIDFromIndex(0, new SubShapeIDCreator()).GetID(),
			compoundShape.GetSubShapeIDFromIndex(1, new SubShapeIDCreator()).GetID(),
			compoundShape.GetSubShapeIDFromIndex(2, new SubShapeIDCreator()).GetID(),
			compoundShape.GetSubShapeIDFromIndex(3, new SubShapeIDCreator()).GetID()
		};

		// Embed body a little bit into the floor so we immediately get contact callbacks
		BodyCreationSettings bodySettings = new(compoundShape, new RVec3(0, (Real)1.99, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
		bodySettings.mUseManifoldReduction = true;
		BodyID bodyId = c.GetBodyInterface().CreateAndAddBody(bodySettings, EActivation.Activate);

		// Trigger contact callbacks
		c.SimulateSingleStep();

		// Since manifold reduction is on and the contacts will be coplanar we should only get 1 contact with the floor
		// Note that which sub shape ID we get is deterministic but not guaranteed to be a particular value, sub_shape_ids[3] is the one it currently returns!!
		CHECK(contactListener.GetEntryCount() == 5); // 4x validate + 1x add
		CHECK(contactListener.Contains(LoggingContactListener.EType.Add, floor.GetID(), new SubShapeID(), bodyId, subShapeIds[3]));
		contactListener.Clear();

		// Now disable manifold reduction
		c.GetBodyInterface().SetUseManifoldReduction(bodyId, false);

		// Trigger contact callbacks
		c.SimulateSingleStep();

		// Now manifold reduction is off so we should get collisions with each of the sub shapes
		CHECK(contactListener.GetEntryCount() == 8); // 4x validate + 1x persist + 3x add
		CHECK(contactListener.Contains(LoggingContactListener.EType.Persist, floor.GetID(), new SubShapeID(), bodyId, subShapeIds[3]));
		CHECK(contactListener.Contains(LoggingContactListener.EType.Add, floor.GetID(), new SubShapeID(), bodyId, subShapeIds[0]));
		CHECK(contactListener.Contains(LoggingContactListener.EType.Add, floor.GetID(), new SubShapeID(), bodyId, subShapeIds[1]));
		CHECK(contactListener.Contains(LoggingContactListener.EType.Add, floor.GetID(), new SubShapeID(), bodyId, subShapeIds[2]));
		contactListener.Clear();

		// Now enable manifold reduction again
		c.GetBodyInterface().SetUseManifoldReduction(bodyId, true);

		// Trigger contact callbacks
		c.SimulateSingleStep();

		// We should be back to the first state now where we only have 1 contact
		CHECK(contactListener.GetEntryCount() == 8); // 4x validate + 1x persist + 3x remove
		CHECK(contactListener.Contains(LoggingContactListener.EType.Persist, floor.GetID(), new SubShapeID(), bodyId, subShapeIds[3]));
		CHECK(contactListener.Contains(LoggingContactListener.EType.Remove, floor.GetID(), new SubShapeID(), bodyId, subShapeIds[0]));
		CHECK(contactListener.Contains(LoggingContactListener.EType.Remove, floor.GetID(), new SubShapeID(), bodyId, subShapeIds[1]));
		CHECK(contactListener.Contains(LoggingContactListener.EType.Remove, floor.GetID(), new SubShapeID(), bodyId, subShapeIds[2]));
	}

	// This tests that we don't run out of nodes if we keep adding removing bodies when using OptimizeBroadPhase
	[Fact]
	public void TestOptimizeBroadPhase()
	{
		uint maxBodies = 128;
		PhysicsTestContext c = new(1.0f / 60.0f, 1, 0, maxBodies);
		BodyInterface bi = c.GetBodyInterface();

		// Create max number of bodies
		BodyIDVector bodies = new();
		BodyCreationSettings bcs = new(new SphereShape(1.0f), RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, Layers.MOVING);
		for (uint i = 0; i < maxBodies; ++i)
		{
			Body b = bi.CreateBody(bcs);
			CHECK(b != null);
			bodies.Add(b.GetID());
		}

		// Repeatedly add and remove bodies
		for (int i = 0; i < 10; ++i)
		{
			object addState = bi.AddBodiesPrepare(CollectionsMarshal.AsSpan(bodies));
			foreach (BodyID id in bodies)
				CHECK(!bi.IsAdded(id));
			bi.AddBodiesFinalize(CollectionsMarshal.AsSpan(bodies), addState, EActivation.DontActivate);
			foreach (BodyID id in bodies)
				CHECK(bi.IsAdded(id));

			bi.RemoveBodies(CollectionsMarshal.AsSpan(bodies));
			foreach (BodyID id in bodies)
				CHECK(!bi.IsAdded(id));

			// Optimize the broad phase to recycle quad tree nodes
			c.GetSystem().OptimizeBroadPhase();
		}
	}

	// Tests that colliding dynamic bodies are put in the same simulation island and that kinematic and static bodies are not
	[Fact]
	public void TestContactsVsSimulationIslands()
	{
		EMotionType[] motionTypes = { EMotionType.Static, EMotionType.Kinematic, EMotionType.Dynamic };
		foreach (EMotionType m1 in motionTypes)
			foreach (EMotionType m2 in motionTypes)
				foreach (EMotionType m3 in motionTypes)
				{
					// Create 3 boxes with different motion types that are all touching each other
					PhysicsTestContext c = new();
					Body b1 = c.CreateBox(new RVec3(0, 0, 0), Quat.sIdentity(), m1, EMotionQuality.Discrete, Layers.MOVING, Vec3.sOne(), EActivation.Activate);
					Body b2 = c.CreateBox(new RVec3(1.99f, 0, 0), Quat.sIdentity(), m2, EMotionQuality.Discrete, Layers.MOVING, Vec3.sOne(), EActivation.Activate);
					Body b3 = c.CreateBox(new RVec3(3.98f, 0, 0), Quat.sIdentity(), m3, EMotionQuality.Discrete, Layers.MOVING, Vec3.sOne(), EActivation.Activate);

					// Simulate a step to make sure we properly create simulation islands with different motion types in them
					c.SimulateSingleStep();

					var getIslandIndex = (Body body) => body.IsStatic() ? MotionProperties.cInactiveIndex : body.GetMotionProperties().GetIslandIndexInternal();

					uint32 islandIndex1 = getIslandIndex(b1);
					uint32 islandIndex2 = getIslandIndex(b2);
					uint32 islandIndex3 = getIslandIndex(b3);

					if (m1 == EMotionType.Dynamic && m2 == EMotionType.Dynamic)
					{
						// Two dynamic bodies should always be in the same island
						CHECK(islandIndex1 != MotionProperties.cInactiveIndex);
						CHECK(islandIndex1 == islandIndex2);
					}
					else if (m1 == EMotionType.Dynamic || m1 == EMotionType.Kinematic)
					{
						// A kinematic body or a dynamic body that is touching a kinematic/static body should be in an island of its own
						CHECK(islandIndex1 != MotionProperties.cInactiveIndex);
						CHECK(islandIndex1 != islandIndex2);
						CHECK(islandIndex1 != islandIndex3);
					}
					else
					{
						// Static bodies should not be in an island
						CHECK(islandIndex1 == MotionProperties.cInactiveIndex);
					}

					if (m3 == EMotionType.Dynamic && m2 == EMotionType.Dynamic)
					{
						// Two dynamic bodies should always be in the same island
						CHECK(islandIndex3 != MotionProperties.cInactiveIndex);
						CHECK(islandIndex2 == islandIndex3);
					}
					else if (m3 == EMotionType.Dynamic || m3 == EMotionType.Kinematic)
					{
						// A kinematic body or a dynamic body that is touching a kinematic/static body should be in an island of its own
						CHECK(islandIndex3 != MotionProperties.cInactiveIndex);
						CHECK(islandIndex3 != islandIndex2);
						CHECK(islandIndex3 != islandIndex1);
					}
					else
					{
						// Static bodies should not be in an island
						CHECK(islandIndex3 == MotionProperties.cInactiveIndex);
					}
				}
	}

	// Tests applying body creation settings after the body has been created
	[Fact]
	public void TestApplyBodyCreationSettings()
	{
		PhysicsTestContext c = new();

		LoggingContactListener contactListener = new();
		c.GetSystem().SetContactListener(contactListener);

		// Create box intersecting with the floor and take one step
		BodyID floorId = c.CreateFloor().GetID();
		Body box = c.CreateBox(new RVec3(0, (Real)0.99, 0), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, Vec3.sOne(), EActivation.Activate);
		BodyID boxId = box.GetID();
		c.SimulateSingleStep();

		// We should have a contact with the floor
		CHECK(contactListener.Contains(LoggingContactListener.EType.Add, floorId, new SubShapeID(), boxId, new SubShapeID()));
		contactListener.Clear();

		// Remove the body from the system
		BodyInterface bi = c.GetBodyInterface();
		bi.DeactivateBody(boxId);
		bi.RemoveBody(boxId);

		// Contact removals are not processed until the next step
		CHECK(contactListener.GetEntryCount() == 0);

		// Now change the body using ApplyBodyCreationSettings, use non default parameters for everything
		BodyCreationSettings bcs = new(new SphereShape(1.0f), new RVec3((Real)1.0, (Real)0.99, 0), Quat.sRotation(Vec3.sAxisX(), 0.1f), EMotionType.Kinematic, Layers.MOVING);
		bcs.mObjectLayer = Layers.MOVING2;
		bcs.mCollisionGroup = new CollisionGroup(new GroupFilterTable(10), 1, 2);
		bcs.mLinearVelocity = new Vec3(-0.1f, -0.2f, -0.3f);
		bcs.mAngularVelocity = new Vec3(0.1f, 0.2f, 0.3f);
		bcs.mUserData = 1234;
		bcs.mAllowDynamicOrKinematic = true;
		bcs.mIsSensor = true;
		bcs.mCollideKinematicVsNonDynamic = true;
		bcs.mUseManifoldReduction = false;
		bcs.mApplyGyroscopicForce = true;
		bcs.mMotionQuality = EMotionQuality.LinearCast;
		bcs.mEnhancedInternalEdgeRemoval = true;
		bcs.mAllowSleeping = false;
		bcs.mFriction = 0.3f;
		bcs.mRestitution = 0.4f;
		bcs.mLinearDamping = 0.01f;
		bcs.mAngularDamping = 0.02f;
		bcs.mMaxLinearVelocity = 100.0f;
		bcs.mMaxAngularVelocity = JPH_PI * 60.0f;
		bcs.mGravityFactor = 0.5f;
		bcs.mNumVelocityStepsOverride = 1;
		bcs.mNumPositionStepsOverride = 3;
		bcs.mOverrideMassProperties = EOverrideMassProperties.MassAndInertiaProvided;
		bcs.mMassPropertiesOverride.mMass = 4.0f;
		bcs.mMassPropertiesOverride.mInertia = Mat44.sScale(8.0f);
		box.ApplyBodyCreationSettings(bcs, c.GetSystem().GetBroadPhaseLayerInterface());

		// Check that the settings have been applied
		BodyCreationSettings bcsCheck = box.GetBodyCreationSettings();
		CHECK(bcsCheck == bcs);

		// Add the body back to the system
		bi.AddBody(boxId, EActivation.Activate);

		c.SimulateSingleStep();

		// We should still have a contact with the floor (we didn't invalidate the contact, so the system doesn't know we changed shape)
		CHECK(contactListener.Contains(LoggingContactListener.EType.Persist, floorId, new SubShapeID(), boxId, new SubShapeID()));
		contactListener.Clear();

		// Remove and destroy the body
		bi.DeactivateBody(boxId);
		bi.RemoveBody(boxId);
		bi.DestroyBody(boxId);

		c.SimulateSingleStep();

		// We should receive a contact removal event
		CHECK(contactListener.Contains(LoggingContactListener.EType.Remove, floorId, new SubShapeID(), boxId, new SubShapeID()));
		contactListener.Clear();
	}
}
