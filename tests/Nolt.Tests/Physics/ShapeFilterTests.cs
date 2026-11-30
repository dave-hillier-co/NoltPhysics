// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class ShapeFilterTests
{
	private class TestSimShapeFilter_Filter : SimShapeFilter
	{
		public override bool ShouldCollide(Body body1, Shape shape1, in SubShapeID subShapeIDOfShape1, Body body2, Shape shape2, in SubShapeID subShapeIDOfShape2)
		{
			// If the platform is colliding with the compound, filter out collisions where the shape has user data 1
			if (body1.GetID() == mPlatformID && body2.GetID() == mCompoundID)
				return shape2.GetUserData() != 1;
			else if (body1.GetID() == mCompoundID && body2.GetID() == mPlatformID)
				return shape1.GetUserData() != 1;
			return true;
		}

		public BodyID mPlatformID = new();
		public BodyID mCompoundID = new();
	}

	// Tests two spheres in one simulated body, one collides with a static platform, the other doesn't
	[Fact]
	public void TestSimShapeFilter()
	{
		// Test once per motion quality type
		for (int q = 0; q < 2; ++q)
		{
			PhysicsTestContext c = new();

			// Log contacts
			LoggingContactListener contactListener = new();
			c.GetSystem().SetContactListener(contactListener);

			// Install simulation shape filter
			TestSimShapeFilter_Filter shapeFilter = new();
			c.GetSystem().SetSimShapeFilter(shapeFilter);

			// Floor
			BodyID floorId = c.CreateFloor().GetID();

			// Platform
			BodyInterface bi = c.GetBodyInterface();
			shapeFilter.mPlatformID = bi.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(10, 0.5f, 10)), new RVec3(0, 3.5f, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

			// Compound shape that starts above platform
			Shape sphere = new SphereShape(0.5f);
			sphere.SetUserData(1); // Don't want sphere to collide with the platform
			Shape sphere2 = new SphereShape(0.5f);
			StaticCompoundShapeSettings compoundSettings = new();
			compoundSettings.AddShape(new Vec3(0, -2, 0), Quat.sIdentity(), sphere);
			compoundSettings.AddShape(new Vec3(0, 2, 0), Quat.sIdentity(), sphere2);
			StaticCompoundShape compound = (StaticCompoundShape)compoundSettings.Create().Get();
			BodyCreationSettings bcs = new(compound, new RVec3(0, 7, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
			if (q == 1)
			{
				// For the 2nd iteration activate CCD
				bcs.mMotionQuality = EMotionQuality.LinearCast;
				bcs.mLinearVelocity = new Vec3(0, -50, 0);
			}
			shapeFilter.mCompoundID = bi.CreateAndAddBody(bcs, EActivation.Activate);

			// Get sub shape IDs
			SubShapeID sphereId = compound.GetSubShapeIDFromIndex(0, new SubShapeIDCreator()).GetID();
			SubShapeID sphere2Id = compound.GetSubShapeIDFromIndex(1, new SubShapeIDCreator()).GetID();

			// Simulate for 2 seconds
			c.Simulate(2.0f);

			// The compound should now be resting with sphere on the platform and the sphere2 on the floor
			CHECK_APPROX_EQUAL(bi.GetPosition(shapeFilter.mCompoundID), new RVec3(0, 2.5f, 0), 1.01f * c.GetSystem().GetPhysicsSettings().mPenetrationSlop);
			CHECK_APPROX_EQUAL(bi.GetRotation(shapeFilter.mCompoundID), Quat.sIdentity());

			// Check that sphere2 collided with the platform but sphere did not
			CHECK(contactListener.Contains(LoggingContactListener.EType.Add, shapeFilter.mPlatformID, new SubShapeID(), shapeFilter.mCompoundID, sphere2Id));
			CHECK(!contactListener.Contains(LoggingContactListener.EType.Add, shapeFilter.mPlatformID, new SubShapeID(), shapeFilter.mCompoundID, sphereId));

			// Check that sphere2 didn't collide with the floor but that the sphere did
			CHECK(contactListener.Contains(LoggingContactListener.EType.Add, floorId, new SubShapeID(), shapeFilter.mCompoundID, sphereId));
			CHECK(!contactListener.Contains(LoggingContactListener.EType.Add, floorId, new SubShapeID(), shapeFilter.mCompoundID, sphere2Id));
		}
	}
}
