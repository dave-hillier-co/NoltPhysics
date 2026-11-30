// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class OffsetCenterOfMassShapeTests
{
	[Fact]
	public void TestAddAngularImpulseCOMZero()
	{
		PhysicsTestContext c = new();
		c.ZeroGravity();

		// Create box
		Vec3 halfExtent = new(0.5f, 1.0f, 1.5f);
		BoxShapeSettings box = new(halfExtent);
		// box.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)

		// Create body with COM offset 0
		OffsetCenterOfMassShapeSettings com = new(Vec3.sZero(), box);
		// com.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)
		Body body = c.CreateBody(com, RVec3.sZero(), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, EActivation.DontActivate);

		// Check mass and inertia calculated correctly
		float mass = (8.0f * halfExtent.GetX() * halfExtent.GetY() * halfExtent.GetZ()) * box.mDensity;
		CHECK_APPROX_EQUAL(body.GetMotionProperties().GetInverseMass(), 1.0f / mass);
		float inertiaY = mass / 12.0f * (Square(2.0f * halfExtent.GetX()) + Square(2.0f * halfExtent.GetZ())); // See: https://en.wikipedia.org/wiki/List_of_moments_of_inertia
		CHECK_APPROX_EQUAL(body.GetMotionProperties().GetInverseInertiaForRotation(Mat44.sIdentity())[1, 1], 1.0f / inertiaY);

		// Add impulse
		Vec3 impulse = new(0, 10000, 0);
		CHECK(!body.IsActive());
		c.GetBodyInterface().AddAngularImpulse(body.GetID(), impulse);
		CHECK(body.IsActive());

		// Check resulting velocity change
		// dv = I^-1 * L
		float deltaV = (1.0f / inertiaY) * impulse.GetY();
		CHECK_APPROX_EQUAL(body.GetLinearVelocity(), Vec3.sZero());
		CHECK_APPROX_EQUAL(body.GetAngularVelocity(), new Vec3(0, deltaV, 0));
	}

	[Fact]
	public void TestAddAngularImpulseCOMOffset()
	{
		PhysicsTestContext c = new();
		c.ZeroGravity();

		// Create box
		Vec3 halfExtent = new(0.5f, 1.0f, 1.5f);
		BoxShapeSettings box = new(halfExtent);
		// box.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)

		// Create body with COM offset
		Vec3 comOffset = new(5.0f, 0, 0);
		OffsetCenterOfMassShapeSettings com = new(comOffset, box);
		// com.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)
		Body body = c.CreateBody(com, RVec3.sZero(), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, EActivation.DontActivate);

		// Check mass and inertia calculated correctly
		float mass = (8.0f * halfExtent.GetX() * halfExtent.GetY() * halfExtent.GetZ()) * box.mDensity;
		CHECK_APPROX_EQUAL(body.GetMotionProperties().GetInverseMass(), 1.0f / mass);
		float inertiaY = mass / 12.0f * (Square(2.0f * halfExtent.GetX()) + Square(2.0f * halfExtent.GetZ())) + mass * Square(comOffset.GetX()); // See: https://en.wikipedia.org/wiki/List_of_moments_of_inertia & https://en.wikipedia.org/wiki/Parallel_axis_theorem
		CHECK_APPROX_EQUAL(body.GetMotionProperties().GetInverseInertiaForRotation(Mat44.sIdentity())[1, 1], 1.0f / inertiaY);

		// Add impulse
		Vec3 impulse = new(0, 10000, 0);
		CHECK(!body.IsActive());
		c.GetBodyInterface().AddAngularImpulse(body.GetID(), impulse);
		CHECK(body.IsActive());

		// Check resulting velocity change
		// dv = I^-1 * L
		float deltaV = (1.0f / inertiaY) * impulse.GetY();
		CHECK_APPROX_EQUAL(body.GetLinearVelocity(), Vec3.sZero());
		CHECK_APPROX_EQUAL(body.GetAngularVelocity(), new Vec3(0, deltaV, 0));
	}

	[Fact]
	public void TestAddTorqueCOMZero()
	{
		PhysicsTestContext c = new();
		c.ZeroGravity();

		// Create box
		Vec3 halfExtent = new(0.5f, 1.0f, 1.5f);
		BoxShapeSettings box = new(halfExtent);
		// box.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)

		// Create body with COM offset 0
		OffsetCenterOfMassShapeSettings com = new(Vec3.sZero(), box);
		// com.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)
		Body body = c.CreateBody(com, RVec3.sZero(), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, EActivation.DontActivate);

		// Check mass and inertia calculated correctly
		float mass = (8.0f * halfExtent.GetX() * halfExtent.GetY() * halfExtent.GetZ()) * box.mDensity;
		CHECK_APPROX_EQUAL(body.GetMotionProperties().GetInverseMass(), 1.0f / mass);
		float inertiaY = mass / 12.0f * (Square(2.0f * halfExtent.GetX()) + Square(2.0f * halfExtent.GetZ())); // See: https://en.wikipedia.org/wiki/List_of_moments_of_inertia
		CHECK_APPROX_EQUAL(body.GetMotionProperties().GetInverseInertiaForRotation(Mat44.sIdentity())[1, 1], 1.0f / inertiaY);

		// Add torque
		Vec3 torque = new(0, 100000, 0);
		CHECK(!body.IsActive());
		c.GetBodyInterface().AddTorque(body.GetID(), torque);
		CHECK(body.IsActive());
		CHECK(body.GetAngularVelocity() == Vec3.sZero()); // Angular velocity change should come after the next time step
		c.SimulateSingleStep();

		// Check resulting velocity change
		// dv = I^-1 * T * dt
		float deltaV = (1.0f / inertiaY) * torque.GetY() * c.GetDeltaTime();
		CHECK_APPROX_EQUAL(body.GetLinearVelocity(), Vec3.sZero());
		CHECK_APPROX_EQUAL(body.GetAngularVelocity(), new Vec3(0, deltaV, 0));
	}

	[Fact]
	public void TestAddTorqueCOMOffset()
	{
		PhysicsTestContext c = new();
		c.ZeroGravity();

		// Create box
		Vec3 halfExtent = new(0.5f, 1.0f, 1.5f);
		BoxShapeSettings box = new(halfExtent);
		// box.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)

		// Create body with COM offset
		Vec3 comOffset = new(5.0f, 0, 0);
		OffsetCenterOfMassShapeSettings com = new(comOffset, box);
		// com.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)
		Body body = c.CreateBody(com, RVec3.sZero(), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, EActivation.DontActivate);

		// Check mass and inertia calculated correctly
		float mass = (8.0f * halfExtent.GetX() * halfExtent.GetY() * halfExtent.GetZ()) * box.mDensity;
		CHECK_APPROX_EQUAL(body.GetMotionProperties().GetInverseMass(), 1.0f / mass);
		float inertiaY = mass / 12.0f * (Square(2.0f * halfExtent.GetX()) + Square(2.0f * halfExtent.GetZ())) + mass * Square(comOffset.GetX()); // See: https://en.wikipedia.org/wiki/List_of_moments_of_inertia & https://en.wikipedia.org/wiki/Parallel_axis_theorem
		CHECK_APPROX_EQUAL(body.GetMotionProperties().GetInverseInertiaForRotation(Mat44.sIdentity())[1, 1], 1.0f / inertiaY);

		// Add torque
		Vec3 torque = new(0, 100000, 0);
		CHECK(!body.IsActive());
		c.GetBodyInterface().AddTorque(body.GetID(), torque);
		CHECK(body.IsActive());
		CHECK(body.GetAngularVelocity() == Vec3.sZero()); // Angular velocity change should come after the next time step
		c.SimulateSingleStep();

		// Check resulting velocity change
		// dv = I^-1 * T * dt
		float deltaV = (1.0f / inertiaY) * torque.GetY() * c.GetDeltaTime();
		CHECK_APPROX_EQUAL(body.GetLinearVelocity(), Vec3.sZero());
		CHECK_APPROX_EQUAL(body.GetAngularVelocity(), new Vec3(0, deltaV, 0));
	}

	private const float TestMotionQualityLinearCastVsOffsetCOM_cHalfFloorHeight = 0.05f;
	private const float TestMotionQualityLinearCastVsOffsetCOM_cHalfPanelHeight = 0.05f;

	[Fact]
	public void TestMotionQualityLinearCastVsOffsetCOM()
	{
		foreach (Vec3 comOffset in new Vec3[] { Vec3.sZero(), new(0, 3, 0) })
		{
			PhysicsTestContext c = new();
			c.ZeroGravity();

			// Static floor: 0.1 m thick, top at y = 0.05
			c.GetBodyInterface().CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(50, TestMotionQualityLinearCastVsOffsetCOM_cHalfFloorHeight, 50)), RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

			// Dynamic panel: 0.1 m thick, center of mass moved inCOMOffset away from the box center
			BodyCreationSettings s = new(new OffsetCenterOfMassShapeSettings(comOffset, new BoxShape(new Vec3(2, TestMotionQualityLinearCastVsOffsetCOM_cHalfPanelHeight, 2))), new RVec3(0, 0.5f, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
			s.mMotionQuality = EMotionQuality.LinearCast;
			s.mLinearVelocity = new Vec3(0, -60, 0); // 1 m per step
			BodyID panelId = c.GetBodyInterface().CreateAndAddBody(s, EActivation.Activate);

			c.SimulateSingleStep();

			// Check that the panel is resting on the floor and not below it (which would indicate that CCD failed)
			RVec3 position = c.GetBodyInterface().GetPosition(panelId);
			RVec3 expectedPosition = new(0, TestMotionQualityLinearCastVsOffsetCOM_cHalfFloorHeight + TestMotionQualityLinearCastVsOffsetCOM_cHalfPanelHeight * (1.0f - c.GetSystem().GetPhysicsSettings().mLinearCastMaxPenetration), 0);
			CHECK_APPROX_EQUAL(position, expectedPosition);
		}
	}
}
