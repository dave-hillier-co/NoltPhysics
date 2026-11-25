// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class OffsetCenterOfMassShapeTests
{
	[Fact]
	public void TestAddAngularImpulseCOMZero()
	{
		PhysicsTestContext c = new PhysicsTestContext();
		c.ZeroGravity();

		// Create box
		Vec3 cHalfExtent = new Vec3(0.5f, 1.0f, 1.5f);
		BoxShapeSettings box = new BoxShapeSettings(cHalfExtent);
		// box.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)

		// Create body with COM offset 0
		OffsetCenterOfMassShapeSettings com = new OffsetCenterOfMassShapeSettings(Vec3.sZero(), box);
		// com.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)
		Body body = c.CreateBody(com, RVec3.sZero(), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, EActivation.DontActivate);

		// Check mass and inertia calculated correctly
		float mass = (8.0f * cHalfExtent.GetX() * cHalfExtent.GetY() * cHalfExtent.GetZ()) * box.mDensity;
		CHECK_APPROX_EQUAL(body.GetMotionProperties().GetInverseMass(), 1.0f / mass);
		float inertia_y = mass / 12.0f * (Square(2.0f * cHalfExtent.GetX()) + Square(2.0f * cHalfExtent.GetZ())); // See: https://en.wikipedia.org/wiki/List_of_moments_of_inertia
		CHECK_APPROX_EQUAL(body.GetMotionProperties().GetInverseInertiaForRotation(Mat44.sIdentity())[1, 1], 1.0f / inertia_y);

		// Add impulse
		Vec3 cImpulse = new Vec3(0, 10000, 0);
		CHECK(!body.IsActive());
		c.GetBodyInterface().AddAngularImpulse(body.GetID(), cImpulse);
		CHECK(body.IsActive());

		// Check resulting velocity change
		// dv = I^-1 * L
		float delta_v = (1.0f / inertia_y) * cImpulse.GetY();
		CHECK_APPROX_EQUAL(body.GetLinearVelocity(), Vec3.sZero());
		CHECK_APPROX_EQUAL(body.GetAngularVelocity(), new Vec3(0, delta_v, 0));
	}

	[Fact]
	public void TestAddAngularImpulseCOMOffset()
	{
		PhysicsTestContext c = new PhysicsTestContext();
		c.ZeroGravity();

		// Create box
		Vec3 cHalfExtent = new Vec3(0.5f, 1.0f, 1.5f);
		BoxShapeSettings box = new BoxShapeSettings(cHalfExtent);
		// box.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)

		// Create body with COM offset
		Vec3 cCOMOffset = new Vec3(5.0f, 0, 0);
		OffsetCenterOfMassShapeSettings com = new OffsetCenterOfMassShapeSettings(cCOMOffset, box);
		// com.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)
		Body body = c.CreateBody(com, RVec3.sZero(), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, EActivation.DontActivate);

		// Check mass and inertia calculated correctly
		float mass = (8.0f * cHalfExtent.GetX() * cHalfExtent.GetY() * cHalfExtent.GetZ()) * box.mDensity;
		CHECK_APPROX_EQUAL(body.GetMotionProperties().GetInverseMass(), 1.0f / mass);
		float inertia_y = mass / 12.0f * (Square(2.0f * cHalfExtent.GetX()) + Square(2.0f * cHalfExtent.GetZ())) + mass * Square(cCOMOffset.GetX()); // See: https://en.wikipedia.org/wiki/List_of_moments_of_inertia & https://en.wikipedia.org/wiki/Parallel_axis_theorem
		CHECK_APPROX_EQUAL(body.GetMotionProperties().GetInverseInertiaForRotation(Mat44.sIdentity())[1, 1], 1.0f / inertia_y);

		// Add impulse
		Vec3 cImpulse = new Vec3(0, 10000, 0);
		CHECK(!body.IsActive());
		c.GetBodyInterface().AddAngularImpulse(body.GetID(), cImpulse);
		CHECK(body.IsActive());

		// Check resulting velocity change
		// dv = I^-1 * L
		float delta_v = (1.0f / inertia_y) * cImpulse.GetY();
		CHECK_APPROX_EQUAL(body.GetLinearVelocity(), Vec3.sZero());
		CHECK_APPROX_EQUAL(body.GetAngularVelocity(), new Vec3(0, delta_v, 0));
	}

	[Fact]
	public void TestAddTorqueCOMZero()
	{
		PhysicsTestContext c = new PhysicsTestContext();
		c.ZeroGravity();

		// Create box
		Vec3 cHalfExtent = new Vec3(0.5f, 1.0f, 1.5f);
		BoxShapeSettings box = new BoxShapeSettings(cHalfExtent);
		// box.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)

		// Create body with COM offset 0
		OffsetCenterOfMassShapeSettings com = new OffsetCenterOfMassShapeSettings(Vec3.sZero(), box);
		// com.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)
		Body body = c.CreateBody(com, RVec3.sZero(), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, EActivation.DontActivate);

		// Check mass and inertia calculated correctly
		float mass = (8.0f * cHalfExtent.GetX() * cHalfExtent.GetY() * cHalfExtent.GetZ()) * box.mDensity;
		CHECK_APPROX_EQUAL(body.GetMotionProperties().GetInverseMass(), 1.0f / mass);
		float inertia_y = mass / 12.0f * (Square(2.0f * cHalfExtent.GetX()) + Square(2.0f * cHalfExtent.GetZ())); // See: https://en.wikipedia.org/wiki/List_of_moments_of_inertia
		CHECK_APPROX_EQUAL(body.GetMotionProperties().GetInverseInertiaForRotation(Mat44.sIdentity())[1, 1], 1.0f / inertia_y);

		// Add torque
		Vec3 cTorque = new Vec3(0, 100000, 0);
		CHECK(!body.IsActive());
		c.GetBodyInterface().AddTorque(body.GetID(), cTorque);
		CHECK(body.IsActive());
		CHECK(body.GetAngularVelocity() == Vec3.sZero()); // Angular velocity change should come after the next time step
		c.SimulateSingleStep();

		// Check resulting velocity change
		// dv = I^-1 * T * dt
		float delta_v = (1.0f / inertia_y) * cTorque.GetY() * c.GetDeltaTime();
		CHECK_APPROX_EQUAL(body.GetLinearVelocity(), Vec3.sZero());
		CHECK_APPROX_EQUAL(body.GetAngularVelocity(), new Vec3(0, delta_v, 0));
	}

	[Fact]
	public void TestAddTorqueCOMOffset()
	{
		PhysicsTestContext c = new PhysicsTestContext();
		c.ZeroGravity();

		// Create box
		Vec3 cHalfExtent = new Vec3(0.5f, 1.0f, 1.5f);
		BoxShapeSettings box = new BoxShapeSettings(cHalfExtent);
		// box.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)

		// Create body with COM offset
		Vec3 cCOMOffset = new Vec3(5.0f, 0, 0);
		OffsetCenterOfMassShapeSettings com = new OffsetCenterOfMassShapeSettings(cCOMOffset, box);
		// com.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)
		Body body = c.CreateBody(com, RVec3.sZero(), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, EActivation.DontActivate);

		// Check mass and inertia calculated correctly
		float mass = (8.0f * cHalfExtent.GetX() * cHalfExtent.GetY() * cHalfExtent.GetZ()) * box.mDensity;
		CHECK_APPROX_EQUAL(body.GetMotionProperties().GetInverseMass(), 1.0f / mass);
		float inertia_y = mass / 12.0f * (Square(2.0f * cHalfExtent.GetX()) + Square(2.0f * cHalfExtent.GetZ())) + mass * Square(cCOMOffset.GetX()); // See: https://en.wikipedia.org/wiki/List_of_moments_of_inertia & https://en.wikipedia.org/wiki/Parallel_axis_theorem
		CHECK_APPROX_EQUAL(body.GetMotionProperties().GetInverseInertiaForRotation(Mat44.sIdentity())[1, 1], 1.0f / inertia_y);

		// Add torque
		Vec3 cTorque = new Vec3(0, 100000, 0);
		CHECK(!body.IsActive());
		c.GetBodyInterface().AddTorque(body.GetID(), cTorque);
		CHECK(body.IsActive());
		CHECK(body.GetAngularVelocity() == Vec3.sZero()); // Angular velocity change should come after the next time step
		c.SimulateSingleStep();

		// Check resulting velocity change
		// dv = I^-1 * T * dt
		float delta_v = (1.0f / inertia_y) * cTorque.GetY() * c.GetDeltaTime();
		CHECK_APPROX_EQUAL(body.GetLinearVelocity(), Vec3.sZero());
		CHECK_APPROX_EQUAL(body.GetAngularVelocity(), new Vec3(0, delta_v, 0));
	}

	private const float TestMotionQualityLinearCastVsOffsetCOM_cHalfFloorHeight = 0.05f;
	private const float TestMotionQualityLinearCastVsOffsetCOM_cHalfPanelHeight = 0.05f;

	[Fact]
	public void TestMotionQualityLinearCastVsOffsetCOM()
	{
		foreach (Vec3 com_offset in new Vec3[] { Vec3.sZero(), new Vec3(0, 3, 0) })
		{
			PhysicsTestContext c = new PhysicsTestContext();
			c.ZeroGravity();

			// Static floor: 0.1 m thick, top at y = 0.05
			c.GetBodyInterface().CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(50, TestMotionQualityLinearCastVsOffsetCOM_cHalfFloorHeight, 50)), RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

			// Dynamic panel: 0.1 m thick, center of mass moved inCOMOffset away from the box center
			BodyCreationSettings s = new BodyCreationSettings(new OffsetCenterOfMassShapeSettings(com_offset, new BoxShape(new Vec3(2, TestMotionQualityLinearCastVsOffsetCOM_cHalfPanelHeight, 2))), new RVec3(0, 0.5f, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
			s.mMotionQuality = EMotionQuality.LinearCast;
			s.mLinearVelocity = new Vec3(0, -60, 0); // 1 m per step
			BodyID panel_id = c.GetBodyInterface().CreateAndAddBody(s, EActivation.Activate);

			c.SimulateSingleStep();

			// Check that the panel is resting on the floor and not below it (which would indicate that CCD failed)
			RVec3 position = c.GetBodyInterface().GetPosition(panel_id);
			RVec3 expected_position = new RVec3(0, TestMotionQualityLinearCastVsOffsetCOM_cHalfFloorHeight + TestMotionQualityLinearCastVsOffsetCOM_cHalfPanelHeight * (1.0f - c.GetSystem().GetPhysicsSettings().mLinearCastMaxPenetration), 0);
			CHECK_APPROX_EQUAL(position, expected_position);
		}
	}
}
