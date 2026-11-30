// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class HingeConstraintTests
{
	// Test if the hinge constraint can be used to create a spring
	[Fact]
	public void TestHingeSpring()
	{
		// Configuration of the spring
		float initialAngle = DegreesToRadians(100.0f);
		float frequency = 2.0f;
		float damping = 0.1f;

		for (int mode = 0; mode < 2; ++mode)
		{
			// Create a sphere
			PhysicsTestContext context = new();
			Body body = context.CreateBody(new SphereShapeSettings(0.5f), RVec3.sZero(), Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, EActivation.Activate);
			body.GetMotionProperties().SetAngularDamping(0.0f);
			body.SetAllowSleeping(false);

			// Calculate stiffness and damping of spring
			float inertia = body.GetMotionProperties().GetInverseInertiaForRotation(Mat44.sIdentity()).Inversed3x3().GetAxisY().Length();
			float omega = 2.0f * JPH_PI * frequency;
			float k = inertia * Square(omega);
			float c = 2.0f * inertia * damping * omega;

			// Create spring
			HingeConstraintSettings constraint = new();
			if (mode == 0)
			{
				// First iteration use stiffness and damping
				constraint.mLimitsSpringSettings.mMode = ESpringMode.StiffnessAndDamping;
				constraint.mLimitsSpringSettings.mStiffness = k;
				constraint.mLimitsSpringSettings.mDamping = c;
			}
			else
			{
				// Second iteration use frequency and damping
				constraint.mLimitsSpringSettings.mMode = ESpringMode.FrequencyAndDamping;
				constraint.mLimitsSpringSettings.mFrequency = frequency;
				constraint.mLimitsSpringSettings.mDamping = damping;
			}
			constraint.mLimitsMin = constraint.mLimitsMax = 0.0f;
			context.CreateConstraint<HingeConstraint>(Body.sFixedToWorld, body, constraint);

			// Rotate the body to the initial angle
			context.GetBodyInterface().SetRotation(body.GetID(), Quat.sRotation(Vec3.sAxisY(), initialAngle), EActivation.Activate);

			// Simulate angular spring
			float angle = initialAngle;
			float angularV = 0.0f;
			float dt = context.GetDeltaTime();
			for (int i = 0; i < 120; ++i)
			{
				// Using the equations from page 32 of Soft Constraints: Reinventing The Spring - Erin Catto - GDC 2011 for an implicit euler spring damper
				angularV = (angularV - dt * k / inertia * angle) / (1.0f + dt * c / inertia + Square(dt) * k / inertia);
				angle += angularV * dt;

				// Run physics simulation
				context.SimulateSingleStep();

				// Decompose body rotation
				Vec3 actualAxis;
				float actualAngle;
				body.GetRotation().GetAxisAngle(out actualAxis, out actualAngle);
				if (actualAxis.GetY() < 0.0f)
					actualAngle = -actualAngle;

				// Test if simulation matches prediction
				CHECK_APPROX_EQUAL(angle, actualAngle, DegreesToRadians(0.1f));
				CHECK_APPROX_EQUAL(actualAxis.GetX(), 0);
				CHECK_APPROX_EQUAL(actualAxis.GetZ(), 0);
			}
		}
	}
}
