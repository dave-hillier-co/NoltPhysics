// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class SixDOFConstraintTests
{
	// Test if the 6DOF constraint can be used to create a spring
	[Fact]
	public void TestSixDOFSpring()
	{
		// Configuration of the spring
		const float Frequency = 2.0f;
		const float Damping = 0.1f;

		// Test all permutations of axis
		for (uint springAxis = 0b001; springAxis <= 0b111; ++springAxis)
		{
			// Test all spring modes
			for (int mode = 0; mode < 2; ++mode)
			{
				RVec3 initialPosition = new(10.0f * (springAxis & 1), 8.0f * (springAxis & 2), 6.0f * (springAxis & 4));

				// Create a sphere
				PhysicsTestContext context = new();
				context.ZeroGravity();
				Body body = context.CreateSphere(initialPosition, 0.5f, EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING);
				body.GetMotionProperties().SetLinearDamping(0.0f);

				// Calculate stiffness and damping of spring
				float m = 1.0f / body.GetMotionProperties().GetInverseMass();
				float omega = 2.0f * JPH_PI * Frequency;
				float k = m * Square(omega);
				float c = 2.0f * m * Damping * omega;

				// Create spring
				SixDOFConstraintSettings constraint = new();
				constraint.mPosition2 = initialPosition;
				for (int axis = 0; axis < 3; ++axis)
				{
					// Check if this axis is supposed to be a spring
					if (((uint)(1 << axis) & springAxis) != 0)
					{
						if (mode == 0)
						{
							// First iteration use stiffness and damping
							constraint.mLimitsSpringSettings[axis].mMode = ESpringMode.StiffnessAndDamping;
							constraint.mLimitsSpringSettings[axis].mStiffness = k;
							constraint.mLimitsSpringSettings[axis].mDamping = c;
						}
						else
						{
							// Second iteration use frequency and damping
							constraint.mLimitsSpringSettings[axis].mMode = ESpringMode.FrequencyAndDamping;
							constraint.mLimitsSpringSettings[axis].mFrequency = Frequency;
							constraint.mLimitsSpringSettings[axis].mDamping = Damping;
						}
						constraint.mLimitMin[axis] = constraint.mLimitMax[axis] = 0.0f;
					}
				}
				context.CreateConstraint<SixDOFConstraint>(Body.sFixedToWorld, body, constraint);

				// Simulate spring
				RVec3 x = initialPosition;
				Vec3 v = Vec3.sZero();
				float dt = context.GetDeltaTime();
				for (int i = 0; i < 120; ++i)
				{
					// Using the equations from page 32 of Soft Constraints: Reinventing The Spring - Erin Catto - GDC 2011 for an implicit euler spring damper
					for (int axis = 0; axis < 3; ++axis)
						if (((uint)(1 << axis) & springAxis) != 0) // Only update velocity for axis where there is a spring
							v.SetComponent((uint)axis, (v[(uint)axis] - dt * k / m * (float)x[(uint)axis]) / (1.0f + dt * c / m + Square(dt) * k / m));
					x += v * dt;

					// Run physics simulation
					context.SimulateSingleStep();

					// Test if simulation matches prediction
					CHECK_APPROX_EQUAL(x, body.GetPosition(), (float)1.0e-5);
				}
			}
		}
	}

	// Test that a velocity motor with damping-only SpringSettings acts as a soft, mass-normalized
	// acceleration-mode drive: a = -damping * v_err. Velocity follows v_new = (v_old + dt * c * v_target) / (1 + dt * c)
	// independently of body mass/inertia. Exercises both translational and rotational motor paths and both spring modes
	[Fact]
	public void TestSixDOFMotorVelocityAcceleration()
	{
		const float Damping = 4.0f;
		const float TargetVelocity = 5.0f;

		// Cover all translation and rotation motor axes
		for (int axis = 0; axis < 6; ++axis)
		{
			bool isRotation = axis >= 3;

			// Run against two sphere sizes; identical motion curves prove mass/inertia independence
			foreach (float radius in new float[] { 0.5f, 1.0f })
			{
				PhysicsTestContext context = new();
				context.ZeroGravity();
				Body body = context.CreateSphere(RVec3.sZero(), radius, EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING);
				body.GetMotionProperties().SetLinearDamping(0.0f);
				body.GetMotionProperties().SetAngularDamping(0.0f);

				SixDOFConstraintSettings settings = new();
				settings.mPosition1 = settings.mPosition2 = RVec3.sZero();
				settings.mMotorSettings[axis].mSpringSettings = new SpringSettings(ESpringMode.MassNormalizedStiffnessAndDamping, 0.0f, Damping);
				SixDOFConstraint constraint = context.CreateConstraint<SixDOFConstraint>(Body.sFixedToWorld, body, settings);
				constraint.SetMotorState((SixDOFConstraintSettings.EAxis)axis, EMotorState.PositionAndVelocity);
				Vec3 target = Vec3.sZero();
				target.SetComponent((uint)(axis % 3), TargetVelocity);
				if (isRotation)
					constraint.SetTargetAngularVelocityCS(target);
				else
					constraint.SetTargetVelocityCS(target);

				// Predicted velocity. Implicit Euler soft-constraint form from 'Soft Constraints: Reinventing
				// The Spring' - Erin Catto - GDC 2011 (page 32), k = 0 limit, mass-normalized damping c:
				// v_new = (v_old + dt * c * v_target) / (1 + dt * c)
				float v = 0.0f;
				float dt = context.GetDeltaTime();
				for (int i = 0; i < 120; ++i)
				{
					v = (v + dt * Damping * TargetVelocity) / (1.0f + dt * Damping);
					context.SimulateSingleStep();
					Vec3 expected = Vec3.sZero();
					expected.SetComponent((uint)(axis % 3), v);
					Vec3 actual = isRotation ? body.GetAngularVelocity() : body.GetLinearVelocity();
					CHECK_APPROX_EQUAL(expected, actual, 1.0e-5f);
				}
			}
		}
	}

	// Test combination of locked rotation axis with a 6DOF constraint
	[Fact]
	public void TestSixDOFLockedRotation()
	{
		PhysicsTestContext context = new();
		BodyInterface bi = context.GetBodyInterface();
		PhysicsSystem system = context.GetSystem();

		Shape boxShape = new BoxShape(Vec3.sReplicate(1.0f));

		// Static 'anchor' body
		BodyCreationSettings settings1 = new(boxShape, RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING);
		Body body1 = bi.CreateBody(settings1);
		bi.AddBody(body1.GetID(), EActivation.Activate);

		// Dynamic body that cannot rotate around X and Y
		RVec3 position2 = new(3, 0, 0);
		Quat rotation2 = Quat.sIdentity();
		BodyCreationSettings settings2 = new(boxShape, position2, rotation2, EMotionType.Dynamic, Layers.MOVING);
		settings2.mAllowedDOFs = EAllowedDOFs.RotationZ | EAllowedDOFs.TranslationX | EAllowedDOFs.TranslationY | EAllowedDOFs.TranslationZ;
		Body body2 = bi.CreateBody(settings2);
		bi.AddBody(body2.GetID(), EActivation.Activate);

		// Lock all 6 axis with a 6DOF constraint
		SixDOFConstraintSettings sixDof = new();
		sixDof.MakeFixedAxis(SixDOFConstraintSettings.EAxis.TranslationX);
		sixDof.MakeFixedAxis(SixDOFConstraintSettings.EAxis.TranslationY);
		sixDof.MakeFixedAxis(SixDOFConstraintSettings.EAxis.TranslationZ);
		sixDof.MakeFixedAxis(SixDOFConstraintSettings.EAxis.RotationX);
		sixDof.MakeFixedAxis(SixDOFConstraintSettings.EAxis.RotationY);
		sixDof.MakeFixedAxis(SixDOFConstraintSettings.EAxis.RotationZ);
		system.AddConstraint(sixDof.Create(body1, body2));

		context.Simulate(1.0f);

		// Check that body didn't rotate
		CHECK_APPROX_EQUAL(body2.GetPosition(), position2, 5.0e-3f);
		CHECK_APPROX_EQUAL(body2.GetRotation(), rotation2, 5.0e-3f);
	}
}
