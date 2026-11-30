// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Constraint that constrains motion along 1 axis
///
/// @see "Constraints Derivation for Rigid Body Simulation in 3D" - Daniel Chappuis, section 2.1.1
/// (we're not using the approximation of eq 27 but instead add the U term as in eq 55)
///
/// Constraint equation (eq 25):
///
/// \f[C = (p_2 - p_1) \cdot n\f]
///
/// Jacobian (eq 28):
///
/// \f[J = \begin{bmatrix} -n^T & (-(r_1 + u) \times n)^T & n^T & (r_2 \times n)^T \end{bmatrix}\f]
///
/// Used terms (here and below, everything in world space):\n
/// n = constraint axis (normalized).\n
/// p1, p2 = constraint points.\n
/// r1 = p1 - x1.\n
/// r2 = p2 - x2.\n
/// u = x2 + r2 - x1 - r1 = p2 - p1.\n
/// x1, x2 = center of mass for the bodies.\n
/// v = [v1, w1, v2, w2].\n
/// v1, v2 = linear velocity of body 1 and 2.\n
/// w1, w2 = angular velocity of body 1 and 2.\n
/// M = mass matrix, a diagonal matrix of the mass and inertia with diagonal [m1, I1, m2, I2].\n
/// \f$K^{-1} = \left( J M^{-1} J^T \right)^{-1}\f$ = effective mass.\n
/// b = velocity bias.\n
/// \f$\beta\f$ = baumgarte constant.
/// </summary>
public struct AxisConstraintPart
{
	public AxisConstraintPart()
	{
	}

	/// <summary>
	/// Internal helper function to update velocities of bodies after Lagrange multiplier is calculated
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private readonly bool ApplyVelocityStep(Body body1, Body body2, Vec3Arg worldSpaceAxis, float lambda)
	{
		// Apply impulse if delta is not zero
		if (lambda != 0.0f)
		{
			// Calculate velocity change due to constraint
			//
			// Impulse:
			// P = J^T lambda
			//
			// Euler velocity integration:
			// v' = v + M^-1 P
			Vec3 impulse = lambda * worldSpaceAxis;
			if (body1.IsDynamic())
			{
				MotionProperties mp1 = body1.GetMotionPropertiesUnchecked();
				mp1.SubLinearVelocityStep(mp1.GetInverseMass() * impulse);
				mp1.SubAngularVelocityStep(lambda * Vec3.sLoadFloat3Unsafe(mInvI1_R1PlusUxAxis));
			}
			if (body2.IsDynamic())
			{
				MotionProperties mp2 = body2.GetMotionPropertiesUnchecked();
				mp2.AddLinearVelocityStep(mp2.GetInverseMass() * impulse);
				mp2.AddAngularVelocityStep(lambda * Vec3.sLoadFloat3Unsafe(mInvI2_R2xAxis));
			}
			return true;
		}

		return false;
	}

	/// <summary>
	/// Internal helper function to calculate the inverse effective mass
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private float CalculateInverseEffectiveMass(Body body1, Vec3Arg r1PlusU, Body body2, Vec3Arg r2, Vec3Arg worldSpaceAxis)
	{
		JPH.Assert(worldSpaceAxis.IsNormalized(1.0e-5f));

		// Calculate inverse effective mass: K = J M^-1 J^T
		float inv_effective_mass;

		if (!body1.IsStatic())
		{
			Vec3 r1_plus_u_x_axis = r1PlusU.Cross(worldSpaceAxis);
			r1_plus_u_x_axis.StoreFloat3(out mR1PlusUxAxis);

			if (body1.IsDynamic())
			{
				MotionProperties mp1 = body1.GetMotionPropertiesUnchecked();
				Vec3 invi1_r1_plus_u_x_axis = mp1.MultiplyWorldSpaceInverseInertiaByVector(body1.GetRotation(), r1_plus_u_x_axis);
				invi1_r1_plus_u_x_axis.StoreFloat3(out mInvI1_R1PlusUxAxis);

				inv_effective_mass = mp1.GetInverseMass() + invi1_r1_plus_u_x_axis.Dot(r1_plus_u_x_axis);
			}
			else
			{
				#if DEBUG
				Vec3.sNaN().StoreFloat3(out mInvI1_R1PlusUxAxis);
				#endif

				inv_effective_mass = 0.0f;
			}
		}
		else
		{
			#if DEBUG
			Vec3.sNaN().StoreFloat3(out mR1PlusUxAxis);
			#endif
			#if DEBUG
			Vec3.sNaN().StoreFloat3(out mInvI1_R1PlusUxAxis);
			#endif

			inv_effective_mass = 0.0f;
		}

		if (!body2.IsStatic())
		{
			Vec3 r2_x_axis = r2.Cross(worldSpaceAxis);
			r2_x_axis.StoreFloat3(out mR2xAxis);

			if (body2.IsDynamic())
			{
				MotionProperties mp2 = body2.GetMotionPropertiesUnchecked();
				Vec3 invi2_r2_x_axis = mp2.MultiplyWorldSpaceInverseInertiaByVector(body2.GetRotation(), r2_x_axis);
				invi2_r2_x_axis.StoreFloat3(out mInvI2_R2xAxis);

				inv_effective_mass += mp2.GetInverseMass() + invi2_r2_x_axis.Dot(r2_x_axis);
			}
			else
			{
				#if DEBUG
				Vec3.sNaN().StoreFloat3(out mInvI2_R2xAxis);
				#endif
			}
		}
		else
		{
			#if DEBUG
			Vec3.sNaN().StoreFloat3(out mR2xAxis);
			#endif
			#if DEBUG
			Vec3.sNaN().StoreFloat3(out mInvI2_R2xAxis);
			#endif
		}

		return inv_effective_mass;
	}

	/// <summary>
	/// Calculate properties used during the functions below. Creates a constraint without spring.
	/// @param inBody1 The first body that this constraint is attached to
	/// @param inBody2 The second body that this constraint is attached to
	/// @param inR1PlusU See equations above (r1 + u)
	/// @param inR2 See equations above (r2)
	/// @param inWorldSpaceAxis Axis along which the constraint acts (normalized, pointing from body 1 to 2)
	/// @param inBias Bias term (b) for the constraint impulse: lambda = J v + b
	/// </summary>
	public void CalculateConstraintProperties(Body body1, Vec3Arg r1PlusU, Body body2, Vec3Arg r2, Vec3Arg worldSpaceAxis, float bias = 0.0f)
	{
		float inv_effective_mass = CalculateInverseEffectiveMass(body1, r1PlusU, body2, r2, worldSpaceAxis);

		if (inv_effective_mass < FLT_MIN)
			Deactivate();
		else
		{
			mEffectiveMass = 1.0f / inv_effective_mass;
			mSpringPart.CalculateSpringPropertiesWithBias(bias);
		}
	}

	/// <summary>
	/// Calculate properties used during the functions below. Set inFrequency to zero if you don't want to drive using a spring.
	/// @param inDeltaTime Time step
	/// @param inBody1 The first body that this constraint is attached to
	/// @param inBody2 The second body that this constraint is attached to
	/// @param inR1PlusU See equations above (r1 + u)
	/// @param inR2 See equations above (r2)
	/// @param inWorldSpaceAxis Axis along which the constraint acts (normalized, pointing from body 1 to 2)
	/// @param inBias Bias term (b) for the constraint impulse: lambda = J v + b
	/// @param inC Value of the constraint equation (C).
	/// @param inFrequency Oscillation frequency (Hz).
	/// @param inDamping Damping factor (0 = no damping, 1 = critical damping).
	/// </summary>
	public void CalculateConstraintPropertiesWithFrequencyAndDamping(float deltaTime, Body body1, Vec3Arg r1PlusU, Body body2, Vec3Arg r2, Vec3Arg worldSpaceAxis, float bias, float c, float frequency, float damping)
	{
		float inv_effective_mass = CalculateInverseEffectiveMass(body1, r1PlusU, body2, r2, worldSpaceAxis);

		if (inv_effective_mass < FLT_MIN)
			Deactivate();
		else if (frequency > 0.0f)
			mSpringPart.CalculateSpringPropertiesWithFrequencyAndDamping(deltaTime, inv_effective_mass, bias, c, frequency, damping, out mEffectiveMass);
		else
		{
			mEffectiveMass = 1.0f / inv_effective_mass;
			mSpringPart.CalculateSpringPropertiesWithBias(bias);
		}
	}

	/// <summary>
	/// Calculate properties used during the functions below. Set inFrequency and inDamping to zero if you don't want to drive using a spring.
	/// @param inDeltaTime Time step
	/// @param inBody1 The first body that this constraint is attached to
	/// @param inBody2 The second body that this constraint is attached to
	/// @param inR1PlusU See equations above (r1 + u)
	/// @param inR2 See equations above (r2)
	/// @param inWorldSpaceAxis Axis along which the constraint acts (normalized, pointing from body 1 to 2)
	/// @param inBias Bias term (b) for the constraint impulse: lambda = J v + b
	/// @param inC Value of the constraint equation (C).
	/// @param inStiffness Spring stiffness k.
	/// @param inDamping Spring damping coefficient c.
	/// </summary>
	public void CalculateConstraintPropertiesWithStiffnessAndDamping(float deltaTime, Body body1, Vec3Arg r1PlusU, Body body2, Vec3Arg r2, Vec3Arg worldSpaceAxis, float bias, float c, float stiffness, float damping)
	{
		float inv_effective_mass = CalculateInverseEffectiveMass(body1, r1PlusU, body2, r2, worldSpaceAxis);

		if (inv_effective_mass < FLT_MIN)
			Deactivate();
		else if (stiffness > 0.0f || damping > 0.0f)
			mSpringPart.CalculateSpringPropertiesWithStiffnessAndDamping(deltaTime, inv_effective_mass, bias, c, stiffness, damping, out mEffectiveMass);
		else
		{
			mEffectiveMass = 1.0f / inv_effective_mass;
			mSpringPart.CalculateSpringPropertiesWithBias(bias);
		}
	}

	/// <summary>
	/// Calculate properties used during the functions below based on inSpringSettings.
	/// Turns to a hard limit when inSpringSettings has stiffness / frequency = 0
	/// </summary>
	public void CalculateConstraintPropertiesWithSettingsForLimit(float deltaTime, Body body1, Vec3Arg r1PlusU, Body body2, Vec3Arg r2, Vec3Arg worldSpaceAxis, float bias, float c, in SpringSettings springSettings)
	{
		float inv_effective_mass = CalculateInverseEffectiveMass(body1, r1PlusU, body2, r2, worldSpaceAxis);

		if (inv_effective_mass < FLT_MIN)
			Deactivate();
		else if (!springSettings.HasStiffness())
		{
			mEffectiveMass = 1.0f / inv_effective_mass;
			mSpringPart.CalculateSpringPropertiesWithBias(bias);
		}
		else
			mSpringPart.CalculateSpringPropertiesWithSettings(deltaTime, inv_effective_mass, bias, c, springSettings, out mEffectiveMass);
	}

	/// <summary>
	/// Calculate properties used during the functions below based on inSpringSettings.
	/// Assumes the spring has either stiffness or damping.
	/// </summary>
	public void CalculateConstraintPropertiesWithSettingsForMotor(float deltaTime, Body body1, Vec3Arg r1PlusU, Body body2, Vec3Arg r2, Vec3Arg worldSpaceAxis, float bias, float c, in SpringSettings springSettings)
	{
		JPH.Assert(springSettings.HasStiffnessOrDamping());

		float inv_effective_mass = CalculateInverseEffectiveMass(body1, r1PlusU, body2, r2, worldSpaceAxis);

		if (inv_effective_mass < FLT_MIN)
			Deactivate();
		else
			mSpringPart.CalculateSpringPropertiesWithSettings(deltaTime, inv_effective_mass, bias, c, springSettings, out mEffectiveMass);
	}

	/// <summary>
	/// Deactivate this constraint
	/// </summary>
	public void Deactivate()
	{
		mEffectiveMass = 0.0f;
		mTotalLambda = 0.0f;
	}

	/// <summary>
	/// Check if constraint is active
	/// </summary>
	public readonly bool IsActive() => mEffectiveMass != 0.0f;

	/// <summary>
	/// Must be called from the WarmStartVelocityConstraint call to apply the previous frame's impulses
	/// @param ioBody1 The first body that this constraint is attached to
	/// @param ioBody2 The second body that this constraint is attached to
	/// @param inWorldSpaceAxis Axis along which the constraint acts (normalized)
	/// @param inWarmStartImpulseRatio Ratio of new step to old time step (dt_new / dt_old) for scaling the lagrange multiplier of the previous frame
	/// </summary>
	public void WarmStart(Body body1, Body body2, Vec3Arg worldSpaceAxis, float warmStartImpulseRatio)
	{
		mTotalLambda *= warmStartImpulseRatio;

		ApplyVelocityStep(body1, body2, worldSpaceAxis, mTotalLambda);
	}

	/// <summary>
	/// Iteratively update the velocity constraint. Makes sure d/dt C(...) = 0, where C is the constraint equation.
	/// @param ioBody1 The first body that this constraint is attached to
	/// @param ioBody2 The second body that this constraint is attached to
	/// @param inWorldSpaceAxis Axis along which the constraint acts (normalized)
	/// @param inMinLambda Minimum value of constraint impulse to apply (N s)
	/// @param inMaxLambda Maximum value of constraint impulse to apply (N s)
	/// </summary>
	public bool SolveVelocityConstraint(Body body1, Body body2, Vec3Arg worldSpaceAxis, float minLambda, float maxLambda)
	{
		// Calculate jacobian multiplied by linear velocity
		Vec3 acc;
		if (!body1.IsStatic())
		{
			MotionProperties mp1 = body1.GetMotionPropertiesUnchecked();

			if (!body2.IsStatic())
			{
				MotionProperties mp2 = body2.GetMotionPropertiesUnchecked();
				acc = worldSpaceAxis * (mp1.GetLinearVelocity() - mp2.GetLinearVelocity());
				acc -= Vec3.sLoadFloat3Unsafe(mR2xAxis) * mp2.GetAngularVelocity();
			}
			else
				acc = worldSpaceAxis * mp1.GetLinearVelocity();

			acc += Vec3.sLoadFloat3Unsafe(mR1PlusUxAxis) * mp1.GetAngularVelocity();
		}
		else
		{
			JPH.Assert(!body2.IsStatic());
			MotionProperties mp2 = body2.GetMotionPropertiesUnchecked();
			acc = worldSpaceAxis * (-mp2.GetLinearVelocity());
			acc -= Vec3.sLoadFloat3Unsafe(mR2xAxis) * mp2.GetAngularVelocity();
		}

		float jv = acc.ReduceSum();

		// Lagrange multiplier is:
		//
		// lambda = -K^-1 (J v + b)
		float lambda = mEffectiveMass * (jv - mSpringPart.GetBias(mTotalLambda));
		float new_lambda = Clamp(mTotalLambda + lambda, minLambda, maxLambda); // Clamp impulse
		lambda = new_lambda - mTotalLambda; // Lambda potentially got clamped, calculate the new impulse to apply
		mTotalLambda = new_lambda; // Store accumulated impulse

		return ApplyVelocityStep(body1, body2, worldSpaceAxis, lambda);
	}

	/// <summary>
	/// Return lagrange multiplier
	/// </summary>
	public readonly float GetTotalLambda() => mTotalLambda;

	/// <summary>
	/// Iteratively update the position constraint. Makes sure C(...) = 0.
	/// @param ioBody1 The first body that this constraint is attached to
	/// @param ioBody2 The second body that this constraint is attached to
	/// @param inWorldSpaceAxis Axis along which the constraint acts (normalized)
	/// @param inC Value of the constraint equation (C)
	/// @param inBaumgarte Baumgarte constant (fraction of the error to correct)
	/// </summary>
	public readonly bool SolvePositionConstraint(Body body1, Body body2, Vec3Arg worldSpaceAxis, float c, float baumgarte)
	{
		// Only apply position constraint when the constraint is hard, otherwise the velocity bias will fix the constraint
		if (c != 0.0f && !mSpringPart.IsActive())
		{
			// Calculate lagrange multiplier (lambda) for Baumgarte stabilization:
			//
			// lambda = -K^-1 * beta / dt * C
			//
			// We should divide by inDeltaTime, but we should multiply by inDeltaTime in the Euler step below so they're cancelled out
			float lambda = -mEffectiveMass * baumgarte * c;

			// Directly integrate velocity change for one time step
			//
			// Euler velocity integration:
			// dv = M^-1 P
			//
			// Impulse:
			// P = J^T lambda
			//
			// Euler position integration:
			// x' = x + dv * dt
			//
			// Note we don't accumulate velocities for the stabilization. This is using the approach described in 'Modeling and
			// Solving Constraints' by Erin Catto presented at GDC 2007. On slide 78 it is suggested to split up the Baumgarte
			// stabilization for positional drift so that it does not actually add to the momentum. We combine an Euler velocity
			// integrate + a position integrate and then discard the velocity change.
			Vec3 impulse = lambda * worldSpaceAxis;
			if (body1.IsDynamic())
			{
				body1.SubPositionStep(body1.GetMotionPropertiesUnchecked().GetInverseMass() * impulse);
				body1.SubRotationStep(lambda * Vec3.sLoadFloat3Unsafe(mInvI1_R1PlusUxAxis));
			}
			if (body2.IsDynamic())
			{
				body2.AddPositionStep(body2.GetMotionPropertiesUnchecked().GetInverseMass() * impulse);
				body2.AddRotationStep(lambda * Vec3.sLoadFloat3Unsafe(mInvI2_R2xAxis));
			}
			return true;
		}

		return false;
	}

	/// <summary>
	/// Save state of this constraint part
	/// </summary>
	public readonly void SaveState(StateRecorder stream) => stream.Write(mTotalLambda);

	/// <summary>
	/// Restore state of this constraint part
	/// </summary>
	public void RestoreState(StateRecorder stream) => stream.Read(ref mTotalLambda);

	private Float3 mR1PlusUxAxis;
	private Float3 mR2xAxis;
	private Float3 mInvI1_R1PlusUxAxis;
	private Float3 mInvI2_R2xAxis;
	private float mEffectiveMass = 0.0f;
	private SpringPart mSpringPart;
	private float mTotalLambda = 0.0f;
}
