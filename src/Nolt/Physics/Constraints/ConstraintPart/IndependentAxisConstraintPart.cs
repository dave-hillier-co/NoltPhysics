// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2022 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Constraint part to an AxisConstraintPart but both bodies have an independent axis on which the force is applied.
///
/// Constraint equation:
///
/// \f[C = (x_1 + r_1 - f_1) . n_1 + r (x_2 + r_2 - f_2) \cdot n_2\f]
///
/// Calculating the Jacobian:
///
/// \f[dC/dt = (v_1 + w_1 \times r_1) \cdot n_1 + (x_1 + r_1 - f_1) \cdot d n_1/dt + r (v_2 + w_2 \times r_2) \cdot n_2 + r (x_2 + r_2 - f_2) \cdot d n_2/dt\f]
///
/// Assuming that d n1/dt and d n2/dt are small this becomes:
///
/// \f[(v_1 + w_1 \times r_1) \cdot n_1 + r (v_2 + w_2 \times r_2) \cdot n_2\f]
/// \f[= v_1 \cdot n_1 + r_1 \times n_1 \cdot w_1 + r v_2 \cdot n_2 + r r_2 \times n_2 \cdot w_2\f]
///
/// Jacobian:
///
/// \f[J = \begin{bmatrix}n_1 & r_1 \times n_1 & r n_2 & r r_2 \times n_2\end{bmatrix}\f]
///
/// Effective mass:
///
/// \f[K = m_1^{-1} + r_1 \times n_1 I_1^{-1} r_1 \times n_1 + r^2 m_2^{-1} + r^2 r_2 \times n_2 I_2^{-1} r_2 \times n_2\f]
///
/// Used terms (here and below, everything in world space):\n
/// n1 = (x1 + r1 - f1) / |x1 + r1 - f1|, axis along which the force is applied for body 1\n
/// n2 = (x2 + r2 - f2) / |x2 + r2 - f2|, axis along which the force is applied for body 2\n
/// r = ratio how forces are applied between bodies.\n
/// x1, x2 = center of mass for the bodies.\n
/// v = [v1, w1, v2, w2].\n
/// v1, v2 = linear velocity of body 1 and 2.\n
/// w1, w2 = angular velocity of body 1 and 2.\n
/// M = mass matrix, a diagonal matrix of the mass and inertia with diagonal [m1, I1, m2, I2].\n
/// \f$K^{-1} = \left( J M^{-1} J^T \right)^{-1}\f$ = effective mass.\n
/// b = velocity bias.\n
/// \f$\beta\f$ = baumgarte constant.
/// </summary>
public struct IndependentAxisConstraintPart
{
	public IndependentAxisConstraintPart()
	{
	}

	/// <summary>
	/// Internal helper function to update velocities of bodies after Lagrange multiplier is calculated
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private readonly bool ApplyVelocityStep(ref Body body1, ref Body body2, Vec3 n1, Vec3 n2, float ratio, float lambda)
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
			if (body1.IsDynamic)
			{
				MotionProperties mp1 = body1.GetMotionProperties();
				mp1.AddLinearVelocityStep((mp1.GetInverseMass() * lambda) * n1);
				mp1.AddAngularVelocityStep(_invI1_R1xN1 * lambda);
			}
			if (body2.IsDynamic)
			{
				MotionProperties mp2 = body2.GetMotionProperties();
				mp2.AddLinearVelocityStep((ratio * mp2.GetInverseMass() * lambda) * n2);
				mp2.AddAngularVelocityStep(_invI2_RatioR2xN2 * lambda);
			}
			return true;
		}

		return false;
	}

	/// <summary>
	/// Calculate properties used during the functions below
	/// </summary>
	/// <param name="body1">The first body that this constraint is attached to</param>
	/// <param name="body2">The second body that this constraint is attached to</param>
	/// <param name="r1">The position on which the constraint operates on body 1 relative to COM</param>
	/// <param name="n1">The world space normal in which the constraint operates for body 1</param>
	/// <param name="r2">The position on which the constraint operates on body 1 relative to COM</param>
	/// <param name="n2">The world space normal in which the constraint operates for body 2</param>
	/// <param name="ratio">The ratio how forces are applied between bodies</param>
	public void CalculateConstraintProperties(Body body1, Body body2, Vec3 r1, Vec3 n1, Vec3 r2, Vec3 n2, float ratio)
	{
		JPH.Assert(n1.IsNormalized(1.0e-4f) && n2.IsNormalized(1.0e-4f));

		float invEffectiveMass = 0.0f;

		if (!body1.IsStatic)
		{
			MotionProperties mp1 = body1.GetMotionProperties();

			_r1xN1 = r1.Cross(n1);
			_invI1_R1xN1 = mp1.MultiplyWorldSpaceInverseInertiaByVector(body1.GetRotation(), _r1xN1);

			invEffectiveMass += mp1.GetInverseMass() + _invI1_R1xN1.Dot(_r1xN1);
		}

		if (!body2.IsStatic)
		{
			MotionProperties mp2 = body2.GetMotionProperties();

			_ratioR2xN2 = ratio * r2.Cross(n2);
			_invI2_RatioR2xN2 = mp2.MultiplyWorldSpaceInverseInertiaByVector(body2.GetRotation(), _ratioR2xN2);

			invEffectiveMass += Square(ratio) * mp2.GetInverseMass() + _invI2_RatioR2xN2.Dot(_ratioR2xN2);
		}

		// Calculate inverse effective mass: K = J M^-1 J^T
		if (invEffectiveMass < FLT_MIN)
			Deactivate();
		else
			_effectiveMass = 1.0f / invEffectiveMass;
	}

	/// <summary>
	/// Deactivate this constraint
	/// </summary>
	public void Deactivate()
	{
		_effectiveMass = 0.0f;
		_totalLambda = 0.0f;
	}

	/// <summary>
	/// Check if constraint is active
	/// </summary>
	public readonly bool IsActive => _effectiveMass != 0.0f;

	/// <summary>
	/// Must be called from the WarmStartVelocityConstraint call to apply the previous frame's impulses
	/// </summary>
	/// <param name="body1">The first body that this constraint is attached to</param>
	/// <param name="body2">The second body that this constraint is attached to</param>
	/// <param name="n1">The world space normal in which the constraint operates for body 1</param>
	/// <param name="n2">The world space normal in which the constraint operates for body 2</param>
	/// <param name="ratio">The ratio how forces are applied between bodies</param>
	/// <param name="warmStartImpulseRatio">Ratio of new step to old time step (dt_new / dt_old) for scaling the lagrange multiplier of the previous frame</param>
	public void WarmStart(ref Body body1, ref Body body2, Vec3 n1, Vec3 n2, float ratio, float warmStartImpulseRatio)
	{
		_totalLambda *= warmStartImpulseRatio;
		ApplyVelocityStep(ref body1, ref body2, n1, n2, ratio, _totalLambda);
	}

	/// <summary>
	/// Iteratively update the velocity constraint. Makes sure d/dt C(...) = 0, where C is the constraint equation.
	/// </summary>
	/// <param name="body1">The first body that this constraint is attached to</param>
	/// <param name="body2">The second body that this constraint is attached to</param>
	/// <param name="n1">The world space normal in which the constraint operates for body 1</param>
	/// <param name="n2">The world space normal in which the constraint operates for body 2</param>
	/// <param name="ratio">The ratio how forces are applied between bodies</param>
	/// <param name="minLambda">Minimum angular impulse to apply (N m s)</param>
	/// <param name="maxLambda">Maximum angular impulse to apply (N m s)</param>
	public bool SolveVelocityConstraint(ref Body body1, ref Body body2, Vec3 n1, Vec3 n2, float ratio, float minLambda, float maxLambda)
	{
		// Lagrange multiplier is:
		//
		// lambda = -K^-1 (J v + b)
		float lambda = -_effectiveMass * (n1.Dot(body1.GetLinearVelocity()) + _r1xN1.Dot(body1.GetAngularVelocity()) + ratio * n2.Dot(body2.GetLinearVelocity()) + _ratioR2xN2.Dot(body2.GetAngularVelocity()));
		float newLambda = Clamp(_totalLambda + lambda, minLambda, maxLambda); // Clamp impulse
		lambda = newLambda - _totalLambda; // Lambda potentially got clamped, calculate the new impulse to apply
		_totalLambda = newLambda; // Store accumulated impulse

		return ApplyVelocityStep(ref body1, ref body2, n1, n2, ratio, lambda);
	}

	/// <summary>
	/// Return lagrange multiplier
	/// </summary>
	public readonly float TotalLambda => _totalLambda;

	/// <summary>
	/// Iteratively update the position constraint. Makes sure C(...) == 0.
	/// </summary>
	/// <param name="body1">The first body that this constraint is attached to</param>
	/// <param name="body2">The second body that this constraint is attached to</param>
	/// <param name="n1">The world space normal in which the constraint operates for body 1</param>
	/// <param name="n2">The world space normal in which the constraint operates for body 2</param>
	/// <param name="ratio">The ratio how forces are applied between bodies</param>
	/// <param name="c">Value of the constraint equation (C)</param>
	/// <param name="baumgarte">Baumgarte constant (fraction of the error to correct)</param>
	public readonly bool SolvePositionConstraint(ref Body body1, ref Body body2, Vec3 n1, Vec3 n2, float ratio, float c, float baumgarte)
	{
		if (c != 0.0f)
		{
			// Calculate lagrange multiplier (lambda) for Baumgarte stabilization:
			//
			// lambda = -K^-1 * beta / dt * C
			//
			// We should divide by inDeltaTime, but we should multiply by inDeltaTime in the Euler step below so they're cancelled out
			float lambda = -_effectiveMass * baumgarte * c;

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
			if (body1.IsDynamic)
			{
				body1.AddPositionStep((lambda * body1.MotionPropertiesUnchecked.GetInverseMass()) * n1);
				body1.AddRotationStepInlined(lambda * _invI1_R1xN1);
			}
			if (body2.IsDynamic)
			{
				body2.AddPositionStep((lambda * ratio * body2.MotionPropertiesUnchecked.GetInverseMass()) * n2);
				body2.AddRotationStepInlined(lambda * _invI2_RatioR2xN2);
			}
			return true;
		}

		return false;
	}

	/// <summary>
	/// Save state of this constraint part
	/// </summary>
	public readonly void SaveState(StateRecorder stream) => stream.Write(_totalLambda);

	/// <summary>
	/// Restore state of this constraint part
	/// </summary>
	public void RestoreState(StateRecorder stream) => stream.Read(ref _totalLambda);

	private Vec3 _r1xN1;
	private Vec3 _invI1_R1xN1;
	private Vec3 _ratioR2xN2;
	private Vec3 _invI2_RatioR2xN2;
	private float _effectiveMass = 0.0f;
	private float _totalLambda = 0.0f;
}
