// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Constrains movement on 2 axis
///
/// @see "Constraints Derivation for Rigid Body Simulation in 3D" - Daniel Chappuis, section 2.3.1
///
/// Constraint equation (eq 51):
///
/// \f[C = \begin{bmatrix} (p_2 - p_1) \cdot n_1 \\ (p_2 - p_1) \cdot n_2\end{bmatrix}\f]
///
/// Jacobian (transposed) (eq 55):
///
/// \f[J^T = \begin{bmatrix}
/// -n_1					&amp; -n_2					\\
/// -(r_1 + u) \times n_1	&amp; -(r_1 + u) \times n_2	\\
/// n_1						&amp; n_2					\\
/// r_2 \times n_1			&amp; r_2 \times n_2
/// \end{bmatrix}\f]
///
/// Used terms (here and below, everything in world space):\n
/// n1, n2 = constraint axis (normalized).\n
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
public struct DualAxisConstraintPart
{
	// using Vec2 = Vector<2>;
	// using Mat22 = Matrix<2, 2>;

	// Default member initialisers: mTotalLambda { Vec2::sZero() }
	public DualAxisConstraintPart()
	{
		mTotalLambda = Vector_2.sZero();
	}

	/// Internal helper function to update velocities of bodies after Lagrange multiplier is calculated
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private readonly bool ApplyVelocityStep(Body body1, Body body2, Vec3Arg n1, Vec3Arg n2, in Vector_2 lambda)
	{
		// Apply impulse if delta is not zero
		if (!lambda.IsZero())
		{
			// Calculate velocity change due to constraint
			//
			// Impulse:
			// P = J^T lambda
			//
			// Euler velocity integration:
			// v' = v + M^-1 P
			Vec3 impulse = n1 * lambda[0] + n2 * lambda[1];
			if (body1.IsDynamic())
			{
				MotionProperties mp1 = body1.GetMotionProperties();
				mp1.SubLinearVelocityStep(mp1.GetInverseMass() * impulse);
				mp1.SubAngularVelocityStep(mInvI1_R1PlusUxN1 * lambda[0] + mInvI1_R1PlusUxN2 * lambda[1]);
			}
			if (body2.IsDynamic())
			{
				MotionProperties mp2 = body2.GetMotionProperties();
				mp2.AddLinearVelocityStep(mp2.GetInverseMass() * impulse);
				mp2.AddAngularVelocityStep(mInvI2_R2xN1 * lambda[0] + mInvI2_R2xN2 * lambda[1]);
			}
			return true;
		}

		return false;
	}

	/// Internal helper function to calculate the lagrange multiplier
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private readonly void CalculateLagrangeMultiplier(Body body1, Body body2, Vec3Arg n1, Vec3Arg n2, out Vector_2 lambda)
	{
		// Calculate lagrange multiplier:
		//
		// lambda = -K^-1 (J v + b)
		Vec3 delta_lin = body1.GetLinearVelocity() - body2.GetLinearVelocity();
		Vector_2 jv = new();
		jv[0] = n1.Dot(delta_lin) + mR1PlusUxN1.Dot(body1.GetAngularVelocity()) - mR2xN1.Dot(body2.GetAngularVelocity());
		jv[1] = n2.Dot(delta_lin) + mR1PlusUxN2.Dot(body1.GetAngularVelocity()) - mR2xN2.Dot(body2.GetAngularVelocity());
		lambda = mEffectiveMass * jv;
	}

	/// Calculate properties used during the functions below
	/// All input vectors are in world space
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void CalculateConstraintProperties(Body body1, Mat44Arg rotation1, Vec3Arg r1PlusU, Body body2, Mat44Arg rotation2, Vec3Arg r2, Vec3Arg n1, Vec3Arg n2)
	{
		JPH.Assert(n1.IsNormalized(1.0e-5f));
		JPH.Assert(n2.IsNormalized(1.0e-5f));

		// Calculate properties used during constraint solving
		mR1PlusUxN1 = r1PlusU.Cross(n1);
		mR1PlusUxN2 = r1PlusU.Cross(n2);
		mR2xN1 = r2.Cross(n1);
		mR2xN2 = r2.Cross(n2);

		// Calculate effective mass: K^-1 = (J M^-1 J^T)^-1, eq 59
		Matrix_2_2 inv_effective_mass = new();
		if (body1.IsDynamic())
		{
			MotionProperties mp1 = body1.GetMotionProperties();
			Mat44 inv_i1 = mp1.GetInverseInertiaForRotationInlined(rotation1);
			mInvI1_R1PlusUxN1 = inv_i1.Multiply3x3(mR1PlusUxN1);
			mInvI1_R1PlusUxN2 = inv_i1.Multiply3x3(mR1PlusUxN2);

			inv_effective_mass[0, 0] = mp1.GetInverseMass() + mR1PlusUxN1.Dot(mInvI1_R1PlusUxN1);
			inv_effective_mass[0, 1] = mR1PlusUxN1.Dot(mInvI1_R1PlusUxN2);
			inv_effective_mass[1, 0] = mR1PlusUxN2.Dot(mInvI1_R1PlusUxN1);
			inv_effective_mass[1, 1] = mp1.GetInverseMass() + mR1PlusUxN2.Dot(mInvI1_R1PlusUxN2);
		}
		else
		{
#if DEBUG
			mInvI1_R1PlusUxN1 = Vec3.sNaN();
#endif
#if DEBUG
			mInvI1_R1PlusUxN2 = Vec3.sNaN();
#endif

			inv_effective_mass = Matrix_2_2.sZero();
		}

		if (body2.IsDynamic())
		{
			MotionProperties mp2 = body2.GetMotionProperties();
			Mat44 inv_i2 = mp2.GetInverseInertiaForRotationInlined(rotation2);
			mInvI2_R2xN1 = inv_i2.Multiply3x3(mR2xN1);
			mInvI2_R2xN2 = inv_i2.Multiply3x3(mR2xN2);

			inv_effective_mass[0, 0] += mp2.GetInverseMass() + mR2xN1.Dot(mInvI2_R2xN1);
			inv_effective_mass[0, 1] += mR2xN1.Dot(mInvI2_R2xN2);
			inv_effective_mass[1, 0] += mR2xN2.Dot(mInvI2_R2xN1);
			inv_effective_mass[1, 1] += mp2.GetInverseMass() + mR2xN2.Dot(mInvI2_R2xN2);
		}
		else
		{
#if DEBUG
			mInvI2_R2xN1 = Vec3.sNaN();
#endif
#if DEBUG
			mInvI2_R2xN2 = Vec3.sNaN();
#endif
		}

		if (!mEffectiveMass.SetInversed(inv_effective_mass))
			Deactivate();
	}

	/// Deactivate this constraint
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void Deactivate()
	{
		mEffectiveMass.SetZero();
		mTotalLambda.SetZero();
	}

	/// Check if constraint is active
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool IsActive() => !mEffectiveMass.IsZero();

	/// Must be called from the WarmStartVelocityConstraint call to apply the previous frame's impulses
	/// All input vectors are in world space
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void WarmStart(Body body1, Body body2, Vec3Arg n1, Vec3Arg n2, float warmStartImpulseRatio)
	{
		mTotalLambda *= warmStartImpulseRatio;
		ApplyVelocityStep(body1, body2, n1, n2, mTotalLambda);
	}

	/// Iteratively update the velocity constraint. Makes sure d/dt C(...) = 0, where C is the constraint equation.
	/// All input vectors are in world space
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public bool SolveVelocityConstraint(Body body1, Body body2, Vec3Arg n1, Vec3Arg n2)
	{
		Vector_2 lambda;
		CalculateLagrangeMultiplier(body1, body2, n1, n2, out lambda);

		// Store accumulated lambda
		mTotalLambda += lambda;

		return ApplyVelocityStep(body1, body2, n1, n2, lambda);
	}

	/// Iteratively update the position constraint. Makes sure C(...) = 0.
	/// All input vectors are in world space
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool SolvePositionConstraint(Body body1, Body body2, Vec3Arg u, Vec3Arg n1, Vec3Arg n2, float baumgarte)
	{
		Vector_2 c = new();
		c[0] = u.Dot(n1);
		c[1] = u.Dot(n2);
		if (!c.IsZero())
		{
			// Calculate lagrange multiplier (lambda) for Baumgarte stabilization:
			//
			// lambda = -K^-1 * beta / dt * C
			//
			// We should divide by inDeltaTime, but we should multiply by inDeltaTime in the Euler step below so they're cancelled out
			Vector_2 lambda = -baumgarte * (mEffectiveMass * c);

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
			Vec3 impulse = n1 * lambda[0] + n2 * lambda[1];
			if (body1.IsDynamic())
			{
				body1.SubPositionStep(body1.GetMotionProperties().GetInverseMass() * impulse);
				body1.SubRotationStepInlined(mInvI1_R1PlusUxN1 * lambda[0] + mInvI1_R1PlusUxN2 * lambda[1]);
			}
			if (body2.IsDynamic())
			{
				body2.AddPositionStep(body2.GetMotionProperties().GetInverseMass() * impulse);
				body2.AddRotationStepInlined(mInvI2_R2xN1 * lambda[0] + mInvI2_R2xN2 * lambda[1]);
			}
			return true;
		}

		return false;
	}

	/// Override total lagrange multiplier, can be used to set the initial value for warm starting
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetTotalLambda(in Vector_2 lambda) => mTotalLambda = lambda;

	/// Return lagrange multiplier
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vector_2 GetTotalLambda() => mTotalLambda;

	/// Save state of this constraint part
	public readonly void SaveState(StateRecorder stream) => stream.Write(mTotalLambda);

	/// Restore state of this constraint part
	public void RestoreState(StateRecorder stream) => stream.Read(ref mTotalLambda);

	private Vec3 mR1PlusUxN1;
	private Vec3 mR1PlusUxN2;
	private Vec3 mR2xN1;
	private Vec3 mR2xN2;
	private Vec3 mInvI1_R1PlusUxN1;
	private Vec3 mInvI1_R1PlusUxN2;
	private Vec3 mInvI2_R2xN1;
	private Vec3 mInvI2_R2xN2;
	private Matrix_2_2 mEffectiveMass;
	private Vector_2 mTotalLambda;
}
