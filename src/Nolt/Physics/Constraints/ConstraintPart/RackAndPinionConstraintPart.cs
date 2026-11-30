// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Constraint that constrains a rotation to a translation
///
/// Constraint equation:
///
/// C = Theta(t) - r d(t)
///
/// Derivative:
///
/// d/dt C = 0
/// <=> w1 . a - r v2 . b = 0
///
/// Jacobian:
///
/// \f[J = \begin{bmatrix}0 &amp; a^T &amp; -r b^T &amp; 0\end{bmatrix}\f]
///
/// Used terms (here and below, everything in world space):\n
/// a = axis around which body 1 rotates (normalized).\n
/// b = axis along which body 2 slides (normalized).\n
/// Theta(t) = rotation around a of body 1.\n
/// d(t) = distance body 2 slides.\n
/// r = ratio between rotation and translation.\n
/// v = [v1, w1, v2, w2].\n
/// v1, v2 = linear velocity of body 1 and 2.\n
/// w1, w2 = angular velocity of body 1 and 2.\n
/// M = mass matrix, a diagonal matrix of the mass and inertia with diagonal [m1, I1, m2, I2].\n
/// \f$K^{-1} = \left( J M^{-1} J^T \right)^{-1}\f$ = effective mass.\n
/// \f$\beta\f$ = baumgarte constant.
/// </summary>
public struct RackAndPinionConstraintPart
{
	public RackAndPinionConstraintPart()
	{
	}

	/// <summary>
	/// Internal helper function to update velocities of bodies after Lagrange multiplier is calculated
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private readonly bool ApplyVelocityStep(Body body1, Body body2, float lambda)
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
			body1.GetMotionProperties().AddAngularVelocityStep(lambda * mInvI1_A);
			body2.GetMotionProperties().SubLinearVelocityStep(lambda * mRatio_InvM2_B);
			return true;
		}

		return false;
	}

	/// <summary>
	/// Calculate properties used during the functions below
	/// @param inBody1 The first body that this constraint is attached to
	/// @param inBody2 The second body that this constraint is attached to
	/// @param inWorldSpaceHingeAxis The axis around which body 1 rotates
	/// @param inWorldSpaceSliderAxis The axis along which body 2 slides
	/// @param inRatio The ratio between rotation and translation
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void CalculateConstraintProperties(Body body1, Vec3Arg worldSpaceHingeAxis, Body body2, Vec3Arg worldSpaceSliderAxis, float ratio)
	{
		JPH.Assert(worldSpaceHingeAxis.IsNormalized(1.0e-4f));
		JPH.Assert(worldSpaceSliderAxis.IsNormalized(1.0e-4f));

		// Calculate: I1^-1 a
		mInvI1_A = body1.GetMotionProperties().MultiplyWorldSpaceInverseInertiaByVector(body1.GetRotation(), worldSpaceHingeAxis);

		// Calculate: r/m2 b
		float ratio_inv_m2 = ratio * body2.GetMotionProperties().GetInverseMass();
		mRatio_InvM2_B = ratio_inv_m2 * worldSpaceSliderAxis;

		// K^-1 = 1 / (J M^-1 J^T) = 1 / (a^T I1^-1 a + 1/m2 * r^2 * b . b)
		float inv_effective_mass = worldSpaceHingeAxis.Dot(mInvI1_A) + ratio_inv_m2 * ratio;
		if (inv_effective_mass < FLT_MIN)
			Deactivate();
		else
			mEffectiveMass = 1.0f / inv_effective_mass;
	}

	/// <summary>
	/// Deactivate this constraint
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void Deactivate()
	{
		mEffectiveMass = 0.0f;
		mTotalLambda = 0.0f;
	}

	/// <summary>
	/// Check if constraint is active
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool IsActive() => mEffectiveMass != 0.0f;

	/// <summary>
	/// Must be called from the WarmStartVelocityConstraint call to apply the previous frame's impulses
	/// @param ioBody1 The first body that this constraint is attached to
	/// @param ioBody2 The second body that this constraint is attached to
	/// @param inWarmStartImpulseRatio Ratio of new step to old time step (dt_new / dt_old) for scaling the lagrange multiplier of the previous frame
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void WarmStart(Body body1, Body body2, float warmStartImpulseRatio)
	{
		mTotalLambda *= warmStartImpulseRatio;
		ApplyVelocityStep(body1, body2, mTotalLambda);
	}

	/// <summary>
	/// Iteratively update the velocity constraint. Makes sure d/dt C(...) = 0, where C is the constraint equation.
	/// @param ioBody1 The first body that this constraint is attached to
	/// @param ioBody2 The second body that this constraint is attached to
	/// @param inWorldSpaceHingeAxis The axis around which body 1 rotates
	/// @param inWorldSpaceSliderAxis The axis along which body 2 slides
	/// @param inRatio The ratio between rotation and translation
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public bool SolveVelocityConstraint(Body body1, Vec3Arg worldSpaceHingeAxis, Body body2, Vec3Arg worldSpaceSliderAxis, float ratio)
	{
		// Lagrange multiplier is:
		//
		// lambda = -K^-1 (J v + b)
		float lambda = mEffectiveMass * (ratio * worldSpaceSliderAxis.Dot(body2.GetLinearVelocity()) - worldSpaceHingeAxis.Dot(body1.GetAngularVelocity()));
		mTotalLambda += lambda; // Store accumulated impulse

		return ApplyVelocityStep(body1, body2, lambda);
	}

	/// <summary>
	/// Return lagrange multiplier
	/// </summary>
	public readonly float GetTotalLambda() => mTotalLambda;

	/// <summary>
	/// Iteratively update the position constraint. Makes sure C(...) == 0.
	/// @param ioBody1 The first body that this constraint is attached to
	/// @param ioBody2 The second body that this constraint is attached to
	/// @param inC Value of the constraint equation (C)
	/// @param inBaumgarte Baumgarte constant (fraction of the error to correct)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool SolvePositionConstraint(Body body1, Body body2, float c, float baumgarte)
	{
		// Only apply position constraint when the constraint is hard, otherwise the velocity bias will fix the constraint
		if (c != 0.0f)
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
			if (body1.IsDynamic())
				body1.AddRotationStepInlined(lambda * mInvI1_A);
			if (body2.IsDynamic())
				body2.SubPositionStep(lambda * mRatio_InvM2_B);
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

	private Vec3 mInvI1_A;
	private Vec3 mRatio_InvM2_B;
	private float mEffectiveMass = 0.0f;
	private float mTotalLambda = 0.0f;
}
