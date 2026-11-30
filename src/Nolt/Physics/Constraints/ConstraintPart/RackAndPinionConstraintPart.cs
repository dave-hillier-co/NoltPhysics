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
			body1.GetMotionProperties().AddAngularVelocityStep(lambda * _invI1_A);
			body2.GetMotionProperties().SubLinearVelocityStep(lambda * _ratio_InvM2_B);
			return true;
		}

		return false;
	}

	/// <summary>
	/// Calculate properties used during the functions below
	/// </summary>
	/// <param name="body1">The first body that this constraint is attached to</param>
	/// <param name="body2">The second body that this constraint is attached to</param>
	/// <param name="worldSpaceHingeAxis">The axis around which body 1 rotates</param>
	/// <param name="worldSpaceSliderAxis">The axis along which body 2 slides</param>
	/// <param name="ratio">The ratio between rotation and translation</param>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void CalculateConstraintProperties(Body body1, Vec3 worldSpaceHingeAxis, Body body2, Vec3 worldSpaceSliderAxis, float ratio)
	{
		JPH.Assert(worldSpaceHingeAxis.IsNormalized(1.0e-4f));
		JPH.Assert(worldSpaceSliderAxis.IsNormalized(1.0e-4f));

		// Calculate: I1^-1 a
		_invI1_A = body1.GetMotionProperties().MultiplyWorldSpaceInverseInertiaByVector(body1.GetRotation(), worldSpaceHingeAxis);

		// Calculate: r/m2 b
		float ratioInvM2 = ratio * body2.GetMotionProperties().GetInverseMass();
		_ratio_InvM2_B = ratioInvM2 * worldSpaceSliderAxis;

		// K^-1 = 1 / (J M^-1 J^T) = 1 / (a^T I1^-1 a + 1/m2 * r^2 * b . b)
		float invEffectiveMass = worldSpaceHingeAxis.Dot(_invI1_A) + ratioInvM2 * ratio;
		if (invEffectiveMass < FLT_MIN)
			Deactivate();
		else
			_effectiveMass = 1.0f / invEffectiveMass;
	}

	/// <summary>
	/// Deactivate this constraint
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void Deactivate()
	{
		_effectiveMass = 0.0f;
		_totalLambda = 0.0f;
	}

	/// <summary>
	/// Check if constraint is active
	/// </summary>
	public readonly bool IsActive { [MethodImpl(MethodImplOptions.AggressiveInlining)] get => _effectiveMass != 0.0f; }

	/// <summary>
	/// Must be called from the WarmStartVelocityConstraint call to apply the previous frame's impulses
	/// </summary>
	/// <param name="body1">The first body that this constraint is attached to</param>
	/// <param name="body2">The second body that this constraint is attached to</param>
	/// <param name="warmStartImpulseRatio">Ratio of new step to old time step (dt_new / dt_old) for scaling the lagrange multiplier of the previous frame</param>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void WarmStart(Body body1, Body body2, float warmStartImpulseRatio)
	{
		_totalLambda *= warmStartImpulseRatio;
		ApplyVelocityStep(body1, body2, _totalLambda);
	}

	/// <summary>
	/// Iteratively update the velocity constraint. Makes sure d/dt C(...) = 0, where C is the constraint equation.
	/// </summary>
	/// <param name="body1">The first body that this constraint is attached to</param>
	/// <param name="body2">The second body that this constraint is attached to</param>
	/// <param name="worldSpaceHingeAxis">The axis around which body 1 rotates</param>
	/// <param name="worldSpaceSliderAxis">The axis along which body 2 slides</param>
	/// <param name="ratio">The ratio between rotation and translation</param>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public bool SolveVelocityConstraint(Body body1, Vec3 worldSpaceHingeAxis, Body body2, Vec3 worldSpaceSliderAxis, float ratio)
	{
		// Lagrange multiplier is:
		//
		// lambda = -K^-1 (J v + b)
		float lambda = _effectiveMass * (ratio * worldSpaceSliderAxis.Dot(body2.GetLinearVelocity()) - worldSpaceHingeAxis.Dot(body1.GetAngularVelocity()));
		_totalLambda += lambda; // Store accumulated impulse

		return ApplyVelocityStep(body1, body2, lambda);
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
	/// <param name="c">Value of the constraint equation (C)</param>
	/// <param name="baumgarte">Baumgarte constant (fraction of the error to correct)</param>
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
				body1.AddRotationStepInlined(lambda * _invI1_A);
			if (body2.IsDynamic)
				body2.SubPositionStep(lambda * _ratio_InvM2_B);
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

	private Vec3 _invI1_A;
	private Vec3 _ratio_InvM2_B;
	private float _effectiveMass = 0.0f;
	private float _totalLambda = 0.0f;
}
