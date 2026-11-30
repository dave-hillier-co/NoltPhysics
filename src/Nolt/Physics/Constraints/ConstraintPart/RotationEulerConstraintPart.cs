// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Constrains rotation around all axis so that only translation is allowed
///
/// Based on: "Constraints Derivation for Rigid Body Simulation in 3D" - Daniel Chappuis, section 2.5.1
///
/// Constraint equation (eq 129):
///
/// \f[C = \begin{bmatrix}\Delta\theta_x, \Delta\theta_y, \Delta\theta_z\end{bmatrix}\f]
///
/// Jacobian (eq 131):
///
/// \f[J = \begin{bmatrix}0 & -E & 0 & E\end{bmatrix}\f]
///
/// Used terms (here and below, everything in world space):\n
/// delta_theta_* = difference in rotation between initial rotation of bodies 1 and 2.\n
/// x1, x2 = center of mass for the bodies.\n
/// v = [v1, w1, v2, w2].\n
/// v1, v2 = linear velocity of body 1 and 2.\n
/// w1, w2 = angular velocity of body 1 and 2.\n
/// M = mass matrix, a diagonal matrix of the mass and inertia with diagonal [m1, I1, m2, I2].\n
/// \f$K^{-1} = \left( J M^{-1} J^T \right)^{-1}\f$ = effective mass.\n
/// b = velocity bias.\n
/// \f$\beta\f$ = baumgarte constant.\n
/// E = identity matrix.\n
/// </summary>
public struct RotationEulerConstraintPart
{
	/// <summary>
	/// Internal helper function to update velocities of bodies after Lagrange multiplier is calculated
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private readonly bool ApplyVelocityStep(Body body1, Body body2, Vec3 lambda)
	{
		// Apply impulse if delta is not zero
		if (lambda != Vec3.Zero())
		{
			// Calculate velocity change due to constraint
			//
			// Impulse:
			// P = J^T lambda
			//
			// Euler velocity integration:
			// v' = v + M^-1 P
			if (body1.IsDynamic)
				body1.GetMotionProperties().SubAngularVelocityStep(_invI1.Multiply3x3(lambda));
			if (body2.IsDynamic)
				body2.GetMotionProperties().AddAngularVelocityStep(_invI2.Multiply3x3(lambda));
			return true;
		}

		return false;
	}

	/// <summary>
	/// Return inverse of initial rotation from body 1 to body 2 in body 1 space
	/// </summary>
	public static Quat GetInvInitialOrientation(Body body1, Body body2) =>
		// q20 = q10 r0
		// <=> r0 = q10^-1 q20
		// <=> r0^-1 = q20^-1 q10
		//
		// where:
		//
		// q20 = initial orientation of body 2
		// q10 = initial orientation of body 1
		// r0 = initial rotation from body 1 to body 2
		body2.GetRotation().Conjugated() * body1.GetRotation();

	/// <summary>
	/// @brief Return inverse of initial rotation from body 1 to body 2 in body 1 space
	/// </summary>
	/// <param name="axisX1">Reference axis X for body 1</param>
	/// <param name="axisY1">Reference axis Y for body 1</param>
	/// <param name="axisX2">Reference axis X for body 2</param>
	/// <param name="axisY2">Reference axis Y for body 2</param>
	public static Quat GetInvInitialOrientationXY(Vec3 axisX1, Vec3 axisY1, Vec3 axisX2, Vec3 axisY2)
	{
		// Store inverse of initial rotation from body 1 to body 2 in body 1 space:
		//
		// q20 = q10 r0
		// <=> r0 = q10^-1 q20
		// <=> r0^-1 = q20^-1 q10
		//
		// where:
		//
		// q10, q20 = world space initial orientation of body 1 and 2
		// r0 = initial rotation from body 1 to body 2 in local space of body 1
		//
		// We can also write this in terms of the constraint matrices:
		//
		// q20 c2 = q10 c1
		// <=> q20 = q10 c1 c2^-1
		// => r0 = c1 c2^-1
		// <=> r0^-1 = c2 c1^-1
		//
		// where:
		//
		// c1, c2 = matrix that takes us from body 1 and 2 COM to constraint space 1 and 2
		if (axisX1 == axisX2 && axisY1 == axisY2)
		{
			// Axis are the same -> identity transform
			return Quat.Identity();
		}
		else
		{
			Mat44 constraint1 = new(new Vec4(axisX1, 0), new Vec4(axisY1, 0), new Vec4(axisX1.Cross(axisY1), 0), new Vec4(0, 0, 0, 1));
			Mat44 constraint2 = new(new Vec4(axisX2, 0), new Vec4(axisY2, 0), new Vec4(axisX2.Cross(axisY2), 0), new Vec4(0, 0, 0, 1));
			return constraint2.GetQuaternion() * constraint1.GetQuaternion().Conjugated();
		}
	}

	/// <summary>
	/// @brief Return inverse of initial rotation from body 1 to body 2 in body 1 space
	/// </summary>
	/// <param name="axisX1">Reference axis X for body 1</param>
	/// <param name="axisZ1">Reference axis Z for body 1</param>
	/// <param name="axisX2">Reference axis X for body 2</param>
	/// <param name="axisZ2">Reference axis Z for body 2</param>
	public static Quat GetInvInitialOrientationXZ(Vec3 axisX1, Vec3 axisZ1, Vec3 axisX2, Vec3 axisZ2)
	{
		// See comment at GetInvInitialOrientationXY
		if (axisX1 == axisX2 && axisZ1 == axisZ2)
		{
			return Quat.Identity();
		}
		else
		{
			Mat44 constraint1 = new(new Vec4(axisX1, 0), new Vec4(axisZ1.Cross(axisX1), 0), new Vec4(axisZ1, 0), new Vec4(0, 0, 0, 1));
			Mat44 constraint2 = new(new Vec4(axisX2, 0), new Vec4(axisZ2.Cross(axisX2), 0), new Vec4(axisZ2, 0), new Vec4(0, 0, 0, 1));
			return constraint2.GetQuaternion() * constraint1.GetQuaternion().Conjugated();
		}
	}

	/// <summary>
	/// Calculate properties used during the functions below
	/// </summary>
	public void CalculateConstraintProperties(Body body1, Mat44 rotation1, Body body2, Mat44 rotation2)
	{
		// Calculate properties used during constraint solving
		_invI1 = body1.IsDynamic ? body1.GetMotionProperties().GetInverseInertiaForRotationInlined(rotation1) : Mat44.Zero();
		_invI2 = body2.IsDynamic ? body2.GetMotionProperties().GetInverseInertiaForRotationInlined(rotation2) : Mat44.Zero();

		// Calculate effective mass: K^-1 = (J M^-1 J^T)^-1
		Mat44 inertiaSum = _invI1 + _invI2;
		if (!_effectiveMass.SetInversed3x3(inertiaSum))
		{
			// If a column is zero, the axis is locked and we set the column to identity.
			// This does not matter because any impulse will always be multiplied with _invI1 or _invI2 which will result in zero for the locked coordinate.
			Vec4 zero = Vec4.Zero();
			if (inertiaSum.GetColumn4(0) == zero)
				inertiaSum.SetColumn4(0, new Vec4(1, 0, 0, 0));
			if (inertiaSum.GetColumn4(1) == zero)
				inertiaSum.SetColumn4(1, new Vec4(0, 1, 0, 0));
			if (inertiaSum.GetColumn4(2) == zero)
				inertiaSum.SetColumn4(2, new Vec4(0, 0, 1, 0));
			if (!_effectiveMass.SetInversed3x3(inertiaSum))
				Deactivate();
		}
	}

	/// <summary>
	/// Deactivate this constraint
	/// </summary>
	public void Deactivate()
	{
		_effectiveMass = Mat44.Zero();
		_totalLambda = Vec3.Zero();
	}

	/// <summary>
	/// Check if constraint is active
	/// </summary>
	public readonly bool IsActive => _effectiveMass[3, 3] != 0.0f;

	/// <summary>
	/// Must be called from the WarmStartVelocityConstraint call to apply the previous frame's impulses
	/// </summary>
	public void WarmStart(Body body1, Body body2, float warmStartImpulseRatio)
	{
		_totalLambda *= warmStartImpulseRatio;
		ApplyVelocityStep(body1, body2, _totalLambda);
	}

	/// <summary>
	/// Iteratively update the velocity constraint. Makes sure d/dt C(...) = 0, where C is the constraint equation.
	/// </summary>
	public bool SolveVelocityConstraint(Body body1, Body body2)
	{
		// Calculate lagrange multiplier:
		//
		// lambda = -K^-1 (J v + b)
		Vec3 lambda = _effectiveMass.Multiply3x3(body1.GetAngularVelocity() - body2.GetAngularVelocity());
		_totalLambda += lambda;
		return ApplyVelocityStep(body1, body2, lambda);
	}

	/// <summary>
	/// Iteratively update the position constraint. Makes sure C(...) = 0.
	/// </summary>
	public readonly bool SolvePositionConstraint(Body body1, Body body2, Quat invInitialOrientation, float baumgarte)
	{
		// Calculate difference in rotation
		//
		// The rotation should be:
		//
		// q2 = q1 r0
		//
		// But because of drift the actual rotation is
		//
		// q2 = diff q1 r0
		// <=> diff = q2 r0^-1 q1^-1
		//
		// Where:
		// q1 = current rotation of body 1
		// q2 = current rotation of body 2
		// diff = error that needs to be reduced to zero
		Quat diff = body2.GetRotation() * invInitialOrientation * body1.GetRotation().Conjugated();

		// A quaternion can be seen as:
		//
		// q = [sin(theta / 2) * v, cos(theta/2)]
		//
		// Where:
		// v = rotation vector
		// theta = rotation angle
		//
		// If we assume theta is small (error is small) then sin(x) = x so an approximation of the error angles is:
		Vec3 error = 2.0f * diff.EnsureWPositive().GetXYZ();
		if (error != Vec3.Zero())
		{
			// Calculate lagrange multiplier (lambda) for Baumgarte stabilization:
			//
			// lambda = -K^-1 * beta / dt * C
			//
			// We should divide by inDeltaTime, but we should multiply by inDeltaTime in the Euler step below so they're cancelled out
			Vec3 lambda = -baumgarte * _effectiveMass * error;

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
				body1.SubRotationStepInlined(_invI1.Multiply3x3(lambda));
			if (body2.IsDynamic)
				body2.AddRotationStepInlined(_invI2.Multiply3x3(lambda));
			return true;
		}

		return false;
	}

	/// <summary>
	/// Return lagrange multiplier
	/// </summary>
	public readonly Vec3 TotalLambda => _totalLambda;

	/// <summary>
	/// Save state of this constraint part
	/// </summary>
	public readonly void SaveState(StateRecorder stream) => stream.Write(_totalLambda);

	/// <summary>
	/// Restore state of this constraint part
	/// </summary>
	public void RestoreState(StateRecorder stream) => stream.Read(ref _totalLambda);

	private Mat44 _invI1;
	private Mat44 _invI2;
	private Mat44 _effectiveMass;
	private Vec3 _totalLambda;

	public RotationEulerConstraintPart()
	{
		_totalLambda = Vec3.Zero();
	}
}
