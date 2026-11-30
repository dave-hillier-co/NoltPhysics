// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Constraint that constrains rotation along 1 axis
///
/// Based on: "Constraints Derivation for Rigid Body Simulation in 3D" - Daniel Chappuis, see section 2.4.5
///
/// Constraint equation (eq 108):
///
/// \f[C = \theta(t) - \theta_{min}\f]
///
/// Jacobian (eq 109):
///
/// \f[J = \begin{bmatrix}0 &amp; -a^T &amp; 0 &amp; a^T\end{bmatrix}\f]
///
/// Used terms (here and below, everything in world space):\n
/// a = axis around which rotation is constrained (normalized).\n
/// x1, x2 = center of mass for the bodies.\n
/// v = [v1, w1, v2, w2].\n
/// v1, v2 = linear velocity of body 1 and 2.\n
/// w1, w2 = angular velocity of body 1 and 2.\n
/// M = mass matrix, a diagonal matrix of the mass and inertia with diagonal [m1, I1, m2, I2].\n
/// \f$K^{-1} = \left( J M^{-1} J^T \right)^{-1}\f$ = effective mass.\n
/// b = velocity bias.\n
/// \f$\beta\f$ = baumgarte constant.
/// </summary>
public struct AngleConstraintPart
{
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
			if (body1.IsDynamic)
				body1.GetMotionProperties().SubAngularVelocityStep(lambda * _invI1_Axis);
			if (body2.IsDynamic)
				body2.GetMotionProperties().AddAngularVelocityStep(lambda * _invI2_Axis);
			return true;
		}

		return false;
	}

	/// <summary>
	/// Internal helper function to calculate the inverse effective mass
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private float CalculateInverseEffectiveMass(Body body1, Body body2, Vec3 worldSpaceAxis)
	{
		JPH.Assert(worldSpaceAxis.IsNormalized(1.0e-4f));

		// Calculate properties used below
		_invI1_Axis = body1.IsDynamic ? body1.GetMotionProperties().MultiplyWorldSpaceInverseInertiaByVector(body1.GetRotation(), worldSpaceAxis) : Vec3.Zero();
		_invI2_Axis = body2.IsDynamic ? body2.GetMotionProperties().MultiplyWorldSpaceInverseInertiaByVector(body2.GetRotation(), worldSpaceAxis) : Vec3.Zero();

		// Calculate inverse effective mass: K = J M^-1 J^T
		return worldSpaceAxis.Dot(_invI1_Axis + _invI2_Axis);
	}

	/// <summary>
	/// Calculate properties used during the functions below. Creates a constraint without spring.
	/// Set the following terms to zero if you don't want to drive the constraint to zero with a spring:
	/// </summary>
	/// <param name="body1">The first body that this constraint is attached to</param>
	/// <param name="body2">The second body that this constraint is attached to</param>
	/// <param name="worldSpaceAxis">The axis of rotation along which the constraint acts (normalized)</param>
	/// <param name="bias">Bias term (b) for the constraint impulse: lambda = J v + b</param>
	public void CalculateConstraintProperties(Body body1, Body body2, Vec3 worldSpaceAxis, float bias = 0.0f)
	{
		float invEffectiveMass = CalculateInverseEffectiveMass(body1, body2, worldSpaceAxis);

		if (invEffectiveMass < FLT_MIN)
			Deactivate();
		else
		{
			_effectiveMass = 1.0f / invEffectiveMass;
			_springPart.CalculateSpringPropertiesWithBias(bias);
		}
	}

	/// <summary>
	/// Calculate properties used during the functions below. Set frequency to zero if you don't want to drive using a spring.
	/// </summary>
	/// <param name="deltaTime">Time step</param>
	/// <param name="body1">The first body that this constraint is attached to</param>
	/// <param name="body2">The second body that this constraint is attached to</param>
	/// <param name="worldSpaceAxis">The axis of rotation along which the constraint acts (normalized)</param>
	/// <param name="bias">Bias term (b) for the constraint impulse: lambda = J v + b</param>
	/// <param name="c">Value of the constraint equation (C)</param>
	/// <param name="frequency">Oscillation frequency (Hz)</param>
	/// <param name="damping">Damping factor (0 = no damping, 1 = critical damping)</param>
	public void CalculateConstraintPropertiesWithFrequencyAndDamping(float deltaTime, Body body1, Body body2, Vec3 worldSpaceAxis, float bias, float c, float frequency, float damping)
	{
		float invEffectiveMass = CalculateInverseEffectiveMass(body1, body2, worldSpaceAxis);

		if (invEffectiveMass < FLT_MIN)
			Deactivate();
		else if (frequency > 0.0f)
			_springPart.CalculateSpringPropertiesWithFrequencyAndDamping(deltaTime, invEffectiveMass, bias, c, frequency, damping, out _effectiveMass);
		else
		{
			_effectiveMass = 1.0f / invEffectiveMass;
			_springPart.CalculateSpringPropertiesWithBias(bias);
		}
	}

	/// <summary>
	/// Calculate properties used during the functions below. Set stiffness and damping to zero if you don't want to drive using a spring.
	/// </summary>
	/// <param name="deltaTime">Time step</param>
	/// <param name="body1">The first body that this constraint is attached to</param>
	/// <param name="body2">The second body that this constraint is attached to</param>
	/// <param name="worldSpaceAxis">The axis of rotation along which the constraint acts (normalized)</param>
	/// <param name="bias">Bias term (b) for the constraint impulse: lambda = J v + b</param>
	/// <param name="c">Value of the constraint equation (C)</param>
	/// <param name="stiffness">Spring stiffness k.</param>
	/// <param name="damping">Spring damping coefficient c.</param>
	public void CalculateConstraintPropertiesWithStiffnessAndDamping(float deltaTime, Body body1, Body body2, Vec3 worldSpaceAxis, float bias, float c, float stiffness, float damping)
	{
		float invEffectiveMass = CalculateInverseEffectiveMass(body1, body2, worldSpaceAxis);

		if (invEffectiveMass < FLT_MIN)
			Deactivate();
		else if (stiffness > 0.0f || damping > 0.0f)
			_springPart.CalculateSpringPropertiesWithStiffnessAndDamping(deltaTime, invEffectiveMass, bias, c, stiffness, damping, out _effectiveMass);
		else
		{
			_effectiveMass = 1.0f / invEffectiveMass;
			_springPart.CalculateSpringPropertiesWithBias(bias);
		}
	}

	/// <summary>
	/// Calculate properties used during the functions below based on springSettings.
	/// Turns to a hard limit when springSettings has stiffness / frequency = 0
	/// </summary>
	public void CalculateConstraintPropertiesWithSettingsForLimit(float deltaTime, Body body1, Body body2, Vec3 worldSpaceAxis, float bias, float c, in SpringSettings springSettings)
	{
		float invEffectiveMass = CalculateInverseEffectiveMass(body1, body2, worldSpaceAxis);

		if (invEffectiveMass < FLT_MIN)
			Deactivate();
		else if (!springSettings.HasStiffness)
		{
			_effectiveMass = 1.0f / invEffectiveMass;
			_springPart.CalculateSpringPropertiesWithBias(bias);
		}
		else
			_springPart.CalculateSpringPropertiesWithSettings(deltaTime, invEffectiveMass, bias, c, springSettings, out _effectiveMass);
	}

	/// <summary>
	/// Calculate properties used during the functions below based on springSettings.
	/// Assumes the spring has either stiffness or damping.
	/// </summary>
	public void CalculateConstraintPropertiesWithSettingsForMotor(float deltaTime, Body body1, Body body2, Vec3 worldSpaceAxis, float bias, float c, in SpringSettings springSettings)
	{
		JPH.Assert(springSettings.HasStiffnessOrDamping);

		float invEffectiveMass = CalculateInverseEffectiveMass(body1, body2, worldSpaceAxis);

		if (invEffectiveMass < FLT_MIN)
			Deactivate();
		else
			_springPart.CalculateSpringPropertiesWithSettings(deltaTime, invEffectiveMass, bias, c, springSettings, out _effectiveMass);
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
	/// <param name="worldSpaceAxis">The axis of rotation along which the constraint acts (normalized)</param>
	/// <param name="minLambda">Minimum angular impulse to apply (N m s)</param>
	/// <param name="maxLambda">Maximum angular impulse to apply (N m s)</param>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public bool SolveVelocityConstraint(Body body1, Body body2, Vec3 worldSpaceAxis, float minLambda, float maxLambda)
	{
		// Lagrange multiplier is:
		//
		// lambda = -K^-1 (J v + b)
		float lambda = _effectiveMass * (worldSpaceAxis.Dot(body1.GetAngularVelocity() - body2.GetAngularVelocity()) - _springPart.GetBias(_totalLambda));
		float newLambda = Clamp(_totalLambda + lambda, minLambda, maxLambda); // Clamp impulse
		lambda = newLambda - _totalLambda; // Lambda potentially got clamped, calculate the new impulse to apply
		_totalLambda = newLambda; // Store accumulated impulse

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
	public readonly bool SolvePositionConstraint(Body body1, Body body2, float c, float baumgarte)
	{
		// Only apply position constraint when the constraint is hard, otherwise the velocity bias will fix the constraint
		if (c != 0.0f && !_springPart.IsActive)
		{
			// Calculate lagrange multiplier (lambda) for Baumgarte stabilization:
			//
			// lambda = -K^-1 * beta / dt * C
			//
			// We should divide by deltaTime, but we should multiply by deltaTime in the Euler step below so they're cancelled out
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
				body1.SubRotationStepInlined(lambda * _invI1_Axis);
			if (body2.IsDynamic)
				body2.AddRotationStepInlined(lambda * _invI2_Axis);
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

	public AngleConstraintPart()
	{
	}

	private Vec3 _invI1_Axis;
	private Vec3 _invI2_Axis;
	private float _effectiveMass = 0.0f;
	private SpringPart _springPart;
	private float _totalLambda = 0.0f;
}
