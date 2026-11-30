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
	private readonly bool ApplyVelocityStep(Body body1, Body body2, Vec3 worldSpaceAxis, float lambda)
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
			if (body1.IsDynamic)
			{
				MotionProperties mp1 = body1.MotionPropertiesUnchecked;
				mp1.SubLinearVelocityStep(mp1.GetInverseMass() * impulse);
				mp1.SubAngularVelocityStep(lambda * Vec3.LoadFloat3Unsafe(_invI1_R1PlusUxAxis));
			}
			if (body2.IsDynamic)
			{
				MotionProperties mp2 = body2.MotionPropertiesUnchecked;
				mp2.AddLinearVelocityStep(mp2.GetInverseMass() * impulse);
				mp2.AddAngularVelocityStep(lambda * Vec3.LoadFloat3Unsafe(_invI2_R2xAxis));
			}
			return true;
		}

		return false;
	}

	/// <summary>
	/// Internal helper function to calculate the inverse effective mass
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private float CalculateInverseEffectiveMass(Body body1, Vec3 r1PlusU, Body body2, Vec3 r2, Vec3 worldSpaceAxis)
	{
		JPH.Assert(worldSpaceAxis.IsNormalized(1.0e-5f));

		// Calculate inverse effective mass: K = J M^-1 J^T
		float invEffectiveMass;

		if (!body1.IsStatic)
		{
			Vec3 r1PlusUXAxis = r1PlusU.Cross(worldSpaceAxis);
			r1PlusUXAxis.StoreFloat3(out _r1PlusUxAxis);

			if (body1.IsDynamic)
			{
				MotionProperties mp1 = body1.MotionPropertiesUnchecked;
				Vec3 invi1R1PlusUXAxis = mp1.MultiplyWorldSpaceInverseInertiaByVector(body1.GetRotation(), r1PlusUXAxis);
				invi1R1PlusUXAxis.StoreFloat3(out _invI1_R1PlusUxAxis);

				invEffectiveMass = mp1.GetInverseMass() + invi1R1PlusUXAxis.Dot(r1PlusUXAxis);
			}
			else
			{
				#if DEBUG
				Vec3.NaN().StoreFloat3(out _invI1_R1PlusUxAxis);
				#endif

				invEffectiveMass = 0.0f;
			}
		}
		else
		{
			#if DEBUG
			Vec3.NaN().StoreFloat3(out _r1PlusUxAxis);
			#endif
			#if DEBUG
			Vec3.NaN().StoreFloat3(out _invI1_R1PlusUxAxis);
			#endif

			invEffectiveMass = 0.0f;
		}

		if (!body2.IsStatic)
		{
			Vec3 r2XAxis = r2.Cross(worldSpaceAxis);
			r2XAxis.StoreFloat3(out _r2xAxis);

			if (body2.IsDynamic)
			{
				MotionProperties mp2 = body2.MotionPropertiesUnchecked;
				Vec3 invi2R2XAxis = mp2.MultiplyWorldSpaceInverseInertiaByVector(body2.GetRotation(), r2XAxis);
				invi2R2XAxis.StoreFloat3(out _invI2_R2xAxis);

				invEffectiveMass += mp2.GetInverseMass() + invi2R2XAxis.Dot(r2XAxis);
			}
			else
			{
				#if DEBUG
				Vec3.NaN().StoreFloat3(out _invI2_R2xAxis);
				#endif
			}
		}
		else
		{
			#if DEBUG
			Vec3.NaN().StoreFloat3(out _r2xAxis);
			#endif
			#if DEBUG
			Vec3.NaN().StoreFloat3(out _invI2_R2xAxis);
			#endif
		}

		return invEffectiveMass;
	}

	/// <summary>
	/// Calculate properties used during the functions below. Creates a constraint without spring.
	/// </summary>
	/// <param name="body1">The first body that this constraint is attached to</param>
	/// <param name="body2">The second body that this constraint is attached to</param>
	/// <param name="r1PlusU">See equations above (r1 + u)</param>
	/// <param name="r2">See equations above (r2)</param>
	/// <param name="worldSpaceAxis">Axis along which the constraint acts (normalized, pointing from body 1 to 2)</param>
	/// <param name="bias">Bias term (b) for the constraint impulse: lambda = J v + b</param>
	public void CalculateConstraintProperties(Body body1, Vec3 r1PlusU, Body body2, Vec3 r2, Vec3 worldSpaceAxis, float bias = 0.0f)
	{
		float invEffectiveMass = CalculateInverseEffectiveMass(body1, r1PlusU, body2, r2, worldSpaceAxis);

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
	/// <param name="r1PlusU">See equations above (r1 + u)</param>
	/// <param name="r2">See equations above (r2)</param>
	/// <param name="worldSpaceAxis">Axis along which the constraint acts (normalized, pointing from body 1 to 2)</param>
	/// <param name="bias">Bias term (b) for the constraint impulse: lambda = J v + b</param>
	/// <param name="c">Value of the constraint equation (C).</param>
	/// <param name="frequency">Oscillation frequency (Hz).</param>
	/// <param name="damping">Damping factor (0 = no damping, 1 = critical damping).</param>
	public void CalculateConstraintPropertiesWithFrequencyAndDamping(float deltaTime, Body body1, Vec3 r1PlusU, Body body2, Vec3 r2, Vec3 worldSpaceAxis, float bias, float c, float frequency, float damping)
	{
		float invEffectiveMass = CalculateInverseEffectiveMass(body1, r1PlusU, body2, r2, worldSpaceAxis);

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
	/// Calculate properties used during the functions below. Set frequency and damping to zero if you don't want to drive using a spring.
	/// </summary>
	/// <param name="deltaTime">Time step</param>
	/// <param name="body1">The first body that this constraint is attached to</param>
	/// <param name="body2">The second body that this constraint is attached to</param>
	/// <param name="r1PlusU">See equations above (r1 + u)</param>
	/// <param name="r2">See equations above (r2)</param>
	/// <param name="worldSpaceAxis">Axis along which the constraint acts (normalized, pointing from body 1 to 2)</param>
	/// <param name="bias">Bias term (b) for the constraint impulse: lambda = J v + b</param>
	/// <param name="c">Value of the constraint equation (C).</param>
	/// <param name="stiffness">Spring stiffness k.</param>
	/// <param name="damping">Spring damping coefficient c.</param>
	public void CalculateConstraintPropertiesWithStiffnessAndDamping(float deltaTime, Body body1, Vec3 r1PlusU, Body body2, Vec3 r2, Vec3 worldSpaceAxis, float bias, float c, float stiffness, float damping)
	{
		float invEffectiveMass = CalculateInverseEffectiveMass(body1, r1PlusU, body2, r2, worldSpaceAxis);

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
	public void CalculateConstraintPropertiesWithSettingsForLimit(float deltaTime, Body body1, Vec3 r1PlusU, Body body2, Vec3 r2, Vec3 worldSpaceAxis, float bias, float c, in SpringSettings springSettings)
	{
		float invEffectiveMass = CalculateInverseEffectiveMass(body1, r1PlusU, body2, r2, worldSpaceAxis);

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
	public void CalculateConstraintPropertiesWithSettingsForMotor(float deltaTime, Body body1, Vec3 r1PlusU, Body body2, Vec3 r2, Vec3 worldSpaceAxis, float bias, float c, in SpringSettings springSettings)
	{
		JPH.Assert(springSettings.HasStiffnessOrDamping);

		float invEffectiveMass = CalculateInverseEffectiveMass(body1, r1PlusU, body2, r2, worldSpaceAxis);

		if (invEffectiveMass < FLT_MIN)
			Deactivate();
		else
			_springPart.CalculateSpringPropertiesWithSettings(deltaTime, invEffectiveMass, bias, c, springSettings, out _effectiveMass);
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
	/// <param name="worldSpaceAxis">Axis along which the constraint acts (normalized)</param>
	/// <param name="warmStartImpulseRatio">Ratio of new step to old time step (dt_new / dt_old) for scaling the lagrange multiplier of the previous frame</param>
	public void WarmStart(Body body1, Body body2, Vec3 worldSpaceAxis, float warmStartImpulseRatio)
	{
		_totalLambda *= warmStartImpulseRatio;

		ApplyVelocityStep(body1, body2, worldSpaceAxis, _totalLambda);
	}

	/// <summary>
	/// Iteratively update the velocity constraint. Makes sure d/dt C(...) = 0, where C is the constraint equation.
	/// </summary>
	/// <param name="body1">The first body that this constraint is attached to</param>
	/// <param name="body2">The second body that this constraint is attached to</param>
	/// <param name="worldSpaceAxis">Axis along which the constraint acts (normalized)</param>
	/// <param name="minLambda">Minimum value of constraint impulse to apply (N s)</param>
	/// <param name="maxLambda">Maximum value of constraint impulse to apply (N s)</param>
	public bool SolveVelocityConstraint(Body body1, Body body2, Vec3 worldSpaceAxis, float minLambda, float maxLambda)
	{
		// Calculate jacobian multiplied by linear velocity
		Vec3 acc;
		if (!body1.IsStatic)
		{
			MotionProperties mp1 = body1.MotionPropertiesUnchecked;

			if (!body2.IsStatic)
			{
				MotionProperties mp2 = body2.MotionPropertiesUnchecked;
				acc = worldSpaceAxis * (mp1.GetLinearVelocity() - mp2.GetLinearVelocity());
				acc -= Vec3.LoadFloat3Unsafe(_r2xAxis) * mp2.GetAngularVelocity();
			}
			else
				acc = worldSpaceAxis * mp1.GetLinearVelocity();

			acc += Vec3.LoadFloat3Unsafe(_r1PlusUxAxis) * mp1.GetAngularVelocity();
		}
		else
		{
			JPH.Assert(!body2.IsStatic);
			MotionProperties mp2 = body2.MotionPropertiesUnchecked;
			acc = worldSpaceAxis * (-mp2.GetLinearVelocity());
			acc -= Vec3.LoadFloat3Unsafe(_r2xAxis) * mp2.GetAngularVelocity();
		}

		float jv = acc.ReduceSum();

		// Lagrange multiplier is:
		//
		// lambda = -K^-1 (J v + b)
		float lambda = _effectiveMass * (jv - _springPart.GetBias(_totalLambda));
		float newLambda = Clamp(_totalLambda + lambda, minLambda, maxLambda); // Clamp impulse
		lambda = newLambda - _totalLambda; // Lambda potentially got clamped, calculate the new impulse to apply
		_totalLambda = newLambda; // Store accumulated impulse

		return ApplyVelocityStep(body1, body2, worldSpaceAxis, lambda);
	}

	/// <summary>
	/// Return lagrange multiplier
	/// </summary>
	public readonly float TotalLambda => _totalLambda;

	/// <summary>
	/// Iteratively update the position constraint. Makes sure C(...) = 0.
	/// </summary>
	/// <param name="body1">The first body that this constraint is attached to</param>
	/// <param name="body2">The second body that this constraint is attached to</param>
	/// <param name="worldSpaceAxis">Axis along which the constraint acts (normalized)</param>
	/// <param name="c">Value of the constraint equation (C)</param>
	/// <param name="baumgarte">Baumgarte constant (fraction of the error to correct)</param>
	public readonly bool SolvePositionConstraint(Body body1, Body body2, Vec3 worldSpaceAxis, float c, float baumgarte)
	{
		// Only apply position constraint when the constraint is hard, otherwise the velocity bias will fix the constraint
		if (c != 0.0f && !_springPart.IsActive)
		{
			// Calculate lagrange multiplier (lambda) for Baumgarte stabilization:
			//
			// lambda = -K^-1 * beta / dt * C
			//
			// We should divide by deltaTime, but we should multiply by inDeltaTime in the Euler step below so they're cancelled out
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
			Vec3 impulse = lambda * worldSpaceAxis;
			if (body1.IsDynamic)
			{
				body1.SubPositionStep(body1.MotionPropertiesUnchecked.GetInverseMass() * impulse);
				body1.SubRotationStep(lambda * Vec3.LoadFloat3Unsafe(_invI1_R1PlusUxAxis));
			}
			if (body2.IsDynamic)
			{
				body2.AddPositionStep(body2.MotionPropertiesUnchecked.GetInverseMass() * impulse);
				body2.AddRotationStep(lambda * Vec3.LoadFloat3Unsafe(_invI2_R2xAxis));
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

	private Float3 _r1PlusUxAxis;
	private Float3 _r2xAxis;
	private Float3 _invI1_R1PlusUxAxis;
	private Float3 _invI2_R2xAxis;
	private float _effectiveMass = 0.0f;
	private SpringPart _springPart;
	private float _totalLambda = 0.0f;
}
