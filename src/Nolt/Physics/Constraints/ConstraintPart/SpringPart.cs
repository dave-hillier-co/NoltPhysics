// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// potential divide by 0 - caused by line: effectiveMass = 1.0f / invEffectiveMass, note that JPH_NAMESPACE_BEGIN already pushes the warning state

/// <summary>
/// Class used in other constraint parts to calculate the required bias factor in the lagrange multiplier for creating springs
/// </summary>
public struct SpringPart
{
	public SpringPart() { }

	/// <summary>
	/// Turn off the spring and set a bias only
	/// </summary>
	/// <param name="bias">Bias term (b) for the constraint impulse: lambda = J v + b</param>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void CalculateSpringPropertiesWithBias(float bias)
	{
		_softness = 0.0f;
		_bias = bias;
	}

	/// <summary>
	/// Calculate spring properties with spring Stiffness (k) and damping (c), this is based on the spring equation: F = -k * x - c * v
	/// </summary>
	/// <param name="deltaTime">Time step</param>
	/// <param name="invEffectiveMass">Inverse effective mass K</param>
	/// <param name="bias">Bias term (b) for the constraint impulse: lambda = J v + b</param>
	/// <param name="c">Value of the constraint equation (C).</param>
	/// <param name="stiffness">Spring stiffness k.</param>
	/// <param name="damping">Spring damping coefficient c.</param>
	/// <param name="effectiveMass">On return, this contains the new effective mass K^-1</param>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void CalculateSpringPropertiesWithStiffnessAndDamping(float deltaTime, float invEffectiveMass, float bias, float c, float stiffness, float damping, out float effectiveMass)
	{
		JPH.Assert(stiffness > 0.0f || damping > 0.0f);

		// Soft constraints as per: Soft Constraints: Reinventing The Spring - Erin Catto - GDC 2011

		// Note that the calculation of beta and gamma below are based on the solution of an implicit Euler integration scheme
		// This scheme is unconditionally stable but has built in damping, so even when you set the damping ratio to 0 there will still
		// be damping. See page 16 and 32.

		// Calculate softness (gamma in the slides)
		// See page 34 and note that the gamma needs to be divided by delta time since we're working with impulses rather than forces:
		// softness = 1 / (dt * (c + dt * k))
		// Note that the spring stiffness is k and the spring damping is c
		_softness = 1.0f / (deltaTime * (damping + deltaTime * stiffness));

		// Calculate bias factor (baumgarte stabilization):
		// beta = dt * k / (c + dt * k) = dt * k^2 * softness
		// b = beta / dt * C = dt * k * softness * C
		_bias = bias + deltaTime * stiffness * _softness * c;

		// Update the effective mass, see post by Erin Catto: http://www.bulletphysics.org/Bullet/phpBB3/viewtopic.php?f=4&t=1354
		//
		// Newton's Law:
		// M * (v2 - v1) = J^T * lambda
		//
		// Velocity constraint with softness and Baumgarte:
		// J * v2 + softness * lambda + b = 0
		//
		// where b = beta * C / dt
		//
		// We know everything except v2 and lambda.
		//
		// First solve Newton's law for v2 in terms of lambda:
		//
		// v2 = v1 + M^-1 * J^T * lambda
		//
		// Substitute this expression into the velocity constraint:
		//
		// J * (v1 + M^-1 * J^T * lambda) + softness * lambda + b = 0
		//
		// Now collect coefficients of lambda:
		//
		// (J * M^-1 * J^T + softness) * lambda = - J * v1 - b
		//
		// Now we define:
		//
		// K = J * M^-1 * J^T + softness
		//
		// So our new effective mass is K^-1
		effectiveMass = 1.0f / (invEffectiveMass + _softness);
	}

	/// <summary>
	/// Calculate spring properties based on frequency and damping ratio
	/// </summary>
	/// <param name="deltaTime">Time step</param>
	/// <param name="invEffectiveMass">Inverse effective mass K</param>
	/// <param name="bias">Bias term (b) for the constraint impulse: lambda = J v + b</param>
	/// <param name="inC">Value of the constraint equation (C).</param>
	/// <param name="frequency">Oscillation frequency (Hz).</param>
	/// <param name="damping">Damping factor (0 = no damping, 1 = critical damping).</param>
	/// <param name="effectiveMass">On return, this contains the new effective mass K^-1</param>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void CalculateSpringPropertiesWithFrequencyAndDamping(float deltaTime, float invEffectiveMass, float bias, float inC, float frequency, float damping, out float effectiveMass)
	{
		JPH.Assert(frequency > 0.0f);

		effectiveMass = 1.0f / invEffectiveMass;

		// Calculate angular frequency
		float omega = 2.0f * JPH_PI * frequency;

		// Calculate spring stiffness k and damping constant c (page 45)
		float k = effectiveMass * Square(omega);
		float c = 2.0f * effectiveMass * damping * omega;

		CalculateSpringPropertiesWithStiffnessAndDamping(deltaTime, invEffectiveMass, bias, inC, k, c, out effectiveMass);
	}

	/// <summary>
	/// Calculate spring properties with spring stiffness (k) and damping (c) in acceleration mode, this is based on the spring equation: F = m_eff * (-k * x - c * v) where m_eff is the effective mass of the constraint
	/// </summary>
	/// <param name="deltaTime">Time step</param>
	/// <param name="invEffectiveMass">Inverse effective mass K</param>
	/// <param name="bias">Bias term (b) for the constraint impulse: lambda = J v + b</param>
	/// <param name="c">Value of the constraint equation (C).</param>
	/// <param name="stiffness">Spring stiffness k.</param>
	/// <param name="damping">Spring damping coefficient c.</param>
	/// <param name="effectiveMass">On return, this contains the new effective mass K^-1</param>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void CalculateSpringPropertiesWithMassNormalizedStiffnessAndDamping(float deltaTime, float invEffectiveMass, float bias, float c, float stiffness, float damping, out float effectiveMass) => CalculateSpringPropertiesWithStiffnessAndDamping(deltaTime, invEffectiveMass, bias, c, stiffness / invEffectiveMass, damping / invEffectiveMass, out effectiveMass);

	/// <summary>
	/// Calculate spring properties based on SpringSettings object.
	/// Assumes the spring has either stiffness or damping.
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void CalculateSpringPropertiesWithSettings(float deltaTime, float invEffectiveMass, float bias, float c, in SpringSettings springSettings, out float effectiveMass)
	{
		effectiveMass = default;

		switch (springSettings.Mode)
		{
		case SpringMode.FrequencyAndDamping:
			CalculateSpringPropertiesWithFrequencyAndDamping(deltaTime, invEffectiveMass, bias, c, springSettings.Frequency, springSettings.Damping, out effectiveMass);
			break;
		case SpringMode.StiffnessAndDamping:
			CalculateSpringPropertiesWithStiffnessAndDamping(deltaTime, invEffectiveMass, bias, c, springSettings.Stiffness, springSettings.Damping, out effectiveMass);
			break;
		case SpringMode.MassNormalizedStiffnessAndDamping:
			CalculateSpringPropertiesWithMassNormalizedStiffnessAndDamping(deltaTime, invEffectiveMass, bias, c, springSettings.Stiffness, springSettings.Damping, out effectiveMass);
			break;
		}
	}

	/// <summary>
	/// Returns if this spring is active
	/// </summary>
	public readonly bool IsActive { [MethodImpl(MethodImplOptions.AggressiveInlining)] get => _softness != 0.0f; }

	/// <summary>
	/// Get total bias b, including supplied bias and bias for spring: lambda = J v + b
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly float GetBias(float totalLambda) =>
		// Remainder of post by Erin Catto: http://www.bulletphysics.org/Bullet/phpBB3/viewtopic.php?f=4&t=1354
		//
		// Each iteration we are not computing the whole impulse, we are computing an increment to the impulse and we are updating the velocity.
		// Also, as we solve each constraint we get a perfect v2, but then some other constraint will come along and mess it up.
		// So we want to patch up the constraint while acknowledging the accumulated impulse and the damaged velocity.
		// To help with that we use P for the accumulated impulse and lambda as the update. Mathematically we have:
		//
		// M * (v2new - v2damaged) = J^T * lambda
		// J * v2new + softness * (totalLambda + lambda) + b = 0
		//
		// If we solve this we get:
		//
		// v2new = v2damaged + M^-1 * J^T * lambda
		// J * (v2damaged + M^-1 * J^T * lambda) + softness * totalLambda + softness * lambda + b = 0
		//
		// (J * M^-1 * J^T + softness) * lambda = -(J * v2damaged + softness * totalLambda + b)
		//
		// So our lagrange multiplier becomes:
		//
		// lambda = -K^-1 (J v + softness * totalLambda + b)
		//
		// So we return the bias: softness * totalLambda + b
		_softness * totalLambda + _bias;

	private float _bias = 0.0f;
	private float _softness = 0.0f;
}
