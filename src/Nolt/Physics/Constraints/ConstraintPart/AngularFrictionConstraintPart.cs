// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// template <EMotionType Type1>: C# generics cannot take an enum value, so the struct is not generic and carries the members of the Dynamic specialisation
/// Decide which members this constraint part needs based on motion type
public struct AngularFrictionConstraintPart1
{
	// Members of ContactConstraintPart1
	internal float _effectiveMass;
	internal float _totalLambda;

	/// Deactivate this constraint
	public void Deactivate()
	{
		_effectiveMass = 0.0f;
		_totalLambda = 0.0f;
	}

	/// Check if constraint is active
	public readonly bool IsActive() => _effectiveMass != 0.0f;

	/// Override total lagrange multiplier, can be used to set the initial value for warm starting
	public void SetTotalLambda(float lambda) => _totalLambda = lambda;

	/// Return lagrange multiplier
	public readonly float GetTotalLambda() => _totalLambda;

	// Members of AngularFrictionConstraintPart1
	// Note: Constructor will not be called
	// Members of AngularFrictionConstraintPart1<EMotionType::Dynamic>
	internal Float3 _invI1_Axis;

	/// Conversion to the base type ContactConstraintPart1 from the repeated fields
	public static implicit operator ContactConstraintPart1(in AngularFrictionConstraintPart1 value) => new ContactConstraintPart1 { _effectiveMass = value._effectiveMass, _totalLambda = value._totalLambda };
}

// template <EMotionType Type2>: C# generics cannot take an enum value, so the struct is not generic and carries the members of the Dynamic specialisation
public struct AngularFrictionConstraintPart2
{
	// Note: Constructor will not be called
	// Members of AngularFrictionConstraintPart2<EMotionType::Dynamic>
	internal Float3 _invI2_Axis;
}

/// This is a copy of AngleConstraintPart, specialized to handle contact constraints. See the documentation of AngleConstraintPart for more documentation behind the math.
// template <EMotionType Type1, EMotionType Type2>: the non-type parameters are ordinary trailing parameters Type1 and Type2 of each method that uses them (if constexpr becomes an ordinary if), and the struct carries the members of the Dynamic, Dynamic instantiation
public struct AngularFrictionConstraintPart
{
	// Members of AngularFrictionConstraintPart1 (including ContactConstraintPart1)
	internal float _effectiveMass;
	internal float _totalLambda;
	internal Float3 _invI1_Axis;

	/// Deactivate this constraint
	public void Deactivate()
	{
		_effectiveMass = 0.0f;
		_totalLambda = 0.0f;
	}

	/// Check if constraint is active
	public readonly bool IsActive() => _effectiveMass != 0.0f;

	/// Override total lagrange multiplier, can be used to set the initial value for warm starting
	public void SetTotalLambda(float lambda) => _totalLambda = lambda;

	/// Return lagrange multiplier
	public readonly float GetTotalLambda() => _totalLambda;

	// Members of AngularFrictionConstraintPart2
	// Note: Constructor will not be called
	internal Float3 _invI2_Axis;

	/// Conversion to the base type AngularFrictionConstraintPart1 from the repeated fields
	public static implicit operator AngularFrictionConstraintPart1(in AngularFrictionConstraintPart value) => new AngularFrictionConstraintPart1 { _effectiveMass = value._effectiveMass, _totalLambda = value._totalLambda, _invI1_Axis = value._invI1_Axis };

	/// Conversion to the base type AngularFrictionConstraintPart2 from the repeated fields
	public static implicit operator AngularFrictionConstraintPart2(in AngularFrictionConstraintPart value) => new AngularFrictionConstraintPart2 { _invI2_Axis = value._invI2_Axis };

	// Note: Constructor will not be called. This serves as 1 extra float so we can read the previous member using Vec3::sLoadFloat3Unsafe
	private float _bias;

	/// Internal helper function to update velocities of bodies after Lagrange multiplier is calculated
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private readonly bool ApplyVelocityStep(ref Vec3 angularVelocity1, ref Vec3 angularVelocity2, float lambda, EMotionType Type1, EMotionType Type2)
	{
		// Apply impulse if delta is not zero
		if (lambda != 0.0f)
		{
			if (Type1 == EMotionType.Dynamic)
				angularVelocity1 -= lambda * Vec3.sLoadFloat3Unsafe(_invI1_Axis);
			if (Type2 == EMotionType.Dynamic)
				angularVelocity2 += lambda * Vec3.sLoadFloat3Unsafe(_invI2_Axis);
			return true;
		}

		return false;
	}

	/// See: AngleConstraintPart::CalculateConstraintProperties
	public void CalculateConstraintProperties(Mat44Arg invI1, Mat44Arg invI2, Vec3Arg worldSpaceAxis, EMotionType Type1, EMotionType Type2, float bias = 0.0f)
	{
		JPH.Assert(worldSpaceAxis.IsNormalized(1.0e-4f));

		// Store bias
		_bias = bias;

		Vec3 invi1Axis = default, invi2Axis = default;
		if (Type1 == EMotionType.Dynamic)
		{
			invi1Axis = invI1.Multiply3x3(worldSpaceAxis);
			invi1Axis.StoreFloat3(out _invI1_Axis);
		}
		if (Type2 == EMotionType.Dynamic)
		{
			invi2Axis = invI2.Multiply3x3(worldSpaceAxis);
			invi2Axis.StoreFloat3(out _invI2_Axis);
		}

		float invEffectiveMass = 0.0f;
		if (Type1 == EMotionType.Dynamic && Type2 == EMotionType.Dynamic)
			invEffectiveMass = worldSpaceAxis.Dot(invi1Axis + invi2Axis);
		else if (Type1 == EMotionType.Dynamic)
			invEffectiveMass = worldSpaceAxis.Dot(invi1Axis);
		else if (Type2 == EMotionType.Dynamic)
			invEffectiveMass = worldSpaceAxis.Dot(invi2Axis);
		else
			JPH.Assert(false); // Static vs static is nonsensical!

		if (invEffectiveMass < FLT_MIN)
			Deactivate();
		else
			_effectiveMass = 1.0f / invEffectiveMass;
	}

	/// See: AngleConstraintPart::WarmStart
	public bool WarmStart(ref Vec3 angularVelocity1, ref Vec3 angularVelocity2, float warmStartImpulseRatio, EMotionType Type1, EMotionType Type2)
	{
		_totalLambda *= warmStartImpulseRatio;
		return ApplyVelocityStep(ref angularVelocity1, ref angularVelocity2, _totalLambda, Type1, Type2);
	}

	/// See: AngleConstraintPart::SolveVelocityConstraint
	// Perf: inlined, as clang does: the caller passes its velocity locals by reference, and an out-of-line call makes them
	// address-exposed, so the caller's whole solve loop reads and writes them through memory
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public bool SolveVelocityConstraint(ref Vec3 angularVelocity1, ref Vec3 angularVelocity2, Vec3Arg worldSpaceAxis, float minLambda, float maxLambda, EMotionType Type1, EMotionType Type2)
	{
		float jv = 0.0f;
		if (Type1 != EMotionType.Static && Type2 != EMotionType.Static)
			jv = worldSpaceAxis.Dot(angularVelocity1 - angularVelocity2);
		else if (Type1 != EMotionType.Static)
			jv = worldSpaceAxis.Dot(angularVelocity1);
		else if (Type2 != EMotionType.Static)
			jv = -worldSpaceAxis.Dot(angularVelocity2);
		else
			JPH.Assert(false); // Static vs static is nonsensical!

		float lambda = _effectiveMass * (jv - _bias);
		float newLambda = Clamp(_totalLambda + lambda, minLambda, maxLambda); // Clamp impulse
		lambda = newLambda - _totalLambda; // Lambda potentially got clamped, calculate the new impulse to apply
		_totalLambda = newLambda; // Store accumulated impulse

		return ApplyVelocityStep(ref angularVelocity1, ref angularVelocity2, lambda, Type1, Type2);
	}
}

// static_assert(sizeof(AngularFrictionConstraintPart<EMotionType::Dynamic, EMotionType::Dynamic>) == 3 * sizeof(float) + 2 * sizeof(Float3));
// static_assert(sizeof(AngularFrictionConstraintPart<EMotionType::Dynamic, EMotionType::Kinematic>) == 3 * sizeof(float) + sizeof(Float3));
// static_assert(sizeof(AngularFrictionConstraintPart<EMotionType::Dynamic, EMotionType::Static>) == 3 * sizeof(float) + sizeof(Float3));
// static_assert(sizeof(AngularFrictionConstraintPart<EMotionType::Kinematic, EMotionType::Dynamic>) == 3 * sizeof(float) + sizeof(Float3));
// static_assert(sizeof(AngularFrictionConstraintPart<EMotionType::Kinematic, EMotionType::Kinematic>) == 3 * sizeof(float));
// static_assert(sizeof(AngularFrictionConstraintPart<EMotionType::Kinematic, EMotionType::Static>) == 3 * sizeof(float));
// static_assert(sizeof(AngularFrictionConstraintPart<EMotionType::Static, EMotionType::Dynamic>) == 3 * sizeof(float) + sizeof(Float3));
// static_assert(sizeof(AngularFrictionConstraintPart<EMotionType::Static, EMotionType::Kinematic>) == 3 * sizeof(float));
// static_assert(sizeof(AngularFrictionConstraintPart<EMotionType::Static, EMotionType::Static>) == 3 * sizeof(float));
