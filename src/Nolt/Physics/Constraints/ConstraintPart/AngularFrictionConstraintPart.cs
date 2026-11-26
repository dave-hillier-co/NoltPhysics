// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// template <EMotionType Type1>: C# generics cannot take an enum value, so the struct is not generic and carries the members of the Dynamic specialisation
/// Decide which members this constraint part needs based on motion type
public struct AngularFrictionConstraintPart1
{
	// Members of ContactConstraintPart1
	internal float mEffectiveMass;
	internal float mTotalLambda;

	/// Deactivate this constraint
	public void Deactivate()
	{
		mEffectiveMass = 0.0f;
		mTotalLambda = 0.0f;
	}

	/// Check if constraint is active
	public readonly bool IsActive()
	{
		return mEffectiveMass != 0.0f;
	}

	/// Override total lagrange multiplier, can be used to set the initial value for warm starting
	public void SetTotalLambda(float inLambda)
	{
		mTotalLambda = inLambda;
	}

	/// Return lagrange multiplier
	public readonly float GetTotalLambda()
	{
		return mTotalLambda;
	}

	// Members of AngularFrictionConstraintPart1
	// Note: Constructor will not be called
	// Members of AngularFrictionConstraintPart1<EMotionType::Dynamic>
	internal Float3 mInvI1_Axis;

	/// Conversion to the base type ContactConstraintPart1 from the repeated fields
	public static implicit operator ContactConstraintPart1(in AngularFrictionConstraintPart1 inValue)
	{
		return new ContactConstraintPart1 { mEffectiveMass = inValue.mEffectiveMass, mTotalLambda = inValue.mTotalLambda };
	}
}

// template <EMotionType Type2>: C# generics cannot take an enum value, so the struct is not generic and carries the members of the Dynamic specialisation
public struct AngularFrictionConstraintPart2
{
	// Note: Constructor will not be called
	// Members of AngularFrictionConstraintPart2<EMotionType::Dynamic>
	internal Float3 mInvI2_Axis;
}

/// This is a copy of AngleConstraintPart, specialized to handle contact constraints. See the documentation of AngleConstraintPart for more documentation behind the math.
// template <EMotionType Type1, EMotionType Type2>: the non-type parameters are ordinary trailing parameters Type1 and Type2 of each method that uses them (if constexpr becomes an ordinary if), and the struct carries the members of the Dynamic, Dynamic instantiation
public struct AngularFrictionConstraintPart
{
	// Members of AngularFrictionConstraintPart1 (including ContactConstraintPart1)
	internal float mEffectiveMass;
	internal float mTotalLambda;
	internal Float3 mInvI1_Axis;

	/// Deactivate this constraint
	public void Deactivate()
	{
		mEffectiveMass = 0.0f;
		mTotalLambda = 0.0f;
	}

	/// Check if constraint is active
	public readonly bool IsActive()
	{
		return mEffectiveMass != 0.0f;
	}

	/// Override total lagrange multiplier, can be used to set the initial value for warm starting
	public void SetTotalLambda(float inLambda)
	{
		mTotalLambda = inLambda;
	}

	/// Return lagrange multiplier
	public readonly float GetTotalLambda()
	{
		return mTotalLambda;
	}

	// Members of AngularFrictionConstraintPart2
	// Note: Constructor will not be called
	internal Float3 mInvI2_Axis;

	/// Conversion to the base type AngularFrictionConstraintPart1 from the repeated fields
	public static implicit operator AngularFrictionConstraintPart1(in AngularFrictionConstraintPart inValue)
	{
		return new AngularFrictionConstraintPart1 { mEffectiveMass = inValue.mEffectiveMass, mTotalLambda = inValue.mTotalLambda, mInvI1_Axis = inValue.mInvI1_Axis };
	}

	/// Conversion to the base type AngularFrictionConstraintPart2 from the repeated fields
	public static implicit operator AngularFrictionConstraintPart2(in AngularFrictionConstraintPart inValue)
	{
		return new AngularFrictionConstraintPart2 { mInvI2_Axis = inValue.mInvI2_Axis };
	}

	// Note: Constructor will not be called. This serves as 1 extra float so we can read the previous member using Vec3::sLoadFloat3Unsafe
	private float mBias;

	/// Internal helper function to update velocities of bodies after Lagrange multiplier is calculated
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private readonly bool ApplyVelocityStep(ref Vec3 ioAngularVelocity1, ref Vec3 ioAngularVelocity2, float inLambda, EMotionType Type1, EMotionType Type2)
	{
		// Apply impulse if delta is not zero
		if (inLambda != 0.0f)
		{
			if (Type1 == EMotionType.Dynamic)
				ioAngularVelocity1 -= inLambda * Vec3.sLoadFloat3Unsafe(mInvI1_Axis);
			if (Type2 == EMotionType.Dynamic)
				ioAngularVelocity2 += inLambda * Vec3.sLoadFloat3Unsafe(mInvI2_Axis);
			return true;
		}

		return false;
	}

	/// See: AngleConstraintPart::CalculateConstraintProperties
	public void CalculateConstraintProperties(Mat44Arg inInvI1, Mat44Arg inInvI2, Vec3Arg inWorldSpaceAxis, EMotionType Type1, EMotionType Type2, float inBias = 0.0f)
	{
		JPH.Assert(inWorldSpaceAxis.IsNormalized(1.0e-4f));

		// Store bias
		mBias = inBias;

		Vec3 invi1_axis = default, invi2_axis = default;
		if (Type1 == EMotionType.Dynamic)
		{
			invi1_axis = inInvI1.Multiply3x3(inWorldSpaceAxis);
			invi1_axis.StoreFloat3(out mInvI1_Axis);
		}
		if (Type2 == EMotionType.Dynamic)
		{
			invi2_axis = inInvI2.Multiply3x3(inWorldSpaceAxis);
			invi2_axis.StoreFloat3(out mInvI2_Axis);
		}

		float inv_effective_mass = 0.0f;
		if (Type1 == EMotionType.Dynamic && Type2 == EMotionType.Dynamic)
			inv_effective_mass = inWorldSpaceAxis.Dot(invi1_axis + invi2_axis);
		else if (Type1 == EMotionType.Dynamic)
			inv_effective_mass = inWorldSpaceAxis.Dot(invi1_axis);
		else if (Type2 == EMotionType.Dynamic)
			inv_effective_mass = inWorldSpaceAxis.Dot(invi2_axis);
		else
			JPH.Assert(false); // Static vs static is nonsensical!

		if (inv_effective_mass < FLT_MIN)
			Deactivate();
		else
			mEffectiveMass = 1.0f / inv_effective_mass;
	}

	/// See: AngleConstraintPart::WarmStart
	public bool WarmStart(ref Vec3 ioAngularVelocity1, ref Vec3 ioAngularVelocity2, float inWarmStartImpulseRatio, EMotionType Type1, EMotionType Type2)
	{
		mTotalLambda *= inWarmStartImpulseRatio;
		return ApplyVelocityStep(ref ioAngularVelocity1, ref ioAngularVelocity2, mTotalLambda, Type1, Type2);
	}

	/// See: AngleConstraintPart::SolveVelocityConstraint
	// Perf: inlined, as clang does: the caller passes its velocity locals by reference, and an out-of-line call makes them
	// address-exposed, so the caller's whole solve loop reads and writes them through memory
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public bool SolveVelocityConstraint(ref Vec3 ioAngularVelocity1, ref Vec3 ioAngularVelocity2, Vec3Arg inWorldSpaceAxis, float inMinLambda, float inMaxLambda, EMotionType Type1, EMotionType Type2)
	{
		float jv = 0.0f;
		if (Type1 != EMotionType.Static && Type2 != EMotionType.Static)
			jv = inWorldSpaceAxis.Dot(ioAngularVelocity1 - ioAngularVelocity2);
		else if (Type1 != EMotionType.Static)
			jv = inWorldSpaceAxis.Dot(ioAngularVelocity1);
		else if (Type2 != EMotionType.Static)
			jv = -inWorldSpaceAxis.Dot(ioAngularVelocity2);
		else
			JPH.Assert(false); // Static vs static is nonsensical!

		float lambda = mEffectiveMass * (jv - mBias);
		float new_lambda = Clamp(mTotalLambda + lambda, inMinLambda, inMaxLambda); // Clamp impulse
		lambda = new_lambda - mTotalLambda; // Lambda potentially got clamped, calculate the new impulse to apply
		mTotalLambda = new_lambda; // Store accumulated impulse

		return ApplyVelocityStep(ref ioAngularVelocity1, ref ioAngularVelocity2, lambda, Type1, Type2);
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
