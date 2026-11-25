// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// PORT-TODO(template): ContactConstraintPart1 is a class template over the non-type parameter EMotionType Type1; C# generics cannot take an enum value. Only the primary template is translated here. The explicit specialisations for Kinematic (adds mR1PlusUxAxis) and Dynamic (adds mInvI1_R1PlusUxAxis) are not translated; see source lines 47-61.
/// <summary>
/// Decide which members this constraint part needs based on motion type
/// </summary>
public struct ContactConstraintPart1<Type1>
{
	/// <summary>
	/// Deactivate this constraint
	/// </summary>
	public void Deactivate()
	{
		mEffectiveMass = 0.0f;
		mTotalLambda = 0.0f;
	}

	/// <summary>
	/// Check if constraint is active
	/// </summary>
	public readonly bool IsActive()
	{
		return mEffectiveMass != 0.0f;
	}

	/// <summary>
	/// Override total lagrange multiplier, can be used to set the initial value for warm starting
	/// </summary>
	public void SetTotalLambda(float inLambda)
	{
		mTotalLambda = inLambda;
	}

	/// <summary>
	/// Return lagrange multiplier
	/// </summary>
	public readonly float GetTotalLambda()
	{
		return mTotalLambda;
	}

	// PORT-TODO(other): protected members on a struct; C# has no protected access for struct members.
	// Note: Constructor will not be called
	protected float mEffectiveMass;
	protected float mTotalLambda;
}

// PORT-TODO(template): explicit specialisation ContactConstraintPart1<EMotionType::Kinematic> : ContactConstraintPart1<EMotionType::Static> with protected Float3 mR1PlusUxAxis (source lines 47-53). Not translated.
// PORT-TODO(template): explicit specialisation ContactConstraintPart1<EMotionType::Dynamic> : ContactConstraintPart1<EMotionType::Kinematic> with protected Float3 mInvI1_R1PlusUxAxis (source lines 55-61). Not translated.

/// <summary>
/// Decide which members this constraint part needs based on motion type
/// </summary>
// PORT-TODO(template): class template over the non-type parameter EMotionType Type2; C# generics cannot take an enum value. Primary template translated; specialisations below are not.
public struct ContactConstraintPart2<Type2>
{
}

// PORT-TODO(template): explicit specialisation ContactConstraintPart2<EMotionType::Kinematic> : ContactConstraintPart2<EMotionType::Static> with protected Float3 mR2xAxis (source lines 68-74). Not translated.
// PORT-TODO(template): explicit specialisation ContactConstraintPart2<EMotionType::Dynamic> : ContactConstraintPart2<EMotionType::Kinematic> with protected Float3 mInvI2_R2xAxis (source lines 76-82). Not translated.

/// <summary>
/// This is a copy of AxisConstraintPart, specialized to handle contact constraints. See the documentation of AxisConstraintPart for more documentation behind the math.
/// </summary>
// PORT-TODO(template): class template over the non-type parameters EMotionType Type1 and Type2; C# generics cannot take enum values. The branches on Type1 and Type2 (if constexpr) are translated as ordinary ifs on those values.
public struct ContactConstraintPart<Type1, Type2>
{
	// Members of ContactConstraintPart1
	/// <summary>
	/// Deactivate this constraint
	/// </summary>
	public void Deactivate()
	{
		mEffectiveMass = 0.0f;
		mTotalLambda = 0.0f;
	}

	/// <summary>
	/// Check if constraint is active
	/// </summary>
	public readonly bool IsActive()
	{
		return mEffectiveMass != 0.0f;
	}

	/// <summary>
	/// Override total lagrange multiplier, can be used to set the initial value for warm starting
	/// </summary>
	public void SetTotalLambda(float inLambda)
	{
		mTotalLambda = inLambda;
	}

	/// <summary>
	/// Return lagrange multiplier
	/// </summary>
	public readonly float GetTotalLambda()
	{
		return mTotalLambda;
	}

	// Note: Constructor will not be called
	protected float mEffectiveMass;
	protected float mTotalLambda;

	// Members of ContactConstraintPart2
	// (primary template has no members)

	/// <summary>
	/// Conversion to the flattened base ContactConstraintPart1
	/// </summary>
	public static implicit operator ContactConstraintPart1<Type1>(in ContactConstraintPart<Type1, Type2> inValue)
	{
		return new ContactConstraintPart1<Type1> { mEffectiveMass = inValue.mEffectiveMass, mTotalLambda = inValue.mTotalLambda };
	}

	/// <summary>
	/// Conversion to the flattened base ContactConstraintPart2
	/// </summary>
	public static implicit operator ContactConstraintPart2<Type2>(in ContactConstraintPart<Type1, Type2> inValue)
	{
		return new ContactConstraintPart2<Type2>();
	}

	// Members of ContactConstraintPart
	/// <summary>
	/// See AxisConstraintPart::ApplyVelocityStep
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private readonly bool ApplyVelocityStep(ref Vec3 ioLinearVelocity1, ref Vec3 ioAngularVelocity1, ref Vec3 ioLinearVelocity2, ref Vec3 ioAngularVelocity2, float inInvMass1, float inInvMass2, Vec3Arg inWorldSpaceAxis, float inLambda)
	{
		if (inLambda != 0.0f)
		{
			if (Type1 == EMotionType.Dynamic)
			{
				ioLinearVelocity1 -= (inLambda * inInvMass1) * inWorldSpaceAxis;
				ioAngularVelocity1 -= inLambda * Vec3.sLoadFloat3Unsafe(mInvI1_R1PlusUxAxis);
			}
			if (Type2 == EMotionType.Dynamic)
			{
				ioLinearVelocity2 += (inLambda * inInvMass2) * inWorldSpaceAxis;
				ioAngularVelocity2 += inLambda * Vec3.sLoadFloat3Unsafe(mInvI2_R2xAxis);
			}
			return true;
		}

		return false;
	}

	/// <summary>
	/// See AxisConstraintPart::CalculateConstraintProperties
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void CalculateConstraintProperties(float inInvMass1, Mat44Arg inInvI1, Vec3Arg inR1PlusU, float inInvMass2, Mat44Arg inInvI2, Vec3Arg inR2, Vec3Arg inWorldSpaceAxis, float inBias = 0.0f)
	{
		JPH.Assert(inWorldSpaceAxis.IsNormalized(1.0e-5f));

		// Store bias
		mBias = inBias;

		// Calculate inverse effective mass: K = J M^-1 J^T
		float inv_effective_mass;

		if (Type1 != EMotionType.Static)
		{
			Vec3 r1_plus_u_x_axis = inR1PlusU.Cross(inWorldSpaceAxis);
			r1_plus_u_x_axis.StoreFloat3(mR1PlusUxAxis);

			if (Type1 == EMotionType.Dynamic)
			{
				Vec3 invi1_r1_plus_u_x_axis = inInvI1.Multiply3x3(r1_plus_u_x_axis);
				invi1_r1_plus_u_x_axis.StoreFloat3(mInvI1_R1PlusUxAxis);

				inv_effective_mass = inInvMass1 + invi1_r1_plus_u_x_axis.Dot(r1_plus_u_x_axis);
			}
			else
				inv_effective_mass = 0.0f;
		}
		else
			inv_effective_mass = 0.0f;

		if (Type2 != EMotionType.Static)
		{
			Vec3 r2_x_axis = inR2.Cross(inWorldSpaceAxis);
			r2_x_axis.StoreFloat3(mR2xAxis);

			if (Type2 == EMotionType.Dynamic)
			{
				Vec3 invi2_r2_x_axis = inInvI2.Multiply3x3(r2_x_axis);
				invi2_r2_x_axis.StoreFloat3(mInvI2_R2xAxis);

				inv_effective_mass += inInvMass2 + invi2_r2_x_axis.Dot(r2_x_axis);
			}
		}

		if (inv_effective_mass < FLT_MIN)
			Deactivate();
		else
			mEffectiveMass = 1.0f / inv_effective_mass;
	}

	/// <summary>
	/// See AxisConstraintPart::WarmStart
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public bool WarmStart(ref Vec3 ioLinearVelocity1, ref Vec3 ioAngularVelocity1, ref Vec3 ioLinearVelocity2, ref Vec3 ioAngularVelocity2, float inInvMass1, float inInvMass2, Vec3Arg inWorldSpaceAxis, float inWarmStartImpulseRatio)
	{
		mTotalLambda *= inWarmStartImpulseRatio;

		return ApplyVelocityStep(ref ioLinearVelocity1, ref ioAngularVelocity1, ref ioLinearVelocity2, ref ioAngularVelocity2, inInvMass1, inInvMass2, inWorldSpaceAxis, mTotalLambda);
	}

	/// <summary>
	/// Part 1 of AxisConstraint::SolveVelocityConstraint: get the total lambda
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly float SolveVelocityConstraintGetTotalLambda(Vec3Arg inLinearVelocity1, Vec3Arg inAngularVelocity1, Vec3Arg inLinearVelocity2, Vec3Arg inAngularVelocity2, Vec3Arg inWorldSpaceAxis)
	{
		// Calculate jacobian multiplied by linear velocity
		Vec3 acc;
		if (Type1 != EMotionType.Static && Type2 != EMotionType.Static)
			acc = inWorldSpaceAxis * (inLinearVelocity1 - inLinearVelocity2);
		else if (Type1 != EMotionType.Static)
			acc = inWorldSpaceAxis * inLinearVelocity1;
		else if (Type2 != EMotionType.Static)
			acc = inWorldSpaceAxis * (-inLinearVelocity2);
		else
			// PORT-TODO(other): acc is unassigned on the static-vs-static path; the source leaves it uninitialised after JPH_ASSERT(false).
			JPH.Assert(false); // Static vs static is nonsensical!

		if (Type1 != EMotionType.Static)
			acc += Vec3.sLoadFloat3Unsafe(mR1PlusUxAxis) * inAngularVelocity1;
		if (Type2 != EMotionType.Static)
			acc -= Vec3.sLoadFloat3Unsafe(mR2xAxis) * inAngularVelocity2;

		float jv = acc.ReduceSum();

		// Lagrange multiplier is:
		//
		// lambda = -K^-1 (J v + b)
		float lambda = mEffectiveMass * (jv - mBias);

		// Return the total accumulated lambda
		return mTotalLambda + lambda;
	}

	/// <summary>
	/// Part 2 of AxisConstraint::SolveVelocityConstraint: apply new lambda
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public bool SolveVelocityConstraintApplyLambda(ref Vec3 ioLinearVelocity1, ref Vec3 ioAngularVelocity1, ref Vec3 ioLinearVelocity2, ref Vec3 ioAngularVelocity2, float inInvMass1, float inInvMass2, Vec3Arg inWorldSpaceAxis, float inTotalLambda)
	{
		float delta_lambda = inTotalLambda - mTotalLambda; // Calculate change in lambda
		mTotalLambda = inTotalLambda; // Store accumulated impulse

		return ApplyVelocityStep(ref ioLinearVelocity1, ref ioAngularVelocity1, ref ioLinearVelocity2, ref ioAngularVelocity2, inInvMass1, inInvMass2, inWorldSpaceAxis, delta_lambda);
	}

	/// <summary>
	/// See: AxisConstraintPart::SolveVelocityConstraint
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public bool SolveVelocityConstraint(ref Vec3 ioLinearVelocity1, ref Vec3 ioAngularVelocity1, ref Vec3 ioLinearVelocity2, ref Vec3 ioAngularVelocity2, float inInvMass1, float inInvMass2, Vec3Arg inWorldSpaceAxis, float inMinLambda, float inMaxLambda)
	{
		float total_lambda = SolveVelocityConstraintGetTotalLambda(ioLinearVelocity1, ioAngularVelocity1, ioLinearVelocity2, ioAngularVelocity2, inWorldSpaceAxis);

		// Clamp impulse to specified range
		total_lambda = Clamp(total_lambda, inMinLambda, inMaxLambda);

		return SolveVelocityConstraintApplyLambda(ref ioLinearVelocity1, ref ioAngularVelocity1, ref ioLinearVelocity2, ref ioAngularVelocity2, inInvMass1, inInvMass2, inWorldSpaceAxis, total_lambda);
	}

	/// <summary>
	/// See: AxisConstraintPart::SolvePositionConstraint
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool SolvePositionConstraint(ref Body ioBody1, float inInvMass1, ref Body ioBody2, float inInvMass2, Vec3Arg inWorldSpaceAxis, float inC, float inBaumgarte)
	{
		if (inC != 0.0f)
		{
			float lambda = -mEffectiveMass * inBaumgarte * inC;
			if (Type1 == EMotionType.Dynamic)
			{
				ioBody1.SubPositionStep((lambda * inInvMass1) * inWorldSpaceAxis);
				ioBody1.SubRotationStep(lambda * Vec3.sLoadFloat3Unsafe(mInvI1_R1PlusUxAxis));
			}
			if (Type2 == EMotionType.Dynamic)
			{
				ioBody2.AddPositionStep((lambda * inInvMass2) * inWorldSpaceAxis);
				ioBody2.AddRotationStep(lambda * Vec3.sLoadFloat3Unsafe(mInvI2_R2xAxis));
			}
			return true;
		}

		return false;
	}

	// Note: Constructor will not be called. This serves as 1 extra float so we can read the previous member using Vec3::sLoadFloat3Unsafe
	private float mBias;
}

// static_assert(sizeof(ContactConstraintPart<EMotionType::Dynamic, EMotionType::Dynamic>) == 3 * sizeof(float) + 4 * sizeof(Float3));
// static_assert(sizeof(ContactConstraintPart<EMotionType::Dynamic, EMotionType::Kinematic>) == 3 * sizeof(float) + 3 * sizeof(Float3));
// static_assert(sizeof(ContactConstraintPart<EMotionType::Dynamic, EMotionType::Static>) == 3 * sizeof(float) + 2 * sizeof(Float3));
// static_assert(sizeof(ContactConstraintPart<EMotionType::Kinematic, EMotionType::Dynamic>) == 3 * sizeof(float) + 3 * sizeof(Float3));
// static_assert(sizeof(ContactConstraintPart<EMotionType::Kinematic, EMotionType::Kinematic>) == 3 * sizeof(float) + 2 * sizeof(Float3));
// static_assert(sizeof(ContactConstraintPart<EMotionType::Kinematic, EMotionType::Static>) == 3 * sizeof(float) + sizeof(Float3));
// static_assert(sizeof(ContactConstraintPart<EMotionType::Static, EMotionType::Dynamic>) == 3 * sizeof(float) + 2 * sizeof(Float3));
// static_assert(sizeof(ContactConstraintPart<EMotionType::Static, EMotionType::Kinematic>) == 3 * sizeof(float) + sizeof(Float3));
// static_assert(sizeof(ContactConstraintPart<EMotionType::Static, EMotionType::Static>) == 3 * sizeof(float));
