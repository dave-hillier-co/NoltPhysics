// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Decide which members this constraint part needs based on motion type
/// </summary>
// template <EMotionType Type1>: C# generics cannot take an enum value, so the struct is not generic and carries the members of the Dynamic specialisation chain (Static, Kinematic, Dynamic)
public struct ContactConstraintPart1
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
	public readonly bool IsActive() => mEffectiveMass != 0.0f;

	/// <summary>
	/// Override total lagrange multiplier, can be used to set the initial value for warm starting
	/// </summary>
	public void SetTotalLambda(float lambda) => mTotalLambda = lambda;

	/// <summary>
	/// Return lagrange multiplier
	/// </summary>
	public readonly float GetTotalLambda() => mTotalLambda;

	// Note: C# has no protected access for struct members, so protected members are internal
	// Note: Constructor will not be called
	internal float mEffectiveMass;
	internal float mTotalLambda;

	// Members of ContactConstraintPart1<EMotionType::Kinematic>
	// Note: Constructor will not be called
	internal Float3 mR1PlusUxAxis;

	// Members of ContactConstraintPart1<EMotionType::Dynamic>
	// Note: Constructor will not be called
	internal Float3 mInvI1_R1PlusUxAxis;
}

/// <summary>
/// Decide which members this constraint part needs based on motion type
/// </summary>
// template <EMotionType Type2>: C# generics cannot take an enum value, so the struct is not generic and carries the members of the Dynamic specialisation chain (Static, Kinematic, Dynamic)
public struct ContactConstraintPart2
{
	// Members of ContactConstraintPart2<EMotionType::Kinematic>
	// Note: Constructor will not be called
	internal Float3 mR2xAxis;

	// Members of ContactConstraintPart2<EMotionType::Dynamic>
	// Note: Constructor will not be called
	internal Float3 mInvI2_R2xAxis;
}

/// <summary>
/// This is a copy of AxisConstraintPart, specialized to handle contact constraints. See the documentation of AxisConstraintPart for more documentation behind the math.
/// </summary>
// template <EMotionType Type1, EMotionType Type2>: the non-type parameters are ordinary trailing parameters Type1 and Type2 of each method that uses them (if constexpr becomes an ordinary if), and the struct carries the members of the Dynamic, Dynamic instantiation
public struct ContactConstraintPart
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
	public readonly bool IsActive() => mEffectiveMass != 0.0f;

	/// <summary>
	/// Override total lagrange multiplier, can be used to set the initial value for warm starting
	/// </summary>
	public void SetTotalLambda(float lambda) => mTotalLambda = lambda;

	/// <summary>
	/// Return lagrange multiplier
	/// </summary>
	public readonly float GetTotalLambda() => mTotalLambda;

	// Note: Constructor will not be called
	internal float mEffectiveMass;
	internal float mTotalLambda;
	internal Float3 mR1PlusUxAxis;
	internal Float3 mInvI1_R1PlusUxAxis;

	// Members of ContactConstraintPart2
	internal Float3 mR2xAxis;
	internal Float3 mInvI2_R2xAxis;

	/// <summary>
	/// Conversion to the flattened base ContactConstraintPart1
	/// </summary>
	public static implicit operator ContactConstraintPart1(in ContactConstraintPart value) => new ContactConstraintPart1 { mEffectiveMass = value.mEffectiveMass, mTotalLambda = value.mTotalLambda, mR1PlusUxAxis = value.mR1PlusUxAxis, mInvI1_R1PlusUxAxis = value.mInvI1_R1PlusUxAxis };

	/// <summary>
	/// Conversion to the flattened base ContactConstraintPart2
	/// </summary>
	public static implicit operator ContactConstraintPart2(in ContactConstraintPart value) => new ContactConstraintPart2 { mR2xAxis = value.mR2xAxis, mInvI2_R2xAxis = value.mInvI2_R2xAxis };

	// Members of ContactConstraintPart
	/// <summary>
	/// See AxisConstraintPart::ApplyVelocityStep
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private readonly bool ApplyVelocityStep(ref Vec3 linearVelocity1, ref Vec3 angularVelocity1, ref Vec3 linearVelocity2, ref Vec3 angularVelocity2, float invMass1, float invMass2, Vec3Arg worldSpaceAxis, float lambda, EMotionType Type1, EMotionType Type2)
	{
		if (lambda != 0.0f)
		{
			if (Type1 == EMotionType.Dynamic)
			{
				linearVelocity1 -= (lambda * invMass1) * worldSpaceAxis;
				angularVelocity1 -= lambda * Vec3.sLoadFloat3Unsafe(mInvI1_R1PlusUxAxis);
			}
			if (Type2 == EMotionType.Dynamic)
			{
				linearVelocity2 += (lambda * invMass2) * worldSpaceAxis;
				angularVelocity2 += lambda * Vec3.sLoadFloat3Unsafe(mInvI2_R2xAxis);
			}
			return true;
		}

		return false;
	}

	/// <summary>
	/// See AxisConstraintPart::CalculateConstraintProperties
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void CalculateConstraintProperties(float invMass1, Mat44Arg invI1, Vec3Arg r1PlusU, float invMass2, Mat44Arg invI2, Vec3Arg r2, Vec3Arg worldSpaceAxis, EMotionType Type1, EMotionType Type2, float bias = 0.0f)
	{
		JPH.Assert(worldSpaceAxis.IsNormalized(1.0e-5f));

		// Store bias
		mBias = bias;

		// Calculate inverse effective mass: K = J M^-1 J^T
		float inv_effective_mass;

		if (Type1 != EMotionType.Static)
		{
			Vec3 r1_plus_u_x_axis = r1PlusU.Cross(worldSpaceAxis);
			r1_plus_u_x_axis.StoreFloat3(out mR1PlusUxAxis);

			if (Type1 == EMotionType.Dynamic)
			{
				Vec3 invi1_r1_plus_u_x_axis = invI1.Multiply3x3(r1_plus_u_x_axis);
				invi1_r1_plus_u_x_axis.StoreFloat3(out mInvI1_R1PlusUxAxis);

				inv_effective_mass = invMass1 + invi1_r1_plus_u_x_axis.Dot(r1_plus_u_x_axis);
			}
			else
				inv_effective_mass = 0.0f;
		}
		else
			inv_effective_mass = 0.0f;

		if (Type2 != EMotionType.Static)
		{
			Vec3 r2_x_axis = r2.Cross(worldSpaceAxis);
			r2_x_axis.StoreFloat3(out mR2xAxis);

			if (Type2 == EMotionType.Dynamic)
			{
				Vec3 invi2_r2_x_axis = invI2.Multiply3x3(r2_x_axis);
				invi2_r2_x_axis.StoreFloat3(out mInvI2_R2xAxis);

				inv_effective_mass += invMass2 + invi2_r2_x_axis.Dot(r2_x_axis);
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
	public bool WarmStart(ref Vec3 linearVelocity1, ref Vec3 angularVelocity1, ref Vec3 linearVelocity2, ref Vec3 angularVelocity2, float invMass1, float invMass2, Vec3Arg worldSpaceAxis, float warmStartImpulseRatio, EMotionType Type1, EMotionType Type2)
	{
		mTotalLambda *= warmStartImpulseRatio;

		return ApplyVelocityStep(ref linearVelocity1, ref angularVelocity1, ref linearVelocity2, ref angularVelocity2, invMass1, invMass2, worldSpaceAxis, mTotalLambda, Type1, Type2);
	}

	/// <summary>
	/// Part 1 of AxisConstraint::SolveVelocityConstraint: get the total lambda
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly float SolveVelocityConstraintGetTotalLambda(Vec3Arg linearVelocity1, Vec3Arg angularVelocity1, Vec3Arg linearVelocity2, Vec3Arg angularVelocity2, Vec3Arg worldSpaceAxis, EMotionType Type1, EMotionType Type2)
	{
		// Calculate jacobian multiplied by linear velocity
		Vec3 acc = default;
		if (Type1 != EMotionType.Static && Type2 != EMotionType.Static)
			acc = worldSpaceAxis * (linearVelocity1 - linearVelocity2);
		else if (Type1 != EMotionType.Static)
			acc = worldSpaceAxis * linearVelocity1;
		else if (Type2 != EMotionType.Static)
			acc = worldSpaceAxis * (-linearVelocity2);
		else
			JPH.Assert(false); // Static vs static is nonsensical!

		if (Type1 != EMotionType.Static)
			acc += Vec3.sLoadFloat3Unsafe(mR1PlusUxAxis) * angularVelocity1;
		if (Type2 != EMotionType.Static)
			acc -= Vec3.sLoadFloat3Unsafe(mR2xAxis) * angularVelocity2;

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
	public bool SolveVelocityConstraintApplyLambda(ref Vec3 linearVelocity1, ref Vec3 angularVelocity1, ref Vec3 linearVelocity2, ref Vec3 angularVelocity2, float invMass1, float invMass2, Vec3Arg worldSpaceAxis, float totalLambda, EMotionType Type1, EMotionType Type2)
	{
		float delta_lambda = totalLambda - mTotalLambda; // Calculate change in lambda
		mTotalLambda = totalLambda; // Store accumulated impulse

		return ApplyVelocityStep(ref linearVelocity1, ref angularVelocity1, ref linearVelocity2, ref angularVelocity2, invMass1, invMass2, worldSpaceAxis, delta_lambda, Type1, Type2);
	}

	/// <summary>
	/// See: AxisConstraintPart::SolveVelocityConstraint
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public bool SolveVelocityConstraint(ref Vec3 linearVelocity1, ref Vec3 angularVelocity1, ref Vec3 linearVelocity2, ref Vec3 angularVelocity2, float invMass1, float invMass2, Vec3Arg worldSpaceAxis, float minLambda, float maxLambda, EMotionType Type1, EMotionType Type2)
	{
		float total_lambda = SolveVelocityConstraintGetTotalLambda(linearVelocity1, angularVelocity1, linearVelocity2, angularVelocity2, worldSpaceAxis, Type1, Type2);

		// Clamp impulse to specified range
		total_lambda = Clamp(total_lambda, minLambda, maxLambda);

		return SolveVelocityConstraintApplyLambda(ref linearVelocity1, ref angularVelocity1, ref linearVelocity2, ref angularVelocity2, invMass1, invMass2, worldSpaceAxis, total_lambda, Type1, Type2);
	}

	/// <summary>
	/// See: AxisConstraintPart::SolvePositionConstraint
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool SolvePositionConstraint(Body body1, float invMass1, Body body2, float invMass2, Vec3Arg worldSpaceAxis, float c, float baumgarte, EMotionType Type1, EMotionType Type2)
	{
		if (c != 0.0f)
		{
			float lambda = -mEffectiveMass * baumgarte * c;
			if (Type1 == EMotionType.Dynamic)
			{
				body1.SubPositionStep((lambda * invMass1) * worldSpaceAxis);
				body1.SubRotationStep(lambda * Vec3.sLoadFloat3Unsafe(mInvI1_R1PlusUxAxis));
			}
			if (Type2 == EMotionType.Dynamic)
			{
				body2.AddPositionStep((lambda * invMass2) * worldSpaceAxis);
				body2.AddRotationStep(lambda * Vec3.sLoadFloat3Unsafe(mInvI2_R2xAxis));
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
