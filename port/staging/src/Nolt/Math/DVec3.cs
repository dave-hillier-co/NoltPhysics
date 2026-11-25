// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System;
using System.Globalization;
using System.IO;
using System.Runtime.CompilerServices;
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.Arm;
using System.Runtime.Intrinsics.X86;

namespace Nolt;

/// <summary>
/// 3 component vector of doubles (stored as 4 vectors).
/// Note that we keep the 4th component the same as the 3rd component to avoid divisions by zero when JPH_FLOATING_POINT_EXCEPTIONS_ENABLED defined
/// </summary>
public struct DVec3
{
	// Underlying vector type
	// #if defined(JPH_USE_AVX)
	// 	using Type = __m256d;
	// 	using TypeArg = __m256d;
	// #elif defined(JPH_USE_SSE)
	// 	using Type = struct { __m128d mLow, mHigh; };
	// 	using TypeArg = const Type &;
	// #elif defined(JPH_USE_NEON)
	// 	using Type = float64x2x2_t;
	// 	using TypeArg = const Type &;
	// #else
	// 	using Type = struct { double mData[4]; };
	// 	using TypeArg = const Type &;
	// #endif

	// Argument type
	// using ArgType = DVec3Arg;

	/// <summary>
	/// Constructor
	/// </summary>
	// DVec3() = default; ///< Intentionally not initialized for performance reasons
	// DVec3(const DVec3 &inRHS) = default;
	// DVec3 &operator = (const DVec3 &inRHS) = default;
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public DVec3(Vec3Arg inRHS)
	{
		if (Avx.IsSupported)
		{
			mValue = Avx.ConvertToVector256Double(inRHS.mValue);
		}
		else if (Sse.IsSupported)
		{
			mValue = mValue.WithLower(Sse2.ConvertToVector128Double(inRHS.mValue));
			mValue = mValue.WithUpper(Sse2.ConvertToVector128Double(Sse.Shuffle(inRHS.mValue, inRHS.mValue, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))));
		}
		else if (AdvSimd.IsSupported)
		{
			mValue = mValue.WithLower(AdvSimd.Arm64.ConvertToDouble(inRHS.mValue.GetLower()));
			mValue = mValue.WithUpper(AdvSimd.Arm64.ConvertToDoubleUpper(inRHS.mValue));
		}
		else
		{
			mValue = mValue.WithElement(0, (double)inRHS.GetX());
			mValue = mValue.WithElement(1, (double)inRHS.GetY());
			mValue = mValue.WithElement(2, (double)inRHS.GetZ());
		}
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public DVec3(Vec4Arg inRHS) :
		this(new Vec3(inRHS))
	{
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public DVec3(Vector256<double> inRHS)
	{
		mValue = inRHS;
		CheckW();
	}

	public static implicit operator DVec3(Vector256<double> v) => new DVec3(v);

	/// <summary>
	/// Create a vector from 3 components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public DVec3(double inX, double inY, double inZ)
	{
		if (Avx.IsSupported)
		{
			mValue = Vector256.Create(inX, inY, inZ, inZ); // Assure Z and W are the same
		}
		else if (Sse.IsSupported)
		{
			mValue = mValue.WithLower(Vector128.Create(inX, inY));
			mValue = mValue.WithUpper(Vector128.Create(inZ));
		}
		else if (AdvSimd.IsSupported)
		{
			mValue = mValue.WithLower(Vector128.Create(Vector64.Create(BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(inX))), Vector64.Create(BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(inY)))));
			mValue = mValue.WithUpper(AdvSimd.Arm64.DuplicateToVector128(inZ));
		}
		else
		{
			mValue = mValue.WithElement(0, inX);
			mValue = mValue.WithElement(1, inY);
			mValue = mValue.WithElement(2, inZ);
		}
	}

	/// <summary>
	/// Load 3 doubles from memory
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public DVec3(in Double3 inV)
	{
		if (Avx.IsSupported)
		{
			// PORT-TODO(intrinsic): _mm_load_sd and _mm256_broadcast_sd load through a pointer to a field and have no direct method; scalar branch used
			mValue = mValue.WithElement(0, inV.x);
			mValue = mValue.WithElement(1, inV.y);
			mValue = mValue.WithElement(2, inV.z);
		}
		else if (Sse.IsSupported)
		{
			// PORT-TODO(intrinsic): _mm_loadu_pd loads through a pointer to a field and has no direct method; scalar branch used
			mValue = mValue.WithElement(0, inV.x);
			mValue = mValue.WithElement(1, inV.y);
			mValue = mValue.WithUpper(Vector128.Create(inV.z));
		}
		else if (AdvSimd.IsSupported)
		{
			// PORT-TODO(intrinsic): vld1q_f64 loads through a pointer to a field and has no direct method; scalar branch used
			mValue = mValue.WithElement(0, inV.x);
			mValue = mValue.WithElement(1, inV.y);
			mValue = mValue.WithUpper(AdvSimd.Arm64.DuplicateToVector128(inV.z));
		}
		else
		{
			mValue = mValue.WithElement(0, inV.x);
			mValue = mValue.WithElement(1, inV.y);
			mValue = mValue.WithElement(2, inV.z);
		}
	}

	/// <summary>
	/// Vector with all zeros
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sZero()
	{
		if (Avx.IsSupported)
		{
			return Vector256<double>.Zero;
		}
		else if (Sse.IsSupported)
		{
			Vector128<double> zero = Vector128<double>.Zero;
			return new DVec3(Vector256.Create(zero, zero));
		}
		else if (AdvSimd.IsSupported)
		{
			Vector128<double> zero = AdvSimd.Arm64.DuplicateToVector128(0.0);
			return new DVec3(Vector256.Create(zero, zero));
		}
		else
		{
			return new DVec3(0, 0, 0);
		}
	}

	/// <summary>
	/// Vector with all ones
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sOne()
	{
		return sReplicate(1.0);
	}

	/// <summary>
	/// Vectors with the principal axis
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sAxisX() { return new DVec3(1, 0, 0); }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sAxisY() { return new DVec3(0, 1, 0); }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sAxisZ() { return new DVec3(0, 0, 1); }

	/// <summary>
	/// Replicate inV across all components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sReplicate(double inV)
	{
		if (Avx.IsSupported)
		{
			return Vector256.Create(inV);
		}
		else if (Sse.IsSupported)
		{
			Vector128<double> value = Vector128.Create(inV);
			return new DVec3(Vector256.Create(value, value));
		}
		else if (AdvSimd.IsSupported)
		{
			Vector128<double> value = AdvSimd.Arm64.DuplicateToVector128(inV);
			return new DVec3(Vector256.Create(value, value));
		}
		else
		{
			return new DVec3(inV, inV, inV);
		}
	}

	/// <summary>
	/// Vector with all NaN's
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sNaN()
	{
		// PORT-TODO(other): numeric_limits<double>::quiet_NaN() has no mapping in the brief; double.NaN differs from the C++ quiet NaN in the sign bit
		return sReplicate(double.NaN);
	}

	/// <summary>
	/// Load 3 doubles from memory (reads 64 bits extra which it doesn't use)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sLoadDouble3Unsafe(in Double3 inV)
	{
		Vector256<double> v;
		if (Avx.IsSupported)
		{
			// PORT-TODO(intrinsic): _mm256_loadu_pd loads through a pointer to a field and has no direct method; scalar branch used
			v = Vector256.Create(inV.x, inV.y, inV.z, 0.0);
		}
		else if (Sse.IsSupported)
		{
			v = default;
			// PORT-TODO(intrinsic): _mm_loadu_pd loads through a pointer to a field and has no direct method; scalar branch used
			v = v.WithElement(0, inV.x);
			v = v.WithElement(1, inV.y);
			v = v.WithUpper(Vector128.Create(inV.z));
		}
		else if (AdvSimd.IsSupported)
		{
			// PORT-TODO(intrinsic): vld1q_f64_x2 loads through a pointer to a field and has no direct method; scalar branch used
			v = Vector256.Create(inV.x, inV.y, inV.z, 0.0);
		}
		else
		{
			v = Vector256.Create(inV.x, inV.y, inV.z, 0.0);
		}
		return sFixW(v);
	}

	/// <summary>
	/// Store 3 doubles to memory
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly void StoreDouble3(ref Double3 outV)
	{
		if (Avx.IsSupported)
		{
			// PORT-TODO(intrinsic): _mm_storeu_pd stores through a pointer to a field and has no direct method; scalar branch used
			outV.x = mValue.GetElement(0);
			outV.y = mValue.GetElement(1);
			outV.z = mValue.GetElement(2);
		}
		else if (Sse.IsSupported)
		{
			// PORT-TODO(intrinsic): _mm_storeu_pd stores through a pointer to a field and has no direct method; scalar branch used
			outV.x = mValue.GetElement(0);
			outV.y = mValue.GetElement(1);
			outV.z = mValue.GetElement(2);
		}
		else if (AdvSimd.IsSupported)
		{
			// PORT-TODO(intrinsic): vst1q_f64 stores through a pointer to a field and has no direct method; scalar branch used
			outV.x = mValue.GetElement(0);
			outV.y = mValue.GetElement(1);
			outV.z = mValue.GetElement(2);
		}
		else
		{
			outV.x = mValue.GetElement(0);
			outV.y = mValue.GetElement(1);
			outV.z = mValue.GetElement(2);
		}
	}

	/// <summary>
	/// Convert to float vector 3 rounding to nearest
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static explicit operator Vec3(DVec3 inLHS)
	{
		if (Avx.IsSupported)
		{
			return Avx.ConvertToVector128Single(inLHS.mValue);
		}
		else if (Sse.IsSupported)
		{
			Vector128<float> low = Sse2.ConvertToVector128Single(inLHS.mValue.GetLower());
			Vector128<float> high = Sse2.ConvertToVector128Single(inLHS.mValue.GetUpper());
			return Sse.Shuffle(low, high, (byte)((1 << 6) | (0 << 4) | (1 << 2) | 0));
		}
		else if (AdvSimd.IsSupported) // Disabled on MSVC because of internal compiler error: https://developercommunity.visualstudio.com/t/ARM64-NEON-vcvt_f32_f64-with-fp:fast-tr/11088003
		{
			return AdvSimd.Arm64.ConvertToSingleUpper(AdvSimd.Arm64.ConvertToSingleLower(inLHS.mValue.GetLower()), inLHS.mValue.GetUpper());
		}
		else
		{
			return new Vec3((float)inLHS.GetX(), (float)inLHS.GetY(), (float)inLHS.GetZ());
		}
	}

	/// <summary>
	/// Prepare to convert to float vector 3 rounding towards zero (returns DVec3 that can be converted to a Vec3 to get the rounding)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DVec3 PrepareRoundToZero()
	{
		// Float has 23 bit mantissa, double 52 bit mantissa => we lose 29 bits when converting from double to float
		const uint64 cDoubleToFloatMantissaLoss = (1U << 29) - 1;

		if (Avx.IsSupported)
		{
			return Avx.And(mValue, Vector256.Create(unchecked((int64)~cDoubleToFloatMantissaLoss)).AsDouble());
		}
		else if (Sse.IsSupported)
		{
			Vector128<double> mask = Vector128.Create(unchecked((int64)~cDoubleToFloatMantissaLoss)).AsDouble();
			return new DVec3(Vector256.Create(Sse2.And(mValue.GetLower(), mask), Sse2.And(mValue.GetUpper(), mask)));
		}
		else if (AdvSimd.IsSupported)
		{
			Vector128<uint64> mask = AdvSimd.DuplicateToVector128(~cDoubleToFloatMantissaLoss);
			return new DVec3(Vector256.Create(AdvSimd.And(mValue.GetLower().AsUInt64(), mask).AsDouble(),
											  AdvSimd.And(mValue.GetUpper().AsUInt64(), mask).AsDouble()));
		}
		else
		{
			double x = BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(mValue.GetElement(0)) & ~cDoubleToFloatMantissaLoss);
			double y = BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(mValue.GetElement(1)) & ~cDoubleToFloatMantissaLoss);
			double z = BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(mValue.GetElement(2)) & ~cDoubleToFloatMantissaLoss);

			return new DVec3(x, y, z);
		}
	}

	/// <summary>
	/// Prepare to convert to float vector 3 rounding towards positive/negative inf (returns DVec3 that can be converted to a Vec3 to get the rounding)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DVec3 PrepareRoundToInf()
	{
		// Float has 23 bit mantissa, double 52 bit mantissa => we lose 29 bits when converting from double to float
		const uint64 cDoubleToFloatMantissaLoss = (1U << 29) - 1;

		// Test in the integer domain, the masked value is a denormal which would compare equal to zero when flushing denormals to zero
		if (Avx512F.VL.IsSupported && Avx512DQ.VL.IsSupported)
		{
			// PORT-TODO(intrinsic): _mm256_testn_epi64_mask and _mm256_mask_blend_pd use mask registers and have no direct method; scalar branch used
			uint64 ux = BitConverter.DoubleToUInt64Bits(mValue.GetElement(0));
			uint64 uy = BitConverter.DoubleToUInt64Bits(mValue.GetElement(1));
			uint64 uz = BitConverter.DoubleToUInt64Bits(mValue.GetElement(2));

			double x = BitConverter.UInt64BitsToDouble((ux & cDoubleToFloatMantissaLoss) == 0 ? ux : (ux | cDoubleToFloatMantissaLoss));
			double y = BitConverter.UInt64BitsToDouble((uy & cDoubleToFloatMantissaLoss) == 0 ? uy : (uy | cDoubleToFloatMantissaLoss));
			double z = BitConverter.UInt64BitsToDouble((uz & cDoubleToFloatMantissaLoss) == 0 ? uz : (uz | cDoubleToFloatMantissaLoss));

			return new DVec3(x, y, z);
		}
		else if (Avx.IsSupported)
		{
			Vector256<int64> mantissa_loss = Vector256.Create((int64)cDoubleToFloatMantissaLoss);
			Vector256<double> value_and_mantissa_loss = Avx.And(mValue, mantissa_loss.AsDouble());
			Vector256<double> one = Vector256.Create(1.0);
			Vector256<double> loss_or_one = Avx.Or(value_and_mantissa_loss, one); // Add one to avoid comparing denormals, integer compare unavailable on AVX
			Vector256<double> is_zero = Avx.Compare(loss_or_one, one, FloatComparisonMode.OrderedEqualNonSignaling);
			Vector256<double> value_or_mantissa_loss = Avx.Or(mValue, mantissa_loss.AsDouble());
			return Avx.BlendVariable(value_or_mantissa_loss, mValue, is_zero);
		}
		else if (Sse41.IsSupported)
		{
			Vector128<int64> mantissa_loss = Vector128.Create((int64)cDoubleToFloatMantissaLoss);
			Vector128<int64> zero = Vector128<int64>.Zero;
			Vector128<int64> value_low = mValue.GetLower().AsInt64();
			Vector128<int64> value_high = mValue.GetUpper().AsInt64();
			Vector128<int64> is_zero_low = Sse41.CompareEqual(Sse2.And(value_low, mantissa_loss), zero);
			Vector128<int64> is_zero_high = Sse41.CompareEqual(Sse2.And(value_high, mantissa_loss), zero);
			value_low = Sse2.Or(value_low, Sse2.AndNot(is_zero_low, mantissa_loss));
			value_high = Sse2.Or(value_high, Sse2.AndNot(is_zero_high, mantissa_loss));
			return new DVec3(Vector256.Create(value_low.AsDouble(), value_high.AsDouble()));
		}
		else if (AdvSimd.IsSupported)
		{
			Vector128<uint64> mantissa_loss = AdvSimd.DuplicateToVector128(cDoubleToFloatMantissaLoss);
			Vector128<uint64> value_low = mValue.GetLower().AsUInt64();
			Vector128<uint64> value_high = mValue.GetUpper().AsUInt64();
			Vector128<uint64> has_loss_low = AdvSimd.Arm64.CompareTest(value_low, mantissa_loss);
			Vector128<uint64> has_loss_high = AdvSimd.Arm64.CompareTest(value_high, mantissa_loss);
			value_low = AdvSimd.Or(value_low, AdvSimd.And(has_loss_low, mantissa_loss));
			value_high = AdvSimd.Or(value_high, AdvSimd.And(has_loss_high, mantissa_loss));
			return new DVec3(Vector256.Create(value_low.AsDouble(), value_high.AsDouble()));
		}
		else
		{
			uint64 ux = BitConverter.DoubleToUInt64Bits(mValue.GetElement(0));
			uint64 uy = BitConverter.DoubleToUInt64Bits(mValue.GetElement(1));
			uint64 uz = BitConverter.DoubleToUInt64Bits(mValue.GetElement(2));

			double x = BitConverter.UInt64BitsToDouble((ux & cDoubleToFloatMantissaLoss) == 0 ? ux : (ux | cDoubleToFloatMantissaLoss));
			double y = BitConverter.UInt64BitsToDouble((uy & cDoubleToFloatMantissaLoss) == 0 ? uy : (uy | cDoubleToFloatMantissaLoss));
			double z = BitConverter.UInt64BitsToDouble((uz & cDoubleToFloatMantissaLoss) == 0 ? uz : (uz | cDoubleToFloatMantissaLoss));

			return new DVec3(x, y, z);
		}
	}

	/// <summary>
	/// Convert to float vector 3 rounding down
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 ToVec3RoundDown()
	{
		DVec3 to_zero = PrepareRoundToZero();
		DVec3 to_inf = PrepareRoundToInf();
		return (Vec3)DVec3.sSelect(to_zero, to_inf, DVec3.sLess(this, DVec3.sZero()));
	}

	/// <summary>
	/// Convert to float vector 3 rounding up
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 ToVec3RoundUp()
	{
		DVec3 to_zero = PrepareRoundToZero();
		DVec3 to_inf = PrepareRoundToInf();
		return (Vec3)DVec3.sSelect(to_inf, to_zero, DVec3.sLess(this, DVec3.sZero()));
	}

	/// <summary>
	/// Return the minimum value of each of the components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sMin(DVec3Arg inV1, DVec3Arg inV2)
	{
		if (Avx.IsSupported)
		{
			return Avx.Min(inV1.mValue, inV2.mValue);
		}
		else if (Sse.IsSupported)
		{
			return new DVec3(Vector256.Create(Sse2.Min(inV1.mValue.GetLower(), inV2.mValue.GetLower()), Sse2.Min(inV1.mValue.GetUpper(), inV2.mValue.GetUpper())));
		}
		else if (AdvSimd.IsSupported)
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Min(inV1.mValue.GetLower(), inV2.mValue.GetLower()), AdvSimd.Arm64.Min(inV1.mValue.GetUpper(), inV2.mValue.GetUpper())));
		}
		else
		{
			// PORT-TODO(other): std::min has no mapping in the brief; Math.Min differs from std::min for NaN
			return new DVec3(Math.Min(inV1.mValue.GetElement(0), inV2.mValue.GetElement(0)),
							 Math.Min(inV1.mValue.GetElement(1), inV2.mValue.GetElement(1)),
							 Math.Min(inV1.mValue.GetElement(2), inV2.mValue.GetElement(2)));
		}
	}

	/// <summary>
	/// Return the maximum of each of the components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sMax(DVec3Arg inV1, DVec3Arg inV2)
	{
		if (Avx.IsSupported)
		{
			return Avx.Max(inV1.mValue, inV2.mValue);
		}
		else if (Sse.IsSupported)
		{
			return new DVec3(Vector256.Create(Sse2.Max(inV1.mValue.GetLower(), inV2.mValue.GetLower()), Sse2.Max(inV1.mValue.GetUpper(), inV2.mValue.GetUpper())));
		}
		else if (AdvSimd.IsSupported)
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Max(inV1.mValue.GetLower(), inV2.mValue.GetLower()), AdvSimd.Arm64.Max(inV1.mValue.GetUpper(), inV2.mValue.GetUpper())));
		}
		else
		{
			// PORT-TODO(other): std::max has no mapping in the brief; Math.Max differs from std::max for NaN
			return new DVec3(Math.Max(inV1.mValue.GetElement(0), inV2.mValue.GetElement(0)),
							 Math.Max(inV1.mValue.GetElement(1), inV2.mValue.GetElement(1)),
							 Math.Max(inV1.mValue.GetElement(2), inV2.mValue.GetElement(2)));
		}
	}

	/// <summary>
	/// Clamp a vector between min and max (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sClamp(DVec3Arg inV, DVec3Arg inMin, DVec3Arg inMax)
	{
		return sMax(sMin(inV, inMax), inMin);
	}

	/// <summary>
	/// Equals (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sEquals(DVec3Arg inV1, DVec3Arg inV2)
	{
		if (Avx.IsSupported)
		{
			return Avx.Compare(inV1.mValue, inV2.mValue, FloatComparisonMode.OrderedEqualNonSignaling);
		}
		else if (Sse.IsSupported)
		{
			return new DVec3(Vector256.Create(Sse2.CompareEqual(inV1.mValue.GetLower(), inV2.mValue.GetLower()), Sse2.CompareEqual(inV1.mValue.GetUpper(), inV2.mValue.GetUpper())));
		}
		else if (AdvSimd.IsSupported)
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.CompareEqual(inV1.mValue.GetLower(), inV2.mValue.GetLower()).AsUInt64().AsDouble(), AdvSimd.Arm64.CompareEqual(inV1.mValue.GetUpper(), inV2.mValue.GetUpper()).AsUInt64().AsDouble()));
		}
		else
		{
			return new DVec3(inV1.mValue.GetElement(0) == inV2.mValue.GetElement(0) ? cTrue : cFalse,
							 inV1.mValue.GetElement(1) == inV2.mValue.GetElement(1) ? cTrue : cFalse,
							 inV1.mValue.GetElement(2) == inV2.mValue.GetElement(2) ? cTrue : cFalse);
		}
	}

	/// <summary>
	/// Less than (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sLess(DVec3Arg inV1, DVec3Arg inV2)
	{
		if (Avx.IsSupported)
		{
			return Avx.Compare(inV1.mValue, inV2.mValue, FloatComparisonMode.OrderedLessThanNonSignaling);
		}
		else if (Sse.IsSupported)
		{
			return new DVec3(Vector256.Create(Sse2.CompareLessThan(inV1.mValue.GetLower(), inV2.mValue.GetLower()), Sse2.CompareLessThan(inV1.mValue.GetUpper(), inV2.mValue.GetUpper())));
		}
		else if (AdvSimd.IsSupported)
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.CompareLessThan(inV1.mValue.GetLower(), inV2.mValue.GetLower()).AsUInt64().AsDouble(), AdvSimd.Arm64.CompareLessThan(inV1.mValue.GetUpper(), inV2.mValue.GetUpper()).AsUInt64().AsDouble()));
		}
		else
		{
			return new DVec3(inV1.mValue.GetElement(0) < inV2.mValue.GetElement(0) ? cTrue : cFalse,
							 inV1.mValue.GetElement(1) < inV2.mValue.GetElement(1) ? cTrue : cFalse,
							 inV1.mValue.GetElement(2) < inV2.mValue.GetElement(2) ? cTrue : cFalse);
		}
	}

	/// <summary>
	/// Less than or equal (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sLessOrEqual(DVec3Arg inV1, DVec3Arg inV2)
	{
		if (Avx.IsSupported)
		{
			return Avx.Compare(inV1.mValue, inV2.mValue, FloatComparisonMode.OrderedLessThanOrEqualNonSignaling);
		}
		else if (Sse.IsSupported)
		{
			return new DVec3(Vector256.Create(Sse2.CompareLessThanOrEqual(inV1.mValue.GetLower(), inV2.mValue.GetLower()), Sse2.CompareLessThanOrEqual(inV1.mValue.GetUpper(), inV2.mValue.GetUpper())));
		}
		else if (AdvSimd.IsSupported)
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.CompareLessThanOrEqual(inV1.mValue.GetLower(), inV2.mValue.GetLower()).AsUInt64().AsDouble(), AdvSimd.Arm64.CompareLessThanOrEqual(inV1.mValue.GetUpper(), inV2.mValue.GetUpper()).AsUInt64().AsDouble()));
		}
		else
		{
			return new DVec3(inV1.mValue.GetElement(0) <= inV2.mValue.GetElement(0) ? cTrue : cFalse,
							 inV1.mValue.GetElement(1) <= inV2.mValue.GetElement(1) ? cTrue : cFalse,
							 inV1.mValue.GetElement(2) <= inV2.mValue.GetElement(2) ? cTrue : cFalse);
		}
	}

	/// <summary>
	/// Greater than (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sGreater(DVec3Arg inV1, DVec3Arg inV2)
	{
		if (Avx.IsSupported)
		{
			return Avx.Compare(inV1.mValue, inV2.mValue, FloatComparisonMode.OrderedGreaterThanNonSignaling);
		}
		else if (Sse.IsSupported)
		{
			return new DVec3(Vector256.Create(Sse2.CompareGreaterThan(inV1.mValue.GetLower(), inV2.mValue.GetLower()), Sse2.CompareGreaterThan(inV1.mValue.GetUpper(), inV2.mValue.GetUpper())));
		}
		else if (AdvSimd.IsSupported)
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.CompareGreaterThan(inV1.mValue.GetLower(), inV2.mValue.GetLower()).AsUInt64().AsDouble(), AdvSimd.Arm64.CompareGreaterThan(inV1.mValue.GetUpper(), inV2.mValue.GetUpper()).AsUInt64().AsDouble()));
		}
		else
		{
			return new DVec3(inV1.mValue.GetElement(0) > inV2.mValue.GetElement(0) ? cTrue : cFalse,
							 inV1.mValue.GetElement(1) > inV2.mValue.GetElement(1) ? cTrue : cFalse,
							 inV1.mValue.GetElement(2) > inV2.mValue.GetElement(2) ? cTrue : cFalse);
		}
	}

	/// <summary>
	/// Greater than or equal (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sGreaterOrEqual(DVec3Arg inV1, DVec3Arg inV2)
	{
		if (Avx.IsSupported)
		{
			return Avx.Compare(inV1.mValue, inV2.mValue, FloatComparisonMode.OrderedGreaterThanOrEqualNonSignaling);
		}
		else if (Sse.IsSupported)
		{
			return new DVec3(Vector256.Create(Sse2.CompareGreaterThanOrEqual(inV1.mValue.GetLower(), inV2.mValue.GetLower()), Sse2.CompareGreaterThanOrEqual(inV1.mValue.GetUpper(), inV2.mValue.GetUpper())));
		}
		else if (AdvSimd.IsSupported)
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.CompareGreaterThanOrEqual(inV1.mValue.GetLower(), inV2.mValue.GetLower()).AsUInt64().AsDouble(), AdvSimd.Arm64.CompareGreaterThanOrEqual(inV1.mValue.GetUpper(), inV2.mValue.GetUpper()).AsUInt64().AsDouble()));
		}
		else
		{
			return new DVec3(inV1.mValue.GetElement(0) >= inV2.mValue.GetElement(0) ? cTrue : cFalse,
							 inV1.mValue.GetElement(1) >= inV2.mValue.GetElement(1) ? cTrue : cFalse,
							 inV1.mValue.GetElement(2) >= inV2.mValue.GetElement(2) ? cTrue : cFalse);
		}
	}

	/// <summary>
	/// Calculates inMul1 * inMul2 + inAdd
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sFusedMultiplyAdd(DVec3Arg inMul1, DVec3Arg inMul2, DVec3Arg inAdd)
	{
		return inMul1 * inMul2 + inAdd;
	}

	/// <summary>
	/// Component wise select, returns inNotSet when highest bit of inControl = 0 and inSet when highest bit of inControl = 1
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sSelect(DVec3Arg inNotSet, DVec3Arg inSet, DVec3Arg inControl)
	{
		if (Avx.IsSupported)
		{
			return Avx.BlendVariable(inNotSet.mValue, inSet.mValue, inControl.mValue);
		}
		else if (Sse41.IsSupported)
		{
			Vector256<double> v = Vector256.Create(Sse41.BlendVariable(inNotSet.mValue.GetLower(), inSet.mValue.GetLower(), inControl.mValue.GetLower()), Sse41.BlendVariable(inNotSet.mValue.GetUpper(), inSet.mValue.GetUpper(), inControl.mValue.GetUpper()));
			return sFixW(v);
		}
		else if (AdvSimd.IsSupported)
		{
			Vector256<double> v = Vector256.Create(AdvSimd.BitwiseSelect(AdvSimd.ShiftRightArithmetic(inControl.mValue.GetLower().AsInt64(), 63).AsUInt64().AsDouble(), inSet.mValue.GetLower(), inNotSet.mValue.GetLower()),
												   AdvSimd.BitwiseSelect(AdvSimd.ShiftRightArithmetic(inControl.mValue.GetUpper().AsInt64(), 63).AsUInt64().AsDouble(), inSet.mValue.GetUpper(), inNotSet.mValue.GetUpper()));
			return sFixW(v);
		}
		else
		{
			DVec3 result = new DVec3();
			for (int i = 0; i < 3; i++)
				result.mValue = result.mValue.WithElement(i, (BitConverter.DoubleToUInt64Bits(inControl.mValue.GetElement(i)) & ((uint64)1 << 63)) != 0 ? inSet.mValue.GetElement(i) : inNotSet.mValue.GetElement(i));
			return result;
		}
	}

	/// <summary>
	/// Logical or (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sOr(DVec3Arg inV1, DVec3Arg inV2)
	{
		if (Avx.IsSupported)
		{
			return Avx.Or(inV1.mValue, inV2.mValue);
		}
		else if (Sse.IsSupported)
		{
			return new DVec3(Vector256.Create(Sse2.Or(inV1.mValue.GetLower(), inV2.mValue.GetLower()), Sse2.Or(inV1.mValue.GetUpper(), inV2.mValue.GetUpper())));
		}
		else if (AdvSimd.IsSupported)
		{
			return new DVec3(Vector256.Create(AdvSimd.Or(inV1.mValue.GetLower().AsUInt64(), inV2.mValue.GetLower().AsUInt64()).AsDouble(),
											  AdvSimd.Or(inV1.mValue.GetUpper().AsUInt64(), inV2.mValue.GetUpper().AsUInt64()).AsDouble()));
		}
		else
		{
			return new DVec3(BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(inV1.mValue.GetElement(0)) | BitConverter.DoubleToUInt64Bits(inV2.mValue.GetElement(0))),
							 BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(inV1.mValue.GetElement(1)) | BitConverter.DoubleToUInt64Bits(inV2.mValue.GetElement(1))),
							 BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(inV1.mValue.GetElement(2)) | BitConverter.DoubleToUInt64Bits(inV2.mValue.GetElement(2))));
		}
	}

	/// <summary>
	/// Logical xor (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sXor(DVec3Arg inV1, DVec3Arg inV2)
	{
		if (Avx.IsSupported)
		{
			return Avx.Xor(inV1.mValue, inV2.mValue);
		}
		else if (Sse.IsSupported)
		{
			return new DVec3(Vector256.Create(Sse2.Xor(inV1.mValue.GetLower(), inV2.mValue.GetLower()), Sse2.Xor(inV1.mValue.GetUpper(), inV2.mValue.GetUpper())));
		}
		else if (AdvSimd.IsSupported)
		{
			return new DVec3(Vector256.Create(AdvSimd.Xor(inV1.mValue.GetLower().AsUInt64(), inV2.mValue.GetLower().AsUInt64()).AsDouble(),
											  AdvSimd.Xor(inV1.mValue.GetUpper().AsUInt64(), inV2.mValue.GetUpper().AsUInt64()).AsDouble()));
		}
		else
		{
			return new DVec3(BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(inV1.mValue.GetElement(0)) ^ BitConverter.DoubleToUInt64Bits(inV2.mValue.GetElement(0))),
							 BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(inV1.mValue.GetElement(1)) ^ BitConverter.DoubleToUInt64Bits(inV2.mValue.GetElement(1))),
							 BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(inV1.mValue.GetElement(2)) ^ BitConverter.DoubleToUInt64Bits(inV2.mValue.GetElement(2))));
		}
	}

	/// <summary>
	/// Logical and (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sAnd(DVec3Arg inV1, DVec3Arg inV2)
	{
		if (Avx.IsSupported)
		{
			return Avx.And(inV1.mValue, inV2.mValue);
		}
		else if (Sse.IsSupported)
		{
			return new DVec3(Vector256.Create(Sse2.And(inV1.mValue.GetLower(), inV2.mValue.GetLower()), Sse2.And(inV1.mValue.GetUpper(), inV2.mValue.GetUpper())));
		}
		else if (AdvSimd.IsSupported)
		{
			return new DVec3(Vector256.Create(AdvSimd.And(inV1.mValue.GetLower().AsUInt64(), inV2.mValue.GetLower().AsUInt64()).AsDouble(),
											  AdvSimd.And(inV1.mValue.GetUpper().AsUInt64(), inV2.mValue.GetUpper().AsUInt64()).AsDouble()));
		}
		else
		{
			return new DVec3(BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(inV1.mValue.GetElement(0)) & BitConverter.DoubleToUInt64Bits(inV2.mValue.GetElement(0))),
							 BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(inV1.mValue.GetElement(1)) & BitConverter.DoubleToUInt64Bits(inV2.mValue.GetElement(1))),
							 BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(inV1.mValue.GetElement(2)) & BitConverter.DoubleToUInt64Bits(inV2.mValue.GetElement(2))));
		}
	}

	/// <summary>
	/// Store if X is true in bit 0, Y in bit 1, Z in bit 2 and W in bit 3 (true is when highest bit of component is set)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly int GetTrues()
	{
		if (Avx.IsSupported)
		{
			return Avx.MoveMask(mValue) & 0x7;
		}
		else if (Sse.IsSupported)
		{
			return (Sse2.MoveMask(mValue.GetLower()) + (Sse2.MoveMask(mValue.GetUpper()) << 2)) & 0x7;
		}
		else
		{
			return (int)((BitConverter.DoubleToUInt64Bits(mValue.GetElement(0)) >> 63) | ((BitConverter.DoubleToUInt64Bits(mValue.GetElement(1)) >> 63) << 1) | ((BitConverter.DoubleToUInt64Bits(mValue.GetElement(2)) >> 63) << 2));
		}
	}

	/// <summary>
	/// Test if any of the components are true (true is when highest bit of component is set)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool TestAnyTrue()
	{
		return GetTrues() != 0;
	}

	/// <summary>
	/// Test if all components are true (true is when highest bit of component is set)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool TestAllTrue()
	{
		return GetTrues() == 0x7;
	}

	/// <summary>
	/// Get individual components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly double GetX()
	{
		if (Avx.IsSupported)
		{
			return mValue.GetLower().ToScalar();
		}
		else if (Sse.IsSupported)
		{
			return mValue.GetLower().ToScalar();
		}
		else if (AdvSimd.IsSupported)
		{
			return mValue.GetLower().GetElement(0);
		}
		else
		{
			return mValue.GetElement(0);
		}
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly double GetY()
	{
		if (Avx.IsSupported)
		{
			return mValue.GetElement(1);
		}
		else if (Sse.IsSupported)
		{
			return mValue.GetElement(1);
		}
		else if (AdvSimd.IsSupported)
		{
			return mValue.GetLower().GetElement(1);
		}
		else
		{
			return mValue.GetElement(1);
		}
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly double GetZ()
	{
		if (Avx.IsSupported)
		{
			return mValue.GetElement(2);
		}
		else if (Sse.IsSupported)
		{
			return mValue.GetUpper().ToScalar();
		}
		else if (AdvSimd.IsSupported)
		{
			return mValue.GetUpper().GetElement(0);
		}
		else
		{
			return mValue.GetElement(2);
		}
	}

	/// <summary>
	/// Set individual components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetX(double inX) { mValue = mValue.WithElement(0, inX); }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetY(double inY) { mValue = mValue.WithElement(1, inY); }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetZ(double inZ) { mValue = mValue.WithElement(3, inZ); mValue = mValue.WithElement(2, inZ); } // Assure Z and W are the same

	/// <summary>
	/// Set all components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void Set(double inX, double inY, double inZ) { this = new DVec3(inX, inY, inZ); }

	/// <summary>
	/// Get double component by index
	/// </summary>
	public readonly double this[uint inCoordinate]
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		get { JPH.Assert(inCoordinate < 3); return mValue.GetElement((int)inCoordinate); }
	}

	/// <summary>
	/// Set double component by index
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetComponent(uint inCoordinate, double inValue) { JPH.Assert(inCoordinate < 3); mValue = mValue.WithElement((int)inCoordinate, inValue); mValue = sFixW(mValue); } // Assure Z and W are the same

	/// <summary>
	/// Comparison
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool operator ==(DVec3 inLHS, DVec3Arg inV2)
	{
		return sEquals(inLHS, inV2).TestAllTrue();
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool operator !=(DVec3 inLHS, DVec3Arg inV2) { return !(inLHS == inV2); }

	public override readonly bool Equals(object? inObj) => inObj is DVec3 inOther && this == inOther;

	public override readonly int GetHashCode() => (int)GetHash();

	/// <summary>
	/// Test if two vectors are close
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool IsClose(DVec3Arg inV2, double inMaxDistSq = 1.0e-24)
	{
		return (inV2 - this).LengthSq() <= inMaxDistSq;
	}

	/// <summary>
	/// Test if vector is near zero
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool IsNearZero(double inMaxDistSq = 1.0e-24)
	{
		return LengthSq() <= inMaxDistSq;
	}

	/// <summary>
	/// Test if length^2 of this vector is within the range [1 - inTolerance, 1 + inTolerance]
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool IsNormalized(double inTolerance = 1.0e-12)
	{
		return Math.Abs(LengthSq() - 1.0) <= inTolerance;
	}

	/// <summary>
	/// Test if vector contains NaN elements
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool IsNaN()
	{
		if (Avx512F.VL.IsSupported && Avx512DQ.VL.IsSupported)
		{
			// PORT-TODO(intrinsic): _mm256_fpclass_pd_mask has no direct method; scalar branch used
			return double.IsNaN(mValue.GetElement(0)) || double.IsNaN(mValue.GetElement(1)) || double.IsNaN(mValue.GetElement(2));
		}
		else if (Avx.IsSupported)
		{
			return (Avx.MoveMask(Avx.Compare(mValue, mValue, FloatComparisonMode.UnorderedNonSignaling)) & 0x7) != 0;
		}
		else if (Sse.IsSupported)
		{
			return ((Sse2.MoveMask(Sse2.CompareUnordered(mValue.GetLower(), mValue.GetLower())) + (Sse2.MoveMask(Sse2.CompareUnordered(mValue.GetUpper(), mValue.GetUpper())) << 2)) & 0x7) != 0;
		}
		else
		{
			return double.IsNaN(mValue.GetElement(0)) || double.IsNaN(mValue.GetElement(1)) || double.IsNaN(mValue.GetElement(2));
		}
	}

	/// <summary>
	/// Multiply two double vectors (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 operator *(DVec3 inLHS, DVec3Arg inV2)
	{
		if (Avx.IsSupported)
		{
			return Avx.Multiply(inLHS.mValue, inV2.mValue);
		}
		else if (Sse.IsSupported)
		{
			return new DVec3(Vector256.Create(Sse2.Multiply(inLHS.mValue.GetLower(), inV2.mValue.GetLower()), Sse2.Multiply(inLHS.mValue.GetUpper(), inV2.mValue.GetUpper())));
		}
		else if (AdvSimd.IsSupported)
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Multiply(inLHS.mValue.GetLower(), inV2.mValue.GetLower()), AdvSimd.Arm64.Multiply(inLHS.mValue.GetUpper(), inV2.mValue.GetUpper())));
		}
		else
		{
			return new DVec3(inLHS.mValue.GetElement(0) * inV2.mValue.GetElement(0), inLHS.mValue.GetElement(1) * inV2.mValue.GetElement(1), inLHS.mValue.GetElement(2) * inV2.mValue.GetElement(2));
		}
	}

	/// <summary>
	/// Multiply vector with double
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 operator *(DVec3 inLHS, double inV2)
	{
		if (Avx.IsSupported)
		{
			return Avx.Multiply(inLHS.mValue, Vector256.Create(inV2));
		}
		else if (Sse.IsSupported)
		{
			Vector128<double> v = Vector128.Create(inV2);
			return new DVec3(Vector256.Create(Sse2.Multiply(inLHS.mValue.GetLower(), v), Sse2.Multiply(inLHS.mValue.GetUpper(), v)));
		}
		else if (AdvSimd.IsSupported)
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.MultiplyByScalar(inLHS.mValue.GetLower(), Vector64.Create(inV2)), AdvSimd.Arm64.MultiplyByScalar(inLHS.mValue.GetUpper(), Vector64.Create(inV2))));
		}
		else
		{
			return new DVec3(inLHS.mValue.GetElement(0) * inV2, inLHS.mValue.GetElement(1) * inV2, inLHS.mValue.GetElement(2) * inV2);
		}
	}

	/// <summary>
	/// Multiply vector with double
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 operator *(double inV1, DVec3Arg inV2)
	{
		if (Avx.IsSupported)
		{
			return Avx.Multiply(Vector256.Create(inV1), inV2.mValue);
		}
		else if (Sse.IsSupported)
		{
			Vector128<double> v = Vector128.Create(inV1);
			return new DVec3(Vector256.Create(Sse2.Multiply(v, inV2.mValue.GetLower()), Sse2.Multiply(v, inV2.mValue.GetUpper())));
		}
		else if (AdvSimd.IsSupported)
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.MultiplyByScalar(inV2.mValue.GetLower(), Vector64.Create(inV1)), AdvSimd.Arm64.MultiplyByScalar(inV2.mValue.GetUpper(), Vector64.Create(inV1))));
		}
		else
		{
			return new DVec3(inV1 * inV2.mValue.GetElement(0), inV1 * inV2.mValue.GetElement(1), inV1 * inV2.mValue.GetElement(2));
		}
	}

	/// <summary>
	/// Divide vector by double
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 operator /(DVec3 inLHS, double inV2)
	{
		if (Avx.IsSupported)
		{
			return Avx.Divide(inLHS.mValue, Vector256.Create(inV2));
		}
		else if (Sse.IsSupported)
		{
			Vector128<double> v = Vector128.Create(inV2);
			return new DVec3(Vector256.Create(Sse2.Divide(inLHS.mValue.GetLower(), v), Sse2.Divide(inLHS.mValue.GetUpper(), v)));
		}
		else if (AdvSimd.IsSupported)
		{
			Vector128<double> v = AdvSimd.Arm64.DuplicateToVector128(inV2);
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Divide(inLHS.mValue.GetLower(), v), AdvSimd.Arm64.Divide(inLHS.mValue.GetUpper(), v)));
		}
		else
		{
			return new DVec3(inLHS.mValue.GetElement(0) / inV2, inLHS.mValue.GetElement(1) / inV2, inLHS.mValue.GetElement(2) / inV2);
		}
	}

	// Multiply vector with double
	// JPH_INLINE DVec3 &operator *= (double inV2); // derived by C# from operator *

	// Multiply vector with vector
	// JPH_INLINE DVec3 &operator *= (DVec3Arg inV2); // derived by C# from operator *

	// Divide vector by double
	// JPH_INLINE DVec3 &operator /= (double inV2); // derived by C# from operator /

	/// <summary>
	/// Add two vectors (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 operator +(DVec3 inLHS, Vec3Arg inV2)
	{
		if (Avx.IsSupported)
		{
			return Avx.Add(inLHS.mValue, Avx.ConvertToVector256Double(inV2.mValue));
		}
		else if (Sse.IsSupported)
		{
			return new DVec3(Vector256.Create(Sse2.Add(inLHS.mValue.GetLower(), Sse2.ConvertToVector128Double(inV2.mValue)), Sse2.Add(inLHS.mValue.GetUpper(), Sse2.ConvertToVector128Double(Sse.Shuffle(inV2.mValue, inV2.mValue, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))))));
		}
		else if (AdvSimd.IsSupported)
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Add(inLHS.mValue.GetLower(), AdvSimd.Arm64.ConvertToDouble(inV2.mValue.GetLower())), AdvSimd.Arm64.Add(inLHS.mValue.GetUpper(), AdvSimd.Arm64.ConvertToDoubleUpper(inV2.mValue))));
		}
		else
		{
			return new DVec3(inLHS.mValue.GetElement(0) + inV2.mValue.GetElement(0), inLHS.mValue.GetElement(1) + inV2.mValue.GetElement(1), inLHS.mValue.GetElement(2) + inV2.mValue.GetElement(2));
		}
	}

	/// <summary>
	/// Add two double vectors (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 operator +(DVec3 inLHS, DVec3Arg inV2)
	{
		if (Avx.IsSupported)
		{
			return Avx.Add(inLHS.mValue, inV2.mValue);
		}
		else if (Sse.IsSupported)
		{
			return new DVec3(Vector256.Create(Sse2.Add(inLHS.mValue.GetLower(), inV2.mValue.GetLower()), Sse2.Add(inLHS.mValue.GetUpper(), inV2.mValue.GetUpper())));
		}
		else if (AdvSimd.IsSupported)
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Add(inLHS.mValue.GetLower(), inV2.mValue.GetLower()), AdvSimd.Arm64.Add(inLHS.mValue.GetUpper(), inV2.mValue.GetUpper())));
		}
		else
		{
			return new DVec3(inLHS.mValue.GetElement(0) + inV2.mValue.GetElement(0), inLHS.mValue.GetElement(1) + inV2.mValue.GetElement(1), inLHS.mValue.GetElement(2) + inV2.mValue.GetElement(2));
		}
	}

	// Add two vectors (component wise)
	// JPH_INLINE DVec3 &operator += (Vec3Arg inV2); // derived by C# from operator +

	// Add two double vectors (component wise)
	// JPH_INLINE DVec3 &operator += (DVec3Arg inV2); // derived by C# from operator +

	/// <summary>
	/// Negate
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 operator -(DVec3 inLHS)
	{
		if (Avx.IsSupported)
		{
			return Avx.Subtract(Vector256<double>.Zero, inLHS.mValue);
		}
		else if (Sse.IsSupported)
		{
			Vector128<double> zero = Vector128<double>.Zero;
			return new DVec3(Vector256.Create(Sse2.Subtract(zero, inLHS.mValue.GetLower()), Sse2.Subtract(zero, inLHS.mValue.GetUpper())));
		}
		else if (AdvSimd.IsSupported)
		{
			Vector128<double> zero = AdvSimd.Arm64.DuplicateToVector128(0);
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Subtract(zero, inLHS.mValue.GetLower()), AdvSimd.Arm64.Subtract(zero, inLHS.mValue.GetUpper())));
		}
		else
		{
			return new DVec3(0.0 - inLHS.mValue.GetElement(0), 0.0 - inLHS.mValue.GetElement(1), 0.0 - inLHS.mValue.GetElement(2));
		}
	}

	/// <summary>
	/// Subtract two vectors (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 operator -(DVec3 inLHS, Vec3Arg inV2)
	{
		if (Avx.IsSupported)
		{
			return Avx.Subtract(inLHS.mValue, Avx.ConvertToVector256Double(inV2.mValue));
		}
		else if (Sse.IsSupported)
		{
			return new DVec3(Vector256.Create(Sse2.Subtract(inLHS.mValue.GetLower(), Sse2.ConvertToVector128Double(inV2.mValue)), Sse2.Subtract(inLHS.mValue.GetUpper(), Sse2.ConvertToVector128Double(Sse.Shuffle(inV2.mValue, inV2.mValue, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))))));
		}
		else if (AdvSimd.IsSupported)
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Subtract(inLHS.mValue.GetLower(), AdvSimd.Arm64.ConvertToDouble(inV2.mValue.GetLower())), AdvSimd.Arm64.Subtract(inLHS.mValue.GetUpper(), AdvSimd.Arm64.ConvertToDoubleUpper(inV2.mValue))));
		}
		else
		{
			return new DVec3(inLHS.mValue.GetElement(0) - inV2.mValue.GetElement(0), inLHS.mValue.GetElement(1) - inV2.mValue.GetElement(1), inLHS.mValue.GetElement(2) - inV2.mValue.GetElement(2));
		}
	}

	/// <summary>
	/// Subtract two double vectors (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 operator -(DVec3 inLHS, DVec3Arg inV2)
	{
		if (Avx.IsSupported)
		{
			return Avx.Subtract(inLHS.mValue, inV2.mValue);
		}
		else if (Sse.IsSupported)
		{
			return new DVec3(Vector256.Create(Sse2.Subtract(inLHS.mValue.GetLower(), inV2.mValue.GetLower()), Sse2.Subtract(inLHS.mValue.GetUpper(), inV2.mValue.GetUpper())));
		}
		else if (AdvSimd.IsSupported)
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Subtract(inLHS.mValue.GetLower(), inV2.mValue.GetLower()), AdvSimd.Arm64.Subtract(inLHS.mValue.GetUpper(), inV2.mValue.GetUpper())));
		}
		else
		{
			return new DVec3(inLHS.mValue.GetElement(0) - inV2.mValue.GetElement(0), inLHS.mValue.GetElement(1) - inV2.mValue.GetElement(1), inLHS.mValue.GetElement(2) - inV2.mValue.GetElement(2));
		}
	}

	// Subtract two vectors (component wise)
	// JPH_INLINE DVec3 &operator -= (Vec3Arg inV2); // derived by C# from operator -

	// Subtract two vectors (component wise)
	// JPH_INLINE DVec3 &operator -= (DVec3Arg inV2); // derived by C# from operator -

	/// <summary>
	/// Divide (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 operator /(DVec3 inLHS, DVec3Arg inV2)
	{
		inV2.CheckW();
		if (Avx.IsSupported)
		{
			return Avx.Divide(inLHS.mValue, inV2.mValue);
		}
		else if (Sse.IsSupported)
		{
			return new DVec3(Vector256.Create(Sse2.Divide(inLHS.mValue.GetLower(), inV2.mValue.GetLower()), Sse2.Divide(inLHS.mValue.GetUpper(), inV2.mValue.GetUpper())));
		}
		else if (AdvSimd.IsSupported)
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Divide(inLHS.mValue.GetLower(), inV2.mValue.GetLower()), AdvSimd.Arm64.Divide(inLHS.mValue.GetUpper(), inV2.mValue.GetUpper())));
		}
		else
		{
			return new DVec3(inLHS.mValue.GetElement(0) / inV2.mValue.GetElement(0), inLHS.mValue.GetElement(1) / inV2.mValue.GetElement(1), inLHS.mValue.GetElement(2) / inV2.mValue.GetElement(2));
		}
	}

	/// <summary>
	/// Return the absolute value of each of the components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DVec3 Abs()
	{
		if (Avx512F.VL.IsSupported && Avx512DQ.VL.IsSupported)
		{
			return Avx512DQ.VL.Range(mValue, mValue, 0b1000);
		}
		else if (Avx.IsSupported)
		{
			return Avx.Max(Avx.Subtract(Vector256<double>.Zero, mValue), mValue);
		}
		else if (Sse.IsSupported)
		{
			Vector128<double> zero = Vector128<double>.Zero;
			return new DVec3(Vector256.Create(Sse2.Max(Sse2.Subtract(zero, mValue.GetLower()), mValue.GetLower()), Sse2.Max(Sse2.Subtract(zero, mValue.GetUpper()), mValue.GetUpper())));
		}
		else if (AdvSimd.IsSupported)
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Abs(mValue.GetLower()), AdvSimd.Arm64.Abs(mValue.GetUpper())));
		}
		else
		{
			return new DVec3(Math.Abs(mValue.GetElement(0)), Math.Abs(mValue.GetElement(1)), Math.Abs(mValue.GetElement(2)));
		}
	}

	/// <summary>
	/// Reciprocal vector (1 / value) for each of the components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DVec3 Reciprocal()
	{
		return sOne() / mValue;
	}

	/// <summary>
	/// Cross product
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DVec3 Cross(DVec3Arg inV2)
	{
		if (Avx2.IsSupported)
		{
			Vector256<double> t1 = Avx2.Permute4x64(inV2.mValue, (byte)((0 << 6) | (0 << 4) | (2 << 2) | 1)); // Assure Z and W are the same
			t1 = Avx.Multiply(t1, mValue);
			Vector256<double> t2 = Avx2.Permute4x64(mValue, (byte)((0 << 6) | (0 << 4) | (2 << 2) | 1)); // Assure Z and W are the same
			t2 = Avx.Multiply(t2, inV2.mValue);
			Vector256<double> t3 = Avx.Subtract(t1, t2);
			return Avx2.Permute4x64(t3, (byte)((0 << 6) | (0 << 4) | (2 << 2) | 1)); // Assure Z and W are the same
		}
		else
		{
			return new DVec3(mValue.GetElement(1) * inV2.mValue.GetElement(2) - mValue.GetElement(2) * inV2.mValue.GetElement(1),
							 mValue.GetElement(2) * inV2.mValue.GetElement(0) - mValue.GetElement(0) * inV2.mValue.GetElement(2),
							 mValue.GetElement(0) * inV2.mValue.GetElement(1) - mValue.GetElement(1) * inV2.mValue.GetElement(0));
		}
	}

	/// <summary>
	/// Dot product
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly double Dot(DVec3Arg inV2)
	{
		if (Avx.IsSupported)
		{
			Vector256<double> mul = Avx.Multiply(mValue, inV2.mValue);
			Vector128<double> xy = mul.GetLower();
			Vector128<double> yx = Sse2.Shuffle(xy, xy, 1);
			Vector128<double> sum = Sse2.Add(xy, yx);
			Vector128<double> zw = Avx.ExtractVector128(mul, 1);
			sum = Sse2.Add(sum, zw);
			return sum.ToScalar();
		}
		else if (Sse.IsSupported)
		{
			Vector128<double> xy = Sse2.Multiply(mValue.GetLower(), inV2.mValue.GetLower());
			Vector128<double> yx = Sse2.Shuffle(xy, xy, 1);
			Vector128<double> sum = Sse2.Add(xy, yx);
			Vector128<double> z = Sse2.MultiplyScalar(mValue.GetUpper(), inV2.mValue.GetUpper());
			sum = Sse2.Add(sum, z);
			return sum.ToScalar();
		}
		else if (AdvSimd.IsSupported)
		{
			Vector128<double> mul_low = AdvSimd.Arm64.Multiply(mValue.GetLower(), inV2.mValue.GetLower());
			Vector128<double> mul_high = AdvSimd.Arm64.Multiply(mValue.GetUpper(), inV2.mValue.GetUpper());
			return AdvSimd.Arm64.AddPairwiseScalar(mul_low).ToScalar() + mul_high.GetElement(0);
		}
		else
		{
			double dot = 0.0;
			for (int i = 0; i < 3; i++)
				dot += mValue.GetElement(i) * inV2.mValue.GetElement(i);
			return dot;
		}
	}

	/// <summary>
	/// Squared length of vector
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly double LengthSq()
	{
		return Dot(this);
	}

	/// <summary>
	/// Length of vector
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly double Length()
	{
		return JPH.Sqrt(Dot(this));
	}

	/// <summary>
	/// Normalize vector
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DVec3 Normalized()
	{
		return this / Length();
	}

	/// <summary>
	/// Component wise square root
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DVec3 Sqrt()
	{
		if (Avx.IsSupported)
		{
			return Avx.Sqrt(mValue);
		}
		else if (Sse.IsSupported)
		{
			return new DVec3(Vector256.Create(Sse2.Sqrt(mValue.GetLower()), Sse2.Sqrt(mValue.GetUpper())));
		}
		else if (AdvSimd.IsSupported)
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Sqrt(mValue.GetLower()), AdvSimd.Arm64.Sqrt(mValue.GetUpper())));
		}
		else
		{
			return new DVec3(JPH.Sqrt(mValue.GetElement(0)), JPH.Sqrt(mValue.GetElement(1)), JPH.Sqrt(mValue.GetElement(2)));
		}
	}

	/// <summary>
	/// Get vector that contains the sign of each element (returns 1 if positive, -1 if negative)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DVec3 GetSign()
	{
		if (Avx512F.VL.IsSupported && Avx512DQ.VL.IsSupported)
		{
			Vector256<double> one = Vector256.Create(1.0);
			return Avx.Or(Avx512F.VL.Fixup(mValue, mValue, Vector256.Create(unchecked((int)0xA9A90100)).AsInt64(), 0), one);
		}
		else if (Avx.IsSupported)
		{
			Vector256<double> minus_one = Vector256.Create(-1.0);
			Vector256<double> one = Vector256.Create(1.0);
			return Avx.Or(Avx.And(mValue, minus_one), one);
		}
		else if (Sse.IsSupported)
		{
			Vector128<double> minus_one = Vector128.Create(-1.0);
			Vector128<double> one = Vector128.Create(1.0);
			return new DVec3(Vector256.Create(Sse2.Or(Sse2.And(mValue.GetLower(), minus_one), one), Sse2.Or(Sse2.And(mValue.GetUpper(), minus_one), one)));
		}
		else if (AdvSimd.IsSupported)
		{
			Vector128<uint64> minus_one = AdvSimd.Arm64.DuplicateToVector128(-1.0f).AsUInt64();
			Vector128<uint64> one = AdvSimd.Arm64.DuplicateToVector128(1.0f).AsUInt64();
			return new DVec3(Vector256.Create(AdvSimd.Or(AdvSimd.And(mValue.GetLower().AsUInt64(), minus_one), one).AsDouble(),
											  AdvSimd.Or(AdvSimd.And(mValue.GetUpper().AsUInt64(), minus_one), one).AsDouble()));
		}
		else
		{
			return new DVec3(double.IsNegative(mValue.GetElement(0)) ? -1.0 : 1.0,
							 double.IsNegative(mValue.GetElement(1)) ? -1.0 : 1.0,
							 double.IsNegative(mValue.GetElement(2)) ? -1.0 : 1.0);
		}
	}

	/// <summary>
	/// To String
	/// </summary>
	public static TextWriter WriteToStream(TextWriter inStream, in DVec3 inV)
	{
		inStream.Write(inV.mValue.GetElement(0).ToString("R", CultureInfo.InvariantCulture));
		inStream.Write(", ");
		inStream.Write(inV.mValue.GetElement(1).ToString("R", CultureInfo.InvariantCulture));
		inStream.Write(", ");
		inStream.Write(inV.mValue.GetElement(2).ToString("R", CultureInfo.InvariantCulture));
		return inStream;
	}

	public override readonly string ToString()
	{
		StringWriter writer = new StringWriter(CultureInfo.InvariantCulture);
		WriteToStream(writer, this);
		return writer.ToString();
	}

	/// <summary>
	/// Internal helper function that checks that W is equal to Z, so e.g. dividing by it should not generate div by 0
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly void CheckW()
	{
	}

	/// <summary>
	/// Internal helper function that ensures that the Z component is replicated to the W component to prevent divisions by zero
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vector256<double> sFixW(Vector256<double> inValue)
	{
		return inValue;
	}

	/// <summary>
	/// Representations of true and false for boolean operations
	/// </summary>
	public static readonly double cTrue = BitConverter.UInt64BitsToDouble(~(uint64)0);
	public const double cFalse = 0.0;

	// union { Type mValue; double mF64[4]; }
	// mF64[i] is read as mValue.GetElement(i) and written as mValue = mValue.WithElement(i, v)
	public Vector256<double> mValue;

	// static_assert(std::is_trivially_default_constructible<DVec3>() && std::is_trivially_copyable<DVec3>(), "Is supposed to be a trivial type!");

	// Create a std::hash/JPH::Hash for DVec3
	public readonly uint64 GetHash() { return HashCombineArgs(GetX(), GetY(), GetZ()); }
}
