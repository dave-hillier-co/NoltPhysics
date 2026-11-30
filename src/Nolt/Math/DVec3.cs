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
public struct DVec3 : IHashable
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
	public DVec3(Vec3Arg rhs)
	{
#if JPH_USE_AVX
		{
			mValue = Avx.ConvertToVector256Double(rhs.mValue);
		}
#elif JPH_USE_SSE
		{
			mValue = mValue.WithLower(Sse2.ConvertToVector128Double(rhs.mValue));
			mValue = mValue.WithUpper(Sse2.ConvertToVector128Double(Sse.Shuffle(rhs.mValue, rhs.mValue, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))));
		}
#elif JPH_USE_NEON
		{
			mValue = mValue.WithLower(AdvSimd.Arm64.ConvertToDouble(rhs.mValue.GetLower()));
			mValue = mValue.WithUpper(AdvSimd.Arm64.ConvertToDoubleUpper(rhs.mValue));
		}
#else
		{
			mValue = mValue.WithElement(0, (double)rhs.GetX());
			mValue = mValue.WithElement(1, (double)rhs.GetY());
			mValue = mValue.WithElement(2, (double)rhs.GetZ());
		}
#endif
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public DVec3(Vec4Arg rhs) :
		this(new Vec3(rhs))
	{
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public DVec3(Vector256<double> rhs)
	{
		mValue = rhs;
		CheckW();
	}

	public static implicit operator DVec3(Vector256<double> v) => new(v);

	/// <summary>
	/// Create a vector from 3 components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public DVec3(double x, double y, double z)
	{
#if JPH_USE_AVX
		{
			mValue = Vector256.Create(x, y, z, z); // Assure Z and W are the same
		}
#elif JPH_USE_SSE
		{
			mValue = mValue.WithLower(Vector128.Create(x, y));
			mValue = mValue.WithUpper(Vector128.Create(z));
		}
#elif JPH_USE_NEON
		{
			mValue = mValue.WithLower(Vector128.Create(Vector64.Create(BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(x))), Vector64.Create(BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(y)))));
			mValue = mValue.WithUpper(AdvSimd.Arm64.DuplicateToVector128(z));
		}
#else
		{
			mValue = mValue.WithElement(0, x);
			mValue = mValue.WithElement(1, y);
			mValue = mValue.WithElement(2, z);
		}
#endif
	}

	/// <summary>
	/// Load 3 doubles from memory
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public DVec3(in Double3 v)
	{
#if JPH_USE_AVX
		{
			mValue = mValue.WithElement(0, v.x);
			mValue = mValue.WithElement(1, v.y);
			mValue = mValue.WithElement(2, v.z);
		}
#elif JPH_USE_SSE
		{
			mValue = mValue.WithElement(0, v.x);
			mValue = mValue.WithElement(1, v.y);
			mValue = mValue.WithUpper(Vector128.Create(v.z));
		}
#elif JPH_USE_NEON
		{
			mValue = mValue.WithElement(0, v.x);
			mValue = mValue.WithElement(1, v.y);
			mValue = mValue.WithUpper(AdvSimd.Arm64.DuplicateToVector128(v.z));
		}
#else
		{
			mValue = mValue.WithElement(0, v.x);
			mValue = mValue.WithElement(1, v.y);
			mValue = mValue.WithElement(2, v.z);
		}
#endif
	}

	/// <summary>
	/// Vector with all zeros
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sZero()
	{
#if JPH_USE_AVX
		{
			return Vector256<double>.Zero;
		}
#elif JPH_USE_SSE
		{
			Vector128<double> zero = Vector128<double>.Zero;
			return new DVec3(Vector256.Create(zero, zero));
		}
#elif JPH_USE_NEON
		{
			Vector128<double> zero = AdvSimd.Arm64.DuplicateToVector128(0.0);
			return new DVec3(Vector256.Create(zero, zero));
		}
#else
		{
			return new DVec3(0, 0, 0);
		}
#endif
	}

	/// <summary>
	/// Vector with all ones
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sOne() => sReplicate(1.0);

	/// <summary>
	/// Vectors with the principal axis
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sAxisX() => new DVec3(1, 0, 0);
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sAxisY() => new DVec3(0, 1, 0);
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sAxisZ() => new DVec3(0, 0, 1);

	/// <summary>
	/// Replicate inV across all components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sReplicate(double v)
	{
#if JPH_USE_AVX
		{
			return Vector256.Create(v);
		}
#elif JPH_USE_SSE
		{
			Vector128<double> value = Vector128.Create(v);
			return new DVec3(Vector256.Create(value, value));
		}
#elif JPH_USE_NEON
		{
			Vector128<double> value = AdvSimd.Arm64.DuplicateToVector128(v);
			return new DVec3(Vector256.Create(value, value));
		}
#else
		{
			return new DVec3(v, v, v);
		}
#endif
	}

	/// <summary>
	/// Vector with all NaN's
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sNaN() => sReplicate(BitConverter.UInt64BitsToDouble(0x7FF8000000000000UL));

	/// <summary>
	/// Load 3 doubles from memory (reads 64 bits extra which it doesn't use)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sLoadDouble3Unsafe(in Double3 inV)
	{
		Vector256<double> v;
#if JPH_USE_AVX
		{
			v = Vector256.Create(inV.x, inV.y, inV.z, 0.0);
		}
#elif JPH_USE_SSE
		{
			v = default;
			v = v.WithElement(0, inV.x);
			v = v.WithElement(1, inV.y);
			v = v.WithUpper(Vector128.Create(inV.z));
		}
#elif JPH_USE_NEON
		{
			v = Vector256.Create(inV.x, inV.y, inV.z, 0.0);
		}
#else
		{
			v = Vector256.Create(inV.x, inV.y, inV.z, 0.0);
		}
#endif
		return sFixW(v);
	}

	/// <summary>
	/// Store 3 doubles to memory
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly void StoreDouble3(ref Double3 v)
	{
#if JPH_USE_AVX
		{
			v.x = mValue.GetElement(0);
			v.y = mValue.GetElement(1);
			v.z = mValue.GetElement(2);
		}
#elif JPH_USE_SSE
		{
			v.x = mValue.GetElement(0);
			v.y = mValue.GetElement(1);
			v.z = mValue.GetElement(2);
		}
#elif JPH_USE_NEON
		{
			v.x = mValue.GetElement(0);
			v.y = mValue.GetElement(1);
			v.z = mValue.GetElement(2);
		}
#else
		{
			v.x = mValue.GetElement(0);
			v.y = mValue.GetElement(1);
			v.z = mValue.GetElement(2);
		}
#endif
	}

	/// <summary>
	/// Convert to float vector 3 rounding to nearest
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static explicit operator Vec3(DVec3 lhs)
	{
#if JPH_USE_AVX
		{
			return Avx.ConvertToVector128Single(lhs.mValue);
		}
#elif JPH_USE_SSE
		{
			Vector128<float> low = Sse2.ConvertToVector128Single(lhs.mValue.GetLower());
			Vector128<float> high = Sse2.ConvertToVector128Single(lhs.mValue.GetUpper());
			return Sse.Shuffle(low, high, (byte)((1 << 6) | (0 << 4) | (1 << 2) | 0));
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.Arm64.ConvertToSingleUpper(AdvSimd.Arm64.ConvertToSingleLower(lhs.mValue.GetLower()), lhs.mValue.GetUpper());
		}
#else
		{
			return new Vec3((float)lhs.GetX(), (float)lhs.GetY(), (float)lhs.GetZ());
		}
#endif
	}

	/// <summary>
	/// Prepare to convert to float vector 3 rounding towards zero (returns DVec3 that can be converted to a Vec3 to get the rounding)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DVec3 PrepareRoundToZero()
	{
		// Float has 23 bit mantissa, double 52 bit mantissa => we lose 29 bits when converting from double to float
		const uint64 cDoubleToFloatMantissaLoss = (1U << 29) - 1;

#if JPH_USE_AVX
		{
			return Avx.And(mValue, Vector256.Create(unchecked((int64)~cDoubleToFloatMantissaLoss)).AsDouble());
		}
#elif JPH_USE_SSE
		{
			Vector128<double> mask = Vector128.Create(unchecked((int64)~cDoubleToFloatMantissaLoss)).AsDouble();
			return new DVec3(Vector256.Create(Sse2.And(mValue.GetLower(), mask), Sse2.And(mValue.GetUpper(), mask)));
		}
#elif JPH_USE_NEON
		{
			Vector128<uint64> mask = AdvSimd.Arm64.DuplicateToVector128(~cDoubleToFloatMantissaLoss);
			return new DVec3(Vector256.Create(AdvSimd.And(mValue.GetLower().AsUInt64(), mask).AsDouble(),
											  AdvSimd.And(mValue.GetUpper().AsUInt64(), mask).AsDouble()));
		}
#else
		{
			double x = BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(mValue.GetElement(0)) & ~cDoubleToFloatMantissaLoss);
			double y = BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(mValue.GetElement(1)) & ~cDoubleToFloatMantissaLoss);
			double z = BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(mValue.GetElement(2)) & ~cDoubleToFloatMantissaLoss);

			return new DVec3(x, y, z);
		}
#endif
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
#if JPH_USE_AVX512
		{
			uint64 ux = BitConverter.DoubleToUInt64Bits(mValue.GetElement(0));
			uint64 uy = BitConverter.DoubleToUInt64Bits(mValue.GetElement(1));
			uint64 uz = BitConverter.DoubleToUInt64Bits(mValue.GetElement(2));

			double x = BitConverter.UInt64BitsToDouble((ux & cDoubleToFloatMantissaLoss) == 0 ? ux : (ux | cDoubleToFloatMantissaLoss));
			double y = BitConverter.UInt64BitsToDouble((uy & cDoubleToFloatMantissaLoss) == 0 ? uy : (uy | cDoubleToFloatMantissaLoss));
			double z = BitConverter.UInt64BitsToDouble((uz & cDoubleToFloatMantissaLoss) == 0 ? uz : (uz | cDoubleToFloatMantissaLoss));

			return new DVec3(x, y, z);
		}
#elif JPH_USE_AVX
		{
			Vector256<int64> mantissa_loss = Vector256.Create((int64)cDoubleToFloatMantissaLoss);
			Vector256<double> value_and_mantissa_loss = Avx.And(mValue, mantissa_loss.AsDouble());
			Vector256<double> one = Vector256.Create(1.0);
			Vector256<double> loss_or_one = Avx.Or(value_and_mantissa_loss, one); // Add one to avoid comparing denormals, integer compare unavailable on AVX
			Vector256<double> is_zero = Avx.Compare(loss_or_one, one, FloatComparisonMode.OrderedEqualNonSignaling);
			Vector256<double> value_or_mantissa_loss = Avx.Or(mValue, mantissa_loss.AsDouble());
			return Avx.BlendVariable(value_or_mantissa_loss, mValue, is_zero);
		}
#elif JPH_USE_SSE4_1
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
#elif JPH_USE_NEON
		{
			Vector128<uint64> mantissa_loss = AdvSimd.Arm64.DuplicateToVector128(cDoubleToFloatMantissaLoss);
			Vector128<uint64> value_low = mValue.GetLower().AsUInt64();
			Vector128<uint64> value_high = mValue.GetUpper().AsUInt64();
			Vector128<uint64> has_loss_low = AdvSimd.Arm64.CompareTest(value_low, mantissa_loss);
			Vector128<uint64> has_loss_high = AdvSimd.Arm64.CompareTest(value_high, mantissa_loss);
			value_low = AdvSimd.Or(value_low, AdvSimd.And(has_loss_low, mantissa_loss));
			value_high = AdvSimd.Or(value_high, AdvSimd.And(has_loss_high, mantissa_loss));
			return new DVec3(Vector256.Create(value_low.AsDouble(), value_high.AsDouble()));
		}
#else
		{
			uint64 ux = BitConverter.DoubleToUInt64Bits(mValue.GetElement(0));
			uint64 uy = BitConverter.DoubleToUInt64Bits(mValue.GetElement(1));
			uint64 uz = BitConverter.DoubleToUInt64Bits(mValue.GetElement(2));

			double x = BitConverter.UInt64BitsToDouble((ux & cDoubleToFloatMantissaLoss) == 0 ? ux : (ux | cDoubleToFloatMantissaLoss));
			double y = BitConverter.UInt64BitsToDouble((uy & cDoubleToFloatMantissaLoss) == 0 ? uy : (uy | cDoubleToFloatMantissaLoss));
			double z = BitConverter.UInt64BitsToDouble((uz & cDoubleToFloatMantissaLoss) == 0 ? uz : (uz | cDoubleToFloatMantissaLoss));

			return new DVec3(x, y, z);
		}
#endif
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
	public static DVec3 sMin(DVec3Arg v1, DVec3Arg v2)
	{
#if JPH_USE_AVX
		{
			return Avx.Min(v1.mValue, v2.mValue);
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.Min(v1.mValue.GetLower(), v2.mValue.GetLower()), Sse2.Min(v1.mValue.GetUpper(), v2.mValue.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Min(v1.mValue.GetLower(), v2.mValue.GetLower()), AdvSimd.Arm64.Min(v1.mValue.GetUpper(), v2.mValue.GetUpper())));
		}
#else
		{
			return new DVec3(v2.mValue.GetElement(0) < v1.mValue.GetElement(0) ? v2.mValue.GetElement(0) : v1.mValue.GetElement(0),
							 v2.mValue.GetElement(1) < v1.mValue.GetElement(1) ? v2.mValue.GetElement(1) : v1.mValue.GetElement(1),
							 v2.mValue.GetElement(2) < v1.mValue.GetElement(2) ? v2.mValue.GetElement(2) : v1.mValue.GetElement(2));
		}
#endif
	}

	/// <summary>
	/// Return the maximum of each of the components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sMax(DVec3Arg v1, DVec3Arg v2)
	{
#if JPH_USE_AVX
		{
			return Avx.Max(v1.mValue, v2.mValue);
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.Max(v1.mValue.GetLower(), v2.mValue.GetLower()), Sse2.Max(v1.mValue.GetUpper(), v2.mValue.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Max(v1.mValue.GetLower(), v2.mValue.GetLower()), AdvSimd.Arm64.Max(v1.mValue.GetUpper(), v2.mValue.GetUpper())));
		}
#else
		{
			return new DVec3(v1.mValue.GetElement(0) < v2.mValue.GetElement(0) ? v2.mValue.GetElement(0) : v1.mValue.GetElement(0),
							 v1.mValue.GetElement(1) < v2.mValue.GetElement(1) ? v2.mValue.GetElement(1) : v1.mValue.GetElement(1),
							 v1.mValue.GetElement(2) < v2.mValue.GetElement(2) ? v2.mValue.GetElement(2) : v1.mValue.GetElement(2));
		}
#endif
	}

	/// <summary>
	/// Clamp a vector between min and max (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sClamp(DVec3Arg v, DVec3Arg min, DVec3Arg max) => sMax(sMin(v, max), min);

	/// <summary>
	/// Equals (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sEquals(DVec3Arg v1, DVec3Arg v2)
	{
#if JPH_USE_AVX
		{
			return Avx.Compare(v1.mValue, v2.mValue, FloatComparisonMode.OrderedEqualNonSignaling);
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.CompareEqual(v1.mValue.GetLower(), v2.mValue.GetLower()), Sse2.CompareEqual(v1.mValue.GetUpper(), v2.mValue.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.CompareEqual(v1.mValue.GetLower(), v2.mValue.GetLower()).AsUInt64().AsDouble(), AdvSimd.Arm64.CompareEqual(v1.mValue.GetUpper(), v2.mValue.GetUpper()).AsUInt64().AsDouble()));
		}
#else
		{
			return new DVec3(v1.mValue.GetElement(0) == v2.mValue.GetElement(0) ? cTrue : cFalse,
							 v1.mValue.GetElement(1) == v2.mValue.GetElement(1) ? cTrue : cFalse,
							 v1.mValue.GetElement(2) == v2.mValue.GetElement(2) ? cTrue : cFalse);
		}
#endif
	}

	/// <summary>
	/// Less than (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sLess(DVec3Arg v1, DVec3Arg v2)
	{
#if JPH_USE_AVX
		{
			return Avx.Compare(v1.mValue, v2.mValue, FloatComparisonMode.OrderedLessThanNonSignaling);
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.CompareLessThan(v1.mValue.GetLower(), v2.mValue.GetLower()), Sse2.CompareLessThan(v1.mValue.GetUpper(), v2.mValue.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.CompareLessThan(v1.mValue.GetLower(), v2.mValue.GetLower()).AsUInt64().AsDouble(), AdvSimd.Arm64.CompareLessThan(v1.mValue.GetUpper(), v2.mValue.GetUpper()).AsUInt64().AsDouble()));
		}
#else
		{
			return new DVec3(v1.mValue.GetElement(0) < v2.mValue.GetElement(0) ? cTrue : cFalse,
							 v1.mValue.GetElement(1) < v2.mValue.GetElement(1) ? cTrue : cFalse,
							 v1.mValue.GetElement(2) < v2.mValue.GetElement(2) ? cTrue : cFalse);
		}
#endif
	}

	/// <summary>
	/// Less than or equal (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sLessOrEqual(DVec3Arg v1, DVec3Arg v2)
	{
#if JPH_USE_AVX
		{
			return Avx.Compare(v1.mValue, v2.mValue, FloatComparisonMode.OrderedLessThanOrEqualNonSignaling);
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.CompareLessThanOrEqual(v1.mValue.GetLower(), v2.mValue.GetLower()), Sse2.CompareLessThanOrEqual(v1.mValue.GetUpper(), v2.mValue.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.CompareLessThanOrEqual(v1.mValue.GetLower(), v2.mValue.GetLower()).AsUInt64().AsDouble(), AdvSimd.Arm64.CompareLessThanOrEqual(v1.mValue.GetUpper(), v2.mValue.GetUpper()).AsUInt64().AsDouble()));
		}
#else
		{
			return new DVec3(v1.mValue.GetElement(0) <= v2.mValue.GetElement(0) ? cTrue : cFalse,
							 v1.mValue.GetElement(1) <= v2.mValue.GetElement(1) ? cTrue : cFalse,
							 v1.mValue.GetElement(2) <= v2.mValue.GetElement(2) ? cTrue : cFalse);
		}
#endif
	}

	/// <summary>
	/// Greater than (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sGreater(DVec3Arg v1, DVec3Arg v2)
	{
#if JPH_USE_AVX
		{
			return Avx.Compare(v1.mValue, v2.mValue, FloatComparisonMode.OrderedGreaterThanNonSignaling);
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.CompareGreaterThan(v1.mValue.GetLower(), v2.mValue.GetLower()), Sse2.CompareGreaterThan(v1.mValue.GetUpper(), v2.mValue.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.CompareGreaterThan(v1.mValue.GetLower(), v2.mValue.GetLower()).AsUInt64().AsDouble(), AdvSimd.Arm64.CompareGreaterThan(v1.mValue.GetUpper(), v2.mValue.GetUpper()).AsUInt64().AsDouble()));
		}
#else
		{
			return new DVec3(v1.mValue.GetElement(0) > v2.mValue.GetElement(0) ? cTrue : cFalse,
							 v1.mValue.GetElement(1) > v2.mValue.GetElement(1) ? cTrue : cFalse,
							 v1.mValue.GetElement(2) > v2.mValue.GetElement(2) ? cTrue : cFalse);
		}
#endif
	}

	/// <summary>
	/// Greater than or equal (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sGreaterOrEqual(DVec3Arg v1, DVec3Arg v2)
	{
#if JPH_USE_AVX
		{
			return Avx.Compare(v1.mValue, v2.mValue, FloatComparisonMode.OrderedGreaterThanOrEqualNonSignaling);
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.CompareGreaterThanOrEqual(v1.mValue.GetLower(), v2.mValue.GetLower()), Sse2.CompareGreaterThanOrEqual(v1.mValue.GetUpper(), v2.mValue.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.CompareGreaterThanOrEqual(v1.mValue.GetLower(), v2.mValue.GetLower()).AsUInt64().AsDouble(), AdvSimd.Arm64.CompareGreaterThanOrEqual(v1.mValue.GetUpper(), v2.mValue.GetUpper()).AsUInt64().AsDouble()));
		}
#else
		{
			return new DVec3(v1.mValue.GetElement(0) >= v2.mValue.GetElement(0) ? cTrue : cFalse,
							 v1.mValue.GetElement(1) >= v2.mValue.GetElement(1) ? cTrue : cFalse,
							 v1.mValue.GetElement(2) >= v2.mValue.GetElement(2) ? cTrue : cFalse);
		}
#endif
	}

	/// <summary>
	/// Calculates inMul1 * inMul2 + inAdd
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sFusedMultiplyAdd(DVec3Arg mul1, DVec3Arg mul2, DVec3Arg add)
	{
#if JPH_USE_FMADD
#if JPH_USE_AVX
		{
			return Fma.MultiplyAdd(mul1.mValue, mul2.mValue, add.mValue);
		}
#elif JPH_USE_NEON
		{
			// Port: vfmaq_f64(add, mul1, mul2) is AdvSimd.Arm64.FusedMultiplyAdd(add, mul1, mul2)
			return new DVec3(Vector256.Create(AdvSimd.Arm64.FusedMultiplyAdd(add.mValue.GetLower(), mul1.mValue.GetLower(), mul2.mValue.GetLower()), AdvSimd.Arm64.FusedMultiplyAdd(add.mValue.GetUpper(), mul1.mValue.GetUpper(), mul2.mValue.GetUpper())));
		}
#else
		{
			// Port: fuses per component without the vector instruction, as Vec3.sFusedMultiplyAdd
			return new DVec3(Math.FusedMultiplyAdd(mul1.mValue.GetElement(0), mul2.mValue.GetElement(0), add.mValue.GetElement(0)), Math.FusedMultiplyAdd(mul1.mValue.GetElement(1), mul2.mValue.GetElement(1), add.mValue.GetElement(1)), Math.FusedMultiplyAdd(mul1.mValue.GetElement(2), mul2.mValue.GetElement(2), add.mValue.GetElement(2)));
		}
#endif
#else
		{
			return mul1 * mul2 + add;
		}
#endif
	}

	/// <summary>
	/// Component wise select, returns inNotSet when highest bit of inControl = 0 and inSet when highest bit of inControl = 1
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sSelect(DVec3Arg notSet, DVec3Arg set, DVec3Arg control)
	{
#if JPH_USE_AVX
		{
			return Avx.BlendVariable(notSet.mValue, set.mValue, control.mValue);
		}
#elif JPH_USE_SSE4_1
		{
			Vector256<double> v = Vector256.Create(Sse41.BlendVariable(notSet.mValue.GetLower(), set.mValue.GetLower(), control.mValue.GetLower()), Sse41.BlendVariable(notSet.mValue.GetUpper(), set.mValue.GetUpper(), control.mValue.GetUpper()));
			return sFixW(v);
		}
#elif JPH_USE_NEON
		{
			Vector256<double> v = Vector256.Create(AdvSimd.BitwiseSelect(AdvSimd.ShiftRightArithmetic(control.mValue.GetLower().AsInt64(), 63).AsUInt64().AsDouble(), set.mValue.GetLower(), notSet.mValue.GetLower()),
												   AdvSimd.BitwiseSelect(AdvSimd.ShiftRightArithmetic(control.mValue.GetUpper().AsInt64(), 63).AsUInt64().AsDouble(), set.mValue.GetUpper(), notSet.mValue.GetUpper()));
			return sFixW(v);
		}
#else
		{
			DVec3 result = new DVec3();
			for (int i = 0; i < 3; i++)
				result.mValue = result.mValue.WithElement(i, (BitConverter.DoubleToUInt64Bits(control.mValue.GetElement(i)) & ((uint64)1 << 63)) != 0 ? set.mValue.GetElement(i) : notSet.mValue.GetElement(i));
			return result;
		}
#endif
	}

	/// <summary>
	/// Logical or (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sOr(DVec3Arg v1, DVec3Arg v2)
	{
#if JPH_USE_AVX
		{
			return Avx.Or(v1.mValue, v2.mValue);
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.Or(v1.mValue.GetLower(), v2.mValue.GetLower()), Sse2.Or(v1.mValue.GetUpper(), v2.mValue.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Or(v1.mValue.GetLower().AsUInt64(), v2.mValue.GetLower().AsUInt64()).AsDouble(),
											  AdvSimd.Or(v1.mValue.GetUpper().AsUInt64(), v2.mValue.GetUpper().AsUInt64()).AsDouble()));
		}
#else
		{
			return new DVec3(BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(v1.mValue.GetElement(0)) | BitConverter.DoubleToUInt64Bits(v2.mValue.GetElement(0))),
							 BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(v1.mValue.GetElement(1)) | BitConverter.DoubleToUInt64Bits(v2.mValue.GetElement(1))),
							 BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(v1.mValue.GetElement(2)) | BitConverter.DoubleToUInt64Bits(v2.mValue.GetElement(2))));
		}
#endif
	}

	/// <summary>
	/// Logical xor (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sXor(DVec3Arg v1, DVec3Arg v2)
	{
#if JPH_USE_AVX
		{
			return Avx.Xor(v1.mValue, v2.mValue);
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.Xor(v1.mValue.GetLower(), v2.mValue.GetLower()), Sse2.Xor(v1.mValue.GetUpper(), v2.mValue.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Xor(v1.mValue.GetLower().AsUInt64(), v2.mValue.GetLower().AsUInt64()).AsDouble(),
											  AdvSimd.Xor(v1.mValue.GetUpper().AsUInt64(), v2.mValue.GetUpper().AsUInt64()).AsDouble()));
		}
#else
		{
			return new DVec3(BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(v1.mValue.GetElement(0)) ^ BitConverter.DoubleToUInt64Bits(v2.mValue.GetElement(0))),
							 BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(v1.mValue.GetElement(1)) ^ BitConverter.DoubleToUInt64Bits(v2.mValue.GetElement(1))),
							 BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(v1.mValue.GetElement(2)) ^ BitConverter.DoubleToUInt64Bits(v2.mValue.GetElement(2))));
		}
#endif
	}

	/// <summary>
	/// Logical and (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sAnd(DVec3Arg v1, DVec3Arg v2)
	{
#if JPH_USE_AVX
		{
			return Avx.And(v1.mValue, v2.mValue);
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.And(v1.mValue.GetLower(), v2.mValue.GetLower()), Sse2.And(v1.mValue.GetUpper(), v2.mValue.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.And(v1.mValue.GetLower().AsUInt64(), v2.mValue.GetLower().AsUInt64()).AsDouble(),
											  AdvSimd.And(v1.mValue.GetUpper().AsUInt64(), v2.mValue.GetUpper().AsUInt64()).AsDouble()));
		}
#else
		{
			return new DVec3(BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(v1.mValue.GetElement(0)) & BitConverter.DoubleToUInt64Bits(v2.mValue.GetElement(0))),
							 BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(v1.mValue.GetElement(1)) & BitConverter.DoubleToUInt64Bits(v2.mValue.GetElement(1))),
							 BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(v1.mValue.GetElement(2)) & BitConverter.DoubleToUInt64Bits(v2.mValue.GetElement(2))));
		}
#endif
	}

	/// <summary>
	/// Store if X is true in bit 0, Y in bit 1, Z in bit 2 and W in bit 3 (true is when highest bit of component is set)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly int GetTrues()
	{
#if JPH_USE_AVX
		{
			return Avx.MoveMask(mValue) & 0x7;
		}
#elif JPH_USE_SSE
		{
			return (Sse2.MoveMask(mValue.GetLower()) + (Sse2.MoveMask(mValue.GetUpper()) << 2)) & 0x7;
		}
#else
		{
			return (int)((BitConverter.DoubleToUInt64Bits(mValue.GetElement(0)) >> 63) | ((BitConverter.DoubleToUInt64Bits(mValue.GetElement(1)) >> 63) << 1) | ((BitConverter.DoubleToUInt64Bits(mValue.GetElement(2)) >> 63) << 2));
		}
#endif
	}

	/// <summary>
	/// Test if any of the components are true (true is when highest bit of component is set)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool TestAnyTrue() => GetTrues() != 0;

	/// <summary>
	/// Test if all components are true (true is when highest bit of component is set)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool TestAllTrue() => GetTrues() == 0x7;

	/// <summary>
	/// Get individual components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly double GetX()
	{
#if JPH_USE_AVX
		{
			return mValue.GetLower().ToScalar();
		}
#elif JPH_USE_SSE
		{
			return mValue.GetLower().ToScalar();
		}
#elif JPH_USE_NEON
		{
			return mValue.GetLower().GetElement(0);
		}
#else
		{
			return mValue.GetElement(0);
		}
#endif
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly double GetY()
	{
#if JPH_USE_AVX
		{
			return mValue.GetElement(1);
		}
#elif JPH_USE_SSE
		{
			return mValue.GetElement(1);
		}
#elif JPH_USE_NEON
		{
			return mValue.GetLower().GetElement(1);
		}
#else
		{
			return mValue.GetElement(1);
		}
#endif
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly double GetZ()
	{
#if JPH_USE_AVX
		{
			return mValue.GetElement(2);
		}
#elif JPH_USE_SSE
		{
			return mValue.GetUpper().ToScalar();
		}
#elif JPH_USE_NEON
		{
			return mValue.GetUpper().GetElement(0);
		}
#else
		{
			return mValue.GetElement(2);
		}
#endif
	}

	/// <summary>
	/// Set individual components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetX(double x) => mValue = mValue.WithElement(0, x);
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetY(double y) => mValue = mValue.WithElement(1, y);
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetZ(double z) { mValue = mValue.WithElement(3, z); mValue = mValue.WithElement(2, z); } // Assure Z and W are the same

	/// <summary>
	/// Set all components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void Set(double x, double y, double z) => this = new DVec3(x, y, z);

	/// <summary>
	/// Get double component by index
	/// </summary>
	public readonly double this[uint coordinate]
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		get { JPH.Assert(coordinate < 3); return mValue.GetElement((int)coordinate); }
	}

	/// <summary>
	/// Set double component by index
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetComponent(uint coordinate, double value) { JPH.Assert(coordinate < 3); mValue = mValue.WithElement((int)coordinate, value); mValue = sFixW(mValue); } // Assure Z and W are the same

	/// <summary>
	/// Comparison
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool operator ==(DVec3 lhs, DVec3Arg v2) => sEquals(lhs, v2).TestAllTrue();

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool operator !=(DVec3 lhs, DVec3Arg v2) => !(lhs == v2);

	public override readonly bool Equals(object? obj) => obj is DVec3 inOther && this == inOther;

	public override readonly int GetHashCode() => (int)GetHash();

	/// <summary>
	/// Test if two vectors are close
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool IsClose(DVec3Arg v2, double maxDistSq = 1.0e-24) => (v2 - this).LengthSq() <= maxDistSq;

	/// <summary>
	/// Test if vector is near zero
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool IsNearZero(double maxDistSq = 1.0e-24) => LengthSq() <= maxDistSq;

	/// <summary>
	/// Test if length^2 of this vector is within the range [1 - inTolerance, 1 + inTolerance]
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool IsNormalized(double tolerance = 1.0e-12) => Math.Abs(LengthSq() - 1.0) <= tolerance;

	/// <summary>
	/// Test if vector contains NaN elements
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool IsNaN()
	{
#if JPH_USE_AVX512
		{
			return double.IsNaN(mValue.GetElement(0)) || double.IsNaN(mValue.GetElement(1)) || double.IsNaN(mValue.GetElement(2));
		}
#elif JPH_USE_AVX
		{
			return (Avx.MoveMask(Avx.Compare(mValue, mValue, FloatComparisonMode.UnorderedNonSignaling)) & 0x7) != 0;
		}
#elif JPH_USE_SSE
		{
			return ((Sse2.MoveMask(Sse2.CompareUnordered(mValue.GetLower(), mValue.GetLower())) + (Sse2.MoveMask(Sse2.CompareUnordered(mValue.GetUpper(), mValue.GetUpper())) << 2)) & 0x7) != 0;
		}
#else
		{
			return double.IsNaN(mValue.GetElement(0)) || double.IsNaN(mValue.GetElement(1)) || double.IsNaN(mValue.GetElement(2));
		}
#endif
	}

	/// <summary>
	/// Multiply two double vectors (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 operator *(DVec3 lhs, DVec3Arg v2)
	{
#if JPH_USE_AVX
		{
			return Avx.Multiply(lhs.mValue, v2.mValue);
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.Multiply(lhs.mValue.GetLower(), v2.mValue.GetLower()), Sse2.Multiply(lhs.mValue.GetUpper(), v2.mValue.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Multiply(lhs.mValue.GetLower(), v2.mValue.GetLower()), AdvSimd.Arm64.Multiply(lhs.mValue.GetUpper(), v2.mValue.GetUpper())));
		}
#else
		{
			return new DVec3(lhs.mValue.GetElement(0) * v2.mValue.GetElement(0), lhs.mValue.GetElement(1) * v2.mValue.GetElement(1), lhs.mValue.GetElement(2) * v2.mValue.GetElement(2));
		}
#endif
	}

	/// <summary>
	/// Multiply vector with double
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 operator *(DVec3 lhs, double v2)
	{
#if JPH_USE_AVX
		{
			return Avx.Multiply(lhs.mValue, Vector256.Create(v2));
		}
#elif JPH_USE_SSE
		{
			Vector128<double> v = Vector128.Create(v2);
			return new DVec3(Vector256.Create(Sse2.Multiply(lhs.mValue.GetLower(), v), Sse2.Multiply(lhs.mValue.GetUpper(), v)));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.MultiplyByScalar(lhs.mValue.GetLower(), Vector64.Create(v2)), AdvSimd.Arm64.MultiplyByScalar(lhs.mValue.GetUpper(), Vector64.Create(v2))));
		}
#else
		{
			return new DVec3(lhs.mValue.GetElement(0) * v2, lhs.mValue.GetElement(1) * v2, lhs.mValue.GetElement(2) * v2);
		}
#endif
	}

	/// <summary>
	/// Multiply vector with double
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 operator *(double v1, DVec3Arg v2)
	{
#if JPH_USE_AVX
		{
			return Avx.Multiply(Vector256.Create(v1), v2.mValue);
		}
#elif JPH_USE_SSE
		{
			Vector128<double> v = Vector128.Create(v1);
			return new DVec3(Vector256.Create(Sse2.Multiply(v, v2.mValue.GetLower()), Sse2.Multiply(v, v2.mValue.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.MultiplyByScalar(v2.mValue.GetLower(), Vector64.Create(v1)), AdvSimd.Arm64.MultiplyByScalar(v2.mValue.GetUpper(), Vector64.Create(v1))));
		}
#else
		{
			return new DVec3(v1 * v2.mValue.GetElement(0), v1 * v2.mValue.GetElement(1), v1 * v2.mValue.GetElement(2));
		}
#endif
	}

	/// <summary>
	/// Divide vector by double
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 operator /(DVec3 lhs, double v2)
	{
#if JPH_USE_AVX
		{
			return Avx.Divide(lhs.mValue, Vector256.Create(v2));
		}
#elif JPH_USE_SSE
		{
			Vector128<double> v = Vector128.Create(v2);
			return new DVec3(Vector256.Create(Sse2.Divide(lhs.mValue.GetLower(), v), Sse2.Divide(lhs.mValue.GetUpper(), v)));
		}
#elif JPH_USE_NEON
		{
			Vector128<double> v = AdvSimd.Arm64.DuplicateToVector128(v2);
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Divide(lhs.mValue.GetLower(), v), AdvSimd.Arm64.Divide(lhs.mValue.GetUpper(), v)));
		}
#else
		{
			return new DVec3(lhs.mValue.GetElement(0) / v2, lhs.mValue.GetElement(1) / v2, lhs.mValue.GetElement(2) / v2);
		}
#endif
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
	public static DVec3 operator +(DVec3 lhs, Vec3Arg v2)
	{
#if JPH_USE_AVX
		{
			return Avx.Add(lhs.mValue, Avx.ConvertToVector256Double(v2.mValue));
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.Add(lhs.mValue.GetLower(), Sse2.ConvertToVector128Double(v2.mValue)), Sse2.Add(lhs.mValue.GetUpper(), Sse2.ConvertToVector128Double(Sse.Shuffle(v2.mValue, v2.mValue, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))))));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Add(lhs.mValue.GetLower(), AdvSimd.Arm64.ConvertToDouble(v2.mValue.GetLower())), AdvSimd.Arm64.Add(lhs.mValue.GetUpper(), AdvSimd.Arm64.ConvertToDoubleUpper(v2.mValue))));
		}
#else
		{
			return new DVec3(lhs.mValue.GetElement(0) + v2.mValue.GetElement(0), lhs.mValue.GetElement(1) + v2.mValue.GetElement(1), lhs.mValue.GetElement(2) + v2.mValue.GetElement(2));
		}
#endif
	}

	/// <summary>
	/// Add two double vectors (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 operator +(DVec3 lhs, DVec3Arg v2)
	{
#if JPH_USE_AVX
		{
			return Avx.Add(lhs.mValue, v2.mValue);
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.Add(lhs.mValue.GetLower(), v2.mValue.GetLower()), Sse2.Add(lhs.mValue.GetUpper(), v2.mValue.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Add(lhs.mValue.GetLower(), v2.mValue.GetLower()), AdvSimd.Arm64.Add(lhs.mValue.GetUpper(), v2.mValue.GetUpper())));
		}
#else
		{
			return new DVec3(lhs.mValue.GetElement(0) + v2.mValue.GetElement(0), lhs.mValue.GetElement(1) + v2.mValue.GetElement(1), lhs.mValue.GetElement(2) + v2.mValue.GetElement(2));
		}
#endif
	}

	// Add two vectors (component wise)
	// JPH_INLINE DVec3 &operator += (Vec3Arg inV2); // derived by C# from operator +

	// Add two double vectors (component wise)
	// JPH_INLINE DVec3 &operator += (DVec3Arg inV2); // derived by C# from operator +

	/// <summary>
	/// Negate
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 operator -(DVec3 lhs)
	{
#if JPH_USE_AVX
		{
			return Avx.Subtract(Vector256<double>.Zero, lhs.mValue);
		}
#elif JPH_USE_SSE
		{
			Vector128<double> zero = Vector128<double>.Zero;
			return new DVec3(Vector256.Create(Sse2.Subtract(zero, lhs.mValue.GetLower()), Sse2.Subtract(zero, lhs.mValue.GetUpper())));
		}
#elif JPH_USE_NEON
		{
#if JPH_CROSS_PLATFORM_DETERMINISTIC
			{
				Vector128<double> zero = AdvSimd.Arm64.DuplicateToVector128(0.0);
				return new DVec3(Vector256.Create(AdvSimd.Arm64.Subtract(zero, lhs.mValue.GetLower()), AdvSimd.Arm64.Subtract(zero, lhs.mValue.GetUpper())));
			}
#else
			{
				return new DVec3(Vector256.Create(AdvSimd.Arm64.Negate(lhs.mValue.GetLower()), AdvSimd.Arm64.Negate(lhs.mValue.GetUpper())));
			}
#endif
		}
#else
		{
#if JPH_CROSS_PLATFORM_DETERMINISTIC
			{
				return new DVec3(0.0 - lhs.mValue.GetElement(0), 0.0 - lhs.mValue.GetElement(1), 0.0 - lhs.mValue.GetElement(2));
			}
#else
			{
				return new DVec3(-lhs.mValue.GetElement(0), -lhs.mValue.GetElement(1), -lhs.mValue.GetElement(2));
			}
#endif
		}
#endif
	}

	/// <summary>
	/// Subtract two vectors (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 operator -(DVec3 lhs, Vec3Arg v2)
	{
#if JPH_USE_AVX
		{
			return Avx.Subtract(lhs.mValue, Avx.ConvertToVector256Double(v2.mValue));
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.Subtract(lhs.mValue.GetLower(), Sse2.ConvertToVector128Double(v2.mValue)), Sse2.Subtract(lhs.mValue.GetUpper(), Sse2.ConvertToVector128Double(Sse.Shuffle(v2.mValue, v2.mValue, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))))));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Subtract(lhs.mValue.GetLower(), AdvSimd.Arm64.ConvertToDouble(v2.mValue.GetLower())), AdvSimd.Arm64.Subtract(lhs.mValue.GetUpper(), AdvSimd.Arm64.ConvertToDoubleUpper(v2.mValue))));
		}
#else
		{
			return new DVec3(lhs.mValue.GetElement(0) - v2.mValue.GetElement(0), lhs.mValue.GetElement(1) - v2.mValue.GetElement(1), lhs.mValue.GetElement(2) - v2.mValue.GetElement(2));
		}
#endif
	}

	/// <summary>
	/// Subtract two double vectors (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 operator -(DVec3 lhs, DVec3Arg v2)
	{
#if JPH_USE_AVX
		{
			return Avx.Subtract(lhs.mValue, v2.mValue);
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.Subtract(lhs.mValue.GetLower(), v2.mValue.GetLower()), Sse2.Subtract(lhs.mValue.GetUpper(), v2.mValue.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Subtract(lhs.mValue.GetLower(), v2.mValue.GetLower()), AdvSimd.Arm64.Subtract(lhs.mValue.GetUpper(), v2.mValue.GetUpper())));
		}
#else
		{
			return new DVec3(lhs.mValue.GetElement(0) - v2.mValue.GetElement(0), lhs.mValue.GetElement(1) - v2.mValue.GetElement(1), lhs.mValue.GetElement(2) - v2.mValue.GetElement(2));
		}
#endif
	}

	// Subtract two vectors (component wise)
	// JPH_INLINE DVec3 &operator -= (Vec3Arg inV2); // derived by C# from operator -

	// Subtract two vectors (component wise)
	// JPH_INLINE DVec3 &operator -= (DVec3Arg inV2); // derived by C# from operator -

	/// <summary>
	/// Divide (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 operator /(DVec3 lhs, DVec3Arg v2)
	{
		v2.CheckW();
#if JPH_USE_AVX
		{
			return Avx.Divide(lhs.mValue, v2.mValue);
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.Divide(lhs.mValue.GetLower(), v2.mValue.GetLower()), Sse2.Divide(lhs.mValue.GetUpper(), v2.mValue.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Divide(lhs.mValue.GetLower(), v2.mValue.GetLower()), AdvSimd.Arm64.Divide(lhs.mValue.GetUpper(), v2.mValue.GetUpper())));
		}
#else
		{
			return new DVec3(lhs.mValue.GetElement(0) / v2.mValue.GetElement(0), lhs.mValue.GetElement(1) / v2.mValue.GetElement(1), lhs.mValue.GetElement(2) / v2.mValue.GetElement(2));
		}
#endif
	}

	/// <summary>
	/// Return the absolute value of each of the components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DVec3 Abs()
	{
#if JPH_USE_AVX512
		{
			return Avx512DQ.VL.Range(mValue, mValue, 0b1000);
		}
#elif JPH_USE_AVX
		{
			return Avx.Max(Avx.Subtract(Vector256<double>.Zero, mValue), mValue);
		}
#elif JPH_USE_SSE
		{
			Vector128<double> zero = Vector128<double>.Zero;
			return new DVec3(Vector256.Create(Sse2.Max(Sse2.Subtract(zero, mValue.GetLower()), mValue.GetLower()), Sse2.Max(Sse2.Subtract(zero, mValue.GetUpper()), mValue.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Abs(mValue.GetLower()), AdvSimd.Arm64.Abs(mValue.GetUpper())));
		}
#else
		{
			return new DVec3(Math.Abs(mValue.GetElement(0)), Math.Abs(mValue.GetElement(1)), Math.Abs(mValue.GetElement(2)));
		}
#endif
	}

	/// <summary>
	/// Reciprocal vector (1 / value) for each of the components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DVec3 Reciprocal() => sOne() / mValue;

	/// <summary>
	/// Cross product
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DVec3 Cross(DVec3Arg v2)
	{
#if JPH_USE_AVX2
		{
			Vector256<double> t1 = Avx2.Permute4x64(v2.mValue, (byte)((0 << 6) | (0 << 4) | (2 << 2) | 1)); // Assure Z and W are the same
			t1 = Avx.Multiply(t1, mValue);
			Vector256<double> t2 = Avx2.Permute4x64(mValue, (byte)((0 << 6) | (0 << 4) | (2 << 2) | 1)); // Assure Z and W are the same
			t2 = Avx.Multiply(t2, v2.mValue);
			Vector256<double> t3 = Avx.Subtract(t1, t2);
			return Avx2.Permute4x64(t3, (byte)((0 << 6) | (0 << 4) | (2 << 2) | 1)); // Assure Z and W are the same
		}
#else
		{
			return new DVec3(mValue.GetElement(1) * v2.mValue.GetElement(2) - mValue.GetElement(2) * v2.mValue.GetElement(1),
							 mValue.GetElement(2) * v2.mValue.GetElement(0) - mValue.GetElement(0) * v2.mValue.GetElement(2),
							 mValue.GetElement(0) * v2.mValue.GetElement(1) - mValue.GetElement(1) * v2.mValue.GetElement(0));
		}
#endif
	}

	/// <summary>
	/// Dot product
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly double Dot(DVec3Arg v2)
	{
#if JPH_USE_AVX
		{
			Vector256<double> mul = Avx.Multiply(mValue, v2.mValue);
			Vector128<double> xy = mul.GetLower();
			Vector128<double> yx = Sse2.Shuffle(xy, xy, 1);
			Vector128<double> sum = Sse2.Add(xy, yx);
			Vector128<double> zw = Avx.ExtractVector128(mul, 1);
			sum = Sse2.Add(sum, zw);
			return sum.ToScalar();
		}
#elif JPH_USE_SSE
		{
			Vector128<double> xy = Sse2.Multiply(mValue.GetLower(), v2.mValue.GetLower());
			Vector128<double> yx = Sse2.Shuffle(xy, xy, 1);
			Vector128<double> sum = Sse2.Add(xy, yx);
			Vector128<double> z = Sse2.MultiplyScalar(mValue.GetUpper(), v2.mValue.GetUpper());
			sum = Sse2.Add(sum, z);
			return sum.ToScalar();
		}
#elif JPH_USE_NEON
		{
			Vector128<double> mul_low = AdvSimd.Arm64.Multiply(mValue.GetLower(), v2.mValue.GetLower());
			Vector128<double> mul_high = AdvSimd.Arm64.Multiply(mValue.GetUpper(), v2.mValue.GetUpper());
			return AdvSimd.Arm64.AddPairwiseScalar(mul_low).ToScalar() + mul_high.GetElement(0);
		}
#else
		{
			double dot = 0.0;
			for (int i = 0; i < 3; i++)
				dot += mValue.GetElement(i) * v2.mValue.GetElement(i);
			return dot;
		}
#endif
	}

	/// <summary>
	/// Squared length of vector
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly double LengthSq() => Dot(this);

	/// <summary>
	/// Length of vector
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly double Length() => JPH.Sqrt(Dot(this));

	/// <summary>
	/// Normalize vector
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DVec3 Normalized() => this / Length();

	/// <summary>
	/// Component wise square root
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DVec3 Sqrt()
	{
#if JPH_USE_AVX
		{
			return Avx.Sqrt(mValue);
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.Sqrt(mValue.GetLower()), Sse2.Sqrt(mValue.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Sqrt(mValue.GetLower()), AdvSimd.Arm64.Sqrt(mValue.GetUpper())));
		}
#else
		{
			return new DVec3(JPH.Sqrt(mValue.GetElement(0)), JPH.Sqrt(mValue.GetElement(1)), JPH.Sqrt(mValue.GetElement(2)));
		}
#endif
	}

	/// <summary>
	/// Get vector that contains the sign of each element (returns 1 if positive, -1 if negative)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DVec3 GetSign()
	{
#if JPH_USE_AVX512
		{
			Vector256<double> one = Vector256.Create(1.0);
			return Avx.Or(Avx512F.VL.Fixup(mValue, mValue, Vector256.Create(unchecked((int)0xA9A90100)).AsInt64(), 0), one);
		}
#elif JPH_USE_AVX
		{
			Vector256<double> minus_one = Vector256.Create(-1.0);
			Vector256<double> one = Vector256.Create(1.0);
			return Avx.Or(Avx.And(mValue, minus_one), one);
		}
#elif JPH_USE_SSE
		{
			Vector128<double> minus_one = Vector128.Create(-1.0);
			Vector128<double> one = Vector128.Create(1.0);
			return new DVec3(Vector256.Create(Sse2.Or(Sse2.And(mValue.GetLower(), minus_one), one), Sse2.Or(Sse2.And(mValue.GetUpper(), minus_one), one)));
		}
#elif JPH_USE_NEON
		{
			Vector128<uint64> minus_one = AdvSimd.Arm64.DuplicateToVector128(-1.0f).AsUInt64();
			Vector128<uint64> one = AdvSimd.Arm64.DuplicateToVector128(1.0f).AsUInt64();
			return new DVec3(Vector256.Create(AdvSimd.Or(AdvSimd.And(mValue.GetLower().AsUInt64(), minus_one), one).AsDouble(),
											  AdvSimd.Or(AdvSimd.And(mValue.GetUpper().AsUInt64(), minus_one), one).AsDouble()));
		}
#else
		{
			return new DVec3(double.IsNegative(mValue.GetElement(0)) ? -1.0 : 1.0,
							 double.IsNegative(mValue.GetElement(1)) ? -1.0 : 1.0,
							 double.IsNegative(mValue.GetElement(2)) ? -1.0 : 1.0);
		}
#endif
	}

	/// <summary>
	/// To String
	/// </summary>
	public static TextWriter WriteToStream(TextWriter stream, in DVec3 v)
	{
		stream.Write(v.mValue.GetElement(0).ToString("R", CultureInfo.InvariantCulture));
		stream.Write(", ");
		stream.Write(v.mValue.GetElement(1).ToString("R", CultureInfo.InvariantCulture));
		stream.Write(", ");
		stream.Write(v.mValue.GetElement(2).ToString("R", CultureInfo.InvariantCulture));
		return stream;
	}

	public override readonly string ToString()
	{
		StringWriter writer = new(CultureInfo.InvariantCulture);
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
	public static Vector256<double> sFixW(Vector256<double> value) => value;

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
	public readonly uint64 GetHash() => HashCombineArgs(GetX(), GetY(), GetZ());
}
