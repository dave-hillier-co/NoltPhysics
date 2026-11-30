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
	public DVec3(Vec3 rhs)
	{
#if JPH_USE_AVX
		{
			Value = Avx.ConvertToVector256Double(rhs.Value);
		}
#elif JPH_USE_SSE
		{
			Value = Value.WithLower(Sse2.ConvertToVector128Double(rhs.Value));
			Value = Value.WithUpper(Sse2.ConvertToVector128Double(Sse.Shuffle(rhs.Value, rhs.Value, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))));
		}
#elif JPH_USE_NEON
		{
			Value = Value.WithLower(AdvSimd.Arm64.ConvertToDouble(rhs.Value.GetLower()));
			Value = Value.WithUpper(AdvSimd.Arm64.ConvertToDoubleUpper(rhs.Value));
		}
#else
		{
			Value = Value.WithElement(0, (double)rhs.GetX());
			Value = Value.WithElement(1, (double)rhs.GetY());
			Value = Value.WithElement(2, (double)rhs.GetZ());
		}
#endif
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public DVec3(Vec4 rhs) :
		this(new Vec3(rhs))
	{
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public DVec3(Vector256<double> rhs)
	{
		Value = rhs;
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
			Value = Vector256.Create(x, y, z, z); // Assure Z and W are the same
		}
#elif JPH_USE_SSE
		{
			Value = Value.WithLower(Vector128.Create(x, y));
			Value = Value.WithUpper(Vector128.Create(z));
		}
#elif JPH_USE_NEON
		{
			Value = Value.WithLower(Vector128.Create(Vector64.Create(BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(x))), Vector64.Create(BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(y)))));
			Value = Value.WithUpper(AdvSimd.Arm64.DuplicateToVector128(z));
		}
#else
		{
			Value = Value.WithElement(0, x);
			Value = Value.WithElement(1, y);
			Value = Value.WithElement(2, z);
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
			Value = Value.WithElement(0, v.x);
			Value = Value.WithElement(1, v.y);
			Value = Value.WithElement(2, v.z);
		}
#elif JPH_USE_SSE
		{
			Value = Value.WithElement(0, v.x);
			Value = Value.WithElement(1, v.y);
			Value = Value.WithUpper(Vector128.Create(v.z));
		}
#elif JPH_USE_NEON
		{
			Value = Value.WithElement(0, v.x);
			Value = Value.WithElement(1, v.y);
			Value = Value.WithUpper(AdvSimd.Arm64.DuplicateToVector128(v.z));
		}
#else
		{
			Value = Value.WithElement(0, v.x);
			Value = Value.WithElement(1, v.y);
			Value = Value.WithElement(2, v.z);
		}
#endif
	}

	/// <summary>
	/// Vector with all zeros
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 Zero()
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
	public static DVec3 One() => Replicate(1.0);

	/// <summary>
	/// Vectors with the principal axis
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 AxisX() => new DVec3(1, 0, 0);
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 AxisY() => new DVec3(0, 1, 0);
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 AxisZ() => new DVec3(0, 0, 1);

	/// <summary>
	/// Replicate inV across all components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 Replicate(double v)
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
	public static DVec3 NaN() => Replicate(BitConverter.UInt64BitsToDouble(0x7FF8000000000000UL));

	/// <summary>
	/// Load 3 doubles from memory (reads 64 bits extra which it doesn't use)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 LoadDouble3Unsafe(in Double3 inV)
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
		return FixW(v);
	}

	/// <summary>
	/// Store 3 doubles to memory
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly void StoreDouble3(ref Double3 v)
	{
#if JPH_USE_AVX
		{
			v.x = Value.GetElement(0);
			v.y = Value.GetElement(1);
			v.z = Value.GetElement(2);
		}
#elif JPH_USE_SSE
		{
			v.x = Value.GetElement(0);
			v.y = Value.GetElement(1);
			v.z = Value.GetElement(2);
		}
#elif JPH_USE_NEON
		{
			v.x = Value.GetElement(0);
			v.y = Value.GetElement(1);
			v.z = Value.GetElement(2);
		}
#else
		{
			v.x = Value.GetElement(0);
			v.y = Value.GetElement(1);
			v.z = Value.GetElement(2);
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
			return Avx.ConvertToVector128Single(lhs.Value);
		}
#elif JPH_USE_SSE
		{
			Vector128<float> low = Sse2.ConvertToVector128Single(lhs.Value.GetLower());
			Vector128<float> high = Sse2.ConvertToVector128Single(lhs.Value.GetUpper());
			return Sse.Shuffle(low, high, (byte)((1 << 6) | (0 << 4) | (1 << 2) | 0));
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.Arm64.ConvertToSingleUpper(AdvSimd.Arm64.ConvertToSingleLower(lhs.Value.GetLower()), lhs.Value.GetUpper());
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
		const ulong DoubleToFloatMantissaLoss = (1U << 29) - 1;

#if JPH_USE_AVX
		{
			return Avx.And(Value, Vector256.Create(unchecked((long)~DoubleToFloatMantissaLoss)).AsDouble());
		}
#elif JPH_USE_SSE
		{
			Vector128<double> mask = Vector128.Create(unchecked((long)~DoubleToFloatMantissaLoss)).AsDouble();
			return new DVec3(Vector256.Create(Sse2.And(Value.GetLower(), mask), Sse2.And(Value.GetUpper(), mask)));
		}
#elif JPH_USE_NEON
		{
			Vector128<ulong> mask = AdvSimd.Arm64.DuplicateToVector128(~DoubleToFloatMantissaLoss);
			return new DVec3(Vector256.Create(AdvSimd.And(Value.GetLower().AsUInt64(), mask).AsDouble(),
											  AdvSimd.And(Value.GetUpper().AsUInt64(), mask).AsDouble()));
		}
#else
		{
			double x = BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(Value.GetElement(0)) & ~DoubleToFloatMantissaLoss);
			double y = BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(Value.GetElement(1)) & ~DoubleToFloatMantissaLoss);
			double z = BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(Value.GetElement(2)) & ~DoubleToFloatMantissaLoss);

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
		const ulong DoubleToFloatMantissaLoss = (1U << 29) - 1;

		// Test in the integer domain, the masked value is a denormal which would compare equal to zero when flushing denormals to zero
#if JPH_USE_AVX512
		{
			ulong ux = BitConverter.DoubleToUInt64Bits(Value.GetElement(0));
			ulong uy = BitConverter.DoubleToUInt64Bits(Value.GetElement(1));
			ulong uz = BitConverter.DoubleToUInt64Bits(Value.GetElement(2));

			double x = BitConverter.UInt64BitsToDouble((ux & DoubleToFloatMantissaLoss) == 0 ? ux : (ux | DoubleToFloatMantissaLoss));
			double y = BitConverter.UInt64BitsToDouble((uy & DoubleToFloatMantissaLoss) == 0 ? uy : (uy | DoubleToFloatMantissaLoss));
			double z = BitConverter.UInt64BitsToDouble((uz & DoubleToFloatMantissaLoss) == 0 ? uz : (uz | DoubleToFloatMantissaLoss));

			return new DVec3(x, y, z);
		}
#elif JPH_USE_AVX
		{
			Vector256<long> mantissaLoss = Vector256.Create((long)DoubleToFloatMantissaLoss);
			Vector256<double> valueAndMantissaLoss = Avx.And(Value, mantissaLoss.AsDouble());
			Vector256<double> one = Vector256.Create(1.0);
			Vector256<double> lossOrOne = Avx.Or(valueAndMantissaLoss, one); // Add one to avoid comparing denormals, integer compare unavailable on AVX
			Vector256<double> isZero = Avx.Compare(lossOrOne, one, FloatComparisonMode.OrderedEqualNonSignaling);
			Vector256<double> valueOrMantissaLoss = Avx.Or(Value, mantissaLoss.AsDouble());
			return Avx.BlendVariable(valueOrMantissaLoss, Value, isZero);
		}
#elif JPH_USE_SSE4_1
		{
			Vector128<long> mantissaLoss = Vector128.Create((long)DoubleToFloatMantissaLoss);
			Vector128<long> zero = Vector128<long>.Zero;
			Vector128<long> valueLow = Value.GetLower().AsInt64();
			Vector128<long> valueHigh = Value.GetUpper().AsInt64();
			Vector128<long> isZeroLow = Sse41.CompareEqual(Sse2.And(valueLow, mantissaLoss), zero);
			Vector128<long> isZeroHigh = Sse41.CompareEqual(Sse2.And(valueHigh, mantissaLoss), zero);
			valueLow = Sse2.Or(valueLow, Sse2.AndNot(isZeroLow, mantissaLoss));
			valueHigh = Sse2.Or(valueHigh, Sse2.AndNot(isZeroHigh, mantissaLoss));
			return new DVec3(Vector256.Create(valueLow.AsDouble(), valueHigh.AsDouble()));
		}
#elif JPH_USE_NEON
		{
			Vector128<ulong> mantissaLoss = AdvSimd.Arm64.DuplicateToVector128(DoubleToFloatMantissaLoss);
			Vector128<ulong> valueLow = Value.GetLower().AsUInt64();
			Vector128<ulong> valueHigh = Value.GetUpper().AsUInt64();
			Vector128<ulong> hasLossLow = AdvSimd.Arm64.CompareTest(valueLow, mantissaLoss);
			Vector128<ulong> hasLossHigh = AdvSimd.Arm64.CompareTest(valueHigh, mantissaLoss);
			valueLow = AdvSimd.Or(valueLow, AdvSimd.And(hasLossLow, mantissaLoss));
			valueHigh = AdvSimd.Or(valueHigh, AdvSimd.And(hasLossHigh, mantissaLoss));
			return new DVec3(Vector256.Create(valueLow.AsDouble(), valueHigh.AsDouble()));
		}
#else
		{
			ulong ux = BitConverter.DoubleToUInt64Bits(Value.GetElement(0));
			ulong uy = BitConverter.DoubleToUInt64Bits(Value.GetElement(1));
			ulong uz = BitConverter.DoubleToUInt64Bits(Value.GetElement(2));

			double x = BitConverter.UInt64BitsToDouble((ux & DoubleToFloatMantissaLoss) == 0 ? ux : (ux | DoubleToFloatMantissaLoss));
			double y = BitConverter.UInt64BitsToDouble((uy & DoubleToFloatMantissaLoss) == 0 ? uy : (uy | DoubleToFloatMantissaLoss));
			double z = BitConverter.UInt64BitsToDouble((uz & DoubleToFloatMantissaLoss) == 0 ? uz : (uz | DoubleToFloatMantissaLoss));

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
		DVec3 toZero = PrepareRoundToZero();
		DVec3 toInf = PrepareRoundToInf();
		return (Vec3)DVec3.Select(toZero, toInf, DVec3.Less(this, DVec3.Zero()));
	}

	/// <summary>
	/// Convert to float vector 3 rounding up
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 ToVec3RoundUp()
	{
		DVec3 toZero = PrepareRoundToZero();
		DVec3 toInf = PrepareRoundToInf();
		return (Vec3)DVec3.Select(toInf, toZero, DVec3.Less(this, DVec3.Zero()));
	}

	/// <summary>
	/// Return the minimum value of each of the components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 Min(DVec3 v1, DVec3 v2)
	{
#if JPH_USE_AVX
		{
			return Avx.Min(v1.Value, v2.Value);
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.Min(v1.Value.GetLower(), v2.Value.GetLower()), Sse2.Min(v1.Value.GetUpper(), v2.Value.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Min(v1.Value.GetLower(), v2.Value.GetLower()), AdvSimd.Arm64.Min(v1.Value.GetUpper(), v2.Value.GetUpper())));
		}
#else
		{
			return new DVec3(v2.Value.GetElement(0) < v1.Value.GetElement(0) ? v2.Value.GetElement(0) : v1.Value.GetElement(0),
							 v2.Value.GetElement(1) < v1.Value.GetElement(1) ? v2.Value.GetElement(1) : v1.Value.GetElement(1),
							 v2.Value.GetElement(2) < v1.Value.GetElement(2) ? v2.Value.GetElement(2) : v1.Value.GetElement(2));
		}
#endif
	}

	/// <summary>
	/// Return the maximum of each of the components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 Max(DVec3 v1, DVec3 v2)
	{
#if JPH_USE_AVX
		{
			return Avx.Max(v1.Value, v2.Value);
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.Max(v1.Value.GetLower(), v2.Value.GetLower()), Sse2.Max(v1.Value.GetUpper(), v2.Value.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Max(v1.Value.GetLower(), v2.Value.GetLower()), AdvSimd.Arm64.Max(v1.Value.GetUpper(), v2.Value.GetUpper())));
		}
#else
		{
			return new DVec3(v1.Value.GetElement(0) < v2.Value.GetElement(0) ? v2.Value.GetElement(0) : v1.Value.GetElement(0),
							 v1.Value.GetElement(1) < v2.Value.GetElement(1) ? v2.Value.GetElement(1) : v1.Value.GetElement(1),
							 v1.Value.GetElement(2) < v2.Value.GetElement(2) ? v2.Value.GetElement(2) : v1.Value.GetElement(2));
		}
#endif
	}

	/// <summary>
	/// Clamp a vector between min and max (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 Clamp(DVec3 v, DVec3 min, DVec3 max) => Max(Min(v, max), min);

	/// <summary>
	/// Equals (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 sEquals(DVec3 v1, DVec3 v2)
	{
#if JPH_USE_AVX
		{
			return Avx.Compare(v1.Value, v2.Value, FloatComparisonMode.OrderedEqualNonSignaling);
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.CompareEqual(v1.Value.GetLower(), v2.Value.GetLower()), Sse2.CompareEqual(v1.Value.GetUpper(), v2.Value.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.CompareEqual(v1.Value.GetLower(), v2.Value.GetLower()).AsUInt64().AsDouble(), AdvSimd.Arm64.CompareEqual(v1.Value.GetUpper(), v2.Value.GetUpper()).AsUInt64().AsDouble()));
		}
#else
		{
			return new DVec3(v1.Value.GetElement(0) == v2.Value.GetElement(0) ? True : False,
							 v1.Value.GetElement(1) == v2.Value.GetElement(1) ? True : False,
							 v1.Value.GetElement(2) == v2.Value.GetElement(2) ? True : False);
		}
#endif
	}

	/// <summary>
	/// Less than (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 Less(DVec3 v1, DVec3 v2)
	{
#if JPH_USE_AVX
		{
			return Avx.Compare(v1.Value, v2.Value, FloatComparisonMode.OrderedLessThanNonSignaling);
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.CompareLessThan(v1.Value.GetLower(), v2.Value.GetLower()), Sse2.CompareLessThan(v1.Value.GetUpper(), v2.Value.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.CompareLessThan(v1.Value.GetLower(), v2.Value.GetLower()).AsUInt64().AsDouble(), AdvSimd.Arm64.CompareLessThan(v1.Value.GetUpper(), v2.Value.GetUpper()).AsUInt64().AsDouble()));
		}
#else
		{
			return new DVec3(v1.Value.GetElement(0) < v2.Value.GetElement(0) ? True : False,
							 v1.Value.GetElement(1) < v2.Value.GetElement(1) ? True : False,
							 v1.Value.GetElement(2) < v2.Value.GetElement(2) ? True : False);
		}
#endif
	}

	/// <summary>
	/// Less than or equal (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 LessOrEqual(DVec3 v1, DVec3 v2)
	{
#if JPH_USE_AVX
		{
			return Avx.Compare(v1.Value, v2.Value, FloatComparisonMode.OrderedLessThanOrEqualNonSignaling);
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.CompareLessThanOrEqual(v1.Value.GetLower(), v2.Value.GetLower()), Sse2.CompareLessThanOrEqual(v1.Value.GetUpper(), v2.Value.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.CompareLessThanOrEqual(v1.Value.GetLower(), v2.Value.GetLower()).AsUInt64().AsDouble(), AdvSimd.Arm64.CompareLessThanOrEqual(v1.Value.GetUpper(), v2.Value.GetUpper()).AsUInt64().AsDouble()));
		}
#else
		{
			return new DVec3(v1.Value.GetElement(0) <= v2.Value.GetElement(0) ? True : False,
							 v1.Value.GetElement(1) <= v2.Value.GetElement(1) ? True : False,
							 v1.Value.GetElement(2) <= v2.Value.GetElement(2) ? True : False);
		}
#endif
	}

	/// <summary>
	/// Greater than (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 Greater(DVec3 v1, DVec3 v2)
	{
#if JPH_USE_AVX
		{
			return Avx.Compare(v1.Value, v2.Value, FloatComparisonMode.OrderedGreaterThanNonSignaling);
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.CompareGreaterThan(v1.Value.GetLower(), v2.Value.GetLower()), Sse2.CompareGreaterThan(v1.Value.GetUpper(), v2.Value.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.CompareGreaterThan(v1.Value.GetLower(), v2.Value.GetLower()).AsUInt64().AsDouble(), AdvSimd.Arm64.CompareGreaterThan(v1.Value.GetUpper(), v2.Value.GetUpper()).AsUInt64().AsDouble()));
		}
#else
		{
			return new DVec3(v1.Value.GetElement(0) > v2.Value.GetElement(0) ? True : False,
							 v1.Value.GetElement(1) > v2.Value.GetElement(1) ? True : False,
							 v1.Value.GetElement(2) > v2.Value.GetElement(2) ? True : False);
		}
#endif
	}

	/// <summary>
	/// Greater than or equal (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 GreaterOrEqual(DVec3 v1, DVec3 v2)
	{
#if JPH_USE_AVX
		{
			return Avx.Compare(v1.Value, v2.Value, FloatComparisonMode.OrderedGreaterThanOrEqualNonSignaling);
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.CompareGreaterThanOrEqual(v1.Value.GetLower(), v2.Value.GetLower()), Sse2.CompareGreaterThanOrEqual(v1.Value.GetUpper(), v2.Value.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.CompareGreaterThanOrEqual(v1.Value.GetLower(), v2.Value.GetLower()).AsUInt64().AsDouble(), AdvSimd.Arm64.CompareGreaterThanOrEqual(v1.Value.GetUpper(), v2.Value.GetUpper()).AsUInt64().AsDouble()));
		}
#else
		{
			return new DVec3(v1.Value.GetElement(0) >= v2.Value.GetElement(0) ? True : False,
							 v1.Value.GetElement(1) >= v2.Value.GetElement(1) ? True : False,
							 v1.Value.GetElement(2) >= v2.Value.GetElement(2) ? True : False);
		}
#endif
	}

	/// <summary>
	/// Calculates inMul1 * inMul2 + inAdd
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 FusedMultiplyAdd(DVec3 mul1, DVec3 mul2, DVec3 add)
	{
#if JPH_USE_FMADD
#if JPH_USE_AVX
		{
			return Fma.MultiplyAdd(mul1.Value, mul2.Value, add.Value);
		}
#elif JPH_USE_NEON
		{
			// Port: vfmaq_f64(add, mul1, mul2) is AdvSimd.Arm64.FusedMultiplyAdd(add, mul1, mul2)
			return new DVec3(Vector256.Create(AdvSimd.Arm64.FusedMultiplyAdd(add.Value.GetLower(), mul1.Value.GetLower(), mul2.Value.GetLower()), AdvSimd.Arm64.FusedMultiplyAdd(add.Value.GetUpper(), mul1.Value.GetUpper(), mul2.Value.GetUpper())));
		}
#else
		{
			// Port: fuses per component without the vector instruction, as Vec3.sFusedMultiplyAdd
			return new DVec3(Math.FusedMultiplyAdd(mul1.Value.GetElement(0), mul2.Value.GetElement(0), add.Value.GetElement(0)), Math.FusedMultiplyAdd(mul1.Value.GetElement(1), mul2.Value.GetElement(1), add.Value.GetElement(1)), Math.FusedMultiplyAdd(mul1.Value.GetElement(2), mul2.Value.GetElement(2), add.Value.GetElement(2)));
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
	public static DVec3 Select(DVec3 notSet, DVec3 set, DVec3 control)
	{
#if JPH_USE_AVX
		{
			return Avx.BlendVariable(notSet.Value, set.Value, control.Value);
		}
#elif JPH_USE_SSE4_1
		{
			Vector256<double> v = Vector256.Create(Sse41.BlendVariable(notSet.Value.GetLower(), set.Value.GetLower(), control.Value.GetLower()), Sse41.BlendVariable(notSet.Value.GetUpper(), set.Value.GetUpper(), control.Value.GetUpper()));
			return FixW(v);
		}
#elif JPH_USE_NEON
		{
			Vector256<double> v = Vector256.Create(AdvSimd.BitwiseSelect(AdvSimd.ShiftRightArithmetic(control.Value.GetLower().AsInt64(), 63).AsUInt64().AsDouble(), set.Value.GetLower(), notSet.Value.GetLower()),
												   AdvSimd.BitwiseSelect(AdvSimd.ShiftRightArithmetic(control.Value.GetUpper().AsInt64(), 63).AsUInt64().AsDouble(), set.Value.GetUpper(), notSet.Value.GetUpper()));
			return FixW(v);
		}
#else
		{
			DVec3 result = new DVec3();
			for (int i = 0; i < 3; i++)
				result.Value = result.Value.WithElement(i, (BitConverter.DoubleToUInt64Bits(control.Value.GetElement(i)) & ((ulong)1 << 63)) != 0 ? set.Value.GetElement(i) : notSet.Value.GetElement(i));
			return result;
		}
#endif
	}

	/// <summary>
	/// Logical or (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 Or(DVec3 v1, DVec3 v2)
	{
#if JPH_USE_AVX
		{
			return Avx.Or(v1.Value, v2.Value);
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.Or(v1.Value.GetLower(), v2.Value.GetLower()), Sse2.Or(v1.Value.GetUpper(), v2.Value.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Or(v1.Value.GetLower().AsUInt64(), v2.Value.GetLower().AsUInt64()).AsDouble(),
											  AdvSimd.Or(v1.Value.GetUpper().AsUInt64(), v2.Value.GetUpper().AsUInt64()).AsDouble()));
		}
#else
		{
			return new DVec3(BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(v1.Value.GetElement(0)) | BitConverter.DoubleToUInt64Bits(v2.Value.GetElement(0))),
							 BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(v1.Value.GetElement(1)) | BitConverter.DoubleToUInt64Bits(v2.Value.GetElement(1))),
							 BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(v1.Value.GetElement(2)) | BitConverter.DoubleToUInt64Bits(v2.Value.GetElement(2))));
		}
#endif
	}

	/// <summary>
	/// Logical xor (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 Xor(DVec3 v1, DVec3 v2)
	{
#if JPH_USE_AVX
		{
			return Avx.Xor(v1.Value, v2.Value);
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.Xor(v1.Value.GetLower(), v2.Value.GetLower()), Sse2.Xor(v1.Value.GetUpper(), v2.Value.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Xor(v1.Value.GetLower().AsUInt64(), v2.Value.GetLower().AsUInt64()).AsDouble(),
											  AdvSimd.Xor(v1.Value.GetUpper().AsUInt64(), v2.Value.GetUpper().AsUInt64()).AsDouble()));
		}
#else
		{
			return new DVec3(BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(v1.Value.GetElement(0)) ^ BitConverter.DoubleToUInt64Bits(v2.Value.GetElement(0))),
							 BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(v1.Value.GetElement(1)) ^ BitConverter.DoubleToUInt64Bits(v2.Value.GetElement(1))),
							 BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(v1.Value.GetElement(2)) ^ BitConverter.DoubleToUInt64Bits(v2.Value.GetElement(2))));
		}
#endif
	}

	/// <summary>
	/// Logical and (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 And(DVec3 v1, DVec3 v2)
	{
#if JPH_USE_AVX
		{
			return Avx.And(v1.Value, v2.Value);
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.And(v1.Value.GetLower(), v2.Value.GetLower()), Sse2.And(v1.Value.GetUpper(), v2.Value.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.And(v1.Value.GetLower().AsUInt64(), v2.Value.GetLower().AsUInt64()).AsDouble(),
											  AdvSimd.And(v1.Value.GetUpper().AsUInt64(), v2.Value.GetUpper().AsUInt64()).AsDouble()));
		}
#else
		{
			return new DVec3(BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(v1.Value.GetElement(0)) & BitConverter.DoubleToUInt64Bits(v2.Value.GetElement(0))),
							 BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(v1.Value.GetElement(1)) & BitConverter.DoubleToUInt64Bits(v2.Value.GetElement(1))),
							 BitConverter.UInt64BitsToDouble(BitConverter.DoubleToUInt64Bits(v1.Value.GetElement(2)) & BitConverter.DoubleToUInt64Bits(v2.Value.GetElement(2))));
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
			return Avx.MoveMask(Value) & 0x7;
		}
#elif JPH_USE_SSE
		{
			return (Sse2.MoveMask(Value.GetLower()) + (Sse2.MoveMask(Value.GetUpper()) << 2)) & 0x7;
		}
#else
		{
			return (int)((BitConverter.DoubleToUInt64Bits(Value.GetElement(0)) >> 63) | ((BitConverter.DoubleToUInt64Bits(Value.GetElement(1)) >> 63) << 1) | ((BitConverter.DoubleToUInt64Bits(Value.GetElement(2)) >> 63) << 2));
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
			return Value.GetLower().ToScalar();
		}
#elif JPH_USE_SSE
		{
			return Value.GetLower().ToScalar();
		}
#elif JPH_USE_NEON
		{
			return Value.GetLower().GetElement(0);
		}
#else
		{
			return Value.GetElement(0);
		}
#endif
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly double GetY()
	{
#if JPH_USE_AVX
		{
			return Value.GetElement(1);
		}
#elif JPH_USE_SSE
		{
			return Value.GetElement(1);
		}
#elif JPH_USE_NEON
		{
			return Value.GetLower().GetElement(1);
		}
#else
		{
			return Value.GetElement(1);
		}
#endif
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly double GetZ()
	{
#if JPH_USE_AVX
		{
			return Value.GetElement(2);
		}
#elif JPH_USE_SSE
		{
			return Value.GetUpper().ToScalar();
		}
#elif JPH_USE_NEON
		{
			return Value.GetUpper().GetElement(0);
		}
#else
		{
			return Value.GetElement(2);
		}
#endif
	}

	/// <summary>
	/// Set individual components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetX(double x) => Value = Value.WithElement(0, x);
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetY(double y) => Value = Value.WithElement(1, y);
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetZ(double z) { Value = Value.WithElement(3, z); Value = Value.WithElement(2, z); } // Assure Z and W are the same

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
		get { JPH.Assert(coordinate < 3); return Value.GetElement((int)coordinate); }
	}

	/// <summary>
	/// Set double component by index
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetComponent(uint coordinate, double value) { JPH.Assert(coordinate < 3); Value = Value.WithElement((int)coordinate, value); Value = FixW(Value); } // Assure Z and W are the same

	/// <summary>
	/// Comparison
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool operator ==(DVec3 lhs, DVec3 v2) => sEquals(lhs, v2).TestAllTrue();

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool operator !=(DVec3 lhs, DVec3 v2) => !(lhs == v2);

	public override readonly bool Equals(object? obj) => obj is DVec3 inOther && this == inOther;

	public override readonly int GetHashCode() => (int)GetHash();

	/// <summary>
	/// Test if two vectors are close
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool IsClose(DVec3 v2, double maxDistSq = 1.0e-24) => (v2 - this).LengthSq() <= maxDistSq;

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
			return double.IsNaN(Value.GetElement(0)) || double.IsNaN(Value.GetElement(1)) || double.IsNaN(Value.GetElement(2));
		}
#elif JPH_USE_AVX
		{
			return (Avx.MoveMask(Avx.Compare(Value, Value, FloatComparisonMode.UnorderedNonSignaling)) & 0x7) != 0;
		}
#elif JPH_USE_SSE
		{
			return ((Sse2.MoveMask(Sse2.CompareUnordered(Value.GetLower(), Value.GetLower())) + (Sse2.MoveMask(Sse2.CompareUnordered(Value.GetUpper(), Value.GetUpper())) << 2)) & 0x7) != 0;
		}
#else
		{
			return double.IsNaN(Value.GetElement(0)) || double.IsNaN(Value.GetElement(1)) || double.IsNaN(Value.GetElement(2));
		}
#endif
	}

	/// <summary>
	/// Multiply two double vectors (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 operator *(DVec3 lhs, DVec3 v2)
	{
#if JPH_USE_AVX
		{
			return Avx.Multiply(lhs.Value, v2.Value);
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.Multiply(lhs.Value.GetLower(), v2.Value.GetLower()), Sse2.Multiply(lhs.Value.GetUpper(), v2.Value.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Multiply(lhs.Value.GetLower(), v2.Value.GetLower()), AdvSimd.Arm64.Multiply(lhs.Value.GetUpper(), v2.Value.GetUpper())));
		}
#else
		{
			return new DVec3(lhs.Value.GetElement(0) * v2.Value.GetElement(0), lhs.Value.GetElement(1) * v2.Value.GetElement(1), lhs.Value.GetElement(2) * v2.Value.GetElement(2));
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
			return Avx.Multiply(lhs.Value, Vector256.Create(v2));
		}
#elif JPH_USE_SSE
		{
			Vector128<double> v = Vector128.Create(v2);
			return new DVec3(Vector256.Create(Sse2.Multiply(lhs.Value.GetLower(), v), Sse2.Multiply(lhs.Value.GetUpper(), v)));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.MultiplyByScalar(lhs.Value.GetLower(), Vector64.Create(v2)), AdvSimd.Arm64.MultiplyByScalar(lhs.Value.GetUpper(), Vector64.Create(v2))));
		}
#else
		{
			return new DVec3(lhs.Value.GetElement(0) * v2, lhs.Value.GetElement(1) * v2, lhs.Value.GetElement(2) * v2);
		}
#endif
	}

	/// <summary>
	/// Multiply vector with double
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 operator *(double v1, DVec3 v2)
	{
#if JPH_USE_AVX
		{
			return Avx.Multiply(Vector256.Create(v1), v2.Value);
		}
#elif JPH_USE_SSE
		{
			Vector128<double> v = Vector128.Create(v1);
			return new DVec3(Vector256.Create(Sse2.Multiply(v, v2.Value.GetLower()), Sse2.Multiply(v, v2.Value.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.MultiplyByScalar(v2.Value.GetLower(), Vector64.Create(v1)), AdvSimd.Arm64.MultiplyByScalar(v2.Value.GetUpper(), Vector64.Create(v1))));
		}
#else
		{
			return new DVec3(v1 * v2.Value.GetElement(0), v1 * v2.Value.GetElement(1), v1 * v2.Value.GetElement(2));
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
			return Avx.Divide(lhs.Value, Vector256.Create(v2));
		}
#elif JPH_USE_SSE
		{
			Vector128<double> v = Vector128.Create(v2);
			return new DVec3(Vector256.Create(Sse2.Divide(lhs.Value.GetLower(), v), Sse2.Divide(lhs.Value.GetUpper(), v)));
		}
#elif JPH_USE_NEON
		{
			Vector128<double> v = AdvSimd.Arm64.DuplicateToVector128(v2);
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Divide(lhs.Value.GetLower(), v), AdvSimd.Arm64.Divide(lhs.Value.GetUpper(), v)));
		}
#else
		{
			return new DVec3(lhs.Value.GetElement(0) / v2, lhs.Value.GetElement(1) / v2, lhs.Value.GetElement(2) / v2);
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
	public static DVec3 operator +(DVec3 lhs, Vec3 v2)
	{
#if JPH_USE_AVX
		{
			return Avx.Add(lhs.Value, Avx.ConvertToVector256Double(v2.Value));
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.Add(lhs.Value.GetLower(), Sse2.ConvertToVector128Double(v2.Value)), Sse2.Add(lhs.Value.GetUpper(), Sse2.ConvertToVector128Double(Sse.Shuffle(v2.Value, v2.Value, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))))));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Add(lhs.Value.GetLower(), AdvSimd.Arm64.ConvertToDouble(v2.Value.GetLower())), AdvSimd.Arm64.Add(lhs.Value.GetUpper(), AdvSimd.Arm64.ConvertToDoubleUpper(v2.Value))));
		}
#else
		{
			return new DVec3(lhs.Value.GetElement(0) + v2.Value.GetElement(0), lhs.Value.GetElement(1) + v2.Value.GetElement(1), lhs.Value.GetElement(2) + v2.Value.GetElement(2));
		}
#endif
	}

	/// <summary>
	/// Add two double vectors (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 operator +(DVec3 lhs, DVec3 v2)
	{
#if JPH_USE_AVX
		{
			return Avx.Add(lhs.Value, v2.Value);
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.Add(lhs.Value.GetLower(), v2.Value.GetLower()), Sse2.Add(lhs.Value.GetUpper(), v2.Value.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Add(lhs.Value.GetLower(), v2.Value.GetLower()), AdvSimd.Arm64.Add(lhs.Value.GetUpper(), v2.Value.GetUpper())));
		}
#else
		{
			return new DVec3(lhs.Value.GetElement(0) + v2.Value.GetElement(0), lhs.Value.GetElement(1) + v2.Value.GetElement(1), lhs.Value.GetElement(2) + v2.Value.GetElement(2));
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
			return Avx.Subtract(Vector256<double>.Zero, lhs.Value);
		}
#elif JPH_USE_SSE
		{
			Vector128<double> zero = Vector128<double>.Zero;
			return new DVec3(Vector256.Create(Sse2.Subtract(zero, lhs.Value.GetLower()), Sse2.Subtract(zero, lhs.Value.GetUpper())));
		}
#elif JPH_USE_NEON
		{
#if JPH_CROSS_PLATFORM_DETERMINISTIC
			{
				Vector128<double> zero = AdvSimd.Arm64.DuplicateToVector128(0.0);
				return new DVec3(Vector256.Create(AdvSimd.Arm64.Subtract(zero, lhs.Value.GetLower()), AdvSimd.Arm64.Subtract(zero, lhs.Value.GetUpper())));
			}
#else
			{
				return new DVec3(Vector256.Create(AdvSimd.Arm64.Negate(lhs.Value.GetLower()), AdvSimd.Arm64.Negate(lhs.Value.GetUpper())));
			}
#endif
		}
#else
		{
#if JPH_CROSS_PLATFORM_DETERMINISTIC
			{
				return new DVec3(0.0 - lhs.Value.GetElement(0), 0.0 - lhs.Value.GetElement(1), 0.0 - lhs.Value.GetElement(2));
			}
#else
			{
				return new DVec3(-lhs.Value.GetElement(0), -lhs.Value.GetElement(1), -lhs.Value.GetElement(2));
			}
#endif
		}
#endif
	}

	/// <summary>
	/// Subtract two vectors (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 operator -(DVec3 lhs, Vec3 v2)
	{
#if JPH_USE_AVX
		{
			return Avx.Subtract(lhs.Value, Avx.ConvertToVector256Double(v2.Value));
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.Subtract(lhs.Value.GetLower(), Sse2.ConvertToVector128Double(v2.Value)), Sse2.Subtract(lhs.Value.GetUpper(), Sse2.ConvertToVector128Double(Sse.Shuffle(v2.Value, v2.Value, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))))));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Subtract(lhs.Value.GetLower(), AdvSimd.Arm64.ConvertToDouble(v2.Value.GetLower())), AdvSimd.Arm64.Subtract(lhs.Value.GetUpper(), AdvSimd.Arm64.ConvertToDoubleUpper(v2.Value))));
		}
#else
		{
			return new DVec3(lhs.Value.GetElement(0) - v2.Value.GetElement(0), lhs.Value.GetElement(1) - v2.Value.GetElement(1), lhs.Value.GetElement(2) - v2.Value.GetElement(2));
		}
#endif
	}

	/// <summary>
	/// Subtract two double vectors (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 operator -(DVec3 lhs, DVec3 v2)
	{
#if JPH_USE_AVX
		{
			return Avx.Subtract(lhs.Value, v2.Value);
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.Subtract(lhs.Value.GetLower(), v2.Value.GetLower()), Sse2.Subtract(lhs.Value.GetUpper(), v2.Value.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Subtract(lhs.Value.GetLower(), v2.Value.GetLower()), AdvSimd.Arm64.Subtract(lhs.Value.GetUpper(), v2.Value.GetUpper())));
		}
#else
		{
			return new DVec3(lhs.Value.GetElement(0) - v2.Value.GetElement(0), lhs.Value.GetElement(1) - v2.Value.GetElement(1), lhs.Value.GetElement(2) - v2.Value.GetElement(2));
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
	public static DVec3 operator /(DVec3 lhs, DVec3 v2)
	{
		v2.CheckW();
#if JPH_USE_AVX
		{
			return Avx.Divide(lhs.Value, v2.Value);
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.Divide(lhs.Value.GetLower(), v2.Value.GetLower()), Sse2.Divide(lhs.Value.GetUpper(), v2.Value.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Divide(lhs.Value.GetLower(), v2.Value.GetLower()), AdvSimd.Arm64.Divide(lhs.Value.GetUpper(), v2.Value.GetUpper())));
		}
#else
		{
			return new DVec3(lhs.Value.GetElement(0) / v2.Value.GetElement(0), lhs.Value.GetElement(1) / v2.Value.GetElement(1), lhs.Value.GetElement(2) / v2.Value.GetElement(2));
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
			return Avx512DQ.VL.Range(Value, Value, 0b1000);
		}
#elif JPH_USE_AVX
		{
			return Avx.Max(Avx.Subtract(Vector256<double>.Zero, Value), Value);
		}
#elif JPH_USE_SSE
		{
			Vector128<double> zero = Vector128<double>.Zero;
			return new DVec3(Vector256.Create(Sse2.Max(Sse2.Subtract(zero, Value.GetLower()), Value.GetLower()), Sse2.Max(Sse2.Subtract(zero, Value.GetUpper()), Value.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Abs(Value.GetLower()), AdvSimd.Arm64.Abs(Value.GetUpper())));
		}
#else
		{
			return new DVec3(Math.Abs(Value.GetElement(0)), Math.Abs(Value.GetElement(1)), Math.Abs(Value.GetElement(2)));
		}
#endif
	}

	/// <summary>
	/// Reciprocal vector (1 / value) for each of the components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DVec3 Reciprocal() => One() / Value;

	/// <summary>
	/// Cross product
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DVec3 Cross(DVec3 v2)
	{
#if JPH_USE_AVX2
		{
			Vector256<double> t1 = Avx2.Permute4x64(v2.Value, (byte)((0 << 6) | (0 << 4) | (2 << 2) | 1)); // Assure Z and W are the same
			t1 = Avx.Multiply(t1, Value);
			Vector256<double> t2 = Avx2.Permute4x64(Value, (byte)((0 << 6) | (0 << 4) | (2 << 2) | 1)); // Assure Z and W are the same
			t2 = Avx.Multiply(t2, v2.Value);
			Vector256<double> t3 = Avx.Subtract(t1, t2);
			return Avx2.Permute4x64(t3, (byte)((0 << 6) | (0 << 4) | (2 << 2) | 1)); // Assure Z and W are the same
		}
#else
		{
			return new DVec3(Value.GetElement(1) * v2.Value.GetElement(2) - Value.GetElement(2) * v2.Value.GetElement(1),
							 Value.GetElement(2) * v2.Value.GetElement(0) - Value.GetElement(0) * v2.Value.GetElement(2),
							 Value.GetElement(0) * v2.Value.GetElement(1) - Value.GetElement(1) * v2.Value.GetElement(0));
		}
#endif
	}

	/// <summary>
	/// Dot product
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly double Dot(DVec3 v2)
	{
#if JPH_USE_AVX
		{
			Vector256<double> mul = Avx.Multiply(Value, v2.Value);
			Vector128<double> xy = mul.GetLower();
			Vector128<double> yx = Sse2.Shuffle(xy, xy, 1);
			Vector128<double> sum = Sse2.Add(xy, yx);
			Vector128<double> zw = Avx.ExtractVector128(mul, 1);
			sum = Sse2.Add(sum, zw);
			return sum.ToScalar();
		}
#elif JPH_USE_SSE
		{
			Vector128<double> xy = Sse2.Multiply(Value.GetLower(), v2.Value.GetLower());
			Vector128<double> yx = Sse2.Shuffle(xy, xy, 1);
			Vector128<double> sum = Sse2.Add(xy, yx);
			Vector128<double> z = Sse2.MultiplyScalar(Value.GetUpper(), v2.Value.GetUpper());
			sum = Sse2.Add(sum, z);
			return sum.ToScalar();
		}
#elif JPH_USE_NEON
		{
			Vector128<double> mulLow = AdvSimd.Arm64.Multiply(Value.GetLower(), v2.Value.GetLower());
			Vector128<double> mulHigh = AdvSimd.Arm64.Multiply(Value.GetUpper(), v2.Value.GetUpper());
			return AdvSimd.Arm64.AddPairwiseScalar(mulLow).ToScalar() + mulHigh.GetElement(0);
		}
#else
		{
			double dot = 0.0;
			for (int i = 0; i < 3; i++)
				dot += Value.GetElement(i) * v2.Value.GetElement(i);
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
			return Avx.Sqrt(Value);
		}
#elif JPH_USE_SSE
		{
			return new DVec3(Vector256.Create(Sse2.Sqrt(Value.GetLower()), Sse2.Sqrt(Value.GetUpper())));
		}
#elif JPH_USE_NEON
		{
			return new DVec3(Vector256.Create(AdvSimd.Arm64.Sqrt(Value.GetLower()), AdvSimd.Arm64.Sqrt(Value.GetUpper())));
		}
#else
		{
			return new DVec3(JPH.Sqrt(Value.GetElement(0)), JPH.Sqrt(Value.GetElement(1)), JPH.Sqrt(Value.GetElement(2)));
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
			return Avx.Or(Avx512F.VL.Fixup(Value, Value, Vector256.Create(unchecked((int)0xA9A90100)).AsInt64(), 0), one);
		}
#elif JPH_USE_AVX
		{
			Vector256<double> minusOne = Vector256.Create(-1.0);
			Vector256<double> one = Vector256.Create(1.0);
			return Avx.Or(Avx.And(Value, minusOne), one);
		}
#elif JPH_USE_SSE
		{
			Vector128<double> minusOne = Vector128.Create(-1.0);
			Vector128<double> one = Vector128.Create(1.0);
			return new DVec3(Vector256.Create(Sse2.Or(Sse2.And(Value.GetLower(), minusOne), one), Sse2.Or(Sse2.And(Value.GetUpper(), minusOne), one)));
		}
#elif JPH_USE_NEON
		{
			Vector128<ulong> minusOne = AdvSimd.Arm64.DuplicateToVector128(-1.0f).AsUInt64();
			Vector128<ulong> one = AdvSimd.Arm64.DuplicateToVector128(1.0f).AsUInt64();
			return new DVec3(Vector256.Create(AdvSimd.Or(AdvSimd.And(Value.GetLower().AsUInt64(), minusOne), one).AsDouble(),
											  AdvSimd.Or(AdvSimd.And(Value.GetUpper().AsUInt64(), minusOne), one).AsDouble()));
		}
#else
		{
			return new DVec3(double.IsNegative(Value.GetElement(0)) ? -1.0 : 1.0,
							 double.IsNegative(Value.GetElement(1)) ? -1.0 : 1.0,
							 double.IsNegative(Value.GetElement(2)) ? -1.0 : 1.0);
		}
#endif
	}

	/// <summary>
	/// To String
	/// </summary>
	public static TextWriter WriteToStream(TextWriter stream, in DVec3 v)
	{
		stream.Write(v.Value.GetElement(0).ToString("R", CultureInfo.InvariantCulture));
		stream.Write(", ");
		stream.Write(v.Value.GetElement(1).ToString("R", CultureInfo.InvariantCulture));
		stream.Write(", ");
		stream.Write(v.Value.GetElement(2).ToString("R", CultureInfo.InvariantCulture));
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
	public static Vector256<double> FixW(Vector256<double> value) => value;

	/// <summary>
	/// Representations of true and false for boolean operations
	/// </summary>
	public static readonly double True = BitConverter.UInt64BitsToDouble(~(ulong)0);
	public const double False = 0.0;

	// union { Type mValue; double mF64[4]; }
	// mF64[i] is read as mValue.GetElement(i) and written as mValue = mValue.WithElement(i, v)
	public Vector256<double> Value;

	// static_assert(std::is_trivially_default_constructible<DVec3>() && std::is_trivially_copyable<DVec3>(), "Is supposed to be a trivial type!");

	// Create a std::hash/JPH::Hash for DVec3
	public readonly ulong GetHash() => HashCombineArgs(GetX(), GetY(), GetZ());
}
