// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.Arm;
using System.Runtime.Intrinsics.X86;

namespace Nolt;

public static partial class JPH
{
	/// <summary>
	/// The constant \f$\pi\f$
	/// </summary>
	public const float JPH_PI = 3.14159265358979323846f;

	/// <summary>
	/// A large floating point value which, when squared, is still much smaller than FLT_MAX
	/// </summary>
	public const float cLargeFloat = 1.0e15f;

	/// <summary>
	/// Convert a value from degrees to radians
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static float DegreesToRadians(float v) => v * (JPH_PI / 180.0f);

	/// <summary>
	/// Convert a value from radians to degrees
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static float RadiansToDegrees(float v) => v * (180.0f / JPH_PI);

	/// <summary>
	/// Convert angle in radians to the range \f$[-\pi, \pi]\f$
	/// </summary>
	public static float CenterAngleAroundZero(float v)
	{
		if (v < -JPH_PI)
		{
			do
				v += 2.0f * JPH_PI;
			while (v < -JPH_PI);
		}
		else if (v > JPH_PI)
		{
			do
				v -= 2.0f * JPH_PI;
			while (v > JPH_PI);
		}
		JPH.Assert(v >= -JPH_PI && v <= JPH_PI);
		return v;
	}

	/// <summary>
	/// Calculates inA * inB - inC * inD with higher accuracy when fused multiply add instructions are available.
	/// If inA * inB and inC * inD are large, the subtraction can cause a large loss of precision when the result is small.
	/// See: https://pharr.org/matt/blog/2019/11/03/difference-of-floats (or search for Kahan's algorithm)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static float DifferenceOfProducts(float a, float b, float c, float d)
	{
#if JPH_USE_FMADD
		{
			// Port: std::fma is MathF.FusedMultiplyAdd
			float cd = c * d;
			float err = MathF.FusedMultiplyAdd(-c, d, cd);
			float dop = MathF.FusedMultiplyAdd(a, b, -cd);
			return dop + err;
		}
#else
		{
			return a * b - c * d;
		}
#endif
	}

	/// <summary>
	/// Clamp a value between two values
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static T Clamp<T>(T v, T min, T max) where T : INumber<T> => T.Min(T.Max(v, min), max);

	/// <summary>
	/// Square a value
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static T Square<T>(T v) where T : INumber<T> => v * v;

	/// <summary>
	/// Take the square root of a float value
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static float Sqrt(float v)
	{
#if JPH_USE_SSE
		{
			return Sse.SqrtScalar(Vector128.CreateScalar(v)).ToScalar();
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.Arm64.Sqrt(Vector64.Create(v)).GetElement(0);
		}
#else
		{
			return MathF.Sqrt(v);
		}
#endif
	}

	/// <summary>
	/// Take the square root of a double value
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static double Sqrt(double v)
	{
#if JPH_USE_SSE
		{
			return Sse2.SqrtScalar(Vector128<double>.Zero, Vector128.CreateScalar(v)).ToScalar();
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.Arm64.Sqrt(Vector128.CreateScalar(v)).GetElement(0);
		}
#else
		{
			return Math.Sqrt(v);
		}
#endif
	}

	/// <summary>
	/// Returns \f$inV^3\f$.
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static T Cubed<T>(T v) where T : INumber<T> => v * v * v;

	/// <summary>
	/// Calculates approximate inA / Sqrt(inB).
	/// Approximate reciprocal square roots are not bit identical between architectures,
	/// so the fast paths are only used when cross platform determinism is not required.
	/// Note that inB must be bigger or equal than FLT_MIN, otherwise the result can be Inf.
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static float MulRSqrtApproximate(float a, float inB)
	{
		JPH.Assert(inB >= FLT_MIN);

#if !JPH_CROSS_PLATFORM_DETERMINISTIC
#if JPH_USE_SSE
		{
			// One Newton-Raphson step: y' = y * (1.5 - 0.5 * x * y^2)
			Vector128<float> b = Vector128.CreateScalarUnsafe(inB);
			Vector128<float> rsqrtb = Sse.ReciprocalSqrtScalar(b);
			rsqrtb = Sse.MultiplyScalar(rsqrtb, Sse.SubtractScalar(Vector128.CreateScalarUnsafe(1.5f), Sse.MultiplyScalar(Sse.MultiplyScalar(Vector128.CreateScalarUnsafe(0.5f), b), Sse.MultiplyScalar(rsqrtb, rsqrtb))));
			return a * rsqrtb.ToScalar();
		}
#elif JPH_USE_NEON
		{
			// vrsqrts_f32 accuracy is less so two Newton-Raphson steps are needed
			Vector64<float> b = Vector64.Create(inB);
			Vector64<float> rsqrtb = AdvSimd.ReciprocalSquareRootEstimate(b);
			rsqrtb = AdvSimd.Multiply(rsqrtb, AdvSimd.ReciprocalSquareRootStep(b, AdvSimd.Multiply(rsqrtb, rsqrtb)));
			rsqrtb = AdvSimd.Multiply(rsqrtb, AdvSimd.ReciprocalSquareRootStep(b, AdvSimd.Multiply(rsqrtb, rsqrtb)));
			return a * rsqrtb.ToScalar();
		}
#else
		{
			return a / Sqrt(inB);
		}
#endif
#else
		return a / Sqrt(inB);
#endif // JPH_CROSS_PLATFORM_DETERMINISTIC
	}

	/// <summary>
	/// Get the sign of a value
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static T Sign<T>(T v) where T : INumber<T> => v < T.Zero ? T.CreateChecked(-1) : T.One;

	/// <summary>
	/// Check if inV is a power of 2
	/// </summary>
	public static bool IsPowerOf2<T>(T v) where T : IBinaryInteger<T> => v > T.Zero && (v & (v - T.One)) == T.Zero;

	/// <summary>
	/// Align inV up to the next inAlignment bytes
	/// </summary>
	public static T AlignUp<T>(T v, uint64 alignment) where T : INumber<T>
	{
		JPH.Assert(IsPowerOf2(alignment));
		return T.CreateTruncating((uint64.CreateTruncating(v) + alignment - 1) & ~(alignment - 1));
	}

	/// <summary>
	/// Check if inV is inAlignment aligned
	/// </summary>
	public static bool IsAligned<T>(T v, uint64 alignment) where T : INumber<T>
	{
		JPH.Assert(IsPowerOf2(alignment));
		return (uint64.CreateTruncating(v) & (alignment - 1)) == 0;
	}

	/// <summary>
	/// Compute number of trailing zero bits (how many low bits are zero)
	/// </summary>
	public static uint CountTrailingZeros(uint32 value) => (uint)BitOperations.TrailingZeroCount(value);

	/// <summary>
	/// Compute the number of leading zero bits (how many high bits are zero)
	/// </summary>
	public static uint CountLeadingZeros(uint32 value) => (uint)BitOperations.LeadingZeroCount(value);

	/// <summary>
	/// Count the number of 1 bits in a value
	/// </summary>
	public static uint CountBits(uint32 value) => (uint)BitOperations.PopCount(value);

	/// <summary>
	/// Get the next higher power of 2 of a value, or the value itself if the value is already a power of 2
	/// </summary>
	public static uint32 GetNextPowerOf2(uint32 value) => value <= 1 ? (uint32)1 : (uint32)1 << (int)(32 - CountLeadingZeros(value - 1));

	/// <summary>
	/// Simple implementation of C++20 std::bit_cast
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static To BitCast<To, From>(in From value)
		where To : struct
		where From : struct =>
		// static_assert(std::is_trivially_constructible_v<To>);
		// static_assert(sizeof(From) == sizeof(To));
		Unsafe.BitCast<From, To>(value);
}
