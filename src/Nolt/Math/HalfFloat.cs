// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// using HalfFloat = uint16;

public static partial class JPH
{
	// Define half float constant values
	public const HalfFloat HALF_FLT_MAX				= 0x7bff;
	public const HalfFloat HALF_FLT_MAX_NEGATIVE	= 0xfbff;
	public const HalfFloat HALF_FLT_INF				= 0x7c00;
	public const HalfFloat HALF_FLT_INF_NEGATIVE	= 0xfc00;
	public const HalfFloat HALF_FLT_NANQ			= 0x7e00;
	public const HalfFloat HALF_FLT_NANQ_NEGATIVE	= 0xfe00;
}

public static partial class HalfFloatConversion
{
	// Layout of a float
	public const int FLOAT_SIGN_POS = 31;
	public const int FLOAT_EXPONENT_POS = 23;
	public const int FLOAT_EXPONENT_BITS = 8;
	public const int FLOAT_EXPONENT_MASK = (1 << FLOAT_EXPONENT_BITS) - 1;
	public const int FLOAT_EXPONENT_BIAS = 127;
	public const int FLOAT_MANTISSA_BITS = 23;
	public const int FLOAT_MANTISSA_MASK = (1 << FLOAT_MANTISSA_BITS) - 1;
	public const int FLOAT_EXPONENT_AND_MANTISSA_MASK = FLOAT_MANTISSA_MASK + (FLOAT_EXPONENT_MASK << FLOAT_EXPONENT_POS);

	// Layout of half float
	public const int HALF_FLT_SIGN_POS = 15;
	public const int HALF_FLT_EXPONENT_POS = 10;
	public const int HALF_FLT_EXPONENT_BITS = 5;
	public const int HALF_FLT_EXPONENT_MASK = (1 << HALF_FLT_EXPONENT_BITS) - 1;
	public const int HALF_FLT_EXPONENT_BIAS = 15;
	public const int HALF_FLT_MANTISSA_BITS = 10;
	public const int HALF_FLT_MANTISSA_MASK = (1 << HALF_FLT_MANTISSA_BITS) - 1;
	public const int HALF_FLT_EXPONENT_AND_MANTISSA_MASK = HALF_FLT_MANTISSA_MASK + (HALF_FLT_EXPONENT_MASK << HALF_FLT_EXPONENT_POS);

	/// <summary>
	/// Define half-float rounding modes
	/// </summary>
	public enum ERoundingMode
	{
		/// <summary>Round to negative infinity</summary>
		ROUND_TO_NEG_INF,
		/// <summary>Round to positive infinity</summary>
		ROUND_TO_POS_INF,
		/// <summary>Round to nearest value</summary>
		ROUND_TO_NEAREST,
	}

	public const int ROUND_TO_NEG_INF = (int)ERoundingMode.ROUND_TO_NEG_INF;
	public const int ROUND_TO_POS_INF = (int)ERoundingMode.ROUND_TO_POS_INF;
	public const int ROUND_TO_NEAREST = (int)ERoundingMode.ROUND_TO_NEAREST;

	/// <summary>
	/// Convert a float (32-bits) to a half float (16-bits), fallback version when no intrinsics available
	/// </summary>
	public static HalfFloat FromFloatFallback(float v, int RoundingMode)
	{
		// Reinterpret the float as an uint32
		uint32 value = BitCast<uint32, float>(v);

		// Extract exponent
		uint32 exponent = (value >> FLOAT_EXPONENT_POS) & FLOAT_EXPONENT_MASK;

		// Extract mantissa
		uint32 mantissa = value & FLOAT_MANTISSA_MASK;

		// Extract the sign and move it into the right spot for the half float (so we can just or it in at the end)
		HalfFloat hfSign = (HalfFloat)((HalfFloat)(value >> (FLOAT_SIGN_POS - HALF_FLT_SIGN_POS)) & (1 << HALF_FLT_SIGN_POS));

		// Check NaN or INF
		if (exponent == FLOAT_EXPONENT_MASK) // NaN or INF
			return (HalfFloat)(hfSign | (mantissa == 0? HALF_FLT_INF : HALF_FLT_NANQ));

		// Rebias the exponent for half floats
		int rebiasedExponent = (int)exponent - FLOAT_EXPONENT_BIAS + HALF_FLT_EXPONENT_BIAS;

		// Check overflow to infinity
		if (rebiasedExponent >= HALF_FLT_EXPONENT_MASK)
		{
			bool roundUp = RoundingMode == ROUND_TO_NEAREST || (hfSign == 0) == (RoundingMode == ROUND_TO_POS_INF);
			return (HalfFloat)(hfSign | (roundUp? HALF_FLT_INF : HALF_FLT_MAX));
		}

		// Check underflow to zero
		if (rebiasedExponent < -HALF_FLT_MANTISSA_BITS)
		{
			bool roundUp = RoundingMode != ROUND_TO_NEAREST && (hfSign == 0) == (RoundingMode == ROUND_TO_POS_INF) && (value & FLOAT_EXPONENT_AND_MANTISSA_MASK) != 0;
			return (HalfFloat)(hfSign | (roundUp? 1 : 0));
		}

		HalfFloat hfExponent;
		int shift;
		if (rebiasedExponent <= 0)
		{
			// Underflow to denormalized number
			hfExponent = 0;
			mantissa |= 1 << FLOAT_MANTISSA_BITS; // Add the implicit 1 bit to the mantissa
			shift = FLOAT_MANTISSA_BITS - HALF_FLT_MANTISSA_BITS + 1 - rebiasedExponent;
		}
		else
		{
			// Normal half float
			hfExponent = (HalfFloat)(rebiasedExponent << HALF_FLT_EXPONENT_POS);
			shift = FLOAT_MANTISSA_BITS - HALF_FLT_MANTISSA_BITS;
		}

		// Compose the half float
		HalfFloat hfMantissa = (HalfFloat)(mantissa >> shift);
		HalfFloat hf = (HalfFloat)(hfSign | hfExponent | hfMantissa);

		// Calculate the remaining bits that we're discarding
		uint remainder = mantissa & (uint)((1 << shift) - 1);

		if (RoundingMode == ROUND_TO_NEAREST)
		{
			// Round to nearest
			uint roundThreshold = (uint)(1 << (shift - 1));
			if (remainder > roundThreshold // Above threshold, we must always round
				|| (remainder == roundThreshold && (hfMantissa & 1) != 0)) // When equal, round to nearest even
				hf++; // May overflow to infinity
		}
		else
		{
			// Round up or down (truncate) depending on the rounding mode
			bool roundUp = (hfSign == 0) == (RoundingMode == ROUND_TO_POS_INF) && remainder != 0;
			if (roundUp)
				hf++; // May overflow to infinity
		}

		return hf;
	}

	/// <summary>
	/// Convert a float (32-bits) to a half float (16-bits)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static HalfFloat FromFloat(float v, int RoundingMode)
	{
#if JPH_USE_F16C
		{
			FPExceptionDisableOverflow disable_overflow = new FPExceptionDisableOverflow();
			_ = disable_overflow;

			return FromFloatFallback(inV, RoundingMode);
		}
#else
		{
			return FromFloatFallback(v, RoundingMode);
		}
#endif
	}

	/// <summary>
	/// Convert 4 half floats (lower 64 bits) to floats, fallback version when no intrinsics available
	/// </summary>
	public static Vec4 ToFloatFallback(UVec4Arg inValue)
	{
		// Unpack half floats to 4 uint32's
		UVec4 value = inValue.Expand4Uint16Lo();

		// Normal half float path, extract the exponent and mantissa, shift them into place and update the exponent bias
		UVec4 exponentMantissa = UVec4.sAnd(value, UVec4.sReplicate(HALF_FLT_EXPONENT_AND_MANTISSA_MASK)).LogicalShiftLeft(FLOAT_EXPONENT_POS - HALF_FLT_EXPONENT_POS) + UVec4.sReplicate((FLOAT_EXPONENT_BIAS - HALF_FLT_EXPONENT_BIAS) << FLOAT_EXPONENT_POS);

		// Denormalized half float path, renormalize the float
		UVec4 exponentMantissaDenormalized = ((exponentMantissa + UVec4.sReplicate(1 << FLOAT_EXPONENT_POS)).ReinterpretAsFloat() - UVec4.sReplicate((FLOAT_EXPONENT_BIAS - HALF_FLT_EXPONENT_BIAS + 1) << FLOAT_EXPONENT_POS).ReinterpretAsFloat()).ReinterpretAsInt();

		// NaN / INF path, set all exponent bits
		UVec4 exponentMantissaNanInf = UVec4.sOr(exponentMantissa, UVec4.sReplicate(FLOAT_EXPONENT_MASK << FLOAT_EXPONENT_POS));

		// Get the exponent to determine which of the paths we should take
		UVec4 exponentMask = UVec4.sReplicate(HALF_FLT_EXPONENT_MASK << HALF_FLT_EXPONENT_POS);
		UVec4 exponent = UVec4.sAnd(value, exponentMask);
		UVec4 isDenormalized = UVec4.sEquals(exponent, UVec4.sZero());
		UVec4 isNanInf = UVec4.sEquals(exponent, exponentMask);

		// Select the correct result
		UVec4 resultExponentMantissa = UVec4.sSelect(UVec4.sSelect(exponentMantissa, exponentMantissaNanInf, isNanInf), exponentMantissaDenormalized, isDenormalized);

		// Extract the sign bit and shift it to the left
		UVec4 sign = UVec4.sAnd(value, UVec4.sReplicate(1 << HALF_FLT_SIGN_POS)).LogicalShiftLeft(FLOAT_SIGN_POS - HALF_FLT_SIGN_POS);

		// Construct the float
		return UVec4.sOr(sign, resultExponentMantissa).ReinterpretAsFloat();
	}

	/// <summary>
	/// Port: the source's NEON branch is one instruction, vcvt_f32_f16. .NET exposes no half to single conversion, and its Half
	/// conversion is a software call per element, so this is the exact conversion in a few whole-vector operations: the 15 bits
	/// below the sign, shifted into float position and multiplied by 2^112, give every normal and denormal half exactly (a
	/// multiply by a power of two is exact); infinities and NaNs (exponent all ones) get the float exponent set to all ones,
	/// keeping their mantissa as vcvt does; the sign is put back. Results are bit-identical to ToFloatFallback for every input.
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 ToFloatNeon(UVec4Arg value) => ToFloatNeonExpanded(value.Expand4Uint16Lo().mValue);

	/// <summary>
	/// The conversion of ToFloatNeon for four half floats already widened to uint32
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private static Vec4 ToFloatNeonExpanded(Vector128<uint> value)
	{
		Vector128<uint> exponentMantissa = value & Vector128.Create((uint)HALF_FLT_EXPONENT_AND_MANTISSA_MASK);
		Vector128<uint> sign = (value ^ exponentMantissa) << (FLOAT_SIGN_POS - HALF_FLT_SIGN_POS);
		Vector128<float> scaled = (exponentMantissa << (FLOAT_EXPONENT_POS - HALF_FLT_EXPONENT_POS)).AsSingle()
			* Vector128.Create((uint)(FLOAT_EXPONENT_BIAS - HALF_FLT_EXPONENT_BIAS + FLOAT_EXPONENT_BIAS) << FLOAT_EXPONENT_POS).AsSingle();
		Vector128<uint> nanInf = Vector128.GreaterThan(exponentMantissa, Vector128.Create((uint)((HALF_FLT_EXPONENT_MASK << HALF_FLT_EXPONENT_POS) - 1)))
			& Vector128.Create((uint)FLOAT_EXPONENT_MASK << FLOAT_EXPONENT_POS);
		return new Vec4((scaled.AsUInt32() | nanInf | sign).AsSingle());
	}

	/// <summary>
	/// Port: ToFloat of the upper 64 bits. The source swizzles them into the lower half first (ToFloat(v.Swizzle(SWIZZLE_Z, SWIZZLE_W, ...))) and clang
	/// turns the swizzle and the conversion into the single vcvt_high_f32_f16. Here the widening step takes the upper half directly (one uxtl2),
	/// where the swizzle is a table lookup with a constant load. Same result as ToFloat of the swizzle.
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 ToFloatUpper(UVec4Arg value)
	{
#if JPH_USE_NEON && !JPH_USE_F16C
		{
			return ToFloatNeonExpanded(AdvSimd.ZeroExtendWideningUpper(value.mValue.AsUInt16()));
		}
#else
		{
			return ToFloat(value.Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_UNUSED, SWIZZLE_UNUSED));
		}
#endif
	}

	/// <summary>
	/// Port: ToFloat of the lower and ToFloatUpper of the upper 64 bits in one step. The source does both with one vcvt each.
	/// Here the 8 halves are classified in 16 bit lanes (the sign and the NaN / infinity exponent bits become the upper 16 bits
	/// of the result, put in place with a zip against zero) and only the exponent and mantissa are widened and scaled, which
	/// takes about two thirds of the instructions of two separate conversions. Bit-identical to ToFloat and ToFloatUpper.
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static void ToFloatLowerUpper(UVec4Arg inValue, out Vec4 lower, out Vec4 upper)
	{
#if JPH_USE_NEON && !JPH_USE_F16C
		{
			Vector128<ushort> value = inValue.mValue.AsUInt16();
			Vector128<ushort> exponentMantissa = value & Vector128.Create((ushort)HALF_FLT_EXPONENT_AND_MANTISSA_MASK);
			Vector128<ushort> nanInf = Vector128.GreaterThan(exponentMantissa, Vector128.Create((ushort)((HALF_FLT_EXPONENT_MASK << HALF_FLT_EXPONENT_POS) - 1)))
				& Vector128.Create((ushort)((FLOAT_EXPONENT_MASK << FLOAT_EXPONENT_POS) >> 16));
			Vector128<ushort> signNanInf = (value ^ exponentMantissa) | nanInf;
			Vector128<float> scale = Vector128.Create((uint)(FLOAT_EXPONENT_BIAS - HALF_FLT_EXPONENT_BIAS + FLOAT_EXPONENT_BIAS) << FLOAT_EXPONENT_POS).AsSingle();
			Vector128<ushort> zero = Vector128<ushort>.Zero;
			lower = new Vec4(((AdvSimd.ShiftLeftLogicalWideningLower(exponentMantissa.GetLower(), FLOAT_EXPONENT_POS - HALF_FLT_EXPONENT_POS).AsSingle() * scale).AsUInt32()
				| AdvSimd.Arm64.ZipLow(zero, signNanInf).AsUInt32()).AsSingle());
			upper = new Vec4(((AdvSimd.ShiftLeftLogicalWideningUpper(exponentMantissa, FLOAT_EXPONENT_POS - HALF_FLT_EXPONENT_POS).AsSingle() * scale).AsUInt32()
				| AdvSimd.Arm64.ZipHigh(zero, signNanInf).AsUInt32()).AsSingle());
		}
#else
		{
			lower = ToFloat(inValue);
			upper = ToFloatUpper(inValue);
		}
#endif
	}

	/// <summary>
	/// Convert 4 half floats (lower 64 bits) to floats
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 ToFloat(UVec4Arg value)
	{
#if JPH_USE_F16C
		{
			return ToFloatFallback(inValue);
		}
#elif JPH_USE_NEON
		{
			return ToFloatNeon(value);
		}
#else
		{
			return ToFloatFallback(value);
		}
#endif
	}
}
