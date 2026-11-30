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
	public static HalfFloat FromFloatFallback(float inV, int RoundingMode)
	{
		// Reinterpret the float as an uint32
		uint32 value = BitCast<uint32, float>(inV);

		// Extract exponent
		uint32 exponent = (value >> FLOAT_EXPONENT_POS) & FLOAT_EXPONENT_MASK;

		// Extract mantissa
		uint32 mantissa = value & FLOAT_MANTISSA_MASK;

		// Extract the sign and move it into the right spot for the half float (so we can just or it in at the end)
		HalfFloat hf_sign = (HalfFloat)((HalfFloat)(value >> (FLOAT_SIGN_POS - HALF_FLT_SIGN_POS)) & (1 << HALF_FLT_SIGN_POS));

		// Check NaN or INF
		if (exponent == FLOAT_EXPONENT_MASK) // NaN or INF
			return (HalfFloat)(hf_sign | (mantissa == 0? HALF_FLT_INF : HALF_FLT_NANQ));

		// Rebias the exponent for half floats
		int rebiased_exponent = (int)exponent - FLOAT_EXPONENT_BIAS + HALF_FLT_EXPONENT_BIAS;

		// Check overflow to infinity
		if (rebiased_exponent >= HALF_FLT_EXPONENT_MASK)
		{
			bool round_up = RoundingMode == ROUND_TO_NEAREST || (hf_sign == 0) == (RoundingMode == ROUND_TO_POS_INF);
			return (HalfFloat)(hf_sign | (round_up? HALF_FLT_INF : HALF_FLT_MAX));
		}

		// Check underflow to zero
		if (rebiased_exponent < -HALF_FLT_MANTISSA_BITS)
		{
			bool round_up = RoundingMode != ROUND_TO_NEAREST && (hf_sign == 0) == (RoundingMode == ROUND_TO_POS_INF) && (value & FLOAT_EXPONENT_AND_MANTISSA_MASK) != 0;
			return (HalfFloat)(hf_sign | (round_up? 1 : 0));
		}

		HalfFloat hf_exponent;
		int shift;
		if (rebiased_exponent <= 0)
		{
			// Underflow to denormalized number
			hf_exponent = 0;
			mantissa |= 1 << FLOAT_MANTISSA_BITS; // Add the implicit 1 bit to the mantissa
			shift = FLOAT_MANTISSA_BITS - HALF_FLT_MANTISSA_BITS + 1 - rebiased_exponent;
		}
		else
		{
			// Normal half float
			hf_exponent = (HalfFloat)(rebiased_exponent << HALF_FLT_EXPONENT_POS);
			shift = FLOAT_MANTISSA_BITS - HALF_FLT_MANTISSA_BITS;
		}

		// Compose the half float
		HalfFloat hf_mantissa = (HalfFloat)(mantissa >> shift);
		HalfFloat hf = (HalfFloat)(hf_sign | hf_exponent | hf_mantissa);

		// Calculate the remaining bits that we're discarding
		uint remainder = mantissa & (uint)((1 << shift) - 1);

		if (RoundingMode == ROUND_TO_NEAREST)
		{
			// Round to nearest
			uint round_threshold = (uint)(1 << (shift - 1));
			if (remainder > round_threshold // Above threshold, we must always round
				|| (remainder == round_threshold && (hf_mantissa & 1) != 0)) // When equal, round to nearest even
				hf++; // May overflow to infinity
		}
		else
		{
			// Round up or down (truncate) depending on the rounding mode
			bool round_up = (hf_sign == 0) == (RoundingMode == ROUND_TO_POS_INF) && remainder != 0;
			if (round_up)
				hf++; // May overflow to infinity
		}

		return hf;
	}

	/// <summary>
	/// Convert a float (32-bits) to a half float (16-bits)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static HalfFloat FromFloat(float inV, int RoundingMode)
	{
#if JPH_USE_F16C
		{
			FPExceptionDisableOverflow disable_overflow = new FPExceptionDisableOverflow();
			_ = disable_overflow;

			return FromFloatFallback(inV, RoundingMode);
		}
#else
		{
			return FromFloatFallback(inV, RoundingMode);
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
		UVec4 exponent_mantissa = UVec4.sAnd(value, UVec4.sReplicate(HALF_FLT_EXPONENT_AND_MANTISSA_MASK)).LogicalShiftLeft(FLOAT_EXPONENT_POS - HALF_FLT_EXPONENT_POS) + UVec4.sReplicate((FLOAT_EXPONENT_BIAS - HALF_FLT_EXPONENT_BIAS) << FLOAT_EXPONENT_POS);

		// Denormalized half float path, renormalize the float
		UVec4 exponent_mantissa_denormalized = ((exponent_mantissa + UVec4.sReplicate(1 << FLOAT_EXPONENT_POS)).ReinterpretAsFloat() - UVec4.sReplicate((FLOAT_EXPONENT_BIAS - HALF_FLT_EXPONENT_BIAS + 1) << FLOAT_EXPONENT_POS).ReinterpretAsFloat()).ReinterpretAsInt();

		// NaN / INF path, set all exponent bits
		UVec4 exponent_mantissa_nan_inf = UVec4.sOr(exponent_mantissa, UVec4.sReplicate(FLOAT_EXPONENT_MASK << FLOAT_EXPONENT_POS));

		// Get the exponent to determine which of the paths we should take
		UVec4 exponent_mask = UVec4.sReplicate(HALF_FLT_EXPONENT_MASK << HALF_FLT_EXPONENT_POS);
		UVec4 exponent = UVec4.sAnd(value, exponent_mask);
		UVec4 is_denormalized = UVec4.sEquals(exponent, UVec4.sZero());
		UVec4 is_nan_inf = UVec4.sEquals(exponent, exponent_mask);

		// Select the correct result
		UVec4 result_exponent_mantissa = UVec4.sSelect(UVec4.sSelect(exponent_mantissa, exponent_mantissa_nan_inf, is_nan_inf), exponent_mantissa_denormalized, is_denormalized);

		// Extract the sign bit and shift it to the left
		UVec4 sign = UVec4.sAnd(value, UVec4.sReplicate(1 << HALF_FLT_SIGN_POS)).LogicalShiftLeft(FLOAT_SIGN_POS - HALF_FLT_SIGN_POS);

		// Construct the float
		return UVec4.sOr(sign, result_exponent_mantissa).ReinterpretAsFloat();
	}

	/// <summary>
	/// Port: the source's NEON branch is one instruction, vcvt_f32_f16. .NET exposes no half to single conversion, and its Half
	/// conversion is a software call per element, so this is the exact conversion in a few whole-vector operations: the 15 bits
	/// below the sign, shifted into float position and multiplied by 2^112, give every normal and denormal half exactly (a
	/// multiply by a power of two is exact); infinities and NaNs (exponent all ones) get the float exponent set to all ones,
	/// keeping their mantissa as vcvt does; the sign is put back. Results are bit-identical to ToFloatFallback for every input.
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 ToFloatNeon(UVec4Arg inValue)
	{
		return ToFloatNeonExpanded(inValue.Expand4Uint16Lo().mValue);
	}

	/// <summary>
	/// The conversion of ToFloatNeon for four half floats already widened to uint32
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private static Vec4 ToFloatNeonExpanded(Vector128<uint> value)
	{
		Vector128<uint> exponent_mantissa = value & Vector128.Create((uint)HALF_FLT_EXPONENT_AND_MANTISSA_MASK);
		Vector128<uint> sign = (value ^ exponent_mantissa) << (FLOAT_SIGN_POS - HALF_FLT_SIGN_POS);
		Vector128<float> scaled = (exponent_mantissa << (FLOAT_EXPONENT_POS - HALF_FLT_EXPONENT_POS)).AsSingle()
			* Vector128.Create((uint)(FLOAT_EXPONENT_BIAS - HALF_FLT_EXPONENT_BIAS + FLOAT_EXPONENT_BIAS) << FLOAT_EXPONENT_POS).AsSingle();
		Vector128<uint> nan_inf = Vector128.GreaterThan(exponent_mantissa, Vector128.Create((uint)((HALF_FLT_EXPONENT_MASK << HALF_FLT_EXPONENT_POS) - 1)))
			& Vector128.Create((uint)FLOAT_EXPONENT_MASK << FLOAT_EXPONENT_POS);
		return new Vec4((scaled.AsUInt32() | nan_inf | sign).AsSingle());
	}

	/// <summary>
	/// Port: ToFloat of the upper 64 bits. The source swizzles them into the lower half first (ToFloat(v.Swizzle(SWIZZLE_Z, SWIZZLE_W, ...))) and clang
	/// turns the swizzle and the conversion into the single vcvt_high_f32_f16. Here the widening step takes the upper half directly (one uxtl2),
	/// where the swizzle is a table lookup with a constant load. Same result as ToFloat of the swizzle.
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 ToFloatUpper(UVec4Arg inValue)
	{
#if JPH_USE_NEON && !JPH_USE_F16C
		{
			return ToFloatNeonExpanded(AdvSimd.ZeroExtendWideningUpper(inValue.mValue.AsUInt16()));
		}
#else
		{
			return ToFloat(inValue.Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_UNUSED, SWIZZLE_UNUSED));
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
	public static void ToFloatLowerUpper(UVec4Arg inValue, out Vec4 outLower, out Vec4 outUpper)
	{
#if JPH_USE_NEON && !JPH_USE_F16C
		{
			Vector128<ushort> value = inValue.mValue.AsUInt16();
			Vector128<ushort> exponent_mantissa = value & Vector128.Create((ushort)HALF_FLT_EXPONENT_AND_MANTISSA_MASK);
			Vector128<ushort> nan_inf = Vector128.GreaterThan(exponent_mantissa, Vector128.Create((ushort)((HALF_FLT_EXPONENT_MASK << HALF_FLT_EXPONENT_POS) - 1)))
				& Vector128.Create((ushort)((FLOAT_EXPONENT_MASK << FLOAT_EXPONENT_POS) >> 16));
			Vector128<ushort> sign_nan_inf = (value ^ exponent_mantissa) | nan_inf;
			Vector128<float> scale = Vector128.Create((uint)(FLOAT_EXPONENT_BIAS - HALF_FLT_EXPONENT_BIAS + FLOAT_EXPONENT_BIAS) << FLOAT_EXPONENT_POS).AsSingle();
			Vector128<ushort> zero = Vector128<ushort>.Zero;
			outLower = new Vec4(((AdvSimd.ShiftLeftLogicalWideningLower(exponent_mantissa.GetLower(), FLOAT_EXPONENT_POS - HALF_FLT_EXPONENT_POS).AsSingle() * scale).AsUInt32()
				| AdvSimd.Arm64.ZipLow(zero, sign_nan_inf).AsUInt32()).AsSingle());
			outUpper = new Vec4(((AdvSimd.ShiftLeftLogicalWideningUpper(exponent_mantissa, FLOAT_EXPONENT_POS - HALF_FLT_EXPONENT_POS).AsSingle() * scale).AsUInt32()
				| AdvSimd.Arm64.ZipHigh(zero, sign_nan_inf).AsUInt32()).AsSingle());
		}
#else
		{
			outLower = ToFloat(inValue);
			outUpper = ToFloatUpper(inValue);
		}
#endif
	}

	/// <summary>
	/// Convert 4 half floats (lower 64 bits) to floats
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 ToFloat(UVec4Arg inValue)
	{
#if JPH_USE_F16C
		{
			return ToFloatFallback(inValue);
		}
#elif JPH_USE_NEON
		{
			return ToFloatNeon(inValue);
		}
#else
		{
			return ToFloatFallback(inValue);
		}
#endif
	}
}
