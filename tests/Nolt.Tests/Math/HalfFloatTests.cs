// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class HalfFloatTests
{
	[Fact]
	public void TestHalfFloatToFloat()
	{
		// JPH_USE_F16C is false, JPH_USE_NEON is AdvSimd.IsSupported
		if (false || AdvSimd.IsSupported)
		{
			// Check all half float values, 4 at a time, skip NaN's and INF
			for (uint v = 0; v < 0x7c00; v += 2)
			{
				// Test value, next value and negative variants of both
				UVec4 halfFloat = new(v | ((v + 1) << 16), (v | 0x8000) | (((v + 1) | 0x8000) << 16), 0, 0);

				// Compare hardware intrinsic version with fallback version
				Vec4 flt1 = HalfFloatConversion.ToFloat(halfFloat);
				Vec4 flt2 = HalfFloatConversion.ToFloatFallback(halfFloat);

				UVec4 flt1AsInt = flt1.ReinterpretAsInt();
				UVec4 flt2AsInt = flt2.ReinterpretAsInt();
				if (flt1AsInt != flt2AsInt)
					CHECK(false); // Not using CHECK(flt1_as_int == flt2_as_int) macros as that makes the test very slow
			}
		}
	}

	// Helper function to compare the intrinsics version with the fallback version
	private static void CheckFloatToHalfFloat(uint value, uint sign)
	{
		float fvalue = BitCast<float, uint>(value + sign * 0x80000000U);

		HalfFloat hf1 = HalfFloatConversion.FromFloat(fvalue, HalfFloatConversion.ROUND_TO_NEAREST);
		HalfFloat hf2 = HalfFloatConversion.FromFloatFallback(fvalue, HalfFloatConversion.ROUND_TO_NEAREST);
		bool result = (hf1 == hf2);
		if (!result)
			CHECK(false); // Not using CHECK(hf1 == hf2) macros as that makes the test very slow

		hf1 = HalfFloatConversion.FromFloat(fvalue, HalfFloatConversion.ROUND_TO_POS_INF);
		hf2 = HalfFloatConversion.FromFloatFallback(fvalue, HalfFloatConversion.ROUND_TO_POS_INF);
		result = (hf1 == hf2);
		if (!result)
			CHECK(false);

		hf1 = HalfFloatConversion.FromFloat(fvalue, HalfFloatConversion.ROUND_TO_NEG_INF);
		hf2 = HalfFloatConversion.FromFloatFallback(fvalue, HalfFloatConversion.ROUND_TO_NEG_INF);
		result = (hf1 == hf2);
		if (!result)
			CHECK(false);
	}

	[Fact]
	public void TestFloatToHalfFloat()
	{
		// JPH_USE_F16C is false, JPH_USE_NEON is AdvSimd.IsSupported
		if (false || AdvSimd.IsSupported)
		{
			for (uint sign = 0; sign < 2; ++sign)
			{
				// Zero and smallest possible float
				for (uint value = 0; value < 2; value++)
					CheckFloatToHalfFloat(value, sign);

				// Floats that are large enough to become a denormalized half float, incrementing by smallest increment that can make a difference
				for (uint value = (uint)((HalfFloatConversion.FLOAT_EXPONENT_BIAS - HalfFloatConversion.HALF_FLT_EXPONENT_BIAS - HalfFloatConversion.HALF_FLT_MANTISSA_BITS) << HalfFloatConversion.FLOAT_EXPONENT_POS); value < HalfFloatConversion.FLOAT_EXPONENT_MASK << HalfFloatConversion.FLOAT_EXPONENT_POS; value += (uint)(1 << (HalfFloatConversion.FLOAT_MANTISSA_BITS - HalfFloatConversion.HALF_FLT_MANTISSA_BITS - 2)))
					CheckFloatToHalfFloat(value, sign);

				// INF
				CheckFloatToHalfFloat(0x7f800000U, sign);

				// Nan
				CheckFloatToHalfFloat(0x7fc00000U, sign);
			}
		}
	}

	[Fact]
	public void TestHalfFloatINF()
	{
		if (false || AdvSimd.IsSupported)
		{
			// Float -> half float
			CHECK(HalfFloatConversion.FromFloatFallback(BitCast<float, uint>(0x7f800000U), HalfFloatConversion.ROUND_TO_NEAREST) == HALF_FLT_INF);
			CHECK(HalfFloatConversion.FromFloatFallback(BitCast<float, uint>(0xff800000U), HalfFloatConversion.ROUND_TO_NEAREST) == HALF_FLT_INF_NEGATIVE);

			// Half float -> float
			UVec4 halfFloat = new((uint)HALF_FLT_INF | ((uint)HALF_FLT_INF_NEGATIVE << 16), 0, 0, 0);
			UVec4 flt = HalfFloatConversion.ToFloatFallback(halfFloat).ReinterpretAsInt();
			CHECK(flt == new UVec4(0x7f800000U, 0xff800000U, 0, 0));
		}
	}

	[Fact]
	public void TestHalfFloatNaN()
	{
		if (false || AdvSimd.IsSupported)
		{
			// Float -> half float
			CHECK(HalfFloatConversion.FromFloatFallback(BitCast<float, uint>(0x7fc00000U), HalfFloatConversion.ROUND_TO_NEAREST) == HALF_FLT_NANQ);
			CHECK(HalfFloatConversion.FromFloatFallback(BitCast<float, uint>(0xffc00000U), HalfFloatConversion.ROUND_TO_NEAREST) == HALF_FLT_NANQ_NEGATIVE);

			// Half float -> float
			UVec4 halfFloat = new((uint)HALF_FLT_NANQ | ((uint)HALF_FLT_NANQ_NEGATIVE << 16), 0, 0, 0);
			UVec4 flt = HalfFloatConversion.ToFloatFallback(halfFloat).ReinterpretAsInt();
			CHECK(flt == new UVec4(0x7fc00000U, 0xffc00000U, 0, 0));
		}
	}
}
