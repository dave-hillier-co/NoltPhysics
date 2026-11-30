namespace Nolt.Tests;

// The NEON branch of HalfFloatConversion.ToFloat stands in for the source's vcvt_f32_f16 instruction. It must give exactly the
// bits of the translated fallback for every half value: normals, denormals, zeros, infinities and NaNs of both signs.
public class HalfFloatConversionTests
{
	[Fact]
	public void NeonConversionIsBitIdenticalToFallbackForEveryHalf()
	{
		for (uint h = 0; h < 0x10000; h += 4)
		{
			UVec4 packed = new UVec4(h | ((h + 1) << 16), (h + 2) | ((h + 3) << 16), 0, 0);
			UVec4 expected = HalfFloatConversion.ToFloatFallback(packed).ReinterpretAsInt();
			UVec4 actual = HalfFloatConversion.ToFloatNeon(packed).ReinterpretAsInt();
			for (uint i = 0; i < 4; ++i)
				Xunit.Assert.True(expected[i] == actual[i], $"half 0x{h + i:x4}: fallback 0x{expected[i]:x8}, neon 0x{actual[i]:x8}");
		}
	}

	[Fact]
	public void UpperConversionIsBitIdenticalToConversionOfTheSwizzledUpperHalf()
	{
		for (uint h = 0; h < 0x10000; h += 4)
		{
			UVec4 packed = new UVec4(0x12345678, 0x9abcdef0, h | ((h + 1) << 16), (h + 2) | ((h + 3) << 16));
			UVec4 expected = HalfFloatConversion.ToFloatFallback(packed.Swizzle(2, 3, 0, 0)).ReinterpretAsInt();
			UVec4 actual = HalfFloatConversion.ToFloatUpper(packed).ReinterpretAsInt();
			for (uint i = 0; i < 4; ++i)
				Xunit.Assert.True(expected[i] == actual[i], $"half 0x{h + i:x4}: fallback 0x{expected[i]:x8}, upper 0x{actual[i]:x8}");
		}
	}

	[Fact]
	public void LowerUpperConversionIsBitIdenticalToSeparateConversions()
	{
		for (uint h = 0; h < 0x10000; h += 4)
		{
			UVec4 packed = new UVec4(h | ((h + 1) << 16), (h + 2) | ((h + 3) << 16), (h ^ 0x8000) | ((h + 1) << 16), (h + 2) | (((h + 3) ^ 0x8000) << 16));
			HalfFloatConversion.ToFloatLowerUpper(packed, out Vec4 lower, out Vec4 upper);
			UVec4 expected_lower = HalfFloatConversion.ToFloatFallback(packed).ReinterpretAsInt();
			UVec4 expected_upper = HalfFloatConversion.ToFloatFallback(packed.Swizzle(2, 3, 0, 0)).ReinterpretAsInt();
			UVec4 actual_lower = lower.ReinterpretAsInt();
			UVec4 actual_upper = upper.ReinterpretAsInt();
			for (uint i = 0; i < 4; ++i)
			{
				Xunit.Assert.True(expected_lower[i] == actual_lower[i], $"lower 0x{h + i:x4}: 0x{expected_lower[i]:x8} vs 0x{actual_lower[i]:x8}");
				Xunit.Assert.True(expected_upper[i] == actual_upper[i], $"upper 0x{h + i:x4}: 0x{expected_upper[i]:x8} vs 0x{actual_upper[i]:x8}");
			}
		}
	}
}
