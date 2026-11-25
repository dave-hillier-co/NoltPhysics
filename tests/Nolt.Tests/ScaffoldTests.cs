using System;
using System.Runtime.CompilerServices;
using XAssert = Xunit.Assert;

namespace Nolt.Tests;

public class ScaffoldTests
{
	[Fact]
	public void FltEpsilonIsGapToNextFloat()
	{
		XAssert.Equal(FLT_EPSILON, MathF.BitIncrement(1f) - 1f);
	}

	[Fact]
	public void FltMinIsSmallestNormal()
	{
		XAssert.Equal(0x00800000, BitConverter.SingleToInt32Bits(FLT_MIN));
		XAssert.True(MathF.BitDecrement(FLT_MIN) < FLT_MIN);
		XAssert.NotEqual(float.Epsilon, FLT_MIN);
	}

	[Fact]
	public void FltMaxIsLargestFinite()
	{
		XAssert.Equal(float.MaxValue, FLT_MAX);
		XAssert.Equal(0x7F7FFFFF, BitConverter.SingleToInt32Bits(FLT_MAX));
	}

	[Fact]
	public void DblEpsilonIsGapToNextDouble()
	{
		XAssert.Equal(DBL_EPSILON, Math.BitIncrement(1.0) - 1.0);
	}

	[Fact]
	public void IntLimits()
	{
		XAssert.Equal(2147483647, INT_MAX);
		XAssert.Equal(4294967295u, UINT_MAX);
	}

	[Fact]
	public void PrimitiveAliasSizes()
	{
		XAssert.Equal(1, Unsafe.SizeOf<uint8>());
		XAssert.Equal(2, Unsafe.SizeOf<uint16>());
		XAssert.Equal(4, Unsafe.SizeOf<uint32>());
		XAssert.Equal(8, Unsafe.SizeOf<uint64>());
		XAssert.Equal(4, Unsafe.SizeOf<int32>());
		XAssert.Equal(8, Unsafe.SizeOf<int64>());
		XAssert.Equal(IntPtr.Size, Unsafe.SizeOf<size_t>());
		XAssert.Equal(typeof(nuint), typeof(size_t));
	}

	[Fact]
	public void ArithmeticIsUnchecked()
	{
		uint32 v = UINT_MAX;
		v += 1;
		XAssert.Equal(0u, v);

		int32 i = INT_MAX;
		i++;
		XAssert.Equal(int.MinValue, i);
	}

	[Fact]
	public void AssertThrowsWhenEnabled()
	{
#if JPH_ENABLE_ASSERTS
		var ex = XAssert.Throws<AssertFailedException>(() => JPH.Assert(1 > 2));
		XAssert.Contains("1 > 2", ex.Expression);
		XAssert.EndsWith("ScaffoldTests.cs", ex.File);

		var ex2 = XAssert.Throws<AssertFailedException>(() => JPH.Assert(false, "boom"));
		XAssert.Contains("boom", ex2.Message);

		JPH.Assert(true);
#else
		JPH.Assert(false);
#endif
	}
}
