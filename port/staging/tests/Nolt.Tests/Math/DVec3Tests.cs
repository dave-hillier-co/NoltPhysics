// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System;
using System.Runtime.CompilerServices;
using System.Threading;

namespace Nolt;

public class DVec3Tests
{
	// A value that just doesn't fit in a float (only the lowest mantissa bit is set).
	// Implemented as a global atomic so the compiler can't constant fold the rounding operations below.
	// PORT-TODO(other): namespace-scope atomic global is placed in the test class; the rule puts namespace-scope variables on JPH, which the test project cannot extend
	// extern atomic<double> TestDVec3JustAbove2;
	private static double TestDVec3JustAbove2 = BitConverter.UInt64BitsToDouble(0x4000000000000001); // 0x1.0000000000001p1

	[Fact]
	public void TestDVec3Zero()
	{
		DVec3 v = DVec3.sZero();

		CHECK(v.GetX() == 0);
		CHECK(v.GetY() == 0);
		CHECK(v.GetZ() == 0);
	}

	[Fact]
	public void TestDVec3Axis()
	{
		CHECK(DVec3.sAxisX() == new DVec3(1, 0, 0));
		CHECK(DVec3.sAxisY() == new DVec3(0, 1, 0));
		CHECK(DVec3.sAxisZ() == new DVec3(0, 0, 1));
	}

	[Fact]
	public void TestVec3NaN()
	{
		DVec3 v = DVec3.sNaN();

		CHECK(double.IsNaN(v.GetX()));
		CHECK(double.IsNaN(v.GetY()));
		CHECK(double.IsNaN(v.GetZ()));
		CHECK(v.IsNaN());

		v.SetComponent(0, 0);
		CHECK(v.IsNaN());
		v.SetComponent(1, 0);
		CHECK(v.IsNaN());
		v.SetComponent(2, 0);
		CHECK(!v.IsNaN());
	}

	[Fact]
	public void TestDVec3ConstructComponents()
	{
		DVec3 v = new DVec3(1, 2, 3);

		// Test component access
		CHECK(v.GetX() == 1);
		CHECK(v.GetY() == 2);
		CHECK(v.GetZ() == 3);

		// Test component access by [] operators
		CHECK(v[0] == 1);
		CHECK(v[1] == 2);
		CHECK(v[2] == 3);

		// Test == and != operators
		CHECK(v == new DVec3(1, 2, 3));
		CHECK(v != new DVec3(1, 2, 4));

		// Set the components
		v.SetComponent(0, 4);
		v.SetComponent(1, 5);
		v.SetComponent(2, 6);
		CHECK(v == new DVec3(4, 5, 6));

		// Set the components again
		v.SetX(7);
		v.SetY(8);
		v.SetZ(9);
		CHECK(v == new DVec3(7, 8, 9));

		// Set all components
		v.Set(10, 11, 12);
		CHECK(v == new DVec3(10, 11, 12));
	}

	[Fact]
	public void TestVec4ToDVec3()
	{
		CHECK(new DVec3(new Vec4(1, 3, 5, 7)) == new DVec3(1, 3, 5));
	}

	[Fact]
	public void TestDVec3Replicate()
	{
		CHECK(DVec3.sReplicate(2) == new DVec3(2, 2, 2));
	}

	[Fact]
	public void TestDVec3ToVec3()
	{
		CHECK(new Vec3(new DVec3(1, 3, 5)) == new Vec3(1, 3, 5));

		// Check rounding up and down
		{
			double v = Volatile.Read(ref TestDVec3JustAbove2);
			CHECK(new DVec3((float)2.0, v, -v).ToVec3RoundUp() == new Vec3((float)2.0, BitConverter.UInt32BitsToSingle(0x40000001) /* 0x1.000002p1f */, (float)(-2.0)));
			CHECK(new DVec3((float)2.0, v, -v).ToVec3RoundDown() == new Vec3((float)2.0, (float)2.0, -BitConverter.UInt32BitsToSingle(0x40000001) /* 0x1.000002p1f */));
		}

		{
			// Repeat with flush denormals to zero
			// PORT-TODO(destructor): FPFlushDenormals restores the floating point state when it is destroyed; this block needs Dispose() at its end
			FPFlushDenormals flush_denormals = new FPFlushDenormals();
			_ = flush_denormals;

			// Check rounding up and down (the value is loaded after the FP control word has been changed)
			double v = Volatile.Read(ref TestDVec3JustAbove2);
			CHECK(new DVec3((float)2.0, v, -v).ToVec3RoundUp() == new Vec3((float)2.0, BitConverter.UInt32BitsToSingle(0x40000001) /* 0x1.000002p1f */, (float)(-2.0)));
			CHECK(new DVec3((float)2.0, v, -v).ToVec3RoundDown() == new Vec3((float)2.0, (float)2.0, -BitConverter.UInt32BitsToSingle(0x40000001) /* 0x1.000002p1f */));
		}
	}

	[Fact]
	public void TestVec3MinMax()
	{
		DVec3 v1 = new DVec3(1, 5, 3);
		DVec3 v2 = new DVec3(4, 2, 6);

		CHECK(DVec3.sMin(v1, v2) == new DVec3(1, 2, 3));
		CHECK(DVec3.sMax(v1, v2) == new DVec3(4, 5, 6));
	}

	[Fact]
	public void TestDVec3Clamp()
	{
		DVec3 v1 = new DVec3(1, 2, 3);
		DVec3 v2 = new DVec3(4, 5, 6);
		DVec3 v = new DVec3(-1, 3, 7);

		CHECK(DVec3.sClamp(v, v1, v2) == new DVec3(1, 3, 6));
	}

	[Fact]
	public void TestDVec3Trues()
	{
		CHECK(new DVec3(DVec3.cFalse, DVec3.cFalse, DVec3.cFalse).GetTrues() == 0b0000);
		CHECK(new DVec3(DVec3.cTrue, DVec3.cFalse, DVec3.cFalse).GetTrues() == 0b0001);
		CHECK(new DVec3(DVec3.cFalse, DVec3.cTrue, DVec3.cFalse).GetTrues() == 0b0010);
		CHECK(new DVec3(DVec3.cTrue, DVec3.cTrue, DVec3.cFalse).GetTrues() == 0b0011);
		CHECK(new DVec3(DVec3.cFalse, DVec3.cFalse, DVec3.cTrue).GetTrues() == 0b0100);
		CHECK(new DVec3(DVec3.cTrue, DVec3.cFalse, DVec3.cTrue).GetTrues() == 0b0101);
		CHECK(new DVec3(DVec3.cFalse, DVec3.cTrue, DVec3.cTrue).GetTrues() == 0b0110);
		CHECK(new DVec3(DVec3.cTrue, DVec3.cTrue, DVec3.cTrue).GetTrues() == 0b0111);

		CHECK(!new DVec3(DVec3.cFalse, DVec3.cFalse, DVec3.cFalse).TestAnyTrue());
		CHECK(new DVec3(DVec3.cTrue, DVec3.cFalse, DVec3.cFalse).TestAnyTrue());
		CHECK(new DVec3(DVec3.cFalse, DVec3.cTrue, DVec3.cFalse).TestAnyTrue());
		CHECK(new DVec3(DVec3.cTrue, DVec3.cTrue, DVec3.cFalse).TestAnyTrue());
		CHECK(new DVec3(DVec3.cFalse, DVec3.cFalse, DVec3.cTrue).TestAnyTrue());
		CHECK(new DVec3(DVec3.cTrue, DVec3.cFalse, DVec3.cTrue).TestAnyTrue());
		CHECK(new DVec3(DVec3.cFalse, DVec3.cTrue, DVec3.cTrue).TestAnyTrue());
		CHECK(new DVec3(DVec3.cTrue, DVec3.cTrue, DVec3.cTrue).TestAnyTrue());

		CHECK(!new DVec3(DVec3.cFalse, DVec3.cFalse, DVec3.cFalse).TestAllTrue());
		CHECK(!new DVec3(DVec3.cTrue, DVec3.cFalse, DVec3.cFalse).TestAllTrue());
		CHECK(!new DVec3(DVec3.cFalse, DVec3.cTrue, DVec3.cFalse).TestAllTrue());
		CHECK(!new DVec3(DVec3.cTrue, DVec3.cTrue, DVec3.cFalse).TestAllTrue());
		CHECK(!new DVec3(DVec3.cFalse, DVec3.cFalse, DVec3.cTrue).TestAllTrue());
		CHECK(!new DVec3(DVec3.cTrue, DVec3.cFalse, DVec3.cTrue).TestAllTrue());
		CHECK(!new DVec3(DVec3.cFalse, DVec3.cTrue, DVec3.cTrue).TestAllTrue());
		CHECK(new DVec3(DVec3.cTrue, DVec3.cTrue, DVec3.cTrue).TestAllTrue());
	}

	[Fact]
	public void TestDVec3Comparisons()
	{
		CHECK(DVec3.sEquals(new DVec3(1, 2, 3), new DVec3(1, 4, 3)).GetTrues() == 0b101); // Can't directly check if equal to (true, false, true) because true = -NaN and -NaN != -NaN
		CHECK(DVec3.sLess(new DVec3(1, 2, 4), new DVec3(1, 4, 3)).GetTrues() == 0b010);
		CHECK(DVec3.sLessOrEqual(new DVec3(1, 2, 4), new DVec3(1, 4, 3)).GetTrues() == 0b011);
		CHECK(DVec3.sGreater(new DVec3(1, 2, 4), new DVec3(1, 4, 3)).GetTrues() == 0b100);
		CHECK(DVec3.sGreaterOrEqual(new DVec3(1, 2, 4), new DVec3(1, 4, 3)).GetTrues() == 0b101);
	}

	[Fact]
	public void TestDVec3FMA()
	{
		CHECK(DVec3.sFusedMultiplyAdd(new DVec3(1, 2, 3), new DVec3(4, 5, 6), new DVec3(7, 8, 9)) == new DVec3(1 * 4 + 7, 2 * 5 + 8, 3 * 6 + 9));
	}

	[Fact]
	public void TestDVec3Select()
	{
		// PORT-TODO(other): constexpr local; BitCast is not a C# constant expression, so this is a plain local
		double cTrue2 = BitCast<double>((uint64)1 << 63);
		// PORT-TODO(other): constexpr local; BitCast is not a C# constant expression, so this is a plain local
		double cFalse2 = BitCast<double>(~(uint64)0 >> 1);

		CHECK(DVec3.sSelect(new DVec3(1, 2, 3), new DVec3(4, 5, 6), new DVec3(DVec3.cTrue, DVec3.cFalse, DVec3.cTrue)) == new DVec3(4, 2, 6));
		CHECK(DVec3.sSelect(new DVec3(1, 2, 3), new DVec3(4, 5, 6), new DVec3(DVec3.cFalse, DVec3.cTrue, DVec3.cFalse)) == new DVec3(1, 5, 3));
		CHECK(DVec3.sSelect(new DVec3(1, 2, 3), new DVec3(4, 5, 6), new DVec3(cTrue2, cFalse2, cTrue2)) == new DVec3(4, 2, 6));
		CHECK(DVec3.sSelect(new DVec3(1, 2, 3), new DVec3(4, 5, 6), new DVec3(cFalse2, cTrue2, cFalse2)) == new DVec3(1, 5, 3));
	}

	[Fact]
	public void TestDVec3BitOps()
	{
		// Test all bit permutations
		DVec3 v1 = new DVec3(BitCast<double, uint64>(0b0011), BitCast<double, uint64>(0b00110), BitCast<double, uint64>(0b001100));
		DVec3 v2 = new DVec3(BitCast<double, uint64>(0b0101), BitCast<double, uint64>(0b01010), BitCast<double, uint64>(0b010100));

		CHECK(DVec3.sOr(v1, v2) == new DVec3(BitCast<double, uint64>(0b0111), BitCast<double, uint64>(0b01110), BitCast<double, uint64>(0b011100)));
		CHECK(DVec3.sXor(v1, v2) == new DVec3(BitCast<double, uint64>(0b0110), BitCast<double, uint64>(0b01100), BitCast<double, uint64>(0b011000)));
		CHECK(DVec3.sAnd(v1, v2) == new DVec3(BitCast<double, uint64>(0b0001), BitCast<double, uint64>(0b00010), BitCast<double, uint64>(0b000100)));
	}

	[Fact]
	public void TestDVec3Close()
	{
		CHECK(new DVec3(1, 2, 3).IsClose(new DVec3(1.001, 2.001, 3.001), 1.0e-4));
		CHECK(!new DVec3(1, 2, 3).IsClose(new DVec3(1.001, 2.001, 3.001), 1.0e-6));

		CHECK(new DVec3(1.001, 0, 0).IsNormalized(1.0e-2));
		CHECK(!new DVec3(0, 1.001, 0).IsNormalized(1.0e-4));

		CHECK(new DVec3(-1.0e-7, 1.0e-7, 1.0e-8).IsNearZero(1.0e-12));
		CHECK(!new DVec3(-1.0e-7, 1.0e-7, -1.0e-5).IsNearZero(1.0e-12));
	}

	[Fact]
	public void TestDVec3Operators()
	{
		CHECK(-new DVec3(1, 2, 3) == new DVec3(-1, -2, -3));

		DVec3 neg_zero = -DVec3.sZero();
		CHECK(neg_zero == DVec3.sZero());

		// When cross platform deterministic, we want to make sure that -0 is represented as 0
		CHECK(BitCast<uint64>(neg_zero.GetX()) == 0);
		CHECK(BitCast<uint64>(neg_zero.GetY()) == 0);
		CHECK(BitCast<uint64>(neg_zero.GetZ()) == 0);

		CHECK(new DVec3(1, 2, 3) + new Vec3(4, 5, 6) == new DVec3(5, 7, 9));
		CHECK(new DVec3(1, 2, 3) - new Vec3(6, 5, 4) == new DVec3(-5, -3, -1));

		CHECK(new DVec3(1, 2, 3) + new DVec3(4, 5, 6) == new DVec3(5, 7, 9));
		CHECK(new DVec3(1, 2, 3) - new DVec3(6, 5, 4) == new DVec3(-5, -3, -1));

		CHECK(new DVec3(1, 2, 3) * new DVec3(4, 5, 6) == new DVec3(4, 10, 18));
		CHECK(new DVec3(1, 2, 3) * 2 == new DVec3(2, 4, 6));
		CHECK(4 * new DVec3(1, 2, 3) == new DVec3(4, 8, 12));

		CHECK(new DVec3(1, 2, 3) / 2 == new DVec3(0.5, 1.0, 1.5));
		CHECK(new DVec3(1, 2, 3) / new DVec3(2, 8, 24) == new DVec3(0.5, 0.25, 0.125));

		DVec3 v = new DVec3(1, 2, 3);
		v *= new DVec3(4, 5, 6);
		CHECK(v == new DVec3(4, 10, 18));
		v *= 2;
		CHECK(v == new DVec3(8, 20, 36));
		v /= 2;
		CHECK(v == new DVec3(4, 10, 18));
		v += new DVec3(1, 2, 3);
		CHECK(v == new DVec3(5, 12, 21));
		v -= new DVec3(1, 2, 3);
		CHECK(v == new DVec3(4, 10, 18));
		v += new Vec3(1, 2, 3);
		CHECK(v == new DVec3(5, 12, 21));
		v -= new Vec3(1, 2, 3);
		CHECK(v == new DVec3(4, 10, 18));

		CHECK(new DVec3(2, 4, 8).Reciprocal() == new DVec3(0.5, 0.25, 0.125));
	}

	[Fact]
	public void TestDVec3Abs()
	{
		CHECK(new DVec3(1, -2, 3).Abs() == new DVec3(1, 2, 3));
		CHECK(new DVec3(-1, 2, -3).Abs() == new DVec3(1, 2, 3));
	}

	[Fact]
	public void TestDVec3Dot()
	{
		CHECK(new DVec3(2, 3, 4).Dot(new DVec3(5, 6, 7)) == (double)(2 * 5 + 3 * 6 + 4 * 7));
	}

	[Fact]
	public void TestDVec3Length()
	{
		CHECK(new DVec3(2, 3, 4).LengthSq() == (double)(4 + 9 + 16));
		CHECK(new DVec3(2, 3, 4).Length() == Sqrt((double)(4 + 9 + 16)));
	}

	[Fact]
	public void TestDVec3Sqrt()
	{
		CHECK(new DVec3(13, 15, 17).Sqrt() == new DVec3(Sqrt(13.0), Sqrt(15.0), Sqrt(17.0)));
	}

	[Fact]
	public void TestDVec3Equals()
	{
		CHECK_FALSE(new DVec3(13, 15, 17) == new DVec3(13, 15, 19));
		CHECK(new DVec3(13, 15, 17) == new DVec3(13, 15, 17));
		CHECK(new DVec3(13, 15, 17) != new DVec3(13, 15, 19));
	}

	[Fact]
	public void TestDVec3LoadStoreDouble3Unsafe()
	{
		Span<double> d4 = [1, 2, 3, 4];
		// PORT-TODO(cast): C pointer cast of a double array to a Double3 reference; no rule covers a struct reinterpretation of a buffer
		ref Double3 d3 = ref Unsafe.As<double, Double3>(ref d4[0]);
		DVec3 v = DVec3.sLoadDouble3Unsafe(d3);
		DVec3 v2 = new DVec3(1, 2, 3);
		CHECK(v == v2);

		Double3 d3_out = new Double3();
		new DVec3(1, 2, 3).StoreDouble3(d3_out);
		CHECK(d3 == d3_out);
	}

	[Fact]
	public void TestDVec3StoreDouble3EdgeCases()
	{
		// Negative, zero, and large values to stress SIMD lane handling
		{
			DVec3 v = new DVec3(-1.23456789, 0.0, 1.23456789e10);
			Double3 @out = new Double3();
			v.StoreDouble3(@out);
			CHECK(@out.x == v.GetX());
			CHECK(@out.y == v.GetY());
			CHECK(@out.z == v.GetZ());
		}

		// Negative zero can expose SIMD mask bugs
		{
			DVec3 v = new DVec3(-0.0, -0.0, -0.0);
			Double3 @out = new Double3();
			v.StoreDouble3(@out);
			CHECK(BitCast<uint64>(@out.x) == BitCast<uint64>(v.GetX()));
			CHECK(BitCast<uint64>(@out.y) == BitCast<uint64>(v.GetY()));
			CHECK(BitCast<uint64>(@out.z) == BitCast<uint64>(v.GetZ()));
		}
	}

	[Fact]
	public void TestDVec3Cross()
	{
		CHECK(new DVec3(1, 0, 0).Cross(new DVec3(0, 1, 0)) == new DVec3(0, 0, 1));
		CHECK(new DVec3(0, 1, 0).Cross(new DVec3(1, 0, 0)) == new DVec3(0, 0, -1));
		CHECK(new DVec3(0, 1, 0).Cross(new DVec3(0, 0, 1)) == new DVec3(1, 0, 0));
		CHECK(new DVec3(0, 0, 1).Cross(new DVec3(0, 1, 0)) == new DVec3(-1, 0, 0));
		CHECK(new DVec3(0, 0, 1).Cross(new DVec3(1, 0, 0)) == new DVec3(0, 1, 0));
		CHECK(new DVec3(1, 0, 0).Cross(new DVec3(0, 0, 1)) == new DVec3(0, -1, 0));
	}

	[Fact]
	public void TestDVec3Normalize()
	{
		CHECK(new DVec3(3, 2, 1).Normalized() == new DVec3(3, 2, 1) / Sqrt(9.0 + 4.0 + 1.0));
	}

	// volatile access of 'X' is subject to / volatile : <iso | ms> setting; consider using __iso_volatile_load / store intrinsic functions

	[Fact]
	public void TestDVec3Sign()
	{
		CHECK(new DVec3(1.2345, -6.7891, 0).GetSign() == new DVec3(1, -1, 1));
		CHECK(new DVec3(0, 2.3456, -7.8912).GetSign() == new DVec3(1, 1, -1));
		uint64 neg_zero_u64 = 0x8000000000000000ul; // -0.0
		double neg_zero = BitCast<double>(neg_zero_u64);
		CHECK(new DVec3(neg_zero, 0.0, neg_zero).GetSign() == new DVec3(-1, 1, -1));
		CHECK(new DVec3(1.0, -1.0, 1.0).GetSign() == new DVec3(1, -1, 1));
		uint64 denormal_u64 = 0x0000000000000001ul; // DBL_TRUE_MIN
		double denormal = BitCast<double>(denormal_u64);
		CHECK(new DVec3(denormal, -denormal, denormal).GetSign() == new DVec3(1, -1, 1));
		// PORT-TODO(other): numeric_limits<double>::infinity() has no brief entry; double.PositiveInfinity is used
		CHECK(new DVec3(double.PositiveInfinity, -double.PositiveInfinity, double.PositiveInfinity).GetSign() == new DVec3(1, -1, 1));
	}

	[Fact]
	public void TestDVec3ConvertToString()
	{
		DVec3 v = new DVec3(1, 2, 3);
		CHECK(ConvertToString(v) == "1, 2, 3");
	}
}
