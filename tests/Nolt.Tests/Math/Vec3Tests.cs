// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System;
using System.Runtime.CompilerServices;
using Nolt.Tests;

namespace Nolt;

public class Vec3Tests
{
	[Fact]
	public void TestVec3ConstructComponents()
	{
		Vec3 v = new Vec3(1, 2, 3);

		// Test component access
		CHECK(v.GetX() == 1);
		CHECK(v.GetY() == 2);
		CHECK(v.GetZ() == 3);

		// Test component access by [] operators
		CHECK(v[0] == 1);
		CHECK(v[1] == 2);
		CHECK(v[2] == 3);

		// Test == and != operators
		CHECK(v == new Vec3(1, 2, 3));
		CHECK(v != new Vec3(1, 2, 4));

		// Set the components
		v.SetComponent(0, 4);
		v.SetComponent(1, 5);
		v.SetComponent(2, 6);
		CHECK(v == new Vec3(4, 5, 6));

		// Set the components
		v.SetX(7);
		v.SetY(8);
		v.SetZ(9);
		CHECK(v == new Vec3(7, 8, 9));

		// Set all components
		v.Set(10, 11, 12);
		CHECK(v == new Vec3(10, 11, 12));
	}

	[Fact]
	public void TestVec3LoadStoreFloat3()
	{
		float[] f4 = { 1, 2, 3, 4 }; // Extra element since we read one too many in sLoadFloat3Unsafe
		ref Float3 f3 = ref Unsafe.As<float, Float3>(ref f4[0]);
		CHECK(new Vec3(f3) == new Vec3(1, 2, 3));
		CHECK(Vec3.sLoadFloat3Unsafe(f3) == new Vec3(1, 2, 3));

		Float3 f3_out = new Float3();
		new Vec3(1, 2, 3).StoreFloat3(out f3_out);
		CHECK(f3 == f3_out);
	}

	[Fact]
	public void TestVec3ConstructVec4()
	{
		Vec4 v4 = new Vec4(1, 2, 3, 4);
		CHECK(new Vec3(v4) == new Vec3(1, 2, 3));
	}

	[Fact]
	public void TestVec3Zero()
	{
		Vec3 v = Vec3.sZero();

		CHECK(v.GetX() == 0);
		CHECK(v.GetY() == 0);
		CHECK(v.GetZ() == 0);
	}

	[Fact]
	public void TestVec3NaN()
	{
		Vec3 v = Vec3.sNaN();

		CHECK(float.IsNaN(v.GetX()));
		CHECK(float.IsNaN(v.GetY()));
		CHECK(float.IsNaN(v.GetZ()));
		CHECK(v.IsNaN());

		v.SetComponent(0, 0);
		CHECK(v.IsNaN());
		v.SetComponent(1, 0);
		CHECK(v.IsNaN());
		v.SetComponent(2, 0);
		CHECK(!v.IsNaN());
	}

	[Fact]
	public void TestVec3Replicate()
	{
		CHECK(Vec3.sReplicate(2) == new Vec3(2, 2, 2));
	}

	[Fact]
	public void TestVec3MinMax()
	{
		Vec3 v1 = new Vec3(1, 5, 3);
		Vec3 v2 = new Vec3(4, 2, 6);
		Vec3 v3 = new Vec3(6, 4, 2);

		CHECK(Vec3.sMin(v1, v2) == new Vec3(1, 2, 3));
		CHECK(Vec3.sMax(v1, v2) == new Vec3(4, 5, 6));

		CHECK(v1.ReduceMin() == 1);
		CHECK(v1.ReduceMax() == 5);
		CHECK(v2.ReduceMin() == 2);
		CHECK(v2.ReduceMax() == 6);

		CHECK(v1.GetLowestComponentIndex() == 0);
		CHECK(v1.GetHighestComponentIndex() == 1);
		CHECK(v2.GetLowestComponentIndex() == 1);
		CHECK(v2.GetHighestComponentIndex() == 2);
		CHECK(v3.GetLowestComponentIndex() == 2);
		CHECK(v3.GetHighestComponentIndex() == 0);
	}

	[Fact]
	public void TestVec3Clamp()
	{
		Vec3 v1 = new Vec3(1, 2, 3);
		Vec3 v2 = new Vec3(4, 5, 6);
		Vec3 v = new Vec3(-1, 3, 7);

		CHECK(Vec3.sClamp(v, v1, v2) == new Vec3(1, 3, 6));
	}

	[Fact]
	public void TestVec3Comparisons()
	{
		CHECK(Vec3.sEquals(new Vec3(1, 2, 3), new Vec3(1, 4, 3)) == new UVec4(0xffffffffU, 0, 0xffffffffU, 0xffffffffU)); // W is always Z for comparisons
		CHECK(Vec3.sLess(new Vec3(1, 2, 4), new Vec3(1, 4, 3)) == new UVec4(0, 0xffffffffU, 0, 0));
		CHECK(Vec3.sLessOrEqual(new Vec3(1, 2, 4), new Vec3(1, 4, 3)) == new UVec4(0xffffffffU, 0xffffffffU, 0, 0));
		CHECK(Vec3.sGreater(new Vec3(1, 2, 4), new Vec3(1, 4, 3)) == new UVec4(0, 0, 0xffffffffU, 0xffffffffU));
		CHECK(Vec3.sGreaterOrEqual(new Vec3(1, 2, 4), new Vec3(1, 4, 3)) == new UVec4(0xffffffffU, 0, 0xffffffffU, 0xffffffffU));
	}

	[Fact]
	public void TestVec3FMA()
	{
		CHECK(Vec3.sFusedMultiplyAdd(new Vec3(1, 2, 3), new Vec3(4, 5, 6), new Vec3(7, 8, 9)) == new Vec3(1 * 4 + 7, 2 * 5 + 8, 3 * 6 + 9));
	}

	[Fact]
	public void TestVec3Select()
	{
		CHECK(Vec3.sSelect(new Vec3(1, 2, 3), new Vec3(4, 5, 6), new UVec4(0x80000000U, 0, 0x80000000U, 0)) == new Vec3(4, 2, 6));
		CHECK(Vec3.sSelect(new Vec3(1, 2, 3), new Vec3(4, 5, 6), new UVec4(0, 0x80000000U, 0, 0x80000000U)) == new Vec3(1, 5, 3));
		CHECK(Vec3.sSelect(new Vec3(1, 2, 3), new Vec3(4, 5, 6), new UVec4(0xffffffffU, 0x7fffffffU, 0xffffffffU, 0x7fffffffU)) == new Vec3(4, 2, 6));
		CHECK(Vec3.sSelect(new Vec3(1, 2, 3), new Vec3(4, 5, 6), new UVec4(0x7fffffffU, 0xffffffffU, 0x7fffffffU, 0xffffffffU)) == new Vec3(1, 5, 3));
	}

	[Fact]
	public void TestVec3BitOps()
	{
		// Test all bit permutations
		Vec3 v1 = new Vec3(new UVec4(0b0011, 0b00110, 0b001100, 0).ReinterpretAsFloat());
		Vec3 v2 = new Vec3(new UVec4(0b0101, 0b01010, 0b010100, 0).ReinterpretAsFloat());

		CHECK(Vec3.sOr(v1, v2) == new Vec3(new UVec4(0b0111, 0b01110, 0b011100, 0).ReinterpretAsFloat()));
		CHECK(Vec3.sXor(v1, v2) == new Vec3(new UVec4(0b0110, 0b01100, 0b011000, 0).ReinterpretAsFloat()));
		CHECK(Vec3.sAnd(v1, v2) == new Vec3(new UVec4(0b0001, 0b00010, 0b000100, 0).ReinterpretAsFloat()));
	}

	[Fact]
	public void TestVec3Close()
	{
		CHECK(new Vec3(1, 2, 3).IsClose(new Vec3(1.001f, 2.001f, 3.001f), 1.0e-4f));
		CHECK(!new Vec3(1, 2, 3).IsClose(new Vec3(1.001f, 2.001f, 3.001f), 1.0e-6f));

		CHECK(new Vec3(1.001f, 0, 0).IsNormalized(1.0e-2f));
		CHECK(!new Vec3(0, 1.001f, 0).IsNormalized(1.0e-4f));

		CHECK(new Vec3(-1.0e-7f, 1.0e-7f, 1.0e-8f).IsNearZero());
		CHECK(!new Vec3(-1.0e-7f, 1.0e-7f, -1.0e-5f).IsNearZero());
	}

	[Fact]
	public void TestVec3Operators()
	{
		CHECK(-new Vec3(1, 2, 3) == new Vec3(-1, -2, -3));

		Vec3 neg_zero = -Vec3.sZero();
		CHECK(neg_zero == Vec3.sZero());

#if JPH_CROSS_PLATFORM_DETERMINISTIC
		// When cross platform deterministic, we want to make sure that -0 is represented as 0
		UVec4 neg_zero_bin = neg_zero.ReinterpretAsInt();
		CHECK(neg_zero_bin.GetX() == 0);
		CHECK(neg_zero_bin.GetY() == 0);
		CHECK(neg_zero_bin.GetZ() == 0);
#endif

		CHECK(new Vec3(1, 2, 3) + new Vec3(4, 5, 6) == new Vec3(5, 7, 9));
		CHECK(new Vec3(1, 2, 3) - new Vec3(6, 5, 4) == new Vec3(-5, -3, -1));

		CHECK(new Vec3(1, 2, 3) * new Vec3(4, 5, 6) == new Vec3(4, 10, 18));
		CHECK(new Vec3(1, 2, 3) * 2 == new Vec3(2, 4, 6));
		CHECK(4 * new Vec3(1, 2, 3) == new Vec3(4, 8, 12));

		CHECK(new Vec3(1, 2, 3) / 2 == new Vec3(0.5f, 1.0f, 1.5f));
		CHECK(new Vec3(1, 2, 3) / new Vec3(2, 8, 24) == new Vec3(0.5f, 0.25f, 0.125f));

		Vec3 v = new Vec3(1, 2, 3);
		v *= new Vec3(4, 5, 6);
		CHECK(v == new Vec3(4, 10, 18));
		v *= 2;
		CHECK(v == new Vec3(8, 20, 36));
		v /= 2;
		CHECK(v == new Vec3(4, 10, 18));
		v += new Vec3(1, 2, 3);
		CHECK(v == new Vec3(5, 12, 21));
		v -= new Vec3(1, 2, 3);
		CHECK(v == new Vec3(4, 10, 18));

		CHECK(new Vec3(2, 4, 8).Reciprocal() == new Vec3(0.5f, 0.25f, 0.125f));
	}

	[Fact]
	public void TestVec3Swizzle()
	{
		Vec3 v = new Vec3(1, 2, 3);

		CHECK(v.SplatX() == Vec4.sReplicate(1));
		CHECK(v.SplatY() == Vec4.sReplicate(2));
		CHECK(v.SplatZ() == Vec4.sReplicate(3));

		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_X, SWIZZLE_X) == new Vec3(1, 1, 1));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_X, SWIZZLE_Y) == new Vec3(1, 1, 2));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_X, SWIZZLE_Z) == new Vec3(1, 1, 3));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Y, SWIZZLE_X) == new Vec3(1, 2, 1));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Y) == new Vec3(1, 2, 2));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Z) == new Vec3(1, 2, 3));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Z, SWIZZLE_X) == new Vec3(1, 3, 1));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Y) == new Vec3(1, 3, 2));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Z) == new Vec3(1, 3, 3));

		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_X) == new Vec3(2, 1, 1));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Y) == new Vec3(2, 1, 2));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Z) == new Vec3(2, 1, 3));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_X) == new Vec3(2, 2, 1));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Y) == new Vec3(2, 2, 2));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Z) == new Vec3(2, 2, 3));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X) == new Vec3(2, 3, 1));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Y) == new Vec3(2, 3, 2));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Z) == new Vec3(2, 3, 3));

		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_X) == new Vec3(3, 1, 1));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y) == new Vec3(3, 1, 2));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Z) == new Vec3(3, 1, 3));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X) == new Vec3(3, 2, 1));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Y) == new Vec3(3, 2, 2));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Z) == new Vec3(3, 2, 3));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_X) == new Vec3(3, 3, 1));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Y) == new Vec3(3, 3, 2));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Z) == new Vec3(3, 3, 3));
	}

	[Fact]
	public void TestVec3Abs()
	{
		CHECK(new Vec3(1, -2, 3).Abs() == new Vec3(1, 2, 3));
		CHECK(new Vec3(-1, 2, -3).Abs() == new Vec3(1, 2, 3));
	}

	[Fact]
	public void TestVec3ReduceSum()
	{
		CHECK(new Vec3(1, 10, 100).ReduceSum() == 111);
#if JPH_CROSS_PLATFORM_DETERMINISTIC
		// Test handling of -0.0f
		CHECK(BitCast<uint32, float>(new Vec3(-0.0f, -0.0f, -0.0f).ReduceSum()) == 0);
		CHECK(BitCast<uint32, float>(new Vec3(-0.0f, -0.0f, 0.0f).ReduceSum()) == 0);
		CHECK(BitCast<uint32, float>(new Vec3(-0.0f, 0.0f, -0.0f).ReduceSum()) == 0);
		CHECK(BitCast<uint32, float>(new Vec3(-0.0f, 0.0f, 0.0f).ReduceSum()) == 0);
		CHECK(BitCast<uint32, float>(new Vec3(0.0f, -0.0f, -0.0f).ReduceSum()) == 0);
		CHECK(BitCast<uint32, float>(new Vec3(0.0f, -0.0f, 0.0f).ReduceSum()) == 0);
		CHECK(BitCast<uint32, float>(new Vec3(0.0f, 0.0f, -0.0f).ReduceSum()) == 0);
		CHECK(BitCast<uint32, float>(new Vec3(0.0f, 0.0f, 0.0f).ReduceSum()) == 0);
#endif
	}

	[Fact]
	public void TestVec3Dot()
	{
		CHECK(new Vec3(1, 2, 3).Dot(new Vec3(4, 5, 6)) == (float)(1 * 4 + 2 * 5 + 3 * 6));
		CHECK(new Vec3(1, 2, 3).DotV(new Vec3(4, 5, 6)) == Vec3.sReplicate(1 * 4 + 2 * 5 + 3 * 6));
		CHECK(new Vec3(1, 2, 3).DotV4(new Vec3(4, 5, 6)) == Vec4.sReplicate(1 * 4 + 2 * 5 + 3 * 6));
#if JPH_CROSS_PLATFORM_DETERMINISTIC
		// Test handling of -0.0f
		CHECK(BitCast<uint32, float>(new Vec3(-0.0f, -0.0f, -0.0f).Dot(Vec3.sReplicate(1.0f))) == 0);
		CHECK(BitCast<uint32, float>(new Vec3(-0.0f, -0.0f, 0.0f).Dot(Vec3.sReplicate(1.0f))) == 0);
		CHECK(BitCast<uint32, float>(new Vec3(-0.0f, 0.0f, -0.0f).Dot(Vec3.sReplicate(1.0f))) == 0);
		CHECK(BitCast<uint32, float>(new Vec3(-0.0f, 0.0f, 0.0f).Dot(Vec3.sReplicate(1.0f))) == 0);
		CHECK(BitCast<uint32, float>(new Vec3(0.0f, -0.0f, -0.0f).Dot(Vec3.sReplicate(1.0f))) == 0);
		CHECK(BitCast<uint32, float>(new Vec3(0.0f, -0.0f, 0.0f).Dot(Vec3.sReplicate(1.0f))) == 0);
		CHECK(BitCast<uint32, float>(new Vec3(0.0f, 0.0f, -0.0f).Dot(Vec3.sReplicate(1.0f))) == 0);
		CHECK(BitCast<uint32, float>(new Vec3(0.0f, 0.0f, 0.0f).Dot(Vec3.sReplicate(1.0f))) == 0);
#endif
	}

	[Fact]
	public void TestVec3Length()
	{
		CHECK(new Vec3(1, 2, 3).LengthSq() == (float)(1 + 4 + 9));
		CHECK(new Vec3(1, 2, 3).Length() == Sqrt((float)(1 + 4 + 9)));
	}

	[Fact]
	public void TestVec3Sqrt()
	{
		CHECK_APPROX_EQUAL(new Vec3(13, 15, 17).Sqrt(), new Vec3(Sqrt(13.0f), Sqrt(15.0f), Sqrt(17.0f)));
	}

	[Fact]
	public void TestVec3Cross()
	{
		CHECK(new Vec3(1, 0, 0).Cross(new Vec3(0, 1, 0)) == new Vec3(0, 0, 1));
		CHECK(new Vec3(0, 1, 0).Cross(new Vec3(1, 0, 0)) == new Vec3(0, 0, -1));
		CHECK(new Vec3(0, 1, 0).Cross(new Vec3(0, 0, 1)) == new Vec3(1, 0, 0));
		CHECK(new Vec3(0, 0, 1).Cross(new Vec3(0, 1, 0)) == new Vec3(-1, 0, 0));
		CHECK(new Vec3(0, 0, 1).Cross(new Vec3(1, 0, 0)) == new Vec3(0, 1, 0));
		CHECK(new Vec3(1, 0, 0).Cross(new Vec3(0, 0, 1)) == new Vec3(0, -1, 0));
	}

	[Fact]
	public void TestVec3Normalize()
	{
		CHECK(new Vec3(3, 2, 1).Normalized() == new Vec3(3, 2, 1) / Sqrt(9.0f + 4.0f + 1.0f));
		CHECK(new Vec3(3, 2, 1).NormalizedOr(new Vec3(1, 2, 3)) == new Vec3(3, 2, 1) / Sqrt(9.0f + 4.0f + 1.0f));
		CHECK(Vec3.sZero().NormalizedOr(new Vec3(1, 2, 3)) == new Vec3(1, 2, 3));
		CHECK(new Vec3(0.999f * Sqrt(FLT_MIN), 0, 0).NormalizedOr(new Vec3(1, 2, 3)) == new Vec3(1, 2, 3)); // A vector that has a squared length that is denormal should also be treated as zero
		CHECK_APPROX_EQUAL(new Vec3(1.001f * Sqrt(FLT_MIN), 0, 0).NormalizedOr(new Vec3(1, 2, 3)), new Vec3(1, 0, 0)); // A value that is just above being denormal should work normally
	}

	[Fact]
	public void TestVec3Cast()
	{
		CHECK(UVec4.sEquals(new Vec3(1, 2, 3).ToInt(), new UVec4(1, 2, 3, 0)).TestAllXYZTrue());
		CHECK(UVec4.sEquals(new Vec3(1, 2, 3).ReinterpretAsInt(), new UVec4(0x3f800000U, 0x40000000U, 0x40400000U, 0)).TestAllXYZTrue());
	}

	[Fact]
	public void TestVec3NormalizedPerpendicular()
	{
		var random = new UnitTestRandom();
		var one_to_ten = new UniformRealDistribution<float>(1.0f, 10.0f);
		for (int i = 0; i < 100; ++i)
		{
			Vec3 v = Vec3.sRandom(random);
			CHECK(v.IsNormalized());
			v *= one_to_ten.Invoke(random);

			Vec3 p = v.GetNormalizedPerpendicular();

			CHECK(p.IsNormalized());
			CHECK(Math.Abs(v.Dot(p)) < 1.0e-6f);
		}

#if JPH_CROSS_PLATFORM_DETERMINISTIC
		// Check treatment of -0.0f
		CHECK(UVec4.sEquals(new Vec3(0.0f, 0.0f, 2.0f).GetNormalizedPerpendicular().ReinterpretAsInt(), new Vec3(0.0f, 1.0f, 0.0f).ReinterpretAsInt()).TestAllXYZTrue());
		CHECK(UVec4.sEquals(new Vec3(0.0f, -0.0f, 2.0f).GetNormalizedPerpendicular().ReinterpretAsInt(), new Vec3(0.0f, 1.0f, 0.0f).ReinterpretAsInt()).TestAllXYZTrue());
		CHECK(UVec4.sEquals(new Vec3(-0.0f, 0.0f, 2.0f).GetNormalizedPerpendicular().ReinterpretAsInt(), new Vec3(0.0f, 1.0f, 0.0f).ReinterpretAsInt()).TestAllXYZTrue());
		CHECK(UVec4.sEquals(new Vec3(-0.0f, -0.0f, 2.0f).GetNormalizedPerpendicular().ReinterpretAsInt(), new Vec3(0.0f, 1.0f, 0.0f).ReinterpretAsInt()).TestAllXYZTrue());
		CHECK(UVec4.sEquals(new Vec3(0.0f, 2.0f, 0.0f).GetNormalizedPerpendicular().ReinterpretAsInt(), new Vec3(0.0f, 0.0f, -1.0f).ReinterpretAsInt()).TestAllXYZTrue());
		CHECK(UVec4.sEquals(new Vec3(0.0f, 2.0f, -0.0f).GetNormalizedPerpendicular().ReinterpretAsInt(), new Vec3(0.0f, -0.0f, -1.0f).ReinterpretAsInt()).TestAllXYZTrue());
		CHECK(UVec4.sEquals(new Vec3(-0.0f, 2.0f, 0.0f).GetNormalizedPerpendicular().ReinterpretAsInt(), new Vec3(0.0f, 0.0f, -1.0f).ReinterpretAsInt()).TestAllXYZTrue());
		CHECK(UVec4.sEquals(new Vec3(-0.0f, 2.0f, -0.0f).GetNormalizedPerpendicular().ReinterpretAsInt(), new Vec3(0.0f, -0.0f, -1.0f).ReinterpretAsInt()).TestAllXYZTrue());
		CHECK(UVec4.sEquals(new Vec3(2.0f, 0.0f, 0.0f).GetNormalizedPerpendicular().ReinterpretAsInt(), new Vec3(0.0f, 0.0f, -1.0f).ReinterpretAsInt()).TestAllXYZTrue());
		CHECK(UVec4.sEquals(new Vec3(2.0f, 0.0f, -0.0f).GetNormalizedPerpendicular().ReinterpretAsInt(), new Vec3(-0.0f, 0.0f, -1.0f).ReinterpretAsInt()).TestAllXYZTrue());
		CHECK(UVec4.sEquals(new Vec3(2.0f, -0.0f, 0.0f).GetNormalizedPerpendicular().ReinterpretAsInt(), new Vec3(0.0f, 0.0f, -1.0f).ReinterpretAsInt()).TestAllXYZTrue());
		CHECK(UVec4.sEquals(new Vec3(2.0f, -0.0f, -0.0f).GetNormalizedPerpendicular().ReinterpretAsInt(), new Vec3(-0.0f, 0.0f, -1.0f).ReinterpretAsInt()).TestAllXYZTrue());
#endif
	}

	// The volatile access warning suppression (JPH_SUPPRESS_WARNING_PUSH / POP, JPH_MSVC_SUPPRESS_WARNING(4746)) is deleted
	[Fact]
	public void TestVec3Sign()
	{
		CHECK(new Vec3(1.2345f, -6.7891f, 0).GetSign() == new Vec3(1, -1, 1));
		CHECK(new Vec3(0, 2.3456f, -7.8912f).GetSign() == new Vec3(1, 1, -1));
		uint32 neg_zero_u32 = 0x80000000u; // -0.0f
		float neg_zero = BitCast<float, uint32>(neg_zero_u32);
		CHECK(new Vec3(neg_zero, 0.0f, neg_zero).GetSign() == new Vec3(-1, 1, -1));
		CHECK(new Vec3(1.0f, -1.0f, 1.0f).GetSign() == new Vec3(1, -1, 1));
		uint32 pos_zero_u32 = 0x00000001u; // FLT_TRUE_MIN
		float denormal = BitCast<float, uint32>(pos_zero_u32);
		CHECK(new Vec3(denormal, -denormal, denormal).GetSign() == new Vec3(1, -1, 1));
		CHECK(new Vec3(float.PositiveInfinity, -float.PositiveInfinity, float.PositiveInfinity).GetSign() == new Vec3(1, -1, 1));
	}

	[Fact]
	public void TestVec3FlipSign()
	{
		Vec3 v = new Vec3(1, 2, 3);
		CHECK(v.FlipSign(-1, 1, 1) == new Vec3(-1, 2, 3));
		CHECK(v.FlipSign(1, -1, 1) == new Vec3(1, -2, 3));
		CHECK(v.FlipSign(1, 1, -1) == new Vec3(1, 2, -3));
	}


	[Fact]
	public void TestVec3ConvertToString()
	{
		Vec3 v = new Vec3(1, 2, 3);
		CHECK(ConvertToString(v) == "1, 2, 3");
	}

	[Fact]
	public void TestVec3CompressUnitVector()
	{
		// We want these to be preserved exactly
		CHECK(Vec3.sDecompressUnitVector(Vec3.sAxisX().CompressUnitVector()) == Vec3.sAxisX());
		CHECK(Vec3.sDecompressUnitVector(Vec3.sAxisY().CompressUnitVector()) == Vec3.sAxisY());
		CHECK(Vec3.sDecompressUnitVector(Vec3.sAxisZ().CompressUnitVector()) == Vec3.sAxisZ());
		CHECK(Vec3.sDecompressUnitVector((-Vec3.sAxisX()).CompressUnitVector()) == -Vec3.sAxisX());
		CHECK(Vec3.sDecompressUnitVector((-Vec3.sAxisY()).CompressUnitVector()) == -Vec3.sAxisY());
		CHECK(Vec3.sDecompressUnitVector((-Vec3.sAxisZ()).CompressUnitVector()) == -Vec3.sAxisZ());

		var random = new UnitTestRandom();
		for (int i = 0; i < 1000; ++i)
		{
			Vec3 v = Vec3.sRandom(random);
			uint32 compressed = v.CompressUnitVector();
			Vec3 decompressed = Vec3.sDecompressUnitVector(compressed);
			float diff = (decompressed - v).Length();
			CHECK(diff < 1.0e-4f);
		}
	}

	[Fact]
	public void TestDifferenceOfProducts()
	{
		Vec3 a = new Vec3(33962.035f, 33962.0351f, 33962.0352f), b = new Vec3(-30438.8f, -30438.801f, -30438.802f), c = new Vec3(41563.4f, 41563.401f, 41563.402f), d = new Vec3(-24871.969f, -24871.970f, -24871.971f);
		Vec3 result = Vec3.sDifferenceOfProducts(a, b, c, d);
		DVec3 expected = new DVec3(a) * new DVec3(b) - new DVec3(c) * new DVec3(d);
		CHECK(expected == new DVec3(-75.165603637695312, 103.16904449462891, 36.836944580078125));
#if JPH_USE_FMADD
		CHECK(result == new Vec3((float)expected.GetX(), (float)expected.GetY(), (float)expected.GetZ()));
#else
		CHECK(result == new Vec3(-128.0f, 64.0f, 0.0f)); // The products are in the order of 10^9, so the subtraction causes a large loss of precision and we get a very different result. This is expected when fused multiply add instructions are not available.
#endif
	}
}
