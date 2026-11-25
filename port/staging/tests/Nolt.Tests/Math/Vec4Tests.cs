// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class Vec4Tests
{
	[Fact]
	public void TestVec4Construct()
	{
		Vec4 v = new Vec4(1, 2, 3, 4);

		// Test component access
		CHECK(v.GetX() == 1);
		CHECK(v.GetY() == 2);
		CHECK(v.GetZ() == 3);
		CHECK(v.GetW() == 4);

		// Test component access by [] operators
		CHECK(v[0] == 1);
		CHECK(v[1] == 2);
		CHECK(v[2] == 3);
		CHECK(v[3] == 4);

		// Test == and != operators
		CHECK(v == new Vec4(1, 2, 3, 4));
		CHECK(v != new Vec4(1, 2, 4, 3));
	}

	[Fact]
	public void TestVec4LoadStoreFloat4()
	{
		Float4 f4 = new Float4(1, 2, 3, 4);
		CHECK(Vec4.sLoadFloat4(f4) == new Vec4(1, 2, 3, 4));
		CHECK(Vec4.sLoadFloat4Aligned(f4) == new Vec4(1, 2, 3, 4));

		Float4 f4_out;
		new Vec4(1, 2, 3, 4).StoreFloat4(f4_out);
		CHECK(f4_out[0] == 1);
		CHECK(f4_out[1] == 2);
		CHECK(f4_out[2] == 3);
		CHECK(f4_out[3] == 4);

		Span<float> sf = [0, 0, 1, 0, 0, 0, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 3, 0, 4, 0];
		CHECK(Vec4.sGatherFloat4(sf, new UVec4(1, 3, 8, 9), 2 * 4) == new Vec4(1, 2, 3, 4));
	}

	[Fact]
	public void TestVec4ConstructVec3()
	{
		Vec3 v3 = new Vec3(1, 2, 3);
		CHECK(new Vec4(v3, 4) == new Vec4(1, 2, 3, 4));
	}

	[Fact]
	public void TestVec4Zero()
	{
		Vec4 v = Vec4.sZero();

		CHECK(v.GetX() == 0);
		CHECK(v.GetY() == 0);
		CHECK(v.GetZ() == 0);
		CHECK(v.GetW() == 0);
	}

	[Fact]
	public void TestVec4NaN()
	{
		Vec4 v = Vec4.sNaN();

		CHECK(float.IsNaN(v.GetX()));
		CHECK(float.IsNaN(v.GetY()));
		CHECK(float.IsNaN(v.GetZ()));
		CHECK(float.IsNaN(v.GetW()));
		CHECK(v.IsNaN());

		v.SetX(0);
		CHECK(v.IsNaN());
		v.SetY(0);
		CHECK(v.IsNaN());
		v.SetZ(0);
		CHECK(v.IsNaN());
		v.SetW(0);
		CHECK(!v.IsNaN());
	}

	[Fact]
	public void TestVec4Replicate()
	{
		CHECK(Vec4.sReplicate(2) == new Vec4(2, 2, 2, 2));
	}

	[Fact]
	public void TestVec4MinMax()
	{
		Vec4 v1 = new Vec4(1, 6, 3, 8);
		Vec4 v2 = new Vec4(5, 2, 7, 4);
		Vec4 v3 = new Vec4(5, 7, 2, 4);
		Vec4 v4 = new Vec4(7, 5, 4, 2);

		CHECK(Vec4.sMin(v1, v2) == new Vec4(1, 2, 3, 4));
		CHECK(Vec4.sMax(v1, v2) == new Vec4(5, 6, 7, 8));

		CHECK(v1.ReduceMin() == 1);
		CHECK(v1.ReduceMax() == 8);
		CHECK(v2.ReduceMin() == 2);
		CHECK(v2.ReduceMax() == 7);

		CHECK(v1.GetLowestComponentIndex() == 0);
		CHECK(v1.GetHighestComponentIndex() == 3);
		CHECK(v2.GetLowestComponentIndex() == 1);
		CHECK(v2.GetHighestComponentIndex() == 2);
		CHECK(v3.GetLowestComponentIndex() == 2);
		CHECK(v3.GetHighestComponentIndex() == 1);
		CHECK(v4.GetLowestComponentIndex() == 3);
		CHECK(v4.GetHighestComponentIndex() == 0);
	}

	[Fact]
	public void TestVec4ReduceSum()
	{
		Vec4 v1 = new Vec4(1, 6, 3, 8);
		Vec4 v2 = new Vec4(-5, 2, -7, 4);

		CHECK(v1.ReduceSum() == 1 + 6 + 3 + 8);
		CHECK(v2.ReduceSum() == -5 + 2 - 7 + 4);
		// Test handling of -0.0f
		CHECK(BitCast<uint32>(new Vec4(-0.0f, -0.0f, -0.0f, -0.0f).ReduceSum()) == 0x80000000u);
		CHECK(BitCast<uint32>(new Vec4(-0.0f, -0.0f, -0.0f, 0.0f).ReduceSum()) == 0);
		CHECK(BitCast<uint32>(new Vec4(-0.0f, -0.0f, 0.0f, -0.0f).ReduceSum()) == 0);
		CHECK(BitCast<uint32>(new Vec4(-0.0f, -0.0f, 0.0f, 0.0f).ReduceSum()) == 0);
		CHECK(BitCast<uint32>(new Vec4(-0.0f, 0.0f, -0.0f, -0.0f).ReduceSum()) == 0);
		CHECK(BitCast<uint32>(new Vec4(-0.0f, 0.0f, -0.0f, 0.0f).ReduceSum()) == 0);
		CHECK(BitCast<uint32>(new Vec4(-0.0f, 0.0f, 0.0f, -0.0f).ReduceSum()) == 0);
		CHECK(BitCast<uint32>(new Vec4(-0.0f, 0.0f, 0.0f, 0.0f).ReduceSum()) == 0);
		CHECK(BitCast<uint32>(new Vec4(0.0f, -0.0f, -0.0f, -0.0f).ReduceSum()) == 0);
		CHECK(BitCast<uint32>(new Vec4(0.0f, -0.0f, -0.0f, 0.0f).ReduceSum()) == 0);
		CHECK(BitCast<uint32>(new Vec4(0.0f, -0.0f, 0.0f, -0.0f).ReduceSum()) == 0);
		CHECK(BitCast<uint32>(new Vec4(0.0f, -0.0f, 0.0f, 0.0f).ReduceSum()) == 0);
		CHECK(BitCast<uint32>(new Vec4(0.0f, 0.0f, -0.0f, -0.0f).ReduceSum()) == 0);
		CHECK(BitCast<uint32>(new Vec4(0.0f, 0.0f, -0.0f, 0.0f).ReduceSum()) == 0);
		CHECK(BitCast<uint32>(new Vec4(0.0f, 0.0f, 0.0f, -0.0f).ReduceSum()) == 0);
		CHECK(BitCast<uint32>(new Vec4(0.0f, 0.0f, 0.0f, 0.0f).ReduceSum()) == 0);
	}

	[Fact]
	public void TestVec4Clamp()
	{
		Vec4 v1 = new Vec4(1, 2, 3, 4);
		Vec4 v2 = new Vec4(5, 6, 7, 8);
		Vec4 v = new Vec4(-1, 3, 9, -11);

		CHECK(Vec4.sClamp(v, v1, v2) == new Vec4(1, 3, 7, 4));
	}

	[Fact]
	public void TestVec4Comparisons()
	{
		CHECK(Vec4.sEquals(new Vec4(1, 2, 3, 4), new Vec4(2, 1, 3, 4)) == new UVec4(0, 0, 0xffffffffU, 0xffffffffU));
		CHECK(Vec4.sLess(new Vec4(1, 2, 3, 4), new Vec4(2, 1, 3, 4)) == new UVec4(0xffffffffU, 0, 0, 0));
		CHECK(Vec4.sLessOrEqual(new Vec4(1, 2, 3, 4), new Vec4(2, 1, 3, 4)) == new UVec4(0xffffffffU, 0, 0xffffffffU, 0xffffffffU));
		CHECK(Vec4.sGreater(new Vec4(1, 2, 3, 4), new Vec4(2, 1, 3, 4)) == new UVec4(0, 0xffffffffU, 0, 0));
		CHECK(Vec4.sGreaterOrEqual(new Vec4(1, 2, 3, 4), new Vec4(2, 1, 3, 4)) == new UVec4(0, 0xffffffffU, 0xffffffffU, 0xffffffffU));
	}

	[Fact]
	public void TestVec4FMA()
	{
		CHECK(Vec4.sFusedMultiplyAdd(new Vec4(1, 2, 3, 4), new Vec4(5, 6, 7, 8), new Vec4(9, 10, 11, 12)) == new Vec4(1 * 5 + 9, 2 * 6 + 10, 3 * 7 + 11, 4 * 8 + 12));
	}

	[Fact]
	public void TestVec4Select()
	{
		CHECK(Vec4.sSelect(new Vec4(1, 2, 3, 4), new Vec4(5, 6, 7, 8), new UVec4(0x80000000U, 0, 0x80000000U, 0)) == new Vec4(5, 2, 7, 4));
		CHECK(Vec4.sSelect(new Vec4(1, 2, 3, 4), new Vec4(5, 6, 7, 8), new UVec4(0, 0x80000000U, 0, 0x80000000U)) == new Vec4(1, 6, 3, 8));
		CHECK(Vec4.sSelect(new Vec4(1, 2, 3, 4), new Vec4(5, 6, 7, 8), new UVec4(0xffffffffU, 0x7fffffffU, 0xffffffffU, 0x7fffffffU)) == new Vec4(5, 2, 7, 4));
		CHECK(Vec4.sSelect(new Vec4(1, 2, 3, 4), new Vec4(5, 6, 7, 8), new UVec4(0x7fffffffU, 0xffffffffU, 0x7fffffffU, 0xffffffffU)) == new Vec4(1, 6, 3, 8));
	}

	[Fact]
	public void TestVec4BitOps()
	{
		// Test all bit permutations
		Vec4 v1 = new Vec4(new UVec4(0b0011, 0b00110, 0b001100, 0b0011000).ReinterpretAsFloat());
		Vec4 v2 = new Vec4(new UVec4(0b0101, 0b01010, 0b010100, 0b0101000).ReinterpretAsFloat());

		CHECK(Vec4.sOr(v1, v2) == new Vec4(new UVec4(0b0111, 0b01110, 0b011100, 0b0111000).ReinterpretAsFloat()));
		CHECK(Vec4.sXor(v1, v2) == new Vec4(new UVec4(0b0110, 0b01100, 0b011000, 0b0110000).ReinterpretAsFloat()));
		CHECK(Vec4.sAnd(v1, v2) == new Vec4(new UVec4(0b0001, 0b00010, 0b000100, 0b0001000).ReinterpretAsFloat()));
	}

	[Fact]
	public void TestVec4Close()
	{
		CHECK(new Vec4(1, 2, 3, 4).IsClose(new Vec4(1.001f, 2.001f, 3.001f, 4.001f), 1.0e-4f));
		CHECK(!new Vec4(1, 2, 3, 4).IsClose(new Vec4(1.001f, 2.001f, 3.001f, 4.001f), 1.0e-6f));

		CHECK(new Vec4(1.001f, 0, 0, 0).IsNormalized(1.0e-2f));
		CHECK(!new Vec4(0, 1.001f, 0, 0).IsNormalized(1.0e-4f));

		CHECK(new Vec4(-1.0e-7f, 1.0e-7f, 1.0e-8f, -1.0e-8f).IsNearZero());
		CHECK(!new Vec4(-1.0e-7f, 1.0e-7f, -1.0e-5f, 1.0e-5f).IsNearZero());
	}

	[Fact]
	public void TestVec4Operators()
	{
		CHECK(-new Vec4(1, 2, 3, 4) == new Vec4(-1, -2, -3, -4));

		Vec4 neg_zero = -Vec4.sZero();
		CHECK(neg_zero == Vec4.sZero());

		// When cross platform deterministic, we want to make sure that -0 is represented as 0
		UVec4 neg_zero_bin = neg_zero.ReinterpretAsInt();
		CHECK(neg_zero_bin.GetX() == 0);
		CHECK(neg_zero_bin.GetY() == 0);
		CHECK(neg_zero_bin.GetZ() == 0);
		CHECK(neg_zero_bin.GetW() == 0);

		CHECK(new Vec4(1, 2, 3, 4) + new Vec4(5, 6, 7, 8) == new Vec4(6, 8, 10, 12));
		CHECK(new Vec4(1, 2, 3, 4) - new Vec4(8, 7, 6, 5) == new Vec4(-7, -5, -3, -1));

		CHECK(new Vec4(1, 2, 3, 4) * new Vec4(5, 6, 7, 8) == new Vec4(5, 12, 21, 32));
		CHECK(new Vec4(1, 2, 3, 4) * 2 == new Vec4(2, 4, 6, 8));
		CHECK(4 * new Vec4(1, 2, 3, 4) == new Vec4(4, 8, 12, 16));

		CHECK(new Vec4(1, 2, 3, 4) / 2 == new Vec4(0.5f, 1.0f, 1.5f, 2.0f));
		CHECK(new Vec4(1, 2, 3, 4) / new Vec4(2, 8, 24, 64) == new Vec4(0.5f, 0.25f, 0.125f, 0.0625f));

		Vec4 v = new Vec4(1, 2, 3, 4);
		v *= new Vec4(5, 6, 7, 8);
		CHECK(v == new Vec4(5, 12, 21, 32));
		v *= 2;
		CHECK(v == new Vec4(10, 24, 42, 64));
		v /= 2;
		CHECK(v == new Vec4(5, 12, 21, 32));
		v += new Vec4(1, 2, 3, 4);
		CHECK(v == new Vec4(6, 14, 24, 36));

		CHECK(new Vec4(2, 4, 8, 16).Reciprocal() == new Vec4(0.5f, 0.25f, 0.125f, 0.0625f));
	}

	[Fact]
	public void TestVec4Swizzle()
	{
		Vec4 v = new Vec4(1, 2, 3, 4);

		CHECK(v.SplatX() == Vec4.sReplicate(1));
		CHECK(v.SplatY() == Vec4.sReplicate(2));
		CHECK(v.SplatZ() == Vec4.sReplicate(3));
		CHECK(v.SplatW() == Vec4.sReplicate(4));

		CHECK(v.SplatX3() == Vec3.sReplicate(1));
		CHECK(v.SplatY3() == Vec3.sReplicate(2));
		CHECK(v.SplatZ3() == Vec3.sReplicate(3));
		CHECK(v.SplatW3() == Vec3.sReplicate(4));

		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_X, SWIZZLE_X, SWIZZLE_X) == new Vec4(1, 1, 1, 1));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_X, SWIZZLE_X, SWIZZLE_Y) == new Vec4(1, 1, 1, 2));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_X, SWIZZLE_X, SWIZZLE_Z) == new Vec4(1, 1, 1, 3));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_X, SWIZZLE_X, SWIZZLE_W) == new Vec4(1, 1, 1, 4));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_X) == new Vec4(1, 1, 2, 1));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Y) == new Vec4(1, 1, 2, 2));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Z) == new Vec4(1, 1, 2, 3));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_W) == new Vec4(1, 1, 2, 4));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_X, SWIZZLE_Z, SWIZZLE_X) == new Vec4(1, 1, 3, 1));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Y) == new Vec4(1, 1, 3, 2));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Z) == new Vec4(1, 1, 3, 3));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_X, SWIZZLE_Z, SWIZZLE_W) == new Vec4(1, 1, 3, 4));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_X, SWIZZLE_W, SWIZZLE_X) == new Vec4(1, 1, 4, 1));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_X, SWIZZLE_W, SWIZZLE_Y) == new Vec4(1, 1, 4, 2));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_X, SWIZZLE_W, SWIZZLE_Z) == new Vec4(1, 1, 4, 3));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_X, SWIZZLE_W, SWIZZLE_W) == new Vec4(1, 1, 4, 4));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_X) == new Vec4(1, 2, 1, 1));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Y) == new Vec4(1, 2, 1, 2));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Z) == new Vec4(1, 2, 1, 3));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W) == new Vec4(1, 2, 1, 4));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_X) == new Vec4(1, 2, 2, 1));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Y) == new Vec4(1, 2, 2, 2));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Z) == new Vec4(1, 2, 2, 3));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_W) == new Vec4(1, 2, 2, 4));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X) == new Vec4(1, 2, 3, 1));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Y) == new Vec4(1, 2, 3, 2));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Z) == new Vec4(1, 2, 3, 3));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_W) == new Vec4(1, 2, 3, 4));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_X) == new Vec4(1, 2, 4, 1));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Y) == new Vec4(1, 2, 4, 2));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Z) == new Vec4(1, 2, 4, 3));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_W) == new Vec4(1, 2, 4, 4));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_X) == new Vec4(1, 3, 1, 1));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y) == new Vec4(1, 3, 1, 2));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Z) == new Vec4(1, 3, 1, 3));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_W) == new Vec4(1, 3, 1, 4));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X) == new Vec4(1, 3, 2, 1));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Y) == new Vec4(1, 3, 2, 2));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Z) == new Vec4(1, 3, 2, 3));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_W) == new Vec4(1, 3, 2, 4));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_X) == new Vec4(1, 3, 3, 1));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Y) == new Vec4(1, 3, 3, 2));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Z) == new Vec4(1, 3, 3, 3));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_W) == new Vec4(1, 3, 3, 4));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_X) == new Vec4(1, 3, 4, 1));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Y) == new Vec4(1, 3, 4, 2));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Z) == new Vec4(1, 3, 4, 3));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_W) == new Vec4(1, 3, 4, 4));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_W, SWIZZLE_X, SWIZZLE_X) == new Vec4(1, 4, 1, 1));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_W, SWIZZLE_X, SWIZZLE_Y) == new Vec4(1, 4, 1, 2));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_W, SWIZZLE_X, SWIZZLE_Z) == new Vec4(1, 4, 1, 3));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_W, SWIZZLE_X, SWIZZLE_W) == new Vec4(1, 4, 1, 4));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_X) == new Vec4(1, 4, 2, 1));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Y) == new Vec4(1, 4, 2, 2));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Z) == new Vec4(1, 4, 2, 3));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_W) == new Vec4(1, 4, 2, 4));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_X) == new Vec4(1, 4, 3, 1));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Y) == new Vec4(1, 4, 3, 2));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Z) == new Vec4(1, 4, 3, 3));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_W) == new Vec4(1, 4, 3, 4));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_W, SWIZZLE_W, SWIZZLE_X) == new Vec4(1, 4, 4, 1));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_W, SWIZZLE_W, SWIZZLE_Y) == new Vec4(1, 4, 4, 2));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_W, SWIZZLE_W, SWIZZLE_Z) == new Vec4(1, 4, 4, 3));
		CHECK(v.Swizzle(SWIZZLE_X, SWIZZLE_W, SWIZZLE_W, SWIZZLE_W) == new Vec4(1, 4, 4, 4));

		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_X, SWIZZLE_X) == new Vec4(2, 1, 1, 1));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_X, SWIZZLE_Y) == new Vec4(2, 1, 1, 2));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_X, SWIZZLE_Z) == new Vec4(2, 1, 1, 3));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_X, SWIZZLE_W) == new Vec4(2, 1, 1, 4));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_X) == new Vec4(2, 1, 2, 1));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Y) == new Vec4(2, 1, 2, 2));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Z) == new Vec4(2, 1, 2, 3));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_W) == new Vec4(2, 1, 2, 4));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Z, SWIZZLE_X) == new Vec4(2, 1, 3, 1));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Y) == new Vec4(2, 1, 3, 2));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Z) == new Vec4(2, 1, 3, 3));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Z, SWIZZLE_W) == new Vec4(2, 1, 3, 4));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W, SWIZZLE_X) == new Vec4(2, 1, 4, 1));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W, SWIZZLE_Y) == new Vec4(2, 1, 4, 2));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W, SWIZZLE_Z) == new Vec4(2, 1, 4, 3));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W, SWIZZLE_W) == new Vec4(2, 1, 4, 4));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_X) == new Vec4(2, 2, 1, 1));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Y) == new Vec4(2, 2, 1, 2));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Z) == new Vec4(2, 2, 1, 3));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W) == new Vec4(2, 2, 1, 4));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_X) == new Vec4(2, 2, 2, 1));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Y) == new Vec4(2, 2, 2, 2));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Z) == new Vec4(2, 2, 2, 3));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_W) == new Vec4(2, 2, 2, 4));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X) == new Vec4(2, 2, 3, 1));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Y) == new Vec4(2, 2, 3, 2));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Z) == new Vec4(2, 2, 3, 3));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_W) == new Vec4(2, 2, 3, 4));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_X) == new Vec4(2, 2, 4, 1));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Y) == new Vec4(2, 2, 4, 2));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Z) == new Vec4(2, 2, 4, 3));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_W) == new Vec4(2, 2, 4, 4));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_X) == new Vec4(2, 3, 1, 1));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y) == new Vec4(2, 3, 1, 2));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Z) == new Vec4(2, 3, 1, 3));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_W) == new Vec4(2, 3, 1, 4));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X) == new Vec4(2, 3, 2, 1));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Y) == new Vec4(2, 3, 2, 2));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Z) == new Vec4(2, 3, 2, 3));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_W) == new Vec4(2, 3, 2, 4));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_X) == new Vec4(2, 3, 3, 1));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Y) == new Vec4(2, 3, 3, 2));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Z) == new Vec4(2, 3, 3, 3));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_W) == new Vec4(2, 3, 3, 4));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_X) == new Vec4(2, 3, 4, 1));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Y) == new Vec4(2, 3, 4, 2));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Z) == new Vec4(2, 3, 4, 3));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_W) == new Vec4(2, 3, 4, 4));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_W, SWIZZLE_X, SWIZZLE_X) == new Vec4(2, 4, 1, 1));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_W, SWIZZLE_X, SWIZZLE_Y) == new Vec4(2, 4, 1, 2));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_W, SWIZZLE_X, SWIZZLE_Z) == new Vec4(2, 4, 1, 3));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_W, SWIZZLE_X, SWIZZLE_W) == new Vec4(2, 4, 1, 4));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_X) == new Vec4(2, 4, 2, 1));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Y) == new Vec4(2, 4, 2, 2));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Z) == new Vec4(2, 4, 2, 3));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_W) == new Vec4(2, 4, 2, 4));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_X) == new Vec4(2, 4, 3, 1));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Y) == new Vec4(2, 4, 3, 2));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Z) == new Vec4(2, 4, 3, 3));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_W) == new Vec4(2, 4, 3, 4));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_W, SWIZZLE_W, SWIZZLE_X) == new Vec4(2, 4, 4, 1));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_W, SWIZZLE_W, SWIZZLE_Y) == new Vec4(2, 4, 4, 2));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_W, SWIZZLE_W, SWIZZLE_Z) == new Vec4(2, 4, 4, 3));
		CHECK(v.Swizzle(SWIZZLE_Y, SWIZZLE_W, SWIZZLE_W, SWIZZLE_W) == new Vec4(2, 4, 4, 4));

		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_X, SWIZZLE_X) == new Vec4(3, 1, 1, 1));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_X, SWIZZLE_Y) == new Vec4(3, 1, 1, 2));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_X, SWIZZLE_Z) == new Vec4(3, 1, 1, 3));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_X, SWIZZLE_W) == new Vec4(3, 1, 1, 4));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_X) == new Vec4(3, 1, 2, 1));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Y) == new Vec4(3, 1, 2, 2));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Z) == new Vec4(3, 1, 2, 3));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_W) == new Vec4(3, 1, 2, 4));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Z, SWIZZLE_X) == new Vec4(3, 1, 3, 1));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Y) == new Vec4(3, 1, 3, 2));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Z) == new Vec4(3, 1, 3, 3));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Z, SWIZZLE_W) == new Vec4(3, 1, 3, 4));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_W, SWIZZLE_X) == new Vec4(3, 1, 4, 1));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_W, SWIZZLE_Y) == new Vec4(3, 1, 4, 2));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_W, SWIZZLE_Z) == new Vec4(3, 1, 4, 3));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_W, SWIZZLE_W) == new Vec4(3, 1, 4, 4));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_X) == new Vec4(3, 2, 1, 1));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Y) == new Vec4(3, 2, 1, 2));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Z) == new Vec4(3, 2, 1, 3));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W) == new Vec4(3, 2, 1, 4));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_X) == new Vec4(3, 2, 2, 1));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Y) == new Vec4(3, 2, 2, 2));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Z) == new Vec4(3, 2, 2, 3));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_W) == new Vec4(3, 2, 2, 4));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X) == new Vec4(3, 2, 3, 1));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Y) == new Vec4(3, 2, 3, 2));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Z) == new Vec4(3, 2, 3, 3));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_W) == new Vec4(3, 2, 3, 4));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_X) == new Vec4(3, 2, 4, 1));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Y) == new Vec4(3, 2, 4, 2));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Z) == new Vec4(3, 2, 4, 3));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_W) == new Vec4(3, 2, 4, 4));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_X) == new Vec4(3, 3, 1, 1));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y) == new Vec4(3, 3, 1, 2));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Z) == new Vec4(3, 3, 1, 3));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_W) == new Vec4(3, 3, 1, 4));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X) == new Vec4(3, 3, 2, 1));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Y) == new Vec4(3, 3, 2, 2));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Z) == new Vec4(3, 3, 2, 3));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_W) == new Vec4(3, 3, 2, 4));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_X) == new Vec4(3, 3, 3, 1));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Y) == new Vec4(3, 3, 3, 2));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Z) == new Vec4(3, 3, 3, 3));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_W) == new Vec4(3, 3, 3, 4));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_X) == new Vec4(3, 3, 4, 1));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Y) == new Vec4(3, 3, 4, 2));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Z) == new Vec4(3, 3, 4, 3));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_W) == new Vec4(3, 3, 4, 4));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_X, SWIZZLE_X) == new Vec4(3, 4, 1, 1));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_X, SWIZZLE_Y) == new Vec4(3, 4, 1, 2));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_X, SWIZZLE_Z) == new Vec4(3, 4, 1, 3));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_X, SWIZZLE_W) == new Vec4(3, 4, 1, 4));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_X) == new Vec4(3, 4, 2, 1));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Y) == new Vec4(3, 4, 2, 2));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Z) == new Vec4(3, 4, 2, 3));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_W) == new Vec4(3, 4, 2, 4));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_X) == new Vec4(3, 4, 3, 1));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Y) == new Vec4(3, 4, 3, 2));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Z) == new Vec4(3, 4, 3, 3));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_W) == new Vec4(3, 4, 3, 4));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_W, SWIZZLE_X) == new Vec4(3, 4, 4, 1));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_W, SWIZZLE_Y) == new Vec4(3, 4, 4, 2));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_W, SWIZZLE_Z) == new Vec4(3, 4, 4, 3));
		CHECK(v.Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_W, SWIZZLE_W) == new Vec4(3, 4, 4, 4));

		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_X, SWIZZLE_X, SWIZZLE_X) == new Vec4(4, 1, 1, 1));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_X, SWIZZLE_X, SWIZZLE_Y) == new Vec4(4, 1, 1, 2));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_X, SWIZZLE_X, SWIZZLE_Z) == new Vec4(4, 1, 1, 3));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_X, SWIZZLE_X, SWIZZLE_W) == new Vec4(4, 1, 1, 4));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_X) == new Vec4(4, 1, 2, 1));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Y) == new Vec4(4, 1, 2, 2));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Z) == new Vec4(4, 1, 2, 3));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_W) == new Vec4(4, 1, 2, 4));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_X, SWIZZLE_Z, SWIZZLE_X) == new Vec4(4, 1, 3, 1));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Y) == new Vec4(4, 1, 3, 2));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Z) == new Vec4(4, 1, 3, 3));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_X, SWIZZLE_Z, SWIZZLE_W) == new Vec4(4, 1, 3, 4));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_X, SWIZZLE_W, SWIZZLE_X) == new Vec4(4, 1, 4, 1));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_X, SWIZZLE_W, SWIZZLE_Y) == new Vec4(4, 1, 4, 2));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_X, SWIZZLE_W, SWIZZLE_Z) == new Vec4(4, 1, 4, 3));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_X, SWIZZLE_W, SWIZZLE_W) == new Vec4(4, 1, 4, 4));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_X) == new Vec4(4, 2, 1, 1));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Y) == new Vec4(4, 2, 1, 2));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_Z) == new Vec4(4, 2, 1, 3));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W) == new Vec4(4, 2, 1, 4));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_X) == new Vec4(4, 2, 2, 1));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Y) == new Vec4(4, 2, 2, 2));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_Z) == new Vec4(4, 2, 2, 3));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_W) == new Vec4(4, 2, 2, 4));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X) == new Vec4(4, 2, 3, 1));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Y) == new Vec4(4, 2, 3, 2));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Z) == new Vec4(4, 2, 3, 3));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_W) == new Vec4(4, 2, 3, 4));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_X) == new Vec4(4, 2, 4, 1));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Y) == new Vec4(4, 2, 4, 2));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Z) == new Vec4(4, 2, 4, 3));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_W) == new Vec4(4, 2, 4, 4));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_X) == new Vec4(4, 3, 1, 1));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y) == new Vec4(4, 3, 1, 2));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Z) == new Vec4(4, 3, 1, 3));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_W) == new Vec4(4, 3, 1, 4));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X) == new Vec4(4, 3, 2, 1));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Y) == new Vec4(4, 3, 2, 2));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_Z) == new Vec4(4, 3, 2, 3));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_W) == new Vec4(4, 3, 2, 4));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_X) == new Vec4(4, 3, 3, 1));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Y) == new Vec4(4, 3, 3, 2));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Z) == new Vec4(4, 3, 3, 3));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_W) == new Vec4(4, 3, 3, 4));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_X) == new Vec4(4, 3, 4, 1));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Y) == new Vec4(4, 3, 4, 2));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Z) == new Vec4(4, 3, 4, 3));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_W) == new Vec4(4, 3, 4, 4));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_W, SWIZZLE_X, SWIZZLE_X) == new Vec4(4, 4, 1, 1));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_W, SWIZZLE_X, SWIZZLE_Y) == new Vec4(4, 4, 1, 2));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_W, SWIZZLE_X, SWIZZLE_Z) == new Vec4(4, 4, 1, 3));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_W, SWIZZLE_X, SWIZZLE_W) == new Vec4(4, 4, 1, 4));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_X) == new Vec4(4, 4, 2, 1));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Y) == new Vec4(4, 4, 2, 2));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Z) == new Vec4(4, 4, 2, 3));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_W) == new Vec4(4, 4, 2, 4));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_X) == new Vec4(4, 4, 3, 1));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Y) == new Vec4(4, 4, 3, 2));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Z) == new Vec4(4, 4, 3, 3));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_W) == new Vec4(4, 4, 3, 4));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_W, SWIZZLE_W, SWIZZLE_X) == new Vec4(4, 4, 4, 1));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_W, SWIZZLE_W, SWIZZLE_Y) == new Vec4(4, 4, 4, 2));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_W, SWIZZLE_W, SWIZZLE_Z) == new Vec4(4, 4, 4, 3));
		CHECK(v.Swizzle(SWIZZLE_W, SWIZZLE_W, SWIZZLE_W, SWIZZLE_W) == new Vec4(4, 4, 4, 4));
	}

	[Fact]
	public void TestVec4Abs()
	{
		CHECK(new Vec4(1, -2, 3, -4).Abs() == new Vec4(1, 2, 3, 4));
		CHECK(new Vec4(-1, 2, -3, 4).Abs() == new Vec4(1, 2, 3, 4));
	}


	[Fact]
	public void TestVec4Dot()
	{
		CHECK(new Vec4(1, 2, 3, 4).Dot(new Vec4(5, 6, 7, 8)) == (float)(1 * 5 + 2 * 6 + 3 * 7 + 4 * 8));
		CHECK(new Vec4(1, 2, 3, 4).DotV(new Vec4(5, 6, 7, 8)) == Vec4.sReplicate(1 * 5 + 2 * 6 + 3 * 7 + 4 * 8));
		// Test handling of -0.0f
		CHECK(BitCast<uint32>(new Vec4(-0.0f, -0.0f, -0.0f, -0.0f).Dot(Vec4.sReplicate(1.0f))) == 0x80000000u);
		CHECK(BitCast<uint32>(new Vec4(-0.0f, -0.0f, -0.0f, 0.0f).Dot(Vec4.sReplicate(1.0f))) == 0);
		CHECK(BitCast<uint32>(new Vec4(-0.0f, -0.0f, 0.0f, -0.0f).Dot(Vec4.sReplicate(1.0f))) == 0);
		CHECK(BitCast<uint32>(new Vec4(-0.0f, -0.0f, 0.0f, 0.0f).Dot(Vec4.sReplicate(1.0f))) == 0);
		CHECK(BitCast<uint32>(new Vec4(-0.0f, 0.0f, -0.0f, -0.0f).Dot(Vec4.sReplicate(1.0f))) == 0);
		CHECK(BitCast<uint32>(new Vec4(-0.0f, 0.0f, -0.0f, 0.0f).Dot(Vec4.sReplicate(1.0f))) == 0);
		CHECK(BitCast<uint32>(new Vec4(-0.0f, 0.0f, 0.0f, -0.0f).Dot(Vec4.sReplicate(1.0f))) == 0);
		CHECK(BitCast<uint32>(new Vec4(-0.0f, 0.0f, 0.0f, 0.0f).Dot(Vec4.sReplicate(1.0f))) == 0);
		CHECK(BitCast<uint32>(new Vec4(0.0f, -0.0f, -0.0f, -0.0f).Dot(Vec4.sReplicate(1.0f))) == 0);
		CHECK(BitCast<uint32>(new Vec4(0.0f, -0.0f, -0.0f, 0.0f).Dot(Vec4.sReplicate(1.0f))) == 0);
		CHECK(BitCast<uint32>(new Vec4(0.0f, -0.0f, 0.0f, -0.0f).Dot(Vec4.sReplicate(1.0f))) == 0);
		CHECK(BitCast<uint32>(new Vec4(0.0f, -0.0f, 0.0f, 0.0f).Dot(Vec4.sReplicate(1.0f))) == 0);
		CHECK(BitCast<uint32>(new Vec4(0.0f, 0.0f, -0.0f, -0.0f).Dot(Vec4.sReplicate(1.0f))) == 0);
		CHECK(BitCast<uint32>(new Vec4(0.0f, 0.0f, -0.0f, 0.0f).Dot(Vec4.sReplicate(1.0f))) == 0);
		CHECK(BitCast<uint32>(new Vec4(0.0f, 0.0f, 0.0f, -0.0f).Dot(Vec4.sReplicate(1.0f))) == 0);
		CHECK(BitCast<uint32>(new Vec4(0.0f, 0.0f, 0.0f, 0.0f).Dot(Vec4.sReplicate(1.0f))) == 0);
	}

	[Fact]
	public void TestVec4Length()
	{
		CHECK(new Vec4(1, 2, 3, 4).LengthSq() == (float)(1 + 4 + 9 + 16));
		CHECK(new Vec4(1, 2, 3, 4).Length() == Sqrt((float)(1 + 4 + 9 + 16)));
	}

	[Fact]
	public void TestVec4Sqrt()
	{
		CHECK_APPROX_EQUAL(new Vec4(13, 15, 17, 19).Sqrt(), new Vec4(Sqrt(13.0f), Sqrt(15.0f), Sqrt(17.0f), Sqrt(19.0f)));
	}

	[Fact]
	public void TestVec4Normalize()
	{
		CHECK(new Vec4(1, 2, 3, 4).Normalized() == new Vec4(1, 2, 3, 4) / Sqrt(30.0f));
	}

	[Fact]
	public void TestVec4Cast()
	{
		CHECK(new Vec4(1, 2, 3, 4).ToInt() == new UVec4(1, 2, 3, 4));
		CHECK(new Vec4(1, 2, 3, 4).ReinterpretAsInt() == new UVec4(0x3f800000U, 0x40000000U, 0x40400000U, 0x40800000U));
	}

	// volatile access of 'X' is subject to / volatile : <iso | ms> setting; consider using __iso_volatile_load / store intrinsic functions
	[Fact]
	public void TestVec4Sign()
	{
		CHECK(new Vec4(1.2345f, -6.7891f, 0, 1).GetSign() == new Vec4(1, -1, 1, 1));
		CHECK(new Vec4(0, 2.3456f, -7.8912f, -1).GetSign() == new Vec4(1, 1, -1, -1));
		uint32 neg_zero_u32 = 0x80000000u; // -0.0f
		float neg_zero = BitCast<float>(neg_zero_u32);
		CHECK(new Vec4(neg_zero, 0.0f, neg_zero, 0.0f).GetSign() == new Vec4(-1, 1, -1, 1));
		CHECK(new Vec4(1.0f, -1.0f, 1.0f, -1.0f).GetSign() == new Vec4(1, -1, 1, -1));
		uint32 pos_zero_u32 = 0x00000001u; // FLT_TRUE_MIN
		float denormal = BitCast<float>(pos_zero_u32);
		CHECK(new Vec4(denormal, -denormal, denormal, -denormal).GetSign() == new Vec4(1, -1, 1, -1));
		// PORT-TODO(other): numeric_limits<float>::infinity() has no mapping in this brief; float.PositiveInfinity is used.
		CHECK(new Vec4(float.PositiveInfinity, -float.PositiveInfinity, float.PositiveInfinity, -float.PositiveInfinity).GetSign() == new Vec4(1, -1, 1, -1));
	}

	[Fact]
	public void TestVec4FlipSign()
	{
		Vec4 v = new Vec4(1, 2, 3, 4);
		CHECK(v.FlipSign(-1, 1, 1, 1) == new Vec4(-1, 2, 3, 4));
		CHECK(v.FlipSign(1, -1, 1, 1) == new Vec4(1, -2, 3, 4));
		CHECK(v.FlipSign(1, 1, -1, 1) == new Vec4(1, 2, -3, 4));
		CHECK(v.FlipSign(1, 1, 1, -1) == new Vec4(1, 2, 3, -4));
	}

	[Fact]
	public void TestVec4SignBit()
	{
		CHECK(new Vec4(2, -3, 4, -5).GetSignBits() == 0b1010);
		CHECK(new Vec4(-2, 3, -4, 5).GetSignBits() == 0b0101);
	}

	[Fact]
	public void TestVec4Sort()
	{
		for (int i = 0; i < 4; ++i)
			for (int j = 0; j < 4; ++j)
				if (i != j)
					for (int k = 0; k < 4; ++k)
						if (i != k && j != k)
							for (int l = 0; l < 4; ++l)
								if (i != l && j != l && k != l)
								{
									Vec4 v1 = new Vec4((float)i, (float)j, (float)k, (float)l);
									Vec4 v2 = v1;
									UVec4 idx1 = new UVec4((uint32)(i + 4), (uint32)(j + 4), (uint32)(k + 4), (uint32)(l + 4));
									UVec4 idx2 = idx1;
									Vec4.sSort4(v1, idx1);
									Vec4.sSort4Reverse(v2, idx2);
									for (int m = 0; m < 4; ++m)
									{
										CHECK(v1[m] == (float)m);
										CHECK(v2[m] == (float)(3 - m));
										CHECK(idx1[m] == (uint32)(m + 4));
										CHECK(idx2[m] == (uint32)(3 - m + 4));
									}
								}
	}

	[Fact]
	public void TestVec4SinCos()
	{
		// Check edge cases
		Vec4 vs, vc;
		new Vec4(0, 0.5f * JPH_PI, JPH_PI, -0.5f * JPH_PI).SinCos(vs, vc);
		CHECK(vs.IsClose(new Vec4(0, 1, 0, -1), 1.0e-7f));
		CHECK(vc.IsClose(new Vec4(1, 0, -1, 0), 1.0e-7f));

		double ms = 0.0, mc = 0.0;

		for (float x = -100.0f * JPH_PI; x < 100.0f * JPH_PI; x += 1.0e-3f)
		{
			// Create a vector with intermediate values
			Vec4 xv = Vec4.sReplicate(x) + new Vec4(0.0e-4f, 2.5e-4f, 5.0e-4f, 7.5e-4f);

			// Calculate sin and cos
			xv.SinCos(vs, vc);

			for (int i = 0; i < 4; ++i)
			{
				// Check accuracy of sin
				// PORT-TODO(other): C sin has no mapping in this brief; Math.Sin is the closest mapping.
				double s1 = Math.Sin((double)xv[i]), s2 = (double)vs[i];
				double ds = Math.Abs(s2 - s1);
				// PORT-TODO(other): C max has no mapping in this brief; Math.Max is the closest mapping.
				ms = Math.Max(ms, ds);

				// Check accuracy of cos
				// PORT-TODO(other): C cos has no mapping in this brief; Math.Cos is the closest mapping.
				double c1 = Math.Cos((double)xv[i]), c2 = (double)vc[i];
				double dc = Math.Abs(c2 - c1);
				// PORT-TODO(other): C max has no mapping in this brief; Math.Max is the closest mapping.
				mc = Math.Max(mc, dc);
			}
		}

		CHECK(ms < 1.0e-7);
		CHECK(mc < 1.0e-7);
	}

	[Fact]
	public void TestVec4Tan()
	{
		// Check edge cases
		CHECK(Vec4.sReplicate(0.0f).Tan() == Vec4.sZero());
		CHECK(Vec4.sReplicate(0.5f * JPH_PI - 1.0e-6f).Tan().GetX() > 1.0e6f);
		CHECK(Vec4.sReplicate(0.5f * JPH_PI + 1.0e-6f).Tan().GetX() < -1.0e6f);

		double mt = 0.0;

		for (float x = -100.0f * JPH_PI; x < 100.0f * JPH_PI; x += 1.0e-3f)
		{
			// Create a vector with intermediate values
			Vec4 xv = Vec4.sReplicate(x) + new Vec4(0.0e-4f, 2.5e-4f, 5.0e-4f, 7.5e-4f);

			// Calculate tan
			Vec4 vt = xv.Tan();

			for (int i = 0; i < 4; ++i)
			{
				// Check accuracy of tan
				// PORT-TODO(other): C tan has no mapping in this brief; Math.Tan is the closest mapping.
				double t1 = Math.Tan((double)xv[i]), t2 = (double)vt[i];
				double dt = Math.Abs(t2 - t1);
				// PORT-TODO(other): C max has no mapping in this brief; Math.Max is the closest mapping.
				mt = Math.Max(mt, dt) / Math.Max(1.0, Math.Abs(t1)); // Take relative error
			}
		}

		CHECK(mt < 1.5e-7);
	}

	[Fact]
	public void TestVec4ASin()
	{
		// Check edge cases
		CHECK(Vec4.sReplicate(0.0f).ASin() == Vec4.sZero());
		CHECK(Vec4.sOne().ASin() == Vec4.sReplicate(0.5f * JPH_PI));
		CHECK(Vec4.sReplicate(-1.0f).ASin() == Vec4.sReplicate(-0.5f * JPH_PI));

		double ma = 0.0;

		for (float x = -1.0f; x <= 1.0f; x += 1.0e-3f)
		{
			// Create a vector with intermediate values
			Vec4 xv = Vec4.sMin(Vec4.sReplicate(x) + new Vec4(0.0e-4f, 2.5e-4f, 5.0e-4f, 7.5e-4f), Vec4.sOne());

			// Calculate asin
			Vec4 va = xv.ASin();

			for (int i = 0; i < 4; ++i)
			{
				// Check accuracy of asin
				// PORT-TODO(other): C asin has no mapping in this brief; Math.Asin is the closest mapping.
				double a1 = Math.Asin((double)xv[i]), a2 = (double)va[i];
				double da = Math.Abs(a2 - a1);
				// PORT-TODO(other): C max has no mapping in this brief; Math.Max is the closest mapping.
				ma = Math.Max(ma, da);
			}
		}

		CHECK(ma < 2.0e-7);

		// Check that inputs are clamped as promised
		CHECK(Vec4.sReplicate(-1.1f).ASin() == Vec4.sReplicate(-0.5f * JPH_PI));
		CHECK(Vec4.sReplicate(1.1f).ASin() == Vec4.sReplicate(0.5f * JPH_PI));
	}

	[Fact]
	public void TestVec4ACos()
	{
		// Check edge cases
		CHECK(Vec4.sReplicate(0.0f).ACos() == Vec4.sReplicate(0.5f * JPH_PI));
		CHECK(Vec4.sOne().ACos() == Vec4.sZero());
		CHECK(Vec4.sReplicate(-1.0f).ACos() == Vec4.sReplicate(JPH_PI));

		double ma = 0.0;

		for (float x = -1.0f; x <= 1.0f; x += 1.0e-3f)
		{
			// Create a vector with intermediate values
			Vec4 xv = Vec4.sMin(Vec4.sReplicate(x) + new Vec4(0.0e-4f, 2.5e-4f, 5.0e-4f, 7.5e-4f), Vec4.sOne());

			// Calculate acos
			Vec4 va = xv.ACos();

			for (int i = 0; i < 4; ++i)
			{
				// Check accuracy of acos
				// PORT-TODO(other): C acos has no mapping in this brief; Math.Acos is the closest mapping.
				double a1 = Math.Acos((double)xv[i]), a2 = (double)va[i];
				double da = Math.Abs(a2 - a1);
				// PORT-TODO(other): C max has no mapping in this brief; Math.Max is the closest mapping.
				ma = Math.Max(ma, da);
			}
		}

		CHECK(ma < 3.5e-7);

		// Check that inputs are clamped as promised
		CHECK(Vec4.sReplicate(-1.1f).ACos() == Vec4.sReplicate(JPH_PI));
		CHECK(Vec4.sReplicate(1.1f).ACos() == Vec4.sZero());
	}

	[Fact]
	public void TestVec4ATan()
	{
		// Check edge cases
		CHECK(Vec4.sReplicate(0.0f).ATan() == Vec4.sZero());
		CHECK(Vec4.sReplicate(FLT_MAX).ATan() == Vec4.sReplicate(0.5f * JPH_PI));
		CHECK(Vec4.sReplicate(-FLT_MAX).ATan() == Vec4.sReplicate(-0.5f * JPH_PI));

		double ma = 0.0;

		for (float x = -100.0f; x < 100.0f; x += 1.0e-3f)
		{
			// Create a vector with intermediate values
			Vec4 xv = Vec4.sReplicate(x) + new Vec4(0.0e-4f, 2.5e-4f, 5.0e-4f, 7.5e-4f);

			// Calculate atan
			Vec4 va = xv.ATan();

			for (int i = 0; i < 4; ++i)
			{
				// Check accuracy of atan
				// PORT-TODO(other): C atan has no mapping in this brief; Math.Atan is the closest mapping.
				double a1 = Math.Atan((double)xv[i]), a2 = (double)va[i];
				double da = Math.Abs(a2 - a1);
				// PORT-TODO(other): C max has no mapping in this brief; Math.Max is the closest mapping.
				ma = Math.Max(ma, da);
			}
		}

		CHECK(ma < 1.5e-7);
	}

	[Fact]
	public void TestVec4ATan2()
	{
		double ma = 0.0;

		// Test the axis
		CHECK(Vec4.sATan2(Vec4.sZero(), Vec4.sReplicate(10.0f)) == Vec4.sZero());
		CHECK(Vec4.sATan2(Vec4.sZero(), Vec4.sReplicate(-10.0f)) == Vec4.sReplicate(JPH_PI));
		CHECK(Vec4.sATan2(Vec4.sReplicate(10.0f), Vec4.sZero()) == Vec4.sReplicate(0.5f * JPH_PI));
		CHECK(Vec4.sATan2(Vec4.sReplicate(-10.0f), Vec4.sZero()) == Vec4.sReplicate(-0.5f * JPH_PI));

		// Test the 4 quadrants
		CHECK(Vec4.sATan2(Vec4.sReplicate(10.0f), Vec4.sReplicate(10.0f)) == Vec4.sReplicate(0.25f * JPH_PI));
		CHECK(Vec4.sATan2(Vec4.sReplicate(10.0f), Vec4.sReplicate(-10.0f)) == Vec4.sReplicate(0.75f * JPH_PI));
		CHECK(Vec4.sATan2(Vec4.sReplicate(-10.0f), Vec4.sReplicate(-10.0f)) == Vec4.sReplicate(-0.75f * JPH_PI));
		CHECK(Vec4.sATan2(Vec4.sReplicate(-10.0f), Vec4.sReplicate(10.0f)) == Vec4.sReplicate(-0.25f * JPH_PI));

		for (float y = -5.0f; y < 5.0f; y += 1.0e-2f)
		{
			// Create a vector with intermediate values
			Vec4 yv = Vec4.sReplicate(y) + new Vec4(0.0e-3f, 2.5e-3f, 5.0e-3f, 7.5e-3f);

			for (float x = -5.0f; x < 5.0f; x += 1.0e-2f)
			{
				// Create a vector with intermediate values
				Vec4 xv = Vec4.sReplicate(x) + new Vec4(0.0e-3f, 2.5e-3f, 5.0e-3f, 7.5e-3f);

				// Calculate atan
				Vec4 va = Vec4.sATan2(yv, xv);

				for (int i = 0; i < 4; ++i)
				{
					// Check accuracy of atan
					// PORT-TODO(other): C atan2 has no mapping in this brief; Math.Atan2 is the closest mapping.
					double a1 = Math.Atan2((double)yv[i], (double)xv[i]), a2 = (double)va[i];
					double da = Math.Abs(a2 - a1);
					// PORT-TODO(other): C max has no mapping in this brief; Math.Max is the closest mapping.
					ma = Math.Max(ma, da);
				}
			}
		}

		CHECK(ma < 3.0e-7);
	}

	[Fact]
	public void TestVec4ConvertToString()
	{
		Vec4 v = new Vec4(1, 2, 3, 4);
		CHECK(ConvertToString(v) == "1, 2, 3, 4");
	}

	[Fact]
	public void TestVec4CompressUnitVector()
	{
		// We want these to be preserved exactly
		CHECK(Vec4.sDecompressUnitVector(new Vec4(1, 0, 0, 0).CompressUnitVector()) == new Vec4(1, 0, 0, 0));
		CHECK(Vec4.sDecompressUnitVector(new Vec4(0, 1, 0, 0).CompressUnitVector()) == new Vec4(0, 1, 0, 0));
		CHECK(Vec4.sDecompressUnitVector(new Vec4(0, 0, 1, 0).CompressUnitVector()) == new Vec4(0, 0, 1, 0));
		CHECK(Vec4.sDecompressUnitVector(new Vec4(0, 0, 0, 1).CompressUnitVector()) == new Vec4(0, 0, 0, 1));
		CHECK(Vec4.sDecompressUnitVector(new Vec4(-1, 0, 0, 0).CompressUnitVector()) == new Vec4(-1, 0, 0, 0));
		CHECK(Vec4.sDecompressUnitVector(new Vec4(0, -1, 0, 0).CompressUnitVector()) == new Vec4(0, -1, 0, 0));
		CHECK(Vec4.sDecompressUnitVector(new Vec4(0, 0, -1, 0).CompressUnitVector()) == new Vec4(0, 0, -1, 0));
		CHECK(Vec4.sDecompressUnitVector(new Vec4(0, 0, 0, -1).CompressUnitVector()) == new Vec4(0, 0, 0, -1));

		UnitTestRandom random = new UnitTestRandom();
		for (int i = 0; i < 1000; ++i)
		{
			var scale = new UniformRealDistribution<float>(-1.0f, 1.0f);
			Vec4 v = new Vec4(scale.Invoke(random), scale.Invoke(random), scale.Invoke(random), scale.Invoke(random)).Normalized();
			uint32 compressed = v.CompressUnitVector();
			Vec4 decompressed = Vec4.sDecompressUnitVector(compressed);
			float diff = (decompressed - v).Length();
			CHECK(diff < 5.0e-3f);
		}
	}

	[Fact]
	public void TestDifferenceOfProducts()
	{
		Vec4 a = new Vec4(33962.035f, 33962.0351f, 33962.0352f, 33962.0353f), b = new Vec4(-30438.8f, -30438.801f, -30438.802f, -30438.803f), c = new Vec4(41563.4f, 41563.401f, 41563.402f, 41563.403f), d = new Vec4(-24871.969f, -24871.970f, -24871.971f, -24871.972f);
		Vec4 result = Vec4.sDifferenceOfProducts(a, b, c, d);
		Span<double> expected = [
			(double)a.GetX() * (double)b.GetX() - (double)c.GetX() * (double)d.GetX(),
			(double)a.GetY() * (double)b.GetY() - (double)c.GetY() * (double)d.GetY(),
			(double)a.GetZ() * (double)b.GetZ() - (double)c.GetZ() * (double)d.GetZ(),
			(double)a.GetW() * (double)b.GetW() - (double)c.GetW() * (double)d.GetW()
		];
		CHECK(expected[0] == -75.165603637695312);
		CHECK(expected[1] == 103.16904449462891);
		CHECK(expected[2] == 36.836944580078125);
		CHECK(expected[3] == 118.01546478271484);
		CHECK(result == new Vec4(-128.0f, 64.0f, 0.0f, 64.0f)); // The products are in the order of 10^9, so the subtraction causes a large loss of precision and we get a very different result. This is expected when fused multiply add instructions are not available.
	}
}
