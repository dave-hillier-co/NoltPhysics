// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System;
using System.Runtime.InteropServices;

namespace Nolt;

public class Mat44Tests
{
	[Fact]
	public void TestMat44Zero()
	{
		Mat44 zero = Mat44.sZero();

		for (int row = 0; row < 4; ++row)
			for (int col = 0; col < 4; ++col)
				CHECK(zero[row, col] == 0.0f);
	}

	[Fact]
	public void TestMat44Column()
	{
		Mat44 mat = Mat44.sZero();
		mat.SetColumn4(0, new Vec4(1, 2, 3, 4));
		CHECK(mat.GetColumn4(0) == new Vec4(1, 2, 3, 4));
		mat.SetColumn3(0, new Vec3(5, 6, 7));
		CHECK(mat.GetColumn3(0) == new Vec3(5, 6, 7));
		CHECK(mat.GetColumn4(0) == new Vec4(5, 6, 7, 0));

		mat.SetAxisX(new Vec3(8, 9, 10));
		mat.SetAxisY(new Vec3(11, 12, 13));
		mat.SetAxisZ(new Vec3(14, 15, 16));
		mat.SetTranslation(new Vec3(17, 18, 19));
		CHECK(mat.GetAxisX() == new Vec3(8, 9, 10));
		CHECK(mat.GetAxisY() == new Vec3(11, 12, 13));
		CHECK(mat.GetAxisZ() == new Vec3(14, 15, 16));
		CHECK(mat.GetTranslation() == new Vec3(17, 18, 19));

		mat.SetDiagonal3(new Vec3(20, 21, 22));
		CHECK(mat.GetDiagonal3() == new Vec3(20, 21, 22));
		CHECK(mat.GetAxisX() == new Vec3(20, 9, 10));
		CHECK(mat.GetAxisY() == new Vec3(11, 21, 13));
		CHECK(mat.GetAxisZ() == new Vec3(14, 15, 22));

		mat.SetDiagonal4(new Vec4(23, 24, 25, 26));
		CHECK(mat.GetDiagonal4() == new Vec4(23, 24, 25, 26));
		CHECK(mat.GetAxisX() == new Vec3(23, 9, 10));
		CHECK(mat.GetAxisY() == new Vec3(11, 24, 13));
		CHECK(mat.GetAxisZ() == new Vec3(14, 15, 25));
		CHECK(mat.GetColumn4(3) == new Vec4(17, 18, 19, 26));
	}

	[Fact]
	public void TestMat44NaN()
	{
		Mat44 nan = Mat44.sNaN();

		for (int row = 0; row < 4; ++row)
			for (int col = 0; col < 4; ++col)
				CHECK(float.IsNaN(nan[row, col]));
	}

	[Fact]
	public void TestMat44Identity()
	{
		Mat44 identity = Mat44.sIdentity();

		for (int row = 0; row < 4; ++row)
			for (int col = 0; col < 4; ++col)
				if (row != col)
					CHECK(identity[row, col] == 0.0f);
				else
					CHECK(identity[row, col] == 1.0f);
	}

	[Fact]
	public void TestMat44Construct()
	{
		Mat44 mat = new Mat44(new Vec4(1, 2, 3, 4), new Vec4(5, 6, 7, 8), new Vec4(9, 10, 11, 12), new Vec4(13, 14, 15, 16));

		CHECK(mat[0, 0] == 1.0f);
		CHECK(mat[1, 0] == 2.0f);
		CHECK(mat[2, 0] == 3.0f);
		CHECK(mat[3, 0] == 4.0f);

		CHECK(mat[0, 1] == 5.0f);
		CHECK(mat[1, 1] == 6.0f);
		CHECK(mat[2, 1] == 7.0f);
		CHECK(mat[3, 1] == 8.0f);

		CHECK(mat[0, 2] == 9.0f);
		CHECK(mat[1, 2] == 10.0f);
		CHECK(mat[2, 2] == 11.0f);
		CHECK(mat[3, 2] == 12.0f);

		CHECK(mat[0, 3] == 13.0f);
		CHECK(mat[1, 3] == 14.0f);
		CHECK(mat[2, 3] == 15.0f);
		CHECK(mat[3, 3] == 16.0f);

		Mat44 mat2 = new Mat44(mat);

		CHECK(mat2[0, 0] == 1.0f);
		CHECK(mat2[1, 0] == 2.0f);
		CHECK(mat2[2, 0] == 3.0f);
		CHECK(mat2[3, 0] == 4.0f);

		CHECK(mat2[0, 1] == 5.0f);
		CHECK(mat2[1, 1] == 6.0f);
		CHECK(mat2[2, 1] == 7.0f);
		CHECK(mat2[3, 1] == 8.0f);

		CHECK(mat2[0, 2] == 9.0f);
		CHECK(mat2[1, 2] == 10.0f);
		CHECK(mat2[2, 2] == 11.0f);
		CHECK(mat2[3, 2] == 12.0f);

		CHECK(mat2[0, 3] == 13.0f);
		CHECK(mat2[1, 3] == 14.0f);
		CHECK(mat2[2, 3] == 15.0f);
		CHECK(mat2[3, 3] == 16.0f);

		// Check equal
		CHECK(mat == mat2);
		CHECK(!(mat != mat2));

		// Make unequal
		mat[3, 3] = 1;

		// Check non-equal
		CHECK(!(mat == mat2));
		CHECK(mat != mat2);
	}

	[Fact]
	public void TestMat44IsClose()
	{
		Mat44 mat = Mat44.sIdentity();
		Mat44 mat2 = new Mat44(mat);

		CHECK(mat.IsClose(mat2, Square(0.1f)));

		mat2[0, 1] = 0.09f;
		CHECK(mat.IsClose(mat2, Square(0.1f)));

		mat2[0, 1] = 0.11f;
		CHECK(!mat.IsClose(mat2, Square(0.1f)));
	}

	[Fact]
	public void TestMat44Translation()
	{
		CHECK(Mat44.sTranslation(new Vec3(2, 3, 4)) == new Mat44(new Vec4(1, 0, 0, 0), new Vec4(0, 1, 0, 0), new Vec4(0, 0, 1, 0), new Vec4(2, 3, 4, 1)));
	}

	[Fact]
	public void TestMat44Scale()
	{
		CHECK(Mat44.sScale(2) == new Mat44(new Vec4(2, 0, 0, 0), new Vec4(0, 2, 0, 0), new Vec4(0, 0, 2, 0), new Vec4(0, 0, 0, 1)));
		CHECK(Mat44.sScale(new Vec3(2, 3, 4)) == new Mat44(new Vec4(2, 0, 0, 0), new Vec4(0, 3, 0, 0), new Vec4(0, 0, 4, 0), new Vec4(0, 0, 0, 1)));
	}

	[Fact]
	public void TestMat44Rotation()
	{
		Mat44 mat = new Mat44(new Vec4(1, 2, 3, 0), new Vec4(5, 6, 7, 0), new Vec4(9, 10, 11, 0), new Vec4(13, 14, 15, 16));
		CHECK(mat.GetRotation() == new Mat44(new Vec4(1, 2, 3, 0), new Vec4(5, 6, 7, 0), new Vec4(9, 10, 11, 0), new Vec4(0, 0, 0, 1)));
	}

	[Fact]
	public void TestMat44SetRotation()
	{
		Mat44 mat = new Mat44(new Vec4(1, 2, 3, 4), new Vec4(5, 6, 7, 8), new Vec4(9, 10, 11, 12), new Vec4(13, 14, 15, 16));
		Mat44 mat2 = new Mat44(new Vec4(17, 18, 19, 20), new Vec4(21, 22, 23, 24), new Vec4(25, 26, 27, 28), new Vec4(29, 30, 31, 32));

		mat.SetRotation(mat2);
		CHECK(mat == new Mat44(new Vec4(17, 18, 19, 20), new Vec4(21, 22, 23, 24), new Vec4(25, 26, 27, 28), new Vec4(13, 14, 15, 16)));
	}

	[Fact]
	public void TestMat44RotationSafe()
	{
		Mat44 mat = new Mat44(new Vec4(1, 2, 3, 4), new Vec4(5, 6, 7, 8), new Vec4(9, 10, 11, 12), new Vec4(13, 14, 15, 16));
		CHECK(mat.GetRotationSafe() == new Mat44(new Vec4(1, 2, 3, 0), new Vec4(5, 6, 7, 0), new Vec4(9, 10, 11, 0), new Vec4(0, 0, 0, 1)));
	}

	[Fact]
	public void TestMat44LoadStore()
	{
		Mat44 mat = new Mat44(new Vec4(1, 2, 3, 4), new Vec4(5, 6, 7, 8), new Vec4(9, 10, 11, 12), new Vec4(13, 14, 15, 16));

		Span<Float4> storage = stackalloc Float4[4];
		mat.StoreFloat4x4(storage);

		CHECK(storage[0].x == 1.0f);
		CHECK(storage[0].y == 2.0f);
		CHECK(storage[0].z == 3.0f);
		CHECK(storage[0].w == 4.0f);

		CHECK(storage[1].x == 5.0f);
		CHECK(storage[1].y == 6.0f);
		CHECK(storage[1].z == 7.0f);
		CHECK(storage[1].w == 8.0f);

		CHECK(storage[2].x == 9.0f);
		CHECK(storage[2].y == 10.0f);
		CHECK(storage[2].z == 11.0f);
		CHECK(storage[2].w == 12.0f);

		CHECK(storage[3].x == 13.0f);
		CHECK(storage[3].y == 14.0f);
		CHECK(storage[3].z == 15.0f);
		CHECK(storage[3].w == 16.0f);

		Mat44 mat2 = Mat44.sLoadFloat4x4(storage);
		CHECK(mat2 == mat);
	}

	[Fact]
	public void TestMat44LoadAligned()
	{
		// alignas(16) has no C# form and is dropped
		Span<float> values = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16];
		// PORT-TODO(cast): C-style cast of a float array to const Float4 * has no rule; reinterpreted with MemoryMarshal.Cast
		Mat44 mat = Mat44.sLoadFloat4x4Aligned(MemoryMarshal.Cast<float, Float4>(values));
		CHECK(mat == new Mat44(new Vec4(1, 2, 3, 4), new Vec4(5, 6, 7, 8), new Vec4(9, 10, 11, 12), new Vec4(13, 14, 15, 16)));
	}

	[Fact]
	public void TestMat44MultiplyMat44()
	{
		Mat44 mat = new Mat44(new Vec4(1, 2, 3, 4), new Vec4(5, 6, 7, 8), new Vec4(9, 10, 11, 12), new Vec4(13, 14, 15, 16));
		Mat44 mat2 = new Mat44(new Vec4(17, 18, 19, 20), new Vec4(21, 22, 23, 24), new Vec4(25, 26, 27, 28), new Vec4(29, 30, 31, 32));

		Mat44 result = mat * mat2;
		CHECK(result == new Mat44(new Vec4(538, 612, 686, 760), new Vec4(650, 740, 830, 920), new Vec4(762, 868, 974, 1080), new Vec4(874, 996, 1118, 1240)));
	}

	[Fact]
	public void TestMat44Add()
	{
		Mat44 mat = new Mat44(new Vec4(1, 2, 3, 4), new Vec4(5, 6, 7, 8), new Vec4(9, 10, 11, 12), new Vec4(13, 14, 15, 16));
		Mat44 mat2 = new Mat44(new Vec4(17, 18, 19, 20), new Vec4(21, 22, 23, 24), new Vec4(25, 26, 27, 28), new Vec4(29, 30, 31, 32));

		Mat44 result = mat + mat2;
		CHECK(result == new Mat44(new Vec4(18, 20, 22, 24), new Vec4(26, 28, 30, 32), new Vec4(34, 36, 38, 40), new Vec4(42, 44, 46, 48)));

		mat += mat2;
		CHECK(mat == new Mat44(new Vec4(18, 20, 22, 24), new Vec4(26, 28, 30, 32), new Vec4(34, 36, 38, 40), new Vec4(42, 44, 46, 48)));
	}

	[Fact]
	public void TestMat44Sub()
	{
		Mat44 mat = new Mat44(new Vec4(1, 2, 3, 4), new Vec4(5, 6, 7, 8), new Vec4(9, 10, 11, 12), new Vec4(13, 14, 15, 16));
		Mat44 mat2 = new Mat44(new Vec4(32, 31, 30, 29), new Vec4(28, 27, 26, 25), new Vec4(24, 23, 22, 21), new Vec4(20, 19, 18, 17));

		Mat44 result = mat - mat2;
		CHECK(result == new Mat44(new Vec4(-31, -29, -27, -25), new Vec4(-23, -21, -19, -17), new Vec4(-15, -13, -11, -9), new Vec4(-7, -5, -3, -1)));
	}

	[Fact]
	public void TestMat44Negate()
	{
		Mat44 mat = new Mat44(new Vec4(1, 2, 3, 4), new Vec4(5, 6, 7, 8), new Vec4(9, 10, 11, 12), new Vec4(13, 14, 15, 16));

		Mat44 result = -mat;
		CHECK(result == new Mat44(new Vec4(-1, -2, -3, -4), new Vec4(-5, -6, -7, -8), new Vec4(-9, -10, -11, -12), new Vec4(-13, -14, -15, -16)));
	}

	[Fact]
	public void TestMat44MultiplyVec3()
	{
		Mat44 mat = new Mat44(new Vec4(1, 2, 3, 4), new Vec4(5, 6, 7, 8), new Vec4(9, 10, 11, 12), new Vec4(13, 14, 15, 16));
		Vec3 vec = new Vec3(17, 18, 19);

		Vec3 result = mat * vec;
		CHECK(result == new Vec3(291, 346, 401));

		result = mat.Multiply3x3(vec);
		CHECK(result == new Vec3(278, 332, 386));

		result = mat.Multiply3x3Transposed(vec);
		CHECK(result == new Vec3(110, 326, 542));
	}

	[Fact]
	public void TestMat44MultiplyVec4()
	{
		Mat44 mat = new Mat44(new Vec4(1, 2, 3, 4), new Vec4(5, 6, 7, 8), new Vec4(9, 10, 11, 12), new Vec4(13, 14, 15, 16));
		Vec4 vec = new Vec4(17, 18, 19, 20);

		Vec4 result = mat * vec;
		CHECK(result == new Vec4(538, 612, 686, 760));
	}

	[Fact]
	public void TestMat44Scale_2()
	{
		Mat44 mat = new Mat44(new Vec4(1, 2, 3, 4), new Vec4(5, 6, 7, 8), new Vec4(9, 10, 11, 12), new Vec4(13, 14, 15, 16));
		Mat44 result = mat * 2.0f;
		CHECK(result == new Mat44(new Vec4(2, 4, 6, 8), new Vec4(10, 12, 14, 16), new Vec4(18, 20, 22, 24), new Vec4(26, 28, 30, 32)));
		CHECK(result != mat);
		result *= 0.5f;
		CHECK(result == mat);
	}

	[Fact]
	public void TestMat44Transposed()
	{
		Mat44 mat = new Mat44(new Vec4(1, 2, 3, 4), new Vec4(5, 6, 7, 8), new Vec4(9, 10, 11, 12), new Vec4(13, 14, 15, 16));
		Mat44 result = mat.Transposed();
		CHECK(result == new Mat44(new Vec4(1, 5, 9, 13), new Vec4(2, 6, 10, 14), new Vec4(3, 7, 11, 15), new Vec4(4, 8, 12, 16)));
	}

	[Fact]
	public void TestMat44Transposed3x3()
	{
		Mat44 mat = new Mat44(new Vec4(1, 2, 3, 4), new Vec4(5, 6, 7, 8), new Vec4(9, 10, 11, 12), new Vec4(13, 14, 15, 16));
		Mat44 result = mat.Transposed3x3();
		CHECK(result == new Mat44(new Vec4(1, 5, 9, 0), new Vec4(2, 6, 10, 0), new Vec4(3, 7, 11, 0), new Vec4(0, 0, 0, 1)));
	}

	[Fact]
	public void TestMat44Multiply3x3()
	{
		Mat44 mat1 = new Mat44(new Vec4(1, 2, 3, 0), new Vec4(4, 5, 6, 0), new Vec4(7, 8, 9, 0), new Vec4(10, 11, 12, 1));
		Mat44 mat2 = new Mat44(new Vec4(13, 14, 15, 0), new Vec4(16, 17, 18, 0), new Vec4(19, 20, 21, 0), new Vec4(22, 23, 24, 1));
		Mat44 result = mat1.Multiply3x3(mat2);
		CHECK(result.GetColumn4(3) == new Vec4(0, 0, 0, 1));
		Mat44 result2 = mat1.GetRotationSafe() * mat2.GetRotationSafe();
		CHECK(result == result2);
	}

	[Fact]
	public void TestMat44Multiply3x3LeftTransposed()
	{
		Mat44 mat1 = new Mat44(new Vec4(1, 2, 3, 4), new Vec4(5, 6, 7, 8), new Vec4(9, 10, 11, 12), new Vec4(13, 14, 15, 16));
		Mat44 mat2 = new Mat44(new Vec4(17, 18, 19, 20), new Vec4(21, 22, 23, 24), new Vec4(25, 26, 27, 28), new Vec4(29, 30, 31, 32));
		Mat44 result = mat1.Multiply3x3LeftTransposed(mat2);
		CHECK(result.GetColumn4(3) == new Vec4(0, 0, 0, 1));
		Mat44 result2 = mat1.GetRotationSafe().Transposed() * mat2.GetRotationSafe();
		CHECK(result == result2);
	}

	[Fact]
	public void TestMat44Multiply3x3RightTransposed()
	{
		Mat44 mat1 = new Mat44(new Vec4(1, 2, 3, 0), new Vec4(4, 5, 6, 0), new Vec4(7, 8, 9, 0), new Vec4(10, 11, 12, 1));
		Mat44 mat2 = new Mat44(new Vec4(13, 14, 15, 0), new Vec4(16, 17, 18, 0), new Vec4(19, 20, 21, 0), new Vec4(22, 23, 24, 1));
		Mat44 result = mat1.Multiply3x3RightTransposed(mat2);
		CHECK(result.GetColumn4(3) == new Vec4(0, 0, 0, 1));
		Mat44 result2 = mat1.GetRotationSafe() * mat2.GetRotationSafe().Transposed();
		CHECK(result == result2);
	}

	[Fact]
	public void TestMat44Inversed()
	{
		Mat44 mat = new Mat44(new Vec4(2, 3, 5, 7), new Vec4(11, 13, 17, 19), new Vec4(23, 29, 31, 37), new Vec4(41, 43, 47, 53));
		Mat44 inverse = mat.Inversed();
		Mat44 identity = mat * inverse;
		CHECK(identity.IsClose(Mat44.sIdentity(), 2.0e-12f));
	}

	[Fact]
	public void TestMat44Inversed3x3()
	{
		Mat44 mat = new Mat44(new Vec4(2, 3, 5, 0), new Vec4(11, 13, 17, 0), new Vec4(23, 29, 31, 0), new Vec4(41, 43, 47, 53));
		Mat44 inverse = mat.Inversed3x3();
		CHECK(inverse.GetColumn4(3) == new Vec4(0, 0, 0, 1));
		Mat44 identity = mat.Multiply3x3(inverse);
		CHECK(identity.IsClose(Mat44.sIdentity(), 4.0e-12f));
	}

	[Fact]
	public void TestMat44SetInversed3x3()
	{
		Mat44 mat = new Mat44(new Vec4(2, 3, 5, 0), new Vec4(11, 13, 17, 0), new Vec4(23, 29, 31, 0), new Vec4(41, 43, 47, 53));

		// First test succeeding inverse
		Mat44 inverse = new Mat44();
		CHECK(inverse.SetInversed3x3(mat));
		CHECK(inverse.GetColumn4(3) == new Vec4(0, 0, 0, 1));
		Mat44 identity = mat.Multiply3x3(inverse);
		CHECK(identity.IsClose(Mat44.sIdentity(), 4.0e-12f));

		// Now make singular
		mat.SetColumn4(0, Vec4.sZero());
		CHECK(!inverse.SetInversed3x3(mat));
	}

	[Fact]
	public void TestMat44GetDeterminant3x3()
	{
		Mat44 mat = new Mat44(new Vec4(2, 3, 5, 7), new Vec4(11, 13, 17, 19), new Vec4(23, 29, 31, 37), new Vec4(41, 43, 47, 53));
		CHECK(mat.GetDeterminant3x3() == 70);
	}

	[Fact]
	public void TestMat44Adjointed3x3()
	{
		Mat44 mat = new Mat44(new Vec4(2, 3, 5, 7), new Vec4(11, 13, 17, 19), new Vec4(23, 29, 31, 37), new Vec4(41, 43, 47, 53));
		Mat44 result = mat.Adjointed3x3();
		CHECK(result == new Mat44(new Vec4(-90, 52, -14, 0), new Vec4(50, -53, 21, 0), new Vec4(20, 11, -7, 0), new Vec4(0, 0, 0, 1)));
	}

	[Fact]
	public void TestMat44RotationXYZ()
	{
		Mat44 rot = Mat44.sRotationX(0.5f * JPH_PI);
		Vec3 v = rot * new Vec3(1, 0, 0);
		CHECK(v == new Vec3(1, 0, 0));
		v = rot * new Vec3(0, 1, 0);
		CHECK_APPROX_EQUAL(v, new Vec3(0, 0, 1));
		v = rot * new Vec3(0, 0, 1);
		CHECK_APPROX_EQUAL(v, new Vec3(0, -1, 0));

		rot = Mat44.sRotationY(0.5f * JPH_PI);
		v = rot * new Vec3(1, 0, 0);
		CHECK_APPROX_EQUAL(v, new Vec3(0, 0, -1));
		v = rot * new Vec3(0, 1, 0);
		CHECK(v == new Vec3(0, 1, 0));
		v = rot * new Vec3(0, 0, 1);
		CHECK_APPROX_EQUAL(v, new Vec3(1, 0, 0));

		rot = Mat44.sRotationZ(0.5f * JPH_PI);
		v = rot * new Vec3(1, 0, 0);
		CHECK_APPROX_EQUAL(v, new Vec3(0, 1, 0));
		v = rot * new Vec3(0, 1, 0);
		CHECK_APPROX_EQUAL(v, new Vec3(-1, 0, 0));
		v = rot * new Vec3(0, 0, 1);
		CHECK(v == new Vec3(0, 0, 1));
	}

	[Fact]
	public void TestMat44RotationAxisAngle()
	{
		Mat44 r1 = Mat44.sRotationX(0.1f * JPH_PI);
		Mat44 r2 = Mat44.sRotation(new Vec3(1, 0, 0), 0.1f * JPH_PI);
		CHECK_APPROX_EQUAL(r1, r2);

		r1 = Mat44.sRotationY(0.2f * JPH_PI);
		r2 = Mat44.sRotation(new Vec3(0, 1, 0), 0.2f * JPH_PI);
		CHECK_APPROX_EQUAL(r1, r2);

		r1 = Mat44.sRotationZ(0.3f * JPH_PI);
		r2 = Mat44.sRotation(new Vec3(0, 0, 1), 0.3f * JPH_PI);
		CHECK_APPROX_EQUAL(r1, r2);
	}

	[Fact]
	public void TestMat44CrossProduct()
	{
		Vec3 v1 = new Vec3(1, 2, 3);
		Vec3 v2 = new Vec3(4, 5, 6);
		Vec3 v3 = v1.Cross(v2);
		Vec3 v4 = Mat44.sCrossProduct(v1) * v2;
		CHECK(v3 == v4);
	}

	[Fact]
	public void TestMat44OuterProduct()
	{
		Vec3 v1 = new Vec3(1, 2, 3);
		Vec3 v2 = new Vec3(4, 5, 6);
		CHECK(Mat44.sOuterProduct(v1, v2) == new Mat44(new Vec4(1 * 4, 2 * 4, 3 * 4, 0), new Vec4(1 * 5, 2 * 5, 3 * 5, 0), new Vec4(1 * 6, 2 * 6, 3 * 6, 0), new Vec4(0, 0, 0, 1)));
	}

	[Fact]
	public void TestMat44QuatLeftMultiply()
	{
		Quat p = new Quat(2, 3, 4, 1);
		Quat q = new Quat(6, 7, 8, 5);

		Quat r1 = p * q;
		Quat r2 = new Quat(Mat44.sQuatLeftMultiply(p) * q.GetXYZW());
		CHECK(r1 == r2);
	}

	[Fact]
	public void TestMat44QuatRightMultiply()
	{
		Quat p = new Quat(2, 3, 4, 1);
		Quat q = new Quat(6, 7, 8, 5);

		Quat r1 = q * p;
		Quat r2 = new Quat(Mat44.sQuatRightMultiply(p) * q.GetXYZW());
		CHECK(r1 == r2);
	}

	[Fact]
	public void TestMat44InverseRotateTranslate()
	{
		Quat rot = Quat.sRotation(new Vec3(0, 1, 0), 0.2f * JPH_PI);
		Vec3 pos = new Vec3(2, 3, 4);

		Mat44 m1 = Mat44.sRotationTranslation(rot, pos).Inversed();
		Mat44 m2 = Mat44.sInverseRotationTranslation(rot, pos);

		CHECK_APPROX_EQUAL(m1, m2);
	}

	[Fact]
	public void TestMat44InversedRotationTranslation()
	{
		Quat rot = Quat.sRotation(new Vec3(0, 1, 0), 0.2f * JPH_PI);
		Vec3 pos = new Vec3(2, 3, 4);

		Mat44 m1 = Mat44.sRotationTranslation(rot, pos).InversedRotationTranslation();
		Mat44 m2 = Mat44.sInverseRotationTranslation(rot, pos);

		CHECK_APPROX_EQUAL(m1, m2);
	}

	[Fact]
	public void TestMat44Decompose()
	{
		Mat44 rotation = Mat44.sRotationX(0.1f * JPH_PI) * Mat44.sRotationZ(0.2f * JPH_PI);
		Vec3 scale = new Vec3(-1, 2, 3);
		Mat44 mat = rotation * Mat44.sScale(scale);
		CHECK(mat.GetDeterminant3x3() < 0); // Left handed

		Vec3 new_scale;
		Mat44 new_rotation = mat.Decompose(new_scale);
		CHECK(new_rotation.GetDeterminant3x3() > 0); // Right handed

		Mat44 mat2 = new_rotation * Mat44.sScale(new_scale);
		CHECK(mat.IsClose(mat2));
	}

	[Fact]
	public void TestMat44PrePostScaled()
	{
		Mat44 m = new Mat44(new Vec4(2, 3, 4, 0), new Vec4(5, 6, 7, 0), new Vec4(8, 9, 10, 0), new Vec4(11, 12, 13, 1));
		Vec3 v = new Vec3(14, 15, 16);

		CHECK(m.PreScaled(v) == m * Mat44.sScale(v));
		CHECK(m.PostScaled(v) == Mat44.sScale(v) * m);
	}

	[Fact]
	public void TestMat44PrePostTranslated()
	{
		Mat44 m = new Mat44(new Vec4(2, 3, 4, 0), new Vec4(5, 6, 7, 0), new Vec4(8, 9, 10, 0), new Vec4(11, 12, 13, 1));
		Vec3 v = new Vec3(14, 15, 16);

		CHECK(m.PreTranslated(v) == m * Mat44.sTranslation(v));
		CHECK(m.PostTranslated(v) == Mat44.sTranslation(v) * m);
	}

	[Fact]
	public void TestMat44Decompose_2()
	{
		// Create a rotation/translation matrix
		Quat rot = Quat.sRotation(new Vec3(1, 1, 1).Normalized(), 0.2f * JPH_PI);
		Vec3 pos = new Vec3(2, 3, 4);
		Mat44 rotation_translation = Mat44.sRotationTranslation(rot, pos);

		// Scale the matrix
		Vec3 scale = new Vec3(2, 1, 3);
		Mat44 m1 = rotation_translation * Mat44.sScale(scale);

		// Decompose scale
		Vec3 scale_out;
		Mat44 m2 = m1.Decompose(scale_out);

		// Check individual components
		CHECK_APPROX_EQUAL(rotation_translation, m2);
		CHECK_APPROX_EQUAL(scale, scale_out);
	}

	[Fact]
	public void TestMat44DecomposeSkewed()
	{
		// Create a rotation/translation matrix
		Quat rot = Quat.sRotation(new Vec3(1, 1, 1).Normalized(), 0.2f * JPH_PI);
		Vec3 pos = new Vec3(2, 3, 4);
		Mat44 rotation_translation = Mat44.sRotationTranslation(rot, pos);

		// Skew the matrix by applying a non-uniform scale
		Mat44 skewed_rotation_translation = Mat44.sScale(new Vec3(1.0f, 0.99f, 0.98f)) * rotation_translation;
		float val = skewed_rotation_translation.GetAxisX().Cross(skewed_rotation_translation.GetAxisY()).Dot(skewed_rotation_translation.GetAxisZ());
		CHECK(Math.Abs(val - 1.0f) > 0.01f); // Check not matrix is no longer perpendicular

		// Scale the matrix
		Vec3 scale = new Vec3(2, 1, 3);
		Mat44 m1 = skewed_rotation_translation * Mat44.sScale(scale);

		// Decompose scale
		Vec3 scale_out;
		Mat44 m2 = m1.Decompose(scale_out);

		// Check individual components
		CHECK_APPROX_EQUAL(m2.GetAxisX(), skewed_rotation_translation.GetAxisX().Normalized()); // Check X axis didn't change
		CHECK_APPROX_EQUAL(m2.GetAxisY(), skewed_rotation_translation.GetAxisY().Normalized(), 0.003f); // Y axis may move a bit
		CHECK_APPROX_EQUAL(m2.GetAxisZ(), skewed_rotation_translation.GetAxisZ().Normalized(), 0.02f); // Z axis may move a bit
		CHECK_APPROX_EQUAL(m2.GetAxisX().Cross(m2.GetAxisY()).Dot(m2.GetAxisZ()), 1.0f); // Check perpendicular
		CHECK_APPROX_EQUAL(scale, scale_out, 0.05f); // Scale may change a bit
	}

	[Fact]
	public void TestDMat44GetQuaternion()
	{
		Quat rot = Quat.sRotation(new Vec3(1, 1, 1).Normalized(), 0.2f * JPH_PI);
		Mat44 mat = Mat44.sRotation(rot);
		CHECK_APPROX_EQUAL(mat.GetQuaternion(), rot);
	}

	[Fact]
	public void TestDMat44ConvertToString()
	{
		Mat44 v = new Mat44(new Vec4(1, 2, 3, 4), new Vec4(5, 6, 7, 8), new Vec4(9, 10, 11, 12), new Vec4(13, 14, 15, 16));
		CHECK(ConvertToString(v) == "1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16");
	}
}
