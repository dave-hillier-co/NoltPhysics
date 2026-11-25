// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2022 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// TEST_SUITE("DMat44Tests")
public class DMat44Tests
{
	[Fact]
	public void TestDMat44Zero()
	{
		DMat44 zero = DMat44.sZero();

		CHECK(zero == new DMat44(new Vec4(0, 0, 0, 0), new Vec4(0, 0, 0, 0), new Vec4(0, 0, 0, 0), new DVec3(0, 0, 0)));
		CHECK(zero.GetAxisX() == Vec3.sZero());
		CHECK(zero.GetAxisY() == Vec3.sZero());
		CHECK(zero.GetAxisZ() == Vec3.sZero());
		CHECK(zero.GetTranslation() == DVec3.sZero());
	}

	[Fact]
	public void TestDMat44Identity()
	{
		DMat44 identity = DMat44.sIdentity();

		CHECK(identity == new DMat44(new Vec4(1, 0, 0, 0), new Vec4(0, 1, 0, 0), new Vec4(0, 0, 1, 0), new DVec3(0, 0, 0)));

		// Check non-equality
		CHECK(identity != new DMat44(new Vec4(0, 0, 0, 0), new Vec4(0, 1, 0, 0), new Vec4(0, 0, 1, 0), new DVec3(0, 0, 0)));
		CHECK(identity != new DMat44(new Vec4(1, 0, 0, 0), new Vec4(0, 0, 0, 0), new Vec4(0, 0, 1, 0), new DVec3(0, 0, 0)));
		CHECK(identity != new DMat44(new Vec4(1, 0, 0, 0), new Vec4(0, 1, 0, 0), new Vec4(0, 0, 0, 0), new DVec3(0, 0, 0)));
		CHECK(identity != new DMat44(new Vec4(1, 0, 0, 0), new Vec4(0, 1, 0, 0), new Vec4(0, 0, 1, 0), new DVec3(1, 0, 0)));
	}

	[Fact]
	public void TestDMat44Construct()
	{
		DMat44 mat = new DMat44(new Vec4(1, 2, 3, 4), new Vec4(5, 6, 7, 8), new Vec4(9, 10, 11, 12), new DVec3(13, 14, 15));

		CHECK(mat.GetColumn4(0) == new Vec4(1, 2, 3, 4));
		CHECK(mat.GetColumn4(1) == new Vec4(5, 6, 7, 8));
		CHECK(mat.GetColumn4(2) == new Vec4(9, 10, 11, 12));
		CHECK(mat.GetTranslation() == new DVec3(13, 14, 15));

		DMat44 mat2 = new DMat44(mat);

		CHECK(mat2.GetColumn4(0) == new Vec4(1, 2, 3, 4));
		CHECK(mat2.GetColumn4(1) == new Vec4(5, 6, 7, 8));
		CHECK(mat2.GetColumn4(2) == new Vec4(9, 10, 11, 12));
		CHECK(mat2.GetTranslation() == new DVec3(13, 14, 15));
	}

	[Fact]
	public void TestDMat44Scale()
	{
		CHECK(DMat44.sScale(new Vec3(2, 3, 4)) == new DMat44(new Vec4(2, 0, 0, 0), new Vec4(0, 3, 0, 0), new Vec4(0, 0, 4, 0), new DVec3(0, 0, 0)));
	}

	[Fact]
	public void TestDMat44Rotation()
	{
		DMat44 mat = new DMat44(new Vec4(1, 2, 3, 4), new Vec4(5, 6, 7, 8), new Vec4(9, 10, 11, 12), new DVec3(13, 14, 15));
		CHECK(mat.GetRotation() == new Mat44(new Vec4(1, 2, 3, 4), new Vec4(5, 6, 7, 8), new Vec4(9, 10, 11, 12), new Vec4(0, 0, 0, 1)));
	}

	[Fact]
	public void TestMat44SetRotation()
	{
		DMat44 mat = new DMat44(new Vec4(1, 2, 3, 4), new Vec4(5, 6, 7, 8), new Vec4(9, 10, 11, 12), new DVec3(13, 14, 15));
		Mat44 mat2 = new Mat44(new Vec4(17, 18, 19, 20), new Vec4(21, 22, 23, 24), new Vec4(25, 26, 27, 28), new Vec4(29, 30, 31, 32));

		mat.SetRotation(mat2);
		CHECK(mat == new DMat44(new Vec4(17, 18, 19, 20), new Vec4(21, 22, 23, 24), new Vec4(25, 26, 27, 28), new DVec3(13, 14, 15)));
	}

	[Fact]
	public void TestDMat44Rotation_2()
	{
		Quat q = Quat.sRotation(new Vec3(1, 1, 1).Normalized(), 0.2f * JPH_PI);
		CHECK(DMat44.sRotation(q).ToMat44() == Mat44.sRotation(q));
	}

	[Fact]
	public void TestDMat44Translation()
	{
		CHECK(DMat44.sTranslation(new DVec3(1, 2, 3)) == new DMat44(new Vec4(1, 0, 0, 0), new Vec4(0, 1, 0, 0), new Vec4(0, 0, 1, 0), new DVec3(1, 2, 3)));
	}

	[Fact]
	public void TestDMat44RotationTranslation()
	{
		Quat q = Quat.sRotation(new Vec3(1, 1, 1).Normalized(), 0.2f * JPH_PI);
		CHECK(DMat44.sRotationTranslation(q, new DVec3(1, 2, 3)).ToMat44() == Mat44.sRotationTranslation(q, new Vec3(1, 2, 3)));
	}

	[Fact]
	public void TestDMat44MultiplyMat44()
	{
		DMat44 mat = new DMat44(new Vec4(1, 2, 3, 0), new Vec4(5, 6, 7, 0), new Vec4(9, 10, 11, 0), new DVec3(13, 14, 15));
		Mat44 mat2 = new Mat44(new Vec4(17, 18, 19, 0), new Vec4(21, 22, 23, 0), new Vec4(25, 26, 27, 0), new Vec4(29, 30, 31, 1));

		DMat44 result = mat * mat2;
		CHECK(result == new DMat44(new Vec4(278, 332, 386, 0), new Vec4(338, 404, 470, 0), new Vec4(398, 476, 554, 0), new DVec3(471, 562, 653)));
	}

	[Fact]
	public void TestDMat44MultiplyDMat44()
	{
		DMat44 mat = new DMat44(new Vec4(1, 2, 3, 0), new Vec4(5, 6, 7, 0), new Vec4(9, 10, 11, 0), new DVec3(13, 14, 15));
		DMat44 mat2 = new DMat44(new Vec4(17, 18, 19, 0), new Vec4(21, 22, 23, 0), new Vec4(25, 26, 27, 0), new DVec3(29, 30, 31));

		DMat44 result = mat * mat2;
		CHECK(result == new DMat44(new Vec4(278, 332, 386, 0), new Vec4(338, 404, 470, 0), new Vec4(398, 476, 554, 0), new DVec3(471, 562, 653)));
	}

	[Fact]
	public void TestDMat44MultiplyVec3()
	{
		DMat44 mat = new DMat44(new Vec4(1, 2, 3, 4), new Vec4(5, 6, 7, 8), new Vec4(9, 10, 11, 12), new DVec3(13, 14, 15));
		Vec3 vec = new Vec3(17, 18, 19);

		DVec3 result = mat * new DVec3(vec);
		CHECK(result == new DVec3(291, 346, 401));

		DVec3 result2 = mat * vec;
		CHECK(result2 == new DVec3(291, 346, 401));

		Vec3 result3 = mat.Multiply3x3(vec);
		CHECK(result3 == new Vec3(278, 332, 386));

		Vec3 result4 = mat.Multiply3x3Transposed(vec);
		CHECK(result4 == new Vec3(110, 326, 542));
	}

	[Fact]
	public void TestDMat44Inversed()
	{
		DMat44 mat = new DMat44(new Vec4(1, 16, 2, 0), new Vec4(2, 8, 4, 0), new Vec4(8, 4, 1, 0), new DVec3(4, 2, 8));
		DMat44 inverse = mat.Inversed();
		DMat44 identity = mat * inverse;
		CHECK_APPROX_EQUAL(identity, DMat44.sIdentity());
	}

	[Fact]
	public void TestDMat44InverseRotateTranslate()
	{
		Quat rot = Quat.sRotation(new Vec3(0, 1, 0), 0.2f * JPH_PI);
		DVec3 pos = new DVec3(2, 3, 4);

		DMat44 m1 = DMat44.sRotationTranslation(rot, pos).Inversed();
		DMat44 m2 = DMat44.sInverseRotationTranslation(rot, pos);

		CHECK_APPROX_EQUAL(m1, m2);
	}

	[Fact]
	public void TestDMat44InversedRotationTranslation()
	{
		Quat rot = Quat.sRotation(new Vec3(0, 1, 0), 0.2f * JPH_PI);
		DVec3 pos = new DVec3(2, 3, 4);

		DMat44 m1 = DMat44.sRotationTranslation(rot, pos).InversedRotationTranslation();
		DMat44 m2 = DMat44.sInverseRotationTranslation(rot, pos);

		CHECK_APPROX_EQUAL(m1, m2);
	}

	[Fact]
	public void TestDMat44PrePostScaled()
	{
		DMat44 m = new DMat44(new Vec4(2, 3, 4, 0), new Vec4(5, 6, 7, 0), new Vec4(8, 9, 10, 0), new DVec3(11, 12, 13));
		Vec3 v = new Vec3(14, 15, 16);

		CHECK(m.PreScaled(v) == m * DMat44.sScale(v));
		CHECK(m.PostScaled(v) == DMat44.sScale(v) * m);
	}

	[Fact]
	public void TestDMat44PrePostTranslated()
	{
		DMat44 m = new DMat44(new Vec4(2, 3, 4, 0), new Vec4(5, 6, 7, 0), new Vec4(8, 9, 10, 0), new DVec3(11, 12, 13));
		Vec3 v = new Vec3(14, 15, 16);

		CHECK_APPROX_EQUAL(m.PreTranslated(v), m * DMat44.sTranslation(new DVec3(v)));
		CHECK_APPROX_EQUAL(m.PostTranslated(v), DMat44.sTranslation(new DVec3(v)) * m);
	}

	[Fact]
	public void TestDMat44Decompose()
	{
		// Create a rotation/translation matrix
		Quat rot = Quat.sRotation(new Vec3(1, 1, 1).Normalized(), 0.2f * JPH_PI);
		DVec3 pos = new DVec3(2, 3, 4);
		DMat44 rotation_translation = DMat44.sRotationTranslation(rot, pos);

		// Scale the matrix
		Vec3 scale = new Vec3(2, 1, 3);
		DMat44 m1 = rotation_translation * DMat44.sScale(scale);

		// Decompose scale
		Vec3 scale_out;
		DMat44 m2 = m1.Decompose(scale_out);

		// Check individual components
		CHECK_APPROX_EQUAL(rotation_translation, m2);
		CHECK_APPROX_EQUAL(scale, scale_out);
	}

	[Fact]
	public void TestDMat44ToMat44()
	{
		DMat44 mat = new DMat44(new Vec4(1, 2, 3, 4), new Vec4(5, 6, 7, 8), new Vec4(9, 10, 11, 12), new DVec3(13, 14, 15));
		CHECK(mat.ToMat44() == new Mat44(new Vec4(1, 2, 3, 4), new Vec4(5, 6, 7, 8), new Vec4(9, 10, 11, 12), new Vec4(13, 14, 15, 1)));
	}

	[Fact]
	public void TestDMat44Column()
	{
		DMat44 mat = DMat44.sZero();
		mat.SetColumn4(0, new Vec4(1, 2, 3, 4));
		CHECK(mat.GetColumn4(0) == new Vec4(1, 2, 3, 4));
		mat.SetColumn3(0, new Vec3(5, 6, 7));
		CHECK(mat.GetColumn3(0) == new Vec3(5, 6, 7));
		CHECK(mat.GetColumn4(0) == new Vec4(5, 6, 7, 0));

		mat.SetAxisX(new Vec3(8, 9, 10));
		mat.SetAxisY(new Vec3(11, 12, 13));
		mat.SetAxisZ(new Vec3(14, 15, 16));
		mat.SetTranslation(new DVec3(17, 18, 19));
		CHECK(mat.GetAxisX() == new Vec3(8, 9, 10));
		CHECK(mat.GetAxisY() == new Vec3(11, 12, 13));
		CHECK(mat.GetAxisZ() == new Vec3(14, 15, 16));
		CHECK(mat.GetTranslation() == new DVec3(17, 18, 19));
	}

	[Fact]
	public void TestDMat44Transposed()
	{
		DMat44 mat = new DMat44(new Vec4(1, 2, 3, 4), new Vec4(5, 6, 7, 8), new Vec4(9, 10, 11, 12), new DVec3(13, 14, 15));
		Mat44 result = mat.Transposed3x3();
		CHECK(result == new Mat44(new Vec4(1, 5, 9, 0), new Vec4(2, 6, 10, 0), new Vec4(3, 7, 11, 0), new Vec4(0, 0, 0, 1)));
	}

	[Fact]
	public void TestDMat44GetQuaternion()
	{
		Quat rot = Quat.sRotation(new Vec3(1, 1, 1).Normalized(), 0.2f * JPH_PI);
		DMat44 mat = DMat44.sRotation(rot);
		CHECK_APPROX_EQUAL(mat.GetQuaternion(), rot);
	}

	[Fact]
	public void TestDMat44PrePostTranslated_2()
	{
		DMat44 m = new DMat44(new Vec4(2, 3, 4, 0), new Vec4(5, 6, 7, 0), new Vec4(8, 9, 10, 0), new DVec3(11, 12, 13));
		DVec3 v = new DVec3(14, 15, 16);

		CHECK(m.PreTranslated(v) == m * DMat44.sTranslation(v));
		CHECK(m.PostTranslated(v) == DMat44.sTranslation(v) * m);
	}

	[Fact]
	public void TestDMat44ConvertToString()
	{
		DMat44 v = new DMat44(new Vec4(1, 2, 3, 4), new Vec4(5, 6, 7, 8), new Vec4(9, 10, 11, 12), new DVec3(13, 14, 15));
		CHECK(ConvertToString(v) == "1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15");
	}
}
