// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using Nolt.Tests;

namespace Nolt;

public class QuatTests
{
	[Fact]
	public void TestQuatSetXYZW()
	{
		Quat q = new(0, 0, 0, 0);
		CHECK(q == new Quat(0, 0, 0, 0));
		q.SetX(1);
		q.SetY(2);
		q.SetZ(3);
		q.SetW(4);
		CHECK(q == new Quat(1, 2, 3, 4));

		q.Set(4, 3, 2, 1);
		CHECK(q == new Quat(4, 3, 2, 1));
	}

	[Fact]
	public void TestQuatEqual()
	{
		CHECK(new Quat(1, 2, 3, 4) == new Quat(1, 2, 3, 4));
		CHECK(new Quat(1, 2, 3, 4) != new Quat(0, 2, 3, 4));
		CHECK(new Quat(1, 2, 3, 4) != new Quat(1, 0, 3, 4));
		CHECK(new Quat(1, 2, 3, 4) != new Quat(1, 2, 0, 4));
		CHECK(new Quat(1, 2, 3, 4) != new Quat(1, 2, 3, 0));
	}

	[Fact]
	public void TestQuatZero()
	{
		Quat zero = Quat.Zero();
		CHECK(zero == new Quat(0, 0, 0, 0));
	}

	[Fact]
	public void TestQuatIdentity()
	{
		Quat identity = Quat.Identity();

		CHECK_APPROX_EQUAL(identity.GetX(), 0.0f);
		CHECK_APPROX_EQUAL(identity.GetY(), 0.0f);
		CHECK_APPROX_EQUAL(identity.GetZ(), 0.0f);
		CHECK_APPROX_EQUAL(identity.GetW(), 1.0f);
	}

	[Fact]
	public void TestQuatIsNaN()
	{
		CHECK(new Quat(float.NaN, 0, 0, 0).IsNaN());
		CHECK(new Quat(0, float.NaN, 0, 0).IsNaN());
		CHECK(new Quat(0, 0, float.NaN, 0).IsNaN());
		CHECK(new Quat(0, 0, 0, float.NaN).IsNaN());
	}

	[Fact]
	public void TestQuatOperators()
	{
		CHECK(-new Quat(1, 2, 3, 4) == new Quat(-1, -2, -3, -4));
		CHECK(new Quat(1, 2, 3, 4) + new Quat(5, 6, 7, 8) == new Quat(6, 8, 10, 12));
		CHECK(new Quat(5, 6, 7, 8) - new Quat(4, 3, 2, 1) == new Quat(1, 3, 5, 7));
		CHECK(new Quat(1, 2, 3, 4) * 5.0f == new Quat(5, 10, 15, 20));
		CHECK(5.0f * new Quat(1, 2, 3, 4) == new Quat(5, 10, 15, 20));
		CHECK(new Quat(2, 4, 6, 8) / 2.0f == new Quat(1, 2, 3, 4));

		Quat v = new(1, 2, 3, 4);
		v += new Quat(5, 6, 7, 8);
		CHECK(v == new Quat(6, 8, 10, 12));
		v -= new Quat(4, 3, 2, 1);
		CHECK(v == new Quat(2, 5, 8, 11));
		v *= 2.0f;
		CHECK(v == new Quat(4, 10, 16, 22));
		v /= 2.0f;
		CHECK(v == new Quat(2, 5, 8, 11));
	}

	[Fact]
	public void TestQuatPerpendicular()
	{
		Quat q1 = new(1, 2, 3, 4);
		CHECK(q1.GetPerpendicular().Dot(q1) == 0.0f);

		Quat q2 = new(-5, 4, -3, 2);
		CHECK(q2.GetPerpendicular().Dot(q2) == 0.0f);
	}

	[Fact]
	public void TestQuatNormalized()
	{
		CHECK(new Quat(1, 0, 0, 0).IsNormalized());
		CHECK(new Quat(-0.7071067f, 0.7071067f, 0, 0).IsNormalized());
		CHECK(new Quat(0.5773502f, -0.5773502f, 0.5773502f, 0).IsNormalized());
		CHECK(new Quat(0.5f, -0.5f, 0.5f, -0.5f).IsNormalized());
		CHECK(!new Quat(2, 0, 0, 0).IsNormalized());
		CHECK(!new Quat(0, 2, 0, 0).IsNormalized());
		CHECK(!new Quat(0, 0, 2, 0).IsNormalized());
		CHECK(!new Quat(0, 0, 0, 2).IsNormalized());
	}

	[Fact]
	public void TestQuatConvertMatrix()
	{
		var random = new UnitTestRandom();
		var zeroToTwoPi = new UniformRealDistribution<float>(0.0f, 2.0f * JPH_PI);
		for (int i = 0; i < 1000; ++i)
		{
			Vec3 axis = Vec3.Random(random);
			float angle = zeroToTwoPi.Invoke(random);

			Mat44 m1 = Mat44.Rotation(axis, angle);
			Quat q1 = m1.GetQuaternion();
			Quat q2 = Quat.Rotation(axis, angle);
			CHECK_APPROX_EQUAL(q1, q2);
			Mat44 m2 = Mat44.Rotation(q2);
			CHECK_APPROX_EQUAL(m1, m2);
		}
	}

	[Fact]
	public void TestQuatMultiplyVec3()
	{
		var random = new UnitTestRandom();
		var zeroToTwoPi = new UniformRealDistribution<float>(0.0f, 2.0f * JPH_PI);
		for (int i = 0; i < 1000; ++i)
		{
			Vec3 axis = Vec3.Random(random);
			float angle = zeroToTwoPi.Invoke(random);
			Mat44 m1 = Mat44.Rotation(axis, angle);
			Quat q1 = Quat.Rotation(axis, angle);

			Vec3 rv = 10.0f * Vec3.Random(random);
			Vec3 r1 = m1 * rv;
			Vec3 r2 = q1 * rv;
			CHECK_APPROX_EQUAL(r1, r2, 1.0e-5f);

			Vec3 r3 = q1.InverseRotate(r2);
			CHECK_APPROX_EQUAL(r3, rv, 1.0e-5f);
		}
	}

	[Fact]
	public void TestQuatRotateAxisXYZ()
	{
		var random = new UnitTestRandom();
		var zeroToTwoPi = new UniformRealDistribution<float>(0.0f, 2.0f * JPH_PI);
		for (int i = 0; i < 1000; ++i)
		{
			Vec3 axis = Vec3.Random(random);
			float angle = zeroToTwoPi.Invoke(random);
			Quat q1 = Quat.Rotation(axis, angle);

			Vec3 r1 = q1 * Vec3.AxisX();
			Vec3 r2 = q1.RotateAxisX();
			CHECK_APPROX_EQUAL(r1, r2, 1.0e-5f);

			r1 = q1 * Vec3.AxisY();
			r2 = q1.RotateAxisY();
			CHECK_APPROX_EQUAL(r1, r2, 1.0e-5f);

			r1 = q1 * Vec3.AxisZ();
			r2 = q1.RotateAxisZ();
			CHECK_APPROX_EQUAL(r1, r2, 1.0e-5f);
		}
	}

	[Fact]
	public void TestQuatMultiplyQuat()
	{
		{
			// We use a right handed system, so test that: i * j = k
			Quat r1 = new Quat(1, 0, 0, 0) * new Quat(0, 1, 0, 0);
			Quat r2 = new(0, 0, 1, 0);
			CHECK(r1.IsClose(r2));
		}

		{
			// Test: j * i = -k
			Quat r1 = new Quat(0, 1, 0, 0) * new Quat(1, 0, 0, 0);
			Quat r2 = new(0, 0, -1, 0);
			CHECK(r1.IsClose(r2));
		}

		{
			// Test predefined multiplication
			Quat r1 = new Quat(2, 3, 4, 1) * new Quat(6, 7, 8, 5);
			Quat r2 = new(12, 30, 24, -60);
			CHECK(r1.IsClose(r2));
		}

		// Compare random matrix multiplications with quaternion multiplications
		var random = new UnitTestRandom();
		var zeroToTwoPi = new UniformRealDistribution<float>(0.0f, 2.0f * JPH_PI);
		for (int i = 0; i < 1000; ++i)
		{
			Vec3 axis1 = Vec3.Random(random);
			float angle1 = zeroToTwoPi.Invoke(random);
			Quat q1 = Quat.Rotation(axis1, angle1);
			Mat44 m1 = Mat44.Rotation(axis1, angle1);

			Vec3 axis2 = Vec3.Random(random);
			float angle2 = zeroToTwoPi.Invoke(random);
			Quat q2 = Quat.Rotation(axis2, angle2);
			Mat44 m2 = Mat44.Rotation(axis2, angle2);

			Quat r1 = q1 * q2;
			Quat r2 = (m1 * m2).GetQuaternion();

			CHECK_APPROX_EQUAL(r1, r2);
		}
	}

	[Fact]
	public void TestQuatRotationAxisAngle()
	{
		Mat44 r1 = Mat44.Rotation(new Vec3(1, 0, 0), 0.1f * JPH_PI);
		Mat44 r2 = Mat44.Rotation(Quat.Rotation(new Vec3(1, 0, 0), 0.1f * JPH_PI));
		CHECK_APPROX_EQUAL(r1, r2);

		r1 = Mat44.Rotation(new Vec3(0, 1, 0), 0.2f * JPH_PI);
		r2 = Mat44.Rotation(Quat.Rotation(new Vec3(0, 1, 0), 0.2f * JPH_PI));
		CHECK_APPROX_EQUAL(r1, r2);

		r1 = Mat44.Rotation(new Vec3(0, 0, 1), 0.3f * JPH_PI);
		r2 = Mat44.Rotation(Quat.Rotation(new Vec3(0, 0, 1), 0.3f * JPH_PI));
		CHECK_APPROX_EQUAL(r1, r2);
	}

	[Fact]
	public void TestQuatGetAxisAngle()
	{
		// Test identity rotation
		{
			Vec3 axis = new();
			float angle;
			Quat.Identity().GetAxisAngle(out axis, out angle);
			CHECK_APPROX_EQUAL(Vec3.Zero(), axis);
			CHECK_APPROX_EQUAL(0.0f, angle);
		}

		{
			Vec3 axis = new();
			float angle;
			(-Quat.Identity()).GetAxisAngle(out axis, out angle);
			CHECK_APPROX_EQUAL(Vec3.Zero(), axis);
			CHECK_APPROX_EQUAL(0.0f, angle);
		}

		// Test positive rotation
		Quat q1 = Quat.Rotation(new Vec3(0, 1, 0), 0.2f * JPH_PI);

		{
			Vec3 axis = new();
			float angle;
			q1.GetAxisAngle(out axis, out angle);
			CHECK_APPROX_EQUAL(new Vec3(0, 1, 0), axis);
			CHECK_APPROX_EQUAL(0.2f * JPH_PI, angle, 1.0e-5f);
		}

		{
			Vec3 axis = new();
			float angle;
			(-q1).GetAxisAngle(out axis, out angle);
			CHECK_APPROX_EQUAL(new Vec3(0, 1, 0), axis);
			CHECK_APPROX_EQUAL(0.2f * JPH_PI, angle, 1.0e-5f);
		}

		// Test negative rotation
		Quat q2 = Quat.Rotation(new Vec3(0, 1, 0), -0.2f * JPH_PI);

		{
			Vec3 axis = new();
			float angle;
			q2.GetAxisAngle(out axis, out angle);
			CHECK_APPROX_EQUAL(new Vec3(0, -1, 0), axis);
			CHECK_APPROX_EQUAL(0.2f * JPH_PI, angle, 1.0e-5f);
		}

		{
			Vec3 axis = new();
			float angle;
			(-q2).GetAxisAngle(out axis, out angle);
			CHECK_APPROX_EQUAL(new Vec3(0, -1, 0), axis);
			CHECK_APPROX_EQUAL(0.2f * JPH_PI, angle, 1.0e-5f);
		}

		// Test keeping range between [0, PI]
		Quat q3 = Quat.Rotation(new Vec3(0, 1, 0), 1.1f * JPH_PI);

		{
			Vec3 axis = new();
			float angle;
			q3.GetAxisAngle(out axis, out angle);
			CHECK_APPROX_EQUAL(new Vec3(0, -1, 0), axis);
			CHECK_APPROX_EQUAL(0.9f * JPH_PI, angle, 1.0e-5f);
		}

		{
			Vec3 axis = new();
			float angle;
			(-q3).GetAxisAngle(out axis, out angle);
			CHECK_APPROX_EQUAL(new Vec3(0, -1, 0), axis);
			CHECK_APPROX_EQUAL(0.9f * JPH_PI, angle, 1.0e-5f);
		}
	}

	[Fact]
	public void TestQuatGetAngularVelocity()
	{
		const float DeltaTime = 1.0f / 60.0f;

		var random = new UnitTestRandom();
		var angleRange = new UniformRealDistribution<float>(-JPH_PI, JPH_PI);
		for (int i = 0; i < 1000; ++i)
		{
			Vec3 axis = Vec3.Random(random);
			float angle = angleRange.Invoke(random);
			Vec3 expectedAngularVelocity = axis * angle / DeltaTime;

			Quat q = Quat.Rotation(axis, angle);

			float maxError = 2.0e-4f * expectedAngularVelocity.Length();

			Vec3 angularVelocity = q.GetAngularVelocity(DeltaTime);
			CHECK_APPROX_EQUAL(angularVelocity, expectedAngularVelocity, maxError);

			angularVelocity = (-q).GetAngularVelocity(DeltaTime);
			CHECK_APPROX_EQUAL(angularVelocity, expectedAngularVelocity, maxError);
		}

		const float SmallAngle = 1.0e-6f;

		// Test very small angles
		{
			Quat q = Quat.Rotation(Vec3.AxisX(), SmallAngle);
			Vec3 angularVelocity = q.GetAngularVelocity(DeltaTime);
			CHECK_APPROX_EQUAL(angularVelocity, new Vec3(SmallAngle / DeltaTime, 0, 0), 1.0e-5f * SmallAngle);
		}

		{
			Quat q = Quat.Rotation(-Vec3.AxisY(), SmallAngle);
			Vec3 angularVelocity = q.GetAngularVelocity(DeltaTime);
			CHECK_APPROX_EQUAL(angularVelocity, new Vec3(0, -SmallAngle / DeltaTime, 0), 1.0e-5f * SmallAngle);
		}

		{
			Quat q = -Quat.Rotation(Vec3.AxisZ(), -SmallAngle);
			Vec3 angularVelocity = q.GetAngularVelocity(DeltaTime);
			CHECK_APPROX_EQUAL(angularVelocity, new Vec3(0, 0, -SmallAngle / DeltaTime), 1.0e-5f * SmallAngle);
		}
	}

	[Fact]
	public void TestQuatInverse()
	{
		var random = new UnitTestRandom();
		var zeroToTwoPi = new UniformRealDistribution<float>(0.0f, 2.0f * JPH_PI);
		for (int i = 0; i < 1000; ++i)
		{
			Vec3 axis = Vec3.Random(random);
			float angle = zeroToTwoPi.Invoke(random);

			Quat q1 = Quat.Rotation(axis, angle);
			Quat q2 = q1.Inversed();

			CHECK_APPROX_EQUAL(Quat.Identity(), q1 * q2);
		}
	}

	[Fact]
	public void TestQuatConjugate()
	{
		CHECK(new Quat(1, 2, 3, 4).Conjugated() == new Quat(-1, -2, -3, 4));
		CHECK(new Quat(-1, -2, -3, -4).Conjugated() == new Quat(1, 2, 3, -4));
	}

	[Fact]
	public void TestQuatEnsureWPositive()
	{
		CHECK(new Quat(1, -2, 3, -4).EnsureWPositive() == new Quat(-1, 2, -3, 4));
		CHECK(new Quat(-4, 5, -6, 7).EnsureWPositive() == new Quat(-4, 5, -6, 7));
		CHECK(new Quat(1, 2, 3, 0).EnsureWPositive() == new Quat(1, 2, 3, 0));
	}

	[Fact]
	public void TestQuatStoreFloat3()
	{
		Float3 q1 = new();
		new Quat(0.7071067f, 0, 0, -0.7071067f).StoreFloat3(out q1);
		CHECK(q1 == new Float3(-0.7071067f, 0, 0));

		Float3 q2 = new();
		new Quat(0, 0.7071067f, 0, 0.7071067f).StoreFloat3(out q2);
		CHECK(q2 == new Float3(0, 0.7071067f, 0));

		Float3 q3 = new();
		new Quat(0, 0, 1, 0).StoreFloat3(out q3);
		CHECK(q3 == new Float3(0, 0, 1));
	}

	[Fact]
	public void TestQuatGetTwistAxis()
	{
		Quat q1 = Quat.Rotation(Vec3.AxisX(), DegreesToRadians(-10.0f));
		Quat q2 = Quat.Rotation(Vec3.AxisY(), DegreesToRadians(20.0f));
		Quat q = q1 * q2;

		Quat twist1 = q.GetTwist(Vec3.AxisX());
		CHECK_APPROX_EQUAL(twist1, q1);
		Quat swing1 = twist1.Inversed() * q;
		CHECK_APPROX_EQUAL(swing1, q2);
		Quat twist2 = swing1.GetTwist(Vec3.AxisY());
		CHECK_APPROX_EQUAL(twist2, q2);
		Quat swing2 = twist2.Inversed() * swing1;
		CHECK_APPROX_EQUAL(swing2, Quat.Identity());

		CHECK(Quat.Zero().GetTwist(Vec3.AxisX()) == Quat.Identity());
	}

	[Fact]
	public void TestQuatGetRotationAngle()
	{
		Quat q1 = Quat.Rotation(Vec3.AxisX(), DegreesToRadians(-10.0f));
		Quat q2 = Quat.Rotation(Vec3.AxisY(), DegreesToRadians(20.0f));
		Quat q3 = Quat.Rotation(Vec3.AxisZ(), DegreesToRadians(-95.0f));

		float a = q1.GetRotationAngle(Vec3.AxisX());
		CHECK_APPROX_EQUAL(a, DegreesToRadians(-10.0f), 1.0e-5f);

		a = q2.GetRotationAngle(Vec3.AxisY());
		CHECK_APPROX_EQUAL(a, DegreesToRadians(20.0f), 1.0e-5f);

		a = q3.GetRotationAngle(Vec3.AxisZ());
		CHECK_APPROX_EQUAL(a, DegreesToRadians(-95.0f), 1.0e-5f);

		a = (q1 * q2).GetRotationAngle(Vec3.AxisX());
		CHECK_APPROX_EQUAL(a, DegreesToRadians(-10.0f), 1.0e-5f);

		a = (q3 * q1).GetRotationAngle(Vec3.AxisX());
		CHECK_APPROX_EQUAL(a, DegreesToRadians(-10.0f), 1.0e-5f);
	}

	[Fact]
	public void TestQuatEulerAngles()
	{
		var random = new UnitTestRandom();

		// Pitch clamped to +/- 85 degrees to avoid gimbal lock singularity near +/- 90 degrees
		var fullRange = new UniformRealDistribution<float>(DegreesToRadians(-180.0f), DegreesToRadians(180.0f));
		var pitchRange = new UniformRealDistribution<float>(DegreesToRadians(-85.0f), DegreesToRadians(85.0f));

		// i == -1 runs a fixed regression case before random cases
		Vec3 fixedInput = new(DegreesToRadians(-10.0f), DegreesToRadians(20.0f), DegreesToRadians(-95.0f));
		for (int i = -1; i < 1000; ++i)
		{
			Vec3 input = (i == -1)
				? fixedInput
				: new Vec3(fullRange.Invoke(random), pitchRange.Invoke(random), fullRange.Invoke(random));

			// Create ground truth by multiplying 3 separate axis rotations (ZYX order)
			Quat qx = Quat.Rotation(Vec3.AxisX(), input.GetX());
			Quat qy = Quat.Rotation(Vec3.AxisY(), input.GetY());
			Quat qz = Quat.Rotation(Vec3.AxisZ(), input.GetZ());
			Quat qExpected = qz * qy * qx;

			// Test sEulerAngles (Euler -> Quat)
			Quat qActual = Quat.EulerAngles(input);
			CHECK_APPROX_EQUAL(qExpected, qActual, 1.0e-4f);

			// Test GetEulerAngles (Quat -> Euler), tested against both q_actual and q_expected
			// to catch cases where sEulerAngles and GetEulerAngles share a bug
			CHECK_APPROX_EQUAL(qActual.GetEulerAngles(), input, 1.0e-4f);
			CHECK_APPROX_EQUAL(qExpected.GetEulerAngles(), input, 1.0e-4f);
		}
	}

	[Fact]
	public void TestQuatRotationFromTo()
	{
		{
			// Parallel vectors
			Vec3 v1 = new(10, 0, 0);
			Vec3 v2 = new(20, 0, 0);
			Quat q = Quat.FromTo(v1, v2);
			CHECK_APPROX_EQUAL(q, Quat.Identity());
		}

		{
			// Perpendicular vectors
			Vec3 v1 = new(10, 0, 0);
			Vec3 v2 = new(0, 20, 0);
			Quat q = Quat.FromTo(v1, v2);
			CHECK_APPROX_EQUAL(v2.Normalized(), (q * v1).Normalized());
		}

		{
			// Vectors with 180 degree angle
			Vec3 v1 = new(10, 0, 0);
			Vec3 v2 = new(-20, 0, 0);
			Quat q = Quat.FromTo(v1, v2);
			CHECK_APPROX_EQUAL(v2.Normalized(), (q * v1).Normalized());
		}

		{
			// Test v1 zero
			Vec3 v1 = Vec3.Zero();
			Vec3 v2 = new(10, 0, 0);
			Quat q = Quat.FromTo(v1, v2);
			CHECK(q == Quat.Identity());
		}

		{
			// Test v2 zero
			Vec3 v1 = new(10, 0, 0);
			Vec3 v2 = Vec3.Zero();
			Quat q = Quat.FromTo(v1, v2);
			CHECK(q == Quat.Identity());
		}

		{
			// Length of a vector is squared inside the function: try with sqrt(FLT_MIN) to see if that still returns a valid rotation
			Vec3 v1 = new(0, Sqrt(FLT_MIN), 0);
			Vec3 v2 = new(1, 0, 0);
			Quat q = Quat.FromTo(v1, v2);
			CHECK_APPROX_EQUAL(v2.Normalized(), (q * v1).Normalized());
		}
	}

	[Fact]
	public void TestQuatRotationFromToRandom()
	{
		var random = new UnitTestRandom();
		var oneToTen = new UniformRealDistribution<float>(1.0f, 10.0f);
		for (int i = 0; i < 1000; ++i)
		{
			Vec3 v1 = oneToTen.Invoke(random) * Vec3.Random(random);
			Vec3 v2 = oneToTen.Invoke(random) * Vec3.Random(random);

			Quat q = Quat.FromTo(v1, v2);

			Vec3 v1t = (q * v1).Normalized();
			Vec3 v2t = v2.Normalized();
			CHECK_APPROX_EQUAL(v2t, v1t, 0.5e-4f);
		}
	}

	[Fact]
	public void TestQuatConvertToString()
	{
		Quat v = new(1, 2, 3, 4);
		CHECK(ConvertToString(v) == "1, 2, 3, 4");
	}

	[Fact]
	public void TestQuatLERP()
	{
		Quat v1 = new(1, 2, 3, 4);
		Quat v2 = new(5, 6, 7, 8);
		CHECK(v1.LERP(v2, 0.25f) == new Quat(2, 3, 4, 5));
	}

	[Fact]
	public void TestQuatSLERP()
	{
		Quat v1 = Quat.Identity();
		Quat v2 = Quat.Rotation(Vec3.AxisX(), 0.99f * JPH_PI);
		CHECK_APPROX_EQUAL(v1.SLERP(v2, 0.25f), Quat.Rotation(Vec3.AxisX(), 0.25f * 0.99f * JPH_PI));

		// Check that we ignore the sign
		Quat v3 = new Quat(1, 2, 3, 4).Normalized();
		CHECK_APPROX_EQUAL(v3.SLERP(-v3, 0.5f), v3);
	}

	[Fact]
	public void TestQuatMultiplyImaginary()
	{
		var random = new UnitTestRandom();
		for (int i = 0; i < 1000; ++i)
		{
			Vec3 imaginary = Vec3.Random(random);
			Quat quat = Quat.Random(random);

			Quat r1 = Quat.MultiplyImaginary(imaginary, quat);
			Quat r2 = new Quat(new Vec4(imaginary, 0)) * quat;
			CHECK_APPROX_EQUAL(r1, r2);
		}
	}

	[Fact]
	public void TestQuatCompressUnitQuat()
	{
		var random = new UnitTestRandom();
		for (int i = 0; i < 1000; ++i)
		{
			Quat quat = Quat.Random(random);
			uint32 compressed = quat.CompressUnitQuat();
			Quat decompressed = Quat.DecompressUnitQuat(compressed);
			Vec3 axis = new();
			float angle;
			(quat * decompressed.Conjugated()).GetAxisAngle(out axis, out angle);
			CHECK(Math.Abs(angle) < 0.009f);
		}
	}
}
