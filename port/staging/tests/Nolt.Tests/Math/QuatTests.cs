// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class QuatTests
{
	[Fact]
	public void TestQuatSetXYZW()
	{
		Quat q = new Quat(0, 0, 0, 0);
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
		Quat zero = Quat.sZero();
		CHECK(zero == new Quat(0, 0, 0, 0));
	}

	[Fact]
	public void TestQuatIdentity()
	{
		Quat identity = Quat.sIdentity();

		CHECK_APPROX_EQUAL(identity.GetX(), 0.0f);
		CHECK_APPROX_EQUAL(identity.GetY(), 0.0f);
		CHECK_APPROX_EQUAL(identity.GetZ(), 0.0f);
		CHECK_APPROX_EQUAL(identity.GetW(), 1.0f);
	}

	[Fact]
	public void TestQuatIsNaN()
	{
		// PORT-TODO(type): numeric_limits<float>::quiet_NaN() has no entry in the brief; float.NaN is the candidate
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

		Quat v = new Quat(1, 2, 3, 4);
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
		Quat q1 = new Quat(1, 2, 3, 4);
		CHECK(q1.GetPerpendicular().Dot(q1) == 0.0f);

		Quat q2 = new Quat(-5, 4, -3, 2);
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
		var zero_to_two_pi = new UniformRealDistribution<float>(0.0f, 2.0f * JPH_PI);
		for (int i = 0; i < 1000; ++i)
		{
			Vec3 axis = Vec3.sRandom(random);
			float angle = zero_to_two_pi.Invoke(random);

			Mat44 m1 = Mat44.sRotation(axis, angle);
			Quat q1 = m1.GetQuaternion();
			Quat q2 = Quat.sRotation(axis, angle);
			CHECK_APPROX_EQUAL(q1, q2);
			Mat44 m2 = Mat44.sRotation(q2);
			CHECK_APPROX_EQUAL(m1, m2);
		}
	}

	[Fact]
	public void TestQuatMultiplyVec3()
	{
		var random = new UnitTestRandom();
		var zero_to_two_pi = new UniformRealDistribution<float>(0.0f, 2.0f * JPH_PI);
		for (int i = 0; i < 1000; ++i)
		{
			Vec3 axis = Vec3.sRandom(random);
			float angle = zero_to_two_pi.Invoke(random);
			Mat44 m1 = Mat44.sRotation(axis, angle);
			Quat q1 = Quat.sRotation(axis, angle);

			Vec3 rv = 10.0f * Vec3.sRandom(random);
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
		var zero_to_two_pi = new UniformRealDistribution<float>(0.0f, 2.0f * JPH_PI);
		for (int i = 0; i < 1000; ++i)
		{
			Vec3 axis = Vec3.sRandom(random);
			float angle = zero_to_two_pi.Invoke(random);
			Quat q1 = Quat.sRotation(axis, angle);

			Vec3 r1 = q1 * Vec3.sAxisX();
			Vec3 r2 = q1.RotateAxisX();
			CHECK_APPROX_EQUAL(r1, r2, 1.0e-5f);

			r1 = q1 * Vec3.sAxisY();
			r2 = q1.RotateAxisY();
			CHECK_APPROX_EQUAL(r1, r2, 1.0e-5f);

			r1 = q1 * Vec3.sAxisZ();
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
			Quat r2 = new Quat(0, 0, 1, 0);
			CHECK(r1.IsClose(r2));
		}

		{
			// Test: j * i = -k
			Quat r1 = new Quat(0, 1, 0, 0) * new Quat(1, 0, 0, 0);
			Quat r2 = new Quat(0, 0, -1, 0);
			CHECK(r1.IsClose(r2));
		}

		{
			// Test predefined multiplication
			Quat r1 = new Quat(2, 3, 4, 1) * new Quat(6, 7, 8, 5);
			Quat r2 = new Quat(12, 30, 24, -60);
			CHECK(r1.IsClose(r2));
		}

		// Compare random matrix multiplications with quaternion multiplications
		var random = new UnitTestRandom();
		var zero_to_two_pi = new UniformRealDistribution<float>(0.0f, 2.0f * JPH_PI);
		for (int i = 0; i < 1000; ++i)
		{
			Vec3 axis1 = Vec3.sRandom(random);
			float angle1 = zero_to_two_pi.Invoke(random);
			Quat q1 = Quat.sRotation(axis1, angle1);
			Mat44 m1 = Mat44.sRotation(axis1, angle1);

			Vec3 axis2 = Vec3.sRandom(random);
			float angle2 = zero_to_two_pi.Invoke(random);
			Quat q2 = Quat.sRotation(axis2, angle2);
			Mat44 m2 = Mat44.sRotation(axis2, angle2);

			Quat r1 = q1 * q2;
			Quat r2 = (m1 * m2).GetQuaternion();

			CHECK_APPROX_EQUAL(r1, r2);
		}
	}

	[Fact]
	public void TestQuatRotationAxisAngle()
	{
		Mat44 r1 = Mat44.sRotation(new Vec3(1, 0, 0), 0.1f * JPH_PI);
		Mat44 r2 = Mat44.sRotation(Quat.sRotation(new Vec3(1, 0, 0), 0.1f * JPH_PI));
		CHECK_APPROX_EQUAL(r1, r2);

		r1 = Mat44.sRotation(new Vec3(0, 1, 0), 0.2f * JPH_PI);
		r2 = Mat44.sRotation(Quat.sRotation(new Vec3(0, 1, 0), 0.2f * JPH_PI));
		CHECK_APPROX_EQUAL(r1, r2);

		r1 = Mat44.sRotation(new Vec3(0, 0, 1), 0.3f * JPH_PI);
		r2 = Mat44.sRotation(Quat.sRotation(new Vec3(0, 0, 1), 0.3f * JPH_PI));
		CHECK_APPROX_EQUAL(r1, r2);
	}

	[Fact]
	public void TestQuatGetAxisAngle()
	{
		// Test identity rotation
		{
			Vec3 axis = new Vec3();
			float angle;
			Quat.sIdentity().GetAxisAngle(axis, angle);
			CHECK_APPROX_EQUAL(Vec3.sZero(), axis);
			CHECK_APPROX_EQUAL(0.0f, angle);
		}

		{
			Vec3 axis = new Vec3();
			float angle;
			(-Quat.sIdentity()).GetAxisAngle(axis, angle);
			CHECK_APPROX_EQUAL(Vec3.sZero(), axis);
			CHECK_APPROX_EQUAL(0.0f, angle);
		}

		// Test positive rotation
		Quat q1 = Quat.sRotation(new Vec3(0, 1, 0), 0.2f * JPH_PI);

		{
			Vec3 axis = new Vec3();
			float angle;
			q1.GetAxisAngle(axis, angle);
			CHECK_APPROX_EQUAL(new Vec3(0, 1, 0), axis);
			CHECK_APPROX_EQUAL(0.2f * JPH_PI, angle, 1.0e-5f);
		}

		{
			Vec3 axis = new Vec3();
			float angle;
			(-q1).GetAxisAngle(axis, angle);
			CHECK_APPROX_EQUAL(new Vec3(0, 1, 0), axis);
			CHECK_APPROX_EQUAL(0.2f * JPH_PI, angle, 1.0e-5f);
		}

		// Test negative rotation
		Quat q2 = Quat.sRotation(new Vec3(0, 1, 0), -0.2f * JPH_PI);

		{
			Vec3 axis = new Vec3();
			float angle;
			q2.GetAxisAngle(axis, angle);
			CHECK_APPROX_EQUAL(new Vec3(0, -1, 0), axis);
			CHECK_APPROX_EQUAL(0.2f * JPH_PI, angle, 1.0e-5f);
		}

		{
			Vec3 axis = new Vec3();
			float angle;
			(-q2).GetAxisAngle(axis, angle);
			CHECK_APPROX_EQUAL(new Vec3(0, -1, 0), axis);
			CHECK_APPROX_EQUAL(0.2f * JPH_PI, angle, 1.0e-5f);
		}

		// Test keeping range between [0, PI]
		Quat q3 = Quat.sRotation(new Vec3(0, 1, 0), 1.1f * JPH_PI);

		{
			Vec3 axis = new Vec3();
			float angle;
			q3.GetAxisAngle(axis, angle);
			CHECK_APPROX_EQUAL(new Vec3(0, -1, 0), axis);
			CHECK_APPROX_EQUAL(0.9f * JPH_PI, angle, 1.0e-5f);
		}

		{
			Vec3 axis = new Vec3();
			float angle;
			(-q3).GetAxisAngle(axis, angle);
			CHECK_APPROX_EQUAL(new Vec3(0, -1, 0), axis);
			CHECK_APPROX_EQUAL(0.9f * JPH_PI, angle, 1.0e-5f);
		}
	}

	[Fact]
	public void TestQuatGetAngularVelocity()
	{
		const float cDeltaTime = 1.0f / 60.0f;

		var random = new UnitTestRandom();
		var angle_range = new UniformRealDistribution<float>(-JPH_PI, JPH_PI);
		for (int i = 0; i < 1000; ++i)
		{
			Vec3 axis = Vec3.sRandom(random);
			float angle = angle_range.Invoke(random);
			Vec3 expected_angular_velocity = axis * angle / cDeltaTime;

			Quat q = Quat.sRotation(axis, angle);

			float max_error = 2.0e-4f * expected_angular_velocity.Length();

			Vec3 angular_velocity = q.GetAngularVelocity(cDeltaTime);
			CHECK_APPROX_EQUAL(angular_velocity, expected_angular_velocity, max_error);

			angular_velocity = (-q).GetAngularVelocity(cDeltaTime);
			CHECK_APPROX_EQUAL(angular_velocity, expected_angular_velocity, max_error);
		}

		const float cSmallAngle = 1.0e-6f;

		// Test very small angles
		{
			Quat q = Quat.sRotation(Vec3.sAxisX(), cSmallAngle);
			Vec3 angular_velocity = q.GetAngularVelocity(cDeltaTime);
			CHECK_APPROX_EQUAL(angular_velocity, new Vec3(cSmallAngle / cDeltaTime, 0, 0), 1.0e-5f * cSmallAngle);
		}

		{
			Quat q = Quat.sRotation(-Vec3.sAxisY(), cSmallAngle);
			Vec3 angular_velocity = q.GetAngularVelocity(cDeltaTime);
			CHECK_APPROX_EQUAL(angular_velocity, new Vec3(0, -cSmallAngle / cDeltaTime, 0), 1.0e-5f * cSmallAngle);
		}

		{
			Quat q = -Quat.sRotation(Vec3.sAxisZ(), -cSmallAngle);
			Vec3 angular_velocity = q.GetAngularVelocity(cDeltaTime);
			CHECK_APPROX_EQUAL(angular_velocity, new Vec3(0, 0, -cSmallAngle / cDeltaTime), 1.0e-5f * cSmallAngle);
		}
	}

	[Fact]
	public void TestQuatInverse()
	{
		var random = new UnitTestRandom();
		var zero_to_two_pi = new UniformRealDistribution<float>(0.0f, 2.0f * JPH_PI);
		for (int i = 0; i < 1000; ++i)
		{
			Vec3 axis = Vec3.sRandom(random);
			float angle = zero_to_two_pi.Invoke(random);

			Quat q1 = Quat.sRotation(axis, angle);
			Quat q2 = q1.Inversed();

			CHECK_APPROX_EQUAL(Quat.sIdentity(), q1 * q2);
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
		Float3 q1 = new Float3();
		new Quat(0.7071067f, 0, 0, -0.7071067f).StoreFloat3(q1);
		CHECK(q1 == new Float3(-0.7071067f, 0, 0));

		Float3 q2 = new Float3();
		new Quat(0, 0.7071067f, 0, 0.7071067f).StoreFloat3(q2);
		CHECK(q2 == new Float3(0, 0.7071067f, 0));

		Float3 q3 = new Float3();
		new Quat(0, 0, 1, 0).StoreFloat3(q3);
		CHECK(q3 == new Float3(0, 0, 1));
	}

	[Fact]
	public void TestQuatGetTwistAxis()
	{
		Quat q1 = Quat.sRotation(Vec3.sAxisX(), DegreesToRadians(-10.0f));
		Quat q2 = Quat.sRotation(Vec3.sAxisY(), DegreesToRadians(20.0f));
		Quat q = q1 * q2;

		Quat twist1 = q.GetTwist(Vec3.sAxisX());
		CHECK_APPROX_EQUAL(twist1, q1);
		Quat swing1 = twist1.Inversed() * q;
		CHECK_APPROX_EQUAL(swing1, q2);
		Quat twist2 = swing1.GetTwist(Vec3.sAxisY());
		CHECK_APPROX_EQUAL(twist2, q2);
		Quat swing2 = twist2.Inversed() * swing1;
		CHECK_APPROX_EQUAL(swing2, Quat.sIdentity());

		CHECK(Quat.sZero().GetTwist(Vec3.sAxisX()) == Quat.sIdentity());
	}

	[Fact]
	public void TestQuatGetRotationAngle()
	{
		Quat q1 = Quat.sRotation(Vec3.sAxisX(), DegreesToRadians(-10.0f));
		Quat q2 = Quat.sRotation(Vec3.sAxisY(), DegreesToRadians(20.0f));
		Quat q3 = Quat.sRotation(Vec3.sAxisZ(), DegreesToRadians(-95.0f));

		float a = q1.GetRotationAngle(Vec3.sAxisX());
		CHECK_APPROX_EQUAL(a, DegreesToRadians(-10.0f), 1.0e-5f);

		a = q2.GetRotationAngle(Vec3.sAxisY());
		CHECK_APPROX_EQUAL(a, DegreesToRadians(20.0f), 1.0e-5f);

		a = q3.GetRotationAngle(Vec3.sAxisZ());
		CHECK_APPROX_EQUAL(a, DegreesToRadians(-95.0f), 1.0e-5f);

		a = (q1 * q2).GetRotationAngle(Vec3.sAxisX());
		CHECK_APPROX_EQUAL(a, DegreesToRadians(-10.0f), 1.0e-5f);

		a = (q3 * q1).GetRotationAngle(Vec3.sAxisX());
		CHECK_APPROX_EQUAL(a, DegreesToRadians(-10.0f), 1.0e-5f);
	}

	[Fact]
	public void TestQuatEulerAngles()
	{
		var random = new UnitTestRandom();

		// Pitch clamped to +/- 85 degrees to avoid gimbal lock singularity near +/- 90 degrees
		var full_range = new UniformRealDistribution<float>(DegreesToRadians(-180.0f), DegreesToRadians(180.0f));
		var pitch_range = new UniformRealDistribution<float>(DegreesToRadians(-85.0f), DegreesToRadians(85.0f));

		// i == -1 runs a fixed regression case before random cases
		Vec3 fixed_input = new Vec3(DegreesToRadians(-10.0f), DegreesToRadians(20.0f), DegreesToRadians(-95.0f));
		for (int i = -1; i < 1000; ++i)
		{
			Vec3 input = (i == -1)
				? fixed_input
				: new Vec3(full_range.Invoke(random), pitch_range.Invoke(random), full_range.Invoke(random));

			// Create ground truth by multiplying 3 separate axis rotations (ZYX order)
			Quat qx = Quat.sRotation(Vec3.sAxisX(), input.GetX());
			Quat qy = Quat.sRotation(Vec3.sAxisY(), input.GetY());
			Quat qz = Quat.sRotation(Vec3.sAxisZ(), input.GetZ());
			Quat q_expected = qz * qy * qx;

			// Test sEulerAngles (Euler -> Quat)
			Quat q_actual = Quat.sEulerAngles(input);
			CHECK_APPROX_EQUAL(q_expected, q_actual, 1.0e-4f);

			// Test GetEulerAngles (Quat -> Euler), tested against both q_actual and q_expected
			// to catch cases where sEulerAngles and GetEulerAngles share a bug
			CHECK_APPROX_EQUAL(q_actual.GetEulerAngles(), input, 1.0e-4f);
			CHECK_APPROX_EQUAL(q_expected.GetEulerAngles(), input, 1.0e-4f);
		}
	}

	[Fact]
	public void TestQuatRotationFromTo()
	{
		{
			// Parallel vectors
			Vec3 v1 = new Vec3(10, 0, 0);
			Vec3 v2 = new Vec3(20, 0, 0);
			Quat q = Quat.sFromTo(v1, v2);
			CHECK_APPROX_EQUAL(q, Quat.sIdentity());
		}

		{
			// Perpendicular vectors
			Vec3 v1 = new Vec3(10, 0, 0);
			Vec3 v2 = new Vec3(0, 20, 0);
			Quat q = Quat.sFromTo(v1, v2);
			CHECK_APPROX_EQUAL(v2.Normalized(), (q * v1).Normalized());
		}

		{
			// Vectors with 180 degree angle
			Vec3 v1 = new Vec3(10, 0, 0);
			Vec3 v2 = new Vec3(-20, 0, 0);
			Quat q = Quat.sFromTo(v1, v2);
			CHECK_APPROX_EQUAL(v2.Normalized(), (q * v1).Normalized());
		}

		{
			// Test v1 zero
			Vec3 v1 = Vec3.sZero();
			Vec3 v2 = new Vec3(10, 0, 0);
			Quat q = Quat.sFromTo(v1, v2);
			CHECK(q == Quat.sIdentity());
		}

		{
			// Test v2 zero
			Vec3 v1 = new Vec3(10, 0, 0);
			Vec3 v2 = Vec3.sZero();
			Quat q = Quat.sFromTo(v1, v2);
			CHECK(q == Quat.sIdentity());
		}

		{
			// Length of a vector is squared inside the function: try with sqrt(FLT_MIN) to see if that still returns a valid rotation
			Vec3 v1 = new Vec3(0, Sqrt(FLT_MIN), 0);
			Vec3 v2 = new Vec3(1, 0, 0);
			Quat q = Quat.sFromTo(v1, v2);
			CHECK_APPROX_EQUAL(v2.Normalized(), (q * v1).Normalized());
		}
	}

	[Fact]
	public void TestQuatRotationFromToRandom()
	{
		var random = new UnitTestRandom();
		var one_to_ten = new UniformRealDistribution<float>(1.0f, 10.0f);
		for (int i = 0; i < 1000; ++i)
		{
			Vec3 v1 = one_to_ten.Invoke(random) * Vec3.sRandom(random);
			Vec3 v2 = one_to_ten.Invoke(random) * Vec3.sRandom(random);

			Quat q = Quat.sFromTo(v1, v2);

			Vec3 v1t = (q * v1).Normalized();
			Vec3 v2t = v2.Normalized();
			CHECK_APPROX_EQUAL(v2t, v1t, 0.5e-4f);
		}
	}

	[Fact]
	public void TestQuatConvertToString()
	{
		Quat v = new Quat(1, 2, 3, 4);
		CHECK(ConvertToString(v) == "1, 2, 3, 4");
	}

	[Fact]
	public void TestQuatLERP()
	{
		Quat v1 = new Quat(1, 2, 3, 4);
		Quat v2 = new Quat(5, 6, 7, 8);
		CHECK(v1.LERP(v2, 0.25f) == new Quat(2, 3, 4, 5));
	}

	[Fact]
	public void TestQuatSLERP()
	{
		Quat v1 = Quat.sIdentity();
		Quat v2 = Quat.sRotation(Vec3.sAxisX(), 0.99f * JPH_PI);
		CHECK_APPROX_EQUAL(v1.SLERP(v2, 0.25f), Quat.sRotation(Vec3.sAxisX(), 0.25f * 0.99f * JPH_PI));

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
			Vec3 imaginary = Vec3.sRandom(random);
			Quat quat = Quat.sRandom(random);

			Quat r1 = Quat.sMultiplyImaginary(imaginary, quat);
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
			Quat quat = Quat.sRandom(random);
			uint32 compressed = quat.CompressUnitQuat();
			Quat decompressed = Quat.sDecompressUnitQuat(compressed);
			Vec3 axis = new Vec3();
			float angle;
			(quat * decompressed.Conjugated()).GetAxisAngle(axis, angle);
			CHECK(Math.Abs(angle) < 0.009f);
		}
	}
}
