// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class LinearCurveTest
{
	[Fact]
	public void Test0PointCurve()
	{
		LinearCurve curve = new LinearCurve();

		CHECK(curve.GetValue(1.0f) == 0.0f);
	}

	[Fact]
	public void Test1PointCurve()
	{
		LinearCurve curve = new LinearCurve();
		curve.AddPoint(1.0f, 20.0f);

		CHECK(curve.GetValue(0.9f) == 20.0f);
		CHECK(curve.GetValue(1.0f) == 20.0f);
		CHECK(curve.GetValue(1.1f) == 20.0f);
	}

	[Fact]
	public void Test2PointCurve()
	{
		LinearCurve curve = new LinearCurve();
		curve.AddPoint(-1.0f, 40.0f);
		curve.AddPoint(-3.0f, 20.0f);
		curve.Sort();

		CHECK_APPROX_EQUAL(curve.GetValue(-3.1f), 20.0f);
		CHECK_APPROX_EQUAL(curve.GetValue(-3.0f), 20.0f);
		CHECK_APPROX_EQUAL(curve.GetValue(-2.0f), 30.0f);
		CHECK_APPROX_EQUAL(curve.GetValue(-1.0f), 40.0f);
		CHECK_APPROX_EQUAL(curve.GetValue(-0.9f), 40.0f);
	}

	[Fact]
	public void Test3PointCurve()
	{
		LinearCurve curve = new LinearCurve();
		curve.AddPoint(1.0f, 20.0f);
		curve.AddPoint(5.0f, 60.0f);
		curve.AddPoint(3.0f, 40.0f);
		curve.Sort();

		CHECK_APPROX_EQUAL(curve.GetValue(0.9f), 20.0f);
		CHECK_APPROX_EQUAL(curve.GetValue(1.0f), 20.0f);
		CHECK_APPROX_EQUAL(curve.GetValue(2.0f), 30.0f);
		CHECK_APPROX_EQUAL(curve.GetValue(3.0f), 40.0f);
		CHECK_APPROX_EQUAL(curve.GetValue(4.0f), 50.0f);
		CHECK_APPROX_EQUAL(curve.GetValue(5.0f), 60.0f);
		CHECK_APPROX_EQUAL(curve.GetValue(5.1f), 60.0f);
	}
}
