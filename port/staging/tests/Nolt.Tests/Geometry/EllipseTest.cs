// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class EllipseTests
{
	[Fact]
	public void TestEllipseIsInside()
	{
		Ellipse e = new Ellipse(1.0f, 2.0f);

		CHECK(e.IsInside(new Float2(0.1f, 0.1f)));

		CHECK_FALSE(e.IsInside(new Float2(2.0f, 0.0f)));
	}

	[Fact]
	public void TestEllipseClosestPoint()
	{
		Ellipse e = new Ellipse(1.0f, 2.0f);

		Float2 c = e.GetClosestPoint(new Float2(2.0f, 0.0f));
		CHECK(c == new Float2(1.0f, 0.0f));

		c = e.GetClosestPoint(new Float2(-2.0f, 0.0f));
		CHECK(c == new Float2(-1.0f, 0.0f));

		c = e.GetClosestPoint(new Float2(0.0f, 4.0f));
		CHECK(c == new Float2(0.0f, 2.0f));

		c = e.GetClosestPoint(new Float2(0.0f, -4.0f));
		CHECK(c == new Float2(0.0f, -2.0f));

		Ellipse e2 = new Ellipse(2.0f, 2.0f);

		c = e2.GetClosestPoint(new Float2(4.0f, 4.0f));
		CHECK_APPROX_EQUAL(c, new Float2(Sqrt(2.0f), Sqrt(2.0f)));
	}
}
