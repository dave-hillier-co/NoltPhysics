// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System;

namespace Nolt;

/// <summary>
/// Ellipse centered around the origin
/// @see https://en.wikipedia.org/wiki/Ellipse
/// </summary>
public readonly struct Ellipse
{
	/// <summary>
	/// Construct ellipse with radius A along the X-axis and B along the Y-axis
	/// </summary>
	public Ellipse(float a, float b)
	{
		mA = a;
		mB = b;
		JPH.Assert(a > 0.0f);
		JPH.Assert(b > 0.0f);
	}

	/// <summary>
	/// Check if inPoint is inside the ellipse
	/// </summary>
	public readonly bool IsInside(in Float2 point) => Square(point.x / mA) + Square(point.y / mB) <= 1.0f;

	/// <summary>
	/// Get the closest point on the ellipse to inPoint
	/// Assumes inPoint is outside the ellipse
	/// @see Rotation Joint Limits in Quaternion Space by Gino van den Bergen, section 10.1 in Game Engine Gems 3.
	/// </summary>
	public readonly Float2 GetClosestPoint(in Float2 point)
	{
		float aSq = Square(mA);
		float bSq = Square(mB);

		// Equation of ellipse: f(x, y) = (x/a)^2 + (y/b)^2 - 1 = 0											[1]
		// Normal on surface: (df/dx, df/dy) = (2 x / a^2, 2 y / b^2)
		// Closest point (x', y') on ellipse to point (x, y): (x', y') + t (x / a^2, y / b^2) = (x, y)
		// <=> (x', y') = (a^2 x / (t + a^2), b^2 y / (t + b^2))
		// Requiring point to be on ellipse (substituting into [1]): g(t) = (a x / (t + a^2))^2 + (b y / (t + b^2))^2 - 1 = 0

		// Newton Raphson iteration, starting at t = 0
		float t = 0.0f;
		for (;;)
		{
			// Calculate g(t)
			float tPlusASq = t + aSq;
			float tPlusBSq = t + bSq;
			float gt = Square(mA * point.x / tPlusASq) + Square(mB * point.y / tPlusBSq) - 1.0f;

			// Check if g(t) it is close enough to zero
			if (Math.Abs(gt) < 1.0e-6f)
				return new Float2(aSq * point.x / tPlusASq, bSq * point.y / tPlusBSq);

			// Get derivative dg/dt = g'(t) = -2 (b^2 y^2 / (t + b^2)^3 + a^2 x^2 / (t + a^2)^3)
			float gtAccent = -2.0f *
				(aSq * Square(point.x) / Cubed(tPlusASq)
				+ bSq * Square(point.y) / Cubed(tPlusBSq));

			// Calculate t for next iteration: tn+1 = tn - g(t) / g'(t)
			float tn = t - gt / gtAccent;
			t = tn;
		}
	}

	/// <summary>
	/// Get normal at point inPoint (non-normalized vector)
	/// </summary>
	public readonly Float2 GetNormal(in Float2 point) =>
		// Calculated by [d/dx f(x, y), d/dy f(x, y)], where f(x, y) is the ellipse equation from above
		new Float2(point.x / Square(mA), point.y / Square(mB));

	/// <summary>
	/// Radius along X-axis
	/// </summary>
	private readonly float mA;

	/// <summary>
	/// Radius along Y-axis
	/// </summary>
	private readonly float mB;
}
