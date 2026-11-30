// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public static partial class JPH
{
	/// <summary>
	/// Find the roots of \f$inA \: x^2 + inB \: x + inC = 0\f$.
	/// </summary>
	/// <returns>The number of roots, actual roots in outX1 and outX2.
	/// If number of roots returned is 1 then outX1 == outX2.</returns>
	public static int FindRoot<T>(T a, T b, T c, out T x1, out T x2) where T : System.Numerics.INumber<T>
	{
		x1 = default;
		x2 = default;

		// Check if this is a linear equation
		if (a == T.Zero)
		{
			// Check if this is a constant equation
			if (b == T.Zero)
			{
				if (c == T.Zero)
				{
					x1 = x2 = T.CreateChecked(0.0f);
					return 1; // Actually infinitely many solutions
				}

				return 0;
			}

			// Linear equation with 1 solution
			x1 = x2 = -c / b;
			return 1;
		}

		// See Numerical Recipes in C, Chapter 5.6 Quadratic and Cubic Equations
		T det = T.CreateChecked(DifferenceOfProducts(float.CreateChecked(b), float.CreateChecked(b), float.CreateChecked(T.CreateChecked(4) * a), float.CreateChecked(c)));
		if (det < T.Zero)
			return 0;
		T q = (b + Sign(b) * T.CreateChecked(Sqrt(float.CreateChecked(det)))) / T.CreateChecked(-2);
		x1 = q / a;
		if (q == T.Zero)
		{
			x2 = x1;
			return 1;
		}
		x2 = c / q;
		return 2;
	}
}
