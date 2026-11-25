// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public static partial class JPH
{
	/// <summary>
	/// Find the roots of \f$inA \: x^2 + inB \: x + inC = 0\f$.
	/// @return The number of roots, actual roots in outX1 and outX2.
	/// If number of roots returned is 1 then outX1 == outX2.
	/// </summary>
	public static int FindRoot<T>(T inA, T inB, T inC, out T outX1, out T outX2) where T : System.Numerics.INumber<T>
	{
		outX1 = default;
		outX2 = default;

		// Check if this is a linear equation
		if (inA == T.Zero)
		{
			// Check if this is a constant equation
			if (inB == T.Zero)
			{
				if (inC == T.Zero)
				{
					outX1 = outX2 = T.CreateChecked(0.0f);
					return 1; // Actually infinitely many solutions
				}

				return 0;
			}

			// Linear equation with 1 solution
			outX1 = outX2 = -inC / inB;
			return 1;
		}

		// See Numerical Recipes in C, Chapter 5.6 Quadratic and Cubic Equations
		T det = T.CreateChecked(DifferenceOfProducts(float.CreateChecked(inB), float.CreateChecked(inB), float.CreateChecked(T.CreateChecked(4) * inA), float.CreateChecked(inC)));
		if (det < T.Zero)
			return 0;
		T q = (inB + Sign(inB) * T.CreateChecked(Sqrt(float.CreateChecked(det)))) / T.CreateChecked(-2);
		outX1 = q / inA;
		if (q == T.Zero)
		{
			outX2 = outX1;
			return 1;
		}
		outX2 = inC / q;
		return 2;
	}
}
