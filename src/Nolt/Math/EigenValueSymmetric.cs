// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System;

namespace Nolt;

public static partial class JPH
{
	/// <summary>
	/// Function to determine the eigen vectors and values of a N x N real symmetric matrix
	/// by Jacobi transformations. This method is most suitable for N &lt; 10.
	///
	/// Taken and adapted from Numerical Recipes paragraph 11.1
	///
	/// An eigen vector is a vector v for which \f$A \: v = \lambda \: v\f$
	///
	/// Where:
	/// A: A square matrix.
	/// \f$\lambda\f$: a non-zero constant value.
	///
	/// @see https://en.wikipedia.org/wiki/Eigenvalues_and_eigenvectors
	///
	/// Matrix is a matrix type, which has dimensions N x N.
	/// </summary>
	/// <param name="matrix">is the matrix of which to return the eigenvalues and vectors</param>
	/// <param name="eigVec">will contain a matrix whose columns contain the normalized eigenvectors (must be identity before call)</param>
	/// <param name="eigVal">will contain the eigenvalues</param>
	public static bool EigenValueSymmetric(in Matrix_3_3 matrix, ref Matrix_3_3 eigVec, ref Vector_3 eigVal)
	{
		// This algorithm can generate infinite values, see comment below
		FPExceptionDisableInvalid disableInvalid = new();
		_ = disableInvalid;

		// Maximum number of sweeps to make
		const int MaxSweeps = 50;

		// Get problem dimension
		uint n = matrix.GetRows();

		// Make sure the dimensions are right
		JPH.Assert(matrix.GetRows() == n);
		JPH.Assert(matrix.GetCols() == n);
		JPH.Assert(eigVec.GetRows() == n);
		JPH.Assert(eigVec.GetCols() == n);
		JPH.Assert(eigVal.GetRows() == n);
		JPH.Assert(eigVec.IsIdentity());

		// Get the matrix in a so we can mess with it
		Matrix_3_3 a = matrix;

		Vector_3 b = new();
		Vector_3 z = new();

		for (uint ip = 0; ip < n; ++ip)
		{
			// Initialize b to diagonal of a
			b[ip] = a[ip, ip];

			// Initialize output to diagonal of a
			eigVal[ip] = a[ip, ip];

			// Reset z
			z[ip] = 0.0f;
		}

		for (int sweep = 0; sweep < MaxSweeps; ++sweep)
		{
			// Get the sum of the off-diagonal elements of a
			float sm = 0.0f;
			for (uint ip = 0; ip < n - 1; ++ip)
				for (uint iq = ip + 1; iq < n; ++iq)
					sm += Math.Abs(a[ip, iq]);
			float avgSm = sm / Square(n);

			// Normal return, convergence to machine underflow
			if (avgSm < FLT_MIN) // Original code: sm == 0.0f, when the average is denormal, we also consider it machine underflow
			{
				// Sanity checks
				#if JPH_ENABLE_ASSERTS
					for (uint c = 0; c < n; ++c)
					{
						// Check if the eigenvector is normalized
						JPH.Assert(eigVec.GetColumn((int)c).IsNormalized());

						// Check if matrix * eigenVector = eigenValue * eigenVector
						Vector_3 matEigvec = matrix * eigVec.GetColumn((int)c);
						Vector_3 eigvalEigvec = eigVal[c] * eigVec.GetColumn((int)c);
						JPH.Assert(matEigvec.IsClose(eigvalEigvec, (matEigvec.LengthSq() < eigvalEigvec.LengthSq() ? eigvalEigvec.LengthSq() : matEigvec.LengthSq()) * 1.0e-6f));
					}
				#endif

				// Success
				return true;
			}

			// On the first three sweeps use a fraction of the sum of the off diagonal elements as threshold
			// Note that we pick a minimum threshold of FLT_MIN because dividing by a denormalized number is likely to result in infinity.
			float thresh = sweep < 4? 0.2f * avgSm : FLT_MIN; // Original code: 0.0f instead of FLT_MIN

			for (uint ip = 0; ip < n - 1; ++ip)
				for (uint iq = ip + 1; iq < n; ++iq)
				{
					ref float aPq = ref a[ip, iq];
					ref float eigvalP = ref eigVal[ip];
					ref float eigvalQ = ref eigVal[iq];

					float absAPq = Math.Abs(aPq);
					float g = 100.0f * absAPq;

					// After four sweeps, skip the rotation if the off-diagonal element is small
					if (sweep > 4
						&& Math.Abs(eigvalP) + g == Math.Abs(eigvalP)
						&& Math.Abs(eigvalQ) + g == Math.Abs(eigvalQ))
					{
						aPq = 0.0f;
					}
					else if (absAPq > thresh)
					{
						float h = eigvalQ - eigvalP;
						float absH = Math.Abs(h);

						float t;
						if (absH + g == absH)
						{
							t = aPq / h;
						}
						else
						{
							float theta = 0.5f * h / aPq; // Warning: Can become infinite if a(ip, iq) is very small which may trigger an invalid float exception
							t = 1.0f / (Math.Abs(theta) + Sqrt(1.0f + theta * theta)); // If theta becomes inf, t will be 0 so the infinite is not a problem for the algorithm
							if (theta < 0.0f) t = -t;
						}

						float c = 1.0f / Sqrt(1.0f + t * t);
						float s = t * c;
						float tau = s / (1.0f + c);
						h = t * aPq;

						aPq = 0.0f;

						z[ip] -= h;
						z[iq] += h;

						eigvalP -= h;
						eigvalQ += h;

						// JPH_EVS_ROTATE macro: file-local static local function, the macro's assignments to g and h are passed by ref
						static void JPH_EVS_ROTATE(ref Matrix_3_3 a, uint i, uint j, uint k, uint l, ref float g, ref float h, float s, float tau)
						{
							g = a[i, j];
							h = a[k, l];
							a[i, j] = g - s * (h + g * tau);
							a[k, l] = h + s * (g - h * tau);
						}

						uint j;
						for (j = 0; j < ip; ++j)		JPH_EVS_ROTATE(ref a, j, ip, j, iq, ref g, ref h, s, tau);
						for (j = ip + 1; j < iq; ++j)	JPH_EVS_ROTATE(ref a, ip, j, j, iq, ref g, ref h, s, tau);
						for (j = iq + 1; j < n; ++j)	JPH_EVS_ROTATE(ref a, ip, j, iq, j, ref g, ref h, s, tau);
						for (j = 0; j < n; ++j)			JPH_EVS_ROTATE(ref eigVec, j, ip, j, iq, ref g, ref h, s, tau);
					}
				}

			// Update eigenvalues with the sum of ta_pq and reinitialize z
			for (uint ip = 0; ip < n; ++ip)
			{
				b[ip] += z[ip];
				eigVal[ip] = b[ip];
				z[ip] = 0.0f;
			}
		}

		// Failure
		JPH.Assert(false, "Too many iterations");
		return false;
	}
}
