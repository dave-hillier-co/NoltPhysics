// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using Nolt.Tests;

namespace Nolt;

public class EigenValueSymmetricTests
{
	[Fact]
	public void TestEigenValueSymmetric()
	{
		var random = new UnitTestRandom();
		var angleDistribution = new UniformRealDistribution<float>(0, 2.0f * JPH_PI);
		var scaleDistribution = new UniformRealDistribution<float>(0.1f, 10.0f);

		for (int i = 0; i < 1000; ++i)
		{
			// Random scale vector
			Vec3 scale = new(scaleDistribution.Invoke(random), scaleDistribution.Invoke(random), scaleDistribution.Invoke(random));

			// Random rotation matrix
			Mat44 rotation = Mat44.sRotation(Vec3.sRandom(random), angleDistribution.Invoke(random));

			// Construct a symmetric tensor from this rotation and scale
			Mat44 tensor4 = rotation.Multiply3x3(Mat44.sScale(scale)).Multiply3x3RightTransposed(rotation);

			// Get the eigenvalues and eigenvectors
			Matrix_3_3 tensor = new();
			Matrix_3_3 eigenVec = Matrix_3_3.sIdentity();
			Vector_3 eigenVal = new();
			tensor.CopyPart(tensor4, 0, 0, 3, 3, 0, 0);
			CHECK(EigenValueSymmetric(ref tensor, ref eigenVec, ref eigenVal));

			for (int c = 0; c < 3; ++c)
			{
				// Check that we found a valid eigenvalue
				bool found = false;
				for (int c2 = 0; c2 < 3; ++c2)
					if (Math.Abs(scale[(uint)c2] - eigenVal[(uint)c]) < 1.0e-5f)
					{
						found = true;
						break;
					}
				CHECK(found);

				// Check if the eigenvector is normalized
				CHECK(eigenVec.GetColumn((int)c).IsNormalized());

				// Check if matrix * eigen_vector = eigen_value * eigen_vector
				Vector_3 matEigvec = tensor * eigenVec.GetColumn((int)c);
				Vector_3 eigvalEigvec = eigenVal[(uint)c] * eigenVec.GetColumn((int)c);
				CHECK(matEigvec.IsClose(eigvalEigvec, Square(1.0e-5f)));
			}
		}
	}
}
