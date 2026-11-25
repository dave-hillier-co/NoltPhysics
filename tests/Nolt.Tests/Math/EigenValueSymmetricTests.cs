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
		var angle_distribution = new UniformRealDistribution<float>(0, 2.0f * JPH_PI);
		var scale_distribution = new UniformRealDistribution<float>(0.1f, 10.0f);

		for (int i = 0; i < 1000; ++i)
		{
			// Random scale vector
			Vec3 scale = new Vec3(scale_distribution.Invoke(random), scale_distribution.Invoke(random), scale_distribution.Invoke(random));

			// Random rotation matrix
			Mat44 rotation = Mat44.sRotation(Vec3.sRandom(random), angle_distribution.Invoke(random));

			// Construct a symmetric tensor from this rotation and scale
			Mat44 tensor4 = rotation.Multiply3x3(Mat44.sScale(scale)).Multiply3x3RightTransposed(rotation);

			// Get the eigenvalues and eigenvectors
			Matrix_3_3 tensor = new Matrix_3_3();
			Matrix_3_3 eigen_vec = Matrix_3_3.sIdentity();
			Vector_3 eigen_val = new Vector_3();
			tensor.CopyPart(tensor4, 0, 0, 3, 3, 0, 0);
			CHECK(EigenValueSymmetric(ref tensor, ref eigen_vec, ref eigen_val));

			for (int c = 0; c < 3; ++c)
			{
				// Check that we found a valid eigenvalue
				bool found = false;
				for (int c2 = 0; c2 < 3; ++c2)
					if (Math.Abs(scale[(uint)c2] - eigen_val[(uint)c]) < 1.0e-5f)
					{
						found = true;
						break;
					}
				CHECK(found);

				// Check if the eigenvector is normalized
				CHECK(eigen_vec.GetColumn((int)c).IsNormalized());

				// Check if matrix * eigen_vector = eigen_value * eigen_vector
				Vector_3 mat_eigvec = tensor * eigen_vec.GetColumn((int)c);
				Vector_3 eigval_eigvec = eigen_val[(uint)c] * eigen_vec.GetColumn((int)c);
				CHECK(mat_eigvec.IsClose(eigval_eigvec, Square(1.0e-5f)));
			}
		}
	}
}
