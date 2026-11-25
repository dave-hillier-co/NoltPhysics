// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Text;

namespace Nolt;

public class MatrixTests
{
	[Fact]
	public void TestMatrixEquals()
	{
		Matrix_3_5 m1 = Matrix_3_5.sZero();
		Matrix_3_5 m2 = Matrix_3_5.sZero();
		Matrix_3_5 m3 = Matrix_3_5.sIdentity();

		CHECK(m1 == m2);
		CHECK(!(m1 != m2));
		CHECK(m1 != m3);
		CHECK(!(m1 == m3));
	}

	[Fact]
	public void TestMatrixStream()
	{
		Matrix_3_5 m1 = Matrix_3_5.sIdentity();

		// PORT-TODO(type): WriteToStream takes a TextWriter, but the type map gives StringBuilder for string streams and a StringBuilder is not a TextWriter
		var ss = new StringBuilder();
		Matrix_3_5.WriteToStream(ss, m1);
		CHECK(ss.ToString() == "[1, 0, 0], [0, 1, 0], [0, 0, 1], [0, 0, 0], [0, 0, 0]");
	}

	[Fact]
	public void TestMatrixZero()
	{
		Matrix_3_5 m = Matrix_3_5.sZero();

		for (uint r = 0; r < 3; ++r)
			for (uint c = 0; c < 5; ++c)
				CHECK(m[r, c] == 0.0f);
	}

	[Fact]
	public void TestMatrixIdentity()
	{
		Matrix_3_5 m = Matrix_3_5.sIdentity();

		for (uint r = 0; r < 3; ++r)
			for (uint c = 0; c < 5; ++c)
				CHECK(m[r, c] == (r == c? 1.0f : 0.0f));
	}

	[Fact]
	public void TestMatrixMultiply()
	{
		Matrix_3_5 m1 = Matrix_3_5.sZero();
		Matrix_5_4 m2 = Matrix_5_4.sZero();

		for (uint r = 0; r < 3; ++r)
			for (uint c = 0; c < 5; ++c)
				m1[r, c] = (float)(r * 5 + c + 1);

		for (uint r = 0; r < 5; ++r)
			for (uint c = 0; c < 4; ++c)
				m2[r, c] = (float)(r * 4 + c + 1);

		Matrix_3_4 m3 = m1 * m2;

		CHECK(m3[0, 0] == 175.0f);
		CHECK(m3[1, 0] == 400.0f);
		CHECK(m3[2, 0] == 625.0f);
		CHECK(m3[0, 1] == 190.0f);
		CHECK(m3[1, 1] == 440.0f);
		CHECK(m3[2, 1] == 690.0f);
		CHECK(m3[0, 2] == 205.0f);
		CHECK(m3[1, 2] == 480.0f);
		CHECK(m3[2, 2] == 755.0f);
		CHECK(m3[0, 3] == 220.0f);
		CHECK(m3[1, 3] == 520.0f);
		CHECK(m3[2, 3] == 820.0f);
	}

	[Fact]
	public void TestMatrixInversed()
	{
		Matrix_4_4 mat = Matrix_4_4.sZero();
		mat[1, 0] = 4;
		mat[3, 0] = 8;
		mat[0, 1] = 2;
		mat[2, 1] = 16;
		mat[1, 2] = 16;
		mat[3, 2] = 4;
		mat[0, 3] = 8;
		mat[2, 3] = 2;
		Matrix_4_4 inverse = new Matrix_4_4();
		CHECK(inverse.SetInversed(mat));
		Matrix_4_4 identity = mat * inverse;
		CHECK(identity == Matrix_4_4.sIdentity());

		// Make non-invertible
		mat[1, 0] = 0;
		mat[3, 0] = 0;
		CHECK(!inverse.SetInversed(mat));
	}

	[Fact]
	public void TestMatrix22Inversed()
	{
		// SetInverse is specialized for 2x2 matrices
		Matrix_2_2 mat = new Matrix_2_2();
		mat[0, 0] = 1;
		mat[0, 1] = 2;
		mat[1, 0] = 3;
		mat[1, 1] = 4;
		Matrix_2_2 inverse = new Matrix_2_2();
		CHECK(inverse.SetInversed(mat));
		Matrix_2_2 identity = mat * inverse;
		CHECK(identity == Matrix_2_2.sIdentity());

		// Make non-invertible
		mat[0, 0] = 0;
		mat[1, 0] = 0;
		CHECK(!inverse.SetInversed(mat));
	}
}
