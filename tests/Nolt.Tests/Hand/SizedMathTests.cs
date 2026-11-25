// Tests for the generated Vector_N and Matrix_R_C structs (src/Nolt/Math/Vector.cs, Matrix.cs).

using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

namespace Nolt.Tests.Hand;

public class SizedMathTests
{
	[Fact]
	public void LayoutIsContiguousFloats()
	{
		Xunit.Assert.Equal(2 * sizeof(float), Unsafe.SizeOf<Vector_2>());
		Xunit.Assert.Equal(3 * sizeof(float), Unsafe.SizeOf<Vector_3>());
		Xunit.Assert.Equal(4 * sizeof(float), Unsafe.SizeOf<Vector_4>());
		Xunit.Assert.Equal(5 * sizeof(float), Unsafe.SizeOf<Vector_5>());
		Xunit.Assert.Equal(2 * 2 * sizeof(float), Unsafe.SizeOf<Matrix_2_2>());
		Xunit.Assert.Equal(3 * 3 * sizeof(float), Unsafe.SizeOf<Matrix_3_3>());
		Xunit.Assert.Equal(3 * 4 * sizeof(float), Unsafe.SizeOf<Matrix_3_4>());
		Xunit.Assert.Equal(3 * 5 * sizeof(float), Unsafe.SizeOf<Matrix_3_5>());
		Xunit.Assert.Equal(4 * 4 * sizeof(float), Unsafe.SizeOf<Matrix_4_4>());
		Xunit.Assert.Equal(5 * 4 * sizeof(float), Unsafe.SizeOf<Matrix_5_4>());

		// Column-major: element (r, c) is float c * Rows + r
		Matrix_3_5 m = Matrix_3_5.sZero();
		for (uint r = 0; r < 3; ++r)
			for (uint c = 0; c < 5; ++c)
				m[r, c] = r * 10 + c;
		System.Span<float> floats = MemoryMarshal.Cast<Matrix_3_5, float>(MemoryMarshal.CreateSpan(ref m, 1));
		for (uint r = 0; r < 3; ++r)
			for (uint c = 0; c < 5; ++c)
				Xunit.Assert.Equal(r * 10 + c, floats[(int)(c * 3 + r)]);

		// A column reinterprets as three floats (the source casts it to Float3)
		ref Vector_3 column = ref m.GetColumn(2);
		Xunit.Assert.Equal(12.0f, Unsafe.Add(ref Unsafe.As<Vector_3, float>(ref column), 1));
	}

	[Fact]
	public void IndexersWriteThroughRef()
	{
		Vector_3 v = Vector_3.sZero();
		ref float f = ref v[1];
		f = 3.0f;
		v[2] = 4.0f;
		Xunit.Assert.Equal(3.0f, v[1]);
		Xunit.Assert.Equal(25.0f, v.LengthSq());
		Xunit.Assert.Equal(5.0f, v.Length());

		Matrix_3_3 m = Matrix_3_3.sZero();
		m[0, 2] = 7.0f;
		m.GetColumn(1)[2] = 5.0f;
		Xunit.Assert.Equal(7.0f, m.GetColumn(2)[0]);
		Xunit.Assert.Equal(5.0f, m[2, 1]);

		// Through the interfaces used by the generic algorithms
		SetThroughInterface(ref m, 1, 1, 9.0f);
		Xunit.Assert.Equal(9.0f, m[1, 1]);
		SetThroughInterface(ref v, 0, 2.0f);
		Xunit.Assert.Equal(2.0f, v[0]);
	}

	private static void SetThroughInterface<M>(ref M ioM, uint inRow, uint inColumn, float inValue) where M : struct, IMatrix
	{
		ioM[inRow, inColumn] = inValue;
	}

	private static void SetThroughInterface<V>(ref V ioV, uint inIndex, float inValue) where V : struct, IVector
	{
		ioV[inIndex] = inValue;
	}

	[Fact]
	public void VectorOperators()
	{
		Vector_5 v1 = Vector_5.sZero();
		Vector_5 v2 = Vector_5.sZero();
		for (uint i = 0; i < 5; ++i)
		{
			v1[i] = i;
			v2[i] = 10 * i;
		}
		Vector_5 sum = v1 + v2;
		Vector_5 scaled = 2.0f * v1;
		Vector_5 neg = -v1;
		for (uint i = 0; i < 5; ++i)
		{
			Xunit.Assert.Equal(11.0f * i, sum[i]);
			Xunit.Assert.Equal(2.0f * i, scaled[i]);
			Xunit.Assert.Equal(-1.0f * i, neg[i]);
		}
		Xunit.Assert.True(v1 * 2.0f == scaled);
		Xunit.Assert.True(scaled / 2.0f == v1);
		Xunit.Assert.True(sum - v2 == v1);
		Xunit.Assert.Equal(300.0f, v1.Dot(v2));
		Xunit.Assert.Equal("[0, 1, 2, 3, 4]", v1.ToString());
		Xunit.Assert.True(Vector_5.sZero().IsZero());
		Vector_3 n = Vector_3.sZero();
		n[0] = 3.0f;
		n[1] = 4.0f;
		Xunit.Assert.True(n.Normalized().IsNormalized());

		Vector_2 part = Vector_2.sZero();
		part.CopyPart(v1, 3, 2, 0);
		Xunit.Assert.Equal(3.0f, part[0]);
		Xunit.Assert.Equal(4.0f, part[1]);
	}

	[Fact]
	public void IdentityAndZero()
	{
		Matrix_3_5 m = Matrix_3_5.sIdentity();
		for (uint r = 0; r < 3; ++r)
			for (uint c = 0; c < 5; ++c)
				Xunit.Assert.Equal(r == c ? 1.0f : 0.0f, m[r, c]);
		Xunit.Assert.True(m.IsIdentity());
		Xunit.Assert.False(m.IsZero());
		Xunit.Assert.True(Matrix_3_5.sZero().IsZero());
		Xunit.Assert.True(m != Matrix_3_5.sZero());
		Xunit.Assert.Equal("[1, 0, 0], [0, 1, 0], [0, 0, 1], [0, 0, 0], [0, 0, 0]", m.ToString());

		Vector_3 d = Vector_3.sZero();
		d[0] = 1.0f;
		d[1] = 2.0f;
		d[2] = 3.0f;
		Matrix_3_3 diag = Matrix_3_3.sDiagonal(d);
		Xunit.Assert.Equal(2.0f, diag[1, 1]);
		Xunit.Assert.Equal(0.0f, diag[0, 1]);
	}

	[Fact]
	public void Products()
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

		Xunit.Assert.Equal(175.0f, m3[0, 0]);
		Xunit.Assert.Equal(400.0f, m3[1, 0]);
		Xunit.Assert.Equal(625.0f, m3[2, 0]);
		Xunit.Assert.Equal(190.0f, m3[0, 1]);
		Xunit.Assert.Equal(440.0f, m3[1, 1]);
		Xunit.Assert.Equal(690.0f, m3[2, 1]);
		Xunit.Assert.Equal(205.0f, m3[0, 2]);
		Xunit.Assert.Equal(480.0f, m3[1, 2]);
		Xunit.Assert.Equal(755.0f, m3[2, 2]);
		Xunit.Assert.Equal(220.0f, m3[0, 3]);
		Xunit.Assert.Equal(520.0f, m3[1, 3]);
		Xunit.Assert.Equal(820.0f, m3[2, 3]);

		// Matrix * vector
		Vector_5 v = Vector_5.sZero();
		for (uint i = 0; i < 5; ++i)
			v[i] = 1.0f;
		Vector_3 mv = m1 * v;
		Xunit.Assert.Equal(15.0f, mv[0]);
		Xunit.Assert.Equal(40.0f, mv[1]);
		Xunit.Assert.Equal(65.0f, mv[2]);

		// Transposed and scalar
		Matrix_3_3 sq = Matrix_3_3.sIdentity() * 2.0f;
		sq[0, 1] = 5.0f;
		Matrix_3_3 t = sq.Transposed();
		Xunit.Assert.Equal(5.0f, t[1, 0]);
		Xunit.Assert.True(sq + sq == 2.0f * sq);
		Xunit.Assert.True((sq - sq).IsZero());
	}

	[Fact]
	public void Matrix22Inversed()
	{
		// SetInverse is specialized for 2x2 matrices
		Matrix_2_2 mat = new Matrix_2_2();
		mat[0, 0] = 1;
		mat[0, 1] = 2;
		mat[1, 0] = 3;
		mat[1, 1] = 4;
		Matrix_2_2 inverse = new Matrix_2_2();
		Xunit.Assert.True(inverse.SetInversed(mat));
		Matrix_2_2 identity = mat * inverse;
		Xunit.Assert.True(identity == Matrix_2_2.sIdentity());
		Xunit.Assert.True(mat.Inversed() == inverse);

		// Make non-invertible
		mat[0, 0] = 0;
		mat[1, 0] = 0;
		Xunit.Assert.False(inverse.SetInversed(mat));
	}

#if NOLT_GAUSSIAN_ELIMINATION
	[Fact]
	public void Matrix44Inversed()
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
		Xunit.Assert.True(inverse.SetInversed(mat));
		Matrix_4_4 identity = mat * inverse;
		Xunit.Assert.True(identity == Matrix_4_4.sIdentity());

		// Make non-invertible
		mat[1, 0] = 0;
		mat[3, 0] = 0;
		Xunit.Assert.False(inverse.SetInversed(mat));
	}
#endif
}
