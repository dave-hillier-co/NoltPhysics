// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.IO;
using System.Text;

namespace Nolt;

public class VectorTests
{
	[Fact]
	public void TestVectorEquals()
	{
		Vector_3 v1 = new Vector_3();
		v1[0] = 1;
		v1[1] = 2;
		v1[2] = 3;

		Vector_3 v2 = new Vector_3();
		v2[0] = 1;
		v2[1] = 2;
		v2[2] = 3;

		Vector_3 v3 = new Vector_3();
		v3[0] = 1;
		v3[1] = 5;
		v3[2] = 3;

		CHECK(v1 == v2);
		CHECK(!(v1 != v2));
		CHECK(v1 != v3);
		CHECK(!(v1 == v3));
	}

	[Fact]
	public void TestVectorStream()
	{
		Vector_3 v1 = new Vector_3();
		v1[0] = 1;
		v1[1] = 2;
		v1[2] = 3;

		// PORT-TODO(type): std::stringstream maps to StringBuilder, but Vector_3.WriteToStream takes a TextWriter; the StringWriter wrapper here is not covered by the type map entry
		var ss = new StringBuilder();
		Vector_3.WriteToStream(new StringWriter(ss), v1);
		CHECK(ss.ToString() == "[1, 2, 3]");
	}

	[Fact]
	public void TestVectorMultiplyFloat()
	{
		Vector_5 v = new Vector_5();
		v[0] = 1;
		v[1] = 2;
		v[2] = 3;
		v[3] = 4;
		v[4] = 5;
		Vector_5 v2 = v * 2;
		CHECK(v2[0] == 2.0f);
		CHECK(v2[1] == 4.0f);
		CHECK(v2[2] == 6.0f);
		CHECK(v2[3] == 8.0f);
		CHECK(v2[4] == 10.0f);
	}

	[Fact]
	public void TestVectorAdd()
	{
		Vector_5 v1 = Vector_5.sZero();
		Vector_5 v2 = Vector_5.sZero();
		v1[0] = 1;
		v2[0] = 2;
		v1[4] = 5;
		Vector_5 v3 = v1 + v2;
		CHECK(v3[0] == 3.0f);
		CHECK(v3[1] == 0.0f);
		CHECK(v3[2] == 0.0f);
		CHECK(v3[3] == 0.0f);
		CHECK(v3[4] == 5.0f);
	}

	[Fact]
	public void TestVectorNegate()
	{
		Vector_5 v = new Vector_5();
		v[0] = 1;
		v[1] = 2;
		v[2] = 3;
		v[3] = 4;
		v[4] = 5;
		Vector_5 v2 = -v;
		CHECK(v2[0] == -1.0f);
		CHECK(v2[1] == -2.0f);
		CHECK(v2[2] == -3.0f);
		CHECK(v2[3] == -4.0f);
		CHECK(v2[4] == -5.0f);
	}

	[Fact]
	public void TestVectorLength()
	{
		Vector_5 v = new Vector_5();
		v[0] = 1;
		v[1] = 2;
		v[2] = 3;
		v[3] = 4;
		v[4] = 5;
		CHECK(v.LengthSq() == (float)(1 + 4 + 9 + 16 + 25));
	}
}
