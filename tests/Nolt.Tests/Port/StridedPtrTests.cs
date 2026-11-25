using System;

namespace Nolt.Tests;

public unsafe class StridedPtrTests
{
	private struct Vertex
	{
		public float mPosition;
		public float mInvMass;
		public int mIndex;
	}

	[Fact]
	public void DefaultStrideIsElementSize()
	{
		int* data = stackalloc int[] { 10, 20, 30 };
		var p = new StridedPtr<int>(data);
		Xunit.Assert.Equal(4, p.GetStride());
		Xunit.Assert.Equal(10, p.Value);
		Xunit.Assert.Equal(30, p[2]);
		Xunit.Assert.True(p.GetPtr() == data);
	}

	[Fact]
	public void IncrementsBySizeOfContainingStructure()
	{
		Vertex* v = stackalloc Vertex[3];
		for (int i = 0; i < 3; ++i)
			v[i] = new Vertex { mPosition = i, mInvMass = i * 10, mIndex = i * 100 };

		var pos = new StridedPtr<float>(&v[0].mPosition, sizeof(Vertex));
		var mass = new StridedPtr<float>(&v[0].mInvMass, sizeof(Vertex));
		Xunit.Assert.Equal(12, pos.GetStride());

		++pos;
		++mass;
		Xunit.Assert.Equal(1f, pos.Value);
		Xunit.Assert.Equal(10f, mass.Value);

		var old = pos++;
		Xunit.Assert.Equal(1f, old.Value);
		Xunit.Assert.Equal(2f, pos.Value);
		pos--;
		Xunit.Assert.Equal(1f, pos.Value);
		--pos;
		Xunit.Assert.Equal(0f, pos.Value);

		pos += 2;
		Xunit.Assert.Equal(2f, pos.Value);
		pos -= 1;
		Xunit.Assert.Equal(1f, pos.Value);
		Xunit.Assert.Equal(2f, (pos + 1).Value);
		Xunit.Assert.Equal(0f, (pos - 1).Value);
		Xunit.Assert.Equal(1f, pos.Value); // Operators do not modify the operand
		Xunit.Assert.Equal(20f, mass[1]);
		Xunit.Assert.Equal(0f, mass[-1]); // Element 0
	}

	[Fact]
	public void WritesGoThroughToTheOwner()
	{
		Vertex* v = stackalloc Vertex[2];
		var idx = new StridedPtr<int>(&v[0].mIndex, sizeof(Vertex));
		idx.Value = 5;
		(idx + 1).Value = 6;
		idx[1] += 1;
		Xunit.Assert.Equal(5, v[0].mIndex);
		Xunit.Assert.Equal(7, v[1].mIndex);
	}

	[Fact]
	public void StrideZeroPointsAtOneValue()
	{
		float largest = 0;
		var p = new StridedPtr<float>(&largest, 0);
		++p;
		p += 5;
		p.Value = 3f;
		Xunit.Assert.Equal(3f, largest);
		Xunit.Assert.Equal(3f, p[100]);
	}

	[Fact]
	public void DistanceAndComparison()
	{
		int* data = stackalloc int[5];
		var begin = new StridedPtr<int>(data);
		var end = begin + 5;
		Xunit.Assert.Equal(5, end - begin);
		Xunit.Assert.Equal(-5, begin - end);
		Xunit.Assert.True(begin != end);
		Xunit.Assert.True(begin == end - 5);
		Xunit.Assert.True(begin < end);
		Xunit.Assert.True(begin <= end);
		Xunit.Assert.True(end > begin);
		Xunit.Assert.True(end >= begin);
		Xunit.Assert.True(begin.Equals(end - 5));
		Xunit.Assert.Equal(begin.GetHashCode(), (end - 5).GetHashCode());

		var iter = begin;
		int n = 0;
		for (; iter != end; ++iter)
			++n;
		Xunit.Assert.Equal(5, n);
	}

	[Fact]
	public void DefaultIsNull()
	{
		var p = new StridedPtr<int>();
		Xunit.Assert.True(p.GetPtr() == null);
		Xunit.Assert.Equal(0, p.GetStride());
		Xunit.Assert.True(p == default(StridedPtr<int>));
	}
}
