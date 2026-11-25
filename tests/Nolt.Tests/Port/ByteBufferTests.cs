using System;
using System.Collections.Generic;

namespace Nolt.Tests;

public unsafe class ByteBufferTests
{
	[Fact]
	public void DataIsCacheLineAligned()
	{
		using var buffer = new ByteBuffer();
		Xunit.Assert.True(buffer.Data == null);
		buffer.Resize(1);
		Xunit.Assert.Equal(0, (long)buffer.Data % 64);
		buffer.EnsureCapacity(10000);
		Xunit.Assert.Equal(0, (long)buffer.Data % 64);
		buffer.Resize(30000);
		Xunit.Assert.Equal(0, (long)buffer.Data % 64);
	}

	[Fact]
	public void PointersStayStableAfterReserve()
	{
		using var buffer = new ByteBuffer();
		buffer.EnsureCapacity(4096);
		byte* start = buffer.Data;

		ref uint first = ref buffer.Allocate<uint>();
		first = 0xdeadbeef;
		fixed (uint* p = &first)
			Xunit.Assert.True((byte*)p == start);

		Span<ushort> more = buffer.Allocate<ushort>(100);
		more[99] = 7;
		buffer.Allocate<ulong>();
		Xunit.Assert.True(buffer.Data == start);
		Xunit.Assert.Equal(0xdeadbeef, first);
		Xunit.Assert.Equal(4 + 200 + 8, buffer.Count);
		Xunit.Assert.Equal(4096, buffer.Capacity);
		Xunit.Assert.Equal(7, buffer.Get<ushort>(4 + 99 * 2));
	}

	[Fact]
	public void AllocateReturnsZeroedWritableMemory()
	{
		using var buffer = new ByteBuffer();
		Span<uint> a = buffer.Allocate<uint>(3);
		Xunit.Assert.Equal(3, a.Length);
		foreach (uint v in a)
			Xunit.Assert.Equal(0u, v);
		a[2] = 5;
		Xunit.Assert.Equal(5u, buffer.Get<uint>(8));
		buffer.Get<uint>(0) = 11;
		Xunit.Assert.Equal(11u, a[0]);
		Xunit.Assert.Equal(12, buffer.AsSpan().Length);
		Xunit.Assert.Equal(11, buffer[0]);
	}

	[Fact]
	public void GetWithoutTypeReturnsTail()
	{
		using var buffer = new ByteBuffer();
		buffer.AppendVector(new List<byte> { 1, 2, 3, 4, 5 });
		Span<byte> tail = buffer.Get(2);
		Xunit.Assert.Equal(new byte[] { 3, 4, 5 }, tail.ToArray());
	}

	[Fact]
	public void AlignPadsWithZerosToPowerOfTwo()
	{
		using var buffer = new ByteBuffer();
		buffer.Allocate<byte>(5).Fill(0xff);
		Xunit.Assert.Equal((size_t)16, buffer.Align(16));
		Xunit.Assert.Equal(16, buffer.Count);
		Xunit.Assert.Equal(0, buffer[5]);
		Xunit.Assert.Equal(0xff, buffer[4]);
		Xunit.Assert.Equal((size_t)16, buffer.Align(8));
		Xunit.Assert.Equal((size_t)16, buffer.Align(16));
	}

	[Fact]
	public void AppendVectorCopiesElements()
	{
		using var buffer = new ByteBuffer();
		buffer.AppendVector(new List<int> { 1, 2, 3 });
		buffer.AppendVector(new List<float> { 1.5f });
		buffer.AppendVector(new double[] { 2.5 }.AsSpan());
		Xunit.Assert.Equal(12 + 4 + 8, buffer.Count);
		Xunit.Assert.Equal(2, buffer.Get<int>(4));
		Xunit.Assert.Equal(1.5f, buffer.Get<float>(12));
		Xunit.Assert.Equal(2.5, buffer.Get<double>(16));
	}

	[Fact]
	public void ResizeClearTrimSwapAndCopy()
	{
		using var buffer = new ByteBuffer();
		buffer.Resize(8, 3);
		Xunit.Assert.Equal(new byte[] { 3, 3, 3, 3, 3, 3, 3, 3 }, buffer.AsSpan().ToArray());
		buffer.Resize(4);
		Xunit.Assert.Equal(4, buffer.Count);
		buffer.Resize(6);
		Xunit.Assert.Equal(new byte[] { 3, 3, 3, 3, 0, 0 }, buffer.AsSpan().ToArray());

		buffer.TrimExcess();
		Xunit.Assert.Equal(6, buffer.Capacity);
		Xunit.Assert.Equal(0, (long)buffer.Data % 64);

		using var copy = new ByteBuffer(buffer);
		Xunit.Assert.Equal(buffer.AsSpan().ToArray(), copy.AsSpan().ToArray());
		Xunit.Assert.True(copy.Data != buffer.Data);

		using var other = new ByteBuffer();
		other.Resize(2, 9);
		buffer.Swap(other);
		Xunit.Assert.Equal(2, buffer.Count);
		Xunit.Assert.Equal(6, other.Count);
		Xunit.Assert.Equal(9, buffer[1]);

		buffer.Clear();
		Xunit.Assert.Equal(0, buffer.Count);
		Xunit.Assert.True(buffer.Capacity >= 2);
	}

	[Fact]
	public void GrowthKeepsContent()
	{
		using var buffer = new ByteBuffer();
		for (int i = 0; i < 1000; ++i)
			buffer.Allocate<int>() = i;
		for (int i = 0; i < 1000; ++i)
			Xunit.Assert.Equal(i, buffer.Get<int>((size_t)(i * 4)));
		Xunit.Assert.Equal(0, (long)buffer.Data % 64);
	}

	[Fact]
	public void DisposeFreesAndIsIdempotent()
	{
		var buffer = new ByteBuffer();
		buffer.Resize(100);
		buffer.Dispose();
		Xunit.Assert.Equal(0, buffer.Count);
		Xunit.Assert.True(buffer.Data == null);
		buffer.Dispose();
	}
}
