using System;

namespace Nolt.Tests;

public class LocalListTests
{
	[Fact]
	public void StaysOnStackBufferWithinCapacity()
	{
		Span<int> buffer = stackalloc int[4];
		using var list = new LocalList<int>(buffer);
		for (int i = 0; i < 4; ++i)
			list.Add(i * 10);
		Xunit.Assert.Equal(4, list.Count);
		Xunit.Assert.Equal(4, list.Capacity);
		list[1] = 99;
		Xunit.Assert.Equal(99, buffer[1]); // Still the caller's buffer
		Xunit.Assert.Equal(30, list[^1]);
	}

	[Fact]
	public void SpillsToPoolKeepingElements()
	{
		Span<int> buffer = stackalloc int[2];
		using var list = new LocalList<int>(buffer);
		for (int i = 0; i < 100; ++i)
			list.Add(i);
		Xunit.Assert.Equal(100, list.Count);
		Xunit.Assert.True(list.Capacity >= 100);
		for (int i = 0; i < 100; ++i)
			Xunit.Assert.Equal(i, list[i]);
		Xunit.Assert.Equal(0, buffer[0]);
		Xunit.Assert.Equal(1, buffer[1]);
	}

	[Fact]
	public void PoolOnlyListWithoutBuffer()
	{
		using var list = new LocalList<string>();
		Xunit.Assert.Equal(0, list.Count);
		list.Add("a");
		list.Add("b");
		list.Add("c");
		Xunit.Assert.Equal("c", list[^1]);
		Xunit.Assert.Equal("b", list[1]);
	}

	[Fact]
	public void RefIndexerMutatesStructInPlace()
	{
		Span<(int a, int b)> buffer = stackalloc (int, int)[2];
		using var list = new LocalList<(int a, int b)>(buffer);
		list.Add((1, 2));
		list.Add((3, 4));
		list[0].a = 10;
		list[^1].b = 40;
		Xunit.Assert.Equal((10, 2), list[0]);
		Xunit.Assert.Equal((3, 40), list[1]);
		ref var last = ref list[^1];
		last.a = 7;
		Xunit.Assert.Equal((7, 40), list[1]);
	}

	[Fact]
	public void RemoveInsertClearResize()
	{
		Span<int> buffer = stackalloc int[3];
		using var list = new LocalList<int>(buffer);
		list.AddRange(new[] { 1, 2, 3, 4, 5 });
		list.RemoveAt(1);
		Xunit.Assert.Equal(new[] { 1, 3, 4, 5 }, list.AsSpan().ToArray());
		list.Insert(0, 0);
		list.RemoveAt(list.Count - 1);
		Xunit.Assert.Equal(new[] { 0, 1, 3, 4 }, list.AsSpan().ToArray());
		list.RemoveRange(1, 2);
		Xunit.Assert.Equal(new[] { 0, 4 }, list.AsSpan().ToArray());
		list.Resize(4);
		Xunit.Assert.Equal(new[] { 0, 4, 0, 0 }, list.AsSpan().ToArray());
		list.Resize(6, 9);
		Xunit.Assert.Equal(new[] { 0, 4, 0, 0, 9, 9 }, list.AsSpan().ToArray());
		list.Resize(1);
		Xunit.Assert.Equal(1, list.Count);
		list.Clear();
		Xunit.Assert.Equal(0, list.Count);
		list.EnsureCapacity(50);
		Xunit.Assert.True(list.Capacity >= 50);

		list.Add(5);
		int sum = 0;
		foreach (int v in list)
			sum += v;
		Xunit.Assert.Equal(5, sum);
	}

	[Fact]
	public void IndexOutOfRangeThrows()
	{
		bool threw = false;
		using (var list = new LocalList<int>())
		{
			list.Add(1);
			try { _ = list[1]; }
			catch (ArgumentOutOfRangeException) { threw = true; }
		}
		Xunit.Assert.True(threw);
	}

	[Fact]
	public void DisposeReturnsRentedArrayAndEmptiesList()
	{
		var list = new LocalList<int>(new int[1]);
		for (int i = 0; i < 40; ++i)
			list.Add(i);
		list.Dispose();
		Xunit.Assert.Equal(0, list.Count);
		Xunit.Assert.Equal(0, list.Capacity);
		list.Dispose(); // Idempotent
	}

	[Fact]
	public void PassedByRefKeepsAdditions()
	{
		// A using variable is readonly and cannot be passed by ref (CS1657), so a list that is passed on
		// is disposed in a try/finally instead
		var list = new LocalList<int>(stackalloc int[2]);
		try
		{
			AddMany(ref list, 10);
			Xunit.Assert.Equal(10, list.Count);
			Xunit.Assert.Equal(9, list[^1]);
		}
		finally
		{
			list.Dispose();
		}
	}

	private static void AddMany(ref LocalList<int> ioList, int inCount)
	{
		for (int i = 0; i < inCount; ++i)
			ioList.Add(i);
	}
}
