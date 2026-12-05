using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using System.Threading;
using System.Threading.Tasks;

namespace Nolt.Tests;

public class PortExtensionsTests
{
	[Fact]
	public void ResizeGrowsWithDefaultAndClearsStaleElements()
	{
		var list = new List<int> { 1, 2, 3, 4 };
		list.Resize(2);
		Xunit.Assert.Equal(new[] { 1, 2 }, list);
		list.Resize(4);
		Xunit.Assert.Equal(new[] { 1, 2, 0, 0 }, list);
	}

	private struct WithInitialisers
	{
		public WithInitialisers() { }
		public float Ratio = 3.42f;
		public int Index = -1;
	}

	[Fact]
	public void ResizeRunsTheStructConstructorOnNewElements()
	{
		// std::vector::resize value-initialises new elements, which runs the default constructor
		var list = new List<WithInitialisers>();
		list.Resize(2);
		Xunit.Assert.All(list, e => { Xunit.Assert.Equal(3.42f, e.Ratio); Xunit.Assert.Equal(-1, e.Index); });
	}

	[Fact]
	public void ResizeLeavesNewReferenceElementsNull()
	{
		var list = new List<string> { "a" };
		list.Resize(3);
		Xunit.Assert.Equal(new[] { "a", null, null }, list);
	}

	[Fact]
	public void ResizeWithValueFillsNewElements()
	{
		var list = new List<int> { 1 };
		list.Resize(4, 7);
		Xunit.Assert.Equal(new[] { 1, 7, 7, 7 }, list);
		list.Resize(1, 9);
		Xunit.Assert.Equal(new[] { 1 }, list);
		list.Resize(1, 9);
		Xunit.Assert.Equal(new[] { 1 }, list);
	}

	[Fact]
	public void AssignCountValue()
	{
		var list = new List<string> { "a", "b" };
		list.Assign(3, "x");
		Xunit.Assert.Equal(new[] { "x", "x", "x" }, list);
		list.Assign(0, "x");
		Xunit.Assert.Empty(list);
	}

	[Fact]
	public void AssignRangeCopiesAndSurvivesAliasing()
	{
		var list = new List<int> { 1, 2, 3, 4 };
		list.Assign(new int[] { 9, 8 });
		Xunit.Assert.Equal(new[] { 9, 8 }, list);

		list.Assign(new int[0]);
		Xunit.Assert.Empty(list);

		list.Assign(new[] { 1, 2, 3, 4 });
		list.Assign(CollectionsMarshal.AsSpan(list).Slice(1, 2));
		Xunit.Assert.Equal(new[] { 2, 3 }, list);

		list.Assign(System.Linq.Enumerable.Select(new List<int> { 5, 6, 7 }, x => x * 2));
		Xunit.Assert.Equal(new[] { 10, 12, 14 }, list);
	}

	[Fact]
	public void ReadAndWriteScopesReleaseOnDispose()
	{
		var rw = new SharedMutex();
		using (var scope = rw.ReadScope())
		{
			Xunit.Assert.True(rw.IsReadLockHeld);
			Xunit.Assert.False(rw.IsWriteLockHeld);
		}
		Xunit.Assert.False(rw.IsReadLockHeld);

		using (var scope = rw.WriteScope())
			Xunit.Assert.True(rw.IsWriteLockHeld);
		Xunit.Assert.False(rw.IsWriteLockHeld);
		Xunit.Assert.True(rw.TryEnterWriteLock());
		rw.ExitWriteLock();
	}

	[Fact]
	public void SharedMutexCanBeReleasedByAnotherThread()
	{
		// The source locks in one job and unlocks in another, and asserts on the lock from any thread
		var rw = new SharedMutex();
		rw.EnterWriteLock();
		bool seenHeld = false;
		var other = new Thread(() => { seenHeld = rw.IsWriteLockHeld; rw.ExitWriteLock(); });
		other.Start();
		other.Join();
		Xunit.Assert.True(seenHeld);
		Xunit.Assert.False(rw.IsWriteLockHeld);
		Xunit.Assert.True(rw.TryEnterReadLock());
		Xunit.Assert.True(rw.TryEnterReadLock());
		Xunit.Assert.False(rw.TryEnterWriteLock());
		rw.ExitReadLock();
		rw.ExitReadLock();
		Xunit.Assert.True(rw.TryEnterWriteLock());
		rw.ExitWriteLock();
	}

	[Fact]
	public void CompareExchangeSuccessAndFailureWritesBackObserved()
	{
		int field = 5;
		int expected = 5;
		Xunit.Assert.True(PortAtomic.CompareExchange(ref field, ref expected, 8));
		Xunit.Assert.Equal(8, field);

		expected = 5;
		Xunit.Assert.False(PortAtomic.CompareExchange(ref field, ref expected, 9));
		Xunit.Assert.Equal(8, field);
		Xunit.Assert.Equal(8, expected);
	}

	[Fact]
	public void CompareExchangeFloatAndReference()
	{
		float f = 1.5f;
		float expected = 1.5f;
		Xunit.Assert.True(PortAtomic.CompareExchange(ref f, ref expected, 2.5f));
		Xunit.Assert.Equal(2.5f, f);
		expected = 0.0f;
		Xunit.Assert.False(PortAtomic.CompareExchange(ref f, ref expected, 3.0f));
		Xunit.Assert.Equal(2.5f, expected);

		double d = 1.0;
		double dexpected = 1.0;
		Xunit.Assert.True(PortAtomic.CompareExchange(ref d, ref dexpected, 4.0));
		Xunit.Assert.Equal(4.0, d);

		string a = "a";
		string b = "b";
		string? obj = a;
		string? exp = a;
		Xunit.Assert.True(PortAtomic.CompareExchange(ref obj, ref exp, b));
		Xunit.Assert.Same(b, obj);
		exp = a;
		Xunit.Assert.False(PortAtomic.CompareExchange(ref obj, ref exp, a));
		Xunit.Assert.Same(b, exp);
	}

	[Fact]
	public void AtomicMinMax()
	{
		float f = 3.0f;
		Xunit.Assert.True(PortAtomic.Min(ref f, 2.0f));
		Xunit.Assert.Equal(2.0f, f);
		Xunit.Assert.False(PortAtomic.Min(ref f, 2.0f));
		Xunit.Assert.False(PortAtomic.Min(ref f, 5.0f));
		Xunit.Assert.Equal(2.0f, f);

		uint u = 3;
		Xunit.Assert.True(PortAtomic.Max(ref u, 10u));
		Xunit.Assert.Equal(10u, u);
		Xunit.Assert.False(PortAtomic.Max(ref u, 4u));
	}

	[Fact]
	public void AtomicMinIsCorrectUnderContention()
	{
		int value = int.MaxValue;
		Parallel.For(0, 1000, i => PortAtomic.Min(ref value, 1000 - i));
		Xunit.Assert.Equal(1, value);
	}

	[Fact]
	public void LowerAndUpperBoundMatchStd()
	{
		int[] v = { 1, 2, 2, 2, 5, 7 };
		Xunit.Assert.Equal(1, PortAlgorithms.LowerBound(v, 2));
		Xunit.Assert.Equal(4, PortAlgorithms.UpperBound(v, 2));
		Xunit.Assert.Equal(0, PortAlgorithms.LowerBound(v, 0));
		Xunit.Assert.Equal(0, PortAlgorithms.UpperBound(v, 0));
		Xunit.Assert.Equal(6, PortAlgorithms.LowerBound(v, 8));
		Xunit.Assert.Equal(6, PortAlgorithms.UpperBound(v, 7));
		Xunit.Assert.Equal(5, PortAlgorithms.LowerBound(v, 7));
		Xunit.Assert.Equal(0, PortAlgorithms.LowerBound(new int[0], 1));

		var list = new List<int>(v);
		Xunit.Assert.Equal(4, PortAlgorithms.LowerBound(list, 3));
		Xunit.Assert.Equal(4, PortAlgorithms.UpperBound(list, 4));
	}

	[Fact]
	public void BoundsWithHeterogeneousComparator()
	{
		// As LinearCurve.GetValue: elements are points, the searched value is a float
		(float x, float y)[] points = { (0f, 1f), (1f, 2f), (2f, 3f), (4f, 4f) };
		int lb = PortAlgorithms.LowerBound(points, 2.0f, ((float x, float y) p, float value) => p.x < value);
		Xunit.Assert.Equal(2, lb);
		int ub = PortAlgorithms.UpperBound(points, 2.0f, (float value, (float x, float y) p) => value < p.x);
		Xunit.Assert.Equal(3, ub);
	}

	[Fact]
	public void ShuffleKeepsElementsAndIsSeedDeterministic()
	{
		var a = new List<int> { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10 };
		var b = new List<int>(a);
		PortAlgorithms.Shuffle(a, new Mt19937(42));
		PortAlgorithms.Shuffle(b.ToArray().AsSpan(), new Mt19937(42));
		var sorted = new List<int>(a);
		sorted.Sort();
		Xunit.Assert.Equal(new[] { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10 }, sorted);
		var c = new int[] { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10 };
		PortAlgorithms.Shuffle(c.AsSpan(), new Mt19937(42));
		Xunit.Assert.Equal(a, c);
		Xunit.Assert.NotEqual(new[] { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10 }, a);
	}
}
