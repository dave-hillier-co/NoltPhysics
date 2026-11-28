using System.Collections.Generic;
using System.Linq;

namespace Nolt.Tests.Hand;

public class StaticArrayTests
{
	private static void Fill<V>(ref V v) where V : IList<int>, allows ref struct
	{
		for (int i = 0; i < 5; ++i)
			v.Add(i * 10);
		v[1] = 99;
		Xunit.Assert.Equal(5, v.Count);
	}

	private static void ClearIt<V>(ref V v) where V : IList<int>, allows ref struct
	{
		v.Clear();
		Xunit.Assert.Equal(0, v.Count);
	}

	[Fact]
	public void IListGenericHelperWritesThroughToOriginal()
	{
		var a = new StaticArray<int, Storage_32<int>>();
		Fill(ref a);
		Xunit.Assert.Equal(5u, a.size());
		Xunit.Assert.Equal(99, a[1]);
		Xunit.Assert.Equal(40, a[4]);
		ClearIt(ref a);
		Xunit.Assert.True(a.empty());
	}

	[Fact]
	public void IListIndexOfInsertRemoveAtCopyTo()
	{
		var a = new StaticArray<int, Storage_10<int>>();
		a.push_back(1);
		a.push_back(2);
		a.push_back(3);
		IList<int> l = a; // boxed copy
		Xunit.Assert.Equal(1, l.IndexOf(2));
		Xunit.Assert.Equal(-1, l.IndexOf(7));
		Xunit.Assert.True(l.Contains(3));
		l.Insert(1, 9);
		Xunit.Assert.Equal(new[] { 1, 9, 2, 3 }, l.ToArray());
		l.RemoveAt(0);
		Xunit.Assert.Equal(new[] { 9, 2, 3 }, l.ToArray());
		Xunit.Assert.True(l.Remove(2));
		Xunit.Assert.False(l.Remove(2));
		Xunit.Assert.False(l.IsReadOnly);
		int[] dest = new int[4];
		l.CopyTo(dest, 1);
		Xunit.Assert.Equal(new[] { 0, 9, 3, 0 }, dest);
		Xunit.Assert.Equal(3, a.Count); // the original is untouched by the boxed copy
	}

	[Fact]
	public void IListVacatedSlotsAreCleared()
	{
		var a = new StaticArray<int, Storage_4<int>>();
		a.push_back(1);
		a.push_back(2);
		a.push_back(3);
		IList<int> l = a;
		l.RemoveAt(0);
		l.Add(5);
		l.RemoveAt(2);
		l.RemoveAt(1);
		l.RemoveAt(0);
		Xunit.Assert.Equal(0, l.Count);
		l.Add(8);
		Xunit.Assert.Equal(8, l[0]);
	}

	[Fact]
	public void ForeachThroughIEnumerable()
	{
		var a = new StaticArray<int, Storage_4<int>>();
		a.push_back(4);
		a.push_back(5);
		var sum = 0;
		foreach (int v in (IEnumerable<int>)a)
			sum += v;
		Xunit.Assert.Equal(9, sum);
		int concrete = 0;
		foreach (int v in a)
			concrete += v;
		Xunit.Assert.Equal(9, concrete);
		Xunit.Assert.Equal(new[] { 4, 5 }, ((System.Collections.IEnumerable)a).Cast<int>().ToArray());
	}

	private struct Item
	{
		public int mValue;
		public Item(int inValue) { mValue = inValue; }
	}

	private class Node
	{
		public int mValue;
		public Node(int inValue) { mValue = inValue; }
	}

	[Fact]
	public void StructValueCopyIsIndependent()
	{
		var a = new StaticArray<Item, Storage_4<Item>>();
		a.push_back(new Item(1));
		a.push_back(new Item(2));
		var b = a;
		b[0].mValue = 100;
		b.push_back(new Item(3));
		Xunit.Assert.Equal(1, a[0].mValue);
		Xunit.Assert.Equal(2u, a.size());
		Xunit.Assert.Equal(100, b[0].mValue);
		Xunit.Assert.Equal(3u, b.size());
	}

	[Fact]
	public void ClassElementCopySharesReferencesButNotSlots()
	{
		var a = new StaticArray<Node, Storage_4<Node>>();
		a.push_back(new Node(1));
		var b = a;
		b[0] = new Node(5);
		b.push_back(new Node(6));
		Xunit.Assert.Equal(1, a[0].mValue);
		Xunit.Assert.Equal(1u, a.size());
		Xunit.Assert.Equal(5, b[0].mValue);
		a[0].mValue = 9; // shared reference semantics of a class element
		Xunit.Assert.Equal(1u, a.size());
		Xunit.Assert.Equal(2u, b.size());
	}

	[Fact]
	public void PushPopEmplaceFrontBack()
	{
		var a = new StaticArray<int, Storage_3<int>>();
		Xunit.Assert.True(a.empty());
		Xunit.Assert.Equal(3u, a.capacity());
		Xunit.Assert.Equal(3u, StaticArray<int, Storage_3<int>>.Capacity);
		a.push_back(1);
		a.emplace_back(2);
		a.push_back(3);
		Xunit.Assert.False(a.empty());
		Xunit.Assert.Equal(1, a.front());
		Xunit.Assert.Equal(3, a.back());
		a.back() = 30;
		a.front() = 10;
		Xunit.Assert.Equal(30, a[2]);
		a.pop_back();
		Xunit.Assert.Equal(2u, a.size());
		Xunit.Assert.Equal(2, a.back());
		a.clear();
		Xunit.Assert.True(a.empty());
	}

	[Fact]
	public void EraseOneAndRange()
	{
		var a = new StaticArray<int, Storage_10<int>>();
		for (int i = 0; i < 6; ++i)
			a.push_back(i);
		a.erase(1);
		Xunit.Assert.Equal(new[] { 0, 2, 3, 4, 5 }, a.AsSpan().ToArray());
		a.erase(1, 3);
		Xunit.Assert.Equal(new[] { 0, 4, 5 }, a.AsSpan().ToArray());
		a.erase(2);
		Xunit.Assert.Equal(new[] { 0, 4 }, a.AsSpan().ToArray());
	}

	[Fact]
	public void ResizeDefaultsNewElements()
	{
		var a = new StaticArray<Node, Storage_10<Node>>();
		a.resize(3);
		Xunit.Assert.Equal(3u, a.size());
		Xunit.Assert.Null(a[2]);
		a[1] = new Node(4);
		a.resize(1);
		a.resize(3);
		Xunit.Assert.Null(a[1]);

		// A trivially constructible element type (a primitive) is left uninitialised by the source's resize, so only the existing element is checked
		var b = new StaticArray<int, Storage_10<int>>();
		b.push_back(7);
		b.resize(4);
		Xunit.Assert.Equal(4u, b.size());
		Xunit.Assert.Equal(7, b[0]);
	}

	[Fact]
	public void ResizeToZeroDefaultsNewValueTypeElements()
	{
		// A value type that is not trivially constructible in the source keeps default(T) for new elements
		var a = new StaticArray<Point2, Storage_10<Point2>>();
		a.push_back(new Point2 { mX = 5, mY = 6 });
		a.resize(0);
		a.resize(2);
		Xunit.Assert.Equal(0, a[0].mX);
		Xunit.Assert.Equal(0, a[1].mY);
	}

	private struct Point2
	{
		public int mX;
		public int mY;
	}

	[Fact]
	public void RefIndexerWritesAndForeach()
	{
		var a = new StaticArray<int, Storage_64<int>>();
		for (int i = 0; i < 5; ++i)
			a.push_back(i);
		a[3] += 10;
		ref int r = ref a[4];
		r = 40;
		int sum = 0;
		foreach (int v in a)
			sum += v;
		Xunit.Assert.Equal(0 + 1 + 2 + 13 + 40, sum);
		foreach (ref int v in a.AsSpan())
			v *= 2;
		Xunit.Assert.Equal(26, a[3]);
	}

	[Fact]
	public void EqualityAndAssign()
	{
		var a = new StaticArray<int, Storage_4<int>>();
		var b = new StaticArray<int, Storage_4<int>>();
		a.push_back(1);
		b.push_back(1);
		Xunit.Assert.True(a == b);
		Xunit.Assert.Equal(a.GetHash(), b.GetHash());
		b.push_back(2);
		Xunit.Assert.True(a != b);
		var c = new StaticArray<int, Storage_32<int>>();
		c.Assign(b.AsSpan());
		Xunit.Assert.Equal(2u, c.size());
		Xunit.Assert.Equal(2, c[1]);
		var d = new StaticArray<int, Storage_4<int>>(new[] { 5, 6 });
		Xunit.Assert.Equal(6, d[1]);
	}

	[Fact]
	public void NamedCapacities()
	{
		Xunit.Assert.Equal(128u, StaticArray<int, Storage_128<int>>.Capacity);
		Xunit.Assert.Equal(2048u, StaticArray<int, Storage_2048<int>>.Capacity);
		Xunit.Assert.Equal(64u, StaticArray<float, Storage_64<float>>.Capacity);
	}

#if JPH_ENABLE_ASSERTS
	[Fact]
	public void CapacityAssert()
	{
		var a = new StaticArray<int, Storage_3<int>>();
		a.push_back(1);
		a.push_back(2);
		a.push_back(3);
		Xunit.Assert.Throws<AssertFailedException>(() =>
		{
			var b = a;
			b.push_back(4);
		});
		Xunit.Assert.Throws<AssertFailedException>(() =>
		{
			var b = a;
			return b[3];
		});
	}
#endif
}
