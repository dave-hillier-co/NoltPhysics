// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class QuickSortTest
{
	[Fact]
	public void TestOrderedArray()
	{
		List<int> array = new();
		for (int i = 0; i < 100; i++)
			array.Add(i);

		QuickSort(CollectionsMarshal.AsSpan(array), 0, array.Count);

		for (int i = 0; i < 100; i++)
			CHECK(array[i] == i);
	}

	[Fact]
	public void TestOrderedArrayComparator()
	{
		List<int> array = new();
		for (int i = 0; i < 100; i++)
			array.Add(i);

		QuickSort(CollectionsMarshal.AsSpan(array), 0, array.Count, (a, b) => a > b);

		for (int i = 0; i < 100; i++)
			CHECK(array[i] == 99 - i);
	}

	[Fact]
	public void TestReversedArray()
	{
		List<int> array = new();
		for (int i = 0; i < 100; i++)
			array.Add(99 - i);

		QuickSort(CollectionsMarshal.AsSpan(array), 0, array.Count);

		for (int i = 0; i < 100; i++)
			CHECK(array[i] == i);
	}

	[Fact]
	public void TestRandomArray()
	{
		var random = new UnitTestRandom();

		List<uint32> array = new();
		for (int i = 0; i < 1000; i++)
		{
			uint32 value = random.Invoke();

			// Insert value at beginning
			array.Insert(0, value);

			// Insert value at end
			array.Add(value);
		}

		QuickSort(CollectionsMarshal.AsSpan(array), 0, array.Count);

		for (int i = 0; i < array.Count - 2; i += 2)
		{
			// We inserted the same value twice so these elements should be the same
			CHECK(array[i] == array[i + 1]);

			// The next element should be bigger or equal
			CHECK(array[i] <= array[i + 2]);
		}
	}

	[Fact]
	public void TestEmptyArray()
	{
		List<int> array = new();
		QuickSort(CollectionsMarshal.AsSpan(array), 0, array.Count);
		CHECK(array.Count == 0);
	}

	[Fact]
	public void Test1ElementArray()
	{
		List<int> array = [1];
		QuickSort(CollectionsMarshal.AsSpan(array), 0, array.Count);
		CHECK(array[0] == 1);
	}

	[Fact]
	public void Test2ElementArray()
	{
		List<int> array = [2, 1];
		QuickSort(CollectionsMarshal.AsSpan(array), 0, array.Count);
		CHECK(array[0] == 1);
		CHECK(array[1] == 2);
	}
}
