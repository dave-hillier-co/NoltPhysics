// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class InsertionSortTest
{
	[Fact]
	public void TestOrderedArray()
	{
		List<int> array = new List<int>();
		for (int i = 0; i < 10; i++)
			array.Add(i);

		InsertionSort(CollectionsMarshal.AsSpan(array), 0, array.Count);

		for (int i = 0; i < 10; i++)
			CHECK(array[i] == i);
	}

	[Fact]
	public void TestOrderedArrayComparator()
	{
		List<int> array = new List<int>();
		for (int i = 0; i < 100; i++)
			array.Add(i);

		InsertionSort(CollectionsMarshal.AsSpan(array), 0, array.Count, (a, b) => a > b);

		for (int i = 0; i < 100; i++)
			CHECK(array[i] == 99 - i);
	}

	[Fact]
	public void TestReversedArray()
	{
		List<int> array = new List<int>();
		for (int i = 0; i < 10; i++)
			array.Add(9 - i);

		InsertionSort(CollectionsMarshal.AsSpan(array), 0, array.Count);

		for (int i = 0; i < 10; i++)
			CHECK(array[i] == i);
	}

	[Fact]
	public void TestRandomArray()
	{
		UnitTestRandom random = new UnitTestRandom();

		// PORT-TODO(type): UnitTestRandom::result_type is a type alias inside the test class whose aliased type the brief does not give; uint32 is assumed from random() returning uint32
		List<uint32> array = new List<uint32>();
		for (int i = 0; i < 100; i++)
		{
			uint32 value = random.Invoke();

			// Insert value at beginning
			array.Insert(0, value);

			// Insert value at end
			array.Add(value);
		}

		InsertionSort(CollectionsMarshal.AsSpan(array), 0, array.Count);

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
		List<int> array = new List<int>();
		InsertionSort(CollectionsMarshal.AsSpan(array), 0, array.Count);
		CHECK(array.Count == 0);
	}

	[Fact]
	public void Test1ElementArray()
	{
		List<int> array = [1];
		InsertionSort(CollectionsMarshal.AsSpan(array), 0, array.Count);
		CHECK(array[0] == 1);
	}

	[Fact]
	public void Test2ElementArray()
	{
		List<int> array = [2, 1];
		InsertionSort(CollectionsMarshal.AsSpan(array), 0, array.Count);
		CHECK(array[0] == 1);
		CHECK(array[1] == 2);
	}
}
