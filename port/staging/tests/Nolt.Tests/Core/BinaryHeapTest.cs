// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class BinaryHeapTest
{
	[Fact]
	public void TestBinaryHeap()
	{
		// Add some numbers
		List<int> array = new List<int>();
		array.EnsureCapacity(1100);
		for (int i = 0; i < 1000; ++i)
			array.Add(i);

		// Ensure we have some duplicates
		for (int i = 0; i < 1000; i += 10)
			array.Add(i);

		// Shuffle the array
		var random = new UnitTestRandom(123);
		PortAlgorithms.Shuffle(CollectionsMarshal.AsSpan(array), random);

		// Add the numbers to the heap
		List<int> heap = new List<int>();
		foreach (int i in array)
		{
			heap.Add(i);
			BinaryHeapPush(CollectionsMarshal.AsSpan(heap), 0, heap.Count, (int a, int b) => a.CompareTo(b) < 0);
		}

		// Check that the heap is sorted
		int last = INT_MAX;
		int[] seen = new int[1000];
		while (heap.Count != 0)
		{
			BinaryHeapPop(CollectionsMarshal.AsSpan(heap), 0, heap.Count, (int a, int b) => a.CompareTo(b) < 0);
			int current = heap[^1];
			CHECK(++seen[current] <= (current % 10 == 0? 2 : 1));
			heap.RemoveAt(heap.Count - 1);
			CHECK(current <= last);
			last = current;
		}
	}
}
