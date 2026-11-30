// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2022 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

public static partial class JPH
{
	// Port: the source walks iterators. The sorts below walk a ref to the first element of the range with Unsafe.Add, with the
	// range asserted at entry, so there is no bounds check per element and no span in the loops.

	/// <summary>
	/// Helper function for QuickSort, will move the pivot element to inMiddle.
	/// </summary>
	public static void QuickSortMedianOfThree<T, TLess>(Span<T> elements, int first, int middle, int last, TLess compare) where TLess : ILess<T>, allows ref struct
	{
		JPH.Assert((uint)first < (uint)elements.Length && (uint)middle < (uint)elements.Length && (uint)last < (uint)elements.Length);
		QuickSortMedianOfThree(ref MemoryMarshal.GetReference(elements), first, middle, last, compare);
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private static void QuickSortMedianOfThree<T, TLess>(ref T elements, int inFirst, int inMiddle, int inLast, TLess compare) where TLess : ILess<T>, allows ref struct
	{
		// This should be guaranteed because we switch over to insertion sort when there's 32 or less elements
		JPH.Assert(inFirst != inMiddle && inMiddle != inLast);

		ref T first = ref Unsafe.Add(ref elements, inFirst);
		ref T middle = ref Unsafe.Add(ref elements, inMiddle);
		ref T last = ref Unsafe.Add(ref elements, inLast);

		if (compare.Invoke(middle, first))
			(first, middle) = (middle, first);

		if (compare.Invoke(last, first))
			(first, last) = (last, first);

		if (compare.Invoke(last, middle))
			(middle, last) = (last, middle);
	}

	/// <summary>
	/// Helper function for QuickSort using the Ninther method, will move the pivot element to inMiddle.
	/// </summary>
	public static void QuickSortNinther<T, TLess>(Span<T> elements, int first, int middle, int last, TLess compare) where TLess : ILess<T>, allows ref struct
	{
		JPH.Assert((uint)first < (uint)elements.Length && (uint)last < (uint)elements.Length);
		QuickSortNinther(ref MemoryMarshal.GetReference(elements), first, middle, last, compare);
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private static void QuickSortNinther<T, TLess>(ref T elements, int first, int middle, int last, TLess compare) where TLess : ILess<T>, allows ref struct
	{
		// Divide the range in 8 equal parts (this means there are 9 points)
		var diff = (last - first) >> 3;
		var two_diff = diff << 1;

		// Median of first 3 points
		int mid1 = first + diff;
		QuickSortMedianOfThree(ref elements, first, mid1, first + two_diff, compare);

		// Median of second 3 points
		QuickSortMedianOfThree(ref elements, middle - diff, middle, middle + diff, compare);

		// Median of third 3 points
		int mid3 = last - diff;
		QuickSortMedianOfThree(ref elements, last - two_diff, mid3, last, compare);

		// Determine the median of the 3 medians
		QuickSortMedianOfThree(ref elements, mid1, middle, mid3, compare);
	}

	/// <summary>
	/// Implementation of the quick sort algorithm. The STL version implementation is not consistent across platforms.
	/// </summary>
	public static void QuickSort<T, TLess>(Span<T> elements, int begin, int end, TLess compare) where TLess : ILess<T>, allows ref struct
	{
		JPH.Assert(begin >= 0 && begin <= end && end <= elements.Length);
		QuickSort(ref MemoryMarshal.GetReference(elements), begin, end, compare);
	}

	private static void QuickSort<T, TLess>(ref T elements, int begin, int end, TLess compare) where TLess : ILess<T>, allows ref struct
	{
		// Implementation based on https://en.wikipedia.org/wiki/Quicksort using Hoare's partition scheme

		// Loop so that we only need to do 1 recursive call instead of 2.
		for (;;)
		{
			// If there's less than 2 elements we're done
			var num_elements = end - begin;
			if (num_elements < 2)
				return;

			// Fall back to insertion sort if there are too few elements
			if (num_elements <= 32)
			{
				InsertionSort(ref elements, begin, end, compare);
				return;
			}

			// Determine pivot
			int pivot_iterator = begin + ((num_elements - 1) >> 1);
			QuickSortNinther(ref elements, begin, pivot_iterator, end - 1, compare);
			var pivot = Unsafe.Add(ref elements, pivot_iterator);

			// Left and right iterators
			int i = begin;
			int j = end;

			for (;;)
			{
				// Find the first element that is bigger than the pivot
				while (compare.Invoke(Unsafe.Add(ref elements, i), pivot))
					i++;

				// Find the last element that is smaller than the pivot
				do
					--j;
				while (compare.Invoke(pivot, Unsafe.Add(ref elements, j)));

				// If the two iterators crossed, we're done
				if (i >= j)
					break;

				// Swap the elements
				ref T element_i = ref Unsafe.Add(ref elements, i);
				ref T element_j = ref Unsafe.Add(ref elements, j);
				(element_i, element_j) = (element_j, element_i);

				// Note that the first while loop in this function should
				// have been do i++ while (...) but since we cannot decrement
				// the iterator from inBegin we left that out, so we need to do
				// it here.
				++i;
			}

			// Include the middle element on the left side
			j++;

			// Check which partition is smaller
			if (j - begin < end - j)
			{
				// Left side is smaller, recurse to left first
				QuickSort(ref elements, begin, j, compare);

				// Loop again with the right side to avoid a call
				begin = j;
			}
			else
			{
				// Right side is smaller, recurse to right first
				QuickSort(ref elements, j, end, compare);

				// Loop again with the left side to avoid a call
				end = j;
			}
		}
	}

	/// <summary>
	/// Implementation of quick sort algorithm without comparator.
	/// </summary>
	public static void QuickSort<T>(Span<T> elements, int begin, int end) where T : IComparable<T> => QuickSort(elements, begin, end, new DefaultLess<T>());

	// Overloads taking a delegate, for call sites that keep the source's lambda
	public static void QuickSort<T>(Span<T> elements, int begin, int end, Func<T, T, bool> compare) => QuickSort(elements, begin, end, new FuncLess<T>(compare));
}
