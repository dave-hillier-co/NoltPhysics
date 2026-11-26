// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2022 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public static partial class JPH
{
	/// <summary>
	/// Helper function for QuickSort, will move the pivot element to inMiddle.
	/// </summary>
	public static void QuickSortMedianOfThree<T, TLess>(Span<T> ioElements, int inFirst, int inMiddle, int inLast, TLess inCompare) where TLess : ILess<T>, allows ref struct
	{
		// This should be guaranteed because we switch over to insertion sort when there's 32 or less elements
		JPH.Assert(inFirst != inMiddle && inMiddle != inLast);

		if (inCompare.Invoke(ioElements[inMiddle], ioElements[inFirst]))
			(ioElements[inFirst], ioElements[inMiddle]) = (ioElements[inMiddle], ioElements[inFirst]);

		if (inCompare.Invoke(ioElements[inLast], ioElements[inFirst]))
			(ioElements[inFirst], ioElements[inLast]) = (ioElements[inLast], ioElements[inFirst]);

		if (inCompare.Invoke(ioElements[inLast], ioElements[inMiddle]))
			(ioElements[inMiddle], ioElements[inLast]) = (ioElements[inLast], ioElements[inMiddle]);
	}

	/// <summary>
	/// Helper function for QuickSort using the Ninther method, will move the pivot element to inMiddle.
	/// </summary>
	public static void QuickSortNinther<T, TLess>(Span<T> ioElements, int inFirst, int inMiddle, int inLast, TLess inCompare) where TLess : ILess<T>, allows ref struct
	{
		// Divide the range in 8 equal parts (this means there are 9 points)
		var diff = (inLast - inFirst) >> 3;
		var two_diff = diff << 1;

		// Median of first 3 points
		int mid1 = inFirst + diff;
		QuickSortMedianOfThree(ioElements, inFirst, mid1, inFirst + two_diff, inCompare);

		// Median of second 3 points
		QuickSortMedianOfThree(ioElements, inMiddle - diff, inMiddle, inMiddle + diff, inCompare);

		// Median of third 3 points
		int mid3 = inLast - diff;
		QuickSortMedianOfThree(ioElements, inLast - two_diff, mid3, inLast, inCompare);

		// Determine the median of the 3 medians
		QuickSortMedianOfThree(ioElements, mid1, inMiddle, mid3, inCompare);
	}

	/// <summary>
	/// Implementation of the quick sort algorithm. The STL version implementation is not consistent across platforms.
	/// </summary>
	public static void QuickSort<T, TLess>(Span<T> ioElements, int inBegin, int inEnd, TLess inCompare) where TLess : ILess<T>, allows ref struct
	{
		// Implementation based on https://en.wikipedia.org/wiki/Quicksort using Hoare's partition scheme

		// Loop so that we only need to do 1 recursive call instead of 2.
		for (;;)
		{
			// If there's less than 2 elements we're done
			var num_elements = inEnd - inBegin;
			if (num_elements < 2)
				return;

			// Fall back to insertion sort if there are too few elements
			if (num_elements <= 32)
			{
				InsertionSort(ioElements, inBegin, inEnd, inCompare);
				return;
			}

			// Determine pivot
			int pivot_iterator = inBegin + ((num_elements - 1) >> 1);
			QuickSortNinther(ioElements, inBegin, pivot_iterator, inEnd - 1, inCompare);
			var pivot = ioElements[pivot_iterator];

			// Left and right iterators
			int i = inBegin;
			int j = inEnd;

			for (;;)
			{
				// Find the first element that is bigger than the pivot
				while (inCompare.Invoke(ioElements[i], pivot))
					i++;

				// Find the last element that is smaller than the pivot
				do
					--j;
				while (inCompare.Invoke(pivot, ioElements[j]));

				// If the two iterators crossed, we're done
				if (i >= j)
					break;

				// Swap the elements
				(ioElements[i], ioElements[j]) = (ioElements[j], ioElements[i]);

				// Note that the first while loop in this function should
				// have been do i++ while (...) but since we cannot decrement
				// the iterator from inBegin we left that out, so we need to do
				// it here.
				++i;
			}

			// Include the middle element on the left side
			j++;

			// Check which partition is smaller
			if (j - inBegin < inEnd - j)
			{
				// Left side is smaller, recurse to left first
				QuickSort(ioElements, inBegin, j, inCompare);

				// Loop again with the right side to avoid a call
				inBegin = j;
			}
			else
			{
				// Right side is smaller, recurse to right first
				QuickSort(ioElements, j, inEnd, inCompare);

				// Loop again with the left side to avoid a call
				inEnd = j;
			}
		}
	}

	/// <summary>
	/// Implementation of quick sort algorithm without comparator.
	/// </summary>
	public static void QuickSort<T>(Span<T> ioElements, int inBegin, int inEnd) where T : IComparable<T>
	{
		QuickSort(ioElements, inBegin, inEnd, new DefaultLess<T>());
	}

	// Overloads taking a delegate, for call sites that keep the source's lambda
	public static void QuickSort<T>(Span<T> ioElements, int inBegin, int inEnd, Func<T, T, bool> inCompare)
	{
		QuickSort(ioElements, inBegin, inEnd, new FuncLess<T>(inCompare));
	}
}
