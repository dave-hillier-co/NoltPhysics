// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2022 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public static partial class JPH
{
	/// <summary>
	/// Implementation of the insertion sort algorithm.
	/// </summary>
	public static void InsertionSort<T, TLess>(Span<T> ioElements, int inBegin, int inEnd, TLess inCompare) where TLess : ILess<T>, allows ref struct
	{
		// Empty arrays don't need to be sorted
		if (inBegin != inEnd)
		{
			// Start at the second element
			for (int i = inBegin + 1; i != inEnd; ++i)
			{
				// Move this element to a temporary value
				var x = ioElements[i];

				// Check if the element goes before inBegin (we can't decrement the iterator before inBegin so this needs to be a separate branch)
				if (inCompare.Invoke(x, ioElements[inBegin]))
				{
					// Move all elements to the right to make space for x
					int prev;
					for (int j = i; j != inBegin; j = prev)
					{
						prev = j - 1;
						ioElements[j] = ioElements[prev];
					}

					// Move x to the first place
					ioElements[inBegin] = x;
				}
				else
				{
					// Move elements to the right as long as they are bigger than x
					int j = i;
					for (int prev = j - 1; inCompare.Invoke(x, ioElements[prev]); j = prev, --prev)
						ioElements[j] = ioElements[prev];

					// Move x into place
					ioElements[j] = x;
				}
			}
		}
	}

	/// <summary>
	/// Implementation of insertion sort algorithm without comparator.
	/// </summary>
	public static void InsertionSort<T>(Span<T> ioElements, int inBegin, int inEnd) where T : IComparable<T>
	{
		InsertionSort(ioElements, inBegin, inEnd, new DefaultLess<T>());
	}

	// Overloads taking a delegate, for call sites that keep the source's lambda
	public static void InsertionSort<T>(Span<T> ioElements, int inBegin, int inEnd, Func<T, T, bool> inCompare)
	{
		InsertionSort(ioElements, inBegin, inEnd, new FuncLess<T>(inCompare));
	}
}
