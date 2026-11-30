// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2022 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

public static partial class JPH
{
	/// <summary>
	/// Implementation of the insertion sort algorithm.
	/// </summary>
	public static void InsertionSort<T, TLess>(Span<T> elements, int begin, int end, TLess compare) where TLess : ILess<T>, allows ref struct
	{
		// Port: the source walks iterators; the range is asserted and walked through a ref, so there is no bounds check per element
		JPH.Assert(begin >= 0 && begin <= end && end <= elements.Length);
		InsertionSort(ref MemoryMarshal.GetReference(elements), begin, end, compare);
	}

	private static void InsertionSort<T, TLess>(ref T elements, int begin, int end, TLess compare) where TLess : ILess<T>, allows ref struct
	{
		// Empty arrays don't need to be sorted
		if (begin != end)
		{
			// Start at the second element
			for (int i = begin + 1; i != end; ++i)
			{
				// Move this element to a temporary value
				var x = Unsafe.Add(ref elements, i);

				// Check if the element goes before inBegin (we can't decrement the iterator before inBegin so this needs to be a separate branch)
				if (compare.Invoke(x, Unsafe.Add(ref elements, begin)))
				{
					// Move all elements to the right to make space for x
					int prev;
					for (int j = i; j != begin; j = prev)
					{
						prev = j - 1;
						Unsafe.Add(ref elements, j) = Unsafe.Add(ref elements, prev);
					}

					// Move x to the first place
					Unsafe.Add(ref elements, begin) = x;
				}
				else
				{
					// Move elements to the right as long as they are bigger than x
					int j = i;
					for (int prev = j - 1; compare.Invoke(x, Unsafe.Add(ref elements, prev)); j = prev, --prev)
						Unsafe.Add(ref elements, j) = Unsafe.Add(ref elements, prev);

					// Move x into place
					Unsafe.Add(ref elements, j) = x;
				}
			}
		}
	}

	/// <summary>
	/// Implementation of insertion sort algorithm without comparator.
	/// </summary>
	public static void InsertionSort<T>(Span<T> elements, int begin, int end) where T : IComparable<T> => InsertionSort(elements, begin, end, new DefaultLess<T>());

	// Overloads taking a delegate, for call sites that keep the source's lambda
	public static void InsertionSort<T>(Span<T> elements, int begin, int end, Func<T, T, bool> compare) => InsertionSort(elements, begin, end, new FuncLess<T>(compare));
}
