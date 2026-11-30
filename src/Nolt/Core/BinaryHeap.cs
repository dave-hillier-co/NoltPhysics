// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public static partial class JPH
{
	/// <summary>
	/// Push a new element into a binary max-heap.
	/// [inBegin, inEnd - 1) must be a a valid heap. Element inEnd - 1 will be inserted into the heap. The heap will be [inBegin, inEnd) after this call.
	/// inPred is a function that returns true if the first element is less or equal than the second element.
	/// See: https://en.wikipedia.org/wiki/Binary_heap
	/// </summary>
	public static void BinaryHeapPush<T, TLess>(Span<T> elements, int begin, int end, TLess pred) where TLess : ILess<T>, allows ref struct
	{
		// using diff_t = typename std::iterator_traits<Iterator>::difference_type;
		// using elem_t = typename std::iterator_traits<Iterator>::value_type;

		// New heap size
		int count = end - begin;

		// Start from the last element
		int current = count - 1;
		while (current > 0)
		{
			// Get current element
			ref T current_elem = ref elements[begin + current];

			// Get parent element
			int parent = (current - 1) >> 1;
			ref T parent_elem = ref elements[begin + parent];

			// Sort them so that the parent is larger than the child
			if (pred.Invoke(parent_elem, current_elem))
			{
				(parent_elem, current_elem) = (current_elem, parent_elem);
				current = parent;
			}
			else
			{
				// When there's no change, we're done
				break;
			}
		}
	}

	/// <summary>
	/// Pop an element from a binary max-heap.
	/// [inBegin, inEnd) must be a valid heap. The largest element will be removed from the heap. The heap will be [inBegin, inEnd - 1) after this call.
	/// inPred is a function that returns true if the first element is less or equal than the second element.
	/// See: https://en.wikipedia.org/wiki/Binary_heap
	/// </summary>
	public static void BinaryHeapPop<T, TLess>(Span<T> elements, int begin, int end, TLess pred) where TLess : ILess<T>, allows ref struct
	{
		// using diff_t = typename std::iterator_traits<Iterator>::difference_type;

		// Begin by moving the highest element to the end, this is the popped element
		(elements[end - 1], elements[begin]) = (elements[begin], elements[end - 1]);

		// New heap size
		int count = end - begin - 1;

		// Start from the root
		int largest = 0;
		for (;;)
		{
			// Get first child
			int child = (largest << 1) + 1;

			// Check if we're beyond the end of the heap, if so the 2nd child is also beyond the end
			if (child >= count)
				break;

			// Remember the largest element from the previous iteration
			int prev_largest = largest;

			// Check if first child is bigger, if so select it
			if (pred.Invoke(elements[begin + largest], elements[begin + child]))
				largest = child;

			// Switch to the second child
			++child;

			// Check if second child is bigger, if so select it
			if (child < count && pred.Invoke(elements[begin + largest], elements[begin + child]))
				largest = child;

			// If there was no change, we're done
			if (prev_largest == largest)
				break;

			// Swap element
			(elements[begin + prev_largest], elements[begin + largest]) = (elements[begin + largest], elements[begin + prev_largest]);
		}
	}

	// Overloads taking a delegate, for call sites that keep the source's lambda
	public static void BinaryHeapPush<T>(Span<T> elements, int begin, int end, Func<T, T, bool> pred) => BinaryHeapPush(elements, begin, end, new FuncLess<T>(pred));

	public static void BinaryHeapPop<T>(Span<T> elements, int begin, int end, Func<T, T, bool> pred) => BinaryHeapPop(elements, begin, end, new FuncLess<T>(pred));
}
