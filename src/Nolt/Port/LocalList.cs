using System;
using System.Buffers;
using System.Runtime.CompilerServices;

namespace Nolt;

/// Stack-first list for function locals that the source declares as Array<T, STLLocalAllocator<T, N>> or
/// Array<T, STLTempAllocator<T>>. It starts on a caller-provided buffer (stackalloc or an InlineArray) and
/// spills to ArrayPool<T>.Shared when that buffer is full. Declare it with `using var`, so the rented array is
/// returned at the end of the scope, and pass it to other functions by ref, never by value. A using variable is
/// readonly, so it cannot itself be passed by ref (CS1657): a list that is passed on is declared with `var` and
/// disposed in try/finally. Calling its members directly through a using variable is fine.
/// Member names follow the Array<T> entry of the type map; the indexer returns a ref.
public ref struct LocalList<T>
{
	private Span<T> mBuffer;
	private T[]? mRented;
	private int mCount;

	/// Pool-backed list with no initial buffer (STLTempAllocator)
	public LocalList()
	{
		mBuffer = default;
		mRented = null;
		mCount = 0;
	}

	/// List that starts on inBuffer (STLLocalAllocator<T, N>: stackalloc T[N] or an InlineArray as span)
	public LocalList(Span<T> inBuffer)
	{
		mBuffer = inBuffer;
		mRented = null;
		mCount = 0;
	}

	public readonly int Count => mCount;

	public readonly int Capacity => mBuffer.Length;

	public ref T this[int inIndex]
	{
		get
		{
			if ((uint)inIndex >= (uint)mCount)
				ThrowIndexOutOfRange();
			return ref mBuffer[inIndex];
		}
	}

	public ref T this[Index inIndex]
	{
		get
		{
			int index = inIndex.GetOffset(mCount);
			if ((uint)index >= (uint)mCount)
				ThrowIndexOutOfRange();
			return ref mBuffer[index];
		}
	}

	public void Add(T inItem)
	{
		if (mCount == mBuffer.Length)
			Grow(mCount + 1);
		mBuffer[mCount++] = inItem;
	}

	public void AddRange(ReadOnlySpan<T> inItems)
	{
		if (mCount + inItems.Length > mBuffer.Length)
			Grow(mCount + inItems.Length);
		inItems.CopyTo(mBuffer.Slice(mCount));
		mCount += inItems.Length;
	}

	public void Insert(int inIndex, T inItem)
	{
		if ((uint)inIndex > (uint)mCount)
			ThrowIndexOutOfRange();
		if (mCount == mBuffer.Length)
			Grow(mCount + 1);
		mBuffer.Slice(inIndex, mCount - inIndex).CopyTo(mBuffer.Slice(inIndex + 1));
		mBuffer[inIndex] = inItem;
		++mCount;
	}

	public void RemoveAt(int inIndex)
	{
		RemoveRange(inIndex, 1);
	}

	public void RemoveRange(int inIndex, int inCount)
	{
		if (inIndex < 0 || inCount < 0 || inIndex > mCount - inCount)
			ThrowIndexOutOfRange();
		mBuffer.Slice(inIndex + inCount, mCount - inIndex - inCount).CopyTo(mBuffer.Slice(inIndex));
		mCount -= inCount;
		if (RuntimeHelpers.IsReferenceOrContainsReferences<T>())
			mBuffer.Slice(mCount, inCount).Clear();
	}

	public void Clear()
	{
		if (RuntimeHelpers.IsReferenceOrContainsReferences<T>())
			mBuffer.Slice(0, mCount).Clear();
		mCount = 0;
	}

	/// a.reserve(n)
	public void EnsureCapacity(int inCapacity)
	{
		if (inCapacity > mBuffer.Length)
			Grow(inCapacity);
	}

	/// a.resize(n): new elements are default(T)
	public void Resize(int inNewSize)
	{
		if (inNewSize > mCount)
		{
			EnsureCapacity(inNewSize);
			mBuffer.Slice(mCount, inNewSize - mCount).Clear();
		}
		else if (RuntimeHelpers.IsReferenceOrContainsReferences<T>())
			mBuffer.Slice(inNewSize, mCount - inNewSize).Clear();
		mCount = inNewSize;
	}

	/// Perf: a.resize(n) for a type the source default constructs trivially (no initialisation): the new elements are left as they are.
	/// Only for unmanaged T whose new elements are written before they are read.
	public void ResizeUninitialized(int inNewSize)
	{
		if (inNewSize > mCount)
			EnsureCapacity(inNewSize);
		mCount = inNewSize;
	}

	/// a.resize(n, value)
	public void Resize(int inNewSize, T inValue)
	{
		int old_count = mCount;
		Resize(inNewSize);
		if (inNewSize > old_count)
			mBuffer.Slice(old_count, inNewSize - old_count).Fill(inValue);
	}

	/// The elements as a span (a.data() with a.size()). Invalidated by any later Add or Resize that spills.
	public readonly Span<T> AsSpan()
	{
		return mBuffer.Slice(0, mCount);
	}

	/// Allows foreach (ref T e in list.AsSpan()) and foreach over the list itself
	public readonly Span<T>.Enumerator GetEnumerator()
	{
		return AsSpan().GetEnumerator();
	}

	/// Returns the rented array, if any. The list is empty afterwards.
	[MethodImpl(MethodImplOptions.AggressiveInlining)] // Perf: a call per scope otherwise, and almost every list stays on its caller's buffer
	public void Dispose()
	{
		T[]? rented = mRented;
		mRented = null;
		mBuffer = default;
		mCount = 0;
		if (rented != null)
			ReturnRented(rented);
	}

	private static void ReturnRented(T[] inRented)
	{
		ArrayPool<T>.Shared.Return(inRented, RuntimeHelpers.IsReferenceOrContainsReferences<T>());
	}

	private void Grow(int inMinCapacity)
	{
		int new_capacity = Math.Max(Math.Max(inMinCapacity, mBuffer.Length * 2), 4);
		T[] new_array = ArrayPool<T>.Shared.Rent(new_capacity);
		mBuffer.Slice(0, mCount).CopyTo(new_array);

		T[]? old_array = mRented;
		mRented = new_array;
		mBuffer = new_array;

		if (old_array != null)
			ArrayPool<T>.Shared.Return(old_array, RuntimeHelpers.IsReferenceOrContainsReferences<T>());
	}

	private static void ThrowIndexOutOfRange()
	{
		throw new ArgumentOutOfRangeException("inIndex");
	}
}
