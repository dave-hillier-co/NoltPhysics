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
	private Span<T> _buffer;
	private T[]? _rented;
	private int _count;

	/// Pool-backed list with no initial buffer (STLTempAllocator)
	public LocalList()
	{
		_buffer = default;
		_rented = null;
		_count = 0;
	}

	/// List that starts on inBuffer (STLLocalAllocator<T, N>: stackalloc T[N] or an InlineArray as span)
	public LocalList(Span<T> buffer)
	{
		_buffer = buffer;
		_rented = null;
		_count = 0;
	}

	public readonly int Count => _count;

	public readonly int Capacity => _buffer.Length;

	public ref T this[int index]
	{
		get
		{
			if ((uint)index >= (uint)_count)
				ThrowIndexOutOfRange();
			return ref _buffer[index];
		}
	}

	public ref T this[Index inIndex]
	{
		get
		{
			int index = inIndex.GetOffset(_count);
			if ((uint)index >= (uint)_count)
				ThrowIndexOutOfRange();
			return ref _buffer[index];
		}
	}

	public void Add(T item)
	{
		if (_count == _buffer.Length)
			Grow(_count + 1);
		_buffer[_count++] = item;
	}

	public void AddRange(ReadOnlySpan<T> items)
	{
		if (_count + items.Length > _buffer.Length)
			Grow(_count + items.Length);
		items.CopyTo(_buffer.Slice(_count));
		_count += items.Length;
	}

	public void Insert(int index, T item)
	{
		if ((uint)index > (uint)_count)
			ThrowIndexOutOfRange();
		if (_count == _buffer.Length)
			Grow(_count + 1);
		_buffer.Slice(index, _count - index).CopyTo(_buffer.Slice(index + 1));
		_buffer[index] = item;
		++_count;
	}

	public void RemoveAt(int index) => RemoveRange(index, 1);

	public void RemoveRange(int index, int count)
	{
		if (index < 0 || count < 0 || index > _count - count)
			ThrowIndexOutOfRange();
		_buffer.Slice(index + count, _count - index - count).CopyTo(_buffer.Slice(index));
		_count -= count;
		if (RuntimeHelpers.IsReferenceOrContainsReferences<T>())
			_buffer.Slice(_count, count).Clear();
	}

	public void Clear()
	{
		if (RuntimeHelpers.IsReferenceOrContainsReferences<T>())
			_buffer.Slice(0, _count).Clear();
		_count = 0;
	}

	/// a.reserve(n)
	public void EnsureCapacity(int capacity)
	{
		if (capacity > _buffer.Length)
			Grow(capacity);
	}

	/// a.resize(n): new elements are default(T)
	public void Resize(int newSize)
	{
		if (newSize > _count)
		{
			EnsureCapacity(newSize);
			_buffer.Slice(_count, newSize - _count).Clear();
		}
		else if (RuntimeHelpers.IsReferenceOrContainsReferences<T>())
			_buffer.Slice(newSize, _count - newSize).Clear();
		_count = newSize;
	}

	/// Perf: a.resize(n) for a type the source default constructs trivially (no initialisation): the new elements are left as they are.
	/// Only for unmanaged T whose new elements are written before they are read.
	public void ResizeUninitialized(int newSize)
	{
		if (newSize > _count)
			EnsureCapacity(newSize);
		_count = newSize;
	}

	/// a.resize(n, value)
	public void Resize(int newSize, T value)
	{
		int oldCount = _count;
		Resize(newSize);
		if (newSize > oldCount)
			_buffer.Slice(oldCount, newSize - oldCount).Fill(value);
	}

	/// The elements as a span (a.data() with a.size()). Invalidated by any later Add or Resize that spills.
	public readonly Span<T> AsSpan() => _buffer.Slice(0, _count);

	/// Allows foreach (ref T e in list.AsSpan()) and foreach over the list itself
	public readonly Span<T>.Enumerator GetEnumerator() => AsSpan().GetEnumerator();

	/// Returns the rented array, if any. The list is empty afterwards.
	[MethodImpl(MethodImplOptions.AggressiveInlining)] // Perf: a call per scope otherwise, and almost every list stays on its caller's buffer
	public void Dispose()
	{
		T[]? rented = _rented;
		_rented = null;
		_buffer = default;
		_count = 0;
		if (rented != null)
			ReturnRented(rented);
	}

	private static void ReturnRented(T[] rented) => ArrayPool<T>.Shared.Return(rented, RuntimeHelpers.IsReferenceOrContainsReferences<T>());

	private void Grow(int minCapacity)
	{
		int newCapacity = Math.Max(Math.Max(minCapacity, _buffer.Length * 2), 4);
		T[] newArray = ArrayPool<T>.Shared.Rent(newCapacity);
		_buffer.Slice(0, _count).CopyTo(newArray);

		T[]? oldArray = _rented;
		_rented = newArray;
		_buffer = newArray;

		if (oldArray != null)
			ArrayPool<T>.Shared.Return(oldArray, RuntimeHelpers.IsReferenceOrContainsReferences<T>());
	}

	private static void ThrowIndexOutOfRange() => throw new ArgumentOutOfRangeException("inIndex");
}
