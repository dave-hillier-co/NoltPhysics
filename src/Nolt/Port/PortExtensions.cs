using System;
using System.Collections.Generic;
using System.Diagnostics.CodeAnalysis;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Threading;

namespace Nolt;

// Hand-written. Holds only what port/types.json names as a PortExtensions helper:
//   Array<T>.resize        List<T>.Resize(n) and Resize(n, value)
//   Array<T>.assign        List<T>.Assign(...)
//   atomic<T> compare_exchange_strong / _weak, AtomicMin, AtomicMax    PortAtomic
//   SharedMutex shared_lock / unique_lock scopes                       SharedMutex.ReadScope / WriteScope
//   std::lower_bound, std::upper_bound, std::shuffle                   PortAlgorithms
public static class PortExtensions
{
	/// std::vector::resize(n): new elements are value-initialised, as the source's are: a struct gets its parameterless
	/// constructor (so its field initialisers run), a reference is null. Shrinking removes the tail.
	public static void Resize<[DynamicallyAccessedMembers(DynamicallyAccessedMemberTypes.PublicParameterlessConstructor)] T>(this List<T> list, int newSize)
	{
		int oldSize = list.Count;
		if (newSize < oldSize)
		{
			list.RemoveRange(newSize, oldSize - newSize);
		}
		else if (newSize > oldSize)
		{
			CollectionsMarshal.SetCount(list, newSize);

			// SetCount exposes stale elements when growing
			Span<T> added = CollectionsMarshal.AsSpan(list).Slice(oldSize);
			if (ValueInitialised<T>.IsDefault)
				added.Clear();
			else
				added.Fill(ValueInitialised<T>.Value);
		}
	}

	/// The value std::vector::resize gives a new element of type T, computed once per type
	private static class ValueInitialised<[DynamicallyAccessedMembers(DynamicallyAccessedMemberTypes.PublicParameterlessConstructor)] T>
	{
		public static readonly T Value = typeof(T).IsValueType ? Activator.CreateInstance<T>() : default;
		public static readonly bool IsDefault = !typeof(T).IsValueType || IsAllZero();

		// Byte comparison, not Equals: built-in Equals throws on InlineArray structs. Null references are zero bytes too.
		private static bool IsAllZero()
		{
			T value = Value;
			ReadOnlySpan<byte> bytes = MemoryMarshal.CreateReadOnlySpan(ref Unsafe.As<T, byte>(ref value), Unsafe.SizeOf<T>());
			return !bytes.ContainsAnyExcept((byte)0);
		}
	}

	/// std::vector::resize(n, value): new elements are copies of value. Shrinking removes the tail.
	public static void Resize<T>(this List<T> list, int newSize, T value)
	{
		int oldSize = list.Count;
		if (newSize < oldSize)
		{
			list.RemoveRange(newSize, oldSize - newSize);
		}
		else if (newSize > oldSize)
		{
			CollectionsMarshal.SetCount(list, newSize);
			CollectionsMarshal.AsSpan(list).Slice(oldSize).Fill(value);
		}
	}

	/// std::vector::assign(n, value): replaces the content by count copies of value
	public static void Assign<T>(this List<T> list, int count, T value)
	{
		list.Clear();
		CollectionsMarshal.SetCount(list, count);
		CollectionsMarshal.AsSpan(list).Fill(value);
	}

	/// std::vector::assign(first, last): replaces the content by a copy of range.
	/// range may alias the list itself.
	public static void Assign<T>(this List<T> list, ReadOnlySpan<T> range)
	{
		if (range.Length == 0)
		{
			list.Clear();
			return;
		}

		// A range that is a slice of the list itself is copied first, so that it survives the resize
		if (range.Overlaps(CollectionsMarshal.AsSpan(list)))
		{
			T[] copy = range.ToArray();
			list.Clear();
			CollectionsMarshal.SetCount(list, copy.Length);
			copy.CopyTo(CollectionsMarshal.AsSpan(list));
			return;
		}
		list.Clear();
		CollectionsMarshal.SetCount(list, range.Length);
		range.CopyTo(CollectionsMarshal.AsSpan(list));
	}

	/// std::vector::assign from another vector: copies into the list's existing storage (no intermediate copy unless it is the same list)
	public static void Assign<T>(this List<T> list, List<T> other)
	{
		if (ReferenceEquals(list, other))
			return;
		list.Clear();
		list.AddRange(other);
	}

	/// std::vector::assign(first, last) over any sequence
	public static void Assign<T>(this List<T> list, IEnumerable<T> range)
	{
		List<T> copy = new(range);
		list.Clear();
		list.AddRange(copy);
	}
}

/// Releases a read lock taken by SharedMutex.ReadScope
public readonly struct ReadScopeLock : IDisposable
{
	private readonly SharedMutex _lock;

	internal ReadScopeLock(SharedMutex inLock)
	{
		_lock = inLock;
	}

	public void Dispose() => _lock?.ExitReadLock();
}

/// Releases a write lock taken by SharedMutex.WriteScope
public readonly struct WriteScopeLock : IDisposable
{
	private readonly SharedMutex _lock;

	internal WriteScopeLock(SharedMutex inLock)
	{
		_lock = inLock;
	}

	public void Dispose() => _lock?.ExitWriteLock();
}

/// Helpers for atomic<T> that Interlocked does not provide. The field is a plain field accessed through ref.
public static class PortAtomic
{
	/// fetch_or on an atomic of any integer width: ors value into the field and returns the value it held
	/// before. Interlocked.Or has no 8 or 16 bit overload, so this is a compare-exchange loop.
	public static T Or<T>(ref T field, T value) where T : struct, System.Numerics.IBinaryInteger<T>
	{
		T observed = field;	// a stale read only costs one more turn of the loop
		for (;;)
		{
			T previous = Interlocked.CompareExchange(ref field, observed | value, observed);
			if (previous == observed)
				return previous;
			observed = previous;
		}
	}

	/// <summary>
	/// fetch_or on a 16 bit atomic, as a single 32 bit Interlocked.Or on the aligned word that holds the field (the other
	/// half is or-ed with zero, so it is unchanged), which is the one atomic instruction the source's fetch_or compiles to
	/// instead of the compare-exchange loop of the generic Or. Little endian, as every target of the port.
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static unsafe ushort Or(ref ushort field, ushort value)
	{
		// The object holding the field is at least 4 byte aligned, so the offset inside the word does not change if the GC moves it
		nint offset = (nint)Unsafe.AsPointer(ref field) & 2;
		ref uint word = ref Unsafe.As<byte, uint>(ref Unsafe.SubtractByteOffset(ref Unsafe.As<ushort, byte>(ref field), offset));
		int shift = (int)offset << 3;
		uint previous = Interlocked.Or(ref word, (uint)value << shift);
		return (ushort)(previous >> shift);
	}

	/// fetch_and: ands value into the field and returns the value it held before.
	public static T And<T>(ref T field, T value) where T : struct, System.Numerics.IBinaryInteger<T>
	{
		T observed = field;	// a stale read only costs one more turn of the loop
		for (;;)
		{
			T previous = Interlocked.CompareExchange(ref field, observed & value, observed);
			if (previous == observed)
				return previous;
			observed = previous;
		}
	}

	/// compare_exchange_strong and compare_exchange_weak: if the field equals expected it becomes desired and
	/// true is returned; otherwise the observed value is written back into expected and false is returned.
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool CompareExchange<T>(ref T field, ref T expected, T desired)
	{
		T observed;
		if (typeof(T) == typeof(float))
		{
			float f = Interlocked.CompareExchange(ref Unsafe.As<T, float>(ref field), Unsafe.As<T, float>(ref desired), Unsafe.As<T, float>(ref expected));
			observed = Unsafe.As<float, T>(ref f);
			if (BitConverter.SingleToInt32Bits(f) == BitConverter.SingleToInt32Bits(Unsafe.As<T, float>(ref expected)))
				return true;
		}
		else if (typeof(T) == typeof(double))
		{
			double d = Interlocked.CompareExchange(ref Unsafe.As<T, double>(ref field), Unsafe.As<T, double>(ref desired), Unsafe.As<T, double>(ref expected));
			observed = Unsafe.As<double, T>(ref d);
			if (BitConverter.DoubleToInt64Bits(d) == BitConverter.DoubleToInt64Bits(Unsafe.As<T, double>(ref expected)))
				return true;
		}
		else
		{
			observed = Interlocked.CompareExchange(ref field, desired, expected);
			if (EqualityComparer<T>.Default.Equals(observed, expected))
				return true;
		}

		expected = observed;
		return false;
	}

	/// Min: atomically stores min(field, value), returns true if the field was updated
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool Min<T>(ref T field, T value) where T : IComparisonOperators<T, T, bool>
	{
		T curValue = field; // A stale read only costs one extra failed exchange, which writes back the observed value
		while (curValue > value)
			if (CompareExchange(ref field, ref curValue, value))
				return true;
		return false;
	}

	/// Max: atomically stores max(field, value), returns true if the field was updated
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool Max<T>(ref T field, T value) where T : IComparisonOperators<T, T, bool>
	{
		T curValue = field; // A stale read only costs one extra failed exchange, which writes back the observed value
		while (curValue < value)
			if (CompareExchange(ref field, ref curValue, value))
				return true;
		return false;
	}
}

/// std::lower_bound, std::upper_bound and std::shuffle with the source's semantics. Positions are indices.
public static class PortAlgorithms
{
	/// std::lower_bound(first, last, value, comp): index of the first element for which !less(element, value)
	/// (the range must be partitioned by it), or the length if there is none.
	public static int LowerBound<T, V>(ReadOnlySpan<T> range, V value, Func<T, V, bool> less) => LowerBound(range, value, new FuncLess<T, V>(less));

	/// std::lower_bound with a struct comparer, for call sites whose lambda the source passes as a template argument
	public static int LowerBound<T, V, TLess>(ReadOnlySpan<T> range, V value, TLess less) where TLess : ILess<T, V>, allows ref struct
	{
		int first = 0;
		int count = range.Length;
		while (count > 0)
		{
			int step = count / 2;
			int it = first + step;
			if (less.Invoke(range[it], value))
			{
				first = it + 1;
				count -= step + 1;
			}
			else
				count = step;
		}
		return first;
	}

	/// std::lower_bound(first, last, value) with operator <
	public static int LowerBound<T>(ReadOnlySpan<T> range, T value)
	{
		Comparer<T> comparer = Comparer<T>.Default;
		return LowerBound(range, value, (T element, T v) => comparer.Compare(element, v) < 0);
	}

	public static int LowerBound<T, V>(List<T> range, V value, Func<T, V, bool> less) => LowerBound(CollectionsMarshal.AsSpan(range), value, less);

	public static int LowerBound<T>(List<T> range, T value) => LowerBound(CollectionsMarshal.AsSpan(range), value);

	/// std::upper_bound(first, last, value, comp): index of the first element for which less(value, element),
	/// or the length if there is none.
	public static int UpperBound<T, V>(ReadOnlySpan<T> range, V value, Func<V, T, bool> less) => UpperBound(range, value, new FuncLess<V, T>(less));

	/// std::upper_bound with a struct comparer, for call sites whose lambda the source passes as a template argument
	public static int UpperBound<T, V, TLess>(ReadOnlySpan<T> range, V value, TLess less) where TLess : ILess<V, T>, allows ref struct
	{
		int first = 0;
		int count = range.Length;
		while (count > 0)
		{
			int step = count / 2;
			int it = first + step;
			if (!less.Invoke(value, range[it]))
			{
				first = it + 1;
				count -= step + 1;
			}
			else
				count = step;
		}
		return first;
	}

	/// std::upper_bound(first, last, value) with operator <
	public static int UpperBound<T>(ReadOnlySpan<T> range, T value)
	{
		Comparer<T> comparer = Comparer<T>.Default;
		return UpperBound(range, value, (T v, T element) => comparer.Compare(v, element) < 0);
	}

	public static int UpperBound<T, V>(List<T> range, V value, Func<V, T, bool> less) => UpperBound(CollectionsMarshal.AsSpan(range), value, less);

	public static int UpperBound<T>(List<T> range, T value) => UpperBound(CollectionsMarshal.AsSpan(range), value);

	/// std::shuffle(first, last, engine): Fisher-Yates driven by random. Test code only, the sequence is not the C++ one.
	public static void Shuffle<T>(Span<T> range, IRandomEngine random)
	{
		for (int i = range.Length - 1; i > 0; --i)
		{
			int j = new UniformIntDistribution<int>(0, i).Invoke(random);
			(range[i], range[j]) = (range[j], range[i]);
		}
	}

	public static void Shuffle<T>(List<T> range, IRandomEngine random) => Shuffle(CollectionsMarshal.AsSpan(range), random);
}
