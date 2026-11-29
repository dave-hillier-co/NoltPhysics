using System;
using System.Collections.Generic;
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
	/// std::vector::resize(n): new elements are default(T). Shrinking removes the tail.
	public static void Resize<T>(this List<T> ioList, int inNewSize)
	{
		int old_size = ioList.Count;
		if (inNewSize < old_size)
		{
			ioList.RemoveRange(inNewSize, old_size - inNewSize);
		}
		else if (inNewSize > old_size)
		{
			CollectionsMarshal.SetCount(ioList, inNewSize);

			// SetCount exposes stale elements when growing
			CollectionsMarshal.AsSpan(ioList).Slice(old_size).Clear();
		}
	}

	/// std::vector::resize(n, value): new elements are copies of inValue. Shrinking removes the tail.
	public static void Resize<T>(this List<T> ioList, int inNewSize, T inValue)
	{
		int old_size = ioList.Count;
		if (inNewSize < old_size)
		{
			ioList.RemoveRange(inNewSize, old_size - inNewSize);
		}
		else if (inNewSize > old_size)
		{
			CollectionsMarshal.SetCount(ioList, inNewSize);
			CollectionsMarshal.AsSpan(ioList).Slice(old_size).Fill(inValue);
		}
	}

	/// std::vector::assign(n, value): replaces the content by inCount copies of inValue
	public static void Assign<T>(this List<T> ioList, int inCount, T inValue)
	{
		ioList.Clear();
		CollectionsMarshal.SetCount(ioList, inCount);
		CollectionsMarshal.AsSpan(ioList).Fill(inValue);
	}

	/// std::vector::assign(first, last): replaces the content by a copy of inRange.
	/// inRange may alias the list itself.
	public static void Assign<T>(this List<T> ioList, ReadOnlySpan<T> inRange)
	{
		if (inRange.Length == 0)
		{
			ioList.Clear();
			return;
		}

		// Copy first, so a range that is a slice of the list itself survives the resize
		T[] copy = inRange.ToArray();
		ioList.Clear();
		CollectionsMarshal.SetCount(ioList, copy.Length);
		copy.CopyTo(CollectionsMarshal.AsSpan(ioList));
	}

	/// std::vector::assign(first, last) over any sequence
	public static void Assign<T>(this List<T> ioList, IEnumerable<T> inRange)
	{
		List<T> copy = new List<T>(inRange);
		ioList.Clear();
		ioList.AddRange(copy);
	}
}

/// Releases a read lock taken by SharedMutex.ReadScope
public readonly struct ReadScopeLock : IDisposable
{
	private readonly SharedMutex mLock;

	internal ReadScopeLock(SharedMutex inLock)
	{
		mLock = inLock;
	}

	public void Dispose()
	{
		mLock?.ExitReadLock();
	}
}

/// Releases a write lock taken by SharedMutex.WriteScope
public readonly struct WriteScopeLock : IDisposable
{
	private readonly SharedMutex mLock;

	internal WriteScopeLock(SharedMutex inLock)
	{
		mLock = inLock;
	}

	public void Dispose()
	{
		mLock?.ExitWriteLock();
	}
}

/// Helpers for atomic<T> that Interlocked does not provide. The field is a plain field accessed through ref.
public static class PortAtomic
{
	/// fetch_or on an atomic of any integer width: ors inValue into the field and returns the value it held
	/// before. Interlocked.Or has no 8 or 16 bit overload, so this is a compare-exchange loop.
	public static T Or<T>(ref T ioField, T inValue) where T : struct, System.Numerics.IBinaryInteger<T>
	{
		T observed = ioField;	// a stale read only costs one more turn of the loop
		for (;;)
		{
			T previous = Interlocked.CompareExchange(ref ioField, observed | inValue, observed);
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
	public static unsafe ushort Or(ref ushort ioField, ushort inValue)
	{
		// The object holding the field is at least 4 byte aligned, so the offset inside the word does not change if the GC moves it
		nint offset = (nint)Unsafe.AsPointer(ref ioField) & 2;
		ref uint word = ref Unsafe.As<byte, uint>(ref Unsafe.SubtractByteOffset(ref Unsafe.As<ushort, byte>(ref ioField), offset));
		int shift = (int)offset << 3;
		uint previous = Interlocked.Or(ref word, (uint)inValue << shift);
		return (ushort)(previous >> shift);
	}

	/// fetch_and: ands inValue into the field and returns the value it held before.
	public static T And<T>(ref T ioField, T inValue) where T : struct, System.Numerics.IBinaryInteger<T>
	{
		T observed = ioField;	// a stale read only costs one more turn of the loop
		for (;;)
		{
			T previous = Interlocked.CompareExchange(ref ioField, observed & inValue, observed);
			if (previous == observed)
				return previous;
			observed = previous;
		}
	}

	/// compare_exchange_strong and compare_exchange_weak: if the field equals ioExpected it becomes inDesired and
	/// true is returned; otherwise the observed value is written back into ioExpected and false is returned.
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool CompareExchange<T>(ref T ioField, ref T ioExpected, T inDesired)
	{
		T observed;
		if (typeof(T) == typeof(float))
		{
			float f = Interlocked.CompareExchange(ref Unsafe.As<T, float>(ref ioField), Unsafe.As<T, float>(ref inDesired), Unsafe.As<T, float>(ref ioExpected));
			observed = Unsafe.As<float, T>(ref f);
			if (BitConverter.SingleToInt32Bits(f) == BitConverter.SingleToInt32Bits(Unsafe.As<T, float>(ref ioExpected)))
				return true;
		}
		else if (typeof(T) == typeof(double))
		{
			double d = Interlocked.CompareExchange(ref Unsafe.As<T, double>(ref ioField), Unsafe.As<T, double>(ref inDesired), Unsafe.As<T, double>(ref ioExpected));
			observed = Unsafe.As<double, T>(ref d);
			if (BitConverter.DoubleToInt64Bits(d) == BitConverter.DoubleToInt64Bits(Unsafe.As<T, double>(ref ioExpected)))
				return true;
		}
		else
		{
			observed = Interlocked.CompareExchange(ref ioField, inDesired, ioExpected);
			if (EqualityComparer<T>.Default.Equals(observed, ioExpected))
				return true;
		}

		ioExpected = observed;
		return false;
	}

	/// AtomicMin: atomically stores min(field, inValue), returns true if the field was updated
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool Min<T>(ref T ioField, T inValue) where T : IComparisonOperators<T, T, bool>
	{
		T cur_value = ioField; // A stale read only costs one extra failed exchange, which writes back the observed value
		while (cur_value > inValue)
			if (CompareExchange(ref ioField, ref cur_value, inValue))
				return true;
		return false;
	}

	/// AtomicMax: atomically stores max(field, inValue), returns true if the field was updated
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool Max<T>(ref T ioField, T inValue) where T : IComparisonOperators<T, T, bool>
	{
		T cur_value = ioField; // A stale read only costs one extra failed exchange, which writes back the observed value
		while (cur_value < inValue)
			if (CompareExchange(ref ioField, ref cur_value, inValue))
				return true;
		return false;
	}
}

/// std::lower_bound, std::upper_bound and std::shuffle with the source's semantics. Positions are indices.
public static class PortAlgorithms
{
	/// std::lower_bound(first, last, value, comp): index of the first element for which !inLess(element, inValue)
	/// (the range must be partitioned by it), or the length if there is none.
	public static int LowerBound<T, V>(ReadOnlySpan<T> inRange, V inValue, Func<T, V, bool> inLess)
	{
		return LowerBound(inRange, inValue, new FuncLess<T, V>(inLess));
	}

	/// std::lower_bound with a struct comparer, for call sites whose lambda the source passes as a template argument
	public static int LowerBound<T, V, TLess>(ReadOnlySpan<T> inRange, V inValue, TLess inLess) where TLess : ILess<T, V>, allows ref struct
	{
		int first = 0;
		int count = inRange.Length;
		while (count > 0)
		{
			int step = count / 2;
			int it = first + step;
			if (inLess.Invoke(inRange[it], inValue))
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
	public static int LowerBound<T>(ReadOnlySpan<T> inRange, T inValue)
	{
		Comparer<T> comparer = Comparer<T>.Default;
		return LowerBound(inRange, inValue, (T inElement, T inV) => comparer.Compare(inElement, inV) < 0);
	}

	public static int LowerBound<T, V>(List<T> inRange, V inValue, Func<T, V, bool> inLess)
	{
		return LowerBound(CollectionsMarshal.AsSpan(inRange), inValue, inLess);
	}

	public static int LowerBound<T>(List<T> inRange, T inValue)
	{
		return LowerBound(CollectionsMarshal.AsSpan(inRange), inValue);
	}

	/// std::upper_bound(first, last, value, comp): index of the first element for which inLess(inValue, element),
	/// or the length if there is none.
	public static int UpperBound<T, V>(ReadOnlySpan<T> inRange, V inValue, Func<V, T, bool> inLess)
	{
		return UpperBound(inRange, inValue, new FuncLess<V, T>(inLess));
	}

	/// std::upper_bound with a struct comparer, for call sites whose lambda the source passes as a template argument
	public static int UpperBound<T, V, TLess>(ReadOnlySpan<T> inRange, V inValue, TLess inLess) where TLess : ILess<V, T>, allows ref struct
	{
		int first = 0;
		int count = inRange.Length;
		while (count > 0)
		{
			int step = count / 2;
			int it = first + step;
			if (!inLess.Invoke(inValue, inRange[it]))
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
	public static int UpperBound<T>(ReadOnlySpan<T> inRange, T inValue)
	{
		Comparer<T> comparer = Comparer<T>.Default;
		return UpperBound(inRange, inValue, (T inV, T inElement) => comparer.Compare(inV, inElement) < 0);
	}

	public static int UpperBound<T, V>(List<T> inRange, V inValue, Func<V, T, bool> inLess)
	{
		return UpperBound(CollectionsMarshal.AsSpan(inRange), inValue, inLess);
	}

	public static int UpperBound<T>(List<T> inRange, T inValue)
	{
		return UpperBound(CollectionsMarshal.AsSpan(inRange), inValue);
	}

	/// std::shuffle(first, last, engine): Fisher-Yates driven by inRandom. Test code only, the sequence is not the C++ one.
	public static void Shuffle<T>(Span<T> ioRange, IRandomEngine inRandom)
	{
		for (int i = ioRange.Length - 1; i > 0; --i)
		{
			int j = new UniformIntDistribution<int>(0, i).Invoke(inRandom);
			(ioRange[i], ioRange[j]) = (ioRange[j], ioRange[i]);
		}
	}

	public static void Shuffle<T>(List<T> ioRange, IRandomEngine inRandom)
	{
		Shuffle(CollectionsMarshal.AsSpan(ioRange), inRandom);
	}
}
