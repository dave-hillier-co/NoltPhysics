// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

// Hand-written unit for Jolt/Core/StaticArray.h. One generic struct, StaticArray<T, TStorage>: TStorage is a Storage_<capacity><T> inline array
// that fixes the capacity (the source's StaticArray<T, N>).
// Copying the struct copies the elements and the size (value semantics, as the C++ copy constructor and
// assignment do). The struct is not safe to modify through a copy: a StaticArray reached through a property,
// a readonly field or an `in` parameter is a copy, and push_back on it is lost.
// Elements beyond size() are never read. When T is unmanaged, the parameterless constructor leaves the element storage
// uninitialised, as the C++ does: elements beyond size() hold unspecified values. When T is or contains a reference
// type they are null or references left by an earlier array in the same storage (never garbage).
using System;
using System.Collections;
using System.Collections.Generic;
using System.Diagnostics.CodeAnalysis;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

namespace Nolt;

/// <summary>
/// A StaticArray reached without its element type: the object stream holds a StaticArray field in a box and reads and
/// writes it through this interface (the source instantiates OSReadData and OSWriteData per StaticArray type). Calls
/// through the interface modify the box in place.
/// </summary>
public interface IStaticArray
{
	uint capacity();
	uint size();
	void clear();
	void resize(uint inNewSize);
	object? GetElement(int inIndex);
	void SetElement(int inIndex, object? inValue);
}

/// <summary>The inline buffer of a StaticArray: Storage_N holds N elements and gives the capacity</summary>
public interface IStaticArrayStorage
{
	static abstract uint Capacity { get; }
}

[InlineArray(3)]
public struct Storage_3<T> : IStaticArrayStorage
{
	public static uint Capacity => 3;
	private T mElement0;
}

[InlineArray(4)]
public struct Storage_4<T> : IStaticArrayStorage
{
	public static uint Capacity => 4;
	private T mElement0;
}

[InlineArray(10)]
public struct Storage_10<T> : IStaticArrayStorage
{
	public static uint Capacity => 10;
	private T mElement0;
}

[InlineArray(32)]
public struct Storage_32<T> : IStaticArrayStorage
{
	public static uint Capacity => 32;
	private T mElement0;
}

[InlineArray(64)]
public struct Storage_64<T> : IStaticArrayStorage
{
	public static uint Capacity => 64;
	private T mElement0;
}

[InlineArray(96)]
public struct Storage_96<T> : IStaticArrayStorage
{
	public static uint Capacity => 96;
	private T mElement0;
}

[InlineArray(128)]
public struct Storage_128<T> : IStaticArrayStorage
{
	public static uint Capacity => 128;
	private T mElement0;
}

[InlineArray(192)]
public struct Storage_192<T> : IStaticArrayStorage
{
	public static uint Capacity => 192;
	private T mElement0;
}

[InlineArray(256)]
public struct Storage_256<T> : IStaticArrayStorage
{
	public static uint Capacity => 256;
	private T mElement0;
}

[InlineArray(384)]
public struct Storage_384<T> : IStaticArrayStorage
{
	public static uint Capacity => 384;
	private T mElement0;
}

[InlineArray(1026)]
public struct Storage_1026<T> : IStaticArrayStorage
{
	public static uint Capacity => 1026;
	private T mElement0;
}

[InlineArray(2048)]
public struct Storage_2048<T> : IStaticArrayStorage
{
	public static uint Capacity => 2048;
	private T mElement0;
}

/// <summary>Simple variable length array backed by a fixed size buffer: the capacity is that of TStorage</summary>
public struct StaticArray<T, TStorage> : IEquatable<StaticArray<T, TStorage>>, IList<T>, IHashable, IStaticArray
	where TStorage : struct, IStaticArrayStorage
{
	// using value_type = T;
	// using size_type = uint;

	public static uint Capacity => TStorage.Capacity;

	internal uint mSize;	// protected in the source: types that derive from StaticArray there hold it as a field here and reach the size through it
	private TStorage mElements;

	/// <summary>Default constructor: size 0</summary>
	public StaticArray()
	{
		// Perf: the C++ default constructor only sets mSize = 0 and leaves the element storage uninitialised.
		// Only elements below mSize are ever read, so the storage is left as it is: for unmanaged T it is unspecified,
		// and when T holds references the runtime has already zeroed it (a new object, or a local holding references,
		// which the JIT always zeroes) or it holds the valid references of an earlier array in the same place, so the
		// GC never sees garbage. Elements above size() may keep such references alive until overwritten.
		Unsafe.SkipInit(out this);
		mSize = 0;
	}

	/// <summary>Puts storage that was never initialised into the empty state (size 0)</summary>
	public void InitUninitialized()
	{
		// Perf: when T is or contains a reference the storage is cleared so the GC never sees garbage in a reference slot;
		// otherwise only mSize is set, as the C++ constructor does. The check is a JIT time constant.
		if (RuntimeHelpers.IsReferenceOrContainsReferences<T>())
			this = default;
		else
			mSize = 0;
	}

	/// <summary>Constructor from initializer list</summary>
	public StaticArray(ReadOnlySpan<T> inList)
	{
		Assert(inList.Length <= Capacity);
		mSize = 0;
		mElements = default;
		foreach (T v in inList)
			All[(int)mSize++] = v;
	}

	/// <summary>Set length to zero (and release the elements)</summary>
	public void clear()
	{
		if (RuntimeHelpers.IsReferenceOrContainsReferences<T>())
			All.Slice(0, (int)mSize).Clear();
		mSize = 0;
	}

	/// <summary>Add element to the back of the array</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void push_back(in T inElement)
	{
		Assert(mSize < Capacity);
		// Perf: as the source's unchecked mElements[mSize++]; the span indexer's bounds check (and its throw path) is dropped, the Assert above keeps the check in assert builds
		Unsafe.Add(ref GetStorageReference(), (int)mSize++) = inElement;
	}

	/// <summary>Construct element at the back of the array: the value is constructed at the call site</summary>
	public void emplace_back(T inElement)
	{
		Assert(mSize < Capacity);
		// Perf: as the source's unchecked mElements[mSize++]; the span indexer's bounds check (and its throw path) is dropped, the Assert above keeps the check in assert builds
		Unsafe.Add(ref GetStorageReference(), (int)mSize++) = inElement;
	}

	/// <summary>Add an element at the back of the array and return it for the caller to assign every field</summary>
	[UnscopedRef]
	public ref T emplace_back_uninitialized()
	{
		// Perf: the C++ constructs the new element in place from an aggregate; here the caller assigns its fields through the
		// returned reference instead of building a temporary (zeroed by C#) and copying it in. When T holds references the slot is
		// cleared first so the GC never sees garbage.
		Assert(mSize < Capacity);
		ref T element = ref All[(int)mSize++];
		if (RuntimeHelpers.IsReferenceOrContainsReferences<T>())
			element = default!;
		return ref element;
	}

	/// <summary>Default construct an element at the back of the array</summary>
	public void emplace_back()
	{
		Assert(mSize < Capacity);
		All[(int)mSize++] = default!;
	}

	/// <summary>Remove element from the back of the array</summary>
	public void pop_back()
	{
		Assert(mSize > 0);
		// Port: the source calls the destructor, which does nothing for a trivially destructible T; the slot is only cleared when it holds references, so the GC does not see a dead one
		--mSize;
		if (RuntimeHelpers.IsReferenceOrContainsReferences<T>())
			All[(int)mSize] = default!;
	}

	/// <summary>Returns true if there are no elements in the array</summary>
	public readonly bool empty()
	{
		return mSize == 0;
	}

	/// <summary>Returns amount of elements in the array</summary>
	public readonly uint size()
	{
		return mSize;
	}

	/// <summary>Returns maximum amount of elements the array can hold</summary>
	public readonly uint capacity()
	{
		return Capacity;
	}

	/// <summary>Resize array to new length (new elements are default(T))</summary>
	public void resize(uint inNewSize)
	{
		Assert(inNewSize <= Capacity);
		Span<T> all = All;
		if (inNewSize < mSize)
		{
			// Port: the source calls the destructor of the removed elements, which does nothing for a trivially destructible T;
			// they are only cleared when they hold references, so the GC does not see dead ones
			if (RuntimeHelpers.IsReferenceOrContainsReferences<T>())
				all.Slice((int)inNewSize, (int)(mSize - inNewSize)).Clear();
		}
		else if (!sIsTriviallyConstructible)
		{
			// Port: the source default constructs the new elements. For a type with a constructor, or one that holds references, they are default(T)
			all.Slice((int)mSize, (int)(inNewSize - mSize)).Clear();
		}
#if JPH_ENABLE_ASSERTS
		else
		{
			// Port: the source leaves the new elements uninitialised (the constructor of a trivially constructible T is not called). Poison them so that a read before a write fails a test
			Span<T> added = all.Slice((int)mSize, (int)(inNewSize - mSize));
			MemoryMarshal.CreateSpan(ref Unsafe.As<T, byte>(ref MemoryMarshal.GetReference(added)), added.Length * Unsafe.SizeOf<T>()).Fill(0xcd);
		}
#endif // JPH_ENABLE_ASSERTS
		mSize = inNewSize;
	}

	/// <summary>
	/// Port: true when the source's T is trivially constructible (a primitive or a Vec3), so its resize leaves the new elements uninitialised.
	/// Any other T keeps the zeroing, as the source may construct it with a constructor that sets members.
	/// </summary>
	private static bool sIsTriviallyConstructible => typeof(T).IsPrimitive || typeof(T) == typeof(Vec3);

	public void resize(int inNewSize)
	{
		resize((uint)inNewSize);
	}

	/// <summary>The elements 0 to size(): the source's data(), begin() and end()</summary>
	[UnscopedRef]
	public readonly Span<T> AsSpan()
	{
		return All.Slice(0, (int)mSize);
	}

	/// <summary>foreach support: iterates the elements 0 to size()</summary>
	[UnscopedRef]
	public Span<T>.Enumerator GetEnumerator()
	{
		return AsSpan().GetEnumerator();
	}

	/// <summary>Access element</summary>
	// Perf: the source has a const and a non-const operator[]; C# cannot overload on that, so the one indexer has a
	// readonly getter. A non-readonly member called on an `in` parameter or readonly field makes the compiler copy the
	// whole array first (1 KB for a ContactManifold's contact points, per element read); the source's const operator[]
	// copies nothing. Writing through the reference on a value the caller passed as `in` is not done by any caller.
	public readonly ref T this[uint inIdx]
	{
		[UnscopedRef]
		get
		{
			Assert(inIdx < mSize);
			// Perf: the source's operator[] is unchecked (an assert only); no span bounds check or throw path
			return ref Unsafe.Add(ref GetStorageReference(), (int)inIdx);
		}
	}

	public readonly ref T this[int inIdx]
	{
		[UnscopedRef]
		get
		{
			Assert((uint)inIdx < mSize);
			return ref Unsafe.Add(ref GetStorageReference(), inIdx);
		}
	}

	/// <summary>Access element</summary>
	[UnscopedRef]
	public readonly ref T at(uint inIdx)
	{
		Assert(inIdx < mSize);
		return ref All[(int)inIdx];
	}

	[UnscopedRef]
	public readonly ref T at(int inIdx)
	{
		Assert((uint)inIdx < mSize);
		return ref All[inIdx];
	}

	/// <summary>First element in the array</summary>
	[UnscopedRef]
	public readonly ref T front()
	{
		Assert(mSize > 0);
		return ref All[0];
	}

	/// <summary>Last element in the array</summary>
	[UnscopedRef]
	public readonly ref T back()
	{
		Assert(mSize > 0);
		return ref All[(int)mSize - 1];
	}

	/// <summary>Remove one element from the array (the source's iterator is the element index here)</summary>
	public void erase(uint inIndex)
	{
		uint p = inIndex;
		Assert(p < mSize);
		Span<T> all = All;
		if (p + 1 < mSize)
			all.Slice((int)p + 1, (int)(mSize - p - 1)).CopyTo(all.Slice((int)p));
		all[(int)mSize - 1] = default!;
		--mSize;
	}

	public void erase(int inIndex)
	{
		erase((uint)inIndex);
	}

	/// <summary>Remove multiple elements from the array: the range inBegin (inclusive) to inEnd (exclusive) as element indices</summary>
	public void erase(uint inBegin, uint inEnd)
	{
		uint p = inBegin;
		uint n = inEnd - inBegin;
		Assert(inEnd <= mSize);
		Span<T> all = All;
		if (p + n < mSize)
			all.Slice((int)(p + n), (int)(mSize - p - n)).CopyTo(all.Slice((int)p));
		// Port: the source calls the destructor of the removed elements, which does nothing for a trivially destructible T
		if (RuntimeHelpers.IsReferenceOrContainsReferences<T>())
			all.Slice((int)(mSize - n), (int)n).Clear();
		mSize -= n;
	}

	public void erase(int inBegin, int inEnd)
	{
		erase((uint)inBegin, (uint)inEnd);
	}

	// IList<T> support. The existing ref indexers stay the public indexers; the interface indexer is explicit.
	// Generic code constrained to IList<T> and passed this struct by ref reaches the original storage.

	/// <summary>Amount of elements in the array (IList: same as size())</summary>
	public readonly int Count
	{
		get { return (int)mSize; }
	}

	/// <summary>Add element to the back of the array (IList: same as push_back)</summary>
	public void Add(T inElement)
	{
		Assert(mSize < Capacity);
		// Perf: as the source's unchecked mElements[mSize++]; the span indexer's bounds check (and its throw path) is dropped, the Assert above keeps the check in assert builds
		Unsafe.Add(ref GetStorageReference(), (int)mSize++) = inElement;
	}

	/// <summary>Set length to zero (IList: same as clear())</summary>
	public void Clear()
	{
		clear();
	}

	readonly bool ICollection<T>.IsReadOnly
	{
		get { return false; }
	}

	readonly T IList<T>.this[int index]
	{
		get
		{
			Assert((uint)index < mSize);
			return All[index];
		}
		set
		{
			Assert((uint)index < mSize);
			All[index] = value;
		}
	}

	readonly bool ICollection<T>.Contains(T item)
	{
		return ((IList<T>)this).IndexOf(item) >= 0;
	}

	readonly int IList<T>.IndexOf(T item)
	{
		EqualityComparer<T> comparer = EqualityComparer<T>.Default;
		for (int i = 0; i < (int)mSize; ++i)
			if (comparer.Equals(All[i], item))
				return i;
		return -1;
	}

	void IList<T>.Insert(int index, T item)
	{
		Assert((uint)index <= mSize);
		Assert(mSize < Capacity);
		Span<T> all = All;
		if (index < (int)mSize)
			all.Slice(index, (int)mSize - index).CopyTo(all.Slice(index + 1));
		all[index] = item;
		++mSize;
	}

	bool ICollection<T>.Remove(T item)
	{
		int index = ((IList<T>)this).IndexOf(item);
		if (index < 0)
			return false;
		erase(index);
		return true;
	}

	void IList<T>.RemoveAt(int index)
	{
		erase(index);
	}

	readonly void ICollection<T>.CopyTo(T[] array, int arrayIndex)
	{
		ArgumentNullException.ThrowIfNull(array);
		ArgumentOutOfRangeException.ThrowIfNegative(arrayIndex);
		if (array.Length - arrayIndex < (int)mSize)
			throw new ArgumentException("Destination array is too small");
		for (int i = 0; i < (int)mSize; ++i)
			array[arrayIndex + i] = All[i];
	}

	// The enumerators iterate a snapshot copy of the elements 0 to size(): an iterator cannot hold a ref or Span
	// into this struct's inline storage, and the struct itself may be a temporary. Use foreach on the concrete type
	// (pattern-based GetEnumerator above) to iterate in place without allocating.
	readonly IEnumerator<T> IEnumerable<T>.GetEnumerator()
	{
		T[] snapshot = new T[(int)mSize];
		for (int i = 0; i < snapshot.Length; ++i)
			snapshot[i] = All[i];
		return EnumerateSnapshot(snapshot);
	}

	readonly IEnumerator IEnumerable.GetEnumerator()
	{
		return ((IEnumerable<T>)this).GetEnumerator();
	}

	private static IEnumerator<T> EnumerateSnapshot(T[] inSnapshot)
	{
		foreach (T v in inSnapshot)
			yield return v;
	}

	/// <summary>The source's copy constructor StaticArray(const StaticArray &inRHS), into storage that is uninitialised or holds another array</summary>
	// Perf: the source copies only the elements below size(); a C# struct assignment copies the whole capacity. For
	// unmanaged T only the used elements are copied (the rest stay unspecified, never read); a reference holding T is
	// assigned whole so no slot holds garbage.
	public void InitCopy(in StaticArray<T, TStorage> inRHS)
	{
		if (RuntimeHelpers.IsReferenceOrContainsReferences<T>())
			this = inRHS;
		else
		{
			mSize = inRHS.mSize;
			inRHS.All.Slice(0, (int)inRHS.mSize).CopyTo(All);
		}
	}

	/// <summary>Assignment from a static array of different max length: array_a.Assign(array_b.AsSpan())</summary>
	public void Assign(ReadOnlySpan<T> inRHS)
	{
		Assert(inRHS.Length <= Capacity);
		clear();
		inRHS.CopyTo(All);
		mSize = (uint)inRHS.Length;
	}

	/// <summary>Comparing arrays</summary>
	public static bool operator ==(in StaticArray<T, TStorage> inLHS, in StaticArray<T, TStorage> inRHS)
	{
		if (inLHS.mSize != inRHS.mSize)
			return false;
		for (int i = 0; i < (int)inLHS.mSize; ++i)
			if (!System.Collections.Generic.EqualityComparer<T>.Default.Equals(inLHS.All[i], inRHS.All[i]))
				return false;
		return true;
	}

	public static bool operator !=(in StaticArray<T, TStorage> inLHS, in StaticArray<T, TStorage> inRHS)
	{
		if (inLHS.mSize != inRHS.mSize)
			return true;
		for (int i = 0; i < (int)inLHS.mSize; ++i)
			if (System.Collections.Generic.EqualityComparer<T>.Default.Equals(inLHS.All[i], inRHS.All[i]) == false)
				return true;
		return false;
	}

	public readonly bool Equals(StaticArray<T, TStorage> inRHS)
	{
		return this == inRHS;
	}

	public override readonly bool Equals([NotNullWhen(true)] object? inRHS)
	{
		return inRHS is StaticArray<T, TStorage> rhs && this == rhs;
	}

	public override readonly int GetHashCode()
	{
		return (int)GetHash();
	}

	/// <summary>Get hash for this array</summary>
	public readonly uint64 GetHash()
	{
		// Hash length first
		uint64 ret = Hash<uint32>((uint32)size());

		// Then hash elements
		for (int i = 0; i < (int)mSize; ++i)
			HashCombine(ref ret, All[i]);

		return ret;
	}

	// IStaticArray support: an element as an object, for code that does not know T
	readonly object? IStaticArray.GetElement(int inIndex)
	{
		Assert((uint)inIndex < mSize);
		return All[inIndex];
	}

	readonly void IStaticArray.SetElement(int inIndex, object? inValue)
	{
		Assert((uint)inIndex < mSize);
		All[inIndex] = (T)inValue!;
	}

	/// <summary>Port: reference to element 0 of the inline storage, for a caller that fills several elements and then writes mSize once (the source's pointer into the buffer); unchecked</summary>
	[UnscopedRef]
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	internal readonly ref T GetStorageReference()
	{
		return ref Unsafe.As<TStorage, T>(ref Unsafe.AsRef(in mElements));
	}

	// Perf: the elements are the first bytes of the storage, whose size is the capacity: no copy, no virtual call, TStorage.Capacity is a JIT time constant.
	// Native AOT does not inline this getter on its own (the JIT does), which left a call per element access in hot loops.
	private readonly Span<T> All
	{
		[UnscopedRef]
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		get
		{
			return MemoryMarshal.CreateSpan(ref Unsafe.As<TStorage, T>(ref Unsafe.AsRef(in mElements)), (int)TStorage.Capacity);
		}
	}
}
