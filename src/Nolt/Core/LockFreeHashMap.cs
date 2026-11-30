// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

// Hand-written port of Jolt/Core/LockFreeHashMap.h and .inl.
//
// Design: a pointer translation. The object store and the buckets are native memory (64-byte aligned), keys and
// values are unmanaged structs, entries are linked by uint32 byte offsets into the object store and accessed
// through KeyValue pointers exactly as in the source. Callers need an unsafe context.
//
// Differences a caller sees:
// - Create takes the context by value (it is a class), Create(ioContext, inKey, inKeyHash, inExtraBytes) default
//   constructs the value (new Value(), which runs an explicit parameterless constructor), and the overload with a
//   trailing `in Value inValue` stores an already constructed value.
// - const and non-const overloads (Find, FromHandle, GetValue) are merged into one returning the mutable form.
// - C# has no pointer type arguments, so Array<const KeyValue *> is List<KeyValuePtr>. KeyValuePtr converts
//   implicitly to and from KeyValue *, and forwards GetKey and GetValue, so `all[i]->GetKey()` is
//   `all[i].GetKey()` and `foreach (KeyValue *kv in all)` works unchanged.
// - Keys are compared with EqualityComparer<Key>.Default, which calls IEquatable<Key> when the key implements it
//   and Equals(object) otherwise; the source compares with operator ==.
// - Range-for over the map is foreach (ref KeyValue kv in map) through GetEnumerator. Iterator keeps the
//   source's begin/end/==/++ shape; operator * is Dereference().

using System;
using System.Collections.Generic;
using System.Diagnostics.CodeAnalysis;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Threading;

namespace Nolt;

/// <summary>
/// Allocator for a lock free hash map
/// </summary>
public unsafe class LFHMAllocator : IDisposable
{
	/// <summary>
	/// Destructor
	/// </summary>
	~LFHMAllocator()
	{
		FreeObjectStore();
	}

	/// <summary>
	/// Port: releases the object store now instead of when the allocator is collected
	/// </summary>
	public void Dispose()
	{
		FreeObjectStore();
		GC.SuppressFinalize(this);
	}

	private void FreeObjectStore()
	{
		if (mObjectStore != null)
		{
			NativeMemory.AlignedFree(mObjectStore);
			GC.RemoveMemoryPressure(mObjectStoreSizeBytes);
			mObjectStore = null;
		}
	}

	/// <summary>
	/// Initialize the allocator
	/// @param inObjectStoreSizeBytes Number of bytes to reserve for all key value pairs
	/// </summary>
	public void Init(uint inObjectStoreSizeBytes)
	{
		Assert(mObjectStore == null);

		mObjectStoreSizeBytes = inObjectStoreSizeBytes;
		mObjectStore = (uint8 *)NativeMemory.AlignedAlloc(inObjectStoreSizeBytes, JPH_CACHE_LINE_SIZE);
		GC.AddMemoryPressure(inObjectStoreSizeBytes);
	}

	/// <summary>
	/// Clear all allocations
	/// </summary>
	public void Clear()
	{
		Volatile.Write(ref mWriteOffset, 0);
	}

	/// <summary>
	/// Allocate a new block of data
	/// @param inBlockSize Size of block to allocate (will potentially return a smaller block if memory is full).
	/// @param ioBegin Should be the start of the first free byte in current memory block on input, will contain the start of the first free byte in allocated block on return.
	/// @param ioEnd Should be the byte beyond the current memory block on input, will contain the byte beyond the allocated block on return.
	/// </summary>
	public void Allocate(uint32 inBlockSize, ref uint32 ioBegin, ref uint32 ioEnd)
	{
		// If we're already beyond the end of our buffer then don't do an atomic add.
		// It's possible that many keys are inserted after the allocator is full, making it possible
		// for mWriteOffset (uint32) to wrap around to zero. When this happens, there will be a memory corruption.
		// This way, we will be able to progress the write offset beyond the size of the buffer
		// worst case by max <CPU count> * inBlockSize.
		if (Volatile.Read(ref mWriteOffset) >= mObjectStoreSizeBytes)
			return;

		// Atomically fetch a block from the pool
		uint32 begin = Interlocked.Add(ref mWriteOffset, inBlockSize) - inBlockSize;
		uint32 end = Math.Min(begin + inBlockSize, mObjectStoreSizeBytes);

		if (ioEnd == begin)
		{
			// Block is allocated straight after our previous block
			begin = ioBegin;
		}
		else
		{
			// Block is a new block
			begin = Math.Min(begin, mObjectStoreSizeBytes);
		}

		// Store the begin and end of the resulting block
		ioBegin = begin;
		ioEnd = end;
	}

	/// <summary>
	/// Convert a pointer to an offset
	/// </summary>
	public uint32 ToOffset<T>(T *inData) where T : unmanaged
	{
		uint8 *data = (uint8 *)inData;
		Assert(data >= mObjectStore && data < mObjectStore + mObjectStoreSizeBytes);
		return (uint32)(data - mObjectStore);
	}

	/// <summary>
	/// Convert an offset to a pointer
	/// </summary>
	public T *FromOffset<T>(uint32 inOffset) where T : unmanaged
	{
		Assert(inOffset < mObjectStoreSizeBytes);
		return (T *)(mObjectStore + inOffset);
	}

	private uint8 *mObjectStore = null;			///< This contains a contiguous list of objects (possibly of varying size)
	private uint32 mObjectStoreSizeBytes = 0;	///< The size of mObjectStore in bytes
	private uint32 mWriteOffset = 0;			///< Next offset to write to in mObjectStore
}

/// <summary>
/// Allocator context object for a lock free hash map that allocates a larger memory block at once and hands it out in smaller portions.
/// This avoids contention on the atomic LFHMAllocator::mWriteOffset.
/// </summary>
public class LFHMAllocatorContext
{
	/// <summary>
	/// Construct a new allocator context
	/// </summary>
	public LFHMAllocatorContext(LFHMAllocator inAllocator, uint32 inBlockSize)
	{
		mAllocator = inAllocator;
		mBlockSize = inBlockSize;
	}

	/// <summary>
	/// Port: memberwise copy, for a derived context that the source returns by value
	/// </summary>
	public LFHMAllocatorContext(LFHMAllocatorContext inRHS)
	{
		mAllocator = inRHS.mAllocator;
		mBlockSize = inRHS.mBlockSize;
		mBegin = inRHS.mBegin;
		mEnd = inRHS.mEnd;
	}

	/// <summary>
	/// @brief Allocate data block
	/// @param inSize Size of block to allocate.
	/// @param inAlignment Alignment of block to allocate.
	/// @param outWriteOffset Offset in buffer where block is located
	/// @return True if allocation succeeded
	/// </summary>
	// Port: the common case (the current block has room) is inline as in the source, taking a new block is a separate method
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public bool Allocate(uint32 inSize, uint32 inAlignment, out uint32 outWriteOffset)
	{
		// Calculate needed bytes for alignment
		Assert(IsPowerOf2(inAlignment));
		uint32 alignment_mask = inAlignment - 1;
		uint32 alignment = (inAlignment - (mBegin & alignment_mask)) & alignment_mask;

		// Check if we have space
		if (mEnd - mBegin < inSize + alignment)
		{
			if (!AllocateNewBlock(inSize, alignment_mask, ref alignment))
			{
				outWriteOffset = default;
				return false;
			}
		}

		// Make the allocation
		mBegin += alignment;
		outWriteOffset = mBegin;
		mBegin += inSize;
		return true;
	}

	/// <summary>Port: the block fetch of Allocate; returns false if there is no space after it</summary>
	[MethodImpl(MethodImplOptions.NoInlining)]
	private bool AllocateNewBlock(uint32 inSize, uint32 inAlignmentMask, ref uint32 ioAlignment)
	{
		// Allocate a new block
		mAllocator.Allocate(mBlockSize, ref mBegin, ref mEnd);

		// Update alignment
		ioAlignment = ((inAlignmentMask + 1) - (mBegin & inAlignmentMask)) & inAlignmentMask;

		// Check if we have space again
		return mEnd - mBegin >= inSize + ioAlignment;
	}

	private readonly LFHMAllocator mAllocator;
	private readonly uint32 mBlockSize;
	private uint32 mBegin = 0;
	private uint32 mEnd = 0;
}

/// <summary>
/// Very simple lock free hash map that only allows insertion, retrieval and provides a fixed amount of buckets and fixed storage.
/// Note: This class currently assumes key and value are simple types that need no calls to the destructor.
/// </summary>
public unsafe class LockFreeHashMap<Key, Value> : IDisposable
	where Key : unmanaged
	where Value : unmanaged
{
	// using MapType = LockFreeHashMap<Key, Value>;

	/// <summary>
	/// Destructor
	/// </summary>
	public LockFreeHashMap(LFHMAllocator inAllocator)
	{
		mAllocator = inAllocator;
	}

	~LockFreeHashMap()
	{
		FreeBuckets();
	}

	/// <summary>
	/// Port: releases the buckets now instead of when the map is collected
	/// </summary>
	public void Dispose()
	{
		FreeBuckets();
		GC.SuppressFinalize(this);
	}

	private void FreeBuckets()
	{
		if (mBuckets != null)
		{
			NativeMemory.AlignedFree(mBuckets);
			mBuckets = null;
		}
	}

	/// <summary>
	/// Initialization
	/// @param inMaxBuckets Max amount of buckets to use in the hashmap. Must be power of 2.
	/// </summary>
	public void Init(uint32 inMaxBuckets)
	{
		Assert(inMaxBuckets >= 4 && IsPowerOf2(inMaxBuckets));
		Assert(mBuckets == null);

		mNumBuckets = inMaxBuckets;
		mMaxBuckets = inMaxBuckets;

		mBuckets = (uint32 *)NativeMemory.AlignedAlloc(inMaxBuckets * sizeof(uint32), JPH_CACHE_LINE_SIZE);

		Clear();
	}

	/// <summary>
	/// Remove all elements.
	/// Note that this cannot happen simultaneously with adding new elements.
	/// </summary>
	public void Clear()
	{
#if JPH_ENABLE_ASSERTS
		// Reset number of key value pairs
		Volatile.Write(ref mNumKeyValues, 0);
#endif // JPH_ENABLE_ASSERTS

		// Reset buckets 4 at a time
		// static_assert(sizeof(atomic<uint32>) == sizeof(uint32));
		// Port: the source stores UVec4::sReplicate(cInvalidHandle) 4 buckets at a time; a span fill writes the same values
		new Span<uint32>(mBuckets, (int)mNumBuckets).Fill(cInvalidHandle);
	}

	/// <summary>
	/// Get the current amount of buckets that the map is using
	/// </summary>
	public uint32 GetNumBuckets()								{ return mNumBuckets; }

	/// <summary>
	/// Get the maximum amount of buckets that this map supports
	/// </summary>
	public uint32 GetMaxBuckets()								{ return mMaxBuckets; }

	/// <summary>
	/// Update the number of buckets. This must be done after clearing the map and cannot be done concurrently with any other operations on the map.
	/// Note that the number of buckets can never become bigger than the specified max buckets during initialization and that it must be a power of 2.
	/// </summary>
	public void SetNumBuckets(uint32 inNumBuckets)
	{
#if JPH_ENABLE_ASSERTS
		Assert(mNumKeyValues == 0);
#endif
		Assert(inNumBuckets <= mMaxBuckets);
		Assert(inNumBuckets >= 4 && IsPowerOf2(inNumBuckets));

		mNumBuckets = inNumBuckets;
	}

	/// <summary>
	/// A key / value pair that is inserted in the map
	/// </summary>
	[StructLayout(LayoutKind.Sequential)]
	public struct KeyValue
	{
		public readonly Key GetKey()							{ return mKey; }
		[UnscopedRef] public ref Value GetValue()				{ return ref mValue; }

		internal Key mKey;										///< Key for this entry
		internal uint32 mNextOffset;							///< Offset in mObjectStore of next KeyValue entry with same hash
		internal Value mValue;									///< Value for this entry + optionally extra bytes
	}

	/// <summary>
	/// Port: an element of Array&lt;const KeyValue *&gt;. C# does not allow pointer type arguments, so lists of entries hold this.
	/// </summary>
	public readonly struct KeyValuePtr
	{
		public KeyValuePtr(KeyValue *inPtr)						{ mPtr = inPtr; }

		public static implicit operator KeyValue *(KeyValuePtr inPtr)	{ return inPtr.mPtr; }
		public static implicit operator KeyValuePtr(KeyValue *inPtr)	{ return new KeyValuePtr(inPtr); }

		/// <summary>
		/// Forward to the entry, so that `p->GetKey()` on an element is `p.GetKey()`
		/// </summary>
		public Key GetKey()										{ return mPtr->GetKey(); }
		public ref Value GetValue()								{ return ref mPtr->GetValue(); }

		public readonly KeyValue *mPtr;
	}

	/// <summary>
	/// Port: alignof(KeyValue)
	/// </summary>
	private struct AlignOfKeyValue
	{
#pragma warning disable CS0169, CS0649
		private readonly byte mPad;
		private KeyValue mKeyValue;
#pragma warning restore CS0169, CS0649
	}

	// Port: a constant expression instead of a static readonly, so that it needs no static base and folds into the callers
	private static uint32 sAlignOfKeyValue
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		get { return (uint32)(sizeof(AlignOfKeyValue) - sizeof(KeyValue)); }
	}

	/// <summary>
	/// Insert a new element, returns null if map full.
	/// Multiple threads can be inserting in the map at the same time.
	/// </summary>
	/// <remarks>Port: the value is default constructed (new Value()), as the source's call sites do</remarks>
	public KeyValue *Create(LFHMAllocatorContext ioContext, in Key inKey, uint64 inKeyHash, int inExtraBytes)
	{
		return Create(ioContext, inKey, inKeyHash, inExtraBytes, new Value());
	}

	/// <summary>
	/// Insert a new element, returns null if map full.
	/// Multiple threads can be inserting in the map at the same time.
	/// </summary>
	/// <remarks>Port: inConstructorParams become an already constructed value, `Create(c, k, h, n, args...)` is `Create(c, k, h, n, new Value(args...))`</remarks>
	public KeyValue *Create(LFHMAllocatorContext ioContext, in Key inKey, uint64 inKeyHash, int inExtraBytes, in Value inValue)
	{
		// This is not a multi map, test the key hasn't been inserted yet
		Assert(Find(inKey, inKeyHash) == null);

		// Calculate total size
		uint size = (uint)(sizeof(KeyValue) + inExtraBytes);

		// Get the write offset for this key value pair
		uint32 write_offset;
		if (!ioContext.Allocate(size, sAlignOfKeyValue, out write_offset))
			return null;

#if JPH_ENABLE_ASSERTS
		// Increment amount of entries in map
		Interlocked.Increment(ref mNumKeyValues);
#endif // JPH_ENABLE_ASSERTS

		// Construct the key/value pair
		KeyValue *kv = mAllocator.FromOffset<KeyValue>(write_offset);
		Assert((nint)kv % sAlignOfKeyValue == 0);
#if DEBUG
		NativeMemory.Fill(kv, size, 0xcd);
#endif
		kv->mKey = inKey;
		kv->mValue = inValue;

		// Get the offset to the first object from the bucket with corresponding hash
		ref uint32 offset = ref mBuckets[inKeyHash & (mNumBuckets - 1)];

		// Add this entry as the first element in the linked list
		uint32 old_offset = Volatile.Read(ref offset);
		for (;;)
		{
			kv->mNextOffset = old_offset;
			if (PortAtomic.CompareExchange(ref offset, ref old_offset, write_offset))
				break;
		}

		return kv;
	}

	/// <summary>
	/// Find an element, returns null if not found
	/// </summary>
	// Port: the source inlines this into its callers (a template defined in the header)
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public KeyValue *Find(in Key inKey, uint64 inKeyHash)
	{
		// Get the offset to the keyvalue object from the bucket with corresponding hash
		uint32 offset = Volatile.Read(ref mBuckets[inKeyHash & (mNumBuckets - 1)]);
		while (offset != cInvalidHandle)
		{
			// Loop through linked list of values until the right one is found
			KeyValue *kv = mAllocator.FromOffset<KeyValue>(offset);
			if (EqualityComparer<Key>.Default.Equals(kv->mKey, inKey))
				return kv;
			offset = kv->mNextOffset;
		}

		// Not found
		return null;
	}

	/// <summary>
	/// Value of an invalid handle
	/// </summary>
	public const uint32 cInvalidHandle = unchecked((uint32)(-1));

	/// <summary>
	/// Get convert key value pair to uint32 handle
	/// </summary>
	public uint32 ToHandle(KeyValue *inKeyValue)
	{
		return mAllocator.ToOffset(inKeyValue);
	}

	/// <summary>
	/// Convert uint32 handle back to key and value (note that it is illegal to change the key this way)
	/// </summary>
	public KeyValue *FromHandle(uint32 inHandle)
	{
		return mAllocator.FromOffset<KeyValue>(inHandle);
	}

#if JPH_ENABLE_ASSERTS
	/// <summary>
	/// Get the number of key value pairs that this map currently contains.
	/// Available only when asserts are enabled because adding elements creates contention on this atomic and negatively affects performance.
	/// </summary>
	public uint32 GetNumKeyValues()								{ return Volatile.Read(ref mNumKeyValues); }
#endif // JPH_ENABLE_ASSERTS

	/// <summary>
	/// Get all key/value pairs
	/// </summary>
	public void GetAllKeyValues(List<KeyValuePtr> outAll)
	{
		for (uint32 *bucket = mBuckets; bucket < mBuckets + mNumBuckets; ++bucket)
		{
			uint32 offset = Volatile.Read(ref *bucket);
			while (offset != cInvalidHandle)
			{
				KeyValue *kv = mAllocator.FromOffset<KeyValue>(offset);
				outAll.Add(kv);
				offset = kv->mNextOffset;
			}
		}
	}

	/// <summary>
	/// Non-const iterator
	/// </summary>
	public struct Iterator
	{
		/// <summary>
		/// Comparison
		/// </summary>
		public static bool operator ==(in Iterator inLHS, in Iterator inRHS)	{ return inLHS.mMap == inRHS.mMap && inLHS.mBucket == inRHS.mBucket && inLHS.mOffset == inRHS.mOffset; }
		public static bool operator !=(in Iterator inLHS, in Iterator inRHS)	{ return !(inLHS == inRHS); }

		public override readonly bool Equals(object obj)					{ return obj is Iterator other && this == other; }
		public override int GetHashCode()						{ throw new NotSupportedException(); }

		/// <summary>
		/// Convert to key value pair
		/// </summary>
		/// <remarks>Port: operator *</remarks>
		public readonly ref KeyValue Dereference()
		{
			Assert(mOffset != cInvalidHandle);

			return ref *mMap.mAllocator.FromOffset<KeyValue>(mOffset);
		}

		/// <summary>
		/// Next item
		/// </summary>
		public static Iterator operator ++(Iterator inLHS)
		{
			Assert(inLHS.mBucket < inLHS.mMap.mNumBuckets);

			// Find the next key value in this bucket
			if (inLHS.mOffset != cInvalidHandle)
			{
				KeyValue *kv = inLHS.mMap.mAllocator.FromOffset<KeyValue>(inLHS.mOffset);
				inLHS.mOffset = kv->mNextOffset;
				if (inLHS.mOffset != cInvalidHandle)
					return inLHS;
			}

			// Loop over next buckets
			for (;;)
			{
				// Next bucket
				++inLHS.mBucket;
				if (inLHS.mBucket >= inLHS.mMap.mNumBuckets)
					return inLHS;

				// Fetch the first entry in the bucket
				inLHS.mOffset = Volatile.Read(ref inLHS.mMap.mBuckets[inLHS.mBucket]);
				if (inLHS.mOffset != cInvalidHandle)
					return inLHS;
			}
		}

		public LockFreeHashMap<Key, Value> mMap;
		public uint32 mBucket;
		public uint32 mOffset;
	}

	/// <summary>
	/// Iterate over the map, note that it is not safe to do this in parallel to Clear().
	/// It is safe to do this while adding elements to the map, but newly added elements may or may not be returned by the iterator.
	/// </summary>
	public Iterator begin()
	{
		// Start with the first bucket
		Iterator it = new() { mMap = this, mBucket = 0, mOffset = Volatile.Read(ref mBuckets[0]) };

		// If it doesn't contain a valid entry, use the ++ operator to find the first valid entry
		if (it.mOffset == cInvalidHandle)
			++it;

		return it;
	}

	public Iterator end()
	{
		return new Iterator { mMap = this, mBucket = mNumBuckets, mOffset = cInvalidHandle };
	}

	/// <summary>
	/// Port: range-for support, foreach (ref KeyValue kv in map) walks begin() to end()
	/// </summary>
	public Enumerator GetEnumerator()							{ return new Enumerator(this); }

	public struct Enumerator
	{
		internal Enumerator(LockFreeHashMap<Key, Value> inMap)
		{
			mCurrent = inMap.begin();
			mEnd = inMap.end();
			mStarted = false;
		}

		public ref KeyValue Current								{ get { return ref mCurrent.Dereference(); } }

		public bool MoveNext()
		{
			if (mStarted)
				++mCurrent;
			else
				mStarted = true;
			return mCurrent != mEnd;
		}

		private Iterator mCurrent;
		private Iterator mEnd;
		private bool mStarted;
	}

#if DEBUG
	/// <summary>
	/// Output stats about this map to the log
	/// </summary>
	public void TraceStats()
	{
		const int cMaxPerBucket = 256;

		int max_objects_per_bucket = 0;
		int num_objects = 0;
		Span<int> histogram = stackalloc int[cMaxPerBucket];
		for (int i = 0; i < cMaxPerBucket; ++i)
			histogram[i] = 0;

		for (uint32 *bucket = mBuckets, bucket_end = mBuckets + mNumBuckets; bucket < bucket_end; ++bucket)
		{
			int objects_in_bucket = 0;
			uint32 offset = Volatile.Read(ref *bucket);
			while (offset != cInvalidHandle)
			{
				KeyValue *kv = mAllocator.FromOffset<KeyValue>(offset);
				offset = kv->mNextOffset;
				++objects_in_bucket;
				++num_objects;
			}
			max_objects_per_bucket = Math.Max(objects_in_bucket, max_objects_per_bucket);
			histogram[Math.Min(objects_in_bucket, cMaxPerBucket - 1)]++;
		}

		Trace($"max_objects_per_bucket = {max_objects_per_bucket}, num_buckets = {mNumBuckets}, num_objects = {num_objects}");

		for (int i = 0; i < cMaxPerBucket; ++i)
			if (histogram[i] != 0)
				Trace($"{i}: {histogram[i]}");
	}
#endif

	private readonly LFHMAllocator mAllocator;							///< Allocator used to allocate key value pairs

#if JPH_ENABLE_ASSERTS
	private uint32 mNumKeyValues = 0;							///< Number of key value pairs in the store
#endif // JPH_ENABLE_ASSERTS

	private uint32 *mBuckets = null;							///< This contains the offset in mObjectStore of the first object with a particular hash
	private uint32 mNumBuckets = 0;								///< Current number of buckets
	private uint32 mMaxBuckets = 0;								///< Maximum number of buckets
}
