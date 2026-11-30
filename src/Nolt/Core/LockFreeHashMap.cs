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
// - Create takes the context by value (it is a class), Create(context, key, keyHash, extraBytes) default
//   constructs the value (new Value(), which runs an explicit parameterless constructor), and the overload with a
//   trailing `in Value value` stores an already constructed value.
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
		if (_objectStore != null)
		{
			NativeMemory.AlignedFree(_objectStore);
			GC.RemoveMemoryPressure(_objectStoreSizeBytes);
			_objectStore = null;
		}
	}

	/// <summary>
	/// Initialize the allocator
	/// </summary>
	/// <param name="objectStoreSizeBytes">Number of bytes to reserve for all key value pairs</param>
	public void Init(uint objectStoreSizeBytes)
	{
		Assert(_objectStore == null);

		_objectStoreSizeBytes = objectStoreSizeBytes;
		_objectStore = (byte *)NativeMemory.AlignedAlloc(objectStoreSizeBytes, JPH_CACHE_LINE_SIZE);
		GC.AddMemoryPressure(objectStoreSizeBytes);
	}

	/// <summary>
	/// Clear all allocations
	/// </summary>
	public void Clear() => Volatile.Write(ref _writeOffset, 0);

	/// <summary>
	/// Allocate a new block of data
	/// </summary>
	/// <param name="blockSize">Size of block to allocate (will potentially return a smaller block if memory is full).</param>
	/// <param name="ioBegin">Should be the start of the first free byte in current memory block on input, will contain the start of the first free byte in allocated block on return.</param>
	/// <param name="ioEnd">Should be the byte beyond the current memory block on input, will contain the byte beyond the allocated block on return.</param>
	public void Allocate(uint blockSize, ref uint ioBegin, ref uint ioEnd)
	{
		// If we're already beyond the end of our buffer then don't do an atomic add.
		// It's possible that many keys are inserted after the allocator is full, making it possible
		// for _writeOffset (uint32) to wrap around to zero. When this happens, there will be a memory corruption.
		// This way, we will be able to progress the write offset beyond the size of the buffer
		// worst case by max <CPU count> * blockSize.
		if (Volatile.Read(ref _writeOffset) >= _objectStoreSizeBytes)
			return;

		// Atomically fetch a block from the pool
		uint begin = Interlocked.Add(ref _writeOffset, blockSize) - blockSize;
		uint end = Math.Min(begin + blockSize, _objectStoreSizeBytes);

		if (ioEnd == begin)
		{
			// Block is allocated straight after our previous block
			begin = ioBegin;
		}
		else
		{
			// Block is a new block
			begin = Math.Min(begin, _objectStoreSizeBytes);
		}

		// Store the begin and end of the resulting block
		ioBegin = begin;
		ioEnd = end;
	}

	/// <summary>
	/// Convert a pointer to an offset
	/// </summary>
	public uint ToOffset<T>(T *inData) where T : unmanaged
	{
		byte *data = (byte *)inData;
		Assert(data >= _objectStore && data < _objectStore + _objectStoreSizeBytes);
		return (uint)(data - _objectStore);
	}

	/// <summary>
	/// Convert an offset to a pointer
	/// </summary>
	public T *FromOffset<T>(uint offset) where T : unmanaged
	{
		Assert(offset < _objectStoreSizeBytes);
		return (T *)(_objectStore + offset);
	}

	/// <summary>This contains a contiguous list of objects (possibly of varying size)</summary>
	private byte *_objectStore = null;
	/// <summary>The size of _objectStore in bytes</summary>
	private uint _objectStoreSizeBytes = 0;
	/// <summary>Next offset to write to in _objectStore</summary>
	private uint _writeOffset = 0;
}

/// <summary>
/// Allocator context object for a lock free hash map that allocates a larger memory block at once and hands it out in smaller portions.
/// This avoids contention on the atomic LFHMAllocator._writeOffset.
/// </summary>
public class LFHMAllocatorContext
{
	/// <summary>
	/// Construct a new allocator context
	/// </summary>
	public LFHMAllocatorContext(LFHMAllocator allocator, uint blockSize)
	{
		_allocator = allocator;
		_blockSize = blockSize;
	}

	/// <summary>
	/// Port: memberwise copy, for a derived context that the source returns by value
	/// </summary>
	public LFHMAllocatorContext(LFHMAllocatorContext rhs)
	{
		_allocator = rhs._allocator;
		_blockSize = rhs._blockSize;
		_begin = rhs._begin;
		_end = rhs._end;
	}

	/// <summary>
	/// @brief Allocate data block
	/// </summary>
	/// <param name="size">Size of block to allocate.</param>
	/// <param name="inAlignment">Alignment of block to allocate.</param>
	/// <param name="writeOffset">Offset in buffer where block is located</param>
	/// <returns>True if allocation succeeded</returns>
	// Port: the common case (the current block has room) is inline as in the source, taking a new block is a separate method
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public bool Allocate(uint size, uint inAlignment, out uint writeOffset)
	{
		// Calculate needed bytes for alignment
		Assert(IsPowerOf2(inAlignment));
		uint alignmentMask = inAlignment - 1;
		uint alignment = (inAlignment - (_begin & alignmentMask)) & alignmentMask;

		// Check if we have space
		if (_end - _begin < size + alignment)
		{
			if (!AllocateNewBlock(size, alignmentMask, ref alignment))
			{
				writeOffset = default;
				return false;
			}
		}

		// Make the allocation
		_begin += alignment;
		writeOffset = _begin;
		_begin += size;
		return true;
	}

	/// <summary>Port: the block fetch of Allocate; returns false if there is no space after it</summary>
	[MethodImpl(MethodImplOptions.NoInlining)]
	private bool AllocateNewBlock(uint size, uint alignmentMask, ref uint alignment)
	{
		// Allocate a new block
		_allocator.Allocate(_blockSize, ref _begin, ref _end);

		// Update alignment
		alignment = ((alignmentMask + 1) - (_begin & alignmentMask)) & alignmentMask;

		// Check if we have space again
		return _end - _begin >= size + alignment;
	}

	private readonly LFHMAllocator _allocator;
	private readonly uint _blockSize;
	private uint _begin = 0;
	private uint _end = 0;
}

/// <summary>
/// Very simple lock free hash map that only allows insertion, retrieval and provides a fixed amount of buckets and fixed storage.
/// Note: This class currently assumes key and value are simple types that need no calls to the destructor.
/// </summary>
public unsafe class LockFreeHashMap<Key, Value> : IDisposable
	where Key : unmanaged
	where Value : unmanaged
{
	/// <summary>
	/// Destructor
	/// </summary>
	public LockFreeHashMap(LFHMAllocator allocator)
	{
		_allocator = allocator;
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
		if (_buckets != null)
		{
			NativeMemory.AlignedFree(_buckets);
			_buckets = null;
		}
	}

	/// <summary>
	/// Initialization
	/// </summary>
	/// <param name="maxBuckets">Max amount of buckets to use in the hashmap. Must be power of 2.</param>
	public void Init(uint maxBuckets)
	{
		Assert(maxBuckets >= 4 && IsPowerOf2(maxBuckets));
		Assert(_buckets == null);

		_numBuckets = maxBuckets;
		_maxBuckets = maxBuckets;

		_buckets = (uint *)NativeMemory.AlignedAlloc(maxBuckets * sizeof(uint), JPH_CACHE_LINE_SIZE);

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
		Volatile.Write(ref _numKeyValues, 0);
#endif // JPH_ENABLE_ASSERTS

		// Reset buckets 4 at a time
		// static_assert(sizeof(atomic<uint32>) == sizeof(uint32));
		// Port: the source stores UVec4::sReplicate(InvalidHandle) 4 buckets at a time; a span fill writes the same values
		new Span<uint>(_buckets, (int)_numBuckets).Fill(InvalidHandle);
	}

	/// <summary>
	/// Get the current amount of buckets that the map is using
	/// </summary>
	public uint NumBuckets => _numBuckets;

	/// <summary>
	/// Get the maximum amount of buckets that this map supports
	/// </summary>
	public uint MaxBuckets => _maxBuckets;

	/// <summary>
	/// Update the number of buckets. This must be done after clearing the map and cannot be done concurrently with any other operations on the map.
	/// Note that the number of buckets can never become bigger than the specified max buckets during initialization and that it must be a power of 2.
	/// </summary>
	public void SetNumBuckets(uint numBuckets)
	{
#if JPH_ENABLE_ASSERTS
		Assert(_numKeyValues == 0);
#endif
		Assert(numBuckets <= _maxBuckets);
		Assert(numBuckets >= 4 && IsPowerOf2(numBuckets));

		_numBuckets = numBuckets;
	}

	/// <summary>
	/// A key / value pair that is inserted in the map
	/// </summary>
	[StructLayout(LayoutKind.Sequential)]
	public struct KeyValue
	{
		public readonly Key GetKey() => _key;
		[UnscopedRef] public ref Value GetValue() => ref _value;

		/// <summary>Key for this entry</summary>
		internal Key _key;
		/// <summary>Offset in _objectStore of next KeyValue entry with same hash</summary>
		internal uint _nextOffset;
		/// <summary>Value for this entry + optionally extra bytes</summary>
		internal Value _value;
	}

	/// <summary>
	/// Port: an element of Array&lt;const KeyValue *&gt;. C# does not allow pointer type arguments, so lists of entries hold this.
	/// </summary>
	public readonly struct KeyValuePtr
	{
		public KeyValuePtr(KeyValue *ptr)						{ Ptr = ptr; }

		public static implicit operator KeyValue*(KeyValuePtr ptr) => ptr.Ptr;
		public static implicit operator KeyValuePtr(KeyValue* ptr) => new KeyValuePtr(ptr);

		/// <summary>
		/// Forward to the entry, so that `p->GetKey()` on an element is `p.GetKey()`
		/// </summary>
		public Key GetKey() => Ptr->GetKey();
		public ref Value GetValue() => ref Ptr->GetValue();

		public readonly KeyValue *Ptr;
	}

	/// <summary>
	/// Port: alignof(KeyValue)
	/// </summary>
	private struct AlignOfKeyValue
	{
#pragma warning disable CS0169, CS0649
		private readonly byte _pad;
		private KeyValue _keyValue;
#pragma warning restore CS0169, CS0649
	}

	// Port: a constant expression instead of a static readonly, so that it needs no static base and folds into the callers
	private static uint sAlignOfKeyValue
	{ [MethodImpl(MethodImplOptions.AggressiveInlining)]
		get => (uint)(sizeof(AlignOfKeyValue) - sizeof(KeyValue));
	}

	/// <summary>
	/// Insert a new element, returns null if map full.
	/// Multiple threads can be inserting in the map at the same time.
	/// </summary>
	/// <remarks>Port: the value is default constructed (new Value()), as the source's call sites do</remarks>
	public KeyValue* Create(LFHMAllocatorContext context, in Key key, ulong keyHash, int extraBytes) => Create(context, key, keyHash, extraBytes, new Value());

	/// <summary>
	/// Insert a new element, returns null if map full.
	/// Multiple threads can be inserting in the map at the same time.
	/// </summary>
	/// <remarks>Port: inConstructorParams become an already constructed value, `Create(c, k, h, n, args...)` is `Create(c, k, h, n, new Value(args...))`</remarks>
	public KeyValue *Create(LFHMAllocatorContext context, in Key key, ulong keyHash, int extraBytes, in Value value)
	{
		// This is not a multi map, test the key hasn't been inserted yet
		Assert(Find(key, keyHash) == null);

		// Calculate total size
		uint size = (uint)(sizeof(KeyValue) + extraBytes);

		// Get the write offset for this key value pair
		uint writeOffset;
		if (!context.Allocate(size, sAlignOfKeyValue, out writeOffset))
			return null;

#if JPH_ENABLE_ASSERTS
		// Increment amount of entries in map
		Interlocked.Increment(ref _numKeyValues);
#endif // JPH_ENABLE_ASSERTS

		// Construct the key/value pair
		KeyValue *kv = _allocator.FromOffset<KeyValue>(writeOffset);
		Assert((nint)kv % sAlignOfKeyValue == 0);
#if DEBUG
		NativeMemory.Fill(kv, size, 0xcd);
#endif
		kv->_key = key;
		kv->_value = value;

		// Get the offset to the first object from the bucket with corresponding hash
		ref uint offset = ref _buckets[keyHash & (_numBuckets - 1)];

		// Add this entry as the first element in the linked list
		uint oldOffset = Volatile.Read(ref offset);
		for (;;)
		{
			kv->_nextOffset = oldOffset;
			if (PortAtomic.CompareExchange(ref offset, ref oldOffset, writeOffset))
				break;
		}

		return kv;
	}

	/// <summary>
	/// Find an element, returns null if not found
	/// </summary>
	// Port: the source inlines this into its callers (a template defined in the header)
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public KeyValue *Find(in Key key, ulong keyHash)
	{
		// Get the offset to the keyvalue object from the bucket with corresponding hash
		uint offset = Volatile.Read(ref _buckets[keyHash & (_numBuckets - 1)]);
		while (offset != InvalidHandle)
		{
			// Loop through linked list of values until the right one is found
			KeyValue *kv = _allocator.FromOffset<KeyValue>(offset);
			if (EqualityComparer<Key>.Default.Equals(kv->_key, key))
				return kv;
			offset = kv->_nextOffset;
		}

		// Not found
		return null;
	}

	/// <summary>
	/// Value of an invalid handle
	/// </summary>
	public const uint InvalidHandle = unchecked((uint)(-1));

	/// <summary>
	/// Get convert key value pair to uint32 handle
	/// </summary>
	public uint ToHandle(KeyValue* keyValue) => _allocator.ToOffset(keyValue);

	/// <summary>
	/// Convert uint32 handle back to key and value (note that it is illegal to change the key this way)
	/// </summary>
	public KeyValue* FromHandle(uint handle) => _allocator.FromOffset<KeyValue>(handle);

#if JPH_ENABLE_ASSERTS
	/// <summary>
	/// Get the number of key value pairs that this map currently contains.
	/// Available only when asserts are enabled because adding elements creates contention on this atomic and negatively affects performance.
	/// </summary>
	public uint GetNumKeyValues() => Volatile.Read(ref _numKeyValues);
#endif // JPH_ENABLE_ASSERTS

	/// <summary>
	/// Get all key/value pairs
	/// </summary>
	public void GetAllKeyValues(List<KeyValuePtr> all)
	{
		for (uint *bucket = _buckets; bucket < _buckets + _numBuckets; ++bucket)
		{
			uint offset = Volatile.Read(ref *bucket);
			while (offset != InvalidHandle)
			{
				KeyValue *kv = _allocator.FromOffset<KeyValue>(offset);
				all.Add(kv);
				offset = kv->_nextOffset;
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
		public static bool operator ==(in Iterator lhs, in Iterator rhs) => lhs.Map == rhs.Map && lhs.Bucket == rhs.Bucket && lhs.Offset == rhs.Offset;
		public static bool operator !=(in Iterator lhs, in Iterator rhs) => !(lhs == rhs);

		public override readonly bool Equals(object obj) => obj is Iterator other && this == other;
		public override int GetHashCode() => throw new NotSupportedException();

		/// <summary>
		/// Convert to key value pair
		/// </summary>
		/// <remarks>Port: operator *</remarks>
		public readonly ref KeyValue Dereference()
		{
			Assert(Offset != InvalidHandle);

			return ref *Map._allocator.FromOffset<KeyValue>(Offset);
		}

		/// <summary>
		/// Next item
		/// </summary>
		public static Iterator operator ++(Iterator lhs)
		{
			Assert(lhs.Bucket < lhs.Map._numBuckets);

			// Find the next key value in this bucket
			if (lhs.Offset != InvalidHandle)
			{
				KeyValue *kv = lhs.Map._allocator.FromOffset<KeyValue>(lhs.Offset);
				lhs.Offset = kv->_nextOffset;
				if (lhs.Offset != InvalidHandle)
					return lhs;
			}

			// Loop over next buckets
			for (;;)
			{
				// Next bucket
				++lhs.Bucket;
				if (lhs.Bucket >= lhs.Map._numBuckets)
					return lhs;

				// Fetch the first entry in the bucket
				lhs.Offset = Volatile.Read(ref lhs.Map._buckets[lhs.Bucket]);
				if (lhs.Offset != InvalidHandle)
					return lhs;
			}
		}

		public LockFreeHashMap<Key, Value> Map;
		public uint Bucket;
		public uint Offset;
	}

	/// <summary>
	/// Iterate over the map, note that it is not safe to do this in parallel to Clear().
	/// It is safe to do this while adding elements to the map, but newly added elements may or may not be returned by the iterator.
	/// </summary>
	public Iterator begin()
	{
		// Start with the first bucket
		Iterator it = new() { Map = this, Bucket = 0, Offset = Volatile.Read(ref _buckets[0]) };

		// If it doesn't contain a valid entry, use the ++ operator to find the first valid entry
		if (it.Offset == InvalidHandle)
			++it;

		return it;
	}

	public Iterator end() => new Iterator { Map = this, Bucket = _numBuckets, Offset = InvalidHandle };

	/// <summary>
	/// Port: range-for support, foreach (ref KeyValue kv in map) walks begin() to end()
	/// </summary>
	public Enumerator GetEnumerator() => new Enumerator(this);

	public struct Enumerator
	{
		internal Enumerator(LockFreeHashMap<Key, Value> map)
		{
			_current = map.begin();
			_end = map.end();
			_started = false;
		}

		public ref KeyValue Current => ref _current.Dereference();

		public bool MoveNext()
		{
			if (_started)
				++_current;
			else
				_started = true;
			return _current != _end;
		}

		private Iterator _current;
		private Iterator _end;
		private bool _started;
	}

#if DEBUG
	/// <summary>
	/// Output stats about this map to the log
	/// </summary>
	public void TraceStats()
	{
		const int MaxPerBucket = 256;

		int maxObjectsPerBucket = 0;
		int numObjects = 0;
		Span<int> histogram = stackalloc int[MaxPerBucket];
		for (int i = 0; i < MaxPerBucket; ++i)
			histogram[i] = 0;

		for (uint *bucket = _buckets, bucketEnd = _buckets + _numBuckets; bucket < bucketEnd; ++bucket)
		{
			int objectsInBucket = 0;
			uint offset = Volatile.Read(ref *bucket);
			while (offset != InvalidHandle)
			{
				KeyValue *kv = _allocator.FromOffset<KeyValue>(offset);
				offset = kv->_nextOffset;
				++objectsInBucket;
				++numObjects;
			}
			maxObjectsPerBucket = Math.Max(objectsInBucket, maxObjectsPerBucket);
			histogram[Math.Min(objectsInBucket, MaxPerBucket - 1)]++;
		}

		Trace($"max_objects_per_bucket = {maxObjectsPerBucket}, num_buckets = {_numBuckets}, num_objects = {numObjects}");

		for (int i = 0; i < MaxPerBucket; ++i)
			if (histogram[i] != 0)
				Trace($"{i}: {histogram[i]}");
	}
#endif

	/// <summary>Allocator used to allocate key value pairs</summary>
	private readonly LFHMAllocator _allocator;

#if JPH_ENABLE_ASSERTS
	/// <summary>Number of key value pairs in the store</summary>
	private uint _numKeyValues = 0;
#endif // JPH_ENABLE_ASSERTS

	/// <summary>This contains the offset in _objectStore of the first object with a particular hash</summary>
	private uint *_buckets = null;
	/// <summary>Current number of buckets</summary>
	private uint _numBuckets = 0;
	/// <summary>Maximum number of buckets</summary>
	private uint _maxBuckets = 0;
}
