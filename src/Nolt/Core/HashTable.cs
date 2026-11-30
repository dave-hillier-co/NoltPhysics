// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Port: the source's Hash and KeyEqual template parameters are functor classes. Each becomes a struct implementing one of
// the interfaces below, passed as a generic argument (contract HashTableFunctors in port/contracts.json), so the call is
// resolved when the code is compiled and no delegate is involved.

/// <summary>
/// The hash function of a hash table: the source's `Hash { } (inKey)`. The hash should be 64 bits.
/// </summary>
public interface IHashFunction<Key>
{
	uint64 Invoke(in Key key);
}

/// <summary>
/// The equality comparison of a hash table: the source's `KeyEqual { } (inLHS, inRHS)`.
/// </summary>
public interface IKeyEqual<Key>
{
	bool Invoke(in Key lhs, in Key rhs);
}

/// <summary>
/// The context class of a hash table (UnorderedMapDetail, UnorderedSetDetail): how to get the key from a stored element.
/// </summary>
public interface IHashTableDetail<Key, KeyValue>
{
	static abstract ref readonly Key sGetKey(in KeyValue keyValue);
}

/// <summary>
/// The source's default Hash argument, Hash&lt;Key&gt;
/// </summary>
public readonly struct DefaultHash<Key> : IHashFunction<Key>
{
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public uint64 Invoke(in Key key) => Hash(key);
}

/// <summary>
/// The source's default KeyEqual argument, std::equal_to&lt;Key&gt;. Key types that are structs implement IEquatable&lt;Key&gt;
/// so that the comparison does not box.
/// </summary>
public readonly struct DefaultKeyEqual<Key> : IKeyEqual<Key>
{
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public bool Invoke(in Key lhs, in Key rhs) => EqualityComparer<Key>.Default.Equals(lhs, rhs);
}

/// <summary>
/// Helper class for implementing an UnorderedSet or UnorderedMap
/// Based on CppCon 2017: Matt Kulukundis "Designing a Fast, Efficient, Cache-friendly Hash Table, Step by Step"
/// See: https://www.youtube.com/watch?v=ncHmEUmJZf4
/// </summary>
// Port: the buckets are a managed array and the control bytes a second managed array (the source allocates one block
// with the control bytes behind the buckets). Elements are stored by value; a C++ destructor call on an element is an
// assignment of default, so a reference held by the element is released. The source's move constructor and move
// assignment have no C# form (the table is a class, a reference moves), and operator = is Assign.
public class HashTable<Key, KeyValue, HashTableDetail, Hash, KeyEqual>
	where HashTableDetail : IHashTableDetail<Key, KeyValue>
	where Hash : struct, IHashFunction<Key>
	where KeyEqual : struct, IKeyEqual<Key>
{
	// Properties
	// using value_type = KeyValue;
	// using size_type = uint32;
	// using difference_type = ptrdiff_t;

	// Base class for iterators
	// Port: IteratorBase exists only as the base of iterator and const_iterator, so it is not emitted; its members are
	// repeated in both (flattened bases). C# has no operator -> and operator *, they are GetValue().

	// Get the maximum number of elements that we can support given a number of buckets
	private static uint32 sGetMaxLoad(uint32 bucketCount) => (uint32)((cMaxLoadFactorNumerator * bucketCount) / cMaxLoadFactorDenominator);

	// Update the control value for a bucket
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private void SetControlValue(uint32 index, uint8 value)
	{
		Assert(index < _maxSize);
		_control![index] = value;

		// Mirror the first 15 bytes to the 15 bytes beyond mMaxSize
		// Note that this is equivalent to:
		// if (inIndex < 15)
		//   mControl[inIndex + mMaxSize] = inValue
		// else
		//   mControl[inIndex] = inValue
		// Which performs a needless write if inIndex >= 15 but at least it is branch-less
		_control[((index - 15) & (_maxSize - 1)) + 15] = value;
	}

	// Get the index and control value for a particular key
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private void GetIndexAndControlValue(in Key key, out uint32 index, out uint8 control)
	{
		// Calculate hash
		uint64 hashValue = default(Hash).Invoke(key);

		// Split hash into index and control value
		index = (uint32)(hashValue >> 7) & (_maxSize - 1);
		control = (uint8)(cBucketUsed | (uint8)hashValue);
	}

	// Allocate space for the hash table
	private void AllocateTable(uint32 maxSize)
	{
		Assert(_data == null);

		_maxSize = maxSize;
		_loadLeft = sGetMaxLoad(maxSize);
		// Port: two arrays, the second with 15 bytes added to mirror the first 15 bytes of the control values.
		// cNeedsAlignedAllocate has no counterpart: managed arrays are aligned.
		_data = new KeyValue[_maxSize];
		_control = new uint8[_maxSize + 15];
	}

	// Copy the contents of another hash table
	private void CopyTable(HashTable<Key, KeyValue, HashTableDetail, Hash, KeyEqual> rhs)
	{
		if (rhs.empty())
			return;

		AllocateTable(rhs._maxSize);

		// Copy control bytes
		Array.Copy(rhs._control!, _control!, _maxSize + 15);

		// Copy elements
		uint index = 0;
		for (int control = 0, controlEnd = (int)_maxSize; control != controlEnd; ++control, ++index)
			if ((_control![control] & cBucketUsed) != 0)
				_data![index] = rhs._data![index];
		_size = rhs._size;
	}

	// Grow the table to a new size
	private void GrowTable(uint32 newMaxSize)
	{
		// Move the old table to a temporary structure
		uint32 oldMaxSize = _maxSize;
		KeyValue[]? oldData = _data;
		uint8[]? oldControl = _control;
		_data = null;
		_control = null;
		_size = 0;
		_maxSize = 0;
		_loadLeft = 0;

		// Allocate new table
		AllocateTable(newMaxSize);

		// Reset all control bytes
		// Port: a new array is already zero, which is cBucketEmpty
		Assert(cBucketEmpty == 0);

		if (oldData != null)
		{
			// Copy all elements from the old table
			for (uint32 i = 0; i < oldMaxSize; ++i)
				if ((oldControl![i] & cBucketUsed) != 0)
				{
					uint32 index;
					ref KeyValue element = ref oldData[i];
					bool inserted = InsertKey(HashTableDetail.sGetKey(element), out index, true);
					Assert(inserted);
					_data![index] = element;
					element = default!;
				}

			// Free memory
		}
	}

	/// <summary>
	/// Get an element by index
	/// </summary>
	protected ref KeyValue GetElement(uint32 index) => ref _data![index];

	/// <summary>
	/// Insert a key into the map, returns true if the element was inserted, false if it already existed.
	/// outIndex is the index at which the element should be constructed / where it is located.
	/// </summary>
	// Port: the template argument InsertAfterGrow is the last parameter (conventions, templates)
	protected bool InsertKey(in Key key, out uint32 outIndex, bool InsertAfterGrow = false)
	{
		outIndex = 0;

		// Ensure we have enough space
		if (_loadLeft == 0)
		{
			// Should not be growing if we're already growing!
			if (InsertAfterGrow)
				Assert(false);

			// Decide if we need to clean up all tombstones or if we need to grow the map
			uint32 numDeleted = sGetMaxLoad(_maxSize) - _size;
			if (numDeleted * cMaxDeletedElementsDenominator > _maxSize * cMaxDeletedElementsNumerator)
				rehash(0);
			else
			{
				// Grow by a power of 2
				uint32 newMaxSize = uint32.Max(_maxSize << 1, 16);
				if (newMaxSize < _maxSize)
				{
					Assert(false, "Overflow in hash table size, can't grow!");
					return false;
				}
				GrowTable(newMaxSize);
			}
		}

		// Split hash into index and control value
		uint32 index;
		uint8 control;
		GetIndexAndControlValue(key, out index, out control);

		// Keeps track of the index of the first deleted bucket we found
		const uint32 NoDeleted = ~(uint32)0;
		uint32 firstDeletedIndex = NoDeleted;

		// Linear probing
		KeyEqual equal = default;
		uint32 bucketMask = _maxSize - 1;
		BVec16 control16 = BVec16.sReplicate(control);
		BVec16 bucketEmpty = BVec16.sZero();
		BVec16 bucketDeleted = BVec16.sReplicate(cBucketDeleted);
		for (; ; )
		{
			// Read 16 control values (note that we added 15 bytes at the end of the control values that mirror the first 15 bytes)
			// Port: the 16 bytes are a span of the control array
			BVec16 controlBytes = BVec16.sLoadByte16(new ReadOnlySpan<uint8>(_control, (int)index, 16));

			// Check if we must find the element before we can insert
			if (!InsertAfterGrow)
			{
				// Check for the control value we're looking for
				// Note that when deleting we can create empty buckets instead of deleted buckets.
				// This means we must unconditionally check all buckets in this batch for equality
				// (also beyond the first empty bucket).
				uint32 controlEqual = (uint32)BVec16.sEquals(controlBytes, control16).GetTrues();

				// Index within the 16 buckets
				uint32 localIndex = index;

				// Loop while there's still buckets to process
				while (controlEqual != 0)
				{
					// Get the first equal bucket
					uint firstEqual = CountTrailingZeros(controlEqual);

					// Skip to the bucket
					localIndex += firstEqual;

					// Make sure that our index is not beyond the end of the table
					localIndex &= bucketMask;

					// We found a bucket with same control value
					if (equal.Invoke(HashTableDetail.sGetKey(_data![localIndex]), key))
					{
						// Element already exists
						outIndex = localIndex;
						return false;
					}

					// Skip past this bucket
					controlEqual >>= (int)(firstEqual + 1);
					localIndex++;
				}

				// Check if we're still scanning for deleted buckets
				if (firstDeletedIndex == NoDeleted)
				{
					// Check if any buckets have been deleted, if so store the first one
					uint32 controlDeleted = (uint32)BVec16.sEquals(controlBytes, bucketDeleted).GetTrues();
					if (controlDeleted != 0)
						firstDeletedIndex = index + CountTrailingZeros(controlDeleted);
				}
			}

			// Check for empty buckets
			uint32 controlEmpty = (uint32)BVec16.sEquals(controlBytes, bucketEmpty).GetTrues();
			if (controlEmpty != 0)
			{
				// If we found a deleted bucket, use it.
				// It doesn't matter if it is before or after the first empty bucket we found
				// since we will always be scanning in batches of 16 buckets.
				if (firstDeletedIndex == NoDeleted || InsertAfterGrow)
				{
					index += CountTrailingZeros(controlEmpty);
					--_loadLeft; // Using an empty bucket decreases the load left
				}
				else
				{
					index = firstDeletedIndex;
				}

				// Make sure that our index is not beyond the end of the table
				index &= bucketMask;

				// Update control byte
				SetControlValue(index, control);
				++_size;

				// Return index to newly allocated bucket
				outIndex = index;
				return true;
			}

			// Move to next batch of 16 buckets
			index = (index + 16) & bucketMask;
		}
	}

	/// <summary>
	/// Non-const iterator
	/// </summary>
	public struct iterator
	{
		// Members of IteratorBase

		// Properties
		// using difference_type = typename Table::difference_type;
		// using value_type = typename Table::value_type;
		// using iterator_category = std::forward_iterator_tag;

		// Copy constructor and assignment operator are the struct copy

		/// <summary>
		/// Iterator at start of table
		/// </summary>
		public iterator(HashTable<Key, KeyValue, HashTableDetail, Hash, KeyEqual> table)
		{
			mTable = table;
			mIndex = 0;
			while (mIndex < mTable._maxSize && (mTable._control![mIndex] & cBucketUsed) == 0)
				++mIndex;
		}

		/// <summary>
		/// Iterator at specific index
		/// </summary>
		public iterator(HashTable<Key, KeyValue, HashTableDetail, Hash, KeyEqual> table, uint32 index)
		{
			mTable = table;
			mIndex = index;
		}

		/// <summary>
		/// Prefix and postfix increment (C# derives the postfix form, which returns the iterator before the increment)
		/// </summary>
		public static iterator operator ++(iterator inIterator)
		{
			Assert(inIterator.IsValid());

			do
			{
				++inIterator.mIndex;
			}
			while (inIterator.mIndex < inIterator.mTable._maxSize && (inIterator.mTable._control![inIterator.mIndex] & cBucketUsed) == 0);

			return inIterator;
		}

		/// <summary>
		/// Access to key value pair (operator * and operator ->)
		/// </summary>
		// Port: the non-const overload of the source; a const iterator is const_iterator
		public readonly ref KeyValue GetValue()
		{
			Assert(IsValid());
			return ref mTable._data![mIndex];
		}

		/// <summary>
		/// Equality operator
		/// </summary>
		public static bool operator ==(iterator lhs, iterator rhs) => lhs.mIndex == rhs.mIndex && lhs.mTable == rhs.mTable;

		public static bool operator !=(iterator lhs, iterator rhs) => !(lhs == rhs);

		public override readonly bool Equals(object? obj) => obj is iterator inRHS && this == inRHS;

		public override readonly int GetHashCode() => (int)mIndex;

		/// <summary>
		/// Check that the iterator is valid
		/// </summary>
		public readonly bool IsValid()
		{
			return mIndex < mTable._maxSize
				&& (mTable._control![mIndex] & cBucketUsed) != 0;
		}

		public HashTable<Key, KeyValue, HashTableDetail, Hash, KeyEqual> mTable;
		public uint32 mIndex;
	}

	/// <summary>
	/// Const iterator
	/// </summary>
	public struct const_iterator
	{
		// Members of IteratorBase

		/// <summary>
		/// Iterator at start of table
		/// </summary>
		public const_iterator(HashTable<Key, KeyValue, HashTableDetail, Hash, KeyEqual> table)
		{
			mTable = table;
			mIndex = 0;
			while (mIndex < mTable._maxSize && (mTable._control![mIndex] & cBucketUsed) == 0)
				++mIndex;
		}

		/// <summary>
		/// Iterator at specific index
		/// </summary>
		public const_iterator(HashTable<Key, KeyValue, HashTableDetail, Hash, KeyEqual> table, uint32 index)
		{
			mTable = table;
			mIndex = index;
		}

		/// <summary>
		/// Prefix and postfix increment
		/// </summary>
		public static const_iterator operator ++(const_iterator iterator)
		{
			Assert(iterator.IsValid());

			do
			{
				++iterator.mIndex;
			}
			while (iterator.mIndex < iterator.mTable._maxSize && (iterator.mTable._control![iterator.mIndex] & cBucketUsed) == 0);

			return iterator;
		}

		/// <summary>
		/// Access to key value pair (operator * and operator ->)
		/// </summary>
		public readonly ref readonly KeyValue GetValue()
		{
			Assert(IsValid());
			return ref mTable._data![mIndex];
		}

		/// <summary>
		/// Equality operator
		/// </summary>
		public static bool operator ==(const_iterator lhs, const_iterator rhs) => lhs.mIndex == rhs.mIndex && lhs.mTable == rhs.mTable;

		public static bool operator !=(const_iterator lhs, const_iterator rhs) => !(lhs == rhs);

		public override readonly bool Equals(object? obj) => obj is const_iterator inRHS && this == inRHS;

		public override readonly int GetHashCode() => (int)mIndex;

		/// <summary>
		/// Check that the iterator is valid
		/// </summary>
		public readonly bool IsValid()
		{
			return mIndex < mTable._maxSize
				&& (mTable._control![mIndex] & cBucketUsed) != 0;
		}

		public HashTable<Key, KeyValue, HashTableDetail, Hash, KeyEqual> mTable;
		public uint32 mIndex;

		// Members of const_iterator

		/// <summary>
		/// Conversion from iterator: const_iterator(const iterator &inIterator)
		/// </summary>
		public static implicit operator const_iterator(iterator inIterator) => new const_iterator(inIterator.mTable, inIterator.mIndex);
	}

	/// <summary>
	/// Default constructor
	/// </summary>
	public HashTable()
	{
	}

	/// <summary>
	/// Copy constructor
	/// </summary>
	public HashTable(HashTable<Key, KeyValue, HashTableDetail, Hash, KeyEqual> rhs)
	{
		CopyTable(rhs);
	}

	// Move constructor: see the comment at the top of the class

	/// <summary>
	/// Assignment operator
	/// </summary>
	// Port: operator = (const HashTable &) and the move assignment operator, which for a reference type is the same thing
	// as assigning the contents of the other table (the other table is left alone)
	public void Assign(HashTable<Key, KeyValue, HashTableDetail, Hash, KeyEqual> rhs)
	{
		if (this != rhs)
		{
			clear();

			CopyTable(rhs);
		}
	}

	// Destructor: the managed arrays are released by the collector

	/// <summary>
	/// Reserve memory for a certain number of elements
	/// </summary>
	public void reserve(uint32 maxSize)
	{
		// Calculate max size based on load factor
		uint32 max_size = GetNextPowerOf2(uint32.Max((uint32)((cMaxLoadFactorDenominator * maxSize) / cMaxLoadFactorNumerator), 16));
		if (max_size <= _maxSize)
			return;

		GrowTable(max_size);
	}

	/// <summary>
	/// Destroy the entire hash table
	/// </summary>
	public void clear()
	{
		// Delete all elements
		// Port: a destructor call is an assignment of default, only for element types that hold references
		if (RuntimeHelpers.IsReferenceOrContainsReferences<KeyValue>())
			if (!empty())
				for (uint32 i = 0; i < _maxSize; ++i)
					if ((_control![i] & cBucketUsed) != 0)
						_data![i] = default!;

		if (_data != null)
		{
			// Free memory
			// Reset members
			_data = null;
			_control = null;
			_size = 0;
			_maxSize = 0;
			_loadLeft = 0;
		}
	}

	/// <summary>
	/// Destroy the entire hash table but keeps the memory allocated
	/// </summary>
	public void ClearAndKeepMemory()
	{
		// Destruct elements
		if (RuntimeHelpers.IsReferenceOrContainsReferences<KeyValue>())
			if (!empty())
				for (uint32 i = 0; i < _maxSize; ++i)
					if ((_control![i] & cBucketUsed) != 0)
						_data![i] = default!;
		_size = 0;

		// If there are elements that are not marked cBucketEmpty, we reset them
		uint32 maxLoad = sGetMaxLoad(_maxSize);
		if (_loadLeft != maxLoad)
		{
			// Reset all control bytes
			Array.Clear(_control!, 0, (int)_maxSize + 15);
			_loadLeft = maxLoad;
		}
	}

	/// <summary>
	/// Iterator to first element
	/// </summary>
	public iterator begin() => new iterator(this);

	/// <summary>
	/// Iterator to one beyond last element
	/// </summary>
	public iterator end() => new iterator(this, _maxSize);

	// Iterator to first element (const)
	// Port: begin() const and end() const are cbegin() and cend()

	/// <summary>
	/// Iterator to first element
	/// </summary>
	public const_iterator cbegin() => new const_iterator(this);

	/// <summary>
	/// Iterator to one beyond last element
	/// </summary>
	public const_iterator cend() => new const_iterator(this, _maxSize);

	/// <summary>
	/// Enumerator for a range-for over the table: visits the used buckets in bucket order, like begin() to end()
	/// </summary>
	// Port: not in the source (a range-for uses begin() and end()). Current is a reference to the stored element, which
	// is how a non-const range-for modifies the second of a pair; the key must not be modified
	public struct Enumerator
	{
		public Enumerator(HashTable<Key, KeyValue, HashTableDetail, Hash, KeyEqual> table)
		{
			_table = table;
			_index = ~(uint32)0;
		}

		public bool MoveNext()
		{
			do
			{
				++_index;
			}
			while (_index < _table._maxSize && (_table._control![_index] & cBucketUsed) == 0);
			return _index < _table._maxSize;
		}

		public readonly ref KeyValue Current => ref _table._data![_index];

		private readonly HashTable<Key, KeyValue, HashTableDetail, Hash, KeyEqual> _table;
		private uint32 _index;
	}

	public Enumerator GetEnumerator() => new Enumerator(this);

	/// <summary>
	/// Number of buckets in the table
	/// </summary>
	public uint32 bucket_count() => _maxSize;

	/// <summary>
	/// Max number of buckets that the table can have
	/// </summary>
	public uint32 max_bucket_count() => (uint32)1 << (sizeof(uint32) * 8 - 1);

	/// <summary>
	/// Check if there are no elements in the table
	/// </summary>
	public bool empty() => _size == 0;

	/// <summary>
	/// Number of elements in the table
	/// </summary>
	public uint32 size() => _size;

	/// <summary>
	/// Max number of elements that the table can hold
	/// </summary>
	public uint32 max_size() => (uint32)(((uint64)max_bucket_count() * cMaxLoadFactorNumerator) / cMaxLoadFactorDenominator);

	/// <summary>
	/// Get the max load factor for this table (max number of elements / number of buckets)
	/// </summary>
	public float max_load_factor() => (float)cMaxLoadFactorNumerator / (float)cMaxLoadFactorDenominator;

	/// <summary>
	/// Insert a new element, returns iterator and if the element was inserted
	/// </summary>
	public (iterator, bool) insert(in KeyValue value)
	{
		uint32 index;
		bool inserted = InsertKey(HashTableDetail.sGetKey(value), out index);
		if (inserted)
			_data![index] = value;
		return (new iterator(this, index), inserted);
	}

	/// <summary>
	/// Find an element, returns iterator to element or end() if not found
	/// </summary>
	public const_iterator find(in Key key)
	{
		// Check if we have any data
		if (empty())
			return cend();

		// Split hash into index and control value
		uint32 index;
		uint8 control;
		GetIndexAndControlValue(key, out index, out control);

		// Linear probing
		KeyEqual equal = default;
		uint32 bucketMask = _maxSize - 1;
		BVec16 control16 = BVec16.sReplicate(control);
		BVec16 bucketEmpty = BVec16.sZero();
		for (; ; )
		{
			// Read 16 control values
			// (note that we added 15 bytes at the end of the control values that mirror the first 15 bytes)
			BVec16 controlBytes = BVec16.sLoadByte16(new ReadOnlySpan<uint8>(_control, (int)index, 16));

			// Check for the control value we're looking for
			// Note that when deleting we can create empty buckets instead of deleted buckets.
			// This means we must unconditionally check all buckets in this batch for equality
			// (also beyond the first empty bucket).
			uint32 controlEqual = (uint32)BVec16.sEquals(controlBytes, control16).GetTrues();

			// Index within the 16 buckets
			uint32 localIndex = index;

			// Loop while there's still buckets to process
			while (controlEqual != 0)
			{
				// Get the first equal bucket
				uint firstEqual = CountTrailingZeros(controlEqual);

				// Skip to the bucket
				localIndex += firstEqual;

				// Make sure that our index is not beyond the end of the table
				localIndex &= bucketMask;

				// We found a bucket with same control value
				if (equal.Invoke(HashTableDetail.sGetKey(_data![localIndex]), key))
				{
					// Element found
					return new const_iterator(this, localIndex);
				}

				// Skip past this bucket
				controlEqual >>= (int)(firstEqual + 1);
				localIndex++;
			}

			// Check for empty buckets
			uint32 controlEmpty = (uint32)BVec16.sEquals(controlBytes, bucketEmpty).GetTrues();
			if (controlEmpty != 0)
			{
				// An empty bucket was found, we didn't find the element
				return cend();
			}

			// Move to next batch of 16 buckets
			index = (index + 16) & bucketMask;
		}
	}

	/// <summary>
	/// Erase an element by iterator
	/// </summary>
	public void erase(in const_iterator iterator)
	{
		Assert(iterator.IsValid());

		// Read 16 control values before and after the current index
		// (note that we added 15 bytes at the end of the control values that mirror the first 15 bytes)
		BVec16 controlBytesBefore = BVec16.sLoadByte16(new ReadOnlySpan<uint8>(_control, (int)((iterator.mIndex - 16) & (_maxSize - 1)), 16));
		BVec16 controlBytesAfter = BVec16.sLoadByte16(new ReadOnlySpan<uint8>(_control, (int)iterator.mIndex, 16));
		BVec16 bucketEmpty = BVec16.sZero();
		uint32 controlEmptyBefore = (uint32)BVec16.sEquals(controlBytesBefore, bucketEmpty).GetTrues();
		uint32 controlEmptyAfter = (uint32)BVec16.sEquals(controlBytesAfter, bucketEmpty).GetTrues();

		// If (this index including) there exist 16 consecutive non-empty slots (represented by a bit being 0) then
		// a probe looking for some element needs to continue probing so we cannot mark the bucket as empty
		// but must mark it as deleted instead.
		// Note that we use: CountLeadingZeros(uint16) = CountLeadingZeros(uint32) - 16.
		uint8 controlValue = CountLeadingZeros(controlEmptyBefore) - 16 + CountTrailingZeros(controlEmptyAfter) < 16 ? cBucketEmpty : cBucketDeleted;

		// Mark the bucket as empty/deleted
		SetControlValue(iterator.mIndex, controlValue);

		// Destruct the element
		_data![iterator.mIndex] = default!;

		// If we marked the bucket as empty we can increase the load left
		if (controlValue == cBucketEmpty)
			++_loadLeft;

		// Decrease size
		--_size;
	}

	/// <summary>
	/// Erase an element by key
	/// </summary>
	public uint32 erase(in Key key)
	{
		const_iterator it = find(key);
		if (it == cend())
			return 0;

		erase(it);
		return 1;
	}

	/// <summary>
	/// Swap the contents of two hash tables
	/// </summary>
	public void swap(HashTable<Key, KeyValue, HashTableDetail, Hash, KeyEqual> rhs)
	{
		(_data, rhs._data) = (rhs._data, _data);
		(_control, rhs._control) = (rhs._control, _control);
		(_size, rhs._size) = (rhs._size, _size);
		(_maxSize, rhs._maxSize) = (rhs._maxSize, _maxSize);
		(_loadLeft, rhs._loadLeft) = (rhs._loadLeft, _loadLeft);
	}

	/// <summary>
	/// In place re-hashing of all elements in the table. Removes all cBucketDeleted elements
	/// The std version takes a bucket count, but we just re-hash to the same size.
	/// </summary>
	public void rehash(uint32 _)
	{
		// Update the control value for all buckets
		for (uint32 i = 0; i < _maxSize; ++i)
		{
			ref uint8 control = ref _control![i];
			switch (control)
			{
			case cBucketDeleted:
				// Deleted buckets become empty
				control = cBucketEmpty;
				break;
			case cBucketEmpty:
				// Remains empty
				break;
			default:
				// Mark all occupied as deleted, to indicate it needs to move to the correct place
				control = cBucketDeleted;
				break;
			}
		}

		// Replicate control values to the last 15 entries
		for (uint32 i = 0; i < 15; ++i)
			_control![_maxSize + i] = _control[i];

		// Loop over all elements that have been 'deleted' and move them to their new spot
		BVec16 bucketUsed = BVec16.sReplicate(cBucketUsed);
		uint32 bucketMask = _maxSize - 1;
		uint32 probeMask = bucketMask & ~(uint32)0b1111; // Mask out lower 4 bits because we test 16 buckets at a time
		for (uint32 src = 0; src < _maxSize; ++src)
			if (_control![src] == cBucketDeleted)
				for (; ; )
				{
					// Split hash into index and control value
					uint32 srcIndex;
					uint8 srcControl;
					GetIndexAndControlValue(HashTableDetail.sGetKey(_data![src]), out srcIndex, out srcControl);

					// Linear probing
					uint32 dst = srcIndex;
					for (; ; )
					{
						// Check if any buckets are free
						BVec16 controlBytes = BVec16.sLoadByte16(new ReadOnlySpan<uint8>(_control, (int)dst, 16));
						uint32 controlFree = (uint32)BVec16.sAnd(controlBytes, bucketUsed).GetTrues() ^ 0xffff;
						if (controlFree != 0)
						{
							// Select this bucket as destination
							dst += CountTrailingZeros(controlFree);
							dst &= bucketMask;
							break;
						}

						// Move to next batch of 16 buckets
						dst = (dst + 16) & bucketMask;
					}

					// Check if we stay in the same probe group
					if (((dst - srcIndex) & probeMask) == ((src - srcIndex) & probeMask))
					{
						// We stay in the same group, we can stay where we are
						SetControlValue(src, srcControl);
						break;
					}
					else if (_control[dst] == cBucketEmpty)
					{
						// There's an empty bucket, move us there
						SetControlValue(dst, srcControl);
						SetControlValue(src, cBucketEmpty);
						_data[dst] = _data[src];
						_data[src] = default!;
						break;
					}
					else
					{
						// There's an element in the bucket we want to move to, swap them
						Assert(_control[dst] == cBucketDeleted);
						SetControlValue(dst, srcControl);
						(_data[src], _data[dst]) = (_data[dst], _data[src]);
						// Iterate again with the same source bucket
					}
				}

		// Reinitialize load left
		_loadLeft = sGetMaxLoad(_maxSize) - _size;
	}

	// If this allocator needs to fall back to aligned allocations because the type requires it
	// static constexpr bool cNeedsAlignedAllocate = alignof(KeyValue) > JPH_DEFAULT_ALLOCATE_ALIGNMENT;

	// Max load factor is cMaxLoadFactorNumerator / cMaxLoadFactorDenominator
	private const uint64 cMaxLoadFactorNumerator = 7;
	private const uint64 cMaxLoadFactorDenominator = 8;

	// If we can recover this fraction of deleted elements, we'll reshuffle the buckets in place rather than growing the table
	private const uint64 cMaxDeletedElementsNumerator = 1;
	private const uint64 cMaxDeletedElementsDenominator = 8;

	// Values that the control bytes can have
	private const uint8 cBucketEmpty = 0;
	private const uint8 cBucketDeleted = 0x7f;
	private const uint8 cBucketUsed = 0x80; // Lowest 7 bits are lowest 7 bits of the hash value

	// The buckets, an array of size mMaxSize
	private KeyValue[]? _data = null;

	// Control bytes, an array of size mMaxSize + 15
	private uint8[]? _control = null;

	// Number of elements in the table
	private uint32 _size = 0;

	// Max number of elements that can be stored in the table
	private uint32 _maxSize = 0;

	// Number of elements we can add to the table before we need to grow
	private uint32 _loadLeft = 0;
}
