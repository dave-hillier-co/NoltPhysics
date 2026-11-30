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
	uint64 Invoke(in Key inKey);
}

/// <summary>
/// The equality comparison of a hash table: the source's `KeyEqual { } (inLHS, inRHS)`.
/// </summary>
public interface IKeyEqual<Key>
{
	bool Invoke(in Key inLHS, in Key inRHS);
}

/// <summary>
/// The context class of a hash table (UnorderedMapDetail, UnorderedSetDetail): how to get the key from a stored element.
/// </summary>
public interface IHashTableDetail<Key, KeyValue>
{
	static abstract ref readonly Key sGetKey(in KeyValue inKeyValue);
}

/// <summary>
/// The source's default Hash argument, Hash&lt;Key&gt;
/// </summary>
public readonly struct DefaultHash<Key> : IHashFunction<Key>
{
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public uint64 Invoke(in Key inKey) => Hash(inKey);
}

/// <summary>
/// The source's default KeyEqual argument, std::equal_to&lt;Key&gt;. Key types that are structs implement IEquatable&lt;Key&gt;
/// so that the comparison does not box.
/// </summary>
public readonly struct DefaultKeyEqual<Key> : IKeyEqual<Key>
{
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public bool Invoke(in Key inLHS, in Key inRHS) => EqualityComparer<Key>.Default.Equals(inLHS, inRHS);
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
	private static uint32 sGetMaxLoad(uint32 inBucketCount)
	{
		return (uint32)((cMaxLoadFactorNumerator * inBucketCount) / cMaxLoadFactorDenominator);
	}

	// Update the control value for a bucket
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private void SetControlValue(uint32 inIndex, uint8 inValue)
	{
		Assert(inIndex < mMaxSize);
		mControl![inIndex] = inValue;

		// Mirror the first 15 bytes to the 15 bytes beyond mMaxSize
		// Note that this is equivalent to:
		// if (inIndex < 15)
		//   mControl[inIndex + mMaxSize] = inValue
		// else
		//   mControl[inIndex] = inValue
		// Which performs a needless write if inIndex >= 15 but at least it is branch-less
		mControl[((inIndex - 15) & (mMaxSize - 1)) + 15] = inValue;
	}

	// Get the index and control value for a particular key
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private void GetIndexAndControlValue(in Key inKey, out uint32 outIndex, out uint8 outControl)
	{
		// Calculate hash
		uint64 hash_value = default(Hash).Invoke(inKey);

		// Split hash into index and control value
		outIndex = (uint32)(hash_value >> 7) & (mMaxSize - 1);
		outControl = (uint8)(cBucketUsed | (uint8)hash_value);
	}

	// Allocate space for the hash table
	private void AllocateTable(uint32 inMaxSize)
	{
		Assert(mData == null);

		mMaxSize = inMaxSize;
		mLoadLeft = sGetMaxLoad(inMaxSize);
		// Port: two arrays, the second with 15 bytes added to mirror the first 15 bytes of the control values.
		// cNeedsAlignedAllocate has no counterpart: managed arrays are aligned.
		mData = new KeyValue[mMaxSize];
		mControl = new uint8[mMaxSize + 15];
	}

	// Copy the contents of another hash table
	private void CopyTable(HashTable<Key, KeyValue, HashTableDetail, Hash, KeyEqual> inRHS)
	{
		if (inRHS.empty())
			return;

		AllocateTable(inRHS.mMaxSize);

		// Copy control bytes
		Array.Copy(inRHS.mControl!, mControl!, mMaxSize + 15);

		// Copy elements
		uint index = 0;
		for (int control = 0, control_end = (int)mMaxSize; control != control_end; ++control, ++index)
			if ((mControl![control] & cBucketUsed) != 0)
				mData![index] = inRHS.mData![index];
		mSize = inRHS.mSize;
	}

	// Grow the table to a new size
	private void GrowTable(uint32 inNewMaxSize)
	{
		// Move the old table to a temporary structure
		uint32 old_max_size = mMaxSize;
		KeyValue[]? old_data = mData;
		uint8[]? old_control = mControl;
		mData = null;
		mControl = null;
		mSize = 0;
		mMaxSize = 0;
		mLoadLeft = 0;

		// Allocate new table
		AllocateTable(inNewMaxSize);

		// Reset all control bytes
		// Port: a new array is already zero, which is cBucketEmpty
		Assert(cBucketEmpty == 0);

		if (old_data != null)
		{
			// Copy all elements from the old table
			for (uint32 i = 0; i < old_max_size; ++i)
				if ((old_control![i] & cBucketUsed) != 0)
				{
					uint32 index;
					ref KeyValue element = ref old_data[i];
					bool inserted = InsertKey(HashTableDetail.sGetKey(element), out index, true);
					Assert(inserted);
					mData![index] = element;
					element = default!;
				}

			// Free memory
		}
	}

	/// <summary>
	/// Get an element by index
	/// </summary>
	protected ref KeyValue GetElement(uint32 inIndex)
	{
		return ref mData![inIndex];
	}

	/// <summary>
	/// Insert a key into the map, returns true if the element was inserted, false if it already existed.
	/// outIndex is the index at which the element should be constructed / where it is located.
	/// </summary>
	// Port: the template argument InsertAfterGrow is the last parameter (conventions, templates)
	protected bool InsertKey(in Key inKey, out uint32 outIndex, bool InsertAfterGrow = false)
	{
		outIndex = 0;

		// Ensure we have enough space
		if (mLoadLeft == 0)
		{
			// Should not be growing if we're already growing!
			if (InsertAfterGrow)
				Assert(false);

			// Decide if we need to clean up all tombstones or if we need to grow the map
			uint32 num_deleted = sGetMaxLoad(mMaxSize) - mSize;
			if (num_deleted * cMaxDeletedElementsDenominator > mMaxSize * cMaxDeletedElementsNumerator)
				rehash(0);
			else
			{
				// Grow by a power of 2
				uint32 new_max_size = uint32.Max(mMaxSize << 1, 16);
				if (new_max_size < mMaxSize)
				{
					Assert(false, "Overflow in hash table size, can't grow!");
					return false;
				}
				GrowTable(new_max_size);
			}
		}

		// Split hash into index and control value
		uint32 index;
		uint8 control;
		GetIndexAndControlValue(inKey, out index, out control);

		// Keeps track of the index of the first deleted bucket we found
		const uint32 cNoDeleted = ~(uint32)0;
		uint32 first_deleted_index = cNoDeleted;

		// Linear probing
		KeyEqual equal = default;
		uint32 bucket_mask = mMaxSize - 1;
		BVec16 control16 = BVec16.sReplicate(control);
		BVec16 bucket_empty = BVec16.sZero();
		BVec16 bucket_deleted = BVec16.sReplicate(cBucketDeleted);
		for (; ; )
		{
			// Read 16 control values (note that we added 15 bytes at the end of the control values that mirror the first 15 bytes)
			// Port: the 16 bytes are a span of the control array
			BVec16 control_bytes = BVec16.sLoadByte16(new ReadOnlySpan<uint8>(mControl, (int)index, 16));

			// Check if we must find the element before we can insert
			if (!InsertAfterGrow)
			{
				// Check for the control value we're looking for
				// Note that when deleting we can create empty buckets instead of deleted buckets.
				// This means we must unconditionally check all buckets in this batch for equality
				// (also beyond the first empty bucket).
				uint32 control_equal = (uint32)BVec16.sEquals(control_bytes, control16).GetTrues();

				// Index within the 16 buckets
				uint32 local_index = index;

				// Loop while there's still buckets to process
				while (control_equal != 0)
				{
					// Get the first equal bucket
					uint first_equal = CountTrailingZeros(control_equal);

					// Skip to the bucket
					local_index += first_equal;

					// Make sure that our index is not beyond the end of the table
					local_index &= bucket_mask;

					// We found a bucket with same control value
					if (equal.Invoke(HashTableDetail.sGetKey(mData![local_index]), inKey))
					{
						// Element already exists
						outIndex = local_index;
						return false;
					}

					// Skip past this bucket
					control_equal >>= (int)(first_equal + 1);
					local_index++;
				}

				// Check if we're still scanning for deleted buckets
				if (first_deleted_index == cNoDeleted)
				{
					// Check if any buckets have been deleted, if so store the first one
					uint32 control_deleted = (uint32)BVec16.sEquals(control_bytes, bucket_deleted).GetTrues();
					if (control_deleted != 0)
						first_deleted_index = index + CountTrailingZeros(control_deleted);
				}
			}

			// Check for empty buckets
			uint32 control_empty = (uint32)BVec16.sEquals(control_bytes, bucket_empty).GetTrues();
			if (control_empty != 0)
			{
				// If we found a deleted bucket, use it.
				// It doesn't matter if it is before or after the first empty bucket we found
				// since we will always be scanning in batches of 16 buckets.
				if (first_deleted_index == cNoDeleted || InsertAfterGrow)
				{
					index += CountTrailingZeros(control_empty);
					--mLoadLeft; // Using an empty bucket decreases the load left
				}
				else
				{
					index = first_deleted_index;
				}

				// Make sure that our index is not beyond the end of the table
				index &= bucket_mask;

				// Update control byte
				SetControlValue(index, control);
				++mSize;

				// Return index to newly allocated bucket
				outIndex = index;
				return true;
			}

			// Move to next batch of 16 buckets
			index = (index + 16) & bucket_mask;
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
		public iterator(HashTable<Key, KeyValue, HashTableDetail, Hash, KeyEqual> inTable)
		{
			mTable = inTable;
			mIndex = 0;
			while (mIndex < mTable.mMaxSize && (mTable.mControl![mIndex] & cBucketUsed) == 0)
				++mIndex;
		}

		/// <summary>
		/// Iterator at specific index
		/// </summary>
		public iterator(HashTable<Key, KeyValue, HashTableDetail, Hash, KeyEqual> inTable, uint32 inIndex)
		{
			mTable = inTable;
			mIndex = inIndex;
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
			while (inIterator.mIndex < inIterator.mTable.mMaxSize && (inIterator.mTable.mControl![inIterator.mIndex] & cBucketUsed) == 0);

			return inIterator;
		}

		/// <summary>
		/// Access to key value pair (operator * and operator ->)
		/// </summary>
		// Port: the non-const overload of the source; a const iterator is const_iterator
		public readonly ref KeyValue GetValue()
		{
			Assert(IsValid());
			return ref mTable.mData![mIndex];
		}

		/// <summary>
		/// Equality operator
		/// </summary>
		public static bool operator ==(iterator inLHS, iterator inRHS)
		{
			return inLHS.mIndex == inRHS.mIndex && inLHS.mTable == inRHS.mTable;
		}

		public static bool operator !=(iterator inLHS, iterator inRHS)
		{
			return !(inLHS == inRHS);
		}

		public override readonly bool Equals(object? inObj)
		{
			return inObj is iterator inRHS && this == inRHS;
		}

		public override readonly int GetHashCode()
		{
			return (int)mIndex;
		}

		/// <summary>
		/// Check that the iterator is valid
		/// </summary>
		public readonly bool IsValid()
		{
			return mIndex < mTable.mMaxSize
				&& (mTable.mControl![mIndex] & cBucketUsed) != 0;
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
		public const_iterator(HashTable<Key, KeyValue, HashTableDetail, Hash, KeyEqual> inTable)
		{
			mTable = inTable;
			mIndex = 0;
			while (mIndex < mTable.mMaxSize && (mTable.mControl![mIndex] & cBucketUsed) == 0)
				++mIndex;
		}

		/// <summary>
		/// Iterator at specific index
		/// </summary>
		public const_iterator(HashTable<Key, KeyValue, HashTableDetail, Hash, KeyEqual> inTable, uint32 inIndex)
		{
			mTable = inTable;
			mIndex = inIndex;
		}

		/// <summary>
		/// Prefix and postfix increment
		/// </summary>
		public static const_iterator operator ++(const_iterator inIterator)
		{
			Assert(inIterator.IsValid());

			do
			{
				++inIterator.mIndex;
			}
			while (inIterator.mIndex < inIterator.mTable.mMaxSize && (inIterator.mTable.mControl![inIterator.mIndex] & cBucketUsed) == 0);

			return inIterator;
		}

		/// <summary>
		/// Access to key value pair (operator * and operator ->)
		/// </summary>
		public readonly ref readonly KeyValue GetValue()
		{
			Assert(IsValid());
			return ref mTable.mData![mIndex];
		}

		/// <summary>
		/// Equality operator
		/// </summary>
		public static bool operator ==(const_iterator inLHS, const_iterator inRHS)
		{
			return inLHS.mIndex == inRHS.mIndex && inLHS.mTable == inRHS.mTable;
		}

		public static bool operator !=(const_iterator inLHS, const_iterator inRHS)
		{
			return !(inLHS == inRHS);
		}

		public override readonly bool Equals(object? inObj)
		{
			return inObj is const_iterator inRHS && this == inRHS;
		}

		public override readonly int GetHashCode()
		{
			return (int)mIndex;
		}

		/// <summary>
		/// Check that the iterator is valid
		/// </summary>
		public readonly bool IsValid()
		{
			return mIndex < mTable.mMaxSize
				&& (mTable.mControl![mIndex] & cBucketUsed) != 0;
		}

		public HashTable<Key, KeyValue, HashTableDetail, Hash, KeyEqual> mTable;
		public uint32 mIndex;

		// Members of const_iterator

		/// <summary>
		/// Conversion from iterator: const_iterator(const iterator &inIterator)
		/// </summary>
		public static implicit operator const_iterator(iterator inIterator)
		{
			return new const_iterator(inIterator.mTable, inIterator.mIndex);
		}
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
	public HashTable(HashTable<Key, KeyValue, HashTableDetail, Hash, KeyEqual> inRHS)
	{
		CopyTable(inRHS);
	}

	// Move constructor: see the comment at the top of the class

	/// <summary>
	/// Assignment operator
	/// </summary>
	// Port: operator = (const HashTable &) and the move assignment operator, which for a reference type is the same thing
	// as assigning the contents of the other table (the other table is left alone)
	public void Assign(HashTable<Key, KeyValue, HashTableDetail, Hash, KeyEqual> inRHS)
	{
		if (this != inRHS)
		{
			clear();

			CopyTable(inRHS);
		}
	}

	// Destructor: the managed arrays are released by the collector

	/// <summary>
	/// Reserve memory for a certain number of elements
	/// </summary>
	public void reserve(uint32 inMaxSize)
	{
		// Calculate max size based on load factor
		uint32 max_size = GetNextPowerOf2(uint32.Max((uint32)((cMaxLoadFactorDenominator * inMaxSize) / cMaxLoadFactorNumerator), 16));
		if (max_size <= mMaxSize)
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
				for (uint32 i = 0; i < mMaxSize; ++i)
					if ((mControl![i] & cBucketUsed) != 0)
						mData![i] = default!;

		if (mData != null)
		{
			// Free memory
			// Reset members
			mData = null;
			mControl = null;
			mSize = 0;
			mMaxSize = 0;
			mLoadLeft = 0;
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
				for (uint32 i = 0; i < mMaxSize; ++i)
					if ((mControl![i] & cBucketUsed) != 0)
						mData![i] = default!;
		mSize = 0;

		// If there are elements that are not marked cBucketEmpty, we reset them
		uint32 max_load = sGetMaxLoad(mMaxSize);
		if (mLoadLeft != max_load)
		{
			// Reset all control bytes
			Array.Clear(mControl!, 0, (int)mMaxSize + 15);
			mLoadLeft = max_load;
		}
	}

	/// <summary>
	/// Iterator to first element
	/// </summary>
	public iterator begin()
	{
		return new iterator(this);
	}

	/// <summary>
	/// Iterator to one beyond last element
	/// </summary>
	public iterator end()
	{
		return new iterator(this, mMaxSize);
	}

	// Iterator to first element (const)
	// Port: begin() const and end() const are cbegin() and cend()

	/// <summary>
	/// Iterator to first element
	/// </summary>
	public const_iterator cbegin()
	{
		return new const_iterator(this);
	}

	/// <summary>
	/// Iterator to one beyond last element
	/// </summary>
	public const_iterator cend()
	{
		return new const_iterator(this, mMaxSize);
	}

	/// <summary>
	/// Enumerator for a range-for over the table: visits the used buckets in bucket order, like begin() to end()
	/// </summary>
	// Port: not in the source (a range-for uses begin() and end()). Current is a reference to the stored element, which
	// is how a non-const range-for modifies the second of a pair; the key must not be modified
	public struct Enumerator
	{
		public Enumerator(HashTable<Key, KeyValue, HashTableDetail, Hash, KeyEqual> inTable)
		{
			mTable = inTable;
			mIndex = ~(uint32)0;
		}

		public bool MoveNext()
		{
			do
			{
				++mIndex;
			}
			while (mIndex < mTable.mMaxSize && (mTable.mControl![mIndex] & cBucketUsed) == 0);
			return mIndex < mTable.mMaxSize;
		}

		public readonly ref KeyValue Current => ref mTable.mData![mIndex];

		private readonly HashTable<Key, KeyValue, HashTableDetail, Hash, KeyEqual> mTable;
		private uint32 mIndex;
	}

	public Enumerator GetEnumerator()
	{
		return new Enumerator(this);
	}

	/// <summary>
	/// Number of buckets in the table
	/// </summary>
	public uint32 bucket_count()
	{
		return mMaxSize;
	}

	/// <summary>
	/// Max number of buckets that the table can have
	/// </summary>
	public uint32 max_bucket_count()
	{
		return (uint32)1 << (sizeof(uint32) * 8 - 1);
	}

	/// <summary>
	/// Check if there are no elements in the table
	/// </summary>
	public bool empty()
	{
		return mSize == 0;
	}

	/// <summary>
	/// Number of elements in the table
	/// </summary>
	public uint32 size()
	{
		return mSize;
	}

	/// <summary>
	/// Max number of elements that the table can hold
	/// </summary>
	public uint32 max_size()
	{
		return (uint32)(((uint64)max_bucket_count() * cMaxLoadFactorNumerator) / cMaxLoadFactorDenominator);
	}

	/// <summary>
	/// Get the max load factor for this table (max number of elements / number of buckets)
	/// </summary>
	public float max_load_factor()
	{
		return (float)cMaxLoadFactorNumerator / (float)cMaxLoadFactorDenominator;
	}

	/// <summary>
	/// Insert a new element, returns iterator and if the element was inserted
	/// </summary>
	public (iterator, bool) insert(in KeyValue inValue)
	{
		uint32 index;
		bool inserted = InsertKey(HashTableDetail.sGetKey(inValue), out index);
		if (inserted)
			mData![index] = inValue;
		return (new iterator(this, index), inserted);
	}

	/// <summary>
	/// Find an element, returns iterator to element or end() if not found
	/// </summary>
	public const_iterator find(in Key inKey)
	{
		// Check if we have any data
		if (empty())
			return cend();

		// Split hash into index and control value
		uint32 index;
		uint8 control;
		GetIndexAndControlValue(inKey, out index, out control);

		// Linear probing
		KeyEqual equal = default;
		uint32 bucket_mask = mMaxSize - 1;
		BVec16 control16 = BVec16.sReplicate(control);
		BVec16 bucket_empty = BVec16.sZero();
		for (; ; )
		{
			// Read 16 control values
			// (note that we added 15 bytes at the end of the control values that mirror the first 15 bytes)
			BVec16 control_bytes = BVec16.sLoadByte16(new ReadOnlySpan<uint8>(mControl, (int)index, 16));

			// Check for the control value we're looking for
			// Note that when deleting we can create empty buckets instead of deleted buckets.
			// This means we must unconditionally check all buckets in this batch for equality
			// (also beyond the first empty bucket).
			uint32 control_equal = (uint32)BVec16.sEquals(control_bytes, control16).GetTrues();

			// Index within the 16 buckets
			uint32 local_index = index;

			// Loop while there's still buckets to process
			while (control_equal != 0)
			{
				// Get the first equal bucket
				uint first_equal = CountTrailingZeros(control_equal);

				// Skip to the bucket
				local_index += first_equal;

				// Make sure that our index is not beyond the end of the table
				local_index &= bucket_mask;

				// We found a bucket with same control value
				if (equal.Invoke(HashTableDetail.sGetKey(mData![local_index]), inKey))
				{
					// Element found
					return new const_iterator(this, local_index);
				}

				// Skip past this bucket
				control_equal >>= (int)(first_equal + 1);
				local_index++;
			}

			// Check for empty buckets
			uint32 control_empty = (uint32)BVec16.sEquals(control_bytes, bucket_empty).GetTrues();
			if (control_empty != 0)
			{
				// An empty bucket was found, we didn't find the element
				return cend();
			}

			// Move to next batch of 16 buckets
			index = (index + 16) & bucket_mask;
		}
	}

	/// <summary>
	/// Erase an element by iterator
	/// </summary>
	public void erase(in const_iterator inIterator)
	{
		Assert(inIterator.IsValid());

		// Read 16 control values before and after the current index
		// (note that we added 15 bytes at the end of the control values that mirror the first 15 bytes)
		BVec16 control_bytes_before = BVec16.sLoadByte16(new ReadOnlySpan<uint8>(mControl, (int)((inIterator.mIndex - 16) & (mMaxSize - 1)), 16));
		BVec16 control_bytes_after = BVec16.sLoadByte16(new ReadOnlySpan<uint8>(mControl, (int)inIterator.mIndex, 16));
		BVec16 bucket_empty = BVec16.sZero();
		uint32 control_empty_before = (uint32)BVec16.sEquals(control_bytes_before, bucket_empty).GetTrues();
		uint32 control_empty_after = (uint32)BVec16.sEquals(control_bytes_after, bucket_empty).GetTrues();

		// If (this index including) there exist 16 consecutive non-empty slots (represented by a bit being 0) then
		// a probe looking for some element needs to continue probing so we cannot mark the bucket as empty
		// but must mark it as deleted instead.
		// Note that we use: CountLeadingZeros(uint16) = CountLeadingZeros(uint32) - 16.
		uint8 control_value = CountLeadingZeros(control_empty_before) - 16 + CountTrailingZeros(control_empty_after) < 16 ? cBucketEmpty : cBucketDeleted;

		// Mark the bucket as empty/deleted
		SetControlValue(inIterator.mIndex, control_value);

		// Destruct the element
		mData![inIterator.mIndex] = default!;

		// If we marked the bucket as empty we can increase the load left
		if (control_value == cBucketEmpty)
			++mLoadLeft;

		// Decrease size
		--mSize;
	}

	/// <summary>
	/// Erase an element by key
	/// </summary>
	public uint32 erase(in Key inKey)
	{
		const_iterator it = find(inKey);
		if (it == cend())
			return 0;

		erase(it);
		return 1;
	}

	/// <summary>
	/// Swap the contents of two hash tables
	/// </summary>
	public void swap(HashTable<Key, KeyValue, HashTableDetail, Hash, KeyEqual> ioRHS)
	{
		(mData, ioRHS.mData) = (ioRHS.mData, mData);
		(mControl, ioRHS.mControl) = (ioRHS.mControl, mControl);
		(mSize, ioRHS.mSize) = (ioRHS.mSize, mSize);
		(mMaxSize, ioRHS.mMaxSize) = (ioRHS.mMaxSize, mMaxSize);
		(mLoadLeft, ioRHS.mLoadLeft) = (ioRHS.mLoadLeft, mLoadLeft);
	}

	/// <summary>
	/// In place re-hashing of all elements in the table. Removes all cBucketDeleted elements
	/// The std version takes a bucket count, but we just re-hash to the same size.
	/// </summary>
	public void rehash(uint32 _)
	{
		// Update the control value for all buckets
		for (uint32 i = 0; i < mMaxSize; ++i)
		{
			ref uint8 control = ref mControl![i];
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
			mControl![mMaxSize + i] = mControl[i];

		// Loop over all elements that have been 'deleted' and move them to their new spot
		BVec16 bucket_used = BVec16.sReplicate(cBucketUsed);
		uint32 bucket_mask = mMaxSize - 1;
		uint32 probe_mask = bucket_mask & ~(uint32)0b1111; // Mask out lower 4 bits because we test 16 buckets at a time
		for (uint32 src = 0; src < mMaxSize; ++src)
			if (mControl![src] == cBucketDeleted)
				for (; ; )
				{
					// Split hash into index and control value
					uint32 src_index;
					uint8 src_control;
					GetIndexAndControlValue(HashTableDetail.sGetKey(mData![src]), out src_index, out src_control);

					// Linear probing
					uint32 dst = src_index;
					for (; ; )
					{
						// Check if any buckets are free
						BVec16 control_bytes = BVec16.sLoadByte16(new ReadOnlySpan<uint8>(mControl, (int)dst, 16));
						uint32 control_free = (uint32)BVec16.sAnd(control_bytes, bucket_used).GetTrues() ^ 0xffff;
						if (control_free != 0)
						{
							// Select this bucket as destination
							dst += CountTrailingZeros(control_free);
							dst &= bucket_mask;
							break;
						}

						// Move to next batch of 16 buckets
						dst = (dst + 16) & bucket_mask;
					}

					// Check if we stay in the same probe group
					if (((dst - src_index) & probe_mask) == ((src - src_index) & probe_mask))
					{
						// We stay in the same group, we can stay where we are
						SetControlValue(src, src_control);
						break;
					}
					else if (mControl[dst] == cBucketEmpty)
					{
						// There's an empty bucket, move us there
						SetControlValue(dst, src_control);
						SetControlValue(src, cBucketEmpty);
						mData[dst] = mData[src];
						mData[src] = default!;
						break;
					}
					else
					{
						// There's an element in the bucket we want to move to, swap them
						Assert(mControl[dst] == cBucketDeleted);
						SetControlValue(dst, src_control);
						(mData[src], mData[dst]) = (mData[dst], mData[src]);
						// Iterate again with the same source bucket
					}
				}

		// Reinitialize load left
		mLoadLeft = sGetMaxLoad(mMaxSize) - mSize;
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
	private KeyValue[]? mData = null;

	// Control bytes, an array of size mMaxSize + 15
	private uint8[]? mControl = null;

	// Number of elements in the table
	private uint32 mSize = 0;

	// Max number of elements that can be stored in the table
	private uint32 mMaxSize = 0;

	// Number of elements we can add to the table before we need to grow
	private uint32 mLoadLeft = 0;
}
