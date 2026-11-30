// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

// Hand-written port of Jolt/Core/FixedSizeFreeList.h and .inl.
//
// Design: one generic class for all instantiations (QuadTree::Node, a plain-data struct, and the job classes).
// Storage is pages of Object[] with a parallel page of uint32 next-free indices (the source's
// ObjectStorage::mObject and ObjectStorage::mNextFreeObject). The free list is the source's tagged 64-bit
// compare-exchange list with the same allocation tag, so it stays lock-free and ABA-safe; only allocating a
// new page takes mPageMutex, as in the source.
//
// Placement new becomes ConstructObject(in Object inObject): the caller constructs the value and the free list
// stores it in a free slot. Translate `ConstructObject(args...)` as `ConstructObject(new Object(args...))`.
// The destructor call becomes clearing the slot when Object is or contains references, so the free list does
// not keep freed objects alive. Plain-data structs are left untouched, as a trivial destructor would.
//
// GetObjectIndex(in Object) cannot reinterpret the object as its storage: for a struct Object it finds the page
// that contains the referenced element; a class Object that implements IFreeListObjectIndex is given its slot by
// ConstructObject; any other class Object is looked up in a side table that is filled by ConstructObject and
// emptied by DestructObject.

using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Threading;

namespace Nolt;

/// <summary>
/// Port: a class stored in a FixedSizeFreeList that records its own slot index. The source's GetObjectIndex computes the
/// index from the object's address; a class without this interface is looked up in a side table instead, an insert per
/// ConstructObject, a removal per DestructObject and a lookup per GetObjectIndex.
/// </summary>
public interface IFreeListObjectIndex
{
	uint32 FreeListObjectIndex { get; set; }
}

/// <summary>
/// Class that allows lock free creation / destruction of objects (unless a new page of objects needs to be allocated)
/// It contains a fixed pool of objects and also allows batching up a lot of objects to be destroyed
/// and doing the actual free in a single atomic operation
/// </summary>
public class FixedSizeFreeList<Object>
{
	/// <summary>
	/// Storage type for an Object
	/// </summary>
	/// <remarks>Port: only used to compute ObjectStorageSize. The two members are kept in parallel pages, see mPages and mNextFreeObjects.</remarks>
#pragma warning disable CS0649 // never assigned: the struct only gives the size
	private struct ObjectStorage
	{
		/// <summary>
		/// The object we're storing
		/// </summary>
		public Object mObject;

		/// <summary>
		/// When the object is freed (or in the process of being freed as a batch) this will contain the next free object
		/// When an object is in use it will contain the object's index in the free list
		/// </summary>
		public uint32 mNextFreeObject;
	}
#pragma warning restore CS0649

	// static_assert(alignof(ObjectStorage) == alignof(Object), "Object not properly aligned");

	/// <summary>
	/// Access the object storage given the object index
	/// </summary>
	/// <remarks>Port: GetStorage(i).mObject and GetStorage(i).mNextFreeObject are these two accessors.</remarks>
	private ref Object GetStorageObject(uint32 objectIndex) => ref _pages[objectIndex >> (int)_pageShift][objectIndex & _objectMask];
	private ref uint32 GetStorageNextFreeObject(uint32 objectIndex) => ref _nextFreeObjects[objectIndex >> (int)_pageShift][objectIndex & _objectMask];

	/// <summary>
	/// Size (in objects) of a single page
	/// </summary>
	private uint32 _pageSize;

	/// <summary>
	/// Number of bits to shift an object index to the right to get the page number
	/// </summary>
	private uint32 _pageShift;

	/// <summary>
	/// Mask to and an object index with to get the page number
	/// </summary>
	private uint32 _objectMask;

	/// <summary>
	/// Total number of pages that are usable
	/// </summary>
	private uint32 _numPages;

	/// <summary>
	/// Total number of objects that have been allocated.
	/// Only modified under mPageMutex, but read without lock in ConstructObject. Stored with release semantics after the page pointer has been written so that a reader that sees the new value also sees the page.
	/// </summary>
	private uint32 _numObjectsAllocated;

	/// <summary>
	/// Array of pages of objects
	/// </summary>
	private Object[][] _pages = null;

	/// <summary>
	/// Port: the mNextFreeObject member of every ObjectStorage, one page per page of mPages
	/// </summary>
	private uint32[][] _nextFreeObjects = null;

	/// <summary>
	/// Port: object to index map, used by GetObjectIndex when Object is a class
	/// </summary>
	private readonly ConcurrentDictionary<object, uint32> _objectToIndex = !typeof(Object).IsValueType && !typeof(IFreeListObjectIndex).IsAssignableFrom(typeof(Object)) ? new ConcurrentDictionary<object, uint32>(ReferenceEqualityComparer.Instance) : null;

	/// <summary>
	/// Mutex that is used to allocate a new page if the storage runs out
	/// This variable is aligned to the cache line to prevent false sharing with
	/// the constants used to index into the list via `Get()`.
	/// </summary>
	private readonly Lock _pageMutex = new();

	/// <summary>
	/// Number of objects that we currently have in the free list / new pages
	/// </summary>
#if JPH_ENABLE_ASSERTS
	private uint32 _numFreeObjects;
#endif // JPH_ENABLE_ASSERTS

	/// <summary>
	/// Simple counter that makes the first free object pointer update with every CAS so that we don't suffer from the ABA problem
	/// </summary>
	private uint32 _allocationTag;

	/// <summary>
	/// Index of first free object, the first 32 bits of an object are used to point to the next free object
	/// </summary>
	private uint64 _firstFreeObjectAndTag;

	/// <summary>
	/// The first free object to use when the free list is empty (may need to allocate a new page)
	/// </summary>
	private uint32 _firstFreeObjectInNewPage;

	/// <summary>
	/// Invalid index
	/// </summary>
	public const uint32 cInvalidObjectIndex = 0xffffffff;

	/// <summary>
	/// Size of an object + bookkeeping for the freelist
	/// </summary>
	public static readonly int ObjectStorageSize = Unsafe.SizeOf<ObjectStorage>();

	// Destructor: the pages are managed arrays, so there is nothing to free.
	// The source asserts here that all objects have been returned (mNumFreeObjects == mNumPages * mPageSize).

	/// <summary>
	/// Initialize the free list, up to inMaxObjects can be allocated
	/// </summary>
	public void Init(uint maxObjects, uint pageSize)
	{
		// Check sanity
		Assert(pageSize > 0 && IsPowerOf2(pageSize));
		Assert(_pages == null);

		// Store configuration parameters
		_numPages = (maxObjects + pageSize - 1) / pageSize;
		_pageSize = pageSize;
		_pageShift = CountTrailingZeros(pageSize);
		_objectMask = pageSize - 1;
#if JPH_ENABLE_ASSERTS
		Volatile.Write(ref _numFreeObjects, _numPages * pageSize);
#endif

		// Allocate page table
		_pages = new Object[_numPages][];
		_nextFreeObjects = new uint32[_numPages][];

		// We didn't yet use any objects of any page
		Volatile.Write(ref _numObjectsAllocated, 0);
		Volatile.Write(ref _firstFreeObjectInNewPage, 0);

		// Start with 1 as the first tag
		Volatile.Write(ref _allocationTag, 1);

		// Set first free object (with tag 0)
		Volatile.Write(ref _firstFreeObjectAndTag, cInvalidObjectIndex);
	}

	/// <summary>
	/// Lockless construct a new object, inParameters are passed on to the constructor
	/// </summary>
	/// <remarks>Port: the caller constructs the object; `ConstructObject(args...)` is `ConstructObject(new Object(args...))`.</remarks>
	public uint32 ConstructObject(in Object inObject)
	{
		for (;;)
		{
			// Get first object from the linked list
			uint64 firstFreeObjectAndTag = Volatile.Read(ref _firstFreeObjectAndTag);
			uint32 firstFree = (uint32)firstFreeObjectAndTag;
			if (firstFree == cInvalidObjectIndex)
			{
				// The free list is empty, we take an object from the page that has never been used before
				firstFree = Interlocked.Increment(ref _firstFreeObjectInNewPage) - 1;
				if (firstFree >= Volatile.Read(ref _numObjectsAllocated)) // Acquire to ensure we see the page pointer if the page was allocated by another thread
				{
					// Allocate new page
					using var lock_ = _pageMutex.EnterScope();
					uint32 numObjectsAllocated = Volatile.Read(ref _numObjectsAllocated); // Only modified under lock
					while (firstFree >= numObjectsAllocated)
					{
						uint32 nextPage = numObjectsAllocated / _pageSize;
						if (nextPage == _numPages)
							return cInvalidObjectIndex; // Out of space!
						_pages[nextPage] = new Object[_pageSize];
						_nextFreeObjects[nextPage] = new uint32[_pageSize];
						numObjectsAllocated += _pageSize;
						Volatile.Write(ref _numObjectsAllocated, numObjectsAllocated); // Release so that the page pointer is visible to threads that read the new value
					}
				}

				// Allocation successful
#if JPH_ENABLE_ASSERTS
				Interlocked.Decrement(ref _numFreeObjects);
#endif
				ConstructAt(firstFree, inObject);
				return firstFree;
			}
			else
			{
				// Load next pointer
				uint32 newFirstFree = Volatile.Read(ref GetStorageNextFreeObject(firstFree));

				// Construct a new first free object tag
				uint64 newFirstFreeObjectAndTag = (uint64)newFirstFree + ((uint64)(Interlocked.Increment(ref _allocationTag) - 1) << 32);

				// Compare and swap
				if (PortAtomic.CompareExchange(ref _firstFreeObjectAndTag, ref firstFreeObjectAndTag, newFirstFreeObjectAndTag))
				{
					// Allocation successful
#if JPH_ENABLE_ASSERTS
					Interlocked.Decrement(ref _numFreeObjects);
#endif
					ConstructAt(firstFree, inObject);
					return firstFree;
				}
			}
		}
	}

	/// <summary>
	/// Port: the placement new and the store of mNextFreeObject that follow a successful allocation in ConstructObject
	/// </summary>
	private void ConstructAt(uint32 objectIndex, in Object inObject)
	{
		GetStorageObject(objectIndex) = inObject;
		if (_objectToIndex != null)
			_objectToIndex[inObject] = objectIndex;
		else if (!typeof(Object).IsValueType && inObject is IFreeListObjectIndex indexed)
			indexed.FreeListObjectIndex = objectIndex;
		Volatile.Write(ref GetStorageNextFreeObject(objectIndex), objectIndex);
	}

	/// <summary>
	/// Port: the destructor call, clears the slot when Object is or contains references
	/// </summary>
	private void DestructAt(uint32 objectIndex)
	{
		if (RuntimeHelpers.IsReferenceOrContainsReferences<Object>())
		{
			ref Object obj = ref GetStorageObject(objectIndex);
			if (_objectToIndex != null && obj != null)
				_objectToIndex.TryRemove(obj, out _);
			obj = default;
		}
	}

	/// <summary>
	/// Lockless destruct an object and return it to the free pool
	/// </summary>
	public void DestructObject(uint32 objectIndex)
	{
		Assert(objectIndex != cInvalidObjectIndex);

		// Call destructor
		DestructAt(objectIndex);
		ref uint32 storageNextFreeObject = ref GetStorageNextFreeObject(objectIndex);

		// Add to object free list
		for (;;)
		{
			// Get first object from the list
			uint64 firstFreeObjectAndTag = Volatile.Read(ref _firstFreeObjectAndTag);
			uint32 firstFree = (uint32)firstFreeObjectAndTag;

			// Make it the next pointer of the last object in the batch that is to be freed
			Volatile.Write(ref storageNextFreeObject, firstFree);

			// Construct a new first free object tag
			uint64 newFirstFreeObjectAndTag = (uint64)objectIndex + ((uint64)(Interlocked.Increment(ref _allocationTag) - 1) << 32);

			// Compare and swap
			if (PortAtomic.CompareExchange(ref _firstFreeObjectAndTag, ref firstFreeObjectAndTag, newFirstFreeObjectAndTag))
			{
				// Free successful
#if JPH_ENABLE_ASSERTS
				Interlocked.Increment(ref _numFreeObjects);
#endif
				return;
			}
		}
	}

	/// <summary>
	/// Lockless destruct an object and return it to the free pool
	/// </summary>
	public void DestructObject(in Object inObject)
	{
		uint32 index = GetObjectIndex(inObject);
		Assert(index < Volatile.Read(ref _numObjectsAllocated));
		DestructObject(index);
	}

	/// <summary>
	/// A batch of objects that can be destructed
	/// </summary>
	public struct Batch
	{
		public Batch() { }

		public uint32 mFirstObjectIndex = cInvalidObjectIndex;
		public uint32 mLastObjectIndex = cInvalidObjectIndex;
		public uint32 mNumObjects = 0;
	}

	/// <summary>
	/// Add a object to an existing batch to be destructed.
	/// Adding objects to a batch does not destroy or modify the objects, this will merely link them
	/// so that the entire batch can be returned to the free list in a single atomic operation
	/// </summary>
	public void AddObjectToBatch(ref Batch batch, uint32 objectIndex)
	{
		Assert(batch.mNumObjects != unchecked((uint32)(-1)), "Trying to reuse a batch that has already been freed");

		// Reset next index
		ref uint32 nextFreeObject = ref GetStorageNextFreeObject(objectIndex);
		Assert(Volatile.Read(ref nextFreeObject) == objectIndex, "Trying to add a object to the batch that is already in a free list");
		Volatile.Write(ref nextFreeObject, cInvalidObjectIndex);

		// Link object in batch to free
		if (batch.mFirstObjectIndex == cInvalidObjectIndex)
			batch.mFirstObjectIndex = objectIndex;
		else
			Volatile.Write(ref GetStorageNextFreeObject(batch.mLastObjectIndex), objectIndex);
		batch.mLastObjectIndex = objectIndex;
		batch.mNumObjects++;
	}

	/// <summary>
	/// Lockless destruct batch of objects
	/// </summary>
	public void DestructObjectBatch(ref Batch batch)
	{
		if (batch.mFirstObjectIndex != cInvalidObjectIndex)
		{
			// Call destructors
			if (RuntimeHelpers.IsReferenceOrContainsReferences<Object>())
			{
				uint32 objectIdx = batch.mFirstObjectIndex;
				do
				{
					DestructAt(objectIdx);
					objectIdx = Volatile.Read(ref GetStorageNextFreeObject(objectIdx));
				}
				while (objectIdx != cInvalidObjectIndex);
			}

			// Add to objects free list
			ref uint32 storageNextFreeObject = ref GetStorageNextFreeObject(batch.mLastObjectIndex);
			for (;;)
			{
				// Get first object from the list
				uint64 firstFreeObjectAndTag = Volatile.Read(ref _firstFreeObjectAndTag);
				uint32 firstFree = (uint32)firstFreeObjectAndTag;

				// Make it the next pointer of the last object in the batch that is to be freed
				Volatile.Write(ref storageNextFreeObject, firstFree);

				// Construct a new first free object tag
				uint64 newFirstFreeObjectAndTag = (uint64)batch.mFirstObjectIndex + ((uint64)(Interlocked.Increment(ref _allocationTag) - 1) << 32);

				// Compare and swap
				if (PortAtomic.CompareExchange(ref _firstFreeObjectAndTag, ref firstFreeObjectAndTag, newFirstFreeObjectAndTag))
				{
					// Free successful
#if JPH_ENABLE_ASSERTS
					Interlocked.Add(ref _numFreeObjects, batch.mNumObjects);
#endif

					// Mark the batch as freed
#if JPH_ENABLE_ASSERTS
					batch.mNumObjects = unchecked((uint32)(-1));
#endif
					return;
				}
			}
		}
	}

	/// <summary>
	/// Access an object by index.
	/// </summary>
	public ref Object Get(uint32 objectIndex) => ref GetStorageObject(objectIndex);

	/// <summary>
	/// Get the index of an object that was created by this free list
	/// </summary>
	/// <remarks>Port: for a struct Object, inObject must be a reference to the element returned by Get (pass `in Get(i)`, or a ref local of it).</remarks>
	public uint32 GetObjectIndex(in Object inObject)
	{
		// Class that records its own slot (see IFreeListObjectIndex)
		if (!typeof(Object).IsValueType && _objectToIndex == null)
			return inObject is IFreeListObjectIndex indexed ? indexed.FreeListObjectIndex : cInvalidObjectIndex;

		if (_objectToIndex != null)
		{
			// Class: look up the reference
			if (inObject != null && _objectToIndex.TryGetValue(inObject, out uint32 index))
				return index;
			return cInvalidObjectIndex;
		}

		// Struct: find the page that holds the element, then read its mNextFreeObject as the source does
		ref Object obj = ref Unsafe.AsRef(in inObject);
		uint32 numPages = Volatile.Read(ref _numObjectsAllocated) / _pageSize;
		for (uint32 page = 0; page < numPages; ++page)
		{
			Object[] objects = _pages[page];
			nint offset = Unsafe.ByteOffset(ref MemoryMarshal.GetArrayDataReference(objects), ref obj);
			if (offset >= 0 && offset < (nint)objects.Length * Unsafe.SizeOf<Object>())
				return Volatile.Read(ref _nextFreeObjects[page][offset / Unsafe.SizeOf<Object>()]);
		}
		return cInvalidObjectIndex;
	}
}
