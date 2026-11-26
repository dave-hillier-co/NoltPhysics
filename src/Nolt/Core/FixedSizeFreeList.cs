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
	private ref Object GetStorageObject(uint32 inObjectIndex)				{ return ref mPages[inObjectIndex >> (int)mPageShift][inObjectIndex & mObjectMask]; }
	private ref uint32 GetStorageNextFreeObject(uint32 inObjectIndex)		{ return ref mNextFreeObjects[inObjectIndex >> (int)mPageShift][inObjectIndex & mObjectMask]; }

	/// <summary>
	/// Size (in objects) of a single page
	/// </summary>
	private uint32 mPageSize;

	/// <summary>
	/// Number of bits to shift an object index to the right to get the page number
	/// </summary>
	private uint32 mPageShift;

	/// <summary>
	/// Mask to and an object index with to get the page number
	/// </summary>
	private uint32 mObjectMask;

	/// <summary>
	/// Total number of pages that are usable
	/// </summary>
	private uint32 mNumPages;

	/// <summary>
	/// Total number of objects that have been allocated.
	/// Only modified under mPageMutex, but read without lock in ConstructObject. Stored with release semantics after the page pointer has been written so that a reader that sees the new value also sees the page.
	/// </summary>
	private uint32 mNumObjectsAllocated;

	/// <summary>
	/// Array of pages of objects
	/// </summary>
	private Object[][] mPages = null;

	/// <summary>
	/// Port: the mNextFreeObject member of every ObjectStorage, one page per page of mPages
	/// </summary>
	private uint32[][] mNextFreeObjects = null;

	/// <summary>
	/// Port: object to index map, used by GetObjectIndex when Object is a class
	/// </summary>
	private readonly ConcurrentDictionary<object, uint32> mObjectToIndex = !typeof(Object).IsValueType && !typeof(IFreeListObjectIndex).IsAssignableFrom(typeof(Object)) ? new ConcurrentDictionary<object, uint32>(ReferenceEqualityComparer.Instance) : null;

	/// <summary>
	/// Mutex that is used to allocate a new page if the storage runs out
	/// This variable is aligned to the cache line to prevent false sharing with
	/// the constants used to index into the list via `Get()`.
	/// </summary>
	private readonly Lock mPageMutex = new Lock();

	/// <summary>
	/// Number of objects that we currently have in the free list / new pages
	/// </summary>
#if JPH_ENABLE_ASSERTS
	private uint32 mNumFreeObjects;
#endif // JPH_ENABLE_ASSERTS

	/// <summary>
	/// Simple counter that makes the first free object pointer update with every CAS so that we don't suffer from the ABA problem
	/// </summary>
	private uint32 mAllocationTag;

	/// <summary>
	/// Index of first free object, the first 32 bits of an object are used to point to the next free object
	/// </summary>
	private uint64 mFirstFreeObjectAndTag;

	/// <summary>
	/// The first free object to use when the free list is empty (may need to allocate a new page)
	/// </summary>
	private uint32 mFirstFreeObjectInNewPage;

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
	public void Init(uint inMaxObjects, uint inPageSize)
	{
		// Check sanity
		Assert(inPageSize > 0 && IsPowerOf2(inPageSize));
		Assert(mPages == null);

		// Store configuration parameters
		mNumPages = (inMaxObjects + inPageSize - 1) / inPageSize;
		mPageSize = inPageSize;
		mPageShift = CountTrailingZeros(inPageSize);
		mObjectMask = inPageSize - 1;
#if JPH_ENABLE_ASSERTS
		Volatile.Write(ref mNumFreeObjects, mNumPages * inPageSize);
#endif

		// Allocate page table
		mPages = new Object[mNumPages][];
		mNextFreeObjects = new uint32[mNumPages][];

		// We didn't yet use any objects of any page
		Volatile.Write(ref mNumObjectsAllocated, 0);
		Volatile.Write(ref mFirstFreeObjectInNewPage, 0);

		// Start with 1 as the first tag
		Volatile.Write(ref mAllocationTag, 1);

		// Set first free object (with tag 0)
		Volatile.Write(ref mFirstFreeObjectAndTag, cInvalidObjectIndex);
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
			uint64 first_free_object_and_tag = Volatile.Read(ref mFirstFreeObjectAndTag);
			uint32 first_free = (uint32)first_free_object_and_tag;
			if (first_free == cInvalidObjectIndex)
			{
				// The free list is empty, we take an object from the page that has never been used before
				first_free = Interlocked.Increment(ref mFirstFreeObjectInNewPage) - 1;
				if (first_free >= Volatile.Read(ref mNumObjectsAllocated)) // Acquire to ensure we see the page pointer if the page was allocated by another thread
				{
					// Allocate new page
					using var lock_ = mPageMutex.EnterScope();
					uint32 num_objects_allocated = Volatile.Read(ref mNumObjectsAllocated); // Only modified under lock
					while (first_free >= num_objects_allocated)
					{
						uint32 next_page = num_objects_allocated / mPageSize;
						if (next_page == mNumPages)
							return cInvalidObjectIndex; // Out of space!
						mPages[next_page] = new Object[mPageSize];
						mNextFreeObjects[next_page] = new uint32[mPageSize];
						num_objects_allocated += mPageSize;
						Volatile.Write(ref mNumObjectsAllocated, num_objects_allocated); // Release so that the page pointer is visible to threads that read the new value
					}
				}

				// Allocation successful
#if JPH_ENABLE_ASSERTS
				Interlocked.Decrement(ref mNumFreeObjects);
#endif
				ConstructAt(first_free, inObject);
				return first_free;
			}
			else
			{
				// Load next pointer
				uint32 new_first_free = Volatile.Read(ref GetStorageNextFreeObject(first_free));

				// Construct a new first free object tag
				uint64 new_first_free_object_and_tag = (uint64)new_first_free + ((uint64)(Interlocked.Increment(ref mAllocationTag) - 1) << 32);

				// Compare and swap
				if (PortAtomic.CompareExchange(ref mFirstFreeObjectAndTag, ref first_free_object_and_tag, new_first_free_object_and_tag))
				{
					// Allocation successful
#if JPH_ENABLE_ASSERTS
					Interlocked.Decrement(ref mNumFreeObjects);
#endif
					ConstructAt(first_free, inObject);
					return first_free;
				}
			}
		}
	}

	/// <summary>
	/// Port: the placement new and the store of mNextFreeObject that follow a successful allocation in ConstructObject
	/// </summary>
	private void ConstructAt(uint32 inObjectIndex, in Object inObject)
	{
		GetStorageObject(inObjectIndex) = inObject;
		if (mObjectToIndex != null)
			mObjectToIndex[inObject] = inObjectIndex;
		else if (!typeof(Object).IsValueType && inObject is IFreeListObjectIndex indexed)
			indexed.FreeListObjectIndex = inObjectIndex;
		Volatile.Write(ref GetStorageNextFreeObject(inObjectIndex), inObjectIndex);
	}

	/// <summary>
	/// Port: the destructor call, clears the slot when Object is or contains references
	/// </summary>
	private void DestructAt(uint32 inObjectIndex)
	{
		if (RuntimeHelpers.IsReferenceOrContainsReferences<Object>())
		{
			ref Object obj = ref GetStorageObject(inObjectIndex);
			if (mObjectToIndex != null && obj != null)
				mObjectToIndex.TryRemove(obj, out _);
			obj = default;
		}
	}

	/// <summary>
	/// Lockless destruct an object and return it to the free pool
	/// </summary>
	public void DestructObject(uint32 inObjectIndex)
	{
		Assert(inObjectIndex != cInvalidObjectIndex);

		// Call destructor
		DestructAt(inObjectIndex);
		ref uint32 storage_next_free_object = ref GetStorageNextFreeObject(inObjectIndex);

		// Add to object free list
		for (;;)
		{
			// Get first object from the list
			uint64 first_free_object_and_tag = Volatile.Read(ref mFirstFreeObjectAndTag);
			uint32 first_free = (uint32)first_free_object_and_tag;

			// Make it the next pointer of the last object in the batch that is to be freed
			Volatile.Write(ref storage_next_free_object, first_free);

			// Construct a new first free object tag
			uint64 new_first_free_object_and_tag = (uint64)inObjectIndex + ((uint64)(Interlocked.Increment(ref mAllocationTag) - 1) << 32);

			// Compare and swap
			if (PortAtomic.CompareExchange(ref mFirstFreeObjectAndTag, ref first_free_object_and_tag, new_first_free_object_and_tag))
			{
				// Free successful
#if JPH_ENABLE_ASSERTS
				Interlocked.Increment(ref mNumFreeObjects);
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
		Assert(index < Volatile.Read(ref mNumObjectsAllocated));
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
	public void AddObjectToBatch(ref Batch ioBatch, uint32 inObjectIndex)
	{
		Assert(ioBatch.mNumObjects != unchecked((uint32)(-1)), "Trying to reuse a batch that has already been freed");

		// Reset next index
		ref uint32 next_free_object = ref GetStorageNextFreeObject(inObjectIndex);
		Assert(Volatile.Read(ref next_free_object) == inObjectIndex, "Trying to add a object to the batch that is already in a free list");
		Volatile.Write(ref next_free_object, cInvalidObjectIndex);

		// Link object in batch to free
		if (ioBatch.mFirstObjectIndex == cInvalidObjectIndex)
			ioBatch.mFirstObjectIndex = inObjectIndex;
		else
			Volatile.Write(ref GetStorageNextFreeObject(ioBatch.mLastObjectIndex), inObjectIndex);
		ioBatch.mLastObjectIndex = inObjectIndex;
		ioBatch.mNumObjects++;
	}

	/// <summary>
	/// Lockless destruct batch of objects
	/// </summary>
	public void DestructObjectBatch(ref Batch ioBatch)
	{
		if (ioBatch.mFirstObjectIndex != cInvalidObjectIndex)
		{
			// Call destructors
			if (RuntimeHelpers.IsReferenceOrContainsReferences<Object>())
			{
				uint32 object_idx = ioBatch.mFirstObjectIndex;
				do
				{
					DestructAt(object_idx);
					object_idx = Volatile.Read(ref GetStorageNextFreeObject(object_idx));
				}
				while (object_idx != cInvalidObjectIndex);
			}

			// Add to objects free list
			ref uint32 storage_next_free_object = ref GetStorageNextFreeObject(ioBatch.mLastObjectIndex);
			for (;;)
			{
				// Get first object from the list
				uint64 first_free_object_and_tag = Volatile.Read(ref mFirstFreeObjectAndTag);
				uint32 first_free = (uint32)first_free_object_and_tag;

				// Make it the next pointer of the last object in the batch that is to be freed
				Volatile.Write(ref storage_next_free_object, first_free);

				// Construct a new first free object tag
				uint64 new_first_free_object_and_tag = (uint64)ioBatch.mFirstObjectIndex + ((uint64)(Interlocked.Increment(ref mAllocationTag) - 1) << 32);

				// Compare and swap
				if (PortAtomic.CompareExchange(ref mFirstFreeObjectAndTag, ref first_free_object_and_tag, new_first_free_object_and_tag))
				{
					// Free successful
#if JPH_ENABLE_ASSERTS
					Interlocked.Add(ref mNumFreeObjects, ioBatch.mNumObjects);
#endif

					// Mark the batch as freed
#if JPH_ENABLE_ASSERTS
					ioBatch.mNumObjects = unchecked((uint32)(-1));
#endif
					return;
				}
			}
		}
	}

	/// <summary>
	/// Access an object by index.
	/// </summary>
	public ref Object Get(uint32 inObjectIndex)								{ return ref GetStorageObject(inObjectIndex); }

	/// <summary>
	/// Get the index of an object that was created by this free list
	/// </summary>
	/// <remarks>Port: for a struct Object, inObject must be a reference to the element returned by Get (pass `in Get(i)`, or a ref local of it).</remarks>
	public uint32 GetObjectIndex(in Object inObject)
	{
		// Class that records its own slot (see IFreeListObjectIndex)
		if (!typeof(Object).IsValueType && mObjectToIndex == null)
			return inObject is IFreeListObjectIndex indexed ? indexed.FreeListObjectIndex : cInvalidObjectIndex;

		if (mObjectToIndex != null)
		{
			// Class: look up the reference
			if (inObject != null && mObjectToIndex.TryGetValue(inObject, out uint32 index))
				return index;
			return cInvalidObjectIndex;
		}

		// Struct: find the page that holds the element, then read its mNextFreeObject as the source does
		ref Object obj = ref Unsafe.AsRef(in inObject);
		uint32 num_pages = Volatile.Read(ref mNumObjectsAllocated) / mPageSize;
		for (uint32 page = 0; page < num_pages; ++page)
		{
			Object[] objects = mPages[page];
			nint offset = Unsafe.ByteOffset(ref MemoryMarshal.GetArrayDataReference(objects), ref obj);
			if (offset >= 0 && offset < (nint)objects.Length * Unsafe.SizeOf<Object>())
				return Volatile.Read(ref mNextFreeObjects[page][offset / Unsafe.SizeOf<Object>()]);
		}
		return cInvalidObjectIndex;
	}
}
