// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

// Hand-written port of Jolt/Core/TempAllocator.h.
//
// The same API over native memory: Allocate returns void * and callers cast it to T * as the source does,
// (T *)inTempAllocator.Allocate(n * (uint)sizeof(T)), with T unmanaged; Free takes the same address and size.
// Callers need an unsafe context. Native blocks are released by Dispose or, failing that, when the allocator
// is collected; the source's destructor.

using System;
using System.Runtime.InteropServices;

namespace Nolt;

/// <summary>
/// Allocator for temporary allocations.
/// This allocator works as a stack: The blocks must always be freed in the reverse order as they are allocated.
/// Note that allocations and frees can take place from different threads, but the order is guaranteed though
/// job dependencies, so it is not needed to use any form of locking.
/// </summary>
public abstract unsafe class TempAllocator
{
	/// <summary>
	/// If this allocator needs to fall back to aligned allocations because JPH_RVECTOR_ALIGNMENT is bigger than the platform default
	/// </summary>
	public const bool needs_aligned_allocate = JPH_RVECTOR_ALIGNMENT > JPH_DEFAULT_ALLOCATE_ALIGNMENT;

	/// <summary>
	/// Allocates inSize bytes of memory, returned memory address must be JPH_RVECTOR_ALIGNMENT byte aligned
	/// </summary>
	public abstract void *Allocate(uint inSize);

	/// <summary>
	/// Frees inSize bytes of memory located at inAddress
	/// </summary>
	public abstract void Free(void *inAddress, uint inSize);
}

/// <summary>
/// Default implementation of the temp allocator that allocates a large block through malloc upfront
/// </summary>
public sealed unsafe class TempAllocatorImpl : TempAllocator, IDisposable
{
	/// <summary>
	/// Constructs the allocator with a maximum allocatable size of inSize
	/// </summary>
	public TempAllocatorImpl(size_t inSize)
	{
		mSize = inSize;
#pragma warning disable CS0162 // needs_aligned_allocate is a constant, as in the source
		if (needs_aligned_allocate)
			mBase = (uint8 *)NativeMemory.AlignedAlloc(inSize, JPH_RVECTOR_ALIGNMENT);
		else
			mBase = (uint8 *)NativeMemory.Alloc(inSize);
#pragma warning restore CS0162
		GC.AddMemoryPressure((long)inSize);
	}

	/// <summary>
	/// Destructor, frees the block
	/// </summary>
	~TempAllocatorImpl()
	{
		FreeBase();
	}

	/// <summary>
	/// Port: the source's destructor, frees the block now. All blocks must have been freed.
	/// </summary>
	public void Dispose()
	{
		Assert(mTop == 0);
		FreeBase();
		GC.SuppressFinalize(this);
	}

	private void FreeBase()
	{
		if (mBase != null)
		{
#pragma warning disable CS0162
			if (needs_aligned_allocate)
				NativeMemory.AlignedFree(mBase);
			else
				NativeMemory.Free(mBase);
#pragma warning restore CS0162
			GC.RemoveMemoryPressure((long)mSize);
			mBase = null;
		}
	}

	// See: TempAllocator
	public override void *Allocate(uint inSize)
	{
		if (inSize == 0)
		{
			return null;
		}
		else
		{
			size_t new_top = mTop + AlignUp(inSize, JPH_RVECTOR_ALIGNMENT);
			if (new_top > mSize)
			{
				Trace($"TempAllocator: Out of memory trying to allocate {inSize} bytes");
				Environment.FailFast("TempAllocator: Out of memory");
			}
			void *address = mBase + mTop;
			mTop = new_top;
			return address;
		}
	}

	// See: TempAllocator
	public override void Free(void *inAddress, uint inSize)
	{
		if (inAddress == null)
		{
			Assert(inSize == 0);
		}
		else
		{
			mTop -= AlignUp(inSize, JPH_RVECTOR_ALIGNMENT);
			if (mBase + mTop != inAddress)
			{
				Trace("TempAllocator: Freeing in the wrong order");
				Environment.FailFast("TempAllocator: Freeing in the wrong order");
			}
		}
	}

	/// <summary>
	/// Check if no allocations have been made
	/// </summary>
	public bool IsEmpty()
	{
		return mTop == 0;
	}

	/// <summary>
	/// Get the total size of the fixed buffer
	/// </summary>
	public size_t GetSize()
	{
		return mSize;
	}

	/// <summary>
	/// Get current usage in bytes of the buffer
	/// </summary>
	public size_t GetUsage()
	{
		return mTop;
	}

	/// <summary>
	/// Check if an allocation of inSize can be made in this fixed buffer allocator
	/// </summary>
	public bool CanAllocate(uint inSize)
	{
		return mTop + AlignUp(inSize, JPH_RVECTOR_ALIGNMENT) <= mSize;
	}

	/// <summary>
	/// Check if memory block at inAddress is owned by this allocator
	/// </summary>
	public bool OwnsMemory(void *inAddress)
	{
		return inAddress >= mBase && inAddress < mBase + mSize;
	}

	private uint8 *mBase;							///< Base address of the memory block
	private readonly size_t mSize;							///< Size of the memory block
	private size_t mTop = 0;						///< End of currently allocated area
}

/// <summary>
/// Implementation of the TempAllocator that just falls back to malloc/free
/// Note: This can be quite slow when running in the debugger as large memory blocks need to be initialized with 0xcd
/// </summary>
public sealed unsafe class TempAllocatorMalloc : TempAllocator
{
	// See: TempAllocator
	public override void *Allocate(uint inSize)
	{
		if (inSize > 0)
		{
#pragma warning disable CS0162
			if (needs_aligned_allocate)
				return NativeMemory.AlignedAlloc(inSize, JPH_RVECTOR_ALIGNMENT);
			else
				return NativeMemory.Alloc(inSize);
#pragma warning restore CS0162
		}
		else
			return null;
	}

	// See: TempAllocator
	public override void Free(void *inAddress, uint inSize)
	{
		if (inAddress != null)
		{
#pragma warning disable CS0162
			if (needs_aligned_allocate)
				NativeMemory.AlignedFree(inAddress);
			else
				NativeMemory.Free(inAddress);
#pragma warning restore CS0162
		}
	}
}

/// <summary>
/// Implementation of the TempAllocator that tries to allocate from a large preallocated block, but falls back to malloc when it is exhausted
/// </summary>
public sealed unsafe class TempAllocatorImplWithMallocFallback : TempAllocator, IDisposable
{
	/// <summary>
	/// Constructs the allocator with an initial fixed block if inSize
	/// </summary>
	public TempAllocatorImplWithMallocFallback(uint inSize)
	{
		mAllocator = new TempAllocatorImpl(inSize);
	}

	/// <summary>
	/// Port: frees the fixed block now, see TempAllocatorImpl.Dispose
	/// </summary>
	public void Dispose()
	{
		mAllocator.Dispose();
	}

	// See: TempAllocator
	public override void *Allocate(uint inSize)
	{
		if (mAllocator.CanAllocate(inSize))
			return mAllocator.Allocate(inSize);
		else
			return mFallbackAllocator.Allocate(inSize);
	}

	// See: TempAllocator
	public override void Free(void *inAddress, uint inSize)
	{
		if (inAddress == null)
		{
			Assert(inSize == 0);
		}
		else
		{
			if (mAllocator.OwnsMemory(inAddress))
				mAllocator.Free(inAddress, inSize);
			else
				mFallbackAllocator.Free(inAddress, inSize);
		}
	}

	private readonly TempAllocatorImpl mAllocator;
	private readonly TempAllocatorMalloc mFallbackAllocator = new();
}
