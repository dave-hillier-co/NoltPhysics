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
	/// Allocates size bytes of memory, returned memory address must be JPH_RVECTOR_ALIGNMENT byte aligned
	/// </summary>
	public abstract void *Allocate(uint size);

	/// <summary>
	/// Frees size bytes of memory located at address
	/// </summary>
	public abstract void Free(void *address, uint size);
}

/// <summary>
/// Default implementation of the temp allocator that allocates a large block through malloc upfront
/// </summary>
public sealed unsafe class TempAllocatorImpl : TempAllocator, IDisposable
{
	/// <summary>
	/// Constructs the allocator with a maximum allocatable size of size
	/// </summary>
	public TempAllocatorImpl(nuint size)
	{
		_size = size;
#pragma warning disable CS0162 // needs_aligned_allocate is a constant, as in the source
		if (needs_aligned_allocate)
			_base = (byte *)NativeMemory.AlignedAlloc(size, JPH_RVECTOR_ALIGNMENT);
		else
			_base = (byte *)NativeMemory.Alloc(size);
#pragma warning restore CS0162
		GC.AddMemoryPressure((long)size);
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
		Assert(_top == 0);
		FreeBase();
		GC.SuppressFinalize(this);
	}

	private void FreeBase()
	{
		if (_base != null)
		{
#pragma warning disable CS0162
			if (needs_aligned_allocate)
				NativeMemory.AlignedFree(_base);
			else
				NativeMemory.Free(_base);
#pragma warning restore CS0162
			GC.RemoveMemoryPressure((long)_size);
			_base = null;
		}
	}

	// See: TempAllocator
	public override void *Allocate(uint size)
	{
		if (size == 0)
		{
			return null;
		}
		else
		{
			nuint newTop = _top + AlignUp(size, JPH_RVECTOR_ALIGNMENT);
			if (newTop > _size)
			{
				Trace($"TempAllocator: Out of memory trying to allocate {size} bytes");
				Environment.FailFast("TempAllocator: Out of memory");
			}
			void *address = _base + _top;
			_top = newTop;
			return address;
		}
	}

	// See: TempAllocator
	public override void Free(void *address, uint size)
	{
		if (address == null)
		{
			Assert(size == 0);
		}
		else
		{
			_top -= AlignUp(size, JPH_RVECTOR_ALIGNMENT);
			if (_base + _top != address)
			{
				Trace("TempAllocator: Freeing in the wrong order");
				Environment.FailFast("TempAllocator: Freeing in the wrong order");
			}
		}
	}

	/// <summary>
	/// Check if no allocations have been made
	/// </summary>
	public bool IsEmpty => _top == 0;

	/// <summary>
	/// Get the total size of the fixed buffer
	/// </summary>
	public nuint Size => _size;

	/// <summary>
	/// Get current usage in bytes of the buffer
	/// </summary>
	public nuint Usage => _top;

	/// <summary>
	/// Check if an allocation of size can be made in this fixed buffer allocator
	/// </summary>
	public bool CanAllocate(uint size) => _top + AlignUp(size, JPH_RVECTOR_ALIGNMENT) <= _size;

	/// <summary>
	/// Check if memory block at address is owned by this allocator
	/// </summary>
	public bool OwnsMemory(void* address) => address >= _base && address < _base + _size;

	/// <summary>Base address of the memory block</summary>
	private byte *_base;
	/// <summary>Size of the memory block</summary>
	private readonly nuint _size;
	/// <summary>End of currently allocated area</summary>
	private nuint _top = 0;
}

/// <summary>
/// Implementation of the TempAllocator that just falls back to malloc/free
/// Note: This can be quite slow when running in the debugger as large memory blocks need to be initialized with 0xcd
/// </summary>
public sealed unsafe class TempAllocatorMalloc : TempAllocator
{
	// See: TempAllocator
	public override void *Allocate(uint size)
	{
		if (size > 0)
		{
#pragma warning disable CS0162
			if (needs_aligned_allocate)
				return NativeMemory.AlignedAlloc(size, JPH_RVECTOR_ALIGNMENT);
			else
				return NativeMemory.Alloc(size);
#pragma warning restore CS0162
		}
		else
			return null;
	}

	// See: TempAllocator
	public override void Free(void *address, uint size)
	{
		if (address != null)
		{
#pragma warning disable CS0162
			if (needs_aligned_allocate)
				NativeMemory.AlignedFree(address);
			else
				NativeMemory.Free(address);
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
	/// Constructs the allocator with an initial fixed block if size
	/// </summary>
	public TempAllocatorImplWithMallocFallback(uint size)
	{
		_allocator = new TempAllocatorImpl(size);
	}

	/// <summary>
	/// Port: frees the fixed block now, see TempAllocatorImpl.Dispose
	/// </summary>
	public void Dispose() => _allocator.Dispose();

	// See: TempAllocator
	public override void *Allocate(uint size)
	{
		if (_allocator.CanAllocate(size))
			return _allocator.Allocate(size);
		else
			return _fallbackAllocator.Allocate(size);
	}

	// See: TempAllocator
	public override void Free(void *address, uint size)
	{
		if (address == null)
		{
			Assert(size == 0);
		}
		else
		{
			if (_allocator.OwnsMemory(address))
				_allocator.Free(address, size);
			else
				_fallbackAllocator.Free(address, size);
		}
	}

	private readonly TempAllocatorImpl _allocator;
	private readonly TempAllocatorMalloc _fallbackAllocator = new();
}
