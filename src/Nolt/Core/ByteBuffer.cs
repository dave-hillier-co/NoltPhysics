// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

namespace Nolt;

// Hand-written unit. The source derives from Array<uint8, STLAlignedAllocator<uint8, JPH_CACHE_LINE_SIZE>>; here the
// storage is native memory aligned to 64 bytes. Callers keep references into it after reserving, and native memory
// does not move on its own: a ref or span handed out stays valid until the buffer grows past its capacity
// (as in the source), is cleared and refilled past it, or is disposed. The Array members callers use are under the
// names the type map gives: Count, Capacity, EnsureCapacity, Resize, Clear, TrimExcess, indexer, AsSpan (data).

/// Simple byte buffer, aligned to a cache line
public unsafe class ByteBuffer : IDisposable
{
	private const nuint CacheLineSize = 64;

	private byte* mData;
	private nuint mSize;
	private nuint mCapacity;

	public ByteBuffer()
	{
	}

	/// Copy constructor: copies the bytes
	public ByteBuffer(ByteBuffer rhs)
	{
		EnsureCapacity((int)rhs.mSize);
		if (rhs.mSize > 0)
			NativeMemory.Copy(rhs.mData, mData, rhs.mSize);
		mSize = rhs.mSize;
	}

	~ByteBuffer()
	{
		Free();
	}

	public void Dispose()
	{
		Free();
		GC.SuppressFinalize(this);
	}

	private void Free()
	{
		if (mData != null)
			NativeMemory.AlignedFree(mData);
		mData = null;
		mSize = 0;
		mCapacity = 0;
	}

	/// size()
	public int Count => (int)mSize;

	/// capacity()
	public int Capacity => (int)mCapacity;

	/// data(): pointer to the first byte, null while nothing is allocated
	public byte* Data => mData;

	/// data() with size(): the bytes as a span, invalidated like a pointer by growth
	public Span<byte> AsSpan() => new(mData, (int)mSize);

	/// A tail of the buffer from inPosition (an offset in bytes), the source's Get<void>(inPosition)
	public Span<byte> Get(size_t position)
	{
		Assert(position <= mSize);
		return new Span<byte>(mData + position, (int)(mSize - position));
	}

	public ref byte this[int index]
	{
		get
		{
			Assert((uint)index < mSize);
			return ref mData[index];
		}
	}

	/// clear(): the size becomes 0, the capacity stays
	public void Clear() => mSize = 0;

	/// reserve(n): grows the capacity, never moves the data otherwise
	public void EnsureCapacity(int capacity)
	{
		if ((nuint)capacity <= mCapacity)
			return;
		Reallocate((nuint)capacity);
	}

	/// shrink_to_fit()
	public void TrimExcess()
	{
		if (mCapacity == mSize)
			return;
		if (mSize == 0)
			Free();
		else
			Reallocate(mSize);
	}

	/// resize(n): new bytes are zero
	public void Resize(int newSize) => Resize(newSize, 0);

	/// resize(n, value)
	public void Resize(int newSize, byte value)
	{
		nuint new_size = (nuint)newSize;
		if (new_size > mCapacity)
			Reallocate(Math.Max(new_size, mCapacity + mCapacity / 2));
		if (new_size > mSize)
			NativeMemory.Fill(mData + mSize, new_size - mSize, value);
		mSize = new_size;
	}

	/// swap(other)
	public void Swap(ByteBuffer other)
	{
		byte* data = mData;
		mData = other.mData;
		other.mData = data;
		(mSize, other.mSize) = (other.mSize, mSize);
		(mCapacity, other.mCapacity) = (other.mCapacity, mCapacity);
	}

	private void Reallocate(nuint newCapacity)
	{
		mData = (byte*)NativeMemory.AlignedRealloc(mData, newCapacity, CacheLineSize);
		mCapacity = newCapacity;
	}

	/// Align the size to a multiple of inSize, returns the length after alignment
	public size_t Align(size_t size)
	{
		// Assert power of 2
		Assert(size != 0 && (size & (size - 1)) == 0);

		// Calculate new size and resize buffer
		size_t s = (nuint)((mSize + size - 1) & ~(size - 1));
		Resize((int)s, 0);

		return s;
	}

	/// Allocate a block of one element and return a reference to it (zeroed, as the source's default construction of unmanaged types)
	public ref Type Allocate<Type>() where Type : unmanaged
	{
		nuint s = mSize;
		Resize((int)(s + (nuint)sizeof(Type)));
		return ref *(Type*)(mData + s);
	}

	/// Allocate block of data of inSize elements and return it as a span (zeroed)
	public Span<Type> Allocate<Type>(size_t size) where Type : unmanaged
	{
		nuint s = mSize;
		Resize((int)(s + size * (nuint)sizeof(Type)));
		return new Span<Type>(mData + s, (int)size);
	}

	/// Append inData to the buffer
	public void AppendVector<Type>(List<Type> data) where Type : unmanaged => AppendVector((ReadOnlySpan<Type>)CollectionsMarshal.AsSpan(data));

	public void AppendVector<Type>(ReadOnlySpan<Type> inData) where Type : unmanaged
	{
		Span<byte> data = Allocate<byte>((nuint)(inData.Length * sizeof(Type)));
		MemoryMarshal.AsBytes(inData).CopyTo(data);
	}

	/// Get object at inPosition (an offset in bytes)
	public ref Type Get<Type>(size_t position) where Type : unmanaged
	{
		Assert(position + (nuint)sizeof(Type) <= mSize);
		return ref *(Type*)(mData + position);
	}
}
