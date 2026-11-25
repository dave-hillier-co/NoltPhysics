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
	public ByteBuffer(ByteBuffer inRHS)
	{
		EnsureCapacity((int)inRHS.mSize);
		if (inRHS.mSize > 0)
			NativeMemory.Copy(inRHS.mData, mData, inRHS.mSize);
		mSize = inRHS.mSize;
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
	public Span<byte> AsSpan() => new Span<byte>(mData, (int)mSize);

	/// A tail of the buffer from inPosition (an offset in bytes), the source's Get<void>(inPosition)
	public Span<byte> Get(size_t inPosition)
	{
		Assert(inPosition <= mSize);
		return new Span<byte>(mData + inPosition, (int)(mSize - inPosition));
	}

	public ref byte this[int inIndex]
	{
		get
		{
			Assert((uint)inIndex < mSize);
			return ref mData[inIndex];
		}
	}

	/// clear(): the size becomes 0, the capacity stays
	public void Clear()
	{
		mSize = 0;
	}

	/// reserve(n): grows the capacity, never moves the data otherwise
	public void EnsureCapacity(int inCapacity)
	{
		if ((nuint)inCapacity <= mCapacity)
			return;
		Reallocate((nuint)inCapacity);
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
	public void Resize(int inNewSize)
	{
		Resize(inNewSize, 0);
	}

	/// resize(n, value)
	public void Resize(int inNewSize, byte inValue)
	{
		nuint new_size = (nuint)inNewSize;
		if (new_size > mCapacity)
			Reallocate(Math.Max(new_size, mCapacity + mCapacity / 2));
		if (new_size > mSize)
			NativeMemory.Fill(mData + mSize, new_size - mSize, inValue);
		mSize = new_size;
	}

	/// swap(other)
	public void Swap(ByteBuffer ioOther)
	{
		byte* data = mData;
		mData = ioOther.mData;
		ioOther.mData = data;
		(mSize, ioOther.mSize) = (ioOther.mSize, mSize);
		(mCapacity, ioOther.mCapacity) = (ioOther.mCapacity, mCapacity);
	}

	private void Reallocate(nuint inNewCapacity)
	{
		mData = (byte*)NativeMemory.AlignedRealloc(mData, inNewCapacity, CacheLineSize);
		mCapacity = inNewCapacity;
	}

	/// Align the size to a multiple of inSize, returns the length after alignment
	public size_t Align(size_t inSize)
	{
		// Assert power of 2
		Assert(inSize != 0 && (inSize & (inSize - 1)) == 0);

		// Calculate new size and resize buffer
		size_t s = (nuint)((mSize + inSize - 1) & ~(inSize - 1));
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
	public Span<Type> Allocate<Type>(size_t inSize) where Type : unmanaged
	{
		nuint s = mSize;
		Resize((int)(s + inSize * (nuint)sizeof(Type)));
		return new Span<Type>(mData + s, (int)inSize);
	}

	/// Append inData to the buffer
	public void AppendVector<Type>(List<Type> inData) where Type : unmanaged
	{
		AppendVector((ReadOnlySpan<Type>)CollectionsMarshal.AsSpan(inData));
	}

	public void AppendVector<Type>(ReadOnlySpan<Type> inData) where Type : unmanaged
	{
		Span<byte> data = Allocate<byte>((nuint)(inData.Length * sizeof(Type)));
		MemoryMarshal.AsBytes(inData).CopyTo(data);
	}

	/// Get object at inPosition (an offset in bytes)
	public ref Type Get<Type>(size_t inPosition) where Type : unmanaged
	{
		Assert(inPosition + (nuint)sizeof(Type) <= mSize);
		return ref *(Type*)(mData + inPosition);
	}
}
