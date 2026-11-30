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

	private byte* _data;
	private nuint _size;
	private nuint _capacity;

	public ByteBuffer()
	{
	}

	/// Copy constructor: copies the bytes
	public ByteBuffer(ByteBuffer rhs)
	{
		EnsureCapacity((int)rhs._size);
		if (rhs._size > 0)
			NativeMemory.Copy(rhs._data, _data, rhs._size);
		_size = rhs._size;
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
		if (_data != null)
			NativeMemory.AlignedFree(_data);
		_data = null;
		_size = 0;
		_capacity = 0;
	}

	/// size()
	public int Count => (int)_size;

	/// capacity()
	public int Capacity => (int)_capacity;

	/// data(): pointer to the first byte, null while nothing is allocated
	public byte* Data => _data;

	/// data() with size(): the bytes as a span, invalidated like a pointer by growth
	public Span<byte> AsSpan() => new(_data, (int)_size);

	/// A tail of the buffer from inPosition (an offset in bytes), the source's Get<void>(inPosition)
	public Span<byte> Get(size_t position)
	{
		Assert(position <= _size);
		return new Span<byte>(_data + position, (int)(_size - position));
	}

	public ref byte this[int index]
	{
		get
		{
			Assert((uint)index < _size);
			return ref _data[index];
		}
	}

	/// clear(): the size becomes 0, the capacity stays
	public void Clear() => _size = 0;

	/// reserve(n): grows the capacity, never moves the data otherwise
	public void EnsureCapacity(int capacity)
	{
		if ((nuint)capacity <= _capacity)
			return;
		Reallocate((nuint)capacity);
	}

	/// shrink_to_fit()
	public void TrimExcess()
	{
		if (_capacity == _size)
			return;
		if (_size == 0)
			Free();
		else
			Reallocate(_size);
	}

	/// resize(n): new bytes are zero
	public void Resize(int newSize) => Resize(newSize, 0);

	/// resize(n, value)
	public void Resize(int newSize, byte value)
	{
		nuint new_size = (nuint)newSize;
		if (new_size > _capacity)
			Reallocate(Math.Max(new_size, _capacity + _capacity / 2));
		if (new_size > _size)
			NativeMemory.Fill(_data + _size, new_size - _size, value);
		_size = new_size;
	}

	/// swap(other)
	public void Swap(ByteBuffer other)
	{
		byte* data = _data;
		_data = other._data;
		other._data = data;
		(_size, other._size) = (other._size, _size);
		(_capacity, other._capacity) = (other._capacity, _capacity);
	}

	private void Reallocate(nuint newCapacity)
	{
		_data = (byte*)NativeMemory.AlignedRealloc(_data, newCapacity, CacheLineSize);
		_capacity = newCapacity;
	}

	/// Align the size to a multiple of inSize, returns the length after alignment
	public size_t Align(size_t size)
	{
		// Assert power of 2
		Assert(size != 0 && (size & (size - 1)) == 0);

		// Calculate new size and resize buffer
		size_t s = (nuint)((_size + size - 1) & ~(size - 1));
		Resize((int)s, 0);

		return s;
	}

	/// Allocate a block of one element and return a reference to it (zeroed, as the source's default construction of unmanaged types)
	public ref Type Allocate<Type>() where Type : unmanaged
	{
		nuint s = _size;
		Resize((int)(s + (nuint)sizeof(Type)));
		return ref *(Type*)(_data + s);
	}

	/// Allocate block of data of inSize elements and return it as a span (zeroed)
	public Span<Type> Allocate<Type>(size_t size) where Type : unmanaged
	{
		nuint s = _size;
		Resize((int)(s + size * (nuint)sizeof(Type)));
		return new Span<Type>(_data + s, (int)size);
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
		Assert(position + (nuint)sizeof(Type) <= _size);
		return ref *(Type*)(_data + position);
	}
}
