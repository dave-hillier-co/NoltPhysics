// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System;

namespace Nolt;

// Hand-written unit. The holders (CollideSoftBodyVertexIterator) are classes, so this cannot be a ref struct over a
// span: it is a struct over a raw byte pointer. The memory it points into must stay pinned (fixed, or a pinned
// GCHandle) for as long as the pointer is used; stride 0 points at a single local. `const T` is `T`.
// The source's operator * is the Value property (a ref), operator -> is GetPtr() or Value.Member, and
// operator [] is the indexer.

/// A strided pointer behaves exactly like a normal pointer except that the
/// elements that the pointer points to can be part of a larger structure.
/// The stride gives the number of bytes from one element to the next.
public unsafe struct StridedPtr<T> : IEquatable<StridedPtr<T>> where T : unmanaged
{
	// using value_type = T;

	private byte* _ptr;											/// Pointer to element
	private readonly int _stride;										/// Stride (number of bytes) between elements

	/// Constructors
	public StridedPtr()
	{
		_ptr = null;
		_stride = 0;
	}

	public StridedPtr(T* ptr)
	{
		_ptr = (byte*)ptr;
		_stride = sizeof(T);
	}

	public StridedPtr(T* ptr, int stride)
	{
		_ptr = (byte*)ptr;
		_stride = stride;
	}

	/// Incrementing / decrementing (postfix forms are derived by C# and return the old value)
	public static StridedPtr<T> operator ++(StridedPtr<T> ptr)
	{
		ptr._ptr += ptr._stride;
		return ptr;
	}

	public static StridedPtr<T> operator --(StridedPtr<T> ptr)
	{
		ptr._ptr -= ptr._stride;
		return ptr;
	}

	public static StridedPtr<T> operator +(StridedPtr<T> lhs, int offset)
	{
		StridedPtr<T> newPtr = lhs;
		newPtr._ptr += offset * lhs._stride;
		return newPtr;
	}

	public static StridedPtr<T> operator -(StridedPtr<T> lhs, int offset)
	{
		StridedPtr<T> newPtr = lhs;
		newPtr._ptr -= offset * lhs._stride;
		return newPtr;
	}

	/// Distance between two pointers in elements
	public static int operator -(StridedPtr<T> lhs, StridedPtr<T> rhs)
	{
		Assert(rhs._stride == lhs._stride);
		return (int)((lhs._ptr - rhs._ptr) / lhs._stride);
	}

	/// Comparison operators
	public static bool operator ==(StridedPtr<T> lhs, StridedPtr<T> rhs) => lhs._ptr == rhs._ptr;
	public static bool operator !=(StridedPtr<T> lhs, StridedPtr<T> rhs) => lhs._ptr != rhs._ptr;
	public static bool operator <=(StridedPtr<T> lhs, StridedPtr<T> rhs) => lhs._ptr <= rhs._ptr;
	public static bool operator >=(StridedPtr<T> lhs, StridedPtr<T> rhs) => lhs._ptr >= rhs._ptr;
	public static bool operator <(StridedPtr<T> lhs, StridedPtr<T> rhs) => lhs._ptr < rhs._ptr;
	public static bool operator >(StridedPtr<T> lhs, StridedPtr<T> rhs) => lhs._ptr > rhs._ptr;

	public readonly bool Equals(StridedPtr<T> rhs) => _ptr == rhs._ptr;
	public override readonly bool Equals(object? inRHS) => inRHS is StridedPtr<T> rhs && Equals(rhs);
	public override readonly int GetHashCode() => ((nint)_ptr).GetHashCode();

	/// Access value (operator *)
	public readonly ref T Value => ref *(T*)_ptr;

	/// operator []
	public readonly ref T this[int offset]
	{
		get
		{
			byte* ptr = _ptr + offset * _stride;
			return ref *(T*)ptr;
		}
	}

	/// Explicit conversion
	public readonly T* GetPtr() => (T*)_ptr;

	/// Get stride in bytes
	public readonly int GetStride() => _stride;
}
