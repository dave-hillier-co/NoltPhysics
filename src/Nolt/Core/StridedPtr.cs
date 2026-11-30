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

	private byte* mPtr;											/// Pointer to element
	private readonly int mStride;										/// Stride (number of bytes) between elements

	/// Constructors
	public StridedPtr()
	{
		mPtr = null;
		mStride = 0;
	}

	public StridedPtr(T* ptr)
	{
		mPtr = (byte*)ptr;
		mStride = sizeof(T);
	}

	public StridedPtr(T* ptr, int stride)
	{
		mPtr = (byte*)ptr;
		mStride = stride;
	}

	/// Incrementing / decrementing (postfix forms are derived by C# and return the old value)
	public static StridedPtr<T> operator ++(StridedPtr<T> ptr)
	{
		ptr.mPtr += ptr.mStride;
		return ptr;
	}

	public static StridedPtr<T> operator --(StridedPtr<T> ptr)
	{
		ptr.mPtr -= ptr.mStride;
		return ptr;
	}

	public static StridedPtr<T> operator +(StridedPtr<T> lhs, int offset)
	{
		StridedPtr<T> new_ptr = lhs;
		new_ptr.mPtr += offset * lhs.mStride;
		return new_ptr;
	}

	public static StridedPtr<T> operator -(StridedPtr<T> lhs, int offset)
	{
		StridedPtr<T> new_ptr = lhs;
		new_ptr.mPtr -= offset * lhs.mStride;
		return new_ptr;
	}

	/// Distance between two pointers in elements
	public static int operator -(StridedPtr<T> lhs, StridedPtr<T> rhs)
	{
		Assert(rhs.mStride == lhs.mStride);
		return (int)((lhs.mPtr - rhs.mPtr) / lhs.mStride);
	}

	/// Comparison operators
	public static bool operator ==(StridedPtr<T> lhs, StridedPtr<T> rhs) => lhs.mPtr == rhs.mPtr;
	public static bool operator !=(StridedPtr<T> lhs, StridedPtr<T> rhs) => lhs.mPtr != rhs.mPtr;
	public static bool operator <=(StridedPtr<T> lhs, StridedPtr<T> rhs) => lhs.mPtr <= rhs.mPtr;
	public static bool operator >=(StridedPtr<T> lhs, StridedPtr<T> rhs) => lhs.mPtr >= rhs.mPtr;
	public static bool operator <(StridedPtr<T> lhs, StridedPtr<T> rhs) => lhs.mPtr < rhs.mPtr;
	public static bool operator >(StridedPtr<T> lhs, StridedPtr<T> rhs) => lhs.mPtr > rhs.mPtr;

	public readonly bool Equals(StridedPtr<T> rhs) => mPtr == rhs.mPtr;
	public override readonly bool Equals(object? inRHS) => inRHS is StridedPtr<T> rhs && Equals(rhs);
	public override readonly int GetHashCode() => ((nint)mPtr).GetHashCode();

	/// Access value (operator *)
	public readonly ref T Value => ref *(T*)mPtr;

	/// operator []
	public readonly ref T this[int offset]
	{
		get
		{
			byte* ptr = mPtr + offset * mStride;
			return ref *(T*)ptr;
		}
	}

	/// Explicit conversion
	public readonly T* GetPtr() => (T*)mPtr;

	/// Get stride in bytes
	public readonly int GetStride() => mStride;
}
