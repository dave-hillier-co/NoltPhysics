// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System;
using System.Globalization;
using System.Runtime.CompilerServices;
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.Arm;
using System.Runtime.Intrinsics.X86;
using System.Text;

namespace Nolt;

/// <summary>
/// A vector consisting of 16 bytes
/// </summary>
public struct BVec16
{
	// Underlying vector type
	// using Type = __m128i;
	// using Type = uint8x16_t;
	// using Type = struct { uint64 mData[2]; };

	/// <summary>
	/// Constructor
	/// </summary>
	// BVec16() = default; ///< Intentionally not initialized for performance reasons

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public BVec16(Vector128<byte> rhs)
	{
		mValue = rhs;
	}

	public static implicit operator BVec16(Vector128<byte> v) => new(v);

	/// <summary>
	/// Create a vector from 16 bytes
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public BVec16(uint8 b0, uint8 b1, uint8 b2, uint8 b3, uint8 b4, uint8 b5, uint8 b6, uint8 b7, uint8 b8, uint8 b9, uint8 b10, uint8 b11, uint8 b12, uint8 b13, uint8 b14, uint8 b15)
	{
#if JPH_USE_SSE
		{
			mValue = Vector128.Create(b0, b1, b2, b3, b4, b5, b6, b7, b8, b9, b10, b11, b12, b13, b14, b15);
		}
#elif JPH_USE_NEON
		{
			Vector64<byte> v1 = Vector64.Create((uint64)b0 | ((uint64)b1 << 8) | ((uint64)b2 << 16) | ((uint64)b3 << 24) | ((uint64)b4 << 32) | ((uint64)b5 << 40) | ((uint64)b6 << 48) | ((uint64)b7 << 56)).AsByte();
			Vector64<byte> v2 = Vector64.Create((uint64)b8 | ((uint64)b9 << 8) | ((uint64)b10 << 16) | ((uint64)b11 << 24) | ((uint64)b12 << 32) | ((uint64)b13 << 40) | ((uint64)b14 << 48) | ((uint64)b15 << 56)).AsByte();
			mValue = Vector128.Create(v1, v2);
		}
#else
		{
			mValue = mValue.WithElement(0, b0);
			mValue = mValue.WithElement(1, b1);
			mValue = mValue.WithElement(2, b2);
			mValue = mValue.WithElement(3, b3);
			mValue = mValue.WithElement(4, b4);
			mValue = mValue.WithElement(5, b5);
			mValue = mValue.WithElement(6, b6);
			mValue = mValue.WithElement(7, b7);
			mValue = mValue.WithElement(8, b8);
			mValue = mValue.WithElement(9, b9);
			mValue = mValue.WithElement(10, b10);
			mValue = mValue.WithElement(11, b11);
			mValue = mValue.WithElement(12, b12);
			mValue = mValue.WithElement(13, b13);
			mValue = mValue.WithElement(14, b14);
			mValue = mValue.WithElement(15, b15);
		}
#endif
	}

	/// <summary>
	/// Create a vector from two uint64's
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public BVec16(uint64 v0, uint64 v1)
	{
		mValue = mValue.AsUInt64().WithElement(0, v0).AsByte();
		mValue = mValue.AsUInt64().WithElement(1, v1).AsByte();
	}

	/// <summary>
	/// Comparison
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool operator ==(BVec16 lhs, BVec16Arg v2) => sEquals(lhs, v2).TestAllTrue();

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool operator !=(BVec16 lhs, BVec16Arg v2) => !(lhs == v2);

	public override readonly bool Equals(object obj) => obj is BVec16 other && this == other;

	public override readonly int GetHashCode() => throw new NotSupportedException();

	/// <summary>
	/// Vector with all zeros
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static BVec16 sZero()
	{
#if JPH_USE_SSE
		{
			return new BVec16(Vector128<byte>.Zero);
		}
#elif JPH_USE_NEON
		{
			return new BVec16(AdvSimd.DuplicateToVector128((byte)0));
		}
#else
		{
			return new BVec16(0, 0);
		}
#endif
	}

	/// <summary>
	/// Replicate int inV across all components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static BVec16 sReplicate(uint8 inV)
	{
#if JPH_USE_SSE
		{
			return new BVec16(Vector128.Create(inV));
		}
#elif JPH_USE_NEON
		{
			return new BVec16(AdvSimd.DuplicateToVector128(inV));
		}
#else
		{
			uint64 v = inV;
			v |= v << 8;
			v |= v << 16;
			v |= v << 32;
			return new BVec16(v, v);
		}
#endif
	}

	/// <summary>
	/// Load 16 bytes from memory
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static BVec16 sLoadByte16(ReadOnlySpan<uint8> v)
	{
#if JPH_USE_SSE
		{
			return new BVec16(Vector128.Create(v));
		}
#elif JPH_USE_NEON
		{
			return new BVec16(Vector128.Create(v));
		}
#else
		{
			return new BVec16(v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8], v[9], v[10], v[11], v[12], v[13], v[14], v[15]);
		}
#endif
	}

	/// <summary>
	/// Equals (component wise), highest bit of each component that is set is considered true
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static BVec16 sEquals(BVec16Arg v1, BVec16Arg v2)
	{
#if JPH_USE_SSE
		{
			return new BVec16(Sse2.CompareEqual(v1.mValue, v2.mValue));
		}
#elif JPH_USE_NEON
		{
			return new BVec16(AdvSimd.CompareEqual(v1.mValue, v2.mValue));
		}
#else
		{
			Func<uint64, uint64, uint64> equals = (v1, v2) => {
				uint64 r = v1 ^ ~v2; // Bits that are equal are 1
				r &= r << 1; // Combine bit 0 through 1
				r &= r << 2; // Combine bit 0 through 3
				r &= r << 4; // Combine bit 0 through 7
				r &= 0x8080808080808080UL; // Keep only the highest bit of each byte
				return r;
			};
			return new BVec16(equals(v1.mValue.AsUInt64().GetElement(0), v2.mValue.AsUInt64().GetElement(0)), equals(v1.mValue.AsUInt64().GetElement(1), v2.mValue.AsUInt64().GetElement(1)));
		}
#endif
	}

	/// <summary>
	/// Logical or (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static BVec16 sOr(BVec16Arg v1, BVec16Arg v2)
	{
#if JPH_USE_SSE
		{
			return new BVec16(Sse2.Or(v1.mValue, v2.mValue));
		}
#elif JPH_USE_NEON
		{
			return new BVec16(AdvSimd.Or(v1.mValue, v2.mValue));
		}
#else
		{
			return new BVec16(v1.mValue.AsUInt64().GetElement(0) | v2.mValue.AsUInt64().GetElement(0), v1.mValue.AsUInt64().GetElement(1) | v2.mValue.AsUInt64().GetElement(1));
		}
#endif
	}

	/// <summary>
	/// Logical xor (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static BVec16 sXor(BVec16Arg v1, BVec16Arg v2)
	{
#if JPH_USE_SSE
		{
			return new BVec16(Sse2.Xor(v1.mValue, v2.mValue));
		}
#elif JPH_USE_NEON
		{
			return new BVec16(AdvSimd.Xor(v1.mValue, v2.mValue));
		}
#else
		{
			return new BVec16(v1.mValue.AsUInt64().GetElement(0) ^ v2.mValue.AsUInt64().GetElement(0), v1.mValue.AsUInt64().GetElement(1) ^ v2.mValue.AsUInt64().GetElement(1));
		}
#endif
	}

	/// <summary>
	/// Logical and (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static BVec16 sAnd(BVec16Arg v1, BVec16Arg v2)
	{
#if JPH_USE_SSE
		{
			return new BVec16(Sse2.And(v1.mValue, v2.mValue));
		}
#elif JPH_USE_NEON
		{
			return new BVec16(AdvSimd.And(v1.mValue, v2.mValue));
		}
#else
		{
			return new BVec16(v1.mValue.AsUInt64().GetElement(0) & v2.mValue.AsUInt64().GetElement(0), v1.mValue.AsUInt64().GetElement(1) & v2.mValue.AsUInt64().GetElement(1));
		}
#endif
	}

	/// <summary>
	/// Logical not (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static BVec16 sNot(BVec16Arg v1)
	{
#if JPH_USE_SSE
		{
			return sXor(v1, sReplicate(0xff));
		}
#elif JPH_USE_NEON
		{
			return new BVec16(AdvSimd.Not(v1.mValue));
		}
#else
		{
			return new BVec16(~v1.mValue.AsUInt64().GetElement(0), ~v1.mValue.AsUInt64().GetElement(1));
		}
#endif
	}

	/// <summary>
	/// Get component by index
	/// </summary>
	public uint8 this[uint coordinate]
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		readonly get { JPH.Assert(coordinate < 16); return mValue.GetElement((int)coordinate); }
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		set { JPH.Assert(coordinate < 16); mValue = mValue.WithElement((int)coordinate, value); }
	}

	/// <summary>
	/// Test if any of the components are true (true is when highest bit of component is set)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool TestAnyTrue()
	{
#if JPH_USE_SSE
		{
			return Sse2.MoveMask(mValue) != 0;
		}
#else
		{
			return ((mValue.AsUInt64().GetElement(0) | mValue.AsUInt64().GetElement(1)) & 0x8080808080808080UL) != 0;
		}
#endif
	}

	/// <summary>
	/// Test if all components are true (true is when highest bit of component is set)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool TestAllTrue()
	{
#if JPH_USE_SSE
		{
			return Sse2.MoveMask(mValue) == 0b1111111111111111;
		}
#else
		{
			return ((mValue.AsUInt64().GetElement(0) & mValue.AsUInt64().GetElement(1)) & 0x8080808080808080UL) == 0x8080808080808080UL;
		}
#endif
	}

	/// <summary>
	/// Store if mU8[0] is true in bit 0, mU8[1] in bit 1, etc. (true is when highest bit of component is set)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly int GetTrues()
	{
#if JPH_USE_SSE
		{
			return Sse2.MoveMask(mValue);
		}
#else
		{
			int result = 0;
			for (int i = 0; i < 16; ++i)
				result |= (int)(mValue.GetElement(i) >> 7) << i;
			return result;
		}
#endif
	}

	/// <summary>
	/// To String
	/// </summary>
	public override readonly string ToString()
	{
		StringBuilder inStream = new();
		inStream.Append(((uint)this[0]).ToString(CultureInfo.InvariantCulture)).Append(", ").Append(((uint)this[1]).ToString(CultureInfo.InvariantCulture)).Append(", ").Append(((uint)this[2]).ToString(CultureInfo.InvariantCulture)).Append(", ").Append(((uint)this[3]).ToString(CultureInfo.InvariantCulture)).Append(", ")
			.Append(((uint)this[4]).ToString(CultureInfo.InvariantCulture)).Append(", ").Append(((uint)this[5]).ToString(CultureInfo.InvariantCulture)).Append(", ").Append(((uint)this[6]).ToString(CultureInfo.InvariantCulture)).Append(", ").Append(((uint)this[7]).ToString(CultureInfo.InvariantCulture)).Append(", ")
			.Append(((uint)this[8]).ToString(CultureInfo.InvariantCulture)).Append(", ").Append(((uint)this[9]).ToString(CultureInfo.InvariantCulture)).Append(", ").Append(((uint)this[10]).ToString(CultureInfo.InvariantCulture)).Append(", ").Append(((uint)this[11]).ToString(CultureInfo.InvariantCulture)).Append(", ")
			.Append(((uint)this[12]).ToString(CultureInfo.InvariantCulture)).Append(", ").Append(((uint)this[13]).ToString(CultureInfo.InvariantCulture)).Append(", ").Append(((uint)this[14]).ToString(CultureInfo.InvariantCulture)).Append(", ").Append(((uint)this[15]).ToString(CultureInfo.InvariantCulture));
		return inStream.ToString();
	}

	// Union of mValue, mU8[16] and mU64[2]: stored as mValue, mU8[i] and mU64[i] are accessed through it
	public Vector128<byte> mValue;
}

// static_assert(std::is_trivially_default_constructible<BVec16>() && std::is_trivially_copyable<BVec16>(), "Is supposed to be a trivial type!");
