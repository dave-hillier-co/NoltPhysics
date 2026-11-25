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
	public BVec16(Vector128<byte> inRHS)
	{
		mValue = inRHS;
	}

	public static implicit operator BVec16(Vector128<byte> v) => new BVec16(v);

	/// <summary>
	/// Create a vector from 16 bytes
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public BVec16(uint8 inB0, uint8 inB1, uint8 inB2, uint8 inB3, uint8 inB4, uint8 inB5, uint8 inB6, uint8 inB7, uint8 inB8, uint8 inB9, uint8 inB10, uint8 inB11, uint8 inB12, uint8 inB13, uint8 inB14, uint8 inB15)
	{
		if (Sse.IsSupported)
		{
			mValue = Vector128.Create(inB0, inB1, inB2, inB3, inB4, inB5, inB6, inB7, inB8, inB9, inB10, inB11, inB12, inB13, inB14, inB15);
		}
		else if (AdvSimd.IsSupported)
		{
			Vector64<byte> v1 = Vector64.Create((uint64)inB0 | ((uint64)inB1 << 8) | ((uint64)inB2 << 16) | ((uint64)inB3 << 24) | ((uint64)inB4 << 32) | ((uint64)inB5 << 40) | ((uint64)inB6 << 48) | ((uint64)inB7 << 56)).AsByte();
			Vector64<byte> v2 = Vector64.Create((uint64)inB8 | ((uint64)inB9 << 8) | ((uint64)inB10 << 16) | ((uint64)inB11 << 24) | ((uint64)inB12 << 32) | ((uint64)inB13 << 40) | ((uint64)inB14 << 48) | ((uint64)inB15 << 56)).AsByte();
			mValue = Vector128.Create(v1, v2);
		}
		else
		{
			mValue = mValue.WithElement(0, inB0);
			mValue = mValue.WithElement(1, inB1);
			mValue = mValue.WithElement(2, inB2);
			mValue = mValue.WithElement(3, inB3);
			mValue = mValue.WithElement(4, inB4);
			mValue = mValue.WithElement(5, inB5);
			mValue = mValue.WithElement(6, inB6);
			mValue = mValue.WithElement(7, inB7);
			mValue = mValue.WithElement(8, inB8);
			mValue = mValue.WithElement(9, inB9);
			mValue = mValue.WithElement(10, inB10);
			mValue = mValue.WithElement(11, inB11);
			mValue = mValue.WithElement(12, inB12);
			mValue = mValue.WithElement(13, inB13);
			mValue = mValue.WithElement(14, inB14);
			mValue = mValue.WithElement(15, inB15);
		}
	}

	/// <summary>
	/// Create a vector from two uint64's
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public BVec16(uint64 inV0, uint64 inV1)
	{
		mValue = mValue.AsUInt64().WithElement(0, inV0).AsByte();
		mValue = mValue.AsUInt64().WithElement(1, inV1).AsByte();
	}

	/// <summary>
	/// Comparison
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool operator ==(BVec16 inLHS, BVec16Arg inV2)
	{
		return sEquals(inLHS, inV2).TestAllTrue();
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool operator !=(BVec16 inLHS, BVec16Arg inV2)
	{
		return !(inLHS == inV2);
	}

	public override readonly bool Equals(object obj) => obj is BVec16 other && this == other;

	public override readonly int GetHashCode() => throw new NotSupportedException();

	/// <summary>
	/// Vector with all zeros
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static BVec16 sZero()
	{
		if (Sse.IsSupported)
		{
			return new BVec16(Vector128<byte>.Zero);
		}
		else if (AdvSimd.IsSupported)
		{
			return new BVec16(AdvSimd.DuplicateToVector128((byte)0));
		}
		else
		{
			return new BVec16(0, 0);
		}
	}

	/// <summary>
	/// Replicate int inV across all components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static BVec16 sReplicate(uint8 inV)
	{
		if (Sse.IsSupported)
		{
			return new BVec16(Vector128.Create(inV));
		}
		else if (AdvSimd.IsSupported)
		{
			return new BVec16(AdvSimd.DuplicateToVector128(inV));
		}
		else
		{
			uint64 v = inV;
			v |= v << 8;
			v |= v << 16;
			v |= v << 32;
			return new BVec16(v, v);
		}
	}

	/// <summary>
	/// Load 16 bytes from memory
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static BVec16 sLoadByte16(ReadOnlySpan<uint8> inV)
	{
		if (Sse.IsSupported)
		{
			return new BVec16(Vector128.Create(inV));
		}
		else if (AdvSimd.IsSupported)
		{
			return new BVec16(Vector128.Create(inV));
		}
		else
		{
			return new BVec16(inV[0], inV[1], inV[2], inV[3], inV[4], inV[5], inV[6], inV[7], inV[8], inV[9], inV[10], inV[11], inV[12], inV[13], inV[14], inV[15]);
		}
	}

	/// <summary>
	/// Equals (component wise), highest bit of each component that is set is considered true
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static BVec16 sEquals(BVec16Arg inV1, BVec16Arg inV2)
	{
		if (Sse.IsSupported)
		{
			return new BVec16(Sse2.CompareEqual(inV1.mValue, inV2.mValue));
		}
		else if (AdvSimd.IsSupported)
		{
			return new BVec16(AdvSimd.CompareEqual(inV1.mValue, inV2.mValue));
		}
		else
		{
			Func<uint64, uint64, uint64> equals = (inV1, inV2) => {
				uint64 r = inV1 ^ ~inV2; // Bits that are equal are 1
				r &= r << 1; // Combine bit 0 through 1
				r &= r << 2; // Combine bit 0 through 3
				r &= r << 4; // Combine bit 0 through 7
				r &= 0x8080808080808080UL; // Keep only the highest bit of each byte
				return r;
			};
			return new BVec16(equals(inV1.mValue.AsUInt64().GetElement(0), inV2.mValue.AsUInt64().GetElement(0)), equals(inV1.mValue.AsUInt64().GetElement(1), inV2.mValue.AsUInt64().GetElement(1)));
		}
	}

	/// <summary>
	/// Logical or (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static BVec16 sOr(BVec16Arg inV1, BVec16Arg inV2)
	{
		if (Sse.IsSupported)
		{
			return new BVec16(Sse2.Or(inV1.mValue, inV2.mValue));
		}
		else if (AdvSimd.IsSupported)
		{
			return new BVec16(AdvSimd.Or(inV1.mValue, inV2.mValue));
		}
		else
		{
			return new BVec16(inV1.mValue.AsUInt64().GetElement(0) | inV2.mValue.AsUInt64().GetElement(0), inV1.mValue.AsUInt64().GetElement(1) | inV2.mValue.AsUInt64().GetElement(1));
		}
	}

	/// <summary>
	/// Logical xor (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static BVec16 sXor(BVec16Arg inV1, BVec16Arg inV2)
	{
		if (Sse.IsSupported)
		{
			return new BVec16(Sse2.Xor(inV1.mValue, inV2.mValue));
		}
		else if (AdvSimd.IsSupported)
		{
			return new BVec16(AdvSimd.Xor(inV1.mValue, inV2.mValue));
		}
		else
		{
			return new BVec16(inV1.mValue.AsUInt64().GetElement(0) ^ inV2.mValue.AsUInt64().GetElement(0), inV1.mValue.AsUInt64().GetElement(1) ^ inV2.mValue.AsUInt64().GetElement(1));
		}
	}

	/// <summary>
	/// Logical and (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static BVec16 sAnd(BVec16Arg inV1, BVec16Arg inV2)
	{
		if (Sse.IsSupported)
		{
			return new BVec16(Sse2.And(inV1.mValue, inV2.mValue));
		}
		else if (AdvSimd.IsSupported)
		{
			return new BVec16(AdvSimd.And(inV1.mValue, inV2.mValue));
		}
		else
		{
			return new BVec16(inV1.mValue.AsUInt64().GetElement(0) & inV2.mValue.AsUInt64().GetElement(0), inV1.mValue.AsUInt64().GetElement(1) & inV2.mValue.AsUInt64().GetElement(1));
		}
	}

	/// <summary>
	/// Logical not (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static BVec16 sNot(BVec16Arg inV1)
	{
		if (Sse.IsSupported)
		{
			return sXor(inV1, sReplicate(0xff));
		}
		else if (AdvSimd.IsSupported)
		{
			return new BVec16(AdvSimd.Not(inV1.mValue));
		}
		else
		{
			return new BVec16(~inV1.mValue.AsUInt64().GetElement(0), ~inV1.mValue.AsUInt64().GetElement(1));
		}
	}

	/// <summary>
	/// Get component by index
	/// </summary>
	public uint8 this[uint inCoordinate]
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		readonly get { JPH.Assert(inCoordinate < 16); return mValue.GetElement((int)inCoordinate); }
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		set { JPH.Assert(inCoordinate < 16); mValue = mValue.WithElement((int)inCoordinate, value); }
	}

	/// <summary>
	/// Test if any of the components are true (true is when highest bit of component is set)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool TestAnyTrue()
	{
		if (Sse.IsSupported)
		{
			return Sse2.MoveMask(mValue) != 0;
		}
		else
		{
			return ((mValue.AsUInt64().GetElement(0) | mValue.AsUInt64().GetElement(1)) & 0x8080808080808080UL) != 0;
		}
	}

	/// <summary>
	/// Test if all components are true (true is when highest bit of component is set)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool TestAllTrue()
	{
		if (Sse.IsSupported)
		{
			return Sse2.MoveMask(mValue) == 0b1111111111111111;
		}
		else
		{
			return ((mValue.AsUInt64().GetElement(0) & mValue.AsUInt64().GetElement(1)) & 0x8080808080808080UL) == 0x8080808080808080UL;
		}
	}

	/// <summary>
	/// Store if mU8[0] is true in bit 0, mU8[1] in bit 1, etc. (true is when highest bit of component is set)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly int GetTrues()
	{
		if (Sse.IsSupported)
		{
			return Sse2.MoveMask(mValue);
		}
		else
		{
			int result = 0;
			for (int i = 0; i < 16; ++i)
				result |= (int)(mValue.GetElement(i) >> 7) << i;
			return result;
		}
	}

	/// <summary>
	/// To String
	/// </summary>
	public override readonly string ToString()
	{
		StringBuilder inStream = new StringBuilder();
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
