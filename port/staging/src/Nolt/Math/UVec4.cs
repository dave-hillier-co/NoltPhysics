// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Diagnostics.CodeAnalysis;
using System.Globalization;
using System.IO;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.Arm;
using System.Runtime.Intrinsics.X86;

namespace Nolt;

public struct UVec4
{
	// Underlying vector type
	// using Type = __m128i;
	// using Type = uint32x4_t;
	// using Type = struct { uint32 mData[4]; };

	/// <summary>
	/// Constructor
	/// </summary>
	// UVec4() = default; ///< Intentionally not initialized for performance reasons
	// UVec4(const UVec4 &inRHS) = default;
	// UVec4 &operator = (const UVec4 &inRHS) = default;
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public UVec4(Vector128<uint> inRHS)
	{
		mValue = inRHS;
	}

	public static implicit operator UVec4(Vector128<uint> v) => new UVec4(v);

	/// <summary>
	/// Create a vector from 4 integer components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public UVec4(uint32 inX, uint32 inY, uint32 inZ, uint32 inW)
	{
		if (Sse.IsSupported)
		{
			mValue = Vector128.Create((int)inX, (int)inY, (int)inZ, (int)inW).AsUInt32();
		}
		else if (AdvSimd.IsSupported)
		{
			Vector64<uint> xy = Vector64.Create(inX, inY);
			Vector64<uint> zw = Vector64.Create(inZ, inW);
			mValue = Vector128.Create(xy, zw);
		}
		else
		{
			mValue = mValue.WithElement(0, inX);
			mValue = mValue.WithElement(1, inY);
			mValue = mValue.WithElement(2, inZ);
			mValue = mValue.WithElement(3, inW);
		}
	}

	/// <summary>
	/// Comparison
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool operator ==(UVec4 inLHS, UVec4Arg inV2)
	{
		return sEquals(inLHS, inV2).TestAllTrue();
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool operator !=(UVec4 inLHS, UVec4Arg inV2)
	{
		return !(inLHS == inV2);
	}

	public override bool Equals(object obj)
	{
		return obj is UVec4 other && this == other;
	}

	public override int GetHashCode()
	{
		throw new NotSupportedException();
	}

	/// <summary>
	/// Swizzle the elements in inV
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly UVec4 Swizzle(uint32 SwizzleX, uint32 SwizzleY, uint32 SwizzleZ, uint32 SwizzleW)
	{
		// static_assert(SwizzleX <= 3, "SwizzleX template parameter out of range");
		// static_assert(SwizzleY <= 3, "SwizzleY template parameter out of range");
		// static_assert(SwizzleZ <= 3, "SwizzleZ template parameter out of range");
		// static_assert(SwizzleW <= 3, "SwizzleW template parameter out of range");

		if (Sse.IsSupported)
		{
			return Sse2.Shuffle(mValue, (byte)((SwizzleW << 6) | (SwizzleZ << 4) | (SwizzleY << 2) | SwizzleX));
		}
		else if (AdvSimd.IsSupported)
		{
			// PORT-TODO(intrinsic): JPH_NEON_SHUFFLE_U32x4 has no lookup entry; scalar branch arithmetic used
			return new UVec4(mValue.GetElement((int)SwizzleX), mValue.GetElement((int)SwizzleY), mValue.GetElement((int)SwizzleZ), mValue.GetElement((int)SwizzleW));
		}
		else
		{
			return new UVec4(mValue.GetElement((int)SwizzleX), mValue.GetElement((int)SwizzleY), mValue.GetElement((int)SwizzleZ), mValue.GetElement((int)SwizzleW));
		}
	}

	/// <summary>
	/// Vector with all zeros
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 sZero()
	{
		if (Sse.IsSupported)
		{
			return Vector128<uint>.Zero;
		}
		else if (AdvSimd.IsSupported)
		{
			return AdvSimd.DuplicateToVector128(0u);
		}
		else
		{
			return new UVec4(0, 0, 0, 0);
		}
	}

	/// <summary>
	/// Replicate int inV across all components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 sReplicate(uint32 inV)
	{
		if (Sse.IsSupported)
		{
			return Vector128.Create((int)inV).AsUInt32();
		}
		else if (AdvSimd.IsSupported)
		{
			return AdvSimd.DuplicateToVector128(inV);
		}
		else
		{
			return new UVec4(inV, inV, inV, inV);
		}
	}

	/// <summary>
	/// Load 1 int from memory and place it in the X component, zeros Y, Z and W
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 sLoadInt(in uint32 inV)
	{
		if (Sse.IsSupported)
		{
			// PORT-TODO(cast): reinterpret_cast<const float*>(inV) passed to _mm_load_ss; scalar branch arithmetic used
			return new UVec4(inV, 0, 0, 0);
		}
		else if (AdvSimd.IsSupported)
		{
			return AdvSimd.Insert(AdvSimd.DuplicateToVector128(0u), 0, inV);
		}
		else
		{
			return new UVec4(inV, 0, 0, 0);
		}
	}

	/// <summary>
	/// Load 4 ints from memory
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 sLoadInt4(ReadOnlySpan<uint32> inV)
	{
		if (Sse.IsSupported)
		{
			// PORT-TODO(cast): reinterpret_cast<const __m128i *>(inV) passed to _mm_loadu_si128; scalar branch arithmetic used
			return new UVec4(inV[0], inV[1], inV[2], inV[3]);
		}
		else if (AdvSimd.IsSupported)
		{
			// PORT-TODO(intrinsic): vld1q_u32 takes a pointer; scalar branch arithmetic used
			return new UVec4(inV[0], inV[1], inV[2], inV[3]);
		}
		else
		{
			return new UVec4(inV[0], inV[1], inV[2], inV[3]);
		}
	}

	/// <summary>
	/// Load 4 ints from memory, aligned to 16 bytes
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 sLoadInt4Aligned(ReadOnlySpan<uint32> inV)
	{
		if (Sse.IsSupported)
		{
			// PORT-TODO(cast): reinterpret_cast<const __m128i *>(inV) passed to _mm_load_si128; scalar branch arithmetic used
			return new UVec4(inV[0], inV[1], inV[2], inV[3]);
		}
		else if (AdvSimd.IsSupported)
		{
			// PORT-TODO(intrinsic): vld1q_u32 takes a pointer; scalar branch arithmetic used
			return new UVec4(inV[0], inV[1], inV[2], inV[3]); // ARM doesn't make distinction between aligned or not
		}
		else
		{
			return new UVec4(inV[0], inV[1], inV[2], inV[3]);
		}
	}

	/// <summary>
	/// Gather 4 ints from memory at inBase + inOffsets[i] * Scale
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 sGatherInt4(ReadOnlySpan<uint32> inBase, UVec4Arg inOffsets, int Scale)
	{
		if (Avx2.IsSupported)
		{
			// PORT-TODO(intrinsic): _mm_i32gather_epi32 takes a pointer; scalar branch arithmetic used
			// PORT-TODO(cast): reinterpret_cast<const uint8 *> and reinterpret_cast<const uint32 *>
			ReadOnlySpan<uint8> @base = MemoryMarshal.AsBytes(inBase);
			uint32 x = MemoryMarshal.Read<uint32>(@base.Slice((int)(inOffsets.GetX() * (uint32)Scale)));
			uint32 y = MemoryMarshal.Read<uint32>(@base.Slice((int)(inOffsets.GetY() * (uint32)Scale)));
			uint32 z = MemoryMarshal.Read<uint32>(@base.Slice((int)(inOffsets.GetZ() * (uint32)Scale)));
			uint32 w = MemoryMarshal.Read<uint32>(@base.Slice((int)(inOffsets.GetW() * (uint32)Scale)));
			return new UVec4(x, y, z, w);
		}
		else
		{
			// PORT-TODO(cast): reinterpret_cast<const uint8 *> and reinterpret_cast<const uint32 *>
			ReadOnlySpan<uint8> @base = MemoryMarshal.AsBytes(inBase);
			uint32 x = MemoryMarshal.Read<uint32>(@base.Slice((int)(inOffsets.GetX() * (uint32)Scale)));
			uint32 y = MemoryMarshal.Read<uint32>(@base.Slice((int)(inOffsets.GetY() * (uint32)Scale)));
			uint32 z = MemoryMarshal.Read<uint32>(@base.Slice((int)(inOffsets.GetZ() * (uint32)Scale)));
			uint32 w = MemoryMarshal.Read<uint32>(@base.Slice((int)(inOffsets.GetW() * (uint32)Scale)));
			return new UVec4(x, y, z, w);
		}
	}

	/// <summary>
	/// Return the minimum value of each of the components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 sMin(UVec4Arg inV1, UVec4Arg inV2)
	{
		if (Sse41.IsSupported)
		{
			return Sse41.Min(inV1.mValue, inV2.mValue);
		}
		else if (AdvSimd.IsSupported)
		{
			return AdvSimd.Min(inV1.mValue, inV2.mValue);
		}
		else
		{
			UVec4 result = new UVec4();
			for (int i = 0; i < 4; i++)
				result.mValue = result.mValue.WithElement(i, min(inV1.mValue.GetElement(i), inV2.mValue.GetElement(i)));
			return result;
		}
	}

	/// <summary>
	/// Return the maximum of each of the components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 sMax(UVec4Arg inV1, UVec4Arg inV2)
	{
		if (Sse41.IsSupported)
		{
			return Sse41.Max(inV1.mValue, inV2.mValue);
		}
		else if (AdvSimd.IsSupported)
		{
			return AdvSimd.Max(inV1.mValue, inV2.mValue);
		}
		else
		{
			UVec4 result = new UVec4();
			for (int i = 0; i < 4; i++)
				result.mValue = result.mValue.WithElement(i, max(inV1.mValue.GetElement(i), inV2.mValue.GetElement(i)));
			return result;
		}
	}

	/// <summary>
	/// Equals (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 sEquals(UVec4Arg inV1, UVec4Arg inV2)
	{
		if (Sse.IsSupported)
		{
			return Sse2.CompareEqual(inV1.mValue, inV2.mValue);
		}
		else if (AdvSimd.IsSupported)
		{
			return AdvSimd.CompareEqual(inV1.mValue, inV2.mValue);
		}
		else
		{
			return new UVec4(inV1.mValue.GetElement(0) == inV2.mValue.GetElement(0)? 0xffffffffu : 0,
							 inV1.mValue.GetElement(1) == inV2.mValue.GetElement(1)? 0xffffffffu : 0,
							 inV1.mValue.GetElement(2) == inV2.mValue.GetElement(2)? 0xffffffffu : 0,
							 inV1.mValue.GetElement(3) == inV2.mValue.GetElement(3)? 0xffffffffu : 0);
		}
	}

	/// <summary>
	/// Component wise select, returns inNotSet when highest bit of inControl = 0 and inSet when highest bit of inControl = 1
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 sSelect(UVec4Arg inNotSet, UVec4Arg inSet, UVec4Arg inControl)
	{
		if (Sse41.IsSupported) // _mm_blendv_ps has problems on FireFox
		{
			return Sse41.BlendVariable(inNotSet.mValue.AsSingle(), inSet.mValue.AsSingle(), inControl.mValue.AsSingle()).AsUInt32();
		}
		else if (Sse.IsSupported)
		{
			Vector128<float> is_set = Sse2.ShiftRightArithmetic(inControl.mValue.AsInt32(), 31).AsSingle();
			return Sse.Or(Sse.And(is_set, inSet.mValue.AsSingle()), Sse.AndNot(is_set, inNotSet.mValue.AsSingle())).AsUInt32();
		}
		else if (AdvSimd.IsSupported)
		{
			return AdvSimd.BitwiseSelect(AdvSimd.ShiftRightArithmetic(inControl.mValue.AsInt32(), 31).AsUInt32(), inSet.mValue, inNotSet.mValue);
		}
		else
		{
			UVec4 result = new UVec4();
			for (int i = 0; i < 4; i++)
				result.mValue = result.mValue.WithElement(i, (inControl.mValue.GetElement(i) & 0x80000000u) != 0 ? inSet.mValue.GetElement(i) : inNotSet.mValue.GetElement(i));
			return result;
		}
	}

	/// <summary>
	/// Logical or (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 sOr(UVec4Arg inV1, UVec4Arg inV2)
	{
		if (Sse.IsSupported)
		{
			return Sse2.Or(inV1.mValue, inV2.mValue);
		}
		else if (AdvSimd.IsSupported)
		{
			return AdvSimd.Or(inV1.mValue, inV2.mValue);
		}
		else
		{
			return new UVec4(inV1.mValue.GetElement(0) | inV2.mValue.GetElement(0),
							 inV1.mValue.GetElement(1) | inV2.mValue.GetElement(1),
							 inV1.mValue.GetElement(2) | inV2.mValue.GetElement(2),
							 inV1.mValue.GetElement(3) | inV2.mValue.GetElement(3));
		}
	}

	/// <summary>
	/// Logical xor (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 sXor(UVec4Arg inV1, UVec4Arg inV2)
	{
		if (Sse.IsSupported)
		{
			return Sse2.Xor(inV1.mValue, inV2.mValue);
		}
		else if (AdvSimd.IsSupported)
		{
			return AdvSimd.Xor(inV1.mValue, inV2.mValue);
		}
		else
		{
			return new UVec4(inV1.mValue.GetElement(0) ^ inV2.mValue.GetElement(0),
							 inV1.mValue.GetElement(1) ^ inV2.mValue.GetElement(1),
							 inV1.mValue.GetElement(2) ^ inV2.mValue.GetElement(2),
							 inV1.mValue.GetElement(3) ^ inV2.mValue.GetElement(3));
		}
	}

	/// <summary>
	/// Logical and (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 sAnd(UVec4Arg inV1, UVec4Arg inV2)
	{
		if (Sse.IsSupported)
		{
			return Sse2.And(inV1.mValue, inV2.mValue);
		}
		else if (AdvSimd.IsSupported)
		{
			return AdvSimd.And(inV1.mValue, inV2.mValue);
		}
		else
		{
			return new UVec4(inV1.mValue.GetElement(0) & inV2.mValue.GetElement(0),
							 inV1.mValue.GetElement(1) & inV2.mValue.GetElement(1),
							 inV1.mValue.GetElement(2) & inV2.mValue.GetElement(2),
							 inV1.mValue.GetElement(3) & inV2.mValue.GetElement(3));
		}
	}

	/// <summary>
	/// Logical not (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 sNot(UVec4Arg inV1)
	{
		if (Avx512F.VL.IsSupported && Avx512DQ.VL.IsSupported)
		{
			return Avx512F.VL.TernaryLogic(inV1.mValue, inV1.mValue, inV1.mValue, 0b01010101);
		}
		else if (Sse.IsSupported)
		{
			return sXor(inV1, sReplicate(0xffffffff));
		}
		else if (AdvSimd.IsSupported)
		{
			return AdvSimd.Not(inV1.mValue);
		}
		else
		{
			return new UVec4(~inV1.mValue.GetElement(0), ~inV1.mValue.GetElement(1), ~inV1.mValue.GetElement(2), ~inV1.mValue.GetElement(3));
		}
	}

	/// <summary>
	/// Sorts the elements in inIndex so that the values that correspond to trues in inValue are the first elements.
	/// The remaining elements will be set to inValue.w.
	/// I.e. if inValue = (true, false, true, false) and inIndex = (1, 2, 3, 4) the function returns (1, 3, 4, 4).
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 sSort4True(UVec4Arg inValue, UVec4Arg inIndex)
	{
		// If inValue.z is false then shift W to Z
		UVec4 v = UVec4.sSelect(inIndex.Swizzle(SWIZZLE_X, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_W), inIndex, inValue.SplatZ());

		// If inValue.y is false then shift Z and further to Y and further
		v = UVec4.sSelect(v.Swizzle(SWIZZLE_X, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_W), v, inValue.SplatY());

		// If inValue.x is false then shift X and further to Y and further
		v = UVec4.sSelect(v.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_W), v, inValue.SplatX());

		return v;
	}

	/// <summary>
	/// Get individual components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly uint32 GetX()
	{
		if (Sse.IsSupported)
		{
			return (uint32)Sse2.ConvertToInt32(mValue.AsInt32());
		}
		else if (AdvSimd.IsSupported)
		{
			return AdvSimd.Extract(mValue, 0);
		}
		else
		{
			return mValue.GetElement(0);
		}
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly uint32 GetY()
	{
		if (Sse.IsSupported)
		{
			return mValue.GetElement(1);
		}
		else if (AdvSimd.IsSupported)
		{
			return AdvSimd.Extract(mValue, 1);
		}
		else
		{
			return mValue.GetElement(1);
		}
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly uint32 GetZ()
	{
		if (Sse.IsSupported)
		{
			return mValue.GetElement(2);
		}
		else if (AdvSimd.IsSupported)
		{
			return AdvSimd.Extract(mValue, 2);
		}
		else
		{
			return mValue.GetElement(2);
		}
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly uint32 GetW()
	{
		if (Sse.IsSupported)
		{
			return mValue.GetElement(3);
		}
		else if (AdvSimd.IsSupported)
		{
			return AdvSimd.Extract(mValue, 3);
		}
		else
		{
			return mValue.GetElement(3);
		}
	}

	/// <summary>
	/// Set individual components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetX(uint32 inX)
	{
		mValue = mValue.WithElement(0, inX);
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetY(uint32 inY)
	{
		mValue = mValue.WithElement(1, inY);
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetZ(uint32 inZ)
	{
		mValue = mValue.WithElement(2, inZ);
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetW(uint32 inW)
	{
		mValue = mValue.WithElement(3, inW);
	}

	/// <summary>
	/// Get component by index
	/// </summary>
	// PORT-TODO(other): the const and non-const operator [] have the same signature in C#; only the ref-returning one is declared
	// public readonly uint32 this[uint inCoordinate] { get { JPH.Assert(inCoordinate < 4); return mU32[inCoordinate]; } }
	[UnscopedRef]
	public ref uint32 this[uint inCoordinate]
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		get
		{
			JPH.Assert(inCoordinate < 4);
			return ref Unsafe.Add(ref Unsafe.As<Vector128<uint>, uint32>(ref mValue), (int)inCoordinate);
		}
	}

	/// <summary>
	/// Component wise multiplication of two integer vectors (stores low 32 bits of result only)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 operator *(UVec4 inLHS, UVec4Arg inV2)
	{
		if (Sse41.IsSupported)
		{
			return Sse41.MultiplyLow(inLHS.mValue, inV2.mValue);
		}
		else if (AdvSimd.IsSupported)
		{
			return AdvSimd.Multiply(inLHS.mValue, inV2.mValue);
		}
		else
		{
			UVec4 result = new UVec4();
			for (int i = 0; i < 4; i++)
				result.mValue = result.mValue.WithElement(i, inLHS.mValue.GetElement(i) * inV2.mValue.GetElement(i));
			return result;
		}
	}

	/// <summary>
	/// Add two integer vectors (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 operator +(UVec4 inLHS, UVec4Arg inV2)
	{
		if (Sse.IsSupported)
		{
			return Sse2.Add(inLHS.mValue, inV2.mValue);
		}
		else if (AdvSimd.IsSupported)
		{
			return AdvSimd.Add(inLHS.mValue, inV2.mValue);
		}
		else
		{
			return new UVec4(inLHS.mValue.GetElement(0) + inV2.mValue.GetElement(0),
							 inLHS.mValue.GetElement(1) + inV2.mValue.GetElement(1),
							 inLHS.mValue.GetElement(2) + inV2.mValue.GetElement(2),
							 inLHS.mValue.GetElement(3) + inV2.mValue.GetElement(3));
		}
	}

	/// <summary>
	/// Add two integer vectors (component wise)
	/// </summary>
	// operator += is not declared; C# derives it from operator +

	/// <summary>
	/// Subtract two integer vectors (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 operator -(UVec4 inLHS, UVec4Arg inV2)
	{
		if (Sse.IsSupported)
		{
			return Sse2.Subtract(inLHS.mValue, inV2.mValue);
		}
		else if (AdvSimd.IsSupported)
		{
			return AdvSimd.Subtract(inLHS.mValue, inV2.mValue);
		}
		else
		{
			return new UVec4(inLHS.mValue.GetElement(0) - inV2.mValue.GetElement(0),
							 inLHS.mValue.GetElement(1) - inV2.mValue.GetElement(1),
							 inLHS.mValue.GetElement(2) - inV2.mValue.GetElement(2),
							 inLHS.mValue.GetElement(3) - inV2.mValue.GetElement(3));
		}
	}

	/// <summary>
	/// Subtract two integer vectors (component wise)
	/// </summary>
	// operator -= is not declared; C# derives it from operator -

	/// <summary>
	/// Replicate the X component to all components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly UVec4 SplatX()
	{
		if (Sse.IsSupported)
		{
			return Sse2.Shuffle(mValue, (byte)((0 << 6) | (0 << 4) | (0 << 2) | 0));
		}
		else if (AdvSimd.IsSupported)
		{
			return AdvSimd.DuplicateSelectedScalarToVector128(mValue, 0);
		}
		else
		{
			return new UVec4(mValue.GetElement(0), mValue.GetElement(0), mValue.GetElement(0), mValue.GetElement(0));
		}
	}

	/// <summary>
	/// Replicate the Y component to all components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly UVec4 SplatY()
	{
		if (Sse.IsSupported)
		{
			return Sse2.Shuffle(mValue, (byte)((1 << 6) | (1 << 4) | (1 << 2) | 1));
		}
		else if (AdvSimd.IsSupported)
		{
			return AdvSimd.DuplicateSelectedScalarToVector128(mValue, 1);
		}
		else
		{
			return new UVec4(mValue.GetElement(1), mValue.GetElement(1), mValue.GetElement(1), mValue.GetElement(1));
		}
	}

	/// <summary>
	/// Replicate the Z component to all components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly UVec4 SplatZ()
	{
		if (Sse.IsSupported)
		{
			return Sse2.Shuffle(mValue, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2));
		}
		else if (AdvSimd.IsSupported)
		{
			return AdvSimd.DuplicateSelectedScalarToVector128(mValue, 2);
		}
		else
		{
			return new UVec4(mValue.GetElement(2), mValue.GetElement(2), mValue.GetElement(2), mValue.GetElement(2));
		}
	}

	/// <summary>
	/// Replicate the W component to all components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly UVec4 SplatW()
	{
		if (Sse.IsSupported)
		{
			return Sse2.Shuffle(mValue, (byte)((3 << 6) | (3 << 4) | (3 << 2) | 3));
		}
		else if (AdvSimd.IsSupported)
		{
			return AdvSimd.DuplicateSelectedScalarToVector128(mValue, 3);
		}
		else
		{
			return new UVec4(mValue.GetElement(3), mValue.GetElement(3), mValue.GetElement(3), mValue.GetElement(3));
		}
	}

	/// <summary>
	/// Convert each component from an int to a float
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec4 ToFloat()
	{
		if (Sse.IsSupported)
		{
			return Sse2.ConvertToVector128Single(mValue.AsInt32());
		}
		else if (AdvSimd.IsSupported)
		{
			return AdvSimd.ConvertToSingle(mValue);
		}
		else
		{
			return new Vec4((float)mValue.GetElement(0), (float)mValue.GetElement(1), (float)mValue.GetElement(2), (float)mValue.GetElement(3));
		}
	}

	/// <summary>
	/// Reinterpret UVec4 as a Vec4 (doesn't change the bits)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec4 ReinterpretAsFloat()
	{
		if (Sse.IsSupported)
		{
			return new Vec4(mValue.AsSingle());
		}
		else if (AdvSimd.IsSupported)
		{
			return mValue.AsSingle();
		}
		else
		{
			// PORT-TODO(cast): reinterpret_cast<const Vec4 *>(this)
			return new Vec4(BitConverter.UInt32BitsToSingle(mValue.GetElement(0)), BitConverter.UInt32BitsToSingle(mValue.GetElement(1)), BitConverter.UInt32BitsToSingle(mValue.GetElement(2)), BitConverter.UInt32BitsToSingle(mValue.GetElement(3)));
		}
	}

	/// <summary>
	/// Dot product, returns the dot product in X, Y, Z and W components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly UVec4 DotV(UVec4Arg inV2)
	{
		if (Sse41.IsSupported)
		{
			Vector128<uint> mul = Sse41.MultiplyLow(mValue, inV2.mValue);
			Vector128<uint> sum = Sse2.Add(mul, Sse2.Shuffle(mul, (byte)((2 << 6) | (3 << 4) | (0 << 2) | 1)));
			return Sse2.Add(sum, Sse2.Shuffle(sum, (byte)((1 << 6) | (0 << 4) | (3 << 2) | 2)));
		}
		else if (AdvSimd.IsSupported)
		{
			Vector128<uint> mul = AdvSimd.Multiply(mValue, inV2.mValue);
			return AdvSimd.DuplicateToVector128(AdvSimd.Arm64.AddAcross(mul).ToScalar());
		}
		else
		{
			return UVec4.sReplicate(mValue.GetElement(0) * inV2.mValue.GetElement(0) + mValue.GetElement(1) * inV2.mValue.GetElement(1) + mValue.GetElement(2) * inV2.mValue.GetElement(2) + mValue.GetElement(3) * inV2.mValue.GetElement(3));
		}
	}

	/// <summary>
	/// Dot product
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly uint32 Dot(UVec4Arg inV2)
	{
		if (Sse41.IsSupported)
		{
			Vector128<uint> mul = Sse41.MultiplyLow(mValue, inV2.mValue);
			Vector128<uint> sum = Sse2.Add(mul, Sse2.Shuffle(mul, (byte)((2 << 6) | (3 << 4) | (0 << 2) | 1)));
			return (uint32)Sse2.ConvertToInt32(Sse2.Add(sum, Sse2.Shuffle(sum, (byte)((1 << 6) | (0 << 4) | (3 << 2) | 2))).AsInt32());
		}
		else if (AdvSimd.IsSupported)
		{
			Vector128<uint> mul = AdvSimd.Multiply(mValue, inV2.mValue);
			return AdvSimd.Arm64.AddAcross(mul).ToScalar();
		}
		else
		{
			return mValue.GetElement(0) * inV2.mValue.GetElement(0) + mValue.GetElement(1) * inV2.mValue.GetElement(1) + mValue.GetElement(2) * inV2.mValue.GetElement(2) + mValue.GetElement(3) * inV2.mValue.GetElement(3);
		}
	}

	/// <summary>
	/// Store 4 ints to memory
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly void StoreInt4(Span<uint32> outV)
	{
		if (Sse.IsSupported)
		{
			// PORT-TODO(cast): reinterpret_cast<__m128i *>(outV) passed to _mm_storeu_si128; scalar branch arithmetic used
			for (int i = 0; i < 4; ++i)
				outV[i] = mValue.GetElement(i);
		}
		else if (AdvSimd.IsSupported)
		{
			// PORT-TODO(intrinsic): vst1q_u32 takes a pointer; scalar branch arithmetic used
			for (int i = 0; i < 4; ++i)
				outV[i] = mValue.GetElement(i);
		}
		else
		{
			for (int i = 0; i < 4; ++i)
				outV[i] = mValue.GetElement(i);
		}
	}

	/// <summary>
	/// Store 4 ints to memory, aligned to 16 bytes
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly void StoreInt4Aligned(Span<uint32> outV)
	{
		if (Sse.IsSupported)
		{
			// PORT-TODO(cast): reinterpret_cast<__m128i *>(outV) passed to _mm_store_si128; scalar branch arithmetic used
			for (int i = 0; i < 4; ++i)
				outV[i] = mValue.GetElement(i);
		}
		else if (AdvSimd.IsSupported)
		{
			// PORT-TODO(intrinsic): vst1q_u32 takes a pointer; scalar branch arithmetic used
			for (int i = 0; i < 4; ++i) // ARM doesn't make distinction between aligned or not
				outV[i] = mValue.GetElement(i);
		}
		else
		{
			for (int i = 0; i < 4; ++i)
				outV[i] = mValue.GetElement(i);
		}
	}

	/// <summary>
	/// Test if any of the components are true (true is when highest bit of component is set)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool TestAnyTrue()
	{
		return GetTrues() != 0;
	}

	/// <summary>
	/// Test if any of X, Y or Z components are true (true is when highest bit of component is set)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool TestAnyXYZTrue()
	{
		return (GetTrues() & 0b111) != 0;
	}

	/// <summary>
	/// Test if all components are true (true is when highest bit of component is set)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool TestAllTrue()
	{
		return GetTrues() == 0b1111;
	}

	/// <summary>
	/// Test if X, Y and Z components are true (true is when highest bit of component is set)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool TestAllXYZTrue()
	{
		return (GetTrues() & 0b111) == 0b111;
	}

	/// <summary>
	/// Count the number of components that are true (true is when highest bit of component is set)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly int CountTrues()
	{
		if (Sse.IsSupported)
		{
			return (int)CountBits((uint32)Sse.MoveMask(mValue.AsSingle()));
		}
		else if (AdvSimd.IsSupported)
		{
			return (int)AdvSimd.Arm64.AddAcross(AdvSimd.ShiftRightLogical(mValue, 31)).ToScalar();
		}
		else
		{
			return (int)((mValue.GetElement(0) >> 31) + (mValue.GetElement(1) >> 31) + (mValue.GetElement(2) >> 31) + (mValue.GetElement(3) >> 31));
		}
	}

	/// <summary>
	/// Store if X is true in bit 0, Y in bit 1, Z in bit 2 and W in bit 3 (true is when highest bit of component is set)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly int GetTrues()
	{
		if (Sse.IsSupported)
		{
			return Sse.MoveMask(mValue.AsSingle());
		}
		else if (AdvSimd.IsSupported)
		{
			Vector128<int> shift = Vector128.Create(0, 1, 2, 3);
			return (int)AdvSimd.Arm64.AddAcross(AdvSimd.ShiftLogical(AdvSimd.ShiftRightLogical(mValue, 31), shift)).ToScalar();
		}
		else
		{
			return (int)((mValue.GetElement(0) >> 31) | ((mValue.GetElement(1) >> 31) << 1) | ((mValue.GetElement(2) >> 31) << 2) | ((mValue.GetElement(3) >> 31) << 3));
		}
	}

	/// <summary>
	/// Shift all components by Count bits to the left (filling with zeros from the left)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly UVec4 LogicalShiftLeft(uint Count)
	{
		// static_assert(Count <= 31, "Invalid shift");

		if (Sse.IsSupported)
		{
			return Sse2.ShiftLeftLogical(mValue, (byte)Count);
		}
		else if (AdvSimd.IsSupported)
		{
			return AdvSimd.ShiftLeftLogical(mValue, (byte)Count);
		}
		else
		{
			return new UVec4(mValue.GetElement(0) << (int)Count, mValue.GetElement(1) << (int)Count, mValue.GetElement(2) << (int)Count, mValue.GetElement(3) << (int)Count);
		}
	}

	/// <summary>
	/// Shift all components by Count bits to the right (filling with zeros from the right)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly UVec4 LogicalShiftRight(uint Count)
	{
		// static_assert(Count <= 31, "Invalid shift");

		if (Sse.IsSupported)
		{
			return Sse2.ShiftRightLogical(mValue, (byte)Count);
		}
		else if (AdvSimd.IsSupported)
		{
			return AdvSimd.ShiftRightLogical(mValue, (byte)Count);
		}
		else
		{
			return new UVec4(mValue.GetElement(0) >> (int)Count, mValue.GetElement(1) >> (int)Count, mValue.GetElement(2) >> (int)Count, mValue.GetElement(3) >> (int)Count);
		}
	}

	/// <summary>
	/// Shift all components by Count bits to the right (shifting in the value of the highest bit)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly UVec4 ArithmeticShiftRight(uint Count)
	{
		// static_assert(Count <= 31, "Invalid shift");

		if (Sse.IsSupported)
		{
			return Sse2.ShiftRightArithmetic(mValue.AsInt32(), (byte)Count).AsUInt32();
		}
		else if (AdvSimd.IsSupported)
		{
			return AdvSimd.ShiftRightArithmetic(mValue.AsInt32(), (byte)Count).AsUInt32();
		}
		else
		{
			return new UVec4((uint32)((int32)mValue.GetElement(0) >> (int)Count),
							 (uint32)((int32)mValue.GetElement(1) >> (int)Count),
							 (uint32)((int32)mValue.GetElement(2) >> (int)Count),
							 (uint32)((int32)mValue.GetElement(3) >> (int)Count));
		}
	}

	/// <summary>
	/// Takes the lower 4 16 bits and expands them to X, Y, Z and W
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly UVec4 Expand4Uint16Lo()
	{
		if (Sse.IsSupported)
		{
			return Sse2.UnpackLow(mValue.AsUInt16(), Sse.SetZeroVector128().AsUInt16()).AsUInt32();
		}
		else if (AdvSimd.IsSupported)
		{
			Vector64<ushort> value = mValue.AsUInt16().GetLower();
			Vector64<ushort> zero = AdvSimd.DuplicateToVector64((ushort)0);
			return Vector128.Create(AdvSimd.Arm64.ZipLow(value, zero), AdvSimd.Arm64.ZipHigh(value, zero)).AsUInt32();
		}
		else
		{
			return new UVec4(mValue.GetElement(0) & 0xffff,
							 (mValue.GetElement(0) >> 16) & 0xffff,
							 mValue.GetElement(1) & 0xffff,
							 (mValue.GetElement(1) >> 16) & 0xffff);
		}
	}

	/// <summary>
	/// Takes the upper 4 16 bits and expands them to X, Y, Z and W
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly UVec4 Expand4Uint16Hi()
	{
		if (Sse.IsSupported)
		{
			return Sse2.UnpackHigh(mValue.AsUInt16(), Sse.SetZeroVector128().AsUInt16()).AsUInt32();
		}
		else if (AdvSimd.IsSupported)
		{
			Vector64<ushort> value = mValue.AsUInt16().GetUpper();
			Vector64<ushort> zero = AdvSimd.DuplicateToVector64((ushort)0);
			return Vector128.Create(AdvSimd.Arm64.ZipLow(value, zero), AdvSimd.Arm64.ZipHigh(value, zero)).AsUInt32();
		}
		else
		{
			return new UVec4(mValue.GetElement(2) & 0xffff,
							 (mValue.GetElement(2) >> 16) & 0xffff,
							 mValue.GetElement(3) & 0xffff,
							 (mValue.GetElement(3) >> 16) & 0xffff);
		}
	}

	/// <summary>
	/// Takes byte 0 .. 3 and expands them to X, Y, Z and W
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly UVec4 Expand4Byte0()
	{
		if (Sse41.IsSupported)
		{
			return Ssse3.Shuffle(mValue.AsByte(), Vector128.Create(unchecked((int)0xffffff00), unchecked((int)0xffffff01), unchecked((int)0xffffff02), unchecked((int)0xffffff03)).AsByte()).AsUInt32();
		}
		else if (AdvSimd.IsSupported)
		{
			Vector128<uint8> idx = Vector128.Create((uint8)0x00, 0x7f, 0x7f, 0x7f, 0x01, 0x7f, 0x7f, 0x7f, 0x02, 0x7f, 0x7f, 0x7f, 0x03, 0x7f, 0x7f, 0x7f);
			return AdvSimd.Arm64.VectorTableLookup(mValue.AsSByte(), idx.AsSByte()).AsUInt32();
		}
		else
		{
			UVec4 result = new UVec4();
			for (int i = 0; i < 4; i++)
				result.mValue = result.mValue.WithElement(i, (mValue.GetElement(0) >> (i * 8)) & 0xff);
			return result;
		}
	}

	/// <summary>
	/// Takes byte 4 .. 7 and expands them to X, Y, Z and W
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly UVec4 Expand4Byte4()
	{
		if (Sse41.IsSupported)
		{
			return Ssse3.Shuffle(mValue.AsByte(), Vector128.Create(unchecked((int)0xffffff04), unchecked((int)0xffffff05), unchecked((int)0xffffff06), unchecked((int)0xffffff07)).AsByte()).AsUInt32();
		}
		else if (AdvSimd.IsSupported)
		{
			Vector128<uint8> idx = Vector128.Create((uint8)0x04, 0x7f, 0x7f, 0x7f, 0x05, 0x7f, 0x7f, 0x7f, 0x06, 0x7f, 0x7f, 0x7f, 0x07, 0x7f, 0x7f, 0x7f);
			return AdvSimd.Arm64.VectorTableLookup(mValue.AsSByte(), idx.AsSByte()).AsUInt32();
		}
		else
		{
			UVec4 result = new UVec4();
			for (int i = 0; i < 4; i++)
				result.mValue = result.mValue.WithElement(i, (mValue.GetElement(1) >> (i * 8)) & 0xff);
			return result;
		}
	}

	/// <summary>
	/// Takes byte 8 .. 11 and expands them to X, Y, Z and W
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly UVec4 Expand4Byte8()
	{
		if (Sse41.IsSupported)
		{
			return Ssse3.Shuffle(mValue.AsByte(), Vector128.Create(unchecked((int)0xffffff08), unchecked((int)0xffffff09), unchecked((int)0xffffff0a), unchecked((int)0xffffff0b)).AsByte()).AsUInt32();
		}
		else if (AdvSimd.IsSupported)
		{
			Vector128<uint8> idx = Vector128.Create((uint8)0x08, 0x7f, 0x7f, 0x7f, 0x09, 0x7f, 0x7f, 0x7f, 0x0a, 0x7f, 0x7f, 0x7f, 0x0b, 0x7f, 0x7f, 0x7f);
			return AdvSimd.Arm64.VectorTableLookup(mValue.AsSByte(), idx.AsSByte()).AsUInt32();
		}
		else
		{
			UVec4 result = new UVec4();
			for (int i = 0; i < 4; i++)
				result.mValue = result.mValue.WithElement(i, (mValue.GetElement(2) >> (i * 8)) & 0xff);
			return result;
		}
	}

	/// <summary>
	/// Takes byte 12 .. 15 and expands them to X, Y, Z and W
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly UVec4 Expand4Byte12()
	{
		if (Sse41.IsSupported)
		{
			return Ssse3.Shuffle(mValue.AsByte(), Vector128.Create(unchecked((int)0xffffff0c), unchecked((int)0xffffff0d), unchecked((int)0xffffff0e), unchecked((int)0xffffff0f)).AsByte()).AsUInt32();
		}
		else if (AdvSimd.IsSupported)
		{
			Vector128<uint8> idx = Vector128.Create((uint8)0x0c, 0x7f, 0x7f, 0x7f, 0x0d, 0x7f, 0x7f, 0x7f, 0x0e, 0x7f, 0x7f, 0x7f, 0x0f, 0x7f, 0x7f, 0x7f);
			return AdvSimd.Arm64.VectorTableLookup(mValue.AsSByte(), idx.AsSByte()).AsUInt32();
		}
		else
		{
			UVec4 result = new UVec4();
			for (int i = 0; i < 4; i++)
				result.mValue = result.mValue.WithElement(i, (mValue.GetElement(3) >> (i * 8)) & 0xff);
			return result;
		}
	}

	/// <summary>
	/// Shift vector components by 4 - Count floats to the left, so if Count = 1 the resulting vector is (W, 0, 0, 0), when Count = 3 the resulting vector is (Y, Z, W, 0)
	/// </summary>
	// alignas(UVec4) static constexpr uint32 sFourMinusXShuffle[5][4], one array of 5 * 4 elements indexed [a * 4 + b]
	private static readonly uint32[] ShiftComponents4Minus_sFourMinusXShuffle =
	[
		0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff,
		0x0f0e0d0c, 0xffffffff, 0xffffffff, 0xffffffff,
		0x0b0a0908, 0x0f0e0d0c, 0xffffffff, 0xffffffff,
		0x07060504, 0x0b0a0908, 0x0f0e0d0c, 0xffffffff,
		0x03020100, 0x07060504, 0x0b0a0908, 0x0f0e0d0c
	];

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly UVec4 ShiftComponents4Minus(int inCount)
	{
		if (Sse41.IsSupported)
		{
			// PORT-TODO(cast): reinterpret_cast<const UVec4::Type *>(sFourMinusXShuffle[inCount])
			return Ssse3.Shuffle(mValue.AsByte(), Vector128.Create<uint32>(ShiftComponents4Minus_sFourMinusXShuffle.AsSpan(inCount * 4, 4)).AsByte()).AsUInt32();
		}
		else if (AdvSimd.IsSupported)
		{
			// PORT-TODO(cast): reinterpret_cast<const UVec4::Type *>(sFourMinusXShuffle[inCount])
			Vector128<uint8> idx = Vector128.Create<uint32>(ShiftComponents4Minus_sFourMinusXShuffle.AsSpan(inCount * 4, 4)).AsByte();
			return AdvSimd.Arm64.VectorTableLookup(mValue.AsSByte(), idx.AsSByte()).AsUInt32();
		}
		else
		{
			UVec4 result = UVec4.sZero();
			for (int i = 0; i < inCount; i++)
				result.mValue = result.mValue.WithElement(i, mValue.GetElement(i + 4 - inCount));
			return result;
		}
	}

	/// <summary>
	/// To String
	/// </summary>
	public static TextWriter WriteToStream(TextWriter inStream, in UVec4 inV)
	{
		inStream.Write(inV.mValue.GetElement(0).ToString(CultureInfo.InvariantCulture));
		inStream.Write(", ");
		inStream.Write(inV.mValue.GetElement(1).ToString(CultureInfo.InvariantCulture));
		inStream.Write(", ");
		inStream.Write(inV.mValue.GetElement(2).ToString(CultureInfo.InvariantCulture));
		inStream.Write(", ");
		inStream.Write(inV.mValue.GetElement(3).ToString(CultureInfo.InvariantCulture));
		return inStream;
	}

	public override string ToString()
	{
		StringWriter writer = new StringWriter(CultureInfo.InvariantCulture);
		WriteToStream(writer, this);
		return writer.ToString();
	}

	// union { Type mValue; uint32 mU32[4]; }: mU32[i] is accessed as mValue.GetElement(i)
	public Vector128<uint> mValue;
}
