// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System;
using System.Globalization;
using System.IO;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.Arm;
using System.Runtime.Intrinsics.X86;

namespace Nolt;

public struct Vec4
{
	// Underlying vector type
	// using Type = __m128;
	// using Type = float32x4_t;
	// using Type = struct { float mData[4]; };

	// Constructor
	// Vec4() = default; ///< Intentionally not initialized for performance reasons
	// Vec4(const Vec4 &inRHS) = default;
	// Vec4 &operator = (const Vec4 &inRHS) = default;

	/// <summary>WARNING: W component undefined!</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public Vec4(Vec3Arg rhs)
	{
		mValue = rhs.mValue;
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public Vec4(Vec3Arg rhs, float w)
	{
#if JPH_USE_SSE4_1
		{
			mValue = Sse41.Blend(rhs.mValue, Vector128.Create(w), 8);
		}
#elif JPH_USE_NEON
		{
			mValue = AdvSimd.Insert(rhs.mValue, 3, w);
		}
#else
		{
			for (int i = 0; i < 3; i++)
				mValue = mValue.WithElement(i, rhs.mValue.GetElement(i));
			mValue = mValue.WithElement(3, w);
		}
#endif
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public Vec4(Vector128<float> rhs)
	{
		mValue = rhs;
	}

	public static implicit operator Vec4(Vector128<float> rhs) => new(rhs);

	/// <summary>Create a vector from 4 components</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public Vec4(float x, float y, float z, float w)
	{
#if JPH_USE_SSE
		{
			mValue = Vector128.Create(x, y, z, w);
		}
#elif JPH_USE_NEON
		{
			// Perf: the source packs the lanes in integer registers (vcreate_u32 of the bit patterns, then vcombine_u32), which
			// clang compiles to lane inserts and the JIT compiles literally; Vector128.Create puts the same bits in the same lanes
			mValue = Vector128.Create(x, y, z, w);
		}
#else
		{
			mValue = mValue.WithElement(0, x);
			mValue = mValue.WithElement(1, y);
			mValue = mValue.WithElement(2, z);
			mValue = mValue.WithElement(3, w);
		}
#endif
	}

	/// <summary>Vector with all zeros</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 sZero()
	{
#if JPH_USE_SSE
		{
			return Vector128<float>.Zero;
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.DuplicateToVector128(0f);
		}
#else
		{
			return new Vec4(0, 0, 0, 0);
		}
#endif
	}

	/// <summary>Vector with all ones</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 sOne() => sReplicate(1.0f);

	/// <summary>Vector with all NaN's</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 sNaN() => sReplicate(BitConverter.UInt32BitsToSingle(0x7FC00000u));

	/// <summary>Replicate inV across all components</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 sReplicate(float v)
	{
#if JPH_USE_SSE
		{
			return Vector128.Create(v);
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.DuplicateToVector128(v);
		}
#else
		{
			return new Vec4(v, v, v, v);
		}
#endif
	}

	/// <summary>Load 4 floats from memory</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 sLoadFloat4(in Float4 v)
	{
#if JPH_USE_SSE
		{
			return new Vec4(Vector128.LoadUnsafe(ref Unsafe.As<Float4, float>(ref Unsafe.AsRef(in v))));
		}
#elif JPH_USE_NEON
		{
			return new Vec4(Vector128.LoadUnsafe(ref Unsafe.As<Float4, float>(ref Unsafe.AsRef(in v))));
		}
#else
		{
			return new Vec4(v.x, v.y, v.z, v.w);
		}
#endif
	}

	/// <summary>Load 4 floats from memory, 16 bytes aligned</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 sLoadFloat4Aligned(in Float4 v)
	{
#if JPH_USE_SSE
		{
			return new Vec4(Vector128.LoadUnsafe(ref Unsafe.As<Float4, float>(ref Unsafe.AsRef(in v))));
		}
#elif JPH_USE_NEON
		{
			return new Vec4(Vector128.LoadUnsafe(ref Unsafe.As<Float4, float>(ref Unsafe.AsRef(in v))));
		}
#else
		{
			return new Vec4(v.x, v.y, v.z, v.w);
		}
#endif
	}

	/// <summary>Gather 4 floats from memory at inBase + inOffsets[i] * Scale</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 sGatherFloat4(ReadOnlySpan<float> inBase, UVec4Arg offsets, int Scale)
	{
#if JPH_USE_SSE
		{
#if JPH_USE_AVX2
			{
				ReadOnlySpan<byte> @base = MemoryMarshal.AsBytes(inBase);
				float x = MemoryMarshal.Read<float>(@base.Slice((int)(offsets.GetX() * (uint)Scale)));
				float y = MemoryMarshal.Read<float>(@base.Slice((int)(offsets.GetY() * (uint)Scale)));
				float z = MemoryMarshal.Read<float>(@base.Slice((int)(offsets.GetZ() * (uint)Scale)));
				float w = MemoryMarshal.Read<float>(@base.Slice((int)(offsets.GetW() * (uint)Scale)));
				return new Vec4(x, y, z, w);
			}
#else
			{
				ReadOnlySpan<byte> @base = MemoryMarshal.AsBytes(inBase);
				float x = MemoryMarshal.Read<float>(@base.Slice((int)(offsets.GetX() * (uint)Scale)));
				float y = MemoryMarshal.Read<float>(@base.Slice((int)(offsets.GetY() * (uint)Scale)));
				float z = MemoryMarshal.Read<float>(@base.Slice((int)(offsets.GetZ() * (uint)Scale)));
				float w = MemoryMarshal.Read<float>(@base.Slice((int)(offsets.GetW() * (uint)Scale)));
				return new Vec4(x, y, z, w);
			}
#endif
		}
#else
		{
			ReadOnlySpan<byte> @base = MemoryMarshal.AsBytes(inBase);
			float x = MemoryMarshal.Read<float>(@base.Slice((int)(offsets.GetX() * (uint)Scale)));
			float y = MemoryMarshal.Read<float>(@base.Slice((int)(offsets.GetY() * (uint)Scale)));
			float z = MemoryMarshal.Read<float>(@base.Slice((int)(offsets.GetZ() * (uint)Scale)));
			float w = MemoryMarshal.Read<float>(@base.Slice((int)(offsets.GetW() * (uint)Scale)));
			return new Vec4(x, y, z, w);
		}
#endif
	}

	/// <summary>Return the minimum value of each of the components</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 sMin(Vec4Arg v1, Vec4Arg v2)
	{
#if JPH_USE_SSE
		{
			return Sse.Min(v1.mValue, v2.mValue);
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.Min(v1.mValue, v2.mValue);
		}
#else
		{
			return new Vec4((v2.mValue.GetElement(0) < v1.mValue.GetElement(0) ? v2.mValue.GetElement(0) : v1.mValue.GetElement(0)),
							(v2.mValue.GetElement(1) < v1.mValue.GetElement(1) ? v2.mValue.GetElement(1) : v1.mValue.GetElement(1)),
							(v2.mValue.GetElement(2) < v1.mValue.GetElement(2) ? v2.mValue.GetElement(2) : v1.mValue.GetElement(2)),
							(v2.mValue.GetElement(3) < v1.mValue.GetElement(3) ? v2.mValue.GetElement(3) : v1.mValue.GetElement(3)));
		}
#endif
	}

	/// <summary>Return the maximum of each of the components</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 sMax(Vec4Arg v1, Vec4Arg v2)
	{
#if JPH_USE_SSE
		{
			return Sse.Max(v1.mValue, v2.mValue);
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.Max(v1.mValue, v2.mValue);
		}
#else
		{
			return new Vec4((v1.mValue.GetElement(0) < v2.mValue.GetElement(0) ? v2.mValue.GetElement(0) : v1.mValue.GetElement(0)),
							(v1.mValue.GetElement(1) < v2.mValue.GetElement(1) ? v2.mValue.GetElement(1) : v1.mValue.GetElement(1)),
							(v1.mValue.GetElement(2) < v2.mValue.GetElement(2) ? v2.mValue.GetElement(2) : v1.mValue.GetElement(2)),
							(v1.mValue.GetElement(3) < v2.mValue.GetElement(3) ? v2.mValue.GetElement(3) : v1.mValue.GetElement(3)));
		}
#endif
	}

	/// <summary>Clamp a vector between min and max (component wise)</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 sClamp(Vec4Arg v, Vec4Arg min, Vec4Arg max) => sMax(sMin(v, max), min);

	/// <summary>Equals (component wise)</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 sEquals(Vec4Arg v1, Vec4Arg v2)
	{
#if JPH_USE_SSE
		{
			return Sse.CompareEqual(v1.mValue, v2.mValue).AsUInt32();
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.CompareEqual(v1.mValue, v2.mValue).AsUInt32();
		}
#else
		{
			return new UVec4(v1.mValue.GetElement(0) == v2.mValue.GetElement(0)? 0xffffffffu : 0,
							 v1.mValue.GetElement(1) == v2.mValue.GetElement(1)? 0xffffffffu : 0,
							 v1.mValue.GetElement(2) == v2.mValue.GetElement(2)? 0xffffffffu : 0,
							 v1.mValue.GetElement(3) == v2.mValue.GetElement(3)? 0xffffffffu : 0);
		}
#endif
	}

	/// <summary>Less than (component wise)</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 sLess(Vec4Arg v1, Vec4Arg v2)
	{
#if JPH_USE_SSE
		{
			return Sse.CompareLessThan(v1.mValue, v2.mValue).AsUInt32();
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.CompareLessThan(v1.mValue, v2.mValue).AsUInt32();
		}
#else
		{
			return new UVec4(v1.mValue.GetElement(0) < v2.mValue.GetElement(0)? 0xffffffffu : 0,
							 v1.mValue.GetElement(1) < v2.mValue.GetElement(1)? 0xffffffffu : 0,
							 v1.mValue.GetElement(2) < v2.mValue.GetElement(2)? 0xffffffffu : 0,
							 v1.mValue.GetElement(3) < v2.mValue.GetElement(3)? 0xffffffffu : 0);
		}
#endif
	}

	/// <summary>Less than or equal (component wise)</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 sLessOrEqual(Vec4Arg v1, Vec4Arg v2)
	{
#if JPH_USE_SSE
		{
			return Sse.CompareLessThanOrEqual(v1.mValue, v2.mValue).AsUInt32();
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.CompareLessThanOrEqual(v1.mValue, v2.mValue).AsUInt32();
		}
#else
		{
			return new UVec4(v1.mValue.GetElement(0) <= v2.mValue.GetElement(0)? 0xffffffffu : 0,
							 v1.mValue.GetElement(1) <= v2.mValue.GetElement(1)? 0xffffffffu : 0,
							 v1.mValue.GetElement(2) <= v2.mValue.GetElement(2)? 0xffffffffu : 0,
							 v1.mValue.GetElement(3) <= v2.mValue.GetElement(3)? 0xffffffffu : 0);
		}
#endif
	}

	/// <summary>Greater than (component wise)</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 sGreater(Vec4Arg v1, Vec4Arg v2)
	{
#if JPH_USE_SSE
		{
			return Sse.CompareGreaterThan(v1.mValue, v2.mValue).AsUInt32();
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.CompareGreaterThan(v1.mValue, v2.mValue).AsUInt32();
		}
#else
		{
			return new UVec4(v1.mValue.GetElement(0) > v2.mValue.GetElement(0)? 0xffffffffu : 0,
							 v1.mValue.GetElement(1) > v2.mValue.GetElement(1)? 0xffffffffu : 0,
							 v1.mValue.GetElement(2) > v2.mValue.GetElement(2)? 0xffffffffu : 0,
							 v1.mValue.GetElement(3) > v2.mValue.GetElement(3)? 0xffffffffu : 0);
		}
#endif
	}

	/// <summary>Greater than or equal (component wise)</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 sGreaterOrEqual(Vec4Arg v1, Vec4Arg v2)
	{
#if JPH_USE_SSE
		{
			return Sse.CompareGreaterThanOrEqual(v1.mValue, v2.mValue).AsUInt32();
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.CompareGreaterThanOrEqual(v1.mValue, v2.mValue).AsUInt32();
		}
#else
		{
			return new UVec4(v1.mValue.GetElement(0) >= v2.mValue.GetElement(0)? 0xffffffffu : 0,
							 v1.mValue.GetElement(1) >= v2.mValue.GetElement(1)? 0xffffffffu : 0,
							 v1.mValue.GetElement(2) >= v2.mValue.GetElement(2)? 0xffffffffu : 0,
							 v1.mValue.GetElement(3) >= v2.mValue.GetElement(3)? 0xffffffffu : 0);
		}
#endif
	}

	/// <summary>Calculates inMul1 * inMul2 + inAdd</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 sFusedMultiplyAdd(Vec4Arg mul1, Vec4Arg mul2, Vec4Arg add)
	{
#if JPH_USE_FMADD
#if JPH_USE_AVX2
		{
			return Fma.MultiplyAdd(mul1.mValue, mul2.mValue, add.mValue);
		}
#elif JPH_USE_NEON
		{
			// Port: vfmaq_f32(add, mul1, mul2) is AdvSimd.FusedMultiplyAdd(add, mul1, mul2)
			return AdvSimd.FusedMultiplyAdd(add.mValue, mul1.mValue, mul2.mValue);
		}
#else
		{
			// Port: the source falls back to a separate multiply and add here (its JPH_USE_FMADD implies the instruction); a build without the vector instruction fuses per component so that JPH_USE_FMADD always means fused
			return new Vec4(MathF.FusedMultiplyAdd(mul1.mValue.GetElement(0), mul2.mValue.GetElement(0), add.mValue.GetElement(0)), MathF.FusedMultiplyAdd(mul1.mValue.GetElement(1), mul2.mValue.GetElement(1), add.mValue.GetElement(1)), MathF.FusedMultiplyAdd(mul1.mValue.GetElement(2), mul2.mValue.GetElement(2), add.mValue.GetElement(2)), MathF.FusedMultiplyAdd(mul1.mValue.GetElement(3), mul2.mValue.GetElement(3), add.mValue.GetElement(3)));
		}
#endif
#else
		{
			return mul1 * mul2 + add;
		}
#endif
	}

	/// <summary>Component wise select, returns inNotSet when highest bit of inControl = 0 and inSet when highest bit of inControl = 1</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 sSelect(Vec4Arg notSet, Vec4Arg set, UVec4Arg control)
	{
#if JPH_USE_SSE4_1
		{
			return Sse41.BlendVariable(notSet.mValue, set.mValue, control.mValue.AsSingle());
		}
#elif JPH_USE_SSE
		{
			Vector128<float> is_set = Sse2.ShiftRightArithmetic(inControl.mValue.AsInt32(), 31).AsSingle();
			return Sse.Or(Sse.And(is_set, inSet.mValue), Sse.AndNot(is_set, inNotSet.mValue));
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.BitwiseSelect(AdvSimd.ShiftRightArithmetic(control.mValue.AsInt32(), 31).AsUInt32().AsSingle(), set.mValue, notSet.mValue);
		}
#else
		{
			Vec4 result = new Vec4();
			for (int i = 0; i < 4; i++)
				result.mValue = result.mValue.WithElement(i, (control.mValue.GetElement(i) & 0x80000000u) != 0 ? set.mValue.GetElement(i) : notSet.mValue.GetElement(i));
			return result;
		}
#endif
	}

	/// <summary>Logical or (component wise)</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 sOr(Vec4Arg v1, Vec4Arg v2)
	{
#if JPH_USE_SSE
		{
			return Sse.Or(v1.mValue, v2.mValue);
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.Or(v1.mValue.AsUInt32(), v2.mValue.AsUInt32()).AsSingle();
		}
#else
		{
			return UVec4.sOr(v1.ReinterpretAsInt(), v2.ReinterpretAsInt()).ReinterpretAsFloat();
		}
#endif
	}

	/// <summary>Logical xor (component wise)</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 sXor(Vec4Arg v1, Vec4Arg v2)
	{
#if JPH_USE_SSE
		{
			return Sse.Xor(v1.mValue, v2.mValue);
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.Xor(v1.mValue.AsUInt32(), v2.mValue.AsUInt32()).AsSingle();
		}
#else
		{
			return UVec4.sXor(v1.ReinterpretAsInt(), v2.ReinterpretAsInt()).ReinterpretAsFloat();
		}
#endif
	}

	/// <summary>Logical and (component wise)</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 sAnd(Vec4Arg v1, Vec4Arg v2)
	{
#if JPH_USE_SSE
		{
			return Sse.And(v1.mValue, v2.mValue);
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.And(v1.mValue.AsUInt32(), v2.mValue.AsUInt32()).AsSingle();
		}
#else
		{
			return UVec4.sAnd(v1.ReinterpretAsInt(), v2.ReinterpretAsInt()).ReinterpretAsFloat();
		}
#endif
	}

	/// <summary>Sort the four elements of ioValue and sort ioIndex at the same time.
	/// Based on a sorting network: http://en.wikipedia.org/wiki/Sorting_network</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static void sSort4(ref Vec4 value, ref UVec4 index)
	{
		// Pass 1, test 1st vs 3rd, 2nd vs 4th
		Vec4 v1 = value.Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_X, SWIZZLE_Y);
		UVec4 i1 = index.Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_X, SWIZZLE_Y);
		UVec4 c1 = sLess(value, v1).Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_W);
		value = sSelect(value, v1, c1);
		index = UVec4.sSelect(index, i1, c1);

		// Pass 2, test 1st vs 2nd, 3rd vs 4th
		Vec4 v2 = value.Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W, SWIZZLE_Z);
		UVec4 i2 = index.Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W, SWIZZLE_Z);
		UVec4 c2 = sLess(value, v2).Swizzle(SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_W);
		value = sSelect(value, v2, c2);
		index = UVec4.sSelect(index, i2, c2);

		// Pass 3, test 2nd vs 3rd component
		Vec4 v3 = value.Swizzle(SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_W);
		UVec4 i3 = index.Swizzle(SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_W);
		UVec4 c3 = sLess(value, v3).Swizzle(SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_W);
		value = sSelect(value, v3, c3);
		index = UVec4.sSelect(index, i3, c3);
	}

	/// <summary>Reverse sort the four elements of ioValue (highest first) and sort ioIndex at the same time.
	/// Based on a sorting network: http://en.wikipedia.org/wiki/Sorting_network</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static void sSort4Reverse(ref Vec4 value, ref UVec4 index)
	{
		// Pass 1, test 1st vs 3rd, 2nd vs 4th
		Vec4 v1 = value.Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_X, SWIZZLE_Y);
		UVec4 i1 = index.Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_X, SWIZZLE_Y);
		UVec4 c1 = sGreater(value, v1).Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Z, SWIZZLE_W);
		value = sSelect(value, v1, c1);
		index = UVec4.sSelect(index, i1, c1);

		// Pass 2, test 1st vs 2nd, 3rd vs 4th
		Vec4 v2 = value.Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W, SWIZZLE_Z);
		UVec4 i2 = index.Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W, SWIZZLE_Z);
		UVec4 c2 = sGreater(value, v2).Swizzle(SWIZZLE_Y, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_W);
		value = sSelect(value, v2, c2);
		index = UVec4.sSelect(index, i2, c2);

		// Pass 3, test 2nd vs 3rd component
		Vec4 v3 = value.Swizzle(SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_W);
		UVec4 i3 = index.Swizzle(SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_W);
		UVec4 c3 = sGreater(value, v3).Swizzle(SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_W);
		value = sSelect(value, v3, c3);
		index = UVec4.sSelect(index, i3, c3);
	}

	/// <summary>Get individual components</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly float GetX()
	{
#if JPH_USE_SSE
		{
			return mValue.ToScalar();
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.Extract(mValue, 0);
		}
#else
		{
			return mValue.GetElement(0);
		}
#endif
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly float GetY()
	{
#if JPH_USE_SSE
		{
			return mValue.GetElement(1);
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.Extract(mValue, 1);
		}
#else
		{
			return mValue.GetElement(1);
		}
#endif
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly float GetZ()
	{
#if JPH_USE_SSE
		{
			return mValue.GetElement(2);
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.Extract(mValue, 2);
		}
#else
		{
			return mValue.GetElement(2);
		}
#endif
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly float GetW()
	{
#if JPH_USE_SSE
		{
			return mValue.GetElement(3);
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.Extract(mValue, 3);
		}
#else
		{
			return mValue.GetElement(3);
		}
#endif
	}

	/// <summary>Set individual components</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetX(float x) => mValue = mValue.WithElement(0, x);

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetY(float y) => mValue = mValue.WithElement(1, y);

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetZ(float z) => mValue = mValue.WithElement(2, z);

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetW(float w) => mValue = mValue.WithElement(3, w);

	/// <summary>Set all components</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void Set(float x, float y, float z, float w) => this = new Vec4(x, y, z, w);

	/// <summary>Get float component by index</summary>
	public float this[uint coordinate]
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		readonly get { JPH.Assert(coordinate < 4); return mValue.GetElement((int)coordinate); }
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		set { JPH.Assert(coordinate < 4); mValue = mValue.WithElement((int)coordinate, value); }
	}

	/// <summary>Comparison</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool operator ==(Vec4Arg lhs, Vec4Arg v2) => sEquals(lhs, v2).TestAllTrue();

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool operator !=(Vec4Arg lhs, Vec4Arg v2) => !(lhs == v2);

	public override readonly bool Equals(object obj) => obj is Vec4 inV && this == inV;

	public override readonly int GetHashCode() => throw new NotSupportedException();

	/// <summary>Test if two vectors are close</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool IsClose(Vec4Arg v2, float maxDistSq = 1.0e-12f) => (v2 - this).LengthSq() <= maxDistSq;

	/// <summary>Test if vector is near zero</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool IsNearZero(float maxDistSq = 1.0e-12f) => LengthSq() <= maxDistSq;

	/// <summary>Test if length^2 of this vector is within the range [1 - inTolerance, 1 + inTolerance]</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool IsNormalized(float tolerance = 1.0e-6f) => Math.Abs(LengthSq() - 1.0f) <= tolerance;

	/// <summary>Test if vector contains NaN elements</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool IsNaN()
	{
#if JPH_USE_AVX512
		{
			return float.IsNaN(mValue.GetElement(0)) || float.IsNaN(mValue.GetElement(1)) || float.IsNaN(mValue.GetElement(2)) || float.IsNaN(mValue.GetElement(3));
		}
#elif JPH_USE_SSE
		{
			return Sse.MoveMask(Sse.CompareUnordered(mValue, mValue)) != 0;
		}
#elif JPH_USE_NEON
		{
			Vector128<uint> is_equal = AdvSimd.CompareEqual(mValue, mValue).AsUInt32(); // If a number is not equal to itself it's a NaN
			return AdvSimd.Arm64.AddAcross(AdvSimd.ShiftRightLogical(is_equal, 31)).ToScalar() != 4;
		}
#else
		{
			return float.IsNaN(mValue.GetElement(0)) || float.IsNaN(mValue.GetElement(1)) || float.IsNaN(mValue.GetElement(2)) || float.IsNaN(mValue.GetElement(3));
		}
#endif
	}

	/// <summary>Multiply two float vectors (component wise)</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 operator *(Vec4Arg lhs, Vec4Arg v2)
	{
#if JPH_USE_SSE
		{
			return Sse.Multiply(lhs.mValue, v2.mValue);
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.Multiply(lhs.mValue, v2.mValue);
		}
#else
		{
			return new Vec4(lhs.mValue.GetElement(0) * v2.mValue.GetElement(0),
							lhs.mValue.GetElement(1) * v2.mValue.GetElement(1),
							lhs.mValue.GetElement(2) * v2.mValue.GetElement(2),
							lhs.mValue.GetElement(3) * v2.mValue.GetElement(3));
		}
#endif
	}

	/// <summary>Multiply vector with float</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 operator *(Vec4Arg lhs, float v2)
	{
#if JPH_USE_SSE
		{
			return Sse.Multiply(lhs.mValue, Vector128.Create(v2));
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.MultiplyByScalar(lhs.mValue, Vector64.CreateScalarUnsafe(v2));
		}
#else
		{
			return new Vec4(lhs.mValue.GetElement(0) * v2, lhs.mValue.GetElement(1) * v2, lhs.mValue.GetElement(2) * v2, lhs.mValue.GetElement(3) * v2);
		}
#endif
	}

	/// <summary>Multiply vector with float</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 operator *(float v1, Vec4Arg v2)
	{
#if JPH_USE_SSE
		{
			return Sse.Multiply(Vector128.Create(v1), v2.mValue);
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.MultiplyByScalar(v2.mValue, Vector64.CreateScalarUnsafe(v1));
		}
#else
		{
			return new Vec4(v1 * v2.mValue.GetElement(0),
							v1 * v2.mValue.GetElement(1),
							v1 * v2.mValue.GetElement(2),
							v1 * v2.mValue.GetElement(3));
		}
#endif
	}

	/// <summary>Divide vector by float</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 operator /(Vec4Arg lhs, float v2)
	{
#if JPH_USE_SSE
		{
			return Sse.Divide(lhs.mValue, Vector128.Create(v2));
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.Arm64.Divide(lhs.mValue, AdvSimd.DuplicateToVector128(v2));
		}
#else
		{
			return new Vec4(lhs.mValue.GetElement(0) / v2, lhs.mValue.GetElement(1) / v2, lhs.mValue.GetElement(2) / v2, lhs.mValue.GetElement(3) / v2);
		}
#endif
	}

	// Multiply vector with float
	// operator *= (float inV2) is derived from operator *

	// Multiply vector with vector
	// operator *= (Vec4Arg inV2) is derived from operator *

	// Divide vector by float
	// operator /= (float inV2) is derived from operator /

	/// <summary>Add two float vectors (component wise)</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 operator +(Vec4Arg lhs, Vec4Arg v2)
	{
#if JPH_USE_SSE
		{
			return Sse.Add(lhs.mValue, v2.mValue);
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.Add(lhs.mValue, v2.mValue);
		}
#else
		{
			return new Vec4(lhs.mValue.GetElement(0) + v2.mValue.GetElement(0),
							lhs.mValue.GetElement(1) + v2.mValue.GetElement(1),
							lhs.mValue.GetElement(2) + v2.mValue.GetElement(2),
							lhs.mValue.GetElement(3) + v2.mValue.GetElement(3));
		}
#endif
	}

	// Add two float vectors (component wise)
	// operator += (Vec4Arg inV2) is derived from operator +

	/// <summary>Negate</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 operator -(Vec4Arg lhs)
	{
#if JPH_USE_SSE
		{
			return Sse.Subtract(Vector128<float>.Zero, lhs.mValue);
		}
#elif JPH_USE_NEON
		{
#if JPH_CROSS_PLATFORM_DETERMINISTIC
			{
				return AdvSimd.Subtract(AdvSimd.DuplicateToVector128(0f), lhs.mValue);
			}
#else
			{
				return AdvSimd.Negate(lhs.mValue);
			}
#endif
		}
#else
		{
#if JPH_CROSS_PLATFORM_DETERMINISTIC
			{
				return new Vec4(0.0f - lhs.mValue.GetElement(0), 0.0f - lhs.mValue.GetElement(1), 0.0f - lhs.mValue.GetElement(2), 0.0f - lhs.mValue.GetElement(3));
			}
#else
			{
				return new Vec4(-lhs.mValue.GetElement(0), -lhs.mValue.GetElement(1), -lhs.mValue.GetElement(2), -lhs.mValue.GetElement(3));
			}
#endif
		}
#endif
	}

	/// <summary>Subtract two float vectors (component wise)</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 operator -(Vec4Arg lhs, Vec4Arg v2)
	{
#if JPH_USE_SSE
		{
			return Sse.Subtract(lhs.mValue, v2.mValue);
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.Subtract(lhs.mValue, v2.mValue);
		}
#else
		{
			return new Vec4(lhs.mValue.GetElement(0) - v2.mValue.GetElement(0),
							lhs.mValue.GetElement(1) - v2.mValue.GetElement(1),
							lhs.mValue.GetElement(2) - v2.mValue.GetElement(2),
							lhs.mValue.GetElement(3) - v2.mValue.GetElement(3));
		}
#endif
	}

	// Subtract two float vectors (component wise)
	// operator -= (Vec4Arg inV2) is derived from operator -

	/// <summary>Divide (component wise)</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 operator /(Vec4Arg lhs, Vec4Arg v2)
	{
#if JPH_USE_SSE
		{
			return Sse.Divide(lhs.mValue, v2.mValue);
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.Arm64.Divide(lhs.mValue, v2.mValue);
		}
#else
		{
			return new Vec4(lhs.mValue.GetElement(0) / v2.mValue.GetElement(0),
							lhs.mValue.GetElement(1) / v2.mValue.GetElement(1),
							lhs.mValue.GetElement(2) / v2.mValue.GetElement(2),
							lhs.mValue.GetElement(3) / v2.mValue.GetElement(3));
		}
#endif
	}

	/// <summary>Swizzle the elements in inV</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec4 Swizzle(uint SwizzleX, uint SwizzleY, uint SwizzleZ, uint SwizzleW)
	{
		// static_assert(SwizzleX <= 3, "SwizzleX template parameter out of range");
		// static_assert(SwizzleY <= 3, "SwizzleY template parameter out of range");
		// static_assert(SwizzleZ <= 3, "SwizzleZ template parameter out of range");
		// static_assert(SwizzleW <= 3, "SwizzleW template parameter out of range");

#if JPH_USE_SSE
		{
			return Sse.Shuffle(mValue, mValue, (byte)((SwizzleW << 6) | (SwizzleZ << 4) | (SwizzleY << 2) | SwizzleX));
		}
#elif JPH_USE_NEON
		{
			return new Vec4(Vector128.Shuffle(mValue, Vector128.Create((int)SwizzleX, (int)SwizzleY, (int)SwizzleZ, (int)SwizzleW)));
		}
#else
		{
			return new Vec4(mValue.GetElement((int)SwizzleX), mValue.GetElement((int)SwizzleY), mValue.GetElement((int)SwizzleZ), mValue.GetElement((int)SwizzleW));
		}
#endif
	}

	/// <summary>Replicate the X component to all components</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec4 SplatX()
	{
#if JPH_USE_SSE
		{
			return Sse.Shuffle(mValue, mValue, (byte)((0 << 6) | (0 << 4) | (0 << 2) | 0));
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.DuplicateSelectedScalarToVector128(mValue, 0);
		}
#else
		{
			return new Vec4(mValue.GetElement(0), mValue.GetElement(0), mValue.GetElement(0), mValue.GetElement(0));
		}
#endif
	}

	/// <summary>Replicate the Y component to all components</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec4 SplatY()
	{
#if JPH_USE_SSE
		{
			return Sse.Shuffle(mValue, mValue, (byte)((1 << 6) | (1 << 4) | (1 << 2) | 1));
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.DuplicateSelectedScalarToVector128(mValue, 1);
		}
#else
		{
			return new Vec4(mValue.GetElement(1), mValue.GetElement(1), mValue.GetElement(1), mValue.GetElement(1));
		}
#endif
	}

	/// <summary>Replicate the Z component to all components</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec4 SplatZ()
	{
#if JPH_USE_SSE
		{
			return Sse.Shuffle(mValue, mValue, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2));
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.DuplicateSelectedScalarToVector128(mValue, 2);
		}
#else
		{
			return new Vec4(mValue.GetElement(2), mValue.GetElement(2), mValue.GetElement(2), mValue.GetElement(2));
		}
#endif
	}

	/// <summary>Replicate the W component to all components</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec4 SplatW()
	{
#if JPH_USE_SSE
		{
			return Sse.Shuffle(mValue, mValue, (byte)((3 << 6) | (3 << 4) | (3 << 2) | 3));
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.DuplicateSelectedScalarToVector128(mValue, 3);
		}
#else
		{
			return new Vec4(mValue.GetElement(3), mValue.GetElement(3), mValue.GetElement(3), mValue.GetElement(3));
		}
#endif
	}

	/// <summary>Replicate the X component to all components</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 SplatX3()
	{
#if JPH_USE_SSE
		{
			return Sse.Shuffle(mValue, mValue, (byte)((0 << 6) | (0 << 4) | (0 << 2) | 0));
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.DuplicateSelectedScalarToVector128(mValue, 0);
		}
#else
		{
			return new Vec3(mValue.GetElement(0), mValue.GetElement(0), mValue.GetElement(0));
		}
#endif
	}

	/// <summary>Replicate the Y component to all components</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 SplatY3()
	{
#if JPH_USE_SSE
		{
			return Sse.Shuffle(mValue, mValue, (byte)((1 << 6) | (1 << 4) | (1 << 2) | 1));
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.DuplicateSelectedScalarToVector128(mValue, 1);
		}
#else
		{
			return new Vec3(mValue.GetElement(1), mValue.GetElement(1), mValue.GetElement(1));
		}
#endif
	}

	/// <summary>Replicate the Z component to all components</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 SplatZ3()
	{
#if JPH_USE_SSE
		{
			return Sse.Shuffle(mValue, mValue, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2));
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.DuplicateSelectedScalarToVector128(mValue, 2);
		}
#else
		{
			return new Vec3(mValue.GetElement(2), mValue.GetElement(2), mValue.GetElement(2));
		}
#endif
	}

	/// <summary>Replicate the W component to all components</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 SplatW3()
	{
#if JPH_USE_SSE
		{
			return Sse.Shuffle(mValue, mValue, (byte)((3 << 6) | (3 << 4) | (3 << 2) | 3));
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.DuplicateSelectedScalarToVector128(mValue, 3);
		}
#else
		{
			return new Vec3(mValue.GetElement(3), mValue.GetElement(3), mValue.GetElement(3));
		}
#endif
	}

	/// <summary>Get index of component with lowest value</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly int GetLowestComponentIndex()
	{
		// Get the minimum value in all 4 components
		Vec4 value = Vec4.sMin(this, Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W, SWIZZLE_Z));
		value = Vec4.sMin(value, value.Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_X, SWIZZLE_Y));

		// Compare with the original vector to find which component is equal to the minimum value
		return (int)CountTrailingZeros((uint)Vec4.sEquals(this, value).GetTrues());
	}

	/// <summary>Get index of component with highest value</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly int GetHighestComponentIndex()
	{
		// Get the maximum value in all 4 components
		Vec4 value = Vec4.sMax(this, Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W, SWIZZLE_Z));
		value = Vec4.sMax(value, value.Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_X, SWIZZLE_Y));

		// Compare with the original vector to find which component is equal to the maximum value
		return (int)CountTrailingZeros((uint)Vec4.sEquals(this, value).GetTrues());
	}

	/// <summary>Return the absolute value of each of the components</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec4 Abs()
	{
#if JPH_USE_AVX512
		{
			return Avx512DQ.VL.Range(mValue, mValue, 0b1000);
		}
#elif JPH_USE_SSE
		{
			return Sse.Max(Sse.Subtract(Vector128<float>.Zero, mValue), mValue);
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.Abs(mValue);
		}
#else
		{
			return new Vec4(Math.Abs(mValue.GetElement(0)), Math.Abs(mValue.GetElement(1)), Math.Abs(mValue.GetElement(2)), Math.Abs(mValue.GetElement(3)));
		}
#endif
	}

	/// <summary>Reciprocal vector (1 / value) for each of the components</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec4 Reciprocal() => sOne() / mValue;

	/// <summary>Calculates inA * inB - inC * inD with more precision when FMA instructions are available. See DifferenceOfProducts.</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 sDifferenceOfProducts(Vec4Arg a, Vec4Arg b, Vec4Arg c, Vec4Arg d)
	{
#if JPH_USE_FMADD
		{
			Vec4 cd = c * d;
			Vec4 err = Vec4.sFusedMultiplyAdd(-c, d, cd);
			Vec4 dop = Vec4.sFusedMultiplyAdd(a, b, -cd);
			return dop + err;
		}
#else
		{
			return a * b - c * d;
		}
#endif
	}

	/// <summary>Dot product, returns the dot product in X, Y, Z and W components</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec4 DotV(Vec4Arg v2) => Vec4.sReplicate(Dot(v2));

	/// <summary>Dot product</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly float Dot(Vec4Arg v2) => (this * v2).ReduceSum();

	/// <summary>Squared length of vector</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly float LengthSq() => Dot(this);

	/// <summary>Length of vector</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly float Length() => JPH.Sqrt(LengthSq());

	/// <summary>Normalize vector</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec4 Normalized() => this / Length();

	/// <summary>Store 4 floats to memory</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly void StoreFloat4(out Float4 v)
	{
		// Port: out parameters are zeroed on entry, the source does not; every branch writes all four floats
		Unsafe.SkipInit(out v);
#if JPH_USE_SSE
		{
			mValue.StoreUnsafe(ref Unsafe.As<Float4, float>(ref v));
		}
#elif JPH_USE_NEON
		{
			mValue.StoreUnsafe(ref Unsafe.As<Float4, float>(ref v));
		}
#else
		{
			v.x = mValue.GetElement(0);
			v.y = mValue.GetElement(1);
			v.z = mValue.GetElement(2);
			v.w = mValue.GetElement(3);
		}
#endif
	}

	/// <summary>Convert each component from a float to an int</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly UVec4 ToInt()
	{
#if JPH_USE_SSE
		{
			return Sse2.ConvertToVector128Int32WithTruncation(mValue).AsUInt32();
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.ConvertToUInt32RoundToZero(mValue);
		}
#else
		{
			return new UVec4((uint32)mValue.GetElement(0), (uint32)mValue.GetElement(1), (uint32)mValue.GetElement(2), (uint32)mValue.GetElement(3));
		}
#endif
	}

	/// <summary>Reinterpret Vec4 as a UVec4 (doesn't change the bits)</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly UVec4 ReinterpretAsInt()
	{
#if JPH_USE_SSE
		{
			return new UVec4(mValue.AsUInt32());
		}
#elif JPH_USE_NEON
		{
			return mValue.AsUInt32();
		}
#else
		{
			return new UVec4(mValue.AsUInt32());
		}
#endif
	}

	/// <summary>Store if X is negative in bit 0, Y in bit 1, Z in bit 2 and W in bit 3</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly int GetSignBits()
	{
#if JPH_USE_SSE
		{
			return Sse.MoveMask(mValue);
		}
#elif JPH_USE_NEON
		{
			Vector128<int> shift = Vector128.Create(0, 1, 2, 3);
			return (int)AdvSimd.Arm64.AddAcross(AdvSimd.ShiftLogical(AdvSimd.ShiftRightLogical(mValue.AsUInt32(), 31), shift)).ToScalar();
		}
#else
		{
			return (float.IsNegative(mValue.GetElement(0))? 1 : 0) | (float.IsNegative(mValue.GetElement(1))? 2 : 0) | (float.IsNegative(mValue.GetElement(2))? 4 : 0) | (float.IsNegative(mValue.GetElement(3))? 8 : 0);
		}
#endif
	}

	/// <summary>Get the minimum of X, Y, Z and W</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly float ReduceMin()
	{
#if JPH_USE_NEON
		{
			return AdvSimd.Arm64.MinAcross(mValue).ToScalar();
		}
#else
		{
			Vec4 v = sMin(mValue, Swizzle(SWIZZLE_Y, SWIZZLE_UNUSED, SWIZZLE_W, SWIZZLE_UNUSED));
			v = sMin(v, v.Swizzle(SWIZZLE_Z, SWIZZLE_UNUSED, SWIZZLE_UNUSED, SWIZZLE_UNUSED));
			return v.GetX();
		}
#endif
	}

	/// <summary>Get the maximum of X, Y, Z and W</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly float ReduceMax()
	{
#if JPH_USE_NEON
		{
			return AdvSimd.Arm64.MaxAcross(mValue).ToScalar();
		}
#else
		{
			Vec4 v = sMax(mValue, Swizzle(SWIZZLE_Y, SWIZZLE_UNUSED, SWIZZLE_W, SWIZZLE_UNUSED));
			v = sMax(v, v.Swizzle(SWIZZLE_Z, SWIZZLE_UNUSED, SWIZZLE_UNUSED, SWIZZLE_UNUSED));
			return v.GetX();
		}
#endif
	}

	/// <summary>Sum X, Y, Z and W</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly float ReduceSum()
	{
#if JPH_USE_SSE4_1
		{
			Vector128<float> shuf = Sse3.MoveHighAndDuplicate(mValue); // [y, y, w, w]
			Vector128<float> sums = Sse.Add(mValue, shuf); // [x + y, y + y, z + w, w + w]
			shuf = Sse.MoveHighToLow(sums, sums); // [z + w, w + w, z + w, w + w]
			sums = Sse.Add(sums, shuf); // [(x + y) + (z + w), ...]
			return sums.ToScalar();
		}
#elif JPH_USE_NEON
		{
			Vector128<float> pairs = AdvSimd.Arm64.AddPairwise(mValue, mValue); // [x + y, z + w, x + y, z + w]
			return AdvSimd.Arm64.AddPairwise(pairs, pairs).ToScalar();
		}
#else
		{
			// Brackets placed so that the order is consistent with the vectorized version
			return (mValue.GetElement(0) + mValue.GetElement(1)) + (mValue.GetElement(2) + mValue.GetElement(3));
		}
#endif
	}

	/// <summary>Component wise square root</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec4 Sqrt()
	{
#if JPH_USE_SSE
		{
			return Sse.Sqrt(mValue);
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.Arm64.Sqrt(mValue);
		}
#else
		{
			return new Vec4(JPH.Sqrt(mValue.GetElement(0)), JPH.Sqrt(mValue.GetElement(1)), JPH.Sqrt(mValue.GetElement(2)), JPH.Sqrt(mValue.GetElement(3)));
		}
#endif
	}

	/// <summary>Get vector that contains the sign of each element (returns 1.0f if positive, -1.0f if negative)</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec4 GetSign()
	{
#if JPH_USE_AVX512
		{
			Vector128<float> one = Vector128.Create(1.0f);
			return Sse.Or(Avx512F.VL.Fixup(mValue, mValue, Vector128.Create(unchecked((int)0xA9A90100)), 0), one);
		}
#elif JPH_USE_SSE
		{
			Vector128<float> minus_one = Vector128.Create(-1.0f);
			Vector128<float> one = Vector128.Create(1.0f);
			return Sse.Or(Sse.And(mValue, minus_one), one);
		}
#elif JPH_USE_NEON
		{
			Vector128<float> minus_one = AdvSimd.DuplicateToVector128(-1.0f);
			Vector128<float> one = AdvSimd.DuplicateToVector128(1.0f);
			return AdvSimd.Or(AdvSimd.And(mValue.AsUInt32(), minus_one.AsUInt32()), one.AsUInt32()).AsSingle();
		}
#else
		{
			return new Vec4(float.IsNegative(mValue.GetElement(0))? -1.0f : 1.0f,
							float.IsNegative(mValue.GetElement(1))? -1.0f : 1.0f,
							float.IsNegative(mValue.GetElement(2))? -1.0f : 1.0f,
							float.IsNegative(mValue.GetElement(3))? -1.0f : 1.0f);
		}
#endif
	}

	/// <summary>Flips the signs of the components, e.g. FlipSign&lt;-1, 1, -1, 1&gt;() will flip the signs of the X and Z components</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec4 FlipSign(int X, int Y, int Z, int W) =>
		// static_assert(X == 1 || X == -1, "X must be 1 or -1");
		// static_assert(Y == 1 || Y == -1, "Y must be 1 or -1");
		// static_assert(Z == 1 || Z == -1, "Z must be 1 or -1");
		// static_assert(W == 1 || W == -1, "W must be 1 or -1");
		Vec4.sXor(this, new UVec4(X > 0 ? 0 : 0x80000000, Y > 0 ? 0 : 0x80000000, Z > 0 ? 0 : 0x80000000, W > 0 ? 0 : 0x80000000).ReinterpretAsFloat());

	/// <summary>Calculate the sine and cosine for each element of this vector (input in radians)</summary>
	// Port: kept out of line for the many callers; callers that are hot and small (the rotation steps of the constraint parts) use SinCosInlined.
	[MethodImpl(MethodImplOptions.NoInlining)]
	public readonly void SinCos(out Vec4 sin, out Vec4 cos) => SinCosInlined(out sin, out cos);

	/// <summary>Same as SinCos, forced inline</summary>
	// Port: the body of SinCos, so that the rotation steps of the constraint parts can inline it without growing every other caller.
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly void SinCosInlined(out Vec4 sin, out Vec4 cos)
	{
		// Implementation based on sinf.c from the cephes library, combines sinf and cosf in a single function, changes octants to quadrants and vectorizes it
		// Original implementation by Stephen L. Moshier (See: http://www.moshier.net/)

		// Make argument positive and remember sign for sin only since cos is symmetric around x (highest bit of a float is the sign bit)
		UVec4 sin_sign = UVec4.sAnd(ReinterpretAsInt(), UVec4.sReplicate(0x80000000U));
		Vec4 x = Vec4.sXor(this, sin_sign.ReinterpretAsFloat());

		// x / (PI / 2) rounded to nearest int gives us the quadrant closest to x
		UVec4 quadrant = (0.6366197723675814f * x + Vec4.sReplicate(0.5f)).ToInt();

		// Make x relative to the closest quadrant.
		// This does x = x - quadrant * PI / 2 using a two step Cody-Waite argument reduction.
		// This improves the accuracy of the result by avoiding loss of significant bits in the subtraction.
		// We start with x = x - quadrant * PI / 2, PI / 2 in hexadecimal notation is 0x3fc90fdb, we remove the lowest 16 bits to
		// get 0x3fc90000 (= 1.5703125) this means we can now multiply with a number of up to 2^16 without losing any bits.
		// This leaves us with: x = (x - quadrant * 1.5703125) - quadrant * (PI / 2 - 1.5703125).
		// PI / 2 - 1.5703125 in hexadecimal is 0x39fdaa22, stripping the lowest 12 bits we get 0x39fda000 (= 0.0004837512969970703125)
		// This leaves uw with: x = ((x - quadrant * 1.5703125) - quadrant * 0.0004837512969970703125) - quadrant * (PI / 2 - 1.5703125 - 0.0004837512969970703125)
		// See: https://stackoverflow.com/questions/42455143/sine-cosine-modular-extended-precision-arithmetic
		// After this we have x in the range [-PI / 4, PI / 4].
		Vec4 float_quadrant = quadrant.ToFloat();
		x = ((x - float_quadrant * 1.5703125f) - float_quadrant * 0.0004837512969970703125f) - float_quadrant * 7.549789948768648e-8f;

		// Calculate x2 = x^2
		Vec4 x2 = x * x;

		// Taylor expansion:
		// Cos(x) = 1 - x^2/2! + x^4/4! - x^6/6! + x^8/8! + ... = (((x2/8!- 1/6!) * x2 + 1/4!) * x2 - 1/2!) * x2 + 1
		Vec4 taylor_cos = ((2.443315711809948e-5f * x2 - Vec4.sReplicate(1.388731625493765e-3f)) * x2 + Vec4.sReplicate(4.166664568298827e-2f)) * x2 * x2 - 0.5f * x2 + Vec4.sOne();
		// Sin(x) = x - x^3/3! + x^5/5! - x^7/7! + ... = ((-x2/7! + 1/5!) * x2 - 1/3!) * x2 * x + x
		Vec4 taylor_sin = ((-1.9515295891e-4f * x2 + Vec4.sReplicate(8.3321608736e-3f)) * x2 - Vec4.sReplicate(1.6666654611e-1f)) * x2 * x + x;

		// The lowest 2 bits of quadrant indicate the quadrant that we are in.
		// Let x be the original input value and x' our value that has been mapped to the range [-PI / 4, PI / 4].
		// since cos(x) = sin(x - PI / 2) and since we want to use the Taylor expansion as close as possible to 0,
		// we can alternate between using the Taylor expansion for sin and cos according to the following table:
		//
		// quadrant	 sin(x)		 cos(x)
		// XXX00b	 sin(x')	 cos(x')
		// XXX01b	 cos(x')	-sin(x')
		// XXX10b	-sin(x')	-cos(x')
		// XXX11b	-cos(x')	 sin(x')
		//
		// So: sin_sign = bit2, cos_sign = bit1 ^ bit2, bit1 determines if we use sin or cos Taylor expansion
		UVec4 bit1 = quadrant.LogicalShiftLeft(31);
		UVec4 bit2 = UVec4.sAnd(quadrant.LogicalShiftLeft(30), UVec4.sReplicate(0x80000000U));

		// Select which one of the results is sin and which one is cos
		Vec4 s = Vec4.sSelect(taylor_sin, taylor_cos, bit1);
		Vec4 c = Vec4.sSelect(taylor_cos, taylor_sin, bit1);

		// Update the signs
		sin_sign = UVec4.sXor(sin_sign, bit2);
		UVec4 cos_sign = UVec4.sXor(bit1, bit2);

		// Correct the signs
		sin = Vec4.sXor(s, sin_sign.ReinterpretAsFloat());
		cos = Vec4.sXor(c, cos_sign.ReinterpretAsFloat());
	}

	/// <summary>Calculate the tangent for each element of this vector (input in radians)</summary>
	public readonly Vec4 Tan()
	{
		// Implementation based on tanf.c from the cephes library, see Vec4::SinCos for further details
		// Original implementation by Stephen L. Moshier (See: http://www.moshier.net/)

		// Make argument positive
		UVec4 tan_sign = UVec4.sAnd(ReinterpretAsInt(), UVec4.sReplicate(0x80000000U));
		Vec4 x = Vec4.sXor(this, tan_sign.ReinterpretAsFloat());

		// x / (PI / 2) rounded to nearest int gives us the quadrant closest to x
		UVec4 quadrant = (0.6366197723675814f * x + Vec4.sReplicate(0.5f)).ToInt();

		// Remap x to range [-PI / 4, PI / 4], see Vec4::SinCos
		Vec4 float_quadrant = quadrant.ToFloat();
		x = ((x - float_quadrant * 1.5703125f) - float_quadrant * 0.0004837512969970703125f) - float_quadrant * 7.549789948768648e-8f;

		// Calculate x2 = x^2
		Vec4 x2 = x * x;

		// Roughly equivalent to the Taylor expansion:
		// Tan(x) = x + x^3/3 + 2*x^5/15 + 17*x^7/315 + 62*x^9/2835 + ...
		Vec4 tan =
			(((((9.38540185543e-3f * x2 + Vec4.sReplicate(3.11992232697e-3f)) * x2 + Vec4.sReplicate(2.44301354525e-2f)) * x2
			+ Vec4.sReplicate(5.34112807005e-2f)) * x2 + Vec4.sReplicate(1.33387994085e-1f)) * x2 + Vec4.sReplicate(3.33331568548e-1f)) * x2 * x + x;

		// For the 2nd and 4th quadrant we need to invert the value
		UVec4 bit1 = quadrant.LogicalShiftLeft(31);
		tan = Vec4.sSelect(tan, Vec4.sReplicate(-1.0f) / (tan), bit1); // Add small epsilon to prevent div by zero, works because tan is always positive

		// Put the sign back
		return Vec4.sXor(tan, tan_sign.ReinterpretAsFloat());
	}

	/// <summary>Calculate the arc sine for each element of this vector (returns value in the range [-PI / 2, PI / 2])
	/// Note that all input values will be clamped to the range [-1, 1] and this function will not return NaNs like std::asin</summary>
	public readonly Vec4 ASin()
	{
		// Implementation based on asinf.c from the cephes library
		// Original implementation by Stephen L. Moshier (See: http://www.moshier.net/)

		// Make argument positive
		UVec4 asin_sign = UVec4.sAnd(ReinterpretAsInt(), UVec4.sReplicate(0x80000000U));
		Vec4 a = Vec4.sXor(this, asin_sign.ReinterpretAsFloat());

		// ASin is not defined outside the range [-1, 1] but it often happens that a value is slightly above 1 so we just clamp here
		a = Vec4.sMin(a, Vec4.sOne());

		// When |x| <= 0.5 we use the asin approximation as is
		Vec4 z1 = a * a;
		Vec4 x1 = a;

		// When |x| > 0.5 we use the identity asin(x) = PI / 2 - 2 * asin(sqrt((1 - x) / 2))
		Vec4 z2 = 0.5f * (Vec4.sOne() - a);
		Vec4 x2 = z2.Sqrt();

		// Select which of the two situations we have
		UVec4 greater = Vec4.sGreater(a, Vec4.sReplicate(0.5f));
		Vec4 z = Vec4.sSelect(z1, z2, greater);
		Vec4 x = Vec4.sSelect(x1, x2, greater);

		// Polynomial approximation of asin
		z = ((((4.2163199048e-2f * z + Vec4.sReplicate(2.4181311049e-2f)) * z + Vec4.sReplicate(4.5470025998e-2f)) * z + Vec4.sReplicate(7.4953002686e-2f)) * z + Vec4.sReplicate(1.6666752422e-1f)) * z * x + x;

		// If |x| > 0.5 we need to apply the remainder of the identity above
		z = Vec4.sSelect(z, Vec4.sReplicate(0.5f * JPH_PI) - (z + z), greater);

		// Put the sign back
		return Vec4.sXor(z, asin_sign.ReinterpretAsFloat());
	}

	/// <summary>Calculate the arc cosine for each element of this vector (returns value in the range [0, PI])
	/// Note that all input values will be clamped to the range [-1, 1] and this function will not return NaNs like std::acos</summary>
	public readonly Vec4 ACos() =>
		// Not the most accurate, but simple
		Vec4.sReplicate(0.5f * JPH_PI) - ASin();

	/// <summary>Calculate the arc tangent for each element of this vector (returns value in the range [-PI / 2, PI / 2])</summary>
	public readonly Vec4 ATan()
	{
		// Implementation based on atanf.c from the cephes library
		// Original implementation by Stephen L. Moshier (See: http://www.moshier.net/)

		// Make argument positive
		UVec4 atan_sign = UVec4.sAnd(ReinterpretAsInt(), UVec4.sReplicate(0x80000000U));
		Vec4 x = Vec4.sXor(this, atan_sign.ReinterpretAsFloat());
		Vec4 y = Vec4.sZero();

		// If x > Tan(PI / 8)
		UVec4 greater1 = Vec4.sGreater(x, Vec4.sReplicate(0.4142135623730950f));
		Vec4 x1 = (x - Vec4.sOne()) / (x + Vec4.sOne());

		// If x > Tan(3 * PI / 8)
		UVec4 greater2 = Vec4.sGreater(x, Vec4.sReplicate(2.414213562373095f));
		Vec4 x2 = Vec4.sReplicate(-1.0f) / (x); // Add small epsilon to prevent div by zero, works because x is always positive

		// Apply first if
		x = Vec4.sSelect(x, x1, greater1);
		y = Vec4.sSelect(y, Vec4.sReplicate(0.25f * JPH_PI), greater1);

		// Apply second if
		x = Vec4.sSelect(x, x2, greater2);
		y = Vec4.sSelect(y, Vec4.sReplicate(0.5f * JPH_PI), greater2);

		// Polynomial approximation
		Vec4 z = x * x;
		y += (((8.05374449538e-2f * z - Vec4.sReplicate(1.38776856032e-1f)) * z + Vec4.sReplicate(1.99777106478e-1f)) * z - Vec4.sReplicate(3.33329491539e-1f)) * z * x + x;

		// Put the sign back
		return Vec4.sXor(y, atan_sign.ReinterpretAsFloat());
	}

	/// <summary>Calculate the arc tangent of y / x using the signs of the arguments to determine the correct quadrant (returns value in the range [-PI, PI])</summary>
	public static Vec4 sATan2(Vec4Arg y, Vec4Arg x)
	{
		UVec4 sign_mask = UVec4.sReplicate(0x80000000U);

		// Determine absolute value and sign of y
		UVec4 y_sign = UVec4.sAnd(y.ReinterpretAsInt(), sign_mask);
		Vec4 y_abs = Vec4.sXor(y, y_sign.ReinterpretAsFloat());

		// Determine absolute value and sign of x
		UVec4 x_sign = UVec4.sAnd(x.ReinterpretAsInt(), sign_mask);
		Vec4 x_abs = Vec4.sXor(x, x_sign.ReinterpretAsFloat());

		// Always divide smallest / largest to avoid dividing by zero
		UVec4 x_is_numerator = Vec4.sLess(x_abs, y_abs);
		Vec4 numerator = Vec4.sSelect(y_abs, x_abs, x_is_numerator);
		Vec4 denominator = Vec4.sSelect(x_abs, y_abs, x_is_numerator);
		Vec4 atan = (numerator / denominator).ATan();

		// If we calculated x / y instead of y / x the result is PI / 2 - result (note that this is true because we know the result is positive because the input was positive)
		atan = Vec4.sSelect(atan, Vec4.sReplicate(0.5f * JPH_PI) - atan, x_is_numerator);

		// Now we need to map to the correct quadrant
		// x_sign	y_sign	result
		// +1		+1		atan
		// -1		+1		-atan + PI
		// -1		-1		atan - PI
		// +1		-1		-atan
		// This can be written as: x_sign * y_sign * (atan - (x_sign < 0? PI : 0))
		atan -= Vec4.sAnd(x_sign.ArithmeticShiftRight(31).ReinterpretAsFloat(), Vec4.sReplicate(JPH_PI));
		atan = Vec4.sXor(atan, UVec4.sXor(x_sign, y_sign).ReinterpretAsFloat());
		return atan;
	}

	/// <summary>Compress a unit vector to a 32 bit value, precision is around 0.5 * 10^-3</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly uint32 CompressUnitVector()
	{
		const float cOneOverSqrt2 = 0.70710678f;
		const uint cNumBits = 9;
		const uint cMask = (1 << (int)cNumBits) - 1;
		const uint cMaxValue = cMask - 1; // Need odd number of buckets to quantize to or else we can't encode 0
		const float cScale = (float)cMaxValue / (2.0f * cOneOverSqrt2);

		// Store sign bit
		Vec4 v = this;
		uint32 max_element = (uint32)v.Abs().GetHighestComponentIndex();
		uint32 value = 0;
		if (v[max_element] < 0.0f)
		{
			value = 0x80000000u;
			v = -v;
		}

		// Store highest component
		value |= max_element << 29;

		// Store the other three components in a compressed format
		UVec4 compressed = Vec4.sClamp((v + Vec4.sReplicate(cOneOverSqrt2)) * cScale + Vec4.sReplicate(0.5f), Vec4.sZero(), Vec4.sReplicate(cMaxValue)).ToInt();
		switch (max_element)
		{
		case 0:
			compressed = compressed.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_UNUSED);
			break;

		case 1:
			compressed = compressed.Swizzle(SWIZZLE_X, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_UNUSED);
			break;

		case 2:
			compressed = compressed.Swizzle(SWIZZLE_X, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_UNUSED);
			break;
		}

		value |= compressed.GetX();
		value |= compressed.GetY() << (int)cNumBits;
		value |= compressed.GetZ() << (int)(2 * cNumBits);
		return value;
	}

	/// <summary>Decompress a unit vector from a 32 bit value</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 sDecompressUnitVector(uint32 value)
	{
		const float cOneOverSqrt2 = 0.70710678f;
		const uint cNumBits = 9;
		const uint cMask = (1u << (int)cNumBits) - 1;
		const uint cMaxValue = cMask - 1; // Need odd number of buckets to quantize to or else we can't encode 0
		const int cHalfMaxValue = (int)(cMaxValue >> 1);
		const float cScale = 2.0f * cOneOverSqrt2 / (float)cMaxValue;

		// Restore three components
		Vec4 v = new Vec4((float)((int)(value & cMask) - cHalfMaxValue), (float)((int)((value >> (int)cNumBits) & cMask) - cHalfMaxValue), (float)((uint)(int)(value >> (int)(2 * cNumBits)) & cMask) - cHalfMaxValue, 0) * cScale;
		JPH.Assert(v.GetW() == 0.0f);

		// Restore the highest component
		v.SetW(JPH.Sqrt(((1.0f - v.LengthSq()) < 0.0f ? 0.0f : (1.0f - v.LengthSq()))));

		// Extract sign
		if ((value & 0x80000000u) != 0)
			v = -v;

		// Swizzle the components in place
		switch ((value >> 29) & 3)
		{
		case 0:
			v = v.Swizzle(SWIZZLE_W, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_Z);
			break;

		case 1:
			v = v.Swizzle(SWIZZLE_X, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_Z);
			break;

		case 2:
			v = v.Swizzle(SWIZZLE_X, SWIZZLE_Y, SWIZZLE_W, SWIZZLE_Z);
			break;
		}

		return v;
	}

	/// <summary>To String</summary>
	public static TextWriter WriteToStream(TextWriter stream, in Vec4 v)
	{
		stream.Write(v.mValue.GetElement(0).ToString("R", CultureInfo.InvariantCulture));
		stream.Write(", ");
		stream.Write(v.mValue.GetElement(1).ToString("R", CultureInfo.InvariantCulture));
		stream.Write(", ");
		stream.Write(v.mValue.GetElement(2).ToString("R", CultureInfo.InvariantCulture));
		stream.Write(", ");
		stream.Write(v.mValue.GetElement(3).ToString("R", CultureInfo.InvariantCulture));
		return stream;
	}

	public override readonly string ToString()
	{
		StringWriter writer = new(CultureInfo.InvariantCulture);
		WriteToStream(writer, this);
		return writer.ToString();
	}

	// union { Type mValue; float mF32[4]; }: mF32[i] is mValue.GetElement(i)
	public Vector128<float> mValue;
}
