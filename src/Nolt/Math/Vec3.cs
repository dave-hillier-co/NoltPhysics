// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System;
using System.Globalization;
using System.IO;
using System.Runtime.CompilerServices;
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.Arm;
using System.Runtime.Intrinsics.X86;

namespace Nolt;

/// <summary>
/// 3 component vector (stored as 4 vectors).
/// Note that we keep the 4th component the same as the 3rd component to avoid divisions by zero when JPH_FLOATING_POINT_EXCEPTIONS_ENABLED defined
/// </summary>
public struct Vec3 : IHashable
{
	// Underlying vector type
	// using Type = __m128;      (JPH_USE_SSE)
	// using Type = float32x4_t; (JPH_USE_NEON)
	// using Type = Vec4::Type;  (otherwise)
	// Type is replaced by Vector128<float>

	// Argument type
	// using ArgType = Vec3Arg;

	// Vec3() = default; ///< Intentionally not initialized for performance reasons
	// Vec3(const Vec3 &inRHS) = default;
	// Vec3 &operator = (const Vec3 &inRHS) = default;

	/// <summary>
	/// Constructor
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public Vec3(Vec4Arg inRHS)
	{
		mValue = sFixW(inRHS.mValue);
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public Vec3(Vector128<float> inRHS)
	{
		mValue = inRHS;
		CheckW();
	}

	public static implicit operator Vec3(Vector128<float> v) => new Vec3(v);

	/// <summary>
	/// Load 3 floats from memory
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public Vec3(in Float3 inV)
	{
#if JPH_USE_SSE
		{
			Vector128<float> x = Vector128.CreateScalar(inV.x);
			Vector128<float> y = Vector128.CreateScalar(inV.y);
			Vector128<float> z = Vector128.CreateScalar(inV.z);
			Vector128<float> xy = Sse.UnpackLow(x, y);
			mValue = Sse.Shuffle(xy, z, (byte)((0 << 6) | (0 << 4) | (1 << 2) | 0)); // Assure Z and W are the same
		}
#elif JPH_USE_NEON
		{
			Vector64<float> xy = Vector64.Create(inV.x, inV.y);
			Vector64<float> zz = AdvSimd.DuplicateToVector64(inV.z); // Assure Z and W are the same
			mValue = Vector128.Create(xy, zz);
		}
#else
		{
			mValue = mValue.WithElement(0, inV.x);
			mValue = mValue.WithElement(1, inV.y);
			mValue = mValue.WithElement(2, inV.z);
			mValue = mValue.WithElement(3, inV.z); // Not strictly needed when JPH_FLOATING_POINT_EXCEPTIONS_ENABLED is off but prevents warnings about uninitialized variables
		}
#endif
	}

	/// <summary>
	/// Create a vector from 3 components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public Vec3(float inX, float inY, float inZ)
	{
#if JPH_USE_SSE
		{
			mValue = Vector128.Create(inX, inY, inZ, inZ);
		}
#elif JPH_USE_NEON
		{
			// Perf: the source packs x and y in an integer register (vcreate_u32 of the bit patterns, then vcombine_u32), which
			// clang compiles to lane inserts and the JIT compiles literally; Vector128.Create puts the same bits in the same lanes
			mValue = Vector128.Create(inX, inY, inZ, inZ); // Assure Z and W are the same
		}
#else
		{
			mValue = mValue.WithElement(0, inX);
			mValue = mValue.WithElement(1, inY);
			mValue = mValue.WithElement(2, inZ);
			mValue = mValue.WithElement(3, inZ); // Not strictly needed when JPH_FLOATING_POINT_EXCEPTIONS_ENABLED is off but prevents warnings about uninitialized variables
		}
#endif
	}

	/// <summary>
	/// Vector with all zeros
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sZero()
	{
#if JPH_USE_SSE
		{
			return Vector128<float>.Zero;
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.DuplicateToVector128(0.0f);
		}
#else
		{
			return new Vec3(0, 0, 0);
		}
#endif
	}

	/// <summary>
	/// Vector with all ones
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sOne()
	{
		return sReplicate(1.0f);
	}

	/// <summary>
	/// Vector with all NaN's
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sNaN()
	{
		return sReplicate(float.NaN);
	}

	/// <summary>
	/// Vectors with the principal axis
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sAxisX() { return new Vec3(1, 0, 0); }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sAxisY() { return new Vec3(0, 1, 0); }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sAxisZ() { return new Vec3(0, 0, 1); }

	/// <summary>
	/// Replicate inV across all components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sReplicate(float inV)
	{
#if JPH_USE_SSE
		{
			return Vector128.Create(inV);
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.DuplicateToVector128(inV);
		}
#else
		{
			return new Vec3(inV, inV, inV);
		}
#endif
	}

	/// <summary>
	/// Load 3 floats from memory (reads 32 bits extra which it doesn't use)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sLoadFloat3Unsafe(in Float3 inV)
	{
		Vector128<float> v;
#if JPH_USE_SSE
		{
			v = Vector128.LoadUnsafe(ref Unsafe.AsRef(in inV.x));
		}
#elif JPH_USE_NEON
		{
			v = Vector128.LoadUnsafe(ref Unsafe.AsRef(in inV.x));
		}
#else
		{
			v = Vector128.Create(inV.x, inV.y, inV.z, 0.0f);
		}
#endif
		return sFixW(v);
	}

	/// <summary>
	/// Return the minimum value of each of the components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sMin(Vec3Arg inV1, Vec3Arg inV2)
	{
#if JPH_USE_SSE
		{
			return Sse.Min(inV1.mValue, inV2.mValue);
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.Min(inV1.mValue, inV2.mValue);
		}
#else
		{
			return new Vec3(inV2.mValue.GetElement(0) < inV1.mValue.GetElement(0) ? inV2.mValue.GetElement(0) : inV1.mValue.GetElement(0),
							inV2.mValue.GetElement(1) < inV1.mValue.GetElement(1) ? inV2.mValue.GetElement(1) : inV1.mValue.GetElement(1),
							inV2.mValue.GetElement(2) < inV1.mValue.GetElement(2) ? inV2.mValue.GetElement(2) : inV1.mValue.GetElement(2));
		}
#endif
	}

	/// <summary>
	/// Return the maximum of each of the components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sMax(Vec3Arg inV1, Vec3Arg inV2)
	{
#if JPH_USE_SSE
		{
			return Sse.Max(inV1.mValue, inV2.mValue);
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.Max(inV1.mValue, inV2.mValue);
		}
#else
		{
			return new Vec3(inV1.mValue.GetElement(0) < inV2.mValue.GetElement(0) ? inV2.mValue.GetElement(0) : inV1.mValue.GetElement(0),
							inV1.mValue.GetElement(1) < inV2.mValue.GetElement(1) ? inV2.mValue.GetElement(1) : inV1.mValue.GetElement(1),
							inV1.mValue.GetElement(2) < inV2.mValue.GetElement(2) ? inV2.mValue.GetElement(2) : inV1.mValue.GetElement(2));
		}
#endif
	}

	/// <summary>
	/// Clamp a vector between min and max (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sClamp(Vec3Arg inV, Vec3Arg inMin, Vec3Arg inMax)
	{
		return sMax(sMin(inV, inMax), inMin);
	}

	/// <summary>
	/// Equals (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 sEquals(Vec3Arg inV1, Vec3Arg inV2)
	{
#if JPH_USE_SSE
		{
			return Sse.CompareEqual(inV1.mValue, inV2.mValue).AsUInt32();
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.CompareEqual(inV1.mValue, inV2.mValue).AsUInt32();
		}
#else
		{
			uint32 z = inV1.mValue.GetElement(2) == inV2.mValue.GetElement(2) ? 0xffffffffu : 0;
			return new UVec4(inV1.mValue.GetElement(0) == inV2.mValue.GetElement(0) ? 0xffffffffu : 0,
							 inV1.mValue.GetElement(1) == inV2.mValue.GetElement(1) ? 0xffffffffu : 0,
							 z,
							 z);
		}
#endif
	}

	/// <summary>
	/// Less than (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 sLess(Vec3Arg inV1, Vec3Arg inV2)
	{
#if JPH_USE_SSE
		{
			return Sse.CompareLessThan(inV1.mValue, inV2.mValue).AsUInt32();
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.CompareLessThan(inV1.mValue, inV2.mValue).AsUInt32();
		}
#else
		{
			uint32 z = inV1.mValue.GetElement(2) < inV2.mValue.GetElement(2) ? 0xffffffffu : 0;
			return new UVec4(inV1.mValue.GetElement(0) < inV2.mValue.GetElement(0) ? 0xffffffffu : 0,
							 inV1.mValue.GetElement(1) < inV2.mValue.GetElement(1) ? 0xffffffffu : 0,
							 z,
							 z);
		}
#endif
	}

	/// <summary>
	/// Less than or equal (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 sLessOrEqual(Vec3Arg inV1, Vec3Arg inV2)
	{
#if JPH_USE_SSE
		{
			return Sse.CompareLessThanOrEqual(inV1.mValue, inV2.mValue).AsUInt32();
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.CompareLessThanOrEqual(inV1.mValue, inV2.mValue).AsUInt32();
		}
#else
		{
			uint32 z = inV1.mValue.GetElement(2) <= inV2.mValue.GetElement(2) ? 0xffffffffu : 0;
			return new UVec4(inV1.mValue.GetElement(0) <= inV2.mValue.GetElement(0) ? 0xffffffffu : 0,
							 inV1.mValue.GetElement(1) <= inV2.mValue.GetElement(1) ? 0xffffffffu : 0,
							 z,
							 z);
		}
#endif
	}

	/// <summary>
	/// Greater than (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 sGreater(Vec3Arg inV1, Vec3Arg inV2)
	{
#if JPH_USE_SSE
		{
			return Sse.CompareGreaterThan(inV1.mValue, inV2.mValue).AsUInt32();
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.CompareGreaterThan(inV1.mValue, inV2.mValue).AsUInt32();
		}
#else
		{
			uint32 z = inV1.mValue.GetElement(2) > inV2.mValue.GetElement(2) ? 0xffffffffu : 0;
			return new UVec4(inV1.mValue.GetElement(0) > inV2.mValue.GetElement(0) ? 0xffffffffu : 0,
							 inV1.mValue.GetElement(1) > inV2.mValue.GetElement(1) ? 0xffffffffu : 0,
							 z,
							 z);
		}
#endif
	}

	/// <summary>
	/// Greater than or equal (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 sGreaterOrEqual(Vec3Arg inV1, Vec3Arg inV2)
	{
#if JPH_USE_SSE
		{
			return Sse.CompareGreaterThanOrEqual(inV1.mValue, inV2.mValue).AsUInt32();
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.CompareGreaterThanOrEqual(inV1.mValue, inV2.mValue).AsUInt32();
		}
#else
		{
			uint32 z = inV1.mValue.GetElement(2) >= inV2.mValue.GetElement(2) ? 0xffffffffu : 0;
			return new UVec4(inV1.mValue.GetElement(0) >= inV2.mValue.GetElement(0) ? 0xffffffffu : 0,
							 inV1.mValue.GetElement(1) >= inV2.mValue.GetElement(1) ? 0xffffffffu : 0,
							 z,
							 z);
		}
#endif
	}

	/// <summary>
	/// Calculates inMul1 * inMul2 + inAdd
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sFusedMultiplyAdd(Vec3Arg inMul1, Vec3Arg inMul2, Vec3Arg inAdd)
	{
#if JPH_USE_FMADD
#if JPH_USE_AVX2
		{
			return Fma.MultiplyAdd(inMul1.mValue, inMul2.mValue, inAdd.mValue);
		}
#elif JPH_USE_NEON
		{
			// Port: vfmaq_f32(add, mul1, mul2) is AdvSimd.FusedMultiplyAdd(add, mul1, mul2)
			return AdvSimd.FusedMultiplyAdd(inAdd.mValue, inMul1.mValue, inMul2.mValue);
		}
#else
		{
			// Port: the source falls back to a separate multiply and add here (its JPH_USE_FMADD implies the instruction); a build without the vector instruction fuses per component so that JPH_USE_FMADD always means fused
			return new Vec3(MathF.FusedMultiplyAdd(inMul1.mValue.GetElement(0), inMul2.mValue.GetElement(0), inAdd.mValue.GetElement(0)), MathF.FusedMultiplyAdd(inMul1.mValue.GetElement(1), inMul2.mValue.GetElement(1), inAdd.mValue.GetElement(1)), MathF.FusedMultiplyAdd(inMul1.mValue.GetElement(2), inMul2.mValue.GetElement(2), inAdd.mValue.GetElement(2)));
		}
#endif
#else
		{
			return inMul1 * inMul2 + inAdd;
		}
#endif
	}

	/// <summary>
	/// Component wise select, returns inNotSet when highest bit of inControl = 0 and inSet when highest bit of inControl = 1
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sSelect(Vec3Arg inNotSet, Vec3Arg inSet, UVec4Arg inControl)
	{
#if JPH_USE_SSE4_1
		{
			Vector128<float> v = Sse41.BlendVariable(inNotSet.mValue, inSet.mValue, inControl.mValue.AsSingle());
			return sFixW(v);
		}
#elif JPH_USE_SSE
		{
			Vector128<float> is_set = Sse2.ShiftRightArithmetic(inControl.mValue.AsInt32(), 31).AsSingle();
			Vector128<float> v = Sse.Or(Sse.And(is_set, inSet.mValue), Sse.AndNot(is_set, inNotSet.mValue));
			return sFixW(v);
		}
#elif JPH_USE_NEON
		{
			Vector128<float> v = AdvSimd.BitwiseSelect(AdvSimd.ShiftRightArithmetic(inControl.mValue.AsInt32(), 31).AsSingle(), inSet.mValue, inNotSet.mValue);
			return sFixW(v);
		}
#else
		{
			Vec3 result = new Vec3();
			for (int i = 0; i < 3; i++)
				result.mValue = result.mValue.WithElement(i, (inControl.mValue.GetElement(i) & 0x80000000u) != 0 ? inSet.mValue.GetElement(i) : inNotSet.mValue.GetElement(i));
			return result;
		}
#endif
	}

	/// <summary>
	/// Logical or (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sOr(Vec3Arg inV1, Vec3Arg inV2)
	{
#if JPH_USE_SSE
		{
			return Sse.Or(inV1.mValue, inV2.mValue);
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.Or(inV1.mValue.AsUInt32(), inV2.mValue.AsUInt32()).AsSingle();
		}
#else
		{
			return new Vec3(UVec4.sOr(inV1.ReinterpretAsInt(), inV2.ReinterpretAsInt()).ReinterpretAsFloat());
		}
#endif
	}

	/// <summary>
	/// Logical xor (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sXor(Vec3Arg inV1, Vec3Arg inV2)
	{
#if JPH_USE_SSE
		{
			return Sse.Xor(inV1.mValue, inV2.mValue);
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.Xor(inV1.mValue.AsUInt32(), inV2.mValue.AsUInt32()).AsSingle();
		}
#else
		{
			return new Vec3(UVec4.sXor(inV1.ReinterpretAsInt(), inV2.ReinterpretAsInt()).ReinterpretAsFloat());
		}
#endif
	}

	/// <summary>
	/// Logical and (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sAnd(Vec3Arg inV1, Vec3Arg inV2)
	{
#if JPH_USE_SSE
		{
			return Sse.And(inV1.mValue, inV2.mValue);
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.And(inV1.mValue.AsUInt32(), inV2.mValue.AsUInt32()).AsSingle();
		}
#else
		{
			return new Vec3(UVec4.sAnd(inV1.ReinterpretAsInt(), inV2.ReinterpretAsInt()).ReinterpretAsFloat());
		}
#endif
	}

	/// <summary>
	/// Get unit vector given spherical coordinates
	/// inTheta \f$\in [0, \pi]\f$ is angle between vector and z-axis
	/// inPhi \f$\in [0, 2 \pi]\f$ is the angle in the xy-plane starting from the x axis and rotating counter clockwise around the z-axis
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sUnitSpherical(float inTheta, float inPhi)
	{
		Vec4 s = new Vec4(), c = new Vec4();
		new Vec4(inTheta, inPhi, 0, 0).SinCos(out s, out c);
		return new Vec3(s.GetX() * c.GetY(), s.GetX() * s.GetY(), c.GetX());
	}

	private static void sAddVertex(ref StaticArray<Vec3, Storage_1026<Vec3>> ioVertices, Vec3Arg inVertex)
	{
		bool found = false;
		foreach (ref readonly Vec3 v in ioVertices.AsSpan())
			if (v.IsClose(inVertex, 1.0e-6f))
			{
				found = true;
				break;
			}
		if (!found)
			ioVertices.push_back(inVertex);
	}

	private static void sCreateVertices(ref StaticArray<Vec3, Storage_1026<Vec3>> ioVertices, Vec3Arg inDir1, Vec3Arg inDir2, Vec3Arg inDir3, int inLevel)
	{
		Vec3 center1 = (inDir1 + inDir2).Normalized();
		Vec3 center2 = (inDir2 + inDir3).Normalized();
		Vec3 center3 = (inDir3 + inDir1).Normalized();

		sAddVertex(ref ioVertices, center1);
		sAddVertex(ref ioVertices, center2);
		sAddVertex(ref ioVertices, center3);

		if (inLevel > 0)
		{
			int new_level = inLevel - 1;
			sCreateVertices(ref ioVertices, inDir1, center1, center3, new_level);
			sCreateVertices(ref ioVertices, center1, center2, center3, new_level);
			sCreateVertices(ref ioVertices, center1, inDir2, center2, new_level);
			sCreateVertices(ref ioVertices, center3, center2, inDir3, new_level);
		}
	}

	/// <summary>
	/// A set of vectors uniformly spanning the surface of a unit sphere, usable for debug purposes
	/// </summary>
	public static readonly StaticArray<Vec3, Storage_1026<Vec3>> sUnitSphere = ((Func<StaticArray<Vec3, Storage_1026<Vec3>>>)(() =>
	{

		const int level = 3;

		StaticArray<Vec3, Storage_1026<Vec3>> verts = new StaticArray<Vec3, Storage_1026<Vec3>>();

		// Add unit axis
		verts.push_back(Vec3.sAxisX());
		verts.push_back(-Vec3.sAxisX());
		verts.push_back(Vec3.sAxisY());
		verts.push_back(-Vec3.sAxisY());
		verts.push_back(Vec3.sAxisZ());
		verts.push_back(-Vec3.sAxisZ());

		// Subdivide
		sCreateVertices(ref verts, Vec3.sAxisX(), Vec3.sAxisY(), Vec3.sAxisZ(), level);
		sCreateVertices(ref verts, -Vec3.sAxisX(), Vec3.sAxisY(), Vec3.sAxisZ(), level);
		sCreateVertices(ref verts, Vec3.sAxisX(), -Vec3.sAxisY(), Vec3.sAxisZ(), level);
		sCreateVertices(ref verts, -Vec3.sAxisX(), -Vec3.sAxisY(), Vec3.sAxisZ(), level);
		sCreateVertices(ref verts, Vec3.sAxisX(), Vec3.sAxisY(), -Vec3.sAxisZ(), level);
		sCreateVertices(ref verts, -Vec3.sAxisX(), Vec3.sAxisY(), -Vec3.sAxisZ(), level);
		sCreateVertices(ref verts, Vec3.sAxisX(), -Vec3.sAxisY(), -Vec3.sAxisZ(), level);
		sCreateVertices(ref verts, -Vec3.sAxisX(), -Vec3.sAxisY(), -Vec3.sAxisZ(), level);

		return verts;
	}))();

	/// <summary>
	/// Get random unit vector
	/// </summary>
	public static Vec3 sRandom<Random>(Random inRandom) where Random : class, IRandomEngine
	{
		// Generating uniform unit random vectors in Rn - Andersen Ang
		// See: https://angms.science/doc/RM/randUnitVec.pdf
		float z = -1.0f + 2.0f * (float)(inRandom.Invoke() - inRandom.min()) / (float)(inRandom.max() - inRandom.min());
		float r = JPH.Sqrt(1.0f - Square(z));
		float theta = 2.0f * JPH_PI * (float)(inRandom.Invoke() - inRandom.min()) / (float)(inRandom.max() - inRandom.min());
		Vec4 s = new Vec4(), c = new Vec4();
		Vec4.sReplicate(theta).SinCos(out s, out c);
		return new Vec3(r * s.GetX(), r * c.GetX(), z);
	}

	/// <summary>
	/// Get individual components
	/// </summary>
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

	/// <summary>
	/// Set individual components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetX(float inX) { mValue = mValue.WithElement(0, inX); }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetY(float inY) { mValue = mValue.WithElement(1, inY); }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetZ(float inZ) { mValue = mValue.WithElement(3, inZ); mValue = mValue.WithElement(2, inZ); } // Assure Z and W are the same

	/// <summary>
	/// Set all components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void Set(float inX, float inY, float inZ) { this = new Vec3(inX, inY, inZ); }

	/// <summary>
	/// Get float component by index
	/// </summary>
	public readonly float this[uint inCoordinate]
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		get { JPH.Assert(inCoordinate < 3); return mValue.GetElement((int)inCoordinate); }
	}

	/// <summary>
	/// Set float component by index
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetComponent(uint inCoordinate, float inValue) { JPH.Assert(inCoordinate < 3); mValue = mValue.WithElement((int)inCoordinate, inValue); mValue = sFixW(mValue); } // Assure Z and W are the same

	/// <summary>
	/// Comparison
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool operator ==(Vec3 inLHS, Vec3Arg inV2)
	{
		return sEquals(inLHS, inV2).TestAllXYZTrue();
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool operator !=(Vec3 inLHS, Vec3Arg inV2) { return !(inLHS == inV2); }

	public override readonly bool Equals(object obj) { return obj is Vec3 other && this == other; }

	public override readonly int GetHashCode() { return (int)GetHash(); }

	/// <summary>
	/// Test if two vectors are close
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool IsClose(Vec3Arg inV2, float inMaxDistSq = 1.0e-12f)
	{
		return (inV2 - this).LengthSq() <= inMaxDistSq;
	}

	/// <summary>
	/// Test if vector is near zero
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool IsNearZero(float inMaxDistSq = 1.0e-12f)
	{
		return LengthSq() <= inMaxDistSq;
	}

	/// <summary>
	/// Test if length^2 of this vector is within the range [1 - inTolerance, 1 + inTolerance]
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool IsNormalized(float inTolerance = 1.0e-6f)
	{
		return Math.Abs(LengthSq() - 1.0f) <= inTolerance;
	}

	/// <summary>
	/// Test if vector contains NaN elements
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool IsNaN()
	{
#if JPH_USE_AVX512
		{
			return float.IsNaN(mValue.GetElement(0)) || float.IsNaN(mValue.GetElement(1)) || float.IsNaN(mValue.GetElement(2));
		}
#elif JPH_USE_SSE
		{
			return (Sse.MoveMask(Sse.CompareUnordered(mValue, mValue)) & 0x7) != 0;
		}
#elif JPH_USE_NEON
		{
			Vector128<uint> mask = Vector128.Create(1u, 1u, 1u, 0u);
			Vector128<uint> is_equal = AdvSimd.CompareEqual(mValue, mValue).AsUInt32(); // If a number is not equal to itself it's a NaN
			return AdvSimd.Arm64.AddAcross(AdvSimd.And(is_equal, mask)).ToScalar() != 3;
		}
#else
		{
			return float.IsNaN(mValue.GetElement(0)) || float.IsNaN(mValue.GetElement(1)) || float.IsNaN(mValue.GetElement(2));
		}
#endif
	}

	/// <summary>
	/// Multiply two float vectors (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 operator *(Vec3 inLHS, Vec3Arg inV2)
	{
#if JPH_USE_SSE
		{
			return Sse.Multiply(inLHS.mValue, inV2.mValue);
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.Multiply(inLHS.mValue, inV2.mValue);
		}
#else
		{
			return new Vec3(inLHS.mValue.GetElement(0) * inV2.mValue.GetElement(0), inLHS.mValue.GetElement(1) * inV2.mValue.GetElement(1), inLHS.mValue.GetElement(2) * inV2.mValue.GetElement(2));
		}
#endif
	}

	/// <summary>
	/// Multiply vector with float
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 operator *(Vec3 inLHS, float inV2)
	{
#if JPH_USE_SSE
		{
			return Sse.Multiply(inLHS.mValue, Vector128.Create(inV2));
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.MultiplyByScalar(inLHS.mValue, Vector64.CreateScalarUnsafe(inV2)); // vmulq_n_f32
		}
#else
		{
			return new Vec3(inLHS.mValue.GetElement(0) * inV2, inLHS.mValue.GetElement(1) * inV2, inLHS.mValue.GetElement(2) * inV2);
		}
#endif
	}

	/// <summary>
	/// Multiply vector with float
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 operator *(float inV1, Vec3Arg inV2)
	{
#if JPH_USE_SSE
		{
			return Sse.Multiply(Vector128.Create(inV1), inV2.mValue);
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.MultiplyByScalar(inV2.mValue, Vector64.CreateScalarUnsafe(inV1)); // vmulq_n_f32(inV2.mValue, inV1)
		}
#else
		{
			return new Vec3(inV1 * inV2.mValue.GetElement(0), inV1 * inV2.mValue.GetElement(1), inV1 * inV2.mValue.GetElement(2));
		}
#endif
	}

	/// <summary>
	/// Divide vector by float
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 operator /(Vec3 inLHS, float inV2)
	{
#if JPH_USE_SSE
		{
			return Sse.Divide(inLHS.mValue, Vector128.Create(inV2));
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.Arm64.Divide(inLHS.mValue, AdvSimd.DuplicateToVector128(inV2));
		}
#else
		{
			return new Vec3(inLHS.mValue.GetElement(0) / inV2, inLHS.mValue.GetElement(1) / inV2, inLHS.mValue.GetElement(2) / inV2);
		}
#endif
	}

	// Multiply vector with float
	// JPH_INLINE Vec3 &operator *= (float inV2);

	// Multiply vector with vector
	// JPH_INLINE Vec3 &operator *= (Vec3Arg inV2);

	// Divide vector by float
	// JPH_INLINE Vec3 &operator /= (float inV2);

	/// <summary>
	/// Add two float vectors (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 operator +(Vec3 inLHS, Vec3Arg inV2)
	{
#if JPH_USE_SSE
		{
			return Sse.Add(inLHS.mValue, inV2.mValue);
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.Add(inLHS.mValue, inV2.mValue);
		}
#else
		{
			return new Vec3(inLHS.mValue.GetElement(0) + inV2.mValue.GetElement(0), inLHS.mValue.GetElement(1) + inV2.mValue.GetElement(1), inLHS.mValue.GetElement(2) + inV2.mValue.GetElement(2));
		}
#endif
	}

	// Add two float vectors (component wise)
	// JPH_INLINE Vec3 &operator += (Vec3Arg inV2);

	/// <summary>
	/// Negate
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 operator -(Vec3 inLHS)
	{
#if JPH_USE_SSE
		{
			return Sse.Subtract(Vector128<float>.Zero, inLHS.mValue);
		}
#elif JPH_USE_NEON
		{
#if JPH_CROSS_PLATFORM_DETERMINISTIC
			{
				return AdvSimd.Subtract(AdvSimd.DuplicateToVector128(0.0f), inLHS.mValue);
			}
#else
			{
				return AdvSimd.Negate(inLHS.mValue);
			}
#endif
		}
#else
		{
#if JPH_CROSS_PLATFORM_DETERMINISTIC
			{
				return new Vec3(0.0f - inLHS.mValue.GetElement(0), 0.0f - inLHS.mValue.GetElement(1), 0.0f - inLHS.mValue.GetElement(2));
			}
#else
			{
				return new Vec3(-inLHS.mValue.GetElement(0), -inLHS.mValue.GetElement(1), -inLHS.mValue.GetElement(2));
			}
#endif
		}
#endif
	}

	/// <summary>
	/// Subtract two float vectors (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 operator -(Vec3 inLHS, Vec3Arg inV2)
	{
#if JPH_USE_SSE
		{
			return Sse.Subtract(inLHS.mValue, inV2.mValue);
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.Subtract(inLHS.mValue, inV2.mValue);
		}
#else
		{
			return new Vec3(inLHS.mValue.GetElement(0) - inV2.mValue.GetElement(0), inLHS.mValue.GetElement(1) - inV2.mValue.GetElement(1), inLHS.mValue.GetElement(2) - inV2.mValue.GetElement(2));
		}
#endif
	}

	// Subtract two float vectors (component wise)
	// JPH_INLINE Vec3 &operator -= (Vec3Arg inV2);

	/// <summary>
	/// Divide (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 operator /(Vec3 inLHS, Vec3Arg inV2)
	{
		inV2.CheckW(); // Check W equals Z to avoid div by zero
#if JPH_USE_SSE
		{
			return Sse.Divide(inLHS.mValue, inV2.mValue);
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.Arm64.Divide(inLHS.mValue, inV2.mValue);
		}
#else
		{
			return new Vec3(inLHS.mValue.GetElement(0) / inV2.mValue.GetElement(0), inLHS.mValue.GetElement(1) / inV2.mValue.GetElement(1), inLHS.mValue.GetElement(2) / inV2.mValue.GetElement(2));
		}
#endif
	}

	/// <summary>
	/// Swizzle the elements in inV
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 Swizzle(uint32 SwizzleX, uint32 SwizzleY, uint32 SwizzleZ)
	{
		// static_assert(SwizzleX <= 3, "SwizzleX template parameter out of range");
		// static_assert(SwizzleY <= 3, "SwizzleY template parameter out of range");
		// static_assert(SwizzleZ <= 3, "SwizzleZ template parameter out of range");

#if JPH_USE_SSE
		{
			return Sse.Shuffle(mValue, mValue, (byte)((SwizzleZ << 6) | (SwizzleZ << 4) | (SwizzleY << 2) | SwizzleX)); // Assure Z and W are the same
		}
#elif JPH_USE_NEON
		{
			return Vector128.Shuffle(mValue, Vector128.Create((int)SwizzleX, (int)SwizzleY, (int)SwizzleZ, (int)SwizzleZ));
		}
#else
		{
			return new Vec3(mValue.GetElement((int)SwizzleX), mValue.GetElement((int)SwizzleY), mValue.GetElement((int)SwizzleZ));
		}
#endif
	}

	/// <summary>
	/// Replicate the X component to all components
	/// </summary>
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

	/// <summary>
	/// Replicate the Y component to all components
	/// </summary>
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

	/// <summary>
	/// Replicate the Z component to all components
	/// </summary>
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

	/// <summary>
	/// Get index of component with lowest value
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly int GetLowestComponentIndex()
	{
		return GetX() < GetY() ? (GetZ() < GetX() ? 2 : 0) : (GetZ() < GetY() ? 2 : 1);
	}

	/// <summary>
	/// Get index of component with highest value
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly int GetHighestComponentIndex()
	{
		return GetX() > GetY() ? (GetZ() > GetX() ? 2 : 0) : (GetZ() > GetY() ? 2 : 1);
	}

	/// <summary>
	/// Return the absolute value of each of the components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 Abs()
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
			return new Vec3(Math.Abs(mValue.GetElement(0)), Math.Abs(mValue.GetElement(1)), Math.Abs(mValue.GetElement(2)));
		}
#endif
	}

	/// <summary>
	/// Reciprocal vector (1 / value) for each of the components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 Reciprocal()
	{
		return sOne() / mValue;
	}

	/// <summary>
	/// Calculates inA * inB - inC * inD with more precision when FMA instructions are available. See DifferenceOfProducts.
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sDifferenceOfProducts(Vec3Arg inA, Vec3Arg inB, Vec3Arg inC, Vec3Arg inD)
	{
#if JPH_USE_FMADD
		{
			Vec3 cd = inC * inD;
			Vec3 err = Vec3.sFusedMultiplyAdd(-inC, inD, cd);
			Vec3 dop = Vec3.sFusedMultiplyAdd(inA, inB, -cd);
			return dop + err;
		}
#else
		{
			return inA * inB - inC * inD;
		}
#endif
	}

	/// <summary>
	/// Cross product
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 Cross(Vec3Arg inV2)
	{
#if JPH_USE_SSE
		{
			Vector128<float> t1 = Sse.Shuffle(inV2.mValue, inV2.mValue, (byte)((0 << 6) | (0 << 4) | (2 << 2) | 1)); // Assure Z and W are the same
			t1 = Sse.Multiply(t1, mValue);
			Vector128<float> t2 = Sse.Shuffle(mValue, mValue, (byte)((0 << 6) | (0 << 4) | (2 << 2) | 1)); // Assure Z and W are the same
			t2 = Sse.Multiply(t2, inV2.mValue);
			Vector128<float> t3 = Sse.Subtract(t1, t2);
			return Sse.Shuffle(t3, t3, (byte)((0 << 6) | (0 << 4) | (2 << 2) | 1)); // Assure Z and W are the same
		}
#elif JPH_USE_NEON
		{
			Vector128<float> t1 = Vector128.Shuffle(inV2.mValue, Vector128.Create(1, 2, 0, 0)); // Assure Z and W are the same
			t1 = AdvSimd.Multiply(t1, mValue);
			Vector128<float> t2 = Vector128.Shuffle(mValue, Vector128.Create(1, 2, 0, 0)); // Assure Z and W are the same
			t2 = AdvSimd.Multiply(t2, inV2.mValue);
			Vector128<float> t3 = AdvSimd.Subtract(t1, t2);
			return Vector128.Shuffle(t3, Vector128.Create(1, 2, 0, 0)); // Assure Z and W are the same
		}
#else
		{
			return new Vec3(mValue.GetElement(1) * inV2.mValue.GetElement(2) - mValue.GetElement(2) * inV2.mValue.GetElement(1),
							mValue.GetElement(2) * inV2.mValue.GetElement(0) - mValue.GetElement(0) * inV2.mValue.GetElement(2),
							mValue.GetElement(0) * inV2.mValue.GetElement(1) - mValue.GetElement(1) * inV2.mValue.GetElement(0));
		}
#endif
	}

	/// <summary>
	/// Cross product (more precise version when FMA is available)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 CrossPrecise(Vec3Arg inV2)
	{
		return sDifferenceOfProducts(this, inV2.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X), Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X), inV2).Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X);
	}

	/// <summary>
	/// Dot product, returns the dot product in X, Y and Z components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 DotV(Vec3Arg inV2)
	{
		return Vec3.sReplicate(Dot(inV2));
	}

	/// <summary>
	/// Dot product, returns the dot product in X, Y, Z and W components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec4 DotV4(Vec3Arg inV2)
	{
		return Vec4.sReplicate(Dot(inV2));
	}

	/// <summary>
	/// Dot product
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly float Dot(Vec3Arg inV2)
	{
		return (this * inV2).ReduceSum();
	}

	/// <summary>
	/// Squared length of vector
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly float LengthSq()
	{
		return Dot(this);
	}

	/// <summary>
	/// Length of vector
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly float Length()
	{
		return JPH.Sqrt(LengthSq());
	}

	/// <summary>
	/// Normalize vector
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 Normalized()
	{
		return this / Length();
	}

	/// <summary>
	/// Normalize vector or return inZeroValue if the length of the vector is zero
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 NormalizedOr(Vec3Arg inZeroValue)
	{
#if JPH_USE_SSE4_1
		{
			Vector128<float> mul = Sse.Multiply(mValue, mValue);
			Vector128<float> shuf = Sse3.MoveHighAndDuplicate(mul);
			Vector128<float> sums = Sse.Add(mul, shuf);
			shuf = Sse.MoveHighToLow(mul, mul);
			sums = Sse.Add(sums, shuf);
			Vector128<float> len_sq = Sse.Shuffle(sums, sums, (byte)((0 << 6) | (0 << 4) | (0 << 2) | 0));
			// clang with '-ffast-math' (which you should not use!) can generate _mm_rsqrt_ps
			// instructions which produce INFs/NaNs when they get a denormal float as input.
			// We therefore treat denormals as zero here.
			Vector128<float> is_zero = Sse.CompareLessThanOrEqual(len_sq, Vector128.Create(FLT_MIN));
			return Sse41.BlendVariable(Sse.Divide(mValue, Sse.Sqrt(len_sq)), inZeroValue.mValue, is_zero);
		}
#elif JPH_USE_NEON
		{
			Vector128<float> mul = AdvSimd.Multiply(mValue, mValue);
			mul = AdvSimd.Insert(mul, 3, 0.0f);
			Vector128<float> pairs = AdvSimd.Arm64.AddPairwise(mul, mul); // vaddvq_f32: [x + y, z + w, x + y, z + w], then (x + y) + (z + w)
			Vector128<float> len_sq = AdvSimd.DuplicateToVector128(AdvSimd.Arm64.AddPairwise(pairs, pairs).ToScalar());
			Vector128<uint> is_zero = AdvSimd.CompareLessThanOrEqual(len_sq, AdvSimd.DuplicateToVector128(FLT_MIN)).AsUInt32();
			return AdvSimd.BitwiseSelect(is_zero.AsSingle(), inZeroValue.mValue, AdvSimd.Arm64.Divide(mValue, AdvSimd.Arm64.Sqrt(len_sq)));
		}
#else
		{
			float len_sq = LengthSq();
			if (len_sq <= FLT_MIN)
				return inZeroValue;
			else
				return this / JPH.Sqrt(len_sq);
		}
#endif
	}

	/// <summary>
	/// Store 3 floats to memory
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly void StoreFloat3(out Float3 outV)
	{
		// Port: out parameters are zeroed on entry, the source writes the three floats directly; every branch writes all of x, y and z
		Unsafe.SkipInit(out outV);
#if JPH_USE_SSE
		{
			outV.x = mValue.ToScalar();
			Vec3 t = Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_UNUSED);
			outV.y = t.mValue.ToScalar();
			t = t.Swizzle(SWIZZLE_Y, SWIZZLE_UNUSED, SWIZZLE_UNUSED);
			outV.z = t.mValue.ToScalar();
		}
#elif JPH_USE_NEON
		{
			// Port: x and y in one 8 byte store, as the source's vst1_f32
			Unsafe.WriteUnaligned(ref Unsafe.As<Float3, byte>(ref outV), mValue.GetLower());
			outV.z = mValue.GetElement(2);
		}
#else
		{
			outV.x = mValue.GetElement(0);
			outV.y = mValue.GetElement(1);
			outV.z = mValue.GetElement(2);
		}
#endif
	}

	/// <summary>
	/// Convert each component from a float to an int
	/// </summary>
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

	/// <summary>
	/// Reinterpret Vec3 as a UVec4 (doesn't change the bits)
	/// </summary>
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

	/// <summary>
	/// Get the minimum of X, Y and Z
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly float ReduceMin()
	{
		Vec3 v = sMin(mValue, Swizzle(SWIZZLE_Y, SWIZZLE_UNUSED, SWIZZLE_Z));
		v = sMin(v, v.Swizzle(SWIZZLE_Z, SWIZZLE_UNUSED, SWIZZLE_UNUSED));
		return v.GetX();
	}

	/// <summary>
	/// Get the maximum of X, Y and Z
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly float ReduceMax()
	{
		Vec3 v = sMax(mValue, Swizzle(SWIZZLE_Y, SWIZZLE_UNUSED, SWIZZLE_Z));
		v = sMax(v, v.Swizzle(SWIZZLE_Z, SWIZZLE_UNUSED, SWIZZLE_UNUSED));
		return v.GetX();
	}

	/// <summary>
	/// Get the sum of X, Y and Z
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly float ReduceSum()
	{
		// Ensure that we handle -0.0f correctly when cross platform deterministic behavior is required.
#if JPH_USE_SSE4_1
		{
#if JPH_CROSS_PLATFORM_DETERMINISTIC
			Vector128<float> val = Sse41.Blend(mValue, Vector128<float>.Zero, 0x8); // [x, y, z, 0]
			Vector128<float> shuf = Sse3.MoveHighAndDuplicate(val); // [y, y, 0, 0]
			Vector128<float> sums = Sse.Add(val, shuf); // [x + y, y + y, z + 0, 0]
			shuf = Sse.MoveHighToLow(shuf, sums); // [z + 0, 0, 0, 0]
#else
			Vector128<float> shuf = Sse3.MoveHighAndDuplicate(mValue); // [y, y, w, w]
			Vector128<float> sums = Sse.Add(mValue, shuf); // [x + y, y + y, z + w, w + w]
			shuf = Sse.MoveHighToLow(mValue, mValue); // [z, w, z, w]
#endif
			sums = Sse.Add(sums, shuf); // Deterministic: [(x + y) + (z + 0), ...], non-deterministic: [(x + y) + z, ...]
			return sums.ToScalar();
		}
#elif JPH_USE_NEON
		{
			Vector128<float> v = AdvSimd.Insert(mValue.AsInt32(), 3, 0).AsSingle(); // Perf: integer insert of 0 is a single mov from wzr, the float insert materialises a zero vector first
			Vector128<float> pairs = AdvSimd.Arm64.AddPairwise(v, v); // vaddvq_f32: [x + y, z + w, x + y, z + w], then (x + y) + (z + w)
			return AdvSimd.Arm64.AddPairwise(pairs, pairs).ToScalar();
		}
#else
		{
#if JPH_CROSS_PLATFORM_DETERMINISTIC
			{
				return (mValue.GetElement(0) + mValue.GetElement(1)) + (mValue.GetElement(2) + 0.0f);
			}
#else
			{
				return mValue.GetElement(0) + mValue.GetElement(1) + mValue.GetElement(2);
			}
#endif
		}
#endif
	}

	/// <summary>
	/// Component wise square root
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 Sqrt()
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
			return new Vec3(JPH.Sqrt(mValue.GetElement(0)), JPH.Sqrt(mValue.GetElement(1)), JPH.Sqrt(mValue.GetElement(2)));
		}
#endif
	}

	/// <summary>
	/// Get normalized vector that is perpendicular to this vector
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 GetNormalizedPerpendicular()
	{
#if JPH_USE_SSE
		{
			// Build both perpendicular candidates without explicit masking:
			// perp_x = [z, 0, -x, 0] (used when |x| > |y|)
			// perp_y = [0, z, -y, 0] (used when |x| <= |y|)
			Vector128<float> zero = Vector128<float>.Zero;
			Vector128<float> neg = Sse.Subtract(zero, mValue);
			Vector128<float> perp_x = Sse.Shuffle(Sse.UnpackHigh(mValue, zero), neg, (byte)((0 << 6) | (0 << 4) | (1 << 2) | 0));
			Vector128<float> perp_y = Sse.Shuffle(Sse.UnpackHigh(zero, mValue), neg, (byte)((1 << 6) | (1 << 4) | (1 << 2) | 0));

			// Compare squared components instead of absolute values (saves the abs computation).
			Vector128<float> sq = Sse.Multiply(mValue, mValue);
			Vector128<float> xx = Sse.Shuffle(sq, sq, (byte)((0 << 6) | (0 << 4) | (0 << 2) | 0));
			Vector128<float> yy = Sse.Shuffle(sq, sq, (byte)((1 << 6) | (1 << 4) | (1 << 2) | 1));
			Vector128<float> zz = Sse.Shuffle(sq, sq, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2));
			Vector128<float> x_gt_y = Sse.CompareGreaterThan(xx, yy);

			// Select perpendicular based on |x| > |y|.
			Vector128<float> result;
#if JPH_USE_SSE4_1
			{
				result = Sse41.BlendVariable(perp_y, perp_x, x_gt_y);
			}
#else
			{
				result = Sse.Or(Sse.And(x_gt_y, perp_x), Sse.AndNot(x_gt_y, perp_y));
			}
#endif

			// Normalize. Since the result has only two nonzero components; one of x^2 / y^2 plus z^2; the squared length is max(xx, yy) + zz. All lanes of the sqrt input are identical.
			Vector128<float> len = Sse.Sqrt(Sse.Add(Sse.Max(xx, yy), zz));
			return Sse.Divide(result, len);
		}
#elif JPH_USE_NEON
		{
			// Port: the generic path below selects between the two candidates with a ternary on Vec3, which RyuJIT compiles to a branch on the
			// data dependent |x| > |y| (mispredicted often in the contact setup, 1% of a Pyramid step). clang emits a select. Same arithmetic, the
			// select is a bitwise select of the two candidates on the comparison mask (all lanes of the candidates are computed as in the generic path)
			float x = mValue.GetElement(0), y = mValue.GetElement(1), z = mValue.GetElement(2);
			float xx = x * x, yy = y * y, zz = z * z;
#if JPH_CROSS_PLATFORM_DETERMINISTIC
			Vector128<float> perp_x = Vector128.Create(z, 0.0f, 0.0f - x, 0.0f - x);
			Vector128<float> perp_y = Vector128.Create(0.0f, z, 0.0f - y, 0.0f - y);
#else
			Vector128<float> perp_x = Vector128.Create(z, 0.0f, -x, -x);
			Vector128<float> perp_y = Vector128.Create(0.0f, z, -y, -y);
#endif
			Vector128<float> x_gt_y = AdvSimd.CompareGreaterThan(Vector128.Create(xx), Vector128.Create(yy));
			Vector128<float> result = AdvSimd.BitwiseSelect(x_gt_y, perp_x, perp_y);
			return new Vec3(result) / JPH.Sqrt(Math.Max(xx, yy) + zz);
		}
#else
		{
			float x = mValue.GetElement(0), y = mValue.GetElement(1), z = mValue.GetElement(2);
			float xx = x * x, yy = y * y, zz = z * z;
#if JPH_CROSS_PLATFORM_DETERMINISTIC
			Vec3 perp_x = new Vec3(z, 0.0f, 0.0f - x);
			Vec3 perp_y = new Vec3(0.0f, z, 0.0f - y);
#else
			Vec3 perp_x = new Vec3(z, 0.0f, -x);
			Vec3 perp_y = new Vec3(0.0f, z, -y);
#endif
			return (xx > yy ? perp_x : perp_y) / JPH.Sqrt((xx < yy ? yy : xx) + zz);
		}
#endif
	}

	/// <summary>
	/// Get vector that contains the sign of each element (returns 1.0f if positive, -1.0f if negative)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 GetSign()
	{
#if JPH_USE_AVX512
		{
			Vector128<float> one = Vector128.Create(1.0f);
			return Sse.Or(Avx512F.VL.Fixup(mValue, mValue, Vector128.Create(unchecked((int)0xA9A90100u)), 0), one);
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
			return new Vec3(float.IsNegative(mValue.GetElement(0)) ? -1.0f : 1.0f,
							float.IsNegative(mValue.GetElement(1)) ? -1.0f : 1.0f,
							float.IsNegative(mValue.GetElement(2)) ? -1.0f : 1.0f);
		}
#endif
	}

	/// <summary>
	/// Flips the signs of the components, e.g. FlipSign&lt;-1, 1, -1&gt;() will flip the signs of the X and Z components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 FlipSign(int X, int Y, int Z)
	{
		// static_assert(X == 1 || X == -1, "X must be 1 or -1");
		// static_assert(Y == 1 || Y == -1, "Y must be 1 or -1");
		// static_assert(Z == 1 || Z == -1, "Z must be 1 or -1");
		return Vec3.sXor(this, new Vec3(new UVec4(X > 0 ? 0 : 0x80000000, Y > 0 ? 0 : 0x80000000, Z > 0 ? 0 : 0x80000000, Z > 0 ? 0 : 0x80000000).ReinterpretAsFloat()));
	}

	/// <summary>
	/// Compress a unit vector to a 32 bit value, precision is around 10^-4
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly uint32 CompressUnitVector()
	{
		const float cOneOverSqrt2 = 0.70710678f;
		const uint cNumBits = 14;
		const uint cMask = (1 << (int)cNumBits) - 1;
		const uint cMaxValue = cMask - 1; // Need odd number of buckets to quantize to or else we can't encode 0
		const float cScale = (float)cMaxValue / (2.0f * cOneOverSqrt2);

		// Store sign bit
		Vec3 v = this;
		uint32 max_element = (uint32)v.Abs().GetHighestComponentIndex();
		uint32 value = 0;
		if (v[max_element] < 0.0f)
		{
			value = 0x80000000u;
			v = -v;
		}

		// Store highest component
		value |= max_element << 29;

		// Store the other two components in a compressed format
		UVec4 compressed = Vec3.sClamp((v + Vec3.sReplicate(cOneOverSqrt2)) * cScale + Vec3.sReplicate(0.5f), Vec3.sZero(), Vec3.sReplicate(cMaxValue)).ToInt();
		switch (max_element)
		{
		case 0:
			compressed = compressed.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_UNUSED, SWIZZLE_UNUSED);
			break;

		case 1:
			compressed = compressed.Swizzle(SWIZZLE_X, SWIZZLE_Z, SWIZZLE_UNUSED, SWIZZLE_UNUSED);
			break;
		}

		value |= compressed.GetX();
		value |= compressed.GetY() << (int)cNumBits;
		return value;
	}

	/// <summary>
	/// Decompress a unit vector from a 32 bit value
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sDecompressUnitVector(uint32 inValue)
	{
		const float cOneOverSqrt2 = 0.70710678f;
		const uint cNumBits = 14;
		const uint cMask = (1u << (int)cNumBits) - 1;
		const uint cMaxValue = cMask - 1; // Need odd number of buckets to quantize to or else we can't encode 0
		const int cHalfMaxValue = (int)(cMaxValue >> 1);
		const float cScale = 2.0f * cOneOverSqrt2 / (float)cMaxValue;

		// Restore two components
		Vec3 v = new Vec3((float)((int)(inValue & cMask) - cHalfMaxValue), (float)((int)((inValue >> (int)cNumBits) & cMask) - cHalfMaxValue), 0) * cScale;
		JPH.Assert(v.GetZ() == 0.0f);

		// Restore the highest component
		float z_sq = 1.0f - v.LengthSq();
		v.SetZ(JPH.Sqrt(z_sq < 0.0f ? 0.0f : z_sq));

		// Extract sign
		if ((inValue & 0x80000000u) != 0)
			v = -v;

		// Swizzle the components in place
		switch ((inValue >> 29) & 3)
		{
		case 0:
			v = v.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y);
			break;

		case 1:
			v = v.Swizzle(SWIZZLE_X, SWIZZLE_Z, SWIZZLE_Y);
			break;
		}

		return v;
	}

	/// <summary>
	/// To String
	/// </summary>
	public static TextWriter WriteToStream(TextWriter inStream, in Vec3 inV)
	{
		inStream.Write(inV.mValue.GetElement(0).ToString("R", CultureInfo.InvariantCulture));
		inStream.Write(", ");
		inStream.Write(inV.mValue.GetElement(1).ToString("R", CultureInfo.InvariantCulture));
		inStream.Write(", ");
		inStream.Write(inV.mValue.GetElement(2).ToString("R", CultureInfo.InvariantCulture));
		return inStream;
	}

	public override readonly string ToString()
	{
		StringWriter writer = new StringWriter(CultureInfo.InvariantCulture);
		WriteToStream(writer, this);
		return writer.ToString();
	}

	/// <summary>
	/// Internal helper function that checks that W is equal to Z, so e.g. dividing by it should not generate div by 0
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly void CheckW()
	{
	}

	/// <summary>
	/// Internal helper function that ensures that the Z component is replicated to the W component to prevent divisions by zero
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vector128<float> sFixW(Vector128<float> inValue)
	{
		return inValue;
	}

	// union { Type mValue; float mF32[4]; };
	// mF32[i] is accessed through mValue.GetElement(i) and mValue.WithElement(i, v)
	public Vector128<float> mValue;

	public readonly uint64 GetHash() { return HashCombineArgs(GetX(), GetY(), GetZ()); }
}
