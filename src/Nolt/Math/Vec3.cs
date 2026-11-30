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
	public Vec3(Vec4Arg rhs)
	{
		mValue = sFixW(rhs.mValue);
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public Vec3(Vector128<float> rhs)
	{
		mValue = rhs;
		CheckW();
	}

	public static implicit operator Vec3(Vector128<float> v) => new(v);

	/// <summary>
	/// Load 3 floats from memory
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public Vec3(in Float3 v)
	{
#if JPH_USE_SSE
		{
			Vector128<float> x = Vector128.CreateScalar(v.x);
			Vector128<float> y = Vector128.CreateScalar(v.y);
			Vector128<float> z = Vector128.CreateScalar(v.z);
			Vector128<float> xy = Sse.UnpackLow(x, y);
			mValue = Sse.Shuffle(xy, z, (byte)((0 << 6) | (0 << 4) | (1 << 2) | 0)); // Assure Z and W are the same
		}
#elif JPH_USE_NEON
		{
			Vector64<float> xy = Vector64.Create(v.x, v.y);
			Vector64<float> zz = AdvSimd.DuplicateToVector64(v.z); // Assure Z and W are the same
			mValue = Vector128.Create(xy, zz);
		}
#else
		{
			mValue = mValue.WithElement(0, v.x);
			mValue = mValue.WithElement(1, v.y);
			mValue = mValue.WithElement(2, v.z);
			mValue = mValue.WithElement(3, v.z); // Not strictly needed when JPH_FLOATING_POINT_EXCEPTIONS_ENABLED is off but prevents warnings about uninitialized variables
		}
#endif
	}

	/// <summary>
	/// Create a vector from 3 components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public Vec3(float x, float y, float z)
	{
#if JPH_USE_SSE
		{
			mValue = Vector128.Create(x, y, z, z);
		}
#elif JPH_USE_NEON
		{
			// Perf: the source packs x and y in an integer register (vcreate_u32 of the bit patterns, then vcombine_u32), which
			// clang compiles to lane inserts and the JIT compiles literally; Vector128.Create puts the same bits in the same lanes
			mValue = Vector128.Create(x, y, z, z); // Assure Z and W are the same
		}
#else
		{
			mValue = mValue.WithElement(0, x);
			mValue = mValue.WithElement(1, y);
			mValue = mValue.WithElement(2, z);
			mValue = mValue.WithElement(3, z); // Not strictly needed when JPH_FLOATING_POINT_EXCEPTIONS_ENABLED is off but prevents warnings about uninitialized variables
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
	public static Vec3 sOne() => sReplicate(1.0f);

	/// <summary>
	/// Vector with all NaN's
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sNaN() => sReplicate(float.NaN);

	/// <summary>
	/// Vectors with the principal axis
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sAxisX() => new Vec3(1, 0, 0);
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sAxisY() => new Vec3(0, 1, 0);
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sAxisZ() => new Vec3(0, 0, 1);

	/// <summary>
	/// Replicate inV across all components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sReplicate(float v)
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
			return new Vec3(v, v, v);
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
	public static Vec3 sMin(Vec3Arg v1, Vec3Arg v2)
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
			return new Vec3(v2.mValue.GetElement(0) < v1.mValue.GetElement(0) ? v2.mValue.GetElement(0) : v1.mValue.GetElement(0),
							v2.mValue.GetElement(1) < v1.mValue.GetElement(1) ? v2.mValue.GetElement(1) : v1.mValue.GetElement(1),
							v2.mValue.GetElement(2) < v1.mValue.GetElement(2) ? v2.mValue.GetElement(2) : v1.mValue.GetElement(2));
		}
#endif
	}

	/// <summary>
	/// Return the maximum of each of the components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sMax(Vec3Arg v1, Vec3Arg v2)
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
			return new Vec3(v1.mValue.GetElement(0) < v2.mValue.GetElement(0) ? v2.mValue.GetElement(0) : v1.mValue.GetElement(0),
							v1.mValue.GetElement(1) < v2.mValue.GetElement(1) ? v2.mValue.GetElement(1) : v1.mValue.GetElement(1),
							v1.mValue.GetElement(2) < v2.mValue.GetElement(2) ? v2.mValue.GetElement(2) : v1.mValue.GetElement(2));
		}
#endif
	}

	/// <summary>
	/// Clamp a vector between min and max (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sClamp(Vec3Arg v, Vec3Arg min, Vec3Arg max) => sMax(sMin(v, max), min);

	/// <summary>
	/// Equals (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 sEquals(Vec3Arg v1, Vec3Arg v2)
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
			uint32 z = v1.mValue.GetElement(2) == v2.mValue.GetElement(2) ? 0xffffffffu : 0;
			return new UVec4(v1.mValue.GetElement(0) == v2.mValue.GetElement(0) ? 0xffffffffu : 0,
							 v1.mValue.GetElement(1) == v2.mValue.GetElement(1) ? 0xffffffffu : 0,
							 z,
							 z);
		}
#endif
	}

	/// <summary>
	/// Less than (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 sLess(Vec3Arg v1, Vec3Arg v2)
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
			uint32 z = v1.mValue.GetElement(2) < v2.mValue.GetElement(2) ? 0xffffffffu : 0;
			return new UVec4(v1.mValue.GetElement(0) < v2.mValue.GetElement(0) ? 0xffffffffu : 0,
							 v1.mValue.GetElement(1) < v2.mValue.GetElement(1) ? 0xffffffffu : 0,
							 z,
							 z);
		}
#endif
	}

	/// <summary>
	/// Less than or equal (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 sLessOrEqual(Vec3Arg v1, Vec3Arg v2)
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
			uint32 z = v1.mValue.GetElement(2) <= v2.mValue.GetElement(2) ? 0xffffffffu : 0;
			return new UVec4(v1.mValue.GetElement(0) <= v2.mValue.GetElement(0) ? 0xffffffffu : 0,
							 v1.mValue.GetElement(1) <= v2.mValue.GetElement(1) ? 0xffffffffu : 0,
							 z,
							 z);
		}
#endif
	}

	/// <summary>
	/// Greater than (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 sGreater(Vec3Arg v1, Vec3Arg v2)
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
			uint32 z = v1.mValue.GetElement(2) > v2.mValue.GetElement(2) ? 0xffffffffu : 0;
			return new UVec4(v1.mValue.GetElement(0) > v2.mValue.GetElement(0) ? 0xffffffffu : 0,
							 v1.mValue.GetElement(1) > v2.mValue.GetElement(1) ? 0xffffffffu : 0,
							 z,
							 z);
		}
#endif
	}

	/// <summary>
	/// Greater than or equal (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 sGreaterOrEqual(Vec3Arg v1, Vec3Arg v2)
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
			uint32 z = v1.mValue.GetElement(2) >= v2.mValue.GetElement(2) ? 0xffffffffu : 0;
			return new UVec4(v1.mValue.GetElement(0) >= v2.mValue.GetElement(0) ? 0xffffffffu : 0,
							 v1.mValue.GetElement(1) >= v2.mValue.GetElement(1) ? 0xffffffffu : 0,
							 z,
							 z);
		}
#endif
	}

	/// <summary>
	/// Calculates inMul1 * inMul2 + inAdd
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sFusedMultiplyAdd(Vec3Arg mul1, Vec3Arg mul2, Vec3Arg add)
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
			return new Vec3(MathF.FusedMultiplyAdd(mul1.mValue.GetElement(0), mul2.mValue.GetElement(0), add.mValue.GetElement(0)), MathF.FusedMultiplyAdd(mul1.mValue.GetElement(1), mul2.mValue.GetElement(1), add.mValue.GetElement(1)), MathF.FusedMultiplyAdd(mul1.mValue.GetElement(2), mul2.mValue.GetElement(2), add.mValue.GetElement(2)));
		}
#endif
#else
		{
			return mul1 * mul2 + add;
		}
#endif
	}

	/// <summary>
	/// Component wise select, returns inNotSet when highest bit of inControl = 0 and inSet when highest bit of inControl = 1
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sSelect(Vec3Arg notSet, Vec3Arg set, UVec4Arg control)
	{
#if JPH_USE_SSE4_1
		{
			Vector128<float> v = Sse41.BlendVariable(notSet.mValue, set.mValue, control.mValue.AsSingle());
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
			Vector128<float> v = AdvSimd.BitwiseSelect(AdvSimd.ShiftRightArithmetic(control.mValue.AsInt32(), 31).AsSingle(), set.mValue, notSet.mValue);
			return sFixW(v);
		}
#else
		{
			Vec3 result = new Vec3();
			for (int i = 0; i < 3; i++)
				result.mValue = result.mValue.WithElement(i, (control.mValue.GetElement(i) & 0x80000000u) != 0 ? set.mValue.GetElement(i) : notSet.mValue.GetElement(i));
			return result;
		}
#endif
	}

	/// <summary>
	/// Logical or (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sOr(Vec3Arg v1, Vec3Arg v2)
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
			return new Vec3(UVec4.sOr(v1.ReinterpretAsInt(), v2.ReinterpretAsInt()).ReinterpretAsFloat());
		}
#endif
	}

	/// <summary>
	/// Logical xor (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sXor(Vec3Arg v1, Vec3Arg v2)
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
			return new Vec3(UVec4.sXor(v1.ReinterpretAsInt(), v2.ReinterpretAsInt()).ReinterpretAsFloat());
		}
#endif
	}

	/// <summary>
	/// Logical and (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sAnd(Vec3Arg v1, Vec3Arg v2)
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
			return new Vec3(UVec4.sAnd(v1.ReinterpretAsInt(), v2.ReinterpretAsInt()).ReinterpretAsFloat());
		}
#endif
	}

	/// <summary>
	/// Get unit vector given spherical coordinates
	/// inTheta \f$\in [0, \pi]\f$ is angle between vector and z-axis
	/// inPhi \f$\in [0, 2 \pi]\f$ is the angle in the xy-plane starting from the x axis and rotating counter clockwise around the z-axis
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sUnitSpherical(float theta, float phi)
	{
		Vec4 s = new(), c = new();
		new Vec4(theta, phi, 0, 0).SinCos(out s, out c);
		return new Vec3(s.GetX() * c.GetY(), s.GetX() * s.GetY(), c.GetX());
	}

	private static void sAddVertex(ref StaticArray<Vec3, Storage_1026<Vec3>> vertices, Vec3Arg vertex)
	{
		bool found = false;
		foreach (ref readonly Vec3 v in vertices.AsSpan())
			if (v.IsClose(vertex, 1.0e-6f))
			{
				found = true;
				break;
			}
		if (!found)
			vertices.push_back(vertex);
	}

	private static void sCreateVertices(ref StaticArray<Vec3, Storage_1026<Vec3>> vertices, Vec3Arg dir1, Vec3Arg dir2, Vec3Arg dir3, int level)
	{
		Vec3 center1 = (dir1 + dir2).Normalized();
		Vec3 center2 = (dir2 + dir3).Normalized();
		Vec3 center3 = (dir3 + dir1).Normalized();

		sAddVertex(ref vertices, center1);
		sAddVertex(ref vertices, center2);
		sAddVertex(ref vertices, center3);

		if (level > 0)
		{
			int new_level = level - 1;
			sCreateVertices(ref vertices, dir1, center1, center3, new_level);
			sCreateVertices(ref vertices, center1, center2, center3, new_level);
			sCreateVertices(ref vertices, center1, dir2, center2, new_level);
			sCreateVertices(ref vertices, center3, center2, dir3, new_level);
		}
	}

	/// <summary>
	/// A set of vectors uniformly spanning the surface of a unit sphere, usable for debug purposes
	/// </summary>
	public static readonly StaticArray<Vec3, Storage_1026<Vec3>> sUnitSphere = ((Func<StaticArray<Vec3, Storage_1026<Vec3>>>)(() =>
	{

		const int level = 3;

		StaticArray<Vec3, Storage_1026<Vec3>> verts = new();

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
	public static Vec3 sRandom<Random>(Random random) where Random : class, IRandomEngine
	{
		// Generating uniform unit random vectors in Rn - Andersen Ang
		// See: https://angms.science/doc/RM/randUnitVec.pdf
		float z = -1.0f + 2.0f * (float)(random.Invoke() - random.min()) / (float)(random.max() - random.min());
		float r = JPH.Sqrt(1.0f - Square(z));
		float theta = 2.0f * JPH_PI * (float)(random.Invoke() - random.min()) / (float)(random.max() - random.min());
		Vec4 s = new(), c = new();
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
	public void SetX(float x) => mValue = mValue.WithElement(0, x);
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetY(float y) => mValue = mValue.WithElement(1, y);
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetZ(float z) { mValue = mValue.WithElement(3, z); mValue = mValue.WithElement(2, z); } // Assure Z and W are the same

	/// <summary>
	/// Set all components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void Set(float x, float y, float z) => this = new Vec3(x, y, z);

	/// <summary>
	/// Get float component by index
	/// </summary>
	public readonly float this[uint coordinate]
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		get { JPH.Assert(coordinate < 3); return mValue.GetElement((int)coordinate); }
	}

	/// <summary>
	/// Set float component by index
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetComponent(uint coordinate, float value) { JPH.Assert(coordinate < 3); mValue = mValue.WithElement((int)coordinate, value); mValue = sFixW(mValue); } // Assure Z and W are the same

	/// <summary>
	/// Comparison
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool operator ==(Vec3 lhs, Vec3Arg v2) => sEquals(lhs, v2).TestAllXYZTrue();

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool operator !=(Vec3 lhs, Vec3Arg v2) => !(lhs == v2);

	public override readonly bool Equals(object obj) => obj is Vec3 other && this == other;

	public override readonly int GetHashCode() => (int)GetHash();

	/// <summary>
	/// Test if two vectors are close
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool IsClose(Vec3Arg v2, float maxDistSq = 1.0e-12f) => (v2 - this).LengthSq() <= maxDistSq;

	/// <summary>
	/// Test if vector is near zero
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool IsNearZero(float maxDistSq = 1.0e-12f) => LengthSq() <= maxDistSq;

	/// <summary>
	/// Test if length^2 of this vector is within the range [1 - inTolerance, 1 + inTolerance]
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool IsNormalized(float tolerance = 1.0e-6f) => Math.Abs(LengthSq() - 1.0f) <= tolerance;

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
	public static Vec3 operator *(Vec3 lhs, Vec3Arg v2)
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
			return new Vec3(lhs.mValue.GetElement(0) * v2.mValue.GetElement(0), lhs.mValue.GetElement(1) * v2.mValue.GetElement(1), lhs.mValue.GetElement(2) * v2.mValue.GetElement(2));
		}
#endif
	}

	/// <summary>
	/// Multiply vector with float
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 operator *(Vec3 lhs, float v2)
	{
#if JPH_USE_SSE
		{
			return Sse.Multiply(lhs.mValue, Vector128.Create(v2));
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.MultiplyByScalar(lhs.mValue, Vector64.CreateScalarUnsafe(v2)); // vmulq_n_f32
		}
#else
		{
			return new Vec3(lhs.mValue.GetElement(0) * v2, lhs.mValue.GetElement(1) * v2, lhs.mValue.GetElement(2) * v2);
		}
#endif
	}

	/// <summary>
	/// Multiply vector with float
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 operator *(float v1, Vec3Arg v2)
	{
#if JPH_USE_SSE
		{
			return Sse.Multiply(Vector128.Create(v1), v2.mValue);
		}
#elif JPH_USE_NEON
		{
			return AdvSimd.MultiplyByScalar(v2.mValue, Vector64.CreateScalarUnsafe(v1)); // vmulq_n_f32(inV2.mValue, inV1)
		}
#else
		{
			return new Vec3(v1 * v2.mValue.GetElement(0), v1 * v2.mValue.GetElement(1), v1 * v2.mValue.GetElement(2));
		}
#endif
	}

	/// <summary>
	/// Divide vector by float
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 operator /(Vec3 lhs, float v2)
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
			return new Vec3(lhs.mValue.GetElement(0) / v2, lhs.mValue.GetElement(1) / v2, lhs.mValue.GetElement(2) / v2);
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
	public static Vec3 operator +(Vec3 lhs, Vec3Arg v2)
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
			return new Vec3(lhs.mValue.GetElement(0) + v2.mValue.GetElement(0), lhs.mValue.GetElement(1) + v2.mValue.GetElement(1), lhs.mValue.GetElement(2) + v2.mValue.GetElement(2));
		}
#endif
	}

	// Add two float vectors (component wise)
	// JPH_INLINE Vec3 &operator += (Vec3Arg inV2);

	/// <summary>
	/// Negate
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 operator -(Vec3 lhs)
	{
#if JPH_USE_SSE
		{
			return Sse.Subtract(Vector128<float>.Zero, lhs.mValue);
		}
#elif JPH_USE_NEON
		{
#if JPH_CROSS_PLATFORM_DETERMINISTIC
			{
				return AdvSimd.Subtract(AdvSimd.DuplicateToVector128(0.0f), lhs.mValue);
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
				return new Vec3(0.0f - lhs.mValue.GetElement(0), 0.0f - lhs.mValue.GetElement(1), 0.0f - lhs.mValue.GetElement(2));
			}
#else
			{
				return new Vec3(-lhs.mValue.GetElement(0), -lhs.mValue.GetElement(1), -lhs.mValue.GetElement(2));
			}
#endif
		}
#endif
	}

	/// <summary>
	/// Subtract two float vectors (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 operator -(Vec3 lhs, Vec3Arg v2)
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
			return new Vec3(lhs.mValue.GetElement(0) - v2.mValue.GetElement(0), lhs.mValue.GetElement(1) - v2.mValue.GetElement(1), lhs.mValue.GetElement(2) - v2.mValue.GetElement(2));
		}
#endif
	}

	// Subtract two float vectors (component wise)
	// JPH_INLINE Vec3 &operator -= (Vec3Arg inV2);

	/// <summary>
	/// Divide (component wise)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 operator /(Vec3 lhs, Vec3Arg v2)
	{
		v2.CheckW(); // Check W equals Z to avoid div by zero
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
			return new Vec3(lhs.mValue.GetElement(0) / v2.mValue.GetElement(0), lhs.mValue.GetElement(1) / v2.mValue.GetElement(1), lhs.mValue.GetElement(2) / v2.mValue.GetElement(2));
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
	public readonly int GetLowestComponentIndex() => GetX() < GetY() ? (GetZ() < GetX() ? 2 : 0) : (GetZ() < GetY() ? 2 : 1);

	/// <summary>
	/// Get index of component with highest value
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly int GetHighestComponentIndex() => GetX() > GetY() ? (GetZ() > GetX() ? 2 : 0) : (GetZ() > GetY() ? 2 : 1);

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
	public readonly Vec3 Reciprocal() => sOne() / mValue;

	/// <summary>
	/// Calculates inA * inB - inC * inD with more precision when FMA instructions are available. See DifferenceOfProducts.
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 sDifferenceOfProducts(Vec3Arg a, Vec3Arg b, Vec3Arg c, Vec3Arg d)
	{
#if JPH_USE_FMADD
		{
			Vec3 cd = c * d;
			Vec3 err = Vec3.sFusedMultiplyAdd(-c, d, cd);
			Vec3 dop = Vec3.sFusedMultiplyAdd(a, b, -cd);
			return dop + err;
		}
#else
		{
			return a * b - c * d;
		}
#endif
	}

	/// <summary>
	/// Cross product
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 Cross(Vec3Arg v2)
	{
#if JPH_USE_SSE
		{
			Vector128<float> t1 = Sse.Shuffle(v2.mValue, v2.mValue, (byte)((0 << 6) | (0 << 4) | (2 << 2) | 1)); // Assure Z and W are the same
			t1 = Sse.Multiply(t1, mValue);
			Vector128<float> t2 = Sse.Shuffle(mValue, mValue, (byte)((0 << 6) | (0 << 4) | (2 << 2) | 1)); // Assure Z and W are the same
			t2 = Sse.Multiply(t2, v2.mValue);
			Vector128<float> t3 = Sse.Subtract(t1, t2);
			return Sse.Shuffle(t3, t3, (byte)((0 << 6) | (0 << 4) | (2 << 2) | 1)); // Assure Z and W are the same
		}
#elif JPH_USE_NEON
		{
			Vector128<float> t1 = Vector128.Shuffle(v2.mValue, Vector128.Create(1, 2, 0, 0)); // Assure Z and W are the same
			t1 = AdvSimd.Multiply(t1, mValue);
			Vector128<float> t2 = Vector128.Shuffle(mValue, Vector128.Create(1, 2, 0, 0)); // Assure Z and W are the same
			t2 = AdvSimd.Multiply(t2, v2.mValue);
			Vector128<float> t3 = AdvSimd.Subtract(t1, t2);
			return Vector128.Shuffle(t3, Vector128.Create(1, 2, 0, 0)); // Assure Z and W are the same
		}
#else
		{
			return new Vec3(mValue.GetElement(1) * v2.mValue.GetElement(2) - mValue.GetElement(2) * v2.mValue.GetElement(1),
							mValue.GetElement(2) * v2.mValue.GetElement(0) - mValue.GetElement(0) * v2.mValue.GetElement(2),
							mValue.GetElement(0) * v2.mValue.GetElement(1) - mValue.GetElement(1) * v2.mValue.GetElement(0));
		}
#endif
	}

	/// <summary>
	/// Cross product (more precise version when FMA is available)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 CrossPrecise(Vec3Arg v2) => sDifferenceOfProducts(this, v2.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X), Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X), v2).Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X);

	/// <summary>
	/// Dot product, returns the dot product in X, Y and Z components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 DotV(Vec3Arg v2) => Vec3.sReplicate(Dot(v2));

	/// <summary>
	/// Dot product, returns the dot product in X, Y, Z and W components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec4 DotV4(Vec3Arg v2) => Vec4.sReplicate(Dot(v2));

	/// <summary>
	/// Dot product
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly float Dot(Vec3Arg v2) => (this * v2).ReduceSum();

	/// <summary>
	/// Squared length of vector
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly float LengthSq() => Dot(this);

	/// <summary>
	/// Length of vector
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly float Length() => JPH.Sqrt(LengthSq());

	/// <summary>
	/// Normalize vector
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 Normalized() => this / Length();

	/// <summary>
	/// Normalize vector or return inZeroValue if the length of the vector is zero
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 NormalizedOr(Vec3Arg zeroValue)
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
			return Sse41.BlendVariable(Sse.Divide(mValue, Sse.Sqrt(len_sq)), zeroValue.mValue, is_zero);
		}
#elif JPH_USE_NEON
		{
			Vector128<float> mul = AdvSimd.Multiply(mValue, mValue);
			mul = AdvSimd.Insert(mul, 3, 0.0f);
			Vector128<float> pairs = AdvSimd.Arm64.AddPairwise(mul, mul); // vaddvq_f32: [x + y, z + w, x + y, z + w], then (x + y) + (z + w)
			Vector128<float> len_sq = AdvSimd.DuplicateToVector128(AdvSimd.Arm64.AddPairwise(pairs, pairs).ToScalar());
			Vector128<uint> is_zero = AdvSimd.CompareLessThanOrEqual(len_sq, AdvSimd.DuplicateToVector128(FLT_MIN)).AsUInt32();
			return AdvSimd.BitwiseSelect(is_zero.AsSingle(), zeroValue.mValue, AdvSimd.Arm64.Divide(mValue, AdvSimd.Arm64.Sqrt(len_sq)));
		}
#else
		{
			float len_sq = LengthSq();
			if (len_sq <= FLT_MIN)
				return zeroValue;
			else
				return this / JPH.Sqrt(len_sq);
		}
#endif
	}

	/// <summary>
	/// Store 3 floats to memory
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly void StoreFloat3(out Float3 v)
	{
		// Port: out parameters are zeroed on entry, the source writes the three floats directly; every branch writes all of x, y and z
		Unsafe.SkipInit(out v);
#if JPH_USE_SSE
		{
			v.x = mValue.ToScalar();
			Vec3 t = Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_UNUSED);
			v.y = t.mValue.ToScalar();
			t = t.Swizzle(SWIZZLE_Y, SWIZZLE_UNUSED, SWIZZLE_UNUSED);
			v.z = t.mValue.ToScalar();
		}
#elif JPH_USE_NEON
		{
			// Port: x and y in one 8 byte store, as the source's vst1_f32
			Unsafe.WriteUnaligned(ref Unsafe.As<Float3, byte>(ref v), mValue.GetLower());
			v.z = mValue.GetElement(2);
		}
#else
		{
			v.x = mValue.GetElement(0);
			v.y = mValue.GetElement(1);
			v.z = mValue.GetElement(2);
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
	public readonly Vec3 FlipSign(int X, int Y, int Z) =>
		// static_assert(X == 1 || X == -1, "X must be 1 or -1");
		// static_assert(Y == 1 || Y == -1, "Y must be 1 or -1");
		// static_assert(Z == 1 || Z == -1, "Z must be 1 or -1");
		Vec3.sXor(this, new Vec3(new UVec4(X > 0 ? 0 : 0x80000000, Y > 0 ? 0 : 0x80000000, Z > 0 ? 0 : 0x80000000, Z > 0 ? 0 : 0x80000000).ReinterpretAsFloat()));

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
	public static Vec3 sDecompressUnitVector(uint32 value)
	{
		const float cOneOverSqrt2 = 0.70710678f;
		const uint cNumBits = 14;
		const uint cMask = (1u << (int)cNumBits) - 1;
		const uint cMaxValue = cMask - 1; // Need odd number of buckets to quantize to or else we can't encode 0
		const int cHalfMaxValue = (int)(cMaxValue >> 1);
		const float cScale = 2.0f * cOneOverSqrt2 / (float)cMaxValue;

		// Restore two components
		Vec3 v = new Vec3((float)((int)(value & cMask) - cHalfMaxValue), (float)((int)((value >> (int)cNumBits) & cMask) - cHalfMaxValue), 0) * cScale;
		JPH.Assert(v.GetZ() == 0.0f);

		// Restore the highest component
		float z_sq = 1.0f - v.LengthSq();
		v.SetZ(JPH.Sqrt(z_sq < 0.0f ? 0.0f : z_sq));

		// Extract sign
		if ((value & 0x80000000u) != 0)
			v = -v;

		// Swizzle the components in place
		switch ((value >> 29) & 3)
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
	public static TextWriter WriteToStream(TextWriter stream, in Vec3 v)
	{
		stream.Write(v.mValue.GetElement(0).ToString("R", CultureInfo.InvariantCulture));
		stream.Write(", ");
		stream.Write(v.mValue.GetElement(1).ToString("R", CultureInfo.InvariantCulture));
		stream.Write(", ");
		stream.Write(v.mValue.GetElement(2).ToString("R", CultureInfo.InvariantCulture));
		return stream;
	}

	public override readonly string ToString()
	{
		StringWriter writer = new(CultureInfo.InvariantCulture);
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
	public static Vector128<float> sFixW(Vector128<float> value) => value;

	// union { Type mValue; float mF32[4]; };
	// mF32[i] is accessed through mValue.GetElement(i) and mValue.WithElement(i, v)
	public Vector128<float> mValue;

	public readonly uint64 GetHash() => HashCombineArgs(GetX(), GetY(), GetZ());
}
