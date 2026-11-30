// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2022 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Holds a 4x4 matrix of floats with the last column consisting of doubles
/// </summary>
public struct DMat44
{
	// Underlying column type
	// using Type = Vec4::Type;
	// using DType = DVec3::Type;
	// using DTypeArg = DVec3::TypeArg;

	// Argument type
	// using ArgType = DMat44Arg;

	// DMat44() = default; ///< Intentionally not initialized for performance reasons
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public DMat44(Vec4Arg c1, Vec4Arg c2, Vec4Arg c3, in DVec3Arg c4)
	{
		mCol[0] = c1;
		mCol[1] = c2;
		mCol[2] = c3;
		mCol3 = c4;
	}

	// DMat44(const DMat44 &inM2) = default;
	// DMat44 &operator = (const DMat44 &inM2) = default;

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public DMat44(in Mat44Arg m)
	{
		mCol[0] = m.GetColumn4(0);
		mCol[1] = m.GetColumn4(1);
		mCol[2] = m.GetColumn4(2);
		mCol3 = new DVec3(m.GetTranslation());
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public DMat44(in Mat44Arg rot, in DVec3Arg t)
	{
		mCol[0] = rot.GetColumn4(0);
		mCol[1] = rot.GetColumn4(1);
		mCol[2] = rot.GetColumn4(2);
		mCol3 = t;
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public DMat44(Vector128<float> c1, Vector128<float> c2, Vector128<float> c3, Vector256<double> c4)
	{
		mCol[0] = new Vec4(c1);
		mCol[1] = new Vec4(c2);
		mCol[2] = new Vec4(c3);
		mCol3 = new DVec3(c4);
	}

	/// <summary>
	/// Zero matrix
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DMat44 sZero() => new DMat44(Vec4.sZero(), Vec4.sZero(), Vec4.sZero(), DVec3.sZero());

	/// <summary>
	/// Identity matrix
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DMat44 sIdentity() => new DMat44(new Vec4(1, 0, 0, 0), new Vec4(0, 1, 0, 0), new Vec4(0, 0, 1, 0), DVec3.sZero());

	/// <summary>
	/// Rotate from quaternion
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DMat44 sRotation(QuatArg quat) => new DMat44(Mat44.sRotation(quat), DVec3.sZero());

	/// <summary>
	/// Get matrix that translates
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DMat44 sTranslation(in DVec3Arg v) => new DMat44(new Vec4(1, 0, 0, 0), new Vec4(0, 1, 0, 0), new Vec4(0, 0, 1, 0), v);

	/// <summary>
	/// Get matrix that rotates and translates
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DMat44 sRotationTranslation(QuatArg r, in DVec3Arg t) => new DMat44(Mat44.sRotation(r), t);

	/// <summary>
	/// Get inverse matrix of sRotationTranslation
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DMat44 sInverseRotationTranslation(QuatArg r, in DVec3Arg t)
	{
		Mat44 m = Mat44.sRotation(r.Conjugated());
		DMat44 dm = new(m, DVec3.sZero());
		dm.SetTranslation(-dm.Multiply3x3(t));
		return dm;
	}

	/// <summary>
	/// Get matrix that scales (produces a matrix with (inV, 1) on its diagonal)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DMat44 sScale(Vec3Arg v) => new DMat44(Mat44.sScale(v), DVec3.sZero());

	/// <summary>
	/// Convert to Mat44 rounding to nearest
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Mat44 ToMat44() => new Mat44(mCol[0], mCol[1], mCol[2], (Vec3)mCol3);

	/// <summary>
	/// Comparison
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool operator ==(in DMat44 lhs, in DMat44Arg m2)
	{
		return lhs.mCol[0] == m2.mCol[0]
			&& lhs.mCol[1] == m2.mCol[1]
			&& lhs.mCol[2] == m2.mCol[2]
			&& lhs.mCol3 == m2.mCol3;
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool operator !=(in DMat44 lhs, in DMat44Arg m2) => !(lhs == m2);

	public override readonly bool Equals(object? obj) => obj is DMat44 other && this == other;

	public override readonly int GetHashCode() => throw new NotSupportedException();

	/// <summary>
	/// Test if two matrices are close
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool IsClose(in DMat44Arg m2, float maxDistSq = 1.0e-12f)
	{
		for (int i = 0; i < 3; ++i)
			if (!mCol[i].IsClose(m2.mCol[i], maxDistSq))
				return false;
		return mCol3.IsClose(m2.mCol3, (double)maxDistSq);
	}

	/// <summary>
	/// Multiply matrix by matrix
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DMat44 operator *(in DMat44 lhs, in Mat44Arg m)
	{
		DMat44 result = new();

		// Rotation part
#if JPH_USE_SSE
		{
			for (int i = 0; i < 3; ++i)
			{
				Vector128<float> c = m.GetColumn4((uint)i).mValue;
				Vector128<float> t = Sse.Multiply(lhs.mCol[0].mValue, Sse.Shuffle(c, c, (byte)((0 << 6) | (0 << 4) | (0 << 2) | 0)));
				t = Sse.Add(t, Sse.Multiply(lhs.mCol[1].mValue, Sse.Shuffle(c, c, (byte)((1 << 6) | (1 << 4) | (1 << 2) | 1))));
				t = Sse.Add(t, Sse.Multiply(lhs.mCol[2].mValue, Sse.Shuffle(c, c, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))));
				result.mCol[i].mValue = t;
			}
		}
#elif JPH_USE_NEON
		{
			for (int i = 0; i < 3; ++i)
			{
				Vector128<float> c = m.GetColumn4((uint)i).mValue;
				Vector128<float> t = AdvSimd.MultiplyBySelectedScalar(lhs.mCol[0].mValue, c, 0);
				t = AdvSimd.Add(t, AdvSimd.MultiplyBySelectedScalar(lhs.mCol[1].mValue, c, 1));
				t = AdvSimd.Add(t, AdvSimd.MultiplyBySelectedScalar(lhs.mCol[2].mValue, c, 2));
				result.mCol[i].mValue = t;
			}
		}
#else
		{
			for (int i = 0; i < 3; ++i)
			{
				Vec4 coli = m.GetColumn4((uint)i);
				result.mCol[i] = lhs.mCol[0] * coli.mValue.GetElement(0) + lhs.mCol[1] * coli.mValue.GetElement(1) + lhs.mCol[2] * coli.mValue.GetElement(2);
			}
		}
#endif

		// Translation part
		result.mCol3 = lhs * m.GetTranslation();

		return result;
	}

	/// <summary>
	/// Multiply matrix by matrix
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DMat44 operator *(in DMat44 lhs, in DMat44Arg m)
	{
		DMat44 result = new();

		// Rotation part
#if JPH_USE_SSE
		{
			for (int i = 0; i < 3; ++i)
			{
				Vector128<float> c = m.mCol[i].mValue;
				Vector128<float> t = Sse.Multiply(lhs.mCol[0].mValue, Sse.Shuffle(c, c, (byte)((0 << 6) | (0 << 4) | (0 << 2) | 0)));
				t = Sse.Add(t, Sse.Multiply(lhs.mCol[1].mValue, Sse.Shuffle(c, c, (byte)((1 << 6) | (1 << 4) | (1 << 2) | 1))));
				t = Sse.Add(t, Sse.Multiply(lhs.mCol[2].mValue, Sse.Shuffle(c, c, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))));
				result.mCol[i].mValue = t;
			}
		}
#elif JPH_USE_NEON
		{
			for (int i = 0; i < 3; ++i)
			{
				Vector128<float> c = m.GetColumn4((uint)i).mValue;
				Vector128<float> t = AdvSimd.MultiplyBySelectedScalar(lhs.mCol[0].mValue, c, 0);
				t = AdvSimd.Add(t, AdvSimd.MultiplyBySelectedScalar(lhs.mCol[1].mValue, c, 1));
				t = AdvSimd.Add(t, AdvSimd.MultiplyBySelectedScalar(lhs.mCol[2].mValue, c, 2));
				result.mCol[i].mValue = t;
			}
		}
#else
		{
			for (int i = 0; i < 3; ++i)
			{
				Vec4 coli = m.mCol[i];
				result.mCol[i] = lhs.mCol[0] * coli.mValue.GetElement(0) + lhs.mCol[1] * coli.mValue.GetElement(1) + lhs.mCol[2] * coli.mValue.GetElement(2);
			}
		}
#endif

		// Translation part
		result.mCol3 = lhs * m.GetTranslation();

		return result;
	}

	/// <summary>
	/// Multiply vector by matrix
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 operator *(in DMat44 lhs, Vec3Arg v)
	{
#if JPH_USE_AVX
		{
			Vector128<float> t = Sse.Multiply(lhs.mCol[0].mValue, Sse.Shuffle(v.mValue, v.mValue, (byte)((0 << 6) | (0 << 4) | (0 << 2) | 0)));
			t = Sse.Add(t, Sse.Multiply(lhs.mCol[1].mValue, Sse.Shuffle(v.mValue, v.mValue, (byte)((1 << 6) | (1 << 4) | (1 << 2) | 1))));
			t = Sse.Add(t, Sse.Multiply(lhs.mCol[2].mValue, Sse.Shuffle(v.mValue, v.mValue, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))));
			return DVec3.sFixW(Avx.Add(lhs.mCol3.mValue, Avx.ConvertToVector256Double(t)));
		}
#elif JPH_USE_SSE
		{
			Vector128<float> t = Sse.Multiply(lhs.mCol[0].mValue, Sse.Shuffle(v.mValue, v.mValue, (byte)((0 << 6) | (0 << 4) | (0 << 2) | 0)));
			t = Sse.Add(t, Sse.Multiply(lhs.mCol[1].mValue, Sse.Shuffle(v.mValue, v.mValue, (byte)((1 << 6) | (1 << 4) | (1 << 2) | 1))));
			t = Sse.Add(t, Sse.Multiply(lhs.mCol[2].mValue, Sse.Shuffle(v.mValue, v.mValue, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))));
			Vector128<double> low = Sse2.Add(lhs.mCol3.mValue.GetLower(), Sse2.ConvertToVector128Double(t));
			Vector128<double> high = Sse2.Add(lhs.mCol3.mValue.GetUpper(), Sse2.ConvertToVector128Double(Sse.Shuffle(t, t, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))));
			return new DVec3(Vector256.Create(low, high));
		}
#elif JPH_USE_NEON
		{
			Vector128<float> t = AdvSimd.MultiplyBySelectedScalar(lhs.mCol[0].mValue, v.mValue, 0);
			t = AdvSimd.Add(t, AdvSimd.MultiplyBySelectedScalar(lhs.mCol[1].mValue, v.mValue, 1));
			t = AdvSimd.Add(t, AdvSimd.MultiplyBySelectedScalar(lhs.mCol[2].mValue, v.mValue, 2));
			Vector128<double> low = AdvSimd.Arm64.Add(lhs.mCol3.mValue.GetLower(), AdvSimd.Arm64.ConvertToDouble(t.GetLower()));
			Vector128<double> high = AdvSimd.Arm64.Add(lhs.mCol3.mValue.GetUpper(), AdvSimd.Arm64.ConvertToDoubleUpper(t));
			return DVec3.sFixW(Vector256.Create(low, high));
		}
#else
		{
			return new DVec3(
				lhs.mCol3.mValue.GetElement(0) + (double)(lhs.mCol[0].mValue.GetElement(0) * v.mValue.GetElement(0) + lhs.mCol[1].mValue.GetElement(0) * v.mValue.GetElement(1) + lhs.mCol[2].mValue.GetElement(0) * v.mValue.GetElement(2)),
				lhs.mCol3.mValue.GetElement(1) + (double)(lhs.mCol[0].mValue.GetElement(1) * v.mValue.GetElement(0) + lhs.mCol[1].mValue.GetElement(1) * v.mValue.GetElement(1) + lhs.mCol[2].mValue.GetElement(1) * v.mValue.GetElement(2)),
				lhs.mCol3.mValue.GetElement(2) + (double)(lhs.mCol[0].mValue.GetElement(2) * v.mValue.GetElement(0) + lhs.mCol[1].mValue.GetElement(2) * v.mValue.GetElement(1) + lhs.mCol[2].mValue.GetElement(2) * v.mValue.GetElement(2)));
		}
#endif
	}

	/// <summary>
	/// Multiply vector by matrix
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 operator *(in DMat44 lhs, in DVec3Arg v)
	{
#if JPH_USE_AVX
		{
			Vector256<double> t = Avx.Add(lhs.mCol3.mValue, Avx.Multiply(Avx.ConvertToVector256Double(lhs.mCol[0].mValue), Vector256.Create(v.mValue.GetElement(0))));
			t = Avx.Add(t, Avx.Multiply(Avx.ConvertToVector256Double(lhs.mCol[1].mValue), Vector256.Create(v.mValue.GetElement(1))));
			t = Avx.Add(t, Avx.Multiply(Avx.ConvertToVector256Double(lhs.mCol[2].mValue), Vector256.Create(v.mValue.GetElement(2))));
			return DVec3.sFixW(t);
		}
#elif JPH_USE_SSE
		{
			Vector128<double> xxxx = Vector128.Create(v.mValue.GetElement(0));
			Vector128<double> yyyy = Vector128.Create(v.mValue.GetElement(1));
			Vector128<double> zzzz = Vector128.Create(v.mValue.GetElement(2));
			Vector128<float> col0 = lhs.mCol[0].mValue;
			Vector128<float> col1 = lhs.mCol[1].mValue;
			Vector128<float> col2 = lhs.mCol[2].mValue;
			Vector128<double> t_low = Sse2.Add(lhs.mCol3.mValue.GetLower(), Sse2.Multiply(Sse2.ConvertToVector128Double(col0), xxxx));
			t_low = Sse2.Add(t_low, Sse2.Multiply(Sse2.ConvertToVector128Double(col1), yyyy));
			t_low = Sse2.Add(t_low, Sse2.Multiply(Sse2.ConvertToVector128Double(col2), zzzz));
			Vector128<double> t_high = Sse2.Add(lhs.mCol3.mValue.GetUpper(), Sse2.Multiply(Sse2.ConvertToVector128Double(Sse.Shuffle(col0, col0, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))), xxxx));
			t_high = Sse2.Add(t_high, Sse2.Multiply(Sse2.ConvertToVector128Double(Sse.Shuffle(col1, col1, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))), yyyy));
			t_high = Sse2.Add(t_high, Sse2.Multiply(Sse2.ConvertToVector128Double(Sse.Shuffle(col2, col2, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))), zzzz));
			return new DVec3(Vector256.Create(t_low, t_high));
		}
#elif JPH_USE_NEON
		{
			Vector128<double> xxxx = AdvSimd.Arm64.DuplicateSelectedScalarToVector128(v.mValue.GetLower(), 0);
			Vector128<double> yyyy = AdvSimd.Arm64.DuplicateSelectedScalarToVector128(v.mValue.GetLower(), 1);
			Vector128<double> zzzz = AdvSimd.Arm64.DuplicateSelectedScalarToVector128(v.mValue.GetUpper(), 0);
			Vector128<float> col0 = lhs.mCol[0].mValue;
			Vector128<float> col1 = lhs.mCol[1].mValue;
			Vector128<float> col2 = lhs.mCol[2].mValue;
			Vector128<double> t_low = AdvSimd.Arm64.Add(lhs.mCol3.mValue.GetLower(), AdvSimd.Arm64.Multiply(AdvSimd.Arm64.ConvertToDouble(col0.GetLower()), xxxx));
			t_low = AdvSimd.Arm64.Add(t_low, AdvSimd.Arm64.Multiply(AdvSimd.Arm64.ConvertToDouble(col1.GetLower()), yyyy));
			t_low = AdvSimd.Arm64.Add(t_low, AdvSimd.Arm64.Multiply(AdvSimd.Arm64.ConvertToDouble(col2.GetLower()), zzzz));
			Vector128<double> t_high = AdvSimd.Arm64.Add(lhs.mCol3.mValue.GetUpper(), AdvSimd.Arm64.Multiply(AdvSimd.Arm64.ConvertToDoubleUpper(col0), xxxx));
			t_high = AdvSimd.Arm64.Add(t_high, AdvSimd.Arm64.Multiply(AdvSimd.Arm64.ConvertToDoubleUpper(col1), yyyy));
			t_high = AdvSimd.Arm64.Add(t_high, AdvSimd.Arm64.Multiply(AdvSimd.Arm64.ConvertToDoubleUpper(col2), zzzz));
			return DVec3.sFixW(Vector256.Create(t_low, t_high));
		}
#else
		{
			return new DVec3(
				lhs.mCol3.mValue.GetElement(0) + (double)(lhs.mCol[0].mValue.GetElement(0)) * v.mValue.GetElement(0) + (double)(lhs.mCol[1].mValue.GetElement(0)) * v.mValue.GetElement(1) + (double)(lhs.mCol[2].mValue.GetElement(0)) * v.mValue.GetElement(2),
				lhs.mCol3.mValue.GetElement(1) + (double)(lhs.mCol[0].mValue.GetElement(1)) * v.mValue.GetElement(0) + (double)(lhs.mCol[1].mValue.GetElement(1)) * v.mValue.GetElement(1) + (double)(lhs.mCol[2].mValue.GetElement(1)) * v.mValue.GetElement(2),
				lhs.mCol3.mValue.GetElement(2) + (double)(lhs.mCol[0].mValue.GetElement(2)) * v.mValue.GetElement(0) + (double)(lhs.mCol[1].mValue.GetElement(2)) * v.mValue.GetElement(1) + (double)(lhs.mCol[2].mValue.GetElement(2)) * v.mValue.GetElement(2));
		}
#endif
	}

	/// <summary>
	/// Multiply vector by only 3x3 part of the matrix
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 Multiply3x3(Vec3Arg v) => GetRotation().Multiply3x3(v);

	/// <summary>
	/// Multiply vector by only 3x3 part of the matrix
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DVec3 Multiply3x3(in DVec3Arg v)
	{
#if JPH_USE_AVX
		{
			Vector256<double> t = Avx.Multiply(Avx.ConvertToVector256Double(mCol[0].mValue), Vector256.Create(v.mValue.GetElement(0)));
			t = Avx.Add(t, Avx.Multiply(Avx.ConvertToVector256Double(mCol[1].mValue), Vector256.Create(v.mValue.GetElement(1))));
			t = Avx.Add(t, Avx.Multiply(Avx.ConvertToVector256Double(mCol[2].mValue), Vector256.Create(v.mValue.GetElement(2))));
			return DVec3.sFixW(t);
		}
#elif JPH_USE_SSE
		{
			Vector128<double> xxxx = Vector128.Create(v.mValue.GetElement(0));
			Vector128<double> yyyy = Vector128.Create(v.mValue.GetElement(1));
			Vector128<double> zzzz = Vector128.Create(v.mValue.GetElement(2));
			Vector128<float> col0 = mCol[0].mValue;
			Vector128<float> col1 = mCol[1].mValue;
			Vector128<float> col2 = mCol[2].mValue;
			Vector128<double> t_low = Sse2.Multiply(Sse2.ConvertToVector128Double(col0), xxxx);
			t_low = Sse2.Add(t_low, Sse2.Multiply(Sse2.ConvertToVector128Double(col1), yyyy));
			t_low = Sse2.Add(t_low, Sse2.Multiply(Sse2.ConvertToVector128Double(col2), zzzz));
			Vector128<double> t_high = Sse2.Multiply(Sse2.ConvertToVector128Double(Sse.Shuffle(col0, col0, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))), xxxx);
			t_high = Sse2.Add(t_high, Sse2.Multiply(Sse2.ConvertToVector128Double(Sse.Shuffle(col1, col1, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))), yyyy));
			t_high = Sse2.Add(t_high, Sse2.Multiply(Sse2.ConvertToVector128Double(Sse.Shuffle(col2, col2, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))), zzzz));
			return new DVec3(Vector256.Create(t_low, t_high));
		}
#elif JPH_USE_NEON
		{
			Vector128<double> xxxx = AdvSimd.Arm64.DuplicateSelectedScalarToVector128(v.mValue.GetLower(), 0);
			Vector128<double> yyyy = AdvSimd.Arm64.DuplicateSelectedScalarToVector128(v.mValue.GetLower(), 1);
			Vector128<double> zzzz = AdvSimd.Arm64.DuplicateSelectedScalarToVector128(v.mValue.GetUpper(), 0);
			Vector128<float> col0 = mCol[0].mValue;
			Vector128<float> col1 = mCol[1].mValue;
			Vector128<float> col2 = mCol[2].mValue;
			Vector128<double> t_low = AdvSimd.Arm64.Multiply(AdvSimd.Arm64.ConvertToDouble(col0.GetLower()), xxxx);
			t_low = AdvSimd.Arm64.Add(t_low, AdvSimd.Arm64.Multiply(AdvSimd.Arm64.ConvertToDouble(col1.GetLower()), yyyy));
			t_low = AdvSimd.Arm64.Add(t_low, AdvSimd.Arm64.Multiply(AdvSimd.Arm64.ConvertToDouble(col2.GetLower()), zzzz));
			Vector128<double> t_high = AdvSimd.Arm64.Multiply(AdvSimd.Arm64.ConvertToDoubleUpper(col0), xxxx);
			t_high = AdvSimd.Arm64.Add(t_high, AdvSimd.Arm64.Multiply(AdvSimd.Arm64.ConvertToDoubleUpper(col1), yyyy));
			t_high = AdvSimd.Arm64.Add(t_high, AdvSimd.Arm64.Multiply(AdvSimd.Arm64.ConvertToDoubleUpper(col2), zzzz));
			return DVec3.sFixW(Vector256.Create(t_low, t_high));
		}
#else
		{
			return new DVec3(
				(double)(mCol[0].mValue.GetElement(0)) * v.mValue.GetElement(0) + (double)(mCol[1].mValue.GetElement(0)) * v.mValue.GetElement(1) + (double)(mCol[2].mValue.GetElement(0)) * v.mValue.GetElement(2),
				(double)(mCol[0].mValue.GetElement(1)) * v.mValue.GetElement(0) + (double)(mCol[1].mValue.GetElement(1)) * v.mValue.GetElement(1) + (double)(mCol[2].mValue.GetElement(1)) * v.mValue.GetElement(2),
				(double)(mCol[0].mValue.GetElement(2)) * v.mValue.GetElement(0) + (double)(mCol[1].mValue.GetElement(2)) * v.mValue.GetElement(1) + (double)(mCol[2].mValue.GetElement(2)) * v.mValue.GetElement(2));
		}
#endif
	}

	/// <summary>
	/// Multiply vector by only 3x3 part of the transpose of the matrix (\f$result = this^T \: inV\f$)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 Multiply3x3Transposed(Vec3Arg v) => GetRotation().Multiply3x3Transposed(v);

	/// <summary>
	/// Scale a matrix: result = this * Mat44::sScale(inScale)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DMat44 PreScaled(Vec3Arg scale) => new DMat44(scale.GetX() * mCol[0], scale.GetY() * mCol[1], scale.GetZ() * mCol[2], mCol3);

	/// <summary>
	/// Scale a matrix: result = Mat44::sScale(inScale) * this
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DMat44 PostScaled(Vec3Arg inScale)
	{
		Vec4 scale = new(inScale, 1);
		return new DMat44(scale * mCol[0], scale * mCol[1], scale * mCol[2], new DVec3(inScale) * mCol3);
	}

	/// <summary>
	/// Pre multiply by translation matrix: result = this * Mat44::sTranslation(inTranslation)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DMat44 PreTranslated(Vec3Arg translation) => new DMat44(mCol[0], mCol[1], mCol[2], GetTranslation() + Multiply3x3(translation));

	/// <summary>
	/// Pre multiply by translation matrix: result = this * Mat44::sTranslation(inTranslation)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DMat44 PreTranslated(in DVec3Arg translation) => new DMat44(mCol[0], mCol[1], mCol[2], GetTranslation() + Multiply3x3(translation));

	/// <summary>
	/// Post multiply by translation matrix: result = Mat44::sTranslation(inTranslation) * this (i.e. add inTranslation to the 4-th column)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DMat44 PostTranslated(Vec3Arg translation) => new DMat44(mCol[0], mCol[1], mCol[2], GetTranslation() + translation);

	/// <summary>
	/// Post multiply by translation matrix: result = Mat44::sTranslation(inTranslation) * this (i.e. add inTranslation to the 4-th column)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DMat44 PostTranslated(in DVec3Arg translation) => new DMat44(mCol[0], mCol[1], mCol[2], GetTranslation() + translation);

	/// <summary>
	/// Access to the columns
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 GetAxisX() => new Vec3(mCol[0]);
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetAxisX(Vec3Arg v) => mCol[0] = new Vec4(v, 0.0f);
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 GetAxisY() => new Vec3(mCol[1]);
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetAxisY(Vec3Arg v) => mCol[1] = new Vec4(v, 0.0f);
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 GetAxisZ() => new Vec3(mCol[2]);
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetAxisZ(Vec3Arg v) => mCol[2] = new Vec4(v, 0.0f);
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DVec3 GetTranslation() => mCol3;
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetTranslation(in DVec3Arg v) => mCol3 = v;
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 GetColumn3(uint col) { JPH.Assert(col < 3); return new Vec3(mCol[(int)col]); }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetColumn3(uint col, Vec3Arg v) { JPH.Assert(col < 3); mCol[(int)col] = new Vec4(v, 0.0f); }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec4 GetColumn4(uint col) { JPH.Assert(col < 3); return mCol[(int)col]; }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetColumn4(uint col, Vec4Arg v) { JPH.Assert(col < 3); mCol[(int)col] = v; }

	/// <summary>
	/// Transpose 3x3 subpart of matrix
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Mat44 Transposed3x3() => GetRotation().Transposed3x3();

	/// <summary>
	/// Inverse 4x4 matrix
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DMat44 Inversed()
	{
		DMat44 m = new(GetRotation().Inversed3x3());
		m.mCol3 = -m.Multiply3x3(mCol3);
		return m;
	}

	/// <summary>
	/// Inverse 4x4 matrix when it only contains rotation and translation
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DMat44 InversedRotationTranslation()
	{
		DMat44 m = new(GetRotation().Transposed3x3());
		m.mCol3 = -m.Multiply3x3(mCol3);
		return m;
	}

	/// <summary>
	/// Get rotation part only (note: retains the first 3 values from the bottom row)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Mat44 GetRotation() => new Mat44(mCol[0], mCol[1], mCol[2], new Vec4(0, 0, 0, 1));

	/// <summary>
	/// Updates the rotation part of this matrix (the first 3 columns)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetRotation(in Mat44Arg rotation)
	{
		mCol[0] = rotation.GetColumn4(0);
		mCol[1] = rotation.GetColumn4(1);
		mCol[2] = rotation.GetColumn4(2);
	}

	/// <summary>
	/// Convert to quaternion
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Quat GetQuaternion() => GetRotation().GetQuaternion();

	/// <summary>
	/// Get matrix that transforms a direction with the same transform as this matrix (length is not preserved)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Mat44 GetDirectionPreservingMatrix() => GetRotation().Inversed3x3().Transposed3x3();

	/// <summary>
	/// Works identical to Mat44::Decompose
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DMat44 Decompose(out Vec3 scale) => new DMat44(GetRotation().Decompose(out scale), mCol3);

	/// <summary>
	/// To String
	/// </summary>
	public static TextWriter WriteToStream(TextWriter stream, in DMat44Arg m)
	{
		Vec4.WriteToStream(stream, m.mCol[0]);
		stream.Write(", ");
		Vec4.WriteToStream(stream, m.mCol[1]);
		stream.Write(", ");
		Vec4.WriteToStream(stream, m.mCol[2]);
		stream.Write(", ");
		DVec3.WriteToStream(stream, m.mCol3);
		return stream;
	}

	public override readonly string ToString()
	{
		StringWriter writer = new();
		WriteToStream(writer, this);
		return writer.ToString();
	}

	/// <summary>
	/// Rotation columns
	/// </summary>
	[InlineArray(3)]
	public struct mCol_Array { private Vec4 mElement0; }
	private mCol_Array mCol;

	/// <summary>
	/// Translation column, 4th element is assumed to be 1
	/// </summary>
	private DVec3 mCol3;
}

// static_assert(std::is_trivially_default_constructible<DMat44>() && std::is_trivially_copyable<DMat44>(), "Is supposed to be a trivial type!");
