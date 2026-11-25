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
	public DMat44(Vec4Arg inC1, Vec4Arg inC2, Vec4Arg inC3, in DVec3Arg inC4)
	{
		mCol[0] = inC1;
		mCol[1] = inC2;
		mCol[2] = inC3;
		mCol3 = inC4;
	}

	// DMat44(const DMat44 &inM2) = default;
	// DMat44 &operator = (const DMat44 &inM2) = default;

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public DMat44(in Mat44Arg inM)
	{
		mCol[0] = inM.GetColumn4(0);
		mCol[1] = inM.GetColumn4(1);
		mCol[2] = inM.GetColumn4(2);
		mCol3 = new DVec3(inM.GetTranslation());
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public DMat44(in Mat44Arg inRot, in DVec3Arg inT)
	{
		mCol[0] = inRot.GetColumn4(0);
		mCol[1] = inRot.GetColumn4(1);
		mCol[2] = inRot.GetColumn4(2);
		mCol3 = inT;
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public DMat44(Vector128<float> inC1, Vector128<float> inC2, Vector128<float> inC3, Vector256<double> inC4)
	{
		mCol[0] = new Vec4(inC1);
		mCol[1] = new Vec4(inC2);
		mCol[2] = new Vec4(inC3);
		mCol3 = new DVec3(inC4);
	}

	/// <summary>
	/// Zero matrix
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DMat44 sZero()
	{
		return new DMat44(Vec4.sZero(), Vec4.sZero(), Vec4.sZero(), DVec3.sZero());
	}

	/// <summary>
	/// Identity matrix
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DMat44 sIdentity()
	{
		return new DMat44(new Vec4(1, 0, 0, 0), new Vec4(0, 1, 0, 0), new Vec4(0, 0, 1, 0), DVec3.sZero());
	}

	/// <summary>
	/// Rotate from quaternion
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DMat44 sRotation(QuatArg inQuat) { return new DMat44(Mat44.sRotation(inQuat), DVec3.sZero()); }

	/// <summary>
	/// Get matrix that translates
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DMat44 sTranslation(in DVec3Arg inV) { return new DMat44(new Vec4(1, 0, 0, 0), new Vec4(0, 1, 0, 0), new Vec4(0, 0, 1, 0), inV); }

	/// <summary>
	/// Get matrix that rotates and translates
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DMat44 sRotationTranslation(QuatArg inR, in DVec3Arg inT) { return new DMat44(Mat44.sRotation(inR), inT); }

	/// <summary>
	/// Get inverse matrix of sRotationTranslation
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DMat44 sInverseRotationTranslation(QuatArg inR, in DVec3Arg inT)
	{
		Mat44 m = Mat44.sRotation(inR.Conjugated());
		DMat44 dm = new DMat44(m, DVec3.sZero());
		dm.SetTranslation(-dm.Multiply3x3(inT));
		return dm;
	}

	/// <summary>
	/// Get matrix that scales (produces a matrix with (inV, 1) on its diagonal)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DMat44 sScale(Vec3Arg inV) { return new DMat44(Mat44.sScale(inV), DVec3.sZero()); }

	/// <summary>
	/// Convert to Mat44 rounding to nearest
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Mat44 ToMat44() { return new Mat44(mCol[0], mCol[1], mCol[2], (Vec3)mCol3); }

	/// <summary>
	/// Comparison
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool operator ==(in DMat44 inLHS, in DMat44Arg inM2)
	{
		return inLHS.mCol[0] == inM2.mCol[0]
			&& inLHS.mCol[1] == inM2.mCol[1]
			&& inLHS.mCol[2] == inM2.mCol[2]
			&& inLHS.mCol3 == inM2.mCol3;
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool operator !=(in DMat44 inLHS, in DMat44Arg inM2) { return !(inLHS == inM2); }

	public override readonly bool Equals(object? inObj)
	{
		return inObj is DMat44 other && this == other;
	}

	public override readonly int GetHashCode()
	{
		throw new NotSupportedException();
	}

	/// <summary>
	/// Test if two matrices are close
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool IsClose(in DMat44Arg inM2, float inMaxDistSq = 1.0e-12f)
	{
		for (int i = 0; i < 3; ++i)
			if (!mCol[i].IsClose(inM2.mCol[i], inMaxDistSq))
				return false;
		return mCol3.IsClose(inM2.mCol3, (double)inMaxDistSq);
	}

	/// <summary>
	/// Multiply matrix by matrix
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DMat44 operator *(in DMat44 inLHS, in Mat44Arg inM)
	{
		DMat44 result = new DMat44();

		// Rotation part
		if (Sse.IsSupported)
		{
			for (int i = 0; i < 3; ++i)
			{
				Vector128<float> c = inM.GetColumn4((uint)i).mValue;
				Vector128<float> t = Sse.Multiply(inLHS.mCol[0].mValue, Sse.Shuffle(c, c, (byte)((0 << 6) | (0 << 4) | (0 << 2) | 0)));
				t = Sse.Add(t, Sse.Multiply(inLHS.mCol[1].mValue, Sse.Shuffle(c, c, (byte)((1 << 6) | (1 << 4) | (1 << 2) | 1))));
				t = Sse.Add(t, Sse.Multiply(inLHS.mCol[2].mValue, Sse.Shuffle(c, c, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))));
				result.mCol[i].mValue = t;
			}
		}
		else if (AdvSimd.IsSupported)
		{
			for (int i = 0; i < 3; ++i)
			{
				Vector128<float> c = inM.GetColumn4((uint)i).mValue;
				Vector128<float> t = AdvSimd.Multiply(inLHS.mCol[0].mValue, AdvSimd.DuplicateSelectedScalarToVector128(c, 0));
				t = AdvSimd.Add(t, AdvSimd.Multiply(inLHS.mCol[1].mValue, AdvSimd.DuplicateSelectedScalarToVector128(c, 1)));
				t = AdvSimd.Add(t, AdvSimd.Multiply(inLHS.mCol[2].mValue, AdvSimd.DuplicateSelectedScalarToVector128(c, 2)));
				result.mCol[i].mValue = t;
			}
		}
		else
		{
			for (int i = 0; i < 3; ++i)
			{
				Vec4 coli = inM.GetColumn4((uint)i);
				result.mCol[i] = inLHS.mCol[0] * coli.mValue.GetElement(0) + inLHS.mCol[1] * coli.mValue.GetElement(1) + inLHS.mCol[2] * coli.mValue.GetElement(2);
			}
		}

		// Translation part
		result.mCol3 = inLHS * inM.GetTranslation();

		return result;
	}

	/// <summary>
	/// Multiply matrix by matrix
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DMat44 operator *(in DMat44 inLHS, in DMat44Arg inM)
	{
		DMat44 result = new DMat44();

		// Rotation part
		if (Sse.IsSupported)
		{
			for (int i = 0; i < 3; ++i)
			{
				Vector128<float> c = inM.mCol[i].mValue;
				Vector128<float> t = Sse.Multiply(inLHS.mCol[0].mValue, Sse.Shuffle(c, c, (byte)((0 << 6) | (0 << 4) | (0 << 2) | 0)));
				t = Sse.Add(t, Sse.Multiply(inLHS.mCol[1].mValue, Sse.Shuffle(c, c, (byte)((1 << 6) | (1 << 4) | (1 << 2) | 1))));
				t = Sse.Add(t, Sse.Multiply(inLHS.mCol[2].mValue, Sse.Shuffle(c, c, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))));
				result.mCol[i].mValue = t;
			}
		}
		else if (AdvSimd.IsSupported)
		{
			for (int i = 0; i < 3; ++i)
			{
				Vector128<float> c = inM.GetColumn4((uint)i).mValue;
				Vector128<float> t = AdvSimd.Multiply(inLHS.mCol[0].mValue, AdvSimd.DuplicateSelectedScalarToVector128(c, 0));
				t = AdvSimd.Add(t, AdvSimd.Multiply(inLHS.mCol[1].mValue, AdvSimd.DuplicateSelectedScalarToVector128(c, 1)));
				t = AdvSimd.Add(t, AdvSimd.Multiply(inLHS.mCol[2].mValue, AdvSimd.DuplicateSelectedScalarToVector128(c, 2)));
				result.mCol[i].mValue = t;
			}
		}
		else
		{
			for (int i = 0; i < 3; ++i)
			{
				Vec4 coli = inM.mCol[i];
				result.mCol[i] = inLHS.mCol[0] * coli.mValue.GetElement(0) + inLHS.mCol[1] * coli.mValue.GetElement(1) + inLHS.mCol[2] * coli.mValue.GetElement(2);
			}
		}

		// Translation part
		result.mCol3 = inLHS * inM.GetTranslation();

		return result;
	}

	/// <summary>
	/// Multiply vector by matrix
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 operator *(in DMat44 inLHS, Vec3Arg inV)
	{
		if (Avx.IsSupported)
		{
			Vector128<float> t = Sse.Multiply(inLHS.mCol[0].mValue, Sse.Shuffle(inV.mValue, inV.mValue, (byte)((0 << 6) | (0 << 4) | (0 << 2) | 0)));
			t = Sse.Add(t, Sse.Multiply(inLHS.mCol[1].mValue, Sse.Shuffle(inV.mValue, inV.mValue, (byte)((1 << 6) | (1 << 4) | (1 << 2) | 1))));
			t = Sse.Add(t, Sse.Multiply(inLHS.mCol[2].mValue, Sse.Shuffle(inV.mValue, inV.mValue, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))));
			return DVec3.sFixW(Avx.Add(inLHS.mCol3.mValue, Avx.ConvertToVector256Double(t)));
		}
		else if (Sse.IsSupported)
		{
			Vector128<float> t = Sse.Multiply(inLHS.mCol[0].mValue, Sse.Shuffle(inV.mValue, inV.mValue, (byte)((0 << 6) | (0 << 4) | (0 << 2) | 0)));
			t = Sse.Add(t, Sse.Multiply(inLHS.mCol[1].mValue, Sse.Shuffle(inV.mValue, inV.mValue, (byte)((1 << 6) | (1 << 4) | (1 << 2) | 1))));
			t = Sse.Add(t, Sse.Multiply(inLHS.mCol[2].mValue, Sse.Shuffle(inV.mValue, inV.mValue, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))));
			Vector128<double> low = Sse2.Add(inLHS.mCol3.mValue.GetLower(), Sse2.ConvertToVector128Double(t));
			Vector128<double> high = Sse2.Add(inLHS.mCol3.mValue.GetUpper(), Sse2.ConvertToVector128Double(Sse.Shuffle(t, t, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))));
			return new DVec3(Vector256.Create(low, high));
		}
		else if (AdvSimd.IsSupported)
		{
			Vector128<float> t = AdvSimd.Multiply(inLHS.mCol[0].mValue, AdvSimd.DuplicateSelectedScalarToVector128(inV.mValue, 0));
			t = AdvSimd.Add(t, AdvSimd.Multiply(inLHS.mCol[1].mValue, AdvSimd.DuplicateSelectedScalarToVector128(inV.mValue, 1)));
			t = AdvSimd.Add(t, AdvSimd.Multiply(inLHS.mCol[2].mValue, AdvSimd.DuplicateSelectedScalarToVector128(inV.mValue, 2)));
			Vector128<double> low = AdvSimd.Arm64.Add(inLHS.mCol3.mValue.GetLower(), AdvSimd.Arm64.ConvertToDouble(t.GetLower()));
			Vector128<double> high = AdvSimd.Arm64.Add(inLHS.mCol3.mValue.GetUpper(), AdvSimd.Arm64.ConvertToDoubleUpper(t));
			return DVec3.sFixW(Vector256.Create(low, high));
		}
		else
		{
			return new DVec3(
				inLHS.mCol3.mValue.GetElement(0) + (double)(inLHS.mCol[0].mValue.GetElement(0) * inV.mValue.GetElement(0) + inLHS.mCol[1].mValue.GetElement(0) * inV.mValue.GetElement(1) + inLHS.mCol[2].mValue.GetElement(0) * inV.mValue.GetElement(2)),
				inLHS.mCol3.mValue.GetElement(1) + (double)(inLHS.mCol[0].mValue.GetElement(1) * inV.mValue.GetElement(0) + inLHS.mCol[1].mValue.GetElement(1) * inV.mValue.GetElement(1) + inLHS.mCol[2].mValue.GetElement(1) * inV.mValue.GetElement(2)),
				inLHS.mCol3.mValue.GetElement(2) + (double)(inLHS.mCol[0].mValue.GetElement(2) * inV.mValue.GetElement(0) + inLHS.mCol[1].mValue.GetElement(2) * inV.mValue.GetElement(1) + inLHS.mCol[2].mValue.GetElement(2) * inV.mValue.GetElement(2)));
		}
	}

	/// <summary>
	/// Multiply vector by matrix
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static DVec3 operator *(in DMat44 inLHS, in DVec3Arg inV)
	{
		if (Avx.IsSupported)
		{
			Vector256<double> t = Avx.Add(inLHS.mCol3.mValue, Avx.Multiply(Avx.ConvertToVector256Double(inLHS.mCol[0].mValue), Vector256.Create(inV.mValue.GetElement(0))));
			t = Avx.Add(t, Avx.Multiply(Avx.ConvertToVector256Double(inLHS.mCol[1].mValue), Vector256.Create(inV.mValue.GetElement(1))));
			t = Avx.Add(t, Avx.Multiply(Avx.ConvertToVector256Double(inLHS.mCol[2].mValue), Vector256.Create(inV.mValue.GetElement(2))));
			return DVec3.sFixW(t);
		}
		else if (Sse.IsSupported)
		{
			Vector128<double> xxxx = Vector128.Create(inV.mValue.GetElement(0));
			Vector128<double> yyyy = Vector128.Create(inV.mValue.GetElement(1));
			Vector128<double> zzzz = Vector128.Create(inV.mValue.GetElement(2));
			Vector128<float> col0 = inLHS.mCol[0].mValue;
			Vector128<float> col1 = inLHS.mCol[1].mValue;
			Vector128<float> col2 = inLHS.mCol[2].mValue;
			Vector128<double> t_low = Sse2.Add(inLHS.mCol3.mValue.GetLower(), Sse2.Multiply(Sse2.ConvertToVector128Double(col0), xxxx));
			t_low = Sse2.Add(t_low, Sse2.Multiply(Sse2.ConvertToVector128Double(col1), yyyy));
			t_low = Sse2.Add(t_low, Sse2.Multiply(Sse2.ConvertToVector128Double(col2), zzzz));
			Vector128<double> t_high = Sse2.Add(inLHS.mCol3.mValue.GetUpper(), Sse2.Multiply(Sse2.ConvertToVector128Double(Sse.Shuffle(col0, col0, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))), xxxx));
			t_high = Sse2.Add(t_high, Sse2.Multiply(Sse2.ConvertToVector128Double(Sse.Shuffle(col1, col1, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))), yyyy));
			t_high = Sse2.Add(t_high, Sse2.Multiply(Sse2.ConvertToVector128Double(Sse.Shuffle(col2, col2, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))), zzzz));
			return new DVec3(Vector256.Create(t_low, t_high));
		}
		else if (AdvSimd.IsSupported)
		{
			Vector128<double> xxxx = AdvSimd.Arm64.DuplicateSelectedScalarToVector128(inV.mValue.GetLower(), 0);
			Vector128<double> yyyy = AdvSimd.Arm64.DuplicateSelectedScalarToVector128(inV.mValue.GetLower(), 1);
			Vector128<double> zzzz = AdvSimd.Arm64.DuplicateSelectedScalarToVector128(inV.mValue.GetUpper(), 0);
			Vector128<float> col0 = inLHS.mCol[0].mValue;
			Vector128<float> col1 = inLHS.mCol[1].mValue;
			Vector128<float> col2 = inLHS.mCol[2].mValue;
			Vector128<double> t_low = AdvSimd.Arm64.Add(inLHS.mCol3.mValue.GetLower(), AdvSimd.Arm64.Multiply(AdvSimd.Arm64.ConvertToDouble(col0.GetLower()), xxxx));
			t_low = AdvSimd.Arm64.Add(t_low, AdvSimd.Arm64.Multiply(AdvSimd.Arm64.ConvertToDouble(col1.GetLower()), yyyy));
			t_low = AdvSimd.Arm64.Add(t_low, AdvSimd.Arm64.Multiply(AdvSimd.Arm64.ConvertToDouble(col2.GetLower()), zzzz));
			Vector128<double> t_high = AdvSimd.Arm64.Add(inLHS.mCol3.mValue.GetUpper(), AdvSimd.Arm64.Multiply(AdvSimd.Arm64.ConvertToDoubleUpper(col0), xxxx));
			t_high = AdvSimd.Arm64.Add(t_high, AdvSimd.Arm64.Multiply(AdvSimd.Arm64.ConvertToDoubleUpper(col1), yyyy));
			t_high = AdvSimd.Arm64.Add(t_high, AdvSimd.Arm64.Multiply(AdvSimd.Arm64.ConvertToDoubleUpper(col2), zzzz));
			return DVec3.sFixW(Vector256.Create(t_low, t_high));
		}
		else
		{
			return new DVec3(
				inLHS.mCol3.mValue.GetElement(0) + (double)(inLHS.mCol[0].mValue.GetElement(0)) * inV.mValue.GetElement(0) + (double)(inLHS.mCol[1].mValue.GetElement(0)) * inV.mValue.GetElement(1) + (double)(inLHS.mCol[2].mValue.GetElement(0)) * inV.mValue.GetElement(2),
				inLHS.mCol3.mValue.GetElement(1) + (double)(inLHS.mCol[0].mValue.GetElement(1)) * inV.mValue.GetElement(0) + (double)(inLHS.mCol[1].mValue.GetElement(1)) * inV.mValue.GetElement(1) + (double)(inLHS.mCol[2].mValue.GetElement(1)) * inV.mValue.GetElement(2),
				inLHS.mCol3.mValue.GetElement(2) + (double)(inLHS.mCol[0].mValue.GetElement(2)) * inV.mValue.GetElement(0) + (double)(inLHS.mCol[1].mValue.GetElement(2)) * inV.mValue.GetElement(1) + (double)(inLHS.mCol[2].mValue.GetElement(2)) * inV.mValue.GetElement(2));
		}
	}

	/// <summary>
	/// Multiply vector by only 3x3 part of the matrix
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 Multiply3x3(Vec3Arg inV) { return GetRotation().Multiply3x3(inV); }

	/// <summary>
	/// Multiply vector by only 3x3 part of the matrix
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DVec3 Multiply3x3(in DVec3Arg inV)
	{
		if (Avx.IsSupported)
		{
			Vector256<double> t = Avx.Multiply(Avx.ConvertToVector256Double(mCol[0].mValue), Vector256.Create(inV.mValue.GetElement(0)));
			t = Avx.Add(t, Avx.Multiply(Avx.ConvertToVector256Double(mCol[1].mValue), Vector256.Create(inV.mValue.GetElement(1))));
			t = Avx.Add(t, Avx.Multiply(Avx.ConvertToVector256Double(mCol[2].mValue), Vector256.Create(inV.mValue.GetElement(2))));
			return DVec3.sFixW(t);
		}
		else if (Sse.IsSupported)
		{
			Vector128<double> xxxx = Vector128.Create(inV.mValue.GetElement(0));
			Vector128<double> yyyy = Vector128.Create(inV.mValue.GetElement(1));
			Vector128<double> zzzz = Vector128.Create(inV.mValue.GetElement(2));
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
		else if (AdvSimd.IsSupported)
		{
			Vector128<double> xxxx = AdvSimd.Arm64.DuplicateSelectedScalarToVector128(inV.mValue.GetLower(), 0);
			Vector128<double> yyyy = AdvSimd.Arm64.DuplicateSelectedScalarToVector128(inV.mValue.GetLower(), 1);
			Vector128<double> zzzz = AdvSimd.Arm64.DuplicateSelectedScalarToVector128(inV.mValue.GetUpper(), 0);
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
		else
		{
			return new DVec3(
				(double)(mCol[0].mValue.GetElement(0)) * inV.mValue.GetElement(0) + (double)(mCol[1].mValue.GetElement(0)) * inV.mValue.GetElement(1) + (double)(mCol[2].mValue.GetElement(0)) * inV.mValue.GetElement(2),
				(double)(mCol[0].mValue.GetElement(1)) * inV.mValue.GetElement(0) + (double)(mCol[1].mValue.GetElement(1)) * inV.mValue.GetElement(1) + (double)(mCol[2].mValue.GetElement(1)) * inV.mValue.GetElement(2),
				(double)(mCol[0].mValue.GetElement(2)) * inV.mValue.GetElement(0) + (double)(mCol[1].mValue.GetElement(2)) * inV.mValue.GetElement(1) + (double)(mCol[2].mValue.GetElement(2)) * inV.mValue.GetElement(2));
		}
	}

	/// <summary>
	/// Multiply vector by only 3x3 part of the transpose of the matrix (\f$result = this^T \: inV\f$)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 Multiply3x3Transposed(Vec3Arg inV) { return GetRotation().Multiply3x3Transposed(inV); }

	/// <summary>
	/// Scale a matrix: result = this * Mat44::sScale(inScale)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DMat44 PreScaled(Vec3Arg inScale)
	{
		return new DMat44(inScale.GetX() * mCol[0], inScale.GetY() * mCol[1], inScale.GetZ() * mCol[2], mCol3);
	}

	/// <summary>
	/// Scale a matrix: result = Mat44::sScale(inScale) * this
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DMat44 PostScaled(Vec3Arg inScale)
	{
		Vec4 scale = new Vec4(inScale, 1);
		return new DMat44(scale * mCol[0], scale * mCol[1], scale * mCol[2], new DVec3(inScale) * mCol3);
	}

	/// <summary>
	/// Pre multiply by translation matrix: result = this * Mat44::sTranslation(inTranslation)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DMat44 PreTranslated(Vec3Arg inTranslation)
	{
		return new DMat44(mCol[0], mCol[1], mCol[2], GetTranslation() + Multiply3x3(inTranslation));
	}

	/// <summary>
	/// Pre multiply by translation matrix: result = this * Mat44::sTranslation(inTranslation)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DMat44 PreTranslated(in DVec3Arg inTranslation)
	{
		return new DMat44(mCol[0], mCol[1], mCol[2], GetTranslation() + Multiply3x3(inTranslation));
	}

	/// <summary>
	/// Post multiply by translation matrix: result = Mat44::sTranslation(inTranslation) * this (i.e. add inTranslation to the 4-th column)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DMat44 PostTranslated(Vec3Arg inTranslation)
	{
		return new DMat44(mCol[0], mCol[1], mCol[2], GetTranslation() + inTranslation);
	}

	/// <summary>
	/// Post multiply by translation matrix: result = Mat44::sTranslation(inTranslation) * this (i.e. add inTranslation to the 4-th column)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DMat44 PostTranslated(in DVec3Arg inTranslation)
	{
		return new DMat44(mCol[0], mCol[1], mCol[2], GetTranslation() + inTranslation);
	}

	/// <summary>
	/// Access to the columns
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 GetAxisX() { return new Vec3(mCol[0]); }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetAxisX(Vec3Arg inV) { mCol[0] = new Vec4(inV, 0.0f); }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 GetAxisY() { return new Vec3(mCol[1]); }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetAxisY(Vec3Arg inV) { mCol[1] = new Vec4(inV, 0.0f); }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 GetAxisZ() { return new Vec3(mCol[2]); }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetAxisZ(Vec3Arg inV) { mCol[2] = new Vec4(inV, 0.0f); }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DVec3 GetTranslation() { return mCol3; }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetTranslation(in DVec3Arg inV) { mCol3 = inV; }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 GetColumn3(uint inCol) { JPH.Assert(inCol < 3); return new Vec3(mCol[(int)inCol]); }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetColumn3(uint inCol, Vec3Arg inV) { JPH.Assert(inCol < 3); mCol[(int)inCol] = new Vec4(inV, 0.0f); }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec4 GetColumn4(uint inCol) { JPH.Assert(inCol < 3); return mCol[(int)inCol]; }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetColumn4(uint inCol, Vec4Arg inV) { JPH.Assert(inCol < 3); mCol[(int)inCol] = inV; }

	/// <summary>
	/// Transpose 3x3 subpart of matrix
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Mat44 Transposed3x3() { return GetRotation().Transposed3x3(); }

	/// <summary>
	/// Inverse 4x4 matrix
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DMat44 Inversed()
	{
		DMat44 m = new DMat44(GetRotation().Inversed3x3());
		m.mCol3 = -m.Multiply3x3(mCol3);
		return m;
	}

	/// <summary>
	/// Inverse 4x4 matrix when it only contains rotation and translation
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DMat44 InversedRotationTranslation()
	{
		DMat44 m = new DMat44(GetRotation().Transposed3x3());
		m.mCol3 = -m.Multiply3x3(mCol3);
		return m;
	}

	/// <summary>
	/// Get rotation part only (note: retains the first 3 values from the bottom row)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Mat44 GetRotation() { return new Mat44(mCol[0], mCol[1], mCol[2], new Vec4(0, 0, 0, 1)); }

	/// <summary>
	/// Updates the rotation part of this matrix (the first 3 columns)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetRotation(in Mat44Arg inRotation)
	{
		mCol[0] = inRotation.GetColumn4(0);
		mCol[1] = inRotation.GetColumn4(1);
		mCol[2] = inRotation.GetColumn4(2);
	}

	/// <summary>
	/// Convert to quaternion
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Quat GetQuaternion() { return GetRotation().GetQuaternion(); }

	/// <summary>
	/// Get matrix that transforms a direction with the same transform as this matrix (length is not preserved)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Mat44 GetDirectionPreservingMatrix() { return GetRotation().Inversed3x3().Transposed3x3(); }

	/// <summary>
	/// Works identical to Mat44::Decompose
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly DMat44 Decompose(out Vec3 outScale) { return new DMat44(GetRotation().Decompose(out outScale), mCol3); }

	/// <summary>
	/// To String
	/// </summary>
	public static TextWriter WriteToStream(TextWriter inStream, in DMat44Arg inM)
	{
		Vec4.WriteToStream(inStream, inM.mCol[0]);
		inStream.Write(", ");
		Vec4.WriteToStream(inStream, inM.mCol[1]);
		inStream.Write(", ");
		Vec4.WriteToStream(inStream, inM.mCol[2]);
		inStream.Write(", ");
		DVec3.WriteToStream(inStream, inM.mCol3);
		return inStream;
	}

	public override readonly string ToString()
	{
		StringWriter writer = new StringWriter();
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
