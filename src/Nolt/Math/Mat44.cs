// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System;
using System.IO;
using System.Globalization;
using System.Runtime.CompilerServices;
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.Arm;
using System.Runtime.Intrinsics.X86;

namespace Nolt;

/// <summary>Holds a 4x4 matrix of floats, but supports also operations on the 3x3 upper left part of the matrix.</summary>
public struct Mat44
{
	// Underlying column type
	// using Type = Vec4::Type;

	// Argument type
	// using ArgType = Mat44Arg;

	/// <summary>Constructor</summary>
	// Mat44() = default; // Intentionally not initialized for performance reasons
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public Mat44(Vec4Arg inC1, Vec4Arg inC2, Vec4Arg inC3, Vec4Arg inC4)
	{
		mCol[0] = inC1;
		mCol[1] = inC2;
		mCol[2] = inC3;
		mCol[3] = inC4;
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public Mat44(Vec4Arg inC1, Vec4Arg inC2, Vec4Arg inC3, Vec3Arg inC4)
	{
		mCol[0] = inC1;
		mCol[1] = inC2;
		mCol[2] = inC3;
		mCol[3] = new Vec4(inC4, 1.0f);
	}

	// Mat44(const Mat44 &inM2) = default;
	// Mat44 &operator = (const Mat44 &inM2) = default;

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public Mat44(Vector128<float> inC1, Vector128<float> inC2, Vector128<float> inC3, Vector128<float> inC4)
	{
		mCol[0] = inC1;
		mCol[1] = inC2;
		mCol[2] = inC3;
		mCol[3] = inC4;
	}

	/// <summary>Zero matrix</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Mat44 sZero()
	{
		return new Mat44(Vec4.sZero(), Vec4.sZero(), Vec4.sZero(), Vec4.sZero());
	}

	/// <summary>Identity matrix</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Mat44 sIdentity()
	{
		return new Mat44(new Vec4(1, 0, 0, 0), new Vec4(0, 1, 0, 0), new Vec4(0, 0, 1, 0), new Vec4(0, 0, 0, 1));
	}

	/// <summary>Matrix filled with NaN's</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Mat44 sNaN()
	{
		return new Mat44(Vec4.sNaN(), Vec4.sNaN(), Vec4.sNaN(), Vec4.sNaN());
	}

	/// <summary>Load 16 floats from memory</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Mat44 sLoadFloat4x4(ReadOnlySpan<Float4> inV)
	{
		Mat44 result = new Mat44();
		for (int c = 0; c < 4; ++c)
			result.mCol[c] = Vec4.sLoadFloat4(inV[c]);
		return result;
	}

	/// <summary>Load 16 floats from memory, 16 bytes aligned</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Mat44 sLoadFloat4x4Aligned(ReadOnlySpan<Float4> inV)
	{
		Mat44 result = new Mat44();
		for (int c = 0; c < 4; ++c)
			result.mCol[c] = Vec4.sLoadFloat4Aligned(inV[c]);
		return result;
	}

	/// <summary>Rotate around X, Y or Z axis (angle in radians)</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Mat44 sRotationX(float inX)
	{
		Vec4 sv, cv;
		Vec4.sReplicate(inX).SinCos(out sv, out cv);
		float s = sv.GetX(), c = cv.GetX();
		return new Mat44(new Vec4(1, 0, 0, 0), new Vec4(0, c, s, 0), new Vec4(0, -s, c, 0), new Vec4(0, 0, 0, 1));
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Mat44 sRotationY(float inY)
	{
		Vec4 sv, cv;
		Vec4.sReplicate(inY).SinCos(out sv, out cv);
		float s = sv.GetX(), c = cv.GetX();
		return new Mat44(new Vec4(c, 0, -s, 0), new Vec4(0, 1, 0, 0), new Vec4(s, 0, c, 0), new Vec4(0, 0, 0, 1));
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Mat44 sRotationZ(float inZ)
	{
		Vec4 sv, cv;
		Vec4.sReplicate(inZ).SinCos(out sv, out cv);
		float s = sv.GetX(), c = cv.GetX();
		return new Mat44(new Vec4(c, s, 0, 0), new Vec4(-s, c, 0, 0), new Vec4(0, 0, 1, 0), new Vec4(0, 0, 0, 1));
	}

	/// <summary>Rotate around arbitrary axis</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Mat44 sRotation(Vec3Arg inAxis, float inAngle)
	{
		return sRotation(Quat.sRotation(inAxis, inAngle));
	}

	/// <summary>Rotate from quaternion</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Mat44 sRotation(QuatArg inQuat)
	{
		JPH.Assert(inQuat.IsNormalized());

		// See: https://en.wikipedia.org/wiki/Quaternions_and_spatial_rotation section 'Quaternion-derived rotation matrix'
#if JPH_USE_SSE4_1
		{
			Vector128<float> xyzw = inQuat.mValue.mValue;
			Vector128<float> two_xyzw = Sse.Add(xyzw, xyzw);
			Vector128<float> yzxw = Sse.Shuffle(xyzw, xyzw, (byte)((3 << 6) | (0 << 4) | (2 << 2) | 1));
			Vector128<float> two_yzxw = Sse.Add(yzxw, yzxw);
			Vector128<float> zxyw = Sse.Shuffle(xyzw, xyzw, (byte)((3 << 6) | (1 << 4) | (0 << 2) | 2));
			Vector128<float> two_zxyw = Sse.Add(zxyw, zxyw);
			Vector128<float> wwww = Sse.Shuffle(xyzw, xyzw, (byte)((3 << 6) | (3 << 4) | (3 << 2) | 3));
			Vector128<float> diagonal = Sse.Subtract(Sse.Subtract(Vector128.Create(1.0f), Sse.Multiply(two_yzxw, yzxw)), Sse.Multiply(two_zxyw, zxyw));	// (1 - 2 y^2 - 2 z^2, 1 - 2 x^2 - 2 z^2, 1 - 2 x^2 - 2 y^2, 1 - 4 w^2)
			Vector128<float> plus = Sse.Add(Sse.Multiply(two_xyzw, zxyw), Sse.Multiply(two_yzxw, wwww));										// 2 * (xz + yw, xy + zw, yz + xw, ww)
			Vector128<float> minus = Sse.Subtract(Sse.Multiply(two_yzxw, xyzw), Sse.Multiply(two_zxyw, wwww));										// 2 * (xy - zw, yz - xw, xz - yw, 0)

			// Workaround for compiler changing _mm_sub_ps(_mm_mul_ps(...), ...) into a fused multiply sub instruction, resulting in w not being 0
			// There doesn't appear to be a reliable way to turn this off in Clang
			minus = Sse41.Insert(minus, minus, 0b1000);

			Vector128<float> col0 = Sse41.Blend(Sse41.Blend(plus, diagonal, 0b0001), minus, 0b1100);	// (1 - 2 y^2 - 2 z^2, 2 xy + 2 zw, 2 xz - 2 yw, 0)
			Vector128<float> col1 = Sse41.Blend(Sse41.Blend(diagonal, minus, 0b1001), plus, 0b0100);	// (2 xy - 2 zw, 1 - 2 x^2 - 2 z^2, 2 yz + 2 xw, 0)
			Vector128<float> col2 = Sse41.Blend(Sse41.Blend(minus, plus, 0b0001), diagonal, 0b0100);	// (2 xz + 2 yw, 2 yz - 2 xw, 1 - 2 x^2 - 2 y^2, 0)
			Vector128<float> col3 = Vector128.Create(0.0f, 0.0f, 0.0f, 1.0f);

			return new Mat44(col0, col1, col2, col3);
		}
#else
		{
			float x = inQuat.GetX();
			float y = inQuat.GetY();
			float z = inQuat.GetZ();
			float w = inQuat.GetW();

			float tx = x + x; // Note: Using x + x instead of 2.0f * x to force this function to return the same value as the SSE4.1 version across platforms.
			float ty = y + y;
			float tz = z + z;

			float xx = tx * x;
			float yy = ty * y;
			float zz = tz * z;
			float xy = tx * y;
			float xz = tx * z;
			float xw = tx * w;
			float yz = ty * z;
			float yw = ty * w;
			float zw = tz * w;

			return new Mat44(new Vec4((1.0f - yy) - zz, xy + zw, xz - yw, 0.0f), // Note: Added extra brackets to force this function to return the same value as the SSE4.1 version across platforms.
							 new Vec4(xy - zw, (1.0f - zz) - xx, yz + xw, 0.0f),
							 new Vec4(xz + yw, yz - xw, (1.0f - xx) - yy, 0.0f),
							 new Vec4(0.0f, 0.0f, 0.0f, 1.0f));
		}
#endif
	}

	/// <summary>Get matrix that translates</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Mat44 sTranslation(Vec3Arg inV)
	{
		return new Mat44(new Vec4(1, 0, 0, 0), new Vec4(0, 1, 0, 0), new Vec4(0, 0, 1, 0), new Vec4(inV, 1));
	}

	/// <summary>Get matrix that rotates and translates</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Mat44 sRotationTranslation(QuatArg inR, Vec3Arg inT)
	{
		Mat44 m = sRotation(inR);
		m.SetTranslation(inT);
		return m;
	}

	/// <summary>Get inverse matrix of sRotationTranslation</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Mat44 sInverseRotationTranslation(QuatArg inR, Vec3Arg inT)
	{
		Mat44 m = sRotation(inR.Conjugated());
		m.SetTranslation(-m.Multiply3x3(inT));
		return m;
	}

	/// <summary>Get matrix that scales uniformly</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Mat44 sScale(float inScale)
	{
		return new Mat44(new Vec4(inScale, 0, 0, 0), new Vec4(0, inScale, 0, 0), new Vec4(0, 0, inScale, 0), new Vec4(0, 0, 0, 1));
	}

	/// <summary>Get matrix that scales (produces a matrix with (inV, 1) on its diagonal)</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Mat44 sScale(Vec3Arg inV)
	{
		return new Mat44(new Vec4(inV.GetX(), 0, 0, 0), new Vec4(0, inV.GetY(), 0, 0), new Vec4(0, 0, inV.GetZ(), 0), new Vec4(0, 0, 0, 1));
	}

	/// <summary>Get outer product of inV and inV2 (equivalent to \f$inV1 \otimes inV2\f$)</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Mat44 sOuterProduct(Vec3Arg inV1, Vec3Arg inV2)
	{
		Vec4 v1 = new Vec4(inV1, 0);
		return new Mat44(v1 * inV2.SplatX(), v1 * inV2.SplatY(), v1 * inV2.SplatZ(), new Vec4(0, 0, 0, 1));
	}

	/// <summary>Get matrix that represents a cross product \f$A \times B = \text{sCrossProduct}(A) \: B\f$</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Mat44 sCrossProduct(Vec3Arg inV)
	{
#if JPH_USE_SSE4_1
		{
			// Zero out the W component
			Vector128<float> zero = Vector128<float>.Zero;
			Vector128<float> v = Sse41.Blend(inV.mValue, zero, 0b1000);

			// Negate
			Vector128<float> min_v = Sse.Subtract(zero, v);

			return new Mat44(
				Sse.Shuffle(v, min_v, (byte)((3 << 6) | (1 << 4) | (2 << 2) | 3)), // [0, z, -y, 0]
				Sse.Shuffle(min_v, v, (byte)((3 << 6) | (0 << 4) | (3 << 2) | 2)), // [-z, 0, x, 0]
				Sse41.Blend(Sse.Shuffle(v, v, (byte)((3 << 6) | (3 << 4) | (3 << 2) | 1)), Sse.Shuffle(min_v, min_v, (byte)((3 << 6) | (3 << 4) | (0 << 2) | 3)), 0b0010), // [y, -x, 0, 0]
				new Vec4(0, 0, 0, 1));
		}
#else
		{
			float x = inV.GetX();
			float y = inV.GetY();
			float z = inV.GetZ();

			return new Mat44(
				new Vec4(0, z, -y, 0),
				new Vec4(-z, 0, x, 0),
				new Vec4(y, -x, 0, 0),
				new Vec4(0, 0, 0, 1));
		}
#endif
	}

	/// <summary>Returns matrix ML so that \f$ML(q) \: p = q \: p\f$ (where p and q are quaternions)</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Mat44 sQuatLeftMultiply(QuatArg inQ)
	{
		return new Mat44(
			inQ.mValue.Swizzle(SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X).FlipSign(1, 1, -1, -1),
			inQ.mValue.Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_X, SWIZZLE_Y).FlipSign(-1, 1, 1, -1),
			inQ.mValue.Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W, SWIZZLE_Z).FlipSign(1, -1, 1, -1),
			inQ.mValue);
	}

	/// <summary>Returns matrix MR so that \f$MR(q) \: p = p \: q\f$ (where p and q are quaternions)</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Mat44 sQuatRightMultiply(QuatArg inQ)
	{
		return new Mat44(
			inQ.mValue.Swizzle(SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X).FlipSign(1, -1, 1, -1),
			inQ.mValue.Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_X, SWIZZLE_Y).FlipSign(1, 1, -1, -1),
			inQ.mValue.Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W, SWIZZLE_Z).FlipSign(-1, 1, 1, -1),
			inQ.mValue);
	}

	/// <summary>
	/// Returns a look at matrix that transforms from world space to view space
	/// @param inPos Position of the camera
	/// @param inTarget Target of the camera
	/// @param inUp Up vector
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Mat44 sLookAt(Vec3Arg inPos, Vec3Arg inTarget, Vec3Arg inUp)
	{
		Vec3 direction = (inTarget - inPos).NormalizedOr(-Vec3.sAxisZ());
		Vec3 right = direction.Cross(inUp).NormalizedOr(Vec3.sAxisX());
		Vec3 up = right.Cross(direction);

		return new Mat44(new Vec4(right, 0), new Vec4(up, 0), new Vec4(-direction, 0), new Vec4(inPos, 1)).InversedRotationTranslation();
	}

	/// <summary>Returns a right-handed perspective projection matrix</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Mat44 sPerspective(float inFovY, float inAspect, float inNear, float inFar)
	{
		float height = 1.0f / Tan(0.5f * inFovY);
		float width = height / inAspect;
		float range = inFar / (inNear - inFar);

		return new Mat44(new Vec4(width, 0.0f, 0.0f, 0.0f), new Vec4(0.0f, height, 0.0f, 0.0f), new Vec4(0.0f, 0.0f, range, -1.0f), new Vec4(0.0f, 0.0f, range * inNear, 0.0f));
	}

	/// <summary>Get float component by element index</summary>
	public float this[uint inRow, uint inColumn]
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		readonly get
		{
			JPH.Assert(inRow < 4);
			JPH.Assert(inColumn < 4);
			return mCol[(int)inColumn].mValue.GetElement((int)inRow);
		}
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		set
		{
			JPH.Assert(inRow < 4);
			JPH.Assert(inColumn < 4);
			mCol[(int)inColumn].mValue = mCol[(int)inColumn].mValue.WithElement((int)inRow, value);
		}
	}

	/// <summary>Comparison</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool operator ==(Mat44 inLHS, Mat44Arg inM2)
	{
		return UVec4.sAnd(
			UVec4.sAnd(Vec4.sEquals(inLHS.mCol[0], inM2.mCol[0]), Vec4.sEquals(inLHS.mCol[1], inM2.mCol[1])),
			UVec4.sAnd(Vec4.sEquals(inLHS.mCol[2], inM2.mCol[2]), Vec4.sEquals(inLHS.mCol[3], inM2.mCol[3]))
		).TestAllTrue();
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool operator !=(Mat44 inLHS, Mat44Arg inM2)
	{
		return !(inLHS == inM2);
	}

	public override readonly bool Equals(object obj)
	{
		return obj is Mat44 other && this == other;
	}

	public override readonly int GetHashCode()
	{
		throw new NotSupportedException();
	}

	/// <summary>Test if two matrices are close</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool IsClose(Mat44Arg inM2, float inMaxDistSq = 1.0e-12f)
	{
		for (int i = 0; i < 4; ++i)
			if (!mCol[i].IsClose(inM2.mCol[i], inMaxDistSq))
				return false;
		return true;
	}

	/// <summary>Multiply matrix by matrix</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Mat44 operator *(Mat44 inLHS, Mat44Arg inM)
	{
		Unsafe.SkipInit(out Mat44 result);	// Port: the source leaves the result uninitialised; every column is written below
#if JPH_USE_SSE
		{
			for (int i = 0; i < 4; ++i)
			{
				Vector128<float> c = inM.mCol[i].mValue;
				Vector128<float> t = Sse.Multiply(inLHS.mCol[0].mValue, Sse.Shuffle(c, c, (byte)((0 << 6) | (0 << 4) | (0 << 2) | 0)));
				t = Sse.Add(t, Sse.Multiply(inLHS.mCol[1].mValue, Sse.Shuffle(c, c, (byte)((1 << 6) | (1 << 4) | (1 << 2) | 1))));
				t = Sse.Add(t, Sse.Multiply(inLHS.mCol[2].mValue, Sse.Shuffle(c, c, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))));
				t = Sse.Add(t, Sse.Multiply(inLHS.mCol[3].mValue, Sse.Shuffle(c, c, (byte)((3 << 6) | (3 << 4) | (3 << 2) | 3))));
				result.mCol[i].mValue = t;
			}
		}
#elif JPH_USE_NEON
		{
			// Port: unrolled so every column index is constant and the columns stay in registers (RyuJIT does not unroll the loop).
			Vector128<float> l0 = inLHS.mCol[0].mValue, l1 = inLHS.mCol[1].mValue, l2 = inLHS.mCol[2].mValue, l3 = inLHS.mCol[3].mValue;
			Vector128<float> c = inM.mCol[0].mValue;
			result.mCol[0].mValue = AdvSimd.Add(AdvSimd.Add(AdvSimd.Add(AdvSimd.MultiplyBySelectedScalar(l0, c, 0), AdvSimd.MultiplyBySelectedScalar(l1, c, 1)), AdvSimd.MultiplyBySelectedScalar(l2, c, 2)), AdvSimd.MultiplyBySelectedScalar(l3, c, 3));
			c = inM.mCol[1].mValue;
			result.mCol[1].mValue = AdvSimd.Add(AdvSimd.Add(AdvSimd.Add(AdvSimd.MultiplyBySelectedScalar(l0, c, 0), AdvSimd.MultiplyBySelectedScalar(l1, c, 1)), AdvSimd.MultiplyBySelectedScalar(l2, c, 2)), AdvSimd.MultiplyBySelectedScalar(l3, c, 3));
			c = inM.mCol[2].mValue;
			result.mCol[2].mValue = AdvSimd.Add(AdvSimd.Add(AdvSimd.Add(AdvSimd.MultiplyBySelectedScalar(l0, c, 0), AdvSimd.MultiplyBySelectedScalar(l1, c, 1)), AdvSimd.MultiplyBySelectedScalar(l2, c, 2)), AdvSimd.MultiplyBySelectedScalar(l3, c, 3));
			c = inM.mCol[3].mValue;
			result.mCol[3].mValue = AdvSimd.Add(AdvSimd.Add(AdvSimd.Add(AdvSimd.MultiplyBySelectedScalar(l0, c, 0), AdvSimd.MultiplyBySelectedScalar(l1, c, 1)), AdvSimd.MultiplyBySelectedScalar(l2, c, 2)), AdvSimd.MultiplyBySelectedScalar(l3, c, 3));
		}
#else
		{
			for (int i = 0; i < 4; ++i)
				result.mCol[i] = inLHS.mCol[0] * inM.mCol[i].mValue.GetElement(0) + inLHS.mCol[1] * inM.mCol[i].mValue.GetElement(1) + inLHS.mCol[2] * inM.mCol[i].mValue.GetElement(2) + inLHS.mCol[3] * inM.mCol[i].mValue.GetElement(3);
		}
#endif
		return result;
	}

	/// <summary>Multiply vector by matrix</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 operator *(Mat44 inLHS, Vec3Arg inV)
	{
#if JPH_USE_SSE
		{
			Vector128<float> t = Sse.Multiply(inLHS.mCol[0].mValue, Sse.Shuffle(inV.mValue, inV.mValue, (byte)((0 << 6) | (0 << 4) | (0 << 2) | 0)));
			t = Sse.Add(t, Sse.Multiply(inLHS.mCol[1].mValue, Sse.Shuffle(inV.mValue, inV.mValue, (byte)((1 << 6) | (1 << 4) | (1 << 2) | 1))));
			t = Sse.Add(t, Sse.Multiply(inLHS.mCol[2].mValue, Sse.Shuffle(inV.mValue, inV.mValue, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))));
			t = Sse.Add(t, inLHS.mCol[3].mValue);
			return Vec3.sFixW(t);
		}
#elif JPH_USE_NEON
		{
			Vector128<float> t = AdvSimd.MultiplyBySelectedScalar(inLHS.mCol[0].mValue, inV.mValue, 0);
			t = AdvSimd.Add(t, AdvSimd.MultiplyBySelectedScalar(inLHS.mCol[1].mValue, inV.mValue, 1));
			t = AdvSimd.Add(t, AdvSimd.MultiplyBySelectedScalar(inLHS.mCol[2].mValue, inV.mValue, 2));
			t = AdvSimd.Add(t, inLHS.mCol[3].mValue); // Don't combine this with the first mul into a fused multiply add, causes precision issues
			return Vec3.sFixW(t);
		}
#else
		{
			return new Vec3(
				inLHS.mCol[0].mValue.GetElement(0) * inV.mValue.GetElement(0) + inLHS.mCol[1].mValue.GetElement(0) * inV.mValue.GetElement(1) + inLHS.mCol[2].mValue.GetElement(0) * inV.mValue.GetElement(2) + inLHS.mCol[3].mValue.GetElement(0),
				inLHS.mCol[0].mValue.GetElement(1) * inV.mValue.GetElement(0) + inLHS.mCol[1].mValue.GetElement(1) * inV.mValue.GetElement(1) + inLHS.mCol[2].mValue.GetElement(1) * inV.mValue.GetElement(2) + inLHS.mCol[3].mValue.GetElement(1),
				inLHS.mCol[0].mValue.GetElement(2) * inV.mValue.GetElement(0) + inLHS.mCol[1].mValue.GetElement(2) * inV.mValue.GetElement(1) + inLHS.mCol[2].mValue.GetElement(2) * inV.mValue.GetElement(2) + inLHS.mCol[3].mValue.GetElement(2));
		}
#endif
	}

	/// <summary>Port: Multiply vector by matrix, as operator * (Mat44, Vec3) but on the matrix in place: the operator takes the matrix by value, which copies it (four columns) at every use</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 Multiply(Vec3Arg inV)
	{
#if JPH_USE_SSE
		{
			Vector128<float> t = Sse.Multiply(mCol[0].mValue, Sse.Shuffle(inV.mValue, inV.mValue, (byte)((0 << 6) | (0 << 4) | (0 << 2) | 0)));
			t = Sse.Add(t, Sse.Multiply(mCol[1].mValue, Sse.Shuffle(inV.mValue, inV.mValue, (byte)((1 << 6) | (1 << 4) | (1 << 2) | 1))));
			t = Sse.Add(t, Sse.Multiply(mCol[2].mValue, Sse.Shuffle(inV.mValue, inV.mValue, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))));
			t = Sse.Add(t, mCol[3].mValue);
			return Vec3.sFixW(t);
		}
#elif JPH_USE_NEON
		{
			Vector128<float> t = AdvSimd.MultiplyBySelectedScalar(mCol[0].mValue, inV.mValue, 0);
			t = AdvSimd.Add(t, AdvSimd.MultiplyBySelectedScalar(mCol[1].mValue, inV.mValue, 1));
			t = AdvSimd.Add(t, AdvSimd.MultiplyBySelectedScalar(mCol[2].mValue, inV.mValue, 2));
			t = AdvSimd.Add(t, mCol[3].mValue); // Don't combine this with the first mul into a fused multiply add, causes precision issues
			return Vec3.sFixW(t);
		}
#else
		{
			return new Vec3(
				mCol[0].mValue.GetElement(0) * inV.mValue.GetElement(0) + mCol[1].mValue.GetElement(0) * inV.mValue.GetElement(1) + mCol[2].mValue.GetElement(0) * inV.mValue.GetElement(2) + mCol[3].mValue.GetElement(0),
				mCol[0].mValue.GetElement(1) * inV.mValue.GetElement(0) + mCol[1].mValue.GetElement(1) * inV.mValue.GetElement(1) + mCol[2].mValue.GetElement(1) * inV.mValue.GetElement(2) + mCol[3].mValue.GetElement(1),
				mCol[0].mValue.GetElement(2) * inV.mValue.GetElement(0) + mCol[1].mValue.GetElement(2) * inV.mValue.GetElement(1) + mCol[2].mValue.GetElement(2) * inV.mValue.GetElement(2) + mCol[3].mValue.GetElement(2));
		}
#endif
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 operator *(Mat44 inLHS, Vec4Arg inV)
	{
#if JPH_USE_SSE
		{
			Vector128<float> t = Sse.Multiply(inLHS.mCol[0].mValue, Sse.Shuffle(inV.mValue, inV.mValue, (byte)((0 << 6) | (0 << 4) | (0 << 2) | 0)));
			t = Sse.Add(t, Sse.Multiply(inLHS.mCol[1].mValue, Sse.Shuffle(inV.mValue, inV.mValue, (byte)((1 << 6) | (1 << 4) | (1 << 2) | 1))));
			t = Sse.Add(t, Sse.Multiply(inLHS.mCol[2].mValue, Sse.Shuffle(inV.mValue, inV.mValue, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))));
			t = Sse.Add(t, Sse.Multiply(inLHS.mCol[3].mValue, Sse.Shuffle(inV.mValue, inV.mValue, (byte)((3 << 6) | (3 << 4) | (3 << 2) | 3))));
			return t;
		}
#elif JPH_USE_NEON
		{
			Vector128<float> t = AdvSimd.MultiplyBySelectedScalar(inLHS.mCol[0].mValue, inV.mValue, 0);
			t = AdvSimd.Add(t, AdvSimd.MultiplyBySelectedScalar(inLHS.mCol[1].mValue, inV.mValue, 1));
			t = AdvSimd.Add(t, AdvSimd.MultiplyBySelectedScalar(inLHS.mCol[2].mValue, inV.mValue, 2));
			t = AdvSimd.Add(t, AdvSimd.MultiplyBySelectedScalar(inLHS.mCol[3].mValue, inV.mValue, 3));
			return t;
		}
#else
		{
			return new Vec4(
				inLHS.mCol[0].mValue.GetElement(0) * inV.mValue.GetElement(0) + inLHS.mCol[1].mValue.GetElement(0) * inV.mValue.GetElement(1) + inLHS.mCol[2].mValue.GetElement(0) * inV.mValue.GetElement(2) + inLHS.mCol[3].mValue.GetElement(0) * inV.mValue.GetElement(3),
				inLHS.mCol[0].mValue.GetElement(1) * inV.mValue.GetElement(0) + inLHS.mCol[1].mValue.GetElement(1) * inV.mValue.GetElement(1) + inLHS.mCol[2].mValue.GetElement(1) * inV.mValue.GetElement(2) + inLHS.mCol[3].mValue.GetElement(1) * inV.mValue.GetElement(3),
				inLHS.mCol[0].mValue.GetElement(2) * inV.mValue.GetElement(0) + inLHS.mCol[1].mValue.GetElement(2) * inV.mValue.GetElement(1) + inLHS.mCol[2].mValue.GetElement(2) * inV.mValue.GetElement(2) + inLHS.mCol[3].mValue.GetElement(2) * inV.mValue.GetElement(3),
				inLHS.mCol[0].mValue.GetElement(3) * inV.mValue.GetElement(0) + inLHS.mCol[1].mValue.GetElement(3) * inV.mValue.GetElement(1) + inLHS.mCol[2].mValue.GetElement(3) * inV.mValue.GetElement(2) + inLHS.mCol[3].mValue.GetElement(3) * inV.mValue.GetElement(3));
		}
#endif
	}

	/// <summary>Multiply vector by only 3x3 part of the matrix</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 Multiply3x3(Vec3Arg inV)
	{
#if JPH_USE_SSE
		{
			Vector128<float> t = Sse.Multiply(mCol[0].mValue, Sse.Shuffle(inV.mValue, inV.mValue, (byte)((0 << 6) | (0 << 4) | (0 << 2) | 0)));
			t = Sse.Add(t, Sse.Multiply(mCol[1].mValue, Sse.Shuffle(inV.mValue, inV.mValue, (byte)((1 << 6) | (1 << 4) | (1 << 2) | 1))));
			t = Sse.Add(t, Sse.Multiply(mCol[2].mValue, Sse.Shuffle(inV.mValue, inV.mValue, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))));
			return Vec3.sFixW(t);
		}
#elif JPH_USE_NEON
		{
			Vector128<float> t = AdvSimd.MultiplyBySelectedScalar(mCol[0].mValue, inV.mValue, 0);
			t = AdvSimd.Add(t, AdvSimd.MultiplyBySelectedScalar(mCol[1].mValue, inV.mValue, 1));
			t = AdvSimd.Add(t, AdvSimd.MultiplyBySelectedScalar(mCol[2].mValue, inV.mValue, 2));
			return Vec3.sFixW(t);
		}
#else
		{
			return new Vec3(
				mCol[0].mValue.GetElement(0) * inV.mValue.GetElement(0) + mCol[1].mValue.GetElement(0) * inV.mValue.GetElement(1) + mCol[2].mValue.GetElement(0) * inV.mValue.GetElement(2),
				mCol[0].mValue.GetElement(1) * inV.mValue.GetElement(0) + mCol[1].mValue.GetElement(1) * inV.mValue.GetElement(1) + mCol[2].mValue.GetElement(1) * inV.mValue.GetElement(2),
				mCol[0].mValue.GetElement(2) * inV.mValue.GetElement(0) + mCol[1].mValue.GetElement(2) * inV.mValue.GetElement(1) + mCol[2].mValue.GetElement(2) * inV.mValue.GetElement(2));
		}
#endif
	}

	/// <summary>Multiply vector by only 3x3 part of the transpose of the matrix (\f$result = this^T \: inV\f$)</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 Multiply3x3Transposed(Vec3Arg inV)
	{
		return Transposed3x3().Multiply3x3(inV);
	}

	/// <summary>Multiply 3x3 matrix by 3x3 matrix</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Mat44 Multiply3x3(Mat44Arg inM)
	{
		JPH.Assert(mCol[0][3] == 0.0f);
		JPH.Assert(mCol[1][3] == 0.0f);
		JPH.Assert(mCol[2][3] == 0.0f);

		Mat44 result = new Mat44();
#if JPH_USE_SSE
		{
			for (int i = 0; i < 3; ++i)
			{
				Vector128<float> c = inM.mCol[i].mValue;
				Vector128<float> t = Sse.Multiply(mCol[0].mValue, Sse.Shuffle(c, c, (byte)((0 << 6) | (0 << 4) | (0 << 2) | 0)));
				t = Sse.Add(t, Sse.Multiply(mCol[1].mValue, Sse.Shuffle(c, c, (byte)((1 << 6) | (1 << 4) | (1 << 2) | 1))));
				t = Sse.Add(t, Sse.Multiply(mCol[2].mValue, Sse.Shuffle(c, c, (byte)((2 << 6) | (2 << 4) | (2 << 2) | 2))));
				result.mCol[i].mValue = t;
			}
		}
#elif JPH_USE_NEON
		{
			// Port: unrolled so every column index is constant and the columns stay in registers (RyuJIT does not unroll the loop).
			Vector128<float> m0 = mCol[0].mValue, m1 = mCol[1].mValue, m2 = mCol[2].mValue;
			Vector128<float> c = inM.mCol[0].mValue;
			result.mCol[0].mValue = AdvSimd.Add(AdvSimd.Add(AdvSimd.MultiplyBySelectedScalar(m0, c, 0), AdvSimd.MultiplyBySelectedScalar(m1, c, 1)), AdvSimd.MultiplyBySelectedScalar(m2, c, 2));
			c = inM.mCol[1].mValue;
			result.mCol[1].mValue = AdvSimd.Add(AdvSimd.Add(AdvSimd.MultiplyBySelectedScalar(m0, c, 0), AdvSimd.MultiplyBySelectedScalar(m1, c, 1)), AdvSimd.MultiplyBySelectedScalar(m2, c, 2));
			c = inM.mCol[2].mValue;
			result.mCol[2].mValue = AdvSimd.Add(AdvSimd.Add(AdvSimd.MultiplyBySelectedScalar(m0, c, 0), AdvSimd.MultiplyBySelectedScalar(m1, c, 1)), AdvSimd.MultiplyBySelectedScalar(m2, c, 2));
		}
#else
		{
			for (int i = 0; i < 3; ++i)
				result.mCol[i] = mCol[0] * inM.mCol[i].mValue.GetElement(0) + mCol[1] * inM.mCol[i].mValue.GetElement(1) + mCol[2] * inM.mCol[i].mValue.GetElement(2);
		}
#endif
		result.mCol[3] = new Vec4(0, 0, 0, 1);
		return result;
	}

	/// <summary>Multiply transpose of 3x3 matrix by 3x3 matrix (\f$result = this^T \: inM\f$)</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Mat44 Multiply3x3LeftTransposed(Mat44Arg inM)
	{
		// Transpose left hand side
		Mat44 trans = Transposed3x3();

		// Do 3x3 matrix multiply
		Mat44 result = new Mat44();
#if JPH_USE_NEON
		// Port: clang folds the splat into a multiply by lane (fmul v, v, v[n]); RyuJIT does not, so use the by-element intrinsic. Same IEEE multiply and add order, no fusing.
		{
			Vector128<float> t0 = trans.mCol[0].mValue, t1 = trans.mCol[1].mValue, t2 = trans.mCol[2].mValue;
			Vector128<float> c = inM.mCol[0].mValue;
			result.mCol[0].mValue = AdvSimd.Add(AdvSimd.Add(AdvSimd.MultiplyBySelectedScalar(t0, c, 0), AdvSimd.MultiplyBySelectedScalar(t1, c, 1)), AdvSimd.MultiplyBySelectedScalar(t2, c, 2));
			c = inM.mCol[1].mValue;
			result.mCol[1].mValue = AdvSimd.Add(AdvSimd.Add(AdvSimd.MultiplyBySelectedScalar(t0, c, 0), AdvSimd.MultiplyBySelectedScalar(t1, c, 1)), AdvSimd.MultiplyBySelectedScalar(t2, c, 2));
			c = inM.mCol[2].mValue;
			result.mCol[2].mValue = AdvSimd.Add(AdvSimd.Add(AdvSimd.MultiplyBySelectedScalar(t0, c, 0), AdvSimd.MultiplyBySelectedScalar(t1, c, 1)), AdvSimd.MultiplyBySelectedScalar(t2, c, 2));
		}
#else
		result.mCol[0] = trans.mCol[0] * inM.mCol[0].SplatX() + trans.mCol[1] * inM.mCol[0].SplatY() + trans.mCol[2] * inM.mCol[0].SplatZ();
		result.mCol[1] = trans.mCol[0] * inM.mCol[1].SplatX() + trans.mCol[1] * inM.mCol[1].SplatY() + trans.mCol[2] * inM.mCol[1].SplatZ();
		result.mCol[2] = trans.mCol[0] * inM.mCol[2].SplatX() + trans.mCol[1] * inM.mCol[2].SplatY() + trans.mCol[2] * inM.mCol[2].SplatZ();
#endif
		result.mCol[3] = new Vec4(0, 0, 0, 1);
		return result;
	}

	/// <summary>Multiply 3x3 matrix by the transpose of a 3x3 matrix (\f$result = this \: inM^T\f$)</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Mat44 Multiply3x3RightTransposed(Mat44Arg inM)
	{
		JPH.Assert(mCol[0][3] == 0.0f);
		JPH.Assert(mCol[1][3] == 0.0f);
		JPH.Assert(mCol[2][3] == 0.0f);

		Mat44 result = new Mat44();
#if JPH_USE_NEON
		// Port: multiply by lane, see Multiply3x3LeftTransposed.
		{
			Vector128<float> a = inM.mCol[0].mValue, b = inM.mCol[1].mValue, c = inM.mCol[2].mValue;
			Vector128<float> m0 = mCol[0].mValue, m1 = mCol[1].mValue, m2 = mCol[2].mValue;
			result.mCol[0].mValue = AdvSimd.Add(AdvSimd.Add(AdvSimd.MultiplyBySelectedScalar(m0, a, 0), AdvSimd.MultiplyBySelectedScalar(m1, b, 0)), AdvSimd.MultiplyBySelectedScalar(m2, c, 0));
			result.mCol[1].mValue = AdvSimd.Add(AdvSimd.Add(AdvSimd.MultiplyBySelectedScalar(m0, a, 1), AdvSimd.MultiplyBySelectedScalar(m1, b, 1)), AdvSimd.MultiplyBySelectedScalar(m2, c, 1));
			result.mCol[2].mValue = AdvSimd.Add(AdvSimd.Add(AdvSimd.MultiplyBySelectedScalar(m0, a, 2), AdvSimd.MultiplyBySelectedScalar(m1, b, 2)), AdvSimd.MultiplyBySelectedScalar(m2, c, 2));
		}
#else
		result.mCol[0] = mCol[0] * inM.mCol[0].SplatX() + mCol[1] * inM.mCol[1].SplatX() + mCol[2] * inM.mCol[2].SplatX();
		result.mCol[1] = mCol[0] * inM.mCol[0].SplatY() + mCol[1] * inM.mCol[1].SplatY() + mCol[2] * inM.mCol[2].SplatY();
		result.mCol[2] = mCol[0] * inM.mCol[0].SplatZ() + mCol[1] * inM.mCol[1].SplatZ() + mCol[2] * inM.mCol[2].SplatZ();
#endif
		result.mCol[3] = new Vec4(0, 0, 0, 1);
		return result;
	}

	/// <summary>Multiply matrix with float</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Mat44 operator *(Mat44 inLHS, float inV)
	{
		Vec4 multiplier = Vec4.sReplicate(inV);

		// Port: unrolled so every column index is constant and the result is not zeroed and kept on the stack (RyuJIT does not unroll the loop).
		Mat44 result = new Mat44();
		result.mCol[0] = inLHS.mCol[0] * multiplier;
		result.mCol[1] = inLHS.mCol[1] * multiplier;
		result.mCol[2] = inLHS.mCol[2] * multiplier;
		result.mCol[3] = inLHS.mCol[3] * multiplier;
		return result;
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Mat44 operator *(float inV, Mat44Arg inM)
	{
		return inM * inV;
	}

	// Mat44 &operator *= (float inV): derived by C# from operator *

	/// <summary>Per element addition of matrix</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Mat44 operator +(Mat44 inLHS, Mat44Arg inM)
	{
		// Port: unrolled, see operator * (Mat44, float).
		Mat44 result = new Mat44();
		result.mCol[0] = inLHS.mCol[0] + inM.mCol[0];
		result.mCol[1] = inLHS.mCol[1] + inM.mCol[1];
		result.mCol[2] = inLHS.mCol[2] + inM.mCol[2];
		result.mCol[3] = inLHS.mCol[3] + inM.mCol[3];
		return result;
	}

	/// <summary>Negate</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Mat44 operator -(Mat44 inLHS)
	{
		// Port: unrolled, see operator * (Mat44, float).
		Mat44 result = new Mat44();
		result.mCol[0] = -inLHS.mCol[0];
		result.mCol[1] = -inLHS.mCol[1];
		result.mCol[2] = -inLHS.mCol[2];
		result.mCol[3] = -inLHS.mCol[3];
		return result;
	}

	/// <summary>Per element subtraction of matrix</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Mat44 operator -(Mat44 inLHS, Mat44Arg inM)
	{
		// Port: unrolled, see operator * (Mat44, float).
		Mat44 result = new Mat44();
		result.mCol[0] = inLHS.mCol[0] - inM.mCol[0];
		result.mCol[1] = inLHS.mCol[1] - inM.mCol[1];
		result.mCol[2] = inLHS.mCol[2] - inM.mCol[2];
		result.mCol[3] = inLHS.mCol[3] - inM.mCol[3];
		return result;
	}

	// Mat44 &operator += (Mat44Arg inM): derived by C# from operator +

	/// <summary>Access to the columns</summary>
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
	public readonly Vec3 GetTranslation() { return new Vec3(mCol[3]); }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetTranslation(Vec3Arg inV) { mCol[3] = new Vec4(inV, 1.0f); }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 GetDiagonal3() { return new Vec3(mCol[0][0], mCol[1][1], mCol[2][2]); }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetDiagonal3(Vec3Arg inV) { mCol[0][0] = inV.GetX(); mCol[1][1] = inV.GetY(); mCol[2][2] = inV.GetZ(); }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec4 GetDiagonal4() { return new Vec4(mCol[0][0], mCol[1][1], mCol[2][2], mCol[3][3]); }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetDiagonal4(Vec4Arg inV) { mCol[0][0] = inV.GetX(); mCol[1][1] = inV.GetY(); mCol[2][2] = inV.GetZ(); mCol[3][3] = inV.GetW(); }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 GetColumn3(uint inCol) { JPH.Assert(inCol < 4); return new Vec3(mCol[(int)inCol]); }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetColumn3(uint inCol, Vec3Arg inV) { JPH.Assert(inCol < 4); mCol[(int)inCol] = new Vec4(inV, inCol == 3 ? 1.0f : 0.0f); }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec4 GetColumn4(uint inCol) { JPH.Assert(inCol < 4); return mCol[(int)inCol]; }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetColumn4(uint inCol, Vec4Arg inV) { JPH.Assert(inCol < 4); mCol[(int)inCol] = inV; }

	/// <summary>Store matrix to memory</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly void StoreFloat4x4(Span<Float4> outV)
	{
		for (int c = 0; c < 4; ++c)
			mCol[c].StoreFloat4(out outV[c]);
	}

	/// <summary>Transpose matrix</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Mat44 Transposed()
	{
#if JPH_USE_SSE
		{
			Vector128<float> tmp1 = Sse.Shuffle(mCol[0].mValue, mCol[1].mValue, (byte)((1 << 6) | (0 << 4) | (1 << 2) | 0));
			Vector128<float> tmp3 = Sse.Shuffle(mCol[0].mValue, mCol[1].mValue, (byte)((3 << 6) | (2 << 4) | (3 << 2) | 2));
			Vector128<float> tmp2 = Sse.Shuffle(mCol[2].mValue, mCol[3].mValue, (byte)((1 << 6) | (0 << 4) | (1 << 2) | 0));
			Vector128<float> tmp4 = Sse.Shuffle(mCol[2].mValue, mCol[3].mValue, (byte)((3 << 6) | (2 << 4) | (3 << 2) | 2));

			Mat44 result = new Mat44();
			result.mCol[0].mValue = Sse.Shuffle(tmp1, tmp2, (byte)((2 << 6) | (0 << 4) | (2 << 2) | 0));
			result.mCol[1].mValue = Sse.Shuffle(tmp1, tmp2, (byte)((3 << 6) | (1 << 4) | (3 << 2) | 1));
			result.mCol[2].mValue = Sse.Shuffle(tmp3, tmp4, (byte)((2 << 6) | (0 << 4) | (2 << 2) | 0));
			result.mCol[3].mValue = Sse.Shuffle(tmp3, tmp4, (byte)((3 << 6) | (1 << 4) | (3 << 2) | 1));
			return result;
		}
#elif JPH_USE_NEON
		{
			Vector128<float> tmp1_0 = AdvSimd.Arm64.ZipLow(mCol[0].mValue, mCol[2].mValue);
			Vector128<float> tmp1_1 = AdvSimd.Arm64.ZipHigh(mCol[0].mValue, mCol[2].mValue);
			Vector128<float> tmp2_0 = AdvSimd.Arm64.ZipLow(mCol[1].mValue, mCol[3].mValue);
			Vector128<float> tmp2_1 = AdvSimd.Arm64.ZipHigh(mCol[1].mValue, mCol[3].mValue);
			Vector128<float> tmp3_0 = AdvSimd.Arm64.ZipLow(tmp1_0, tmp2_0);
			Vector128<float> tmp3_1 = AdvSimd.Arm64.ZipHigh(tmp1_0, tmp2_0);
			Vector128<float> tmp4_0 = AdvSimd.Arm64.ZipLow(tmp1_1, tmp2_1);
			Vector128<float> tmp4_1 = AdvSimd.Arm64.ZipHigh(tmp1_1, tmp2_1);

			Mat44 result = new Mat44();
			result.mCol[0].mValue = tmp3_0;
			result.mCol[1].mValue = tmp3_1;
			result.mCol[2].mValue = tmp4_0;
			result.mCol[3].mValue = tmp4_1;
			return result;
		}
#else
		{
			Mat44 result = new Mat44();
			for (int c = 0; c < 4; ++c)
				for (int r = 0; r < 4; ++r)
					result.mCol[r].mValue = result.mCol[r].mValue.WithElement(c, mCol[c].mValue.GetElement(r));
			return result;
		}
#endif
	}

	/// <summary>Transpose four column vectors into four row vectors without going through a Mat44</summary>
	// Port: no counterpart in the source. The source's Transposed() result lives in registers and GetColumn3(i) with a
	// loop index is a register select after unrolling; here the Mat44 is an inline array that is address exposed, so it
	// is zeroed and stored to the stack and every variable-index read goes through memory. Same shuffles as Transposed().
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static void sTranspose4(Vec4Arg inC0, Vec4Arg inC1, Vec4Arg inC2, Vec4Arg inC3, out Vec4 outR0, out Vec4 outR1, out Vec4 outR2, out Vec4 outR3)
	{
#if JPH_USE_SSE
		{
			Vector128<float> tmp1 = Sse.Shuffle(inC0.mValue, inC1.mValue, (byte)((1 << 6) | (0 << 4) | (1 << 2) | 0));
			Vector128<float> tmp3 = Sse.Shuffle(inC0.mValue, inC1.mValue, (byte)((3 << 6) | (2 << 4) | (3 << 2) | 2));
			Vector128<float> tmp2 = Sse.Shuffle(inC2.mValue, inC3.mValue, (byte)((1 << 6) | (0 << 4) | (1 << 2) | 0));
			Vector128<float> tmp4 = Sse.Shuffle(inC2.mValue, inC3.mValue, (byte)((3 << 6) | (2 << 4) | (3 << 2) | 2));

			outR0 = new Vec4(Sse.Shuffle(tmp1, tmp2, (byte)((2 << 6) | (0 << 4) | (2 << 2) | 0)));
			outR1 = new Vec4(Sse.Shuffle(tmp1, tmp2, (byte)((3 << 6) | (1 << 4) | (3 << 2) | 1)));
			outR2 = new Vec4(Sse.Shuffle(tmp3, tmp4, (byte)((2 << 6) | (0 << 4) | (2 << 2) | 0)));
			outR3 = new Vec4(Sse.Shuffle(tmp3, tmp4, (byte)((3 << 6) | (1 << 4) | (3 << 2) | 1)));
		}
#elif JPH_USE_NEON
		{
			Vector128<float> tmp1_0 = AdvSimd.Arm64.ZipLow(inC0.mValue, inC2.mValue);
			Vector128<float> tmp1_1 = AdvSimd.Arm64.ZipHigh(inC0.mValue, inC2.mValue);
			Vector128<float> tmp2_0 = AdvSimd.Arm64.ZipLow(inC1.mValue, inC3.mValue);
			Vector128<float> tmp2_1 = AdvSimd.Arm64.ZipHigh(inC1.mValue, inC3.mValue);
			outR0 = new Vec4(AdvSimd.Arm64.ZipLow(tmp1_0, tmp2_0));
			outR1 = new Vec4(AdvSimd.Arm64.ZipHigh(tmp1_0, tmp2_0));
			outR2 = new Vec4(AdvSimd.Arm64.ZipLow(tmp1_1, tmp2_1));
			outR3 = new Vec4(AdvSimd.Arm64.ZipHigh(tmp1_1, tmp2_1));
		}
#else
		{
			Mat44 t = new Mat44(inC0, inC1, inC2, inC3).Transposed();
			outR0 = t.mCol[0];
			outR1 = t.mCol[1];
			outR2 = t.mCol[2];
			outR3 = t.mCol[3];
		}
#endif
	}

	/// <summary>Transpose 3x3 subpart of matrix</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Mat44 Transposed3x3()
	{
		Mat44 result = new Mat44();
#if JPH_USE_SSE
		{
			Vector128<float> zero = Vector128<float>.Zero;
			Vector128<float> tmp1 = Sse.Shuffle(mCol[0].mValue, mCol[1].mValue, (byte)((1 << 6) | (0 << 4) | (1 << 2) | 0));
			Vector128<float> tmp3 = Sse.Shuffle(mCol[0].mValue, mCol[1].mValue, (byte)((3 << 6) | (2 << 4) | (3 << 2) | 2));
			Vector128<float> tmp2 = Sse.Shuffle(mCol[2].mValue, zero, (byte)((1 << 6) | (0 << 4) | (1 << 2) | 0));
			Vector128<float> tmp4 = Sse.Shuffle(mCol[2].mValue, zero, (byte)((3 << 6) | (2 << 4) | (3 << 2) | 2));

			result.mCol[0].mValue = Sse.Shuffle(tmp1, tmp2, (byte)((2 << 6) | (0 << 4) | (2 << 2) | 0));
			result.mCol[1].mValue = Sse.Shuffle(tmp1, tmp2, (byte)((3 << 6) | (1 << 4) | (3 << 2) | 1));
			result.mCol[2].mValue = Sse.Shuffle(tmp3, tmp4, (byte)((2 << 6) | (0 << 4) | (2 << 2) | 0));
		}
#elif JPH_USE_NEON
		{
			Vector128<float> tmp1_0 = AdvSimd.Arm64.ZipLow(mCol[0].mValue, mCol[2].mValue);
			Vector128<float> tmp1_1 = AdvSimd.Arm64.ZipHigh(mCol[0].mValue, mCol[2].mValue);
			Vector128<float> tmp2_0 = AdvSimd.Arm64.ZipLow(mCol[1].mValue, AdvSimd.DuplicateToVector128(0.0f));
			Vector128<float> tmp2_1 = AdvSimd.Arm64.ZipHigh(mCol[1].mValue, AdvSimd.DuplicateToVector128(0.0f));
			Vector128<float> tmp3_0 = AdvSimd.Arm64.ZipLow(tmp1_0, tmp2_0);
			Vector128<float> tmp3_1 = AdvSimd.Arm64.ZipHigh(tmp1_0, tmp2_0);
			Vector128<float> tmp4_0 = AdvSimd.Arm64.ZipLow(tmp1_1, tmp2_1);
			Vector128<float> tmp4_1 = AdvSimd.Arm64.ZipHigh(tmp1_1, tmp2_1);

			result.mCol[0].mValue = tmp3_0;
			result.mCol[1].mValue = tmp3_1;
			result.mCol[2].mValue = tmp4_0;
		}
#else
		{
			for (int c = 0; c < 3; ++c)
			{
				for (int r = 0; r < 3; ++r)
					result.mCol[c].mValue = result.mCol[c].mValue.WithElement(r, mCol[r].mValue.GetElement(c));
				result.mCol[c].mValue = result.mCol[c].mValue.WithElement(3, 0);
			}
		}
#endif
		result.mCol[3] = new Vec4(0, 0, 0, 1);
		return result;
	}

	/// <summary>Inverse 4x4 matrix</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Mat44 Inversed()
	{
#if JPH_USE_SSE
		{
			// Algorithm from: http://download.intel.com/design/PentiumIII/sml/24504301.pdf
			// Streaming SIMD Extensions - Inverse of 4x4 Matrix
			// Adapted to load data using _mm_shuffle_ps instead of loading from memory
			// Replaced _mm_rcp_ps with _mm_div_ps for better accuracy

			Vector128<float> tmp1 = Sse.Shuffle(mCol[0].mValue, mCol[1].mValue, (byte)((1 << 6) | (0 << 4) | (1 << 2) | 0));
			Vector128<float> row1 = Sse.Shuffle(mCol[2].mValue, mCol[3].mValue, (byte)((1 << 6) | (0 << 4) | (1 << 2) | 0));
			Vector128<float> row0 = Sse.Shuffle(tmp1, row1, (byte)((2 << 6) | (0 << 4) | (2 << 2) | 0));
			row1 = Sse.Shuffle(row1, tmp1, (byte)((3 << 6) | (1 << 4) | (3 << 2) | 1));
			tmp1 = Sse.Shuffle(mCol[0].mValue, mCol[1].mValue, (byte)((3 << 6) | (2 << 4) | (3 << 2) | 2));
			Vector128<float> row3 = Sse.Shuffle(mCol[2].mValue, mCol[3].mValue, (byte)((3 << 6) | (2 << 4) | (3 << 2) | 2));
			Vector128<float> row2 = Sse.Shuffle(tmp1, row3, (byte)((2 << 6) | (0 << 4) | (2 << 2) | 0));
			row3 = Sse.Shuffle(row3, tmp1, (byte)((3 << 6) | (1 << 4) | (3 << 2) | 1));

			tmp1 = Sse.Multiply(row2, row3);
			tmp1 = Sse.Shuffle(tmp1, tmp1, (byte)((2 << 6) | (3 << 4) | (0 << 2) | 1));
			Vector128<float> minor0 = Sse.Multiply(row1, tmp1);
			Vector128<float> minor1 = Sse.Multiply(row0, tmp1);
			tmp1 = Sse.Shuffle(tmp1, tmp1, (byte)((1 << 6) | (0 << 4) | (3 << 2) | 2));
			minor0 = Sse.Subtract(Sse.Multiply(row1, tmp1), minor0);
			minor1 = Sse.Subtract(Sse.Multiply(row0, tmp1), minor1);
			minor1 = Sse.Shuffle(minor1, minor1, (byte)((1 << 6) | (0 << 4) | (3 << 2) | 2));

			tmp1 = Sse.Multiply(row1, row2);
			tmp1 = Sse.Shuffle(tmp1, tmp1, (byte)((2 << 6) | (3 << 4) | (0 << 2) | 1));
			minor0 = Sse.Add(Sse.Multiply(row3, tmp1), minor0);
			Vector128<float> minor3 = Sse.Multiply(row0, tmp1);
			tmp1 = Sse.Shuffle(tmp1, tmp1, (byte)((1 << 6) | (0 << 4) | (3 << 2) | 2));
			minor0 = Sse.Subtract(minor0, Sse.Multiply(row3, tmp1));
			minor3 = Sse.Subtract(Sse.Multiply(row0, tmp1), minor3);
			minor3 = Sse.Shuffle(minor3, minor3, (byte)((1 << 6) | (0 << 4) | (3 << 2) | 2));

			tmp1 = Sse.Multiply(Sse.Shuffle(row1, row1, (byte)((1 << 6) | (0 << 4) | (3 << 2) | 2)), row3);
			tmp1 = Sse.Shuffle(tmp1, tmp1, (byte)((2 << 6) | (3 << 4) | (0 << 2) | 1));
			row2 = Sse.Shuffle(row2, row2, (byte)((1 << 6) | (0 << 4) | (3 << 2) | 2));
			minor0 = Sse.Add(Sse.Multiply(row2, tmp1), minor0);
			Vector128<float> minor2 = Sse.Multiply(row0, tmp1);
			tmp1 = Sse.Shuffle(tmp1, tmp1, (byte)((1 << 6) | (0 << 4) | (3 << 2) | 2));
			minor0 = Sse.Subtract(minor0, Sse.Multiply(row2, tmp1));
			minor2 = Sse.Subtract(Sse.Multiply(row0, tmp1), minor2);
			minor2 = Sse.Shuffle(minor2, minor2, (byte)((1 << 6) | (0 << 4) | (3 << 2) | 2));

			tmp1 = Sse.Multiply(row0, row1);
			tmp1 = Sse.Shuffle(tmp1, tmp1, (byte)((2 << 6) | (3 << 4) | (0 << 2) | 1));
			minor2 = Sse.Add(Sse.Multiply(row3, tmp1), minor2);
			minor3 = Sse.Subtract(Sse.Multiply(row2, tmp1), minor3);
			tmp1 = Sse.Shuffle(tmp1, tmp1, (byte)((1 << 6) | (0 << 4) | (3 << 2) | 2));
			minor2 = Sse.Subtract(Sse.Multiply(row3, tmp1), minor2);
			minor3 = Sse.Subtract(minor3, Sse.Multiply(row2, tmp1));

			tmp1 = Sse.Multiply(row0, row3);
			tmp1 = Sse.Shuffle(tmp1, tmp1, (byte)((2 << 6) | (3 << 4) | (0 << 2) | 1));
			minor1 = Sse.Subtract(minor1, Sse.Multiply(row2, tmp1));
			minor2 = Sse.Add(Sse.Multiply(row1, tmp1), minor2);
			tmp1 = Sse.Shuffle(tmp1, tmp1, (byte)((1 << 6) | (0 << 4) | (3 << 2) | 2));
			minor1 = Sse.Add(Sse.Multiply(row2, tmp1), minor1);
			minor2 = Sse.Subtract(minor2, Sse.Multiply(row1, tmp1));

			tmp1 = Sse.Multiply(row0, row2);
			tmp1 = Sse.Shuffle(tmp1, tmp1, (byte)((2 << 6) | (3 << 4) | (0 << 2) | 1));
			minor1 = Sse.Add(Sse.Multiply(row3, tmp1), minor1);
			minor3 = Sse.Subtract(minor3, Sse.Multiply(row1, tmp1));
			tmp1 = Sse.Shuffle(tmp1, tmp1, (byte)((1 << 6) | (0 << 4) | (3 << 2) | 2));
			minor1 = Sse.Subtract(minor1, Sse.Multiply(row3, tmp1));
			minor3 = Sse.Add(Sse.Multiply(row1, tmp1), minor3);

			Vector128<float> det = Sse.Multiply(row0, minor0);
			det = Sse.Add(Sse.Shuffle(det, det, (byte)((2 << 6) | (3 << 4) | (0 << 2) | 1)), det); // Original code did (x + z) + (y + w), changed to (x + y) + (z + w) to match the ARM code below and make the result cross platform deterministic
			det = Sse.AddScalar(Sse.Shuffle(det, det, (byte)((1 << 6) | (0 << 4) | (3 << 2) | 2)), det);
			det = Sse.DivideScalar(Vector128.CreateScalar(1.0f), det);
			det = Sse.Shuffle(det, det, (byte)((0 << 6) | (0 << 4) | (0 << 2) | 0));

			Mat44 result = new Mat44();
			result.mCol[0].mValue = Sse.Multiply(det, minor0);
			result.mCol[1].mValue = Sse.Multiply(det, minor1);
			result.mCol[2].mValue = Sse.Multiply(det, minor2);
			result.mCol[3].mValue = Sse.Multiply(det, minor3);
			return result;
		}
#elif JPH_USE_NEON
		{
			// Adapted from the SSE version, there's surprising few articles about efficient ways of calculating an inverse for ARM on the internet
			Vector128<float> tmp1 = JPH_NEON_SHUFFLE_F32x4(mCol[0].mValue, mCol[1].mValue, 0, 1, 4, 5);
			Vector128<float> row1 = JPH_NEON_SHUFFLE_F32x4(mCol[2].mValue, mCol[3].mValue, 0, 1, 4, 5);
			Vector128<float> row0 = JPH_NEON_SHUFFLE_F32x4(tmp1, row1, 0, 2, 4, 6);
			row1 = JPH_NEON_SHUFFLE_F32x4(row1, tmp1, 1, 3, 5, 7);
			tmp1 = JPH_NEON_SHUFFLE_F32x4(mCol[0].mValue, mCol[1].mValue, 2, 3, 6, 7);
			Vector128<float> row3 = JPH_NEON_SHUFFLE_F32x4(mCol[2].mValue, mCol[3].mValue, 2, 3, 6, 7);
			Vector128<float> row2 = JPH_NEON_SHUFFLE_F32x4(tmp1, row3, 0, 2, 4, 6);
			row3 = JPH_NEON_SHUFFLE_F32x4(row3, tmp1, 1, 3, 5, 7);

			tmp1 = AdvSimd.Multiply(row2, row3);
			tmp1 = JPH_NEON_SHUFFLE_F32x4(tmp1, tmp1, 1, 0, 3, 2);
			Vector128<float> minor0 = AdvSimd.Multiply(row1, tmp1);
			Vector128<float> minor1 = AdvSimd.Multiply(row0, tmp1);
			tmp1 = JPH_NEON_SHUFFLE_F32x4(tmp1, tmp1, 2, 3, 0, 1);
			minor0 = AdvSimd.Subtract(AdvSimd.Multiply(row1, tmp1), minor0);
			minor1 = AdvSimd.Subtract(AdvSimd.Multiply(row0, tmp1), minor1);
			minor1 = JPH_NEON_SHUFFLE_F32x4(minor1, minor1, 2, 3, 0, 1);

			tmp1 = AdvSimd.Multiply(row1, row2);
			tmp1 = JPH_NEON_SHUFFLE_F32x4(tmp1, tmp1, 1, 0, 3, 2);
			minor0 = AdvSimd.Add(AdvSimd.Multiply(row3, tmp1), minor0);
			Vector128<float> minor3 = AdvSimd.Multiply(row0, tmp1);
			tmp1 = JPH_NEON_SHUFFLE_F32x4(tmp1, tmp1, 2, 3, 0, 1);
			minor0 = AdvSimd.Subtract(minor0, AdvSimd.Multiply(row3, tmp1));
			minor3 = AdvSimd.Subtract(AdvSimd.Multiply(row0, tmp1), minor3);
			minor3 = JPH_NEON_SHUFFLE_F32x4(minor3, minor3, 2, 3, 0, 1);

			tmp1 = JPH_NEON_SHUFFLE_F32x4(row1, row1, 2, 3, 0, 1);
			tmp1 = AdvSimd.Multiply(tmp1, row3);
			tmp1 = JPH_NEON_SHUFFLE_F32x4(tmp1, tmp1, 1, 0, 3, 2);
			row2 = JPH_NEON_SHUFFLE_F32x4(row2, row2, 2, 3, 0, 1);
			minor0 = AdvSimd.Add(AdvSimd.Multiply(row2, tmp1), minor0);
			Vector128<float> minor2 = AdvSimd.Multiply(row0, tmp1);
			tmp1 = JPH_NEON_SHUFFLE_F32x4(tmp1, tmp1, 2, 3, 0, 1);
			minor0 = AdvSimd.Subtract(minor0, AdvSimd.Multiply(row2, tmp1));
			minor2 = AdvSimd.Subtract(AdvSimd.Multiply(row0, tmp1), minor2);
			minor2 = JPH_NEON_SHUFFLE_F32x4(minor2, minor2, 2, 3, 0, 1);

			tmp1 = AdvSimd.Multiply(row0, row1);
			tmp1 = JPH_NEON_SHUFFLE_F32x4(tmp1, tmp1, 1, 0, 3, 2);
			minor2 = AdvSimd.Add(AdvSimd.Multiply(row3, tmp1), minor2);
			minor3 = AdvSimd.Subtract(AdvSimd.Multiply(row2, tmp1), minor3);
			tmp1 = JPH_NEON_SHUFFLE_F32x4(tmp1, tmp1, 2, 3, 0, 1);
			minor2 = AdvSimd.Subtract(AdvSimd.Multiply(row3, tmp1), minor2);
			minor3 = AdvSimd.Subtract(minor3, AdvSimd.Multiply(row2, tmp1));

			tmp1 = AdvSimd.Multiply(row0, row3);
			tmp1 = JPH_NEON_SHUFFLE_F32x4(tmp1, tmp1, 1, 0, 3, 2);
			minor1 = AdvSimd.Subtract(minor1, AdvSimd.Multiply(row2, tmp1));
			minor2 = AdvSimd.Add(AdvSimd.Multiply(row1, tmp1), minor2);
			tmp1 = JPH_NEON_SHUFFLE_F32x4(tmp1, tmp1, 2, 3, 0, 1);
			minor1 = AdvSimd.Add(AdvSimd.Multiply(row2, tmp1), minor1);
			minor2 = AdvSimd.Subtract(minor2, AdvSimd.Multiply(row1, tmp1));

			tmp1 = AdvSimd.Multiply(row0, row2);
			tmp1 = JPH_NEON_SHUFFLE_F32x4(tmp1, tmp1, 1, 0, 3, 2);
			minor1 = AdvSimd.Add(AdvSimd.Multiply(row3, tmp1), minor1);
			minor3 = AdvSimd.Subtract(minor3, AdvSimd.Multiply(row1, tmp1));
			tmp1 = JPH_NEON_SHUFFLE_F32x4(tmp1, tmp1, 2, 3, 0, 1);
			minor1 = AdvSimd.Subtract(minor1, AdvSimd.Multiply(row3, tmp1));
			minor3 = AdvSimd.Add(AdvSimd.Multiply(row1, tmp1), minor3);

			Vector128<float> det = AdvSimd.Multiply(row0, minor0);
			Vector128<float> det_pairs = AdvSimd.Arm64.AddPairwise(det, det); // vaddvq_f32: [x + y, z + w, x + y, z + w], then (x + y) + (z + w)
			det = AdvSimd.DuplicateToVector128(AdvSimd.Arm64.AddPairwise(det_pairs, det_pairs).ToScalar());
			det = AdvSimd.Arm64.Divide(AdvSimd.DuplicateToVector128(1.0f), det);

			Mat44 result = new Mat44();
			result.mCol[0].mValue = AdvSimd.Multiply(det, minor0);
			result.mCol[1].mValue = AdvSimd.Multiply(det, minor1);
			result.mCol[2].mValue = AdvSimd.Multiply(det, minor2);
			result.mCol[3].mValue = AdvSimd.Multiply(det, minor3);
			return result;
		}
#else
		{
			float m00 = mCol[0].mValue.GetElement(0), m10 = mCol[0].mValue.GetElement(1), m20 = mCol[0].mValue.GetElement(2), m30 = mCol[0].mValue.GetElement(3);
			float m01 = mCol[1].mValue.GetElement(0), m11 = mCol[1].mValue.GetElement(1), m21 = mCol[1].mValue.GetElement(2), m31 = mCol[1].mValue.GetElement(3);
			float m02 = mCol[2].mValue.GetElement(0), m12 = mCol[2].mValue.GetElement(1), m22 = mCol[2].mValue.GetElement(2), m32 = mCol[2].mValue.GetElement(3);
			float m03 = mCol[3].mValue.GetElement(0), m13 = mCol[3].mValue.GetElement(1), m23 = mCol[3].mValue.GetElement(2), m33 = mCol[3].mValue.GetElement(3);

			float m10211120 = m10 * m21 - m11 * m20;
			float m10221220 = m10 * m22 - m12 * m20;
			float m10231320 = m10 * m23 - m13 * m20;
			float m10311130 = m10 * m31 - m11 * m30;
			float m10321230 = m10 * m32 - m12 * m30;
			float m10331330 = m10 * m33 - m13 * m30;
			float m11221221 = m11 * m22 - m12 * m21;
			float m11231321 = m11 * m23 - m13 * m21;
			float m11321231 = m11 * m32 - m12 * m31;
			float m11331331 = m11 * m33 - m13 * m31;
			float m12231322 = m12 * m23 - m13 * m22;
			float m12331332 = m12 * m33 - m13 * m32;
			float m20312130 = m20 * m31 - m21 * m30;
			float m20322230 = m20 * m32 - m22 * m30;
			float m20332330 = m20 * m33 - m23 * m30;
			float m21322231 = m21 * m32 - m22 * m31;
			float m21332331 = m21 * m33 - m23 * m31;
			float m22332332 = m22 * m33 - m23 * m32;

			Vec4 col0 = new Vec4(m11 * m22332332 - m12 * m21332331 + m13 * m21322231,		-m10 * m22332332 + m12 * m20332330 - m13 * m20322230,		m10 * m21332331 - m11 * m20332330 + m13 * m20312130,		-m10 * m21322231 + m11 * m20322230 - m12 * m20312130);
			Vec4 col1 = new Vec4(-m01 * m22332332 + m02 * m21332331 - m03 * m21322231,		m00 * m22332332 - m02 * m20332330 + m03 * m20322230,		-m00 * m21332331 + m01 * m20332330 - m03 * m20312130,		m00 * m21322231 - m01 * m20322230 + m02 * m20312130);
			Vec4 col2 = new Vec4(m01 * m12331332 - m02 * m11331331 + m03 * m11321231,		-m00 * m12331332 + m02 * m10331330 - m03 * m10321230,		m00 * m11331331 - m01 * m10331330 + m03 * m10311130,		-m00 * m11321231 + m01 * m10321230 - m02 * m10311130);
			Vec4 col3 = new Vec4(-m01 * m12231322 + m02 * m11231321 - m03 * m11221221,		m00 * m12231322 - m02 * m10231320 + m03 * m10221220,		-m00 * m11231321 + m01 * m10231320 - m03 * m10211120,		m00 * m11221221 - m01 * m10221220 + m02 * m10211120);

			float det = m00 * col0.mValue.GetElement(0) + m01 * col0.mValue.GetElement(1) + m02 * col0.mValue.GetElement(2) + m03 * col0.mValue.GetElement(3);

			return new Mat44(col0 / det, col1 / det, col2 / det, col3 / det);
		}
#endif
	}

	/// <summary>Inverse 4x4 matrix when it only contains rotation and translation</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Mat44 InversedRotationTranslation()
	{
		Mat44 m = Transposed3x3();
		m.SetTranslation(-m.Multiply3x3(GetTranslation()));
		return m;
	}

	/// <summary>Get the determinant of a 3x3 matrix</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly float GetDeterminant3x3()
	{
		return GetAxisX().Dot(GetAxisY().CrossPrecise(GetAxisZ()));
	}

	/// <summary>Get the adjoint of a 3x3 matrix</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Mat44 Adjointed3x3()
	{
		return new Mat44(
			new Vec4(mCol[1].mValue.GetElement(1), mCol[2].mValue.GetElement(1), mCol[0].mValue.GetElement(1), 0) * new Vec4(mCol[2].mValue.GetElement(2), mCol[0].mValue.GetElement(2), mCol[1].mValue.GetElement(2), 0)
				- new Vec4(mCol[2].mValue.GetElement(1), mCol[0].mValue.GetElement(1), mCol[1].mValue.GetElement(1), 0) * new Vec4(mCol[1].mValue.GetElement(2), mCol[2].mValue.GetElement(2), mCol[0].mValue.GetElement(2), 0),
			new Vec4(mCol[2].mValue.GetElement(0), mCol[0].mValue.GetElement(0), mCol[1].mValue.GetElement(0), 0) * new Vec4(mCol[1].mValue.GetElement(2), mCol[2].mValue.GetElement(2), mCol[0].mValue.GetElement(2), 0)
				- new Vec4(mCol[1].mValue.GetElement(0), mCol[2].mValue.GetElement(0), mCol[0].mValue.GetElement(0), 0) * new Vec4(mCol[2].mValue.GetElement(2), mCol[0].mValue.GetElement(2), mCol[1].mValue.GetElement(2), 0),
			new Vec4(mCol[1].mValue.GetElement(0), mCol[2].mValue.GetElement(0), mCol[0].mValue.GetElement(0), 0) * new Vec4(mCol[2].mValue.GetElement(1), mCol[0].mValue.GetElement(1), mCol[1].mValue.GetElement(1), 0)
				- new Vec4(mCol[2].mValue.GetElement(0), mCol[0].mValue.GetElement(0), mCol[1].mValue.GetElement(0), 0) * new Vec4(mCol[1].mValue.GetElement(1), mCol[2].mValue.GetElement(1), mCol[0].mValue.GetElement(1), 0),
			new Vec4(0, 0, 0, 1));
	}

	/// <summary>Inverse 3x3 matrix</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Mat44 Inversed3x3()
	{
		float det = GetDeterminant3x3();

		return new Mat44(
			(new Vec4(mCol[1].mValue.GetElement(1), mCol[2].mValue.GetElement(1), mCol[0].mValue.GetElement(1), 0) * new Vec4(mCol[2].mValue.GetElement(2), mCol[0].mValue.GetElement(2), mCol[1].mValue.GetElement(2), 0)
				- new Vec4(mCol[2].mValue.GetElement(1), mCol[0].mValue.GetElement(1), mCol[1].mValue.GetElement(1), 0) * new Vec4(mCol[1].mValue.GetElement(2), mCol[2].mValue.GetElement(2), mCol[0].mValue.GetElement(2), 0)) / det,
			(new Vec4(mCol[2].mValue.GetElement(0), mCol[0].mValue.GetElement(0), mCol[1].mValue.GetElement(0), 0) * new Vec4(mCol[1].mValue.GetElement(2), mCol[2].mValue.GetElement(2), mCol[0].mValue.GetElement(2), 0)
				- new Vec4(mCol[1].mValue.GetElement(0), mCol[2].mValue.GetElement(0), mCol[0].mValue.GetElement(0), 0) * new Vec4(mCol[2].mValue.GetElement(2), mCol[0].mValue.GetElement(2), mCol[1].mValue.GetElement(2), 0)) / det,
			(new Vec4(mCol[1].mValue.GetElement(0), mCol[2].mValue.GetElement(0), mCol[0].mValue.GetElement(0), 0) * new Vec4(mCol[2].mValue.GetElement(1), mCol[0].mValue.GetElement(1), mCol[1].mValue.GetElement(1), 0)
				- new Vec4(mCol[2].mValue.GetElement(0), mCol[0].mValue.GetElement(0), mCol[1].mValue.GetElement(0), 0) * new Vec4(mCol[1].mValue.GetElement(1), mCol[2].mValue.GetElement(1), mCol[0].mValue.GetElement(1), 0)) / det,
			new Vec4(0, 0, 0, 1));
	}

	/// <summary>*this = inM.Inversed3x3(), returns false if the matrix is singular in which case *this is unchanged</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public bool SetInversed3x3(Mat44Arg inM)
	{
		float det = inM.GetDeterminant3x3();

		// If the determinant is zero the matrix is singular and we return false
		if (det == 0.0f)
			return false;

		// Finish calculating the inverse
		this = inM.Adjointed3x3();
		mCol[0] /= det;
		mCol[1] /= det;
		mCol[2] /= det;
		return true;
	}

	/// <summary>Get rotation part only (note: retains the first 3 values from the bottom row)</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Mat44 GetRotation()
	{
		JPH.Assert(mCol[0][3] == 0.0f);
		JPH.Assert(mCol[1][3] == 0.0f);
		JPH.Assert(mCol[2][3] == 0.0f);

		return new Mat44(mCol[0], mCol[1], mCol[2], new Vec4(0, 0, 0, 1));
	}

	/// <summary>Equivalent of JPH_NEON_SHUFFLE_F32x4 (__builtin_shufflevector): indices 0-3 select from inV1, 4-7 from inV2</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private static Vector128<float> JPH_NEON_SHUFFLE_F32x4(Vector128<float> inV1, Vector128<float> inV2, int inIndex1, int inIndex2, int inIndex3, int inIndex4)
	{
		return Vector128.Create(inIndex1 < 4 ? inV1.GetElement(inIndex1) : inV2.GetElement(inIndex1 - 4),
								inIndex2 < 4 ? inV1.GetElement(inIndex2) : inV2.GetElement(inIndex2 - 4),
								inIndex3 < 4 ? inV1.GetElement(inIndex3) : inV2.GetElement(inIndex3 - 4),
								inIndex4 < 4 ? inV1.GetElement(inIndex4) : inV2.GetElement(inIndex4 - 4));
	}

	/// <summary>Get rotation part only (note: also clears the bottom row)</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Mat44 GetRotationSafe()
	{
#if JPH_USE_AVX512
		{
			return new Mat44(new Vec4(mCol[0].mValue.GetElement(0), mCol[0].mValue.GetElement(1), mCol[0].mValue.GetElement(2), 0),
							 new Vec4(mCol[1].mValue.GetElement(0), mCol[1].mValue.GetElement(1), mCol[1].mValue.GetElement(2), 0),
							 new Vec4(mCol[2].mValue.GetElement(0), mCol[2].mValue.GetElement(1), mCol[2].mValue.GetElement(2), 0),
							 new Vec4(0, 0, 0, 1));
		}
#elif JPH_USE_SSE4_1
		{
			Vector128<float> zero = Vector128<float>.Zero;
			return new Mat44(Sse41.Blend(mCol[0].mValue, zero, 8),
							 Sse41.Blend(mCol[1].mValue, zero, 8),
							 Sse41.Blend(mCol[2].mValue, zero, 8),
							 new Vec4(0, 0, 0, 1));
		}
#elif JPH_USE_NEON
		{
			return new Mat44(AdvSimd.Insert(mCol[0].mValue, 3, 0.0f),
							 AdvSimd.Insert(mCol[1].mValue, 3, 0.0f),
							 AdvSimd.Insert(mCol[2].mValue, 3, 0.0f),
							 new Vec4(0, 0, 0, 1));
		}
#else
		{
			return new Mat44(new Vec4(mCol[0].mValue.GetElement(0), mCol[0].mValue.GetElement(1), mCol[0].mValue.GetElement(2), 0),
							 new Vec4(mCol[1].mValue.GetElement(0), mCol[1].mValue.GetElement(1), mCol[1].mValue.GetElement(2), 0),
							 new Vec4(mCol[2].mValue.GetElement(0), mCol[2].mValue.GetElement(1), mCol[2].mValue.GetElement(2), 0),
							 new Vec4(0, 0, 0, 1));
		}
#endif
	}

	/// <summary>Updates the rotation part of this matrix (the first 3 columns)</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetRotation(Mat44Arg inRotation)
	{
		mCol[0] = inRotation.mCol[0];
		mCol[1] = inRotation.mCol[1];
		mCol[2] = inRotation.mCol[2];
	}

	/// <summary>Convert to quaternion</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Quat GetQuaternion()
	{
		float tr = mCol[0].mValue.GetElement(0) + mCol[1].mValue.GetElement(1) + mCol[2].mValue.GetElement(2);

		if (tr >= 0.0f)
		{
			float s = Sqrt(tr + 1.0f);
			float @is = 0.5f / s;
			return new Quat(
				(mCol[1].mValue.GetElement(2) - mCol[2].mValue.GetElement(1)) * @is,
				(mCol[2].mValue.GetElement(0) - mCol[0].mValue.GetElement(2)) * @is,
				(mCol[0].mValue.GetElement(1) - mCol[1].mValue.GetElement(0)) * @is,
				0.5f * s);
		}
		else
		{
			int i = 0;
			if (mCol[1].mValue.GetElement(1) > mCol[0].mValue.GetElement(0)) i = 1;
			if (mCol[2].mValue.GetElement(2) > mCol[i].mValue.GetElement(i)) i = 2;

			if (i == 0)
			{
				float s = Sqrt(mCol[0].mValue.GetElement(0) - (mCol[1].mValue.GetElement(1) + mCol[2].mValue.GetElement(2)) + 1);
				float @is = 0.5f / s;
				return new Quat(
					0.5f * s,
					(mCol[1].mValue.GetElement(0) + mCol[0].mValue.GetElement(1)) * @is,
					(mCol[0].mValue.GetElement(2) + mCol[2].mValue.GetElement(0)) * @is,
					(mCol[1].mValue.GetElement(2) - mCol[2].mValue.GetElement(1)) * @is);
			}
			else if (i == 1)
			{
				float s = Sqrt(mCol[1].mValue.GetElement(1) - (mCol[2].mValue.GetElement(2) + mCol[0].mValue.GetElement(0)) + 1);
				float @is = 0.5f / s;
				return new Quat(
					(mCol[1].mValue.GetElement(0) + mCol[0].mValue.GetElement(1)) * @is,
					0.5f * s,
					(mCol[2].mValue.GetElement(1) + mCol[1].mValue.GetElement(2)) * @is,
					(mCol[2].mValue.GetElement(0) - mCol[0].mValue.GetElement(2)) * @is);
			}
			else
			{
				JPH.Assert(i == 2);

				float s = Sqrt(mCol[2].mValue.GetElement(2) - (mCol[0].mValue.GetElement(0) + mCol[1].mValue.GetElement(1)) + 1);
				float @is = 0.5f / s;
				return new Quat(
					(mCol[0].mValue.GetElement(2) + mCol[2].mValue.GetElement(0)) * @is,
					(mCol[2].mValue.GetElement(1) + mCol[1].mValue.GetElement(2)) * @is,
					0.5f * s,
					(mCol[0].mValue.GetElement(1) - mCol[1].mValue.GetElement(0)) * @is);
			}
		}
	}

	/// <summary>Get matrix that transforms a direction with the same transform as this matrix (length is not preserved)</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Mat44 GetDirectionPreservingMatrix() { return GetRotation().Inversed3x3().Transposed3x3(); }

	/// <summary>Pre multiply by translation matrix: result = this * Mat44::sTranslation(inTranslation)</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Mat44 PreTranslated(Vec3Arg inTranslation)
	{
		return new Mat44(mCol[0], mCol[1], mCol[2], new Vec4(GetTranslation() + Multiply3x3(inTranslation), 1));
	}

	/// <summary>Post multiply by translation matrix: result = Mat44::sTranslation(inTranslation) * this (i.e. add inTranslation to the 4-th column)</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Mat44 PostTranslated(Vec3Arg inTranslation)
	{
		return new Mat44(mCol[0], mCol[1], mCol[2], new Vec4(GetTranslation() + inTranslation, 1));
	}

	/// <summary>Scale a matrix: result = this * Mat44::sScale(inScale)</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Mat44 PreScaled(Vec3Arg inScale)
	{
		return new Mat44(inScale.GetX() * mCol[0], inScale.GetY() * mCol[1], inScale.GetZ() * mCol[2], mCol[3]);
	}

	/// <summary>Scale a matrix: result = Mat44::sScale(inScale) * this</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Mat44 PostScaled(Vec3Arg inScale)
	{
		Vec4 scale = new Vec4(inScale, 1);
		return new Mat44(scale * mCol[0], scale * mCol[1], scale * mCol[2], scale * mCol[3]);
	}

	/// <summary>
	/// Decompose a matrix into a rotation &amp; translation part and into a scale part so that:
	/// this = return_value * Mat44::sScale(outScale).
	/// This equation only holds when the matrix is orthogonal, if it is not the returned matrix
	/// will be made orthogonal using the modified Gram-Schmidt algorithm (see: https://en.wikipedia.org/wiki/Gram%E2%80%93Schmidt_process)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Mat44 Decompose(out Vec3 outScale)
	{
		// Start the modified Gram-Schmidt algorithm
		// X axis will just be normalized
		Vec3 x = GetAxisX();

		// Make Y axis perpendicular to X
		Vec3 y = GetAxisY();
		float x_dot_x = x.LengthSq();
		y -= (x.Dot(y) / x_dot_x) * x;

		// Make Z axis perpendicular to X
		Vec3 z = GetAxisZ();
		z -= (x.Dot(z) / x_dot_x) * x;

		// Make Z axis perpendicular to Y
		float y_dot_y = y.LengthSq();
		z -= (y.Dot(z) / y_dot_y) * y;

		// Determine the scale
		float z_dot_z = z.LengthSq();
		outScale = new Vec3(x_dot_x, y_dot_y, z_dot_z).Sqrt();

		// If the resulting x, y and z vectors don't form a right handed matrix, flip the z axis.
		if (x.Cross(y).Dot(z) < 0.0f)
			outScale.SetZ(-outScale.GetZ());

		// Determine the rotation and translation
		return new Mat44(new Vec4(x / outScale.GetX(), 0), new Vec4(y / outScale.GetY(), 0), new Vec4(z / outScale.GetZ(), 0), GetColumn4(3));
	}

#if !JPH_DOUBLE_PRECISION
	/// <summary>In single precision mode just return the matrix itself</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Mat44 ToMat44() { return this; }
#endif // !JPH_DOUBLE_PRECISION

	/// <summary>To String</summary>
	public static TextWriter WriteToStream(TextWriter inStream, in Mat44 inM)
	{
		Vec4.WriteToStream(inStream, inM.mCol[0]);
		inStream.Write(", ");
		Vec4.WriteToStream(inStream, inM.mCol[1]);
		inStream.Write(", ");
		Vec4.WriteToStream(inStream, inM.mCol[2]);
		inStream.Write(", ");
		Vec4.WriteToStream(inStream, inM.mCol[3]);
		return inStream;
	}

	public override readonly string ToString()
	{
		StringWriter writer = new StringWriter(CultureInfo.InvariantCulture);
		WriteToStream(writer, this);
		return writer.ToString();
	}

	// Perf: four named fields rather than [InlineArray(4)], same layout. An inline array is reached only through its element
	// reference helper, so the JIT keeps every Mat44 local in memory; named fields indexed by a constant fold to field accesses
	// and a local can live in registers, as the source's Vec4 mCol[4] does.
	public struct mCol_Array
	{
		private Vec4 mElement0, mElement1, mElement2, mElement3;

		[System.Diagnostics.CodeAnalysis.UnscopedRef]
		public ref Vec4 this[int inIndex]
		{
			[MethodImpl(MethodImplOptions.AggressiveInlining)]
			get
			{
				JPH.Assert((uint)inIndex < 4);
				return ref Unsafe.Add(ref mElement0, inIndex);
			}
		}
	}
	internal mCol_Array mCol;												// Column
}

// static_assert(std::is_trivially_default_constructible<Mat44>() && std::is_trivially_copyable<Mat44>(), "Is supposed to be a trivial type!");
