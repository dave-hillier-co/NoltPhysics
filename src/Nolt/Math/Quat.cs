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
/// Quaternion class, quaternions are 4 dimensional vectors which can describe rotations in 3 dimensional
/// space if their length is 1.
///
/// They are written as:
///
/// \f$q = w + x \: i + y \: j + z \: k\f$
///
/// or in vector notation:
///
/// \f$q = [w, v] = [w, x, y, z]\f$
///
/// Where:
///
/// w = the real part
/// v = the imaginary part, (x, y, z)
///
/// Note that we store the quaternion in a Vec4 as [x, y, z, w] because that makes
/// it easy to extract the rotation axis of the quaternion:
///
/// q = [cos(angle / 2), sin(angle / 2) * rotation_axis]
/// </summary>
public struct Quat
{
	// @name Constructors
	// @{
	// Quat() = default; ///< Intentionally not initialized for performance reasons
	// Quat(const Quat &inRHS) = default;
	// Quat &operator = (const Quat &inRHS) = default;
	public Quat(float x, float y, float z, float w)
	{
		mValue = new Vec4(x, y, z, w);
	}

	public Quat(in Float4 v)
	{
		mValue = Vec4.sLoadFloat4(v);
	}

	public Quat(Vec4Arg v)
	{
		mValue = v;
	}
	// @}

	// @name Tests
	// @{

	/// <summary>
	/// Check if two quaternions are exactly equal
	/// </summary>
	public static bool operator ==(QuatArg lhs, QuatArg rhs) => lhs.mValue == rhs.mValue;

	/// <summary>
	/// Check if two quaternions are different
	/// </summary>
	public static bool operator !=(QuatArg lhs, QuatArg rhs) => lhs.mValue != rhs.mValue;

	public override readonly bool Equals(object? obj) => obj is Quat q && this == q;

	public override readonly int GetHashCode() => throw new NotSupportedException();

	/// <summary>
	/// If this quaternion is close to inRHS. Note that q and -q represent the same rotation, this is not checked here.
	/// </summary>
	public readonly bool IsClose(QuatArg rhs, float maxDistSq = 1.0e-12f) => mValue.IsClose(rhs.mValue, maxDistSq);

	/// <summary>
	/// If the length^2 of this quaternion is within the range [1 - inTolerance, 1 + inTolerance]
	/// </summary>
	public readonly bool IsNormalized(float tolerance = 1.0e-5f) => mValue.IsNormalized(tolerance);

	/// <summary>
	/// If any component of this quaternion is a NaN (not a number)
	/// </summary>
	public readonly bool IsNaN() => mValue.IsNaN();

	// @}
	// @name Get components
	// @{

	/// <summary>
	/// Get X component (imaginary part i)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly float GetX() => mValue.GetX();

	/// <summary>
	/// Get Y component (imaginary part j)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly float GetY() => mValue.GetY();

	/// <summary>
	/// Get Z component (imaginary part k)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly float GetZ() => mValue.GetZ();

	/// <summary>
	/// Get W component (real part)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly float GetW() => mValue.GetW();

	/// <summary>
	/// Get the imaginary part of the quaternion
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 GetXYZ() => new Vec3(mValue);

	/// <summary>
	/// Get the quaternion as a Vec4
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec4 GetXYZW() => mValue;

	/// <summary>
	/// Set individual components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetX(float x) => mValue.SetX(x);
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetY(float y) => mValue.SetY(y);
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetZ(float z) => mValue.SetZ(z);
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void SetW(float w) => mValue.SetW(w);

	/// <summary>
	/// Set all components
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void Set(float x, float y, float z, float w) => mValue.Set(x, y, z, w);

	// @}
	// @name Default quaternions
	// @{

	/// <summary>
	/// @return [0, 0, 0, 0]
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Quat sZero() => new Quat(Vec4.sZero());

	/// <summary>
	/// @return [1, 0, 0, 0] (or in storage format Quat(0, 0, 0, 1))
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Quat sIdentity() => new Quat(0, 0, 0, 1);

	// @}

	/// <summary>
	/// Rotation from axis and angle
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Quat sRotation(Vec3Arg axis, float angle)
	{
		// returns [inAxis * sin(0.5f * inAngle), cos(0.5f * inAngle)]
		Assert(axis.IsNormalized());
		Vec4 s, c;
		Vec4.sReplicate(0.5f * angle).SinCos(out s, out c);
		return new Quat(Vec4.sSelect(new Vec4(axis) * s, c, new UVec4(0, 0, 0, 0xffffffffU)));
	}

	/// <summary>
	/// Get axis and angle that represents this quaternion, outAngle will always be in the range \f$[0, \pi]\f$
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly void GetAxisAngle(out Vec3 axis, out float angle)
	{
		Assert(IsNormalized());
		Quat w_pos = EnsureWPositive();
		float abs_w = w_pos.GetW();
		if (abs_w >= 1.0f)
		{
			axis = Vec3.sZero();
			angle = 0.0f;
		}
		else
		{
			angle = 2.0f * ACos(abs_w);
			axis = w_pos.GetXYZ().NormalizedOr(Vec3.sZero());
		}
	}

	/// <summary>
	/// Calculate angular velocity given that this quaternion represents the rotation that is reached after inDeltaTime when starting from identity rotation
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 GetAngularVelocity(float deltaTime)
	{
		Assert(IsNormalized());

		// w = cos(angle / 2), ensure it is positive so that we get an angle in the range [0, PI]
		Quat w_pos = EnsureWPositive();

		// The imaginary part of the quaternion is axis * sin(angle / 2),
		// if the length is small use the approximation sin(x) = x to calculate angular velocity
		Vec3 xyz = w_pos.GetXYZ();
		float xyz_len_sq = xyz.LengthSq();
		if (xyz_len_sq < 4.0e-4f) // Max error introduced is sin(0.02) - 0.02 = 7e-5 (when w is near 1 the angle becomes more inaccurate in the code below, so don't make this number too small)
			return (2.0f / deltaTime) * xyz;

		// Otherwise calculate the angle from w = cos(angle / 2) and determine the axis by normalizing the imaginary part
		// Note that it is also possible to calculate the angle through angle = 2 * atan2(|xyz|, w). This is more accurate but also 2x as expensive.
		float angle = 2.0f * ACos(w_pos.GetW());
		return (xyz / (Sqrt(xyz_len_sq) * deltaTime)) * angle;
	}

	/// <summary>
	/// Create quaternion that rotates a vector from the direction of inFrom to the direction of inTo along the shortest path
	/// @see https://www.euclideanspace.com/maths/algebra/vectors/angleBetween/index.htm
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Quat sFromTo(Vec3Arg from, Vec3Arg to)
	{
		/*
			Uses (inFrom = v1, inTo = v2):

			angle = arcos(v1 . v2 / |v1||v2|)
			axis = normalize(v1 x v2)

			Quaternion is then:

			s = sin(angle / 2)
			x = axis.x * s
			y = axis.y * s
			z = axis.z * s
			w = cos(angle / 2)

			Using identities:

			sin(2 * a) = 2 * sin(a) * cos(a)
			cos(2 * a) = cos(a)^2 - sin(a)^2
			sin(a)^2 + cos(a)^2 = 1

			This reduces to:

			x = (v1 x v2).x
			y = (v1 x v2).y
			z = (v1 x v2).z
			w = |v1||v2| + v1 . v2

			which then needs to be normalized because the whole equation was multiplied by 2 cos(angle / 2)
		*/

		float len_v1_v2 = Sqrt(from.LengthSq() * to.LengthSq());
		float w = len_v1_v2 + from.Dot(to);

		if (w == 0.0f)
		{
			if (len_v1_v2 == 0.0f)
			{
				// If either of the vectors has zero length, there is no rotation and we return identity
				return Quat.sIdentity();
			}
			else
			{
				// If vectors are perpendicular, take one of the many 180 degree rotations that exist
				return new Quat(new Vec4(from.GetNormalizedPerpendicular(), 0));
			}
		}

		Vec3 v = from.Cross(to);
		return new Quat(new Vec4(v, w)).Normalized();
	}

	/// <summary>
	/// Random unit quaternion
	/// </summary>
	public static Quat sRandom<Random>(Random random) where Random : class, IRandomEngine
	{
		// Using Uniform Random Rotations - Graphics Gems III - Ken Shoemake
		float x0 = (float)(random.Invoke() - random.min()) / (float)(random.max() - random.min());
		float r1 = Sqrt(1.0f - x0), r2 = Sqrt(x0);
		float theta1 = 2.0f * JPH_PI * (float)(random.Invoke() - random.min()) / (float)(random.max() - random.min());
		float theta2 = 2.0f * JPH_PI * (float)(random.Invoke() - random.min()) / (float)(random.max() - random.min());
		Vec4 s, c;
		new Vec4(theta1, theta2, 0, 0).SinCos(out s, out c);
		return new Quat(s.GetX() * r1, c.GetX() * r1, s.GetY() * r2, c.GetY() * r2);
	}

	/// <summary>
	/// Conversion from Euler angles. Rotation order is X then Y then Z (RotZ * RotY * RotX). Angles in radians.
	/// </summary>
	public static Quat sEulerAngles(Vec3Arg angles)
	{
		Vec4 half = new(0.5f * angles);
		Vec4 s, c;
		half.SinCos(out s, out c);

		float cx = c.GetX();
		float sx = s.GetX();
		float cy = c.GetY();
		float sy = s.GetY();
		float cz = c.GetZ();
		float sz = s.GetZ();

		return new Quat(
			cz * sx * cy - sz * cx * sy,
			cz * cx * sy + sz * sx * cy,
			sz * cx * cy - cz * sx * sy,
			cz * cx * cy + sz * sx * sy);
	}

	/// <summary>
	/// Conversion to Euler angles. Rotation order is X then Y then Z (RotZ * RotY * RotX). Angles in radians.
	/// </summary>
	public readonly Vec3 GetEulerAngles()
	{
		float x = GetX(), y = GetY(), z = GetZ(), w = GetW();
		float y_sq = y * y;

		// X
		float t0 = 2.0f * (w * x + y * z);
		float t1 = 1.0f - 2.0f * (x * x + y_sq);

		// Y
		float t2 = 2.0f * (w * y - z * x);
		t2 = t2 > 1.0f ? 1.0f : t2;
		t2 = t2 < -1.0f ? -1.0f : t2;

		// Z
		float t3 = 2.0f * (w * z + x * y);
		float t4 = 1.0f - 2.0f * (y_sq + z * z);

		return new Vec3(ATan2(t0, t1), ASin(t2), ATan2(t3, t4));
	}

	// @name Length / normalization operations
	// @{

	/// <summary>
	/// Squared length of quaternion.
	/// @return Squared length of quaternion (\f$|v|^2\f$)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly float LengthSq() => mValue.LengthSq();

	/// <summary>
	/// Length of quaternion.
	/// @return Length of quaternion (\f$|v|\f$)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly float Length() => mValue.Length();

	/// <summary>
	/// Normalize the quaternion (make it length 1)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Quat Normalized() => new Quat(mValue.Normalized());

	// @}
	// @name Additions / multiplications
	// @{

	// operator += (QuatArg inRHS), operator -= (QuatArg inRHS), operator *= (float inValue) and operator /= (float inValue) are derived by C# from the binary operators
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Quat operator -(QuatArg lhs) => new Quat(-lhs.mValue);
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Quat operator +(QuatArg lhs, QuatArg rhs) => new Quat(lhs.mValue + rhs.mValue);
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Quat operator -(QuatArg lhs, QuatArg rhs) => new Quat(lhs.mValue - rhs.mValue);
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Quat operator *(QuatArg lhs, QuatArg rhs)
	{
#if JPH_USE_SSE
		{
			Vector128<float> abcd = lhs.mValue.mValue;
			Vector128<float> xyzw = rhs.mValue.mValue;

			// Names based on logical order, opposite of shuffle order.
			Vector128<float> abca = Sse.Shuffle(abcd, abcd, (byte)((0 << 6) | (2 << 4) | (1 << 2) | 0));
			Vector128<float> bcab = Sse.Shuffle(abcd, abcd, (byte)((1 << 6) | (0 << 4) | (2 << 2) | 1));
			Vector128<float> cabc = Sse.Shuffle(abcd, abcd, (byte)((2 << 6) | (1 << 4) | (0 << 2) | 2));
			Vector128<float> dddd = Sse.Shuffle(abcd, abcd, (byte)((3 << 6) | (3 << 4) | (3 << 2) | 3));

			Vector128<float> wwwx = Sse.Shuffle(xyzw, xyzw, (byte)((0 << 6) | (3 << 4) | (3 << 2) | 3));
			Vector128<float> zxyy = Sse.Shuffle(xyzw, xyzw, (byte)((1 << 6) | (1 << 4) | (0 << 2) | 2));
			Vector128<float> yzxz = Sse.Shuffle(xyzw, xyzw, (byte)((2 << 6) | (0 << 4) | (2 << 2) | 1));

			Vector128<float> m2 = Sse.Multiply(bcab, zxyy);
#if JPH_USE_FMADD && JPH_USE_AVX2
			// Port: _mm_fmadd_ps is Fma.MultiplyAdd, which the x86 symbols only allow with avx2 (Core.h: __FMA__ or __AVX2__)
			Vector128<float> m3 = Fma.MultiplyAdd(abca, wwwx, m2);
#else
			Vector128<float> m1 = Sse.Multiply(abca, wwwx);
			Vector128<float> m3 = Sse.Add(m1, m2);
#endif

			// Negate last (logical) component.
			m3 = Sse.Xor(Vector128.Create(0, 0, 0, unchecked((int)0x80000000)).AsSingle(), m3);

#if JPH_USE_FMADD && JPH_USE_AVX2
			Vector128<float> m5 = Fma.MultiplyAddNegated(cabc, yzxz, m3); // _mm_fnmadd_ps: m3 - cabc * yzxz
			Vector128<float> m7 = Fma.MultiplyAdd(dddd, xyzw, m5);
#else
			Vector128<float> m4 = Sse.Multiply(dddd, xyzw);
			Vector128<float> m5 = Sse.Multiply(cabc, yzxz);
			Vector128<float> m6 = Sse.Subtract(m4, m5);
			Vector128<float> m7 = Sse.Add(m3, m6);
#endif

			// [(aw+bz)+(dx-cy),(bw+cx)+(dy-az),(cw+ay)+(dz-bx),-(ax+by)+(dw-cz)]
			return new Quat(new Vec4(m7));
		}
#elif JPH_USE_NEON
		{
			Vector128<float> abcd = lhs.mValue.mValue;
			Vector128<float> xyzw = rhs.mValue.mValue;

			Vector128<float> abca = AdvSimd.Arm64.InsertSelectedScalar(abcd, 3, abcd, 0);
			Vector128<float> bcab = Vector128.Shuffle(abcd, Vector128.Create(1, 2, 0, 1));
			Vector128<float> cabc = Vector128.Shuffle(abcd, Vector128.Create(2, 0, 1, 2));
			Vector128<float> dddd = AdvSimd.DuplicateSelectedScalarToVector128(abcd, 3);

			Vector128<float> wwwx = AdvSimd.Arm64.InsertSelectedScalar(AdvSimd.DuplicateSelectedScalarToVector128(xyzw, 3), 3, xyzw, 0);
			Vector128<float> zxyy = Vector128.Shuffle(xyzw, Vector128.Create(2, 0, 1, 1));
			Vector128<float> yzxz = Vector128.Shuffle(xyzw, Vector128.Create(1, 2, 0, 2));

			Vector128<float> m1 = AdvSimd.Multiply(abca, wwwx);
			Vector128<float> m2 = AdvSimd.Multiply(bcab, zxyy);
			Vector128<float> m3 = AdvSimd.Add(m1, m2);

			Vector128<uint> w_neg_mask = Vector128.Create(0u, 0u, 0u, 0x80000000u);
			m3 = AdvSimd.Xor(m3.AsUInt32(), w_neg_mask).AsSingle();

			Vector128<float> m4 = AdvSimd.Multiply(dddd, xyzw);
			Vector128<float> m5 = AdvSimd.Multiply(cabc, yzxz);
			Vector128<float> m6 = AdvSimd.Subtract(m4, m5);
			Vector128<float> m7 = AdvSimd.Add(m3, m6);

			return new Quat(new Vec4(m7));
		}
#else
		{
			float a = lhs.mValue.GetX();
			float b = lhs.mValue.GetY();
			float c = lhs.mValue.GetZ();
			float d = lhs.mValue.GetW();

			float x = rhs.mValue.GetX();
			float y = rhs.mValue.GetY();
			float z = rhs.mValue.GetZ();
			float w = rhs.mValue.GetW();

			return new Quat((a * w + b * z) + (d * x - c * y),
							(b * w + c * x) + (d * y - a * z),
							(c * w + a * y) + (d * z - b * x),
							-(a * x + b * y) + (d * w - c * z));
		}
#endif
	}
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Quat operator *(QuatArg lhs, float value) => new Quat(lhs.mValue * value);
	public static Quat operator *(float value, QuatArg rhs) => new Quat(rhs.mValue * value);
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Quat operator /(QuatArg lhs, float value) => new Quat(lhs.mValue / value);

	// @}

	/// <summary>
	/// Rotate a vector by this quaternion
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 operator *(QuatArg lhs, Vec3Arg value)
	{
		// Rotating a vector by a quaternion is done by: p' = q * (p, 0) * q^-1 (q^-1 = conjugated(q) for a unit quaternion)
		// Using Rodrigues formula: https://en.m.wikipedia.org/wiki/Euler%E2%80%93Rodrigues_formula
		// This is equivalent to: p' = p + 2 * (q.w * q.xyz x p + q.xyz x (q.xyz x p))
		//
		// This is:
		//
		// Vec3 xyz = GetXYZ();
		// Vec3 q_cross_p = xyz.Cross(inValue);
		// Vec3 q_cross_q_cross_p = xyz.Cross(q_cross_p);
		// Vec3 v = mValue.SplatW3() * q_cross_p + q_cross_q_cross_p;
		// return inValue + (v + v);
		//
		// But we can write out the cross products in a more efficient way:
		Assert(lhs.IsNormalized());
		Vec3 xyz = lhs.GetXYZ();
		Vec3 yzx = xyz.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X);
		Vec3 q_cross_p = (value.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X) * xyz - yzx * value).Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X);
		Vec3 q_cross_q_cross_p = (q_cross_p.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X) * xyz - yzx * q_cross_p).Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X);
		Vec3 v = lhs.mValue.SplatW3() * q_cross_p + q_cross_q_cross_p;
		return value + (v + v);
	}

	/// <summary>
	/// Multiply a quaternion with imaginary components and no real component (x, y, z, 0) with a quaternion
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Quat sMultiplyImaginary(Vec3Arg lhs, QuatArg rhs)
	{
#if JPH_USE_SSE
		{
			Vector128<float> abc0 = lhs.mValue;
			Vector128<float> xyzw = rhs.mValue.mValue;

			// Names based on logical order, opposite of shuffle order.
			Vector128<float> abca = Sse.Shuffle(abc0, abc0, (byte)((0 << 6) | (2 << 4) | (1 << 2) | 0));
			Vector128<float> bcab = Sse.Shuffle(abc0, abc0, (byte)((1 << 6) | (0 << 4) | (2 << 2) | 1));
			Vector128<float> cabc = Sse.Shuffle(abc0, abc0, (byte)((2 << 6) | (1 << 4) | (0 << 2) | 2));

			Vector128<float> wwwx = Sse.Shuffle(xyzw, xyzw, (byte)((0 << 6) | (3 << 4) | (3 << 2) | 3));
			Vector128<float> zxyy = Sse.Shuffle(xyzw, xyzw, (byte)((1 << 6) | (1 << 4) | (0 << 2) | 2));
			Vector128<float> yzxz = Sse.Shuffle(xyzw, xyzw, (byte)((2 << 6) | (0 << 4) | (2 << 2) | 1));

			Vector128<float> m2 = Sse.Multiply(bcab, zxyy);
#if JPH_USE_FMADD && JPH_USE_AVX2
			// Port: _mm_fmadd_ps is Fma.MultiplyAdd, which the x86 symbols only allow with avx2 (Core.h: __FMA__ or __AVX2__)
			Vector128<float> m3 = Fma.MultiplyAdd(abca, wwwx, m2);
#else
			Vector128<float> m1 = Sse.Multiply(abca, wwwx);
			Vector128<float> m3 = Sse.Add(m1, m2);
#endif

			// Negate last (logical) component.
			m3 = Sse.Xor(Vector128.Create(0, 0, 0, unchecked((int)0x80000000)).AsSingle(), m3);

			Vector128<float> m4 = Sse.Multiply(cabc, yzxz);

			// [(aw+bz)-cy,(bw+cx)-az,(cw+ay)-bx,-(ax+by)-cz]
			return new Quat(new Vec4(Sse.Subtract(m3, m4)));
		}
#elif JPH_USE_NEON
		{
			Vector128<float> abc0 = lhs.mValue;
			Vector128<float> xyzw = rhs.mValue.mValue;

			Vector128<float> abca = AdvSimd.Arm64.InsertSelectedScalar(abc0, 3, abc0, 0);
			Vector128<float> bcab = Vector128.Shuffle(abc0, Vector128.Create(1, 2, 0, 1));
			Vector128<float> cabc = Vector128.Shuffle(abc0, Vector128.Create(2, 0, 1, 2));

			Vector128<float> wwwx = AdvSimd.Arm64.InsertSelectedScalar(AdvSimd.DuplicateSelectedScalarToVector128(xyzw, 3), 3, xyzw, 0);
			Vector128<float> zxyy = Vector128.Shuffle(xyzw, Vector128.Create(2, 0, 1, 1));
			Vector128<float> yzxz = Vector128.Shuffle(xyzw, Vector128.Create(1, 2, 0, 2));

			Vector128<float> m1 = AdvSimd.Multiply(abca, wwwx);
			Vector128<float> m2 = AdvSimd.Multiply(bcab, zxyy);
			Vector128<float> m3 = AdvSimd.Add(m1, m2);

			Vector128<uint> w_neg_mask = Vector128.Create(0u, 0u, 0u, 0x80000000u);
			m3 = AdvSimd.Xor(m3.AsUInt32(), w_neg_mask).AsSingle();

			Vector128<float> m4 = AdvSimd.Multiply(cabc, yzxz);
			Vector128<float> m7 = AdvSimd.Subtract(m3, m4);

			return new Quat(new Vec4(m7));
		}
#else
		{
			float a = lhs.GetX();
			float b = lhs.GetY();
			float c = lhs.GetZ();

			float x = rhs.mValue.GetX();
			float y = rhs.mValue.GetY();
			float z = rhs.mValue.GetZ();
			float w = rhs.mValue.GetW();

			return new Quat((a * w + b * z) - c * y,
							(b * w + c * x) - a * z,
							(c * w + a * y) - b * x,
							-(a * x + b * y) - c * z);
		}
#endif
	}

	/// <summary>
	/// Rotate a vector by the inverse of this quaternion
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 InverseRotate(Vec3Arg value)
	{
		Assert(IsNormalized());
		Vec3 xyz = GetXYZ(); // Needs to be negated, but we do this in the equations below
		Vec3 yzx = xyz.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X);
		Vec3 q_cross_p = (yzx * value - value.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X) * xyz).Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X);
		Vec3 q_cross_q_cross_p = (yzx * q_cross_p - q_cross_p.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X) * xyz).Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X);
		Vec3 v = mValue.SplatW3() * q_cross_p + q_cross_q_cross_p;
		return value + (v + v);
	}

	/// <summary>
	/// Rotate a the vector (1, 0, 0) with this quaternion
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 RotateAxisX()
	{
		// This is *this * Vec3::sAxisX() written out:
		Assert(IsNormalized(2.0e-5f));
		Vec4 t = mValue + mValue;
		return new Vec3(t.SplatX() * mValue + (t.SplatW() * mValue.Swizzle(SWIZZLE_W, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X)).FlipSign(1, 1, -1, 1) - new Vec4(1, 0, 0, 0));
	}

	/// <summary>
	/// Rotate a the vector (0, 1, 0) with this quaternion
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 RotateAxisY()
	{
		// This is *this * Vec3::sAxisY() written out:
		Assert(IsNormalized(2.0e-5f));
		Vec4 t = mValue + mValue;
		return new Vec3(t.SplatY() * mValue + (t.SplatW() * mValue.Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_X, SWIZZLE_Y)).FlipSign(-1, 1, 1, 1) - new Vec4(0, 1, 0, 0));
	}

	/// <summary>
	/// Rotate a the vector (0, 0, 1) with this quaternion
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 RotateAxisZ()
	{
		// This is *this * Vec3::sAxisZ() written out:
		Assert(IsNormalized(2.0e-5f));
		Vec4 t = mValue + mValue;
		return new Vec3(t.SplatZ() * mValue + (t.SplatW() * mValue.Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W, SWIZZLE_Z)).FlipSign(1, -1, 1, 1) - new Vec4(0, 0, 1, 0));
	}

	/// <summary>
	/// Dot product
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly float Dot(QuatArg rhs) => mValue.Dot(rhs.mValue);

	/// <summary>
	/// The conjugate [w, -x, -y, -z] is the same as the inverse for unit quaternions
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Quat Conjugated() => new Quat(mValue.FlipSign(-1, -1, -1, 1));

	/// <summary>
	/// Get inverse quaternion
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Quat Inversed() => Conjugated() / Length();

	/// <summary>
	/// Ensures that the W component is positive by negating the entire quaternion if it is not. This is useful when you want to store a quaternion as a 3 vector by discarding W and reconstructing it as sqrt(1 - x^2 - y^2 - z^2).
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Quat EnsureWPositive() => new Quat(Vec4.sXor(mValue, Vec4.sAnd(mValue.SplatW(), UVec4.sReplicate(0x80000000).ReinterpretAsFloat())));

	/// <summary>
	/// Get a quaternion that is perpendicular to this quaternion
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Quat GetPerpendicular() => new Quat(mValue.Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W, SWIZZLE_Z).FlipSign(1, -1, 1, -1));

	/// <summary>
	/// Get rotation angle around inAxis (uses Swing Twist Decomposition to get the twist quaternion and uses q(axis, angle) = [cos(angle / 2), axis * sin(angle / 2)])
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly float GetRotationAngle(Vec3Arg axis) => GetW() == 0.0f ? JPH_PI : 2.0f * ATan(GetXYZ().Dot(axis) / GetW());

	/// <summary>
	/// Swing Twist Decomposition: any quaternion can be split up as:
	///
	/// \f[q = q_{swing} \: q_{twist}\f]
	///
	/// where \f$q_{twist}\f$ rotates only around axis v.
	///
	/// \f$q_{twist}\f$ is:
	///
	/// \f[q_{twist} = \frac{[q_w, q_{ijk} \cdot v \: v]}{\left|[q_w, q_{ijk} \cdot v \: v]\right|}\f]
	///
	/// where q_w is the real part of the quaternion and q_i the imaginary part (a 3 vector).
	///
	/// The swing can then be calculated as:
	///
	/// \f[q_{swing} = q \: q_{twist}^* \f]
	///
	/// Where \f$q_{twist}^*\f$ = complex conjugate of \f$q_{twist}\f$
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Quat GetTwist(Vec3Arg axis)
	{
		Quat twist = new(new Vec4(GetXYZ().Dot(axis) * axis, GetW()));
		float twist_len = twist.LengthSq();
		if (twist_len != 0.0f)
			return twist / Sqrt(twist_len);
		else
			return Quat.sIdentity();
	}

	/// <summary>
	/// Decomposes quaternion into swing and twist component:
	///
	/// \f$q = q_{swing} \: q_{twist}\f$
	///
	/// where \f$q_{swing} \: \hat{x} = q_{twist} \: \hat{y} = q_{twist} \: \hat{z} = 0\f$
	///
	/// In other words:
	///
	/// - \f$q_{twist}\f$ only rotates around the X-axis.
	/// - \f$q_{swing}\f$ only rotates around the Y and Z-axis.
	///
	/// @see Gino van den Bergen - Rotational Joint Limits in Quaternion Space - GDC 2016
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly void GetSwingTwist(out Quat swing, out Quat twist)
	{
		float x = GetX(), y = GetY(), z = GetZ(), w = GetW();
		float s = Sqrt(Square(w) + Square(x));
		if (s != 0.0f)
		{
			twist = new Quat(x / s, 0, 0, w / s);
			swing = new Quat(0, (w * y - x * z) / s, (w * z + x * y) / s, s);
		}
		else
		{
			// If both x and w are zero, this must be a 180 degree rotation around either y or z
			twist = Quat.sIdentity();
			swing = this;
		}
	}

	/// <summary>
	/// Linear interpolation between two quaternions (for small steps).
	/// @param inFraction is in the range [0, 1]
	/// @param inDestination The destination quaternion
	/// @return (1 - inFraction) * this + fraction * inDestination
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Quat LERP(QuatArg destination, float fraction)
	{
		float scale0 = 1.0f - fraction;
		return new Quat(scale0 * mValue + fraction * destination.mValue);
	}

	/// <summary>
	/// Spherical linear interpolation between two quaternions.
	/// @param inFraction is in the range [0, 1]
	/// @param inDestination The destination quaternion
	/// @return When fraction is zero this quaternion is returned, when fraction is 1 inDestination is returned.
	/// When fraction is between 0 and 1 an interpolation along the shortest path is returned.
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Quat SLERP(QuatArg destination, float fraction)
	{
		// Difference at which to LERP instead of SLERP
		const float delta = 0.0001f;

		// Calc cosine
		float sign_scale1 = 1.0f;
		float cos_omega = Dot(destination);

		// Adjust signs (if necessary)
		if (cos_omega < 0.0f)
		{
			cos_omega = -cos_omega;
			sign_scale1 = -1.0f;
		}

		// Calculate coefficients
		float scale0, scale1;
		if (1.0f - cos_omega > delta)
		{
			// Standard case (slerp)
			float omega = ACos(cos_omega);
			float sin_omega = Sin(omega);
			scale0 = Sin((1.0f - fraction) * omega) / sin_omega;
			scale1 = sign_scale1 * Sin(fraction * omega) / sin_omega;
		}
		else
		{
			// Quaternions are very close so we can do a linear interpolation
			scale0 = 1.0f - fraction;
			scale1 = sign_scale1 * fraction;
		}

		// Interpolate between the two quaternions
		return new Quat(scale0 * mValue + scale1 * destination.mValue).Normalized();
	}

	/// <summary>
	/// Load 3 floats from memory (X, Y and Z component and then calculates W) reads 32 bits extra which it doesn't use
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Quat sLoadFloat3Unsafe(in Float3 inV)
	{
		Vec3 v = Vec3.sLoadFloat3Unsafe(inV);
		float max_a = 1.0f - v.LengthSq(), max_b = 0.0f; // std::max(a, b) is (a < b) ? b : a
		float w = Sqrt((max_a < max_b) ? max_b : max_a); // It is possible that the length of v is a fraction above 1, and we don't want to introduce NaN's in that case so we clamp to 0
		return new Quat(new Vec4(v, w));
	}

	/// <summary>
	/// Store as 3 floats to memory (X, Y and Z component). Ensures that W is positive before storing.
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly void StoreFloat3(out Float3 v)
	{
		Assert(IsNormalized());
		EnsureWPositive().GetXYZ().StoreFloat3(out v);
	}

	/// <summary>
	/// Store as 4 floats
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly void StoreFloat4(out Float4 v) => mValue.StoreFloat4(out v);

	/// <summary>
	/// Compress a unit quaternion to a 32 bit value, precision is around 0.5 degree
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly uint32 CompressUnitQuat() => mValue.CompressUnitVector();

	/// <summary>
	/// Decompress a unit quaternion from a 32 bit value
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Quat sDecompressUnitQuat(uint32 value) => new Quat(Vec4.sDecompressUnitVector(value));

	/// <summary>
	/// To String
	/// </summary>
	public static TextWriter WriteToStream(TextWriter stream, in Quat v) { Vec4.WriteToStream(stream, v.mValue); return stream; }

	public override readonly string ToString()
	{
		var writer = new StringWriter(CultureInfo.InvariantCulture);
		WriteToStream(writer, this);
		return writer.ToString();
	}

	/// <summary>
	/// 4 vector that stores [x, y, z, w] parts of the quaternion
	/// </summary>
	public Vec4 mValue;
}
