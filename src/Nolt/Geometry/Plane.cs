// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// An infinite plane described by the formula X . Normal + Constant = 0.
/// </summary>
public struct Plane
{
	/// <summary>
	/// Constructor
	/// </summary>
	// Plane() = default; (no C# counterpart needed: struct default constructor, no member initialisers)

	public Plane(Vec4Arg inNormalAndConstant)
	{
		mNormalAndConstant = inNormalAndConstant;
	}

	public Plane(Vec3Arg inNormal, float inConstant)
	{
		mNormalAndConstant = new Vec4(inNormal, inConstant);
	}

	/// <summary>
	/// Create from point and normal
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Plane sFromPointAndNormal(Vec3Arg inPoint, Vec3Arg inNormal)
	{
		return new Plane(new Vec4(inNormal, -inNormal.Dot(inPoint)));
	}

	/// <summary>
	/// Create from point and normal, double precision version that more accurately calculates the plane constant
	/// </summary>
	public static Plane sFromPointAndNormal(DVec3Arg inPoint, Vec3Arg inNormal)
	{
		return new Plane(new Vec4(inNormal, -(float)(new DVec3(inNormal).Dot(inPoint))));
	}

	/// <summary>
	/// Create from 3 counter clockwise points
	/// </summary>
	public static Plane sFromPointsCCW(Vec3Arg inV1, Vec3Arg inV2, Vec3Arg inV3)
	{
		return sFromPointAndNormal(inV1, (inV2 - inV1).Cross(inV3 - inV1).Normalized());
	}

	// Properties
	public readonly Vec3 GetNormal()
	{
		return new Vec3(mNormalAndConstant);
	}

	public void SetNormal(Vec3Arg inNormal)
	{
		mNormalAndConstant = new Vec4(inNormal, mNormalAndConstant.GetW());
	}

	public readonly float GetConstant()
	{
		return mNormalAndConstant.GetW();
	}

	public void SetConstant(float inConstant)
	{
		mNormalAndConstant.SetW(inConstant);
	}

	/// <summary>
	/// Store as 4 floats
	/// </summary>
	public readonly void StoreFloat4(ref Float4 outV)
	{
		mNormalAndConstant.StoreFloat4(out outV);
	}

	/// <summary>
	/// Offset the plane (positive value means move it in the direction of the plane normal)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Plane Offset(float inDistance)
	{
		return new Plane(mNormalAndConstant - new Vec4(Vec3.sZero(), inDistance));
	}

	/// <summary>
	/// Transform the plane by a matrix
	/// </summary>
	public readonly Plane GetTransformed(Mat44Arg inTransform)
	{
		Vec3 transformed_normal = inTransform.Multiply3x3(GetNormal());
		return new Plane(transformed_normal, GetConstant() - inTransform.GetTranslation().Dot(transformed_normal));
	}

	/// <summary>
	/// Scale the plane, can handle non-uniform and negative scaling
	/// </summary>
	public readonly Plane Scaled(Vec3Arg inScale)
	{
		Vec3 scaled_normal = GetNormal() / inScale;
		float scaled_normal_length = scaled_normal.Length();
		return new Plane(scaled_normal / scaled_normal_length, GetConstant() / scaled_normal_length);
	}

	/// <summary>
	/// Distance point to plane
	/// </summary>
	public readonly float SignedDistance(Vec3Arg inPoint)
	{
		return inPoint.Dot(GetNormal()) + GetConstant();
	}

	/// <summary>
	/// Project inPoint onto the plane
	/// </summary>
	public readonly Vec3 ProjectPointOnPlane(Vec3Arg inPoint)
	{
		return inPoint - GetNormal() * SignedDistance(inPoint);
	}

	/// <summary>
	/// Returns intersection point between 3 planes
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool sIntersectPlanes(in Plane inP1, in Plane inP2, in Plane inP3, out Vec3 outPoint)
	{
		outPoint = default;

		// We solve the equation:
		// |ax, ay, az, aw|   | x |   | 0 |
		// |bx, by, bz, bw| * | y | = | 0 |
		// |cx, cy, cz, cw|   | z |   | 0 |
		// | 0,	 0,	 0,	 1|   | 1 |   | 1 |
		// Where normal of plane 1 = (ax, ay, az), plane constant of 1 = aw, normal of plane 2 = (bx, by, bz) etc.
		// This involves inverting the matrix and multiplying it with [0, 0, 0, 1]

		// Fetch the normals and plane constants for the three planes
		Vec4 a = inP1.mNormalAndConstant;
		Vec4 b = inP2.mNormalAndConstant;
		Vec4 c = inP3.mNormalAndConstant;

		// Result is a vector that we have to divide by:
		float denominator = new Vec3(a).Dot(new Vec3(b).Cross(new Vec3(c)));
		if (denominator == 0.0f)
			return false;

		// The numerator is:
		// [aw*(bz*cy-by*cz)+ay*(bw*cz-bz*cw)+az*(by*cw-bw*cy)]
		// [aw*(bx*cz-bz*cx)+ax*(bz*cw-bw*cz)+az*(bw*cx-bx*cw)]
		// [aw*(by*cx-bx*cy)+ax*(bw*cy-by*cw)+ay*(bx*cw-bw*cx)]
		Vec4 numerator =
			a.SplatW() * (b.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_UNUSED) * c.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_UNUSED) - b.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X, SWIZZLE_UNUSED) * c.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_UNUSED))
			+ a.Swizzle(SWIZZLE_Y, SWIZZLE_X, SWIZZLE_X, SWIZZLE_UNUSED) * (b.Swizzle(SWIZZLE_W, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_UNUSED) * c.Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_UNUSED) - b.Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_Y, SWIZZLE_UNUSED) * c.Swizzle(SWIZZLE_W, SWIZZLE_Z, SWIZZLE_W, SWIZZLE_UNUSED))
			+ a.Swizzle(SWIZZLE_Z, SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_UNUSED) * (b.Swizzle(SWIZZLE_Y, SWIZZLE_W, SWIZZLE_X, SWIZZLE_UNUSED) * c.Swizzle(SWIZZLE_W, SWIZZLE_X, SWIZZLE_W, SWIZZLE_UNUSED) - b.Swizzle(SWIZZLE_W, SWIZZLE_X, SWIZZLE_W, SWIZZLE_UNUSED) * c.Swizzle(SWIZZLE_Y, SWIZZLE_W, SWIZZLE_X, SWIZZLE_UNUSED));

		outPoint = new Vec3(numerator) / denominator;
		return true;
	}

	/// <summary>
	/// XYZ = normal, W = constant, plane: x . normal + constant = 0
	/// </summary>
	internal Vec4 mNormalAndConstant;
}
