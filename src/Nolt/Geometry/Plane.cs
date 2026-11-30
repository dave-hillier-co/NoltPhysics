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

	public Plane(Vec4Arg normalAndConstant)
	{
		mNormalAndConstant = normalAndConstant;
	}

	public Plane(Vec3Arg normal, float constant)
	{
		mNormalAndConstant = new Vec4(normal, constant);
	}

	/// <summary>
	/// Create from point and normal
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Plane sFromPointAndNormal(Vec3Arg point, Vec3Arg normal) => new Plane(new Vec4(normal, -normal.Dot(point)));

	/// <summary>
	/// Create from point and normal, double precision version that more accurately calculates the plane constant
	/// </summary>
	public static Plane sFromPointAndNormal(DVec3Arg point, Vec3Arg normal) => new Plane(new Vec4(normal, -(float)(new DVec3(normal).Dot(point))));

	/// <summary>
	/// Create from 3 counter clockwise points
	/// </summary>
	public static Plane sFromPointsCCW(Vec3Arg v1, Vec3Arg v2, Vec3Arg v3) => sFromPointAndNormal(v1, (v2 - v1).Cross(v3 - v1).Normalized());

	// Properties
	public readonly Vec3 GetNormal() => new Vec3(mNormalAndConstant);

	public void SetNormal(Vec3Arg normal) => mNormalAndConstant = new Vec4(normal, mNormalAndConstant.GetW());

	public readonly float GetConstant() => mNormalAndConstant.GetW();

	public void SetConstant(float constant) => mNormalAndConstant.SetW(constant);

	/// <summary>
	/// Store as 4 floats
	/// </summary>
	public readonly void StoreFloat4(ref Float4 v) => mNormalAndConstant.StoreFloat4(out v);

	/// <summary>
	/// Offset the plane (positive value means move it in the direction of the plane normal)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Plane Offset(float distance) => new Plane(mNormalAndConstant - new Vec4(Vec3.sZero(), distance));

	/// <summary>
	/// Transform the plane by a matrix
	/// </summary>
	public readonly Plane GetTransformed(Mat44Arg transform)
	{
		Vec3 transformed_normal = transform.Multiply3x3(GetNormal());
		return new Plane(transformed_normal, GetConstant() - transform.GetTranslation().Dot(transformed_normal));
	}

	/// <summary>
	/// Scale the plane, can handle non-uniform and negative scaling
	/// </summary>
	public readonly Plane Scaled(Vec3Arg scale)
	{
		Vec3 scaled_normal = GetNormal() / scale;
		float scaled_normal_length = scaled_normal.Length();
		return new Plane(scaled_normal / scaled_normal_length, GetConstant() / scaled_normal_length);
	}

	/// <summary>
	/// Distance point to plane
	/// </summary>
	public readonly float SignedDistance(Vec3Arg point) => point.Dot(GetNormal()) + GetConstant();

	/// <summary>
	/// Project inPoint onto the plane
	/// </summary>
	public readonly Vec3 ProjectPointOnPlane(Vec3Arg point) => point - GetNormal() * SignedDistance(point);

	/// <summary>
	/// Returns intersection point between 3 planes
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool sIntersectPlanes(in Plane p1, in Plane p2, in Plane p3, out Vec3 point)
	{
		point = default;

		// We solve the equation:
		// |ax, ay, az, aw|   | x |   | 0 |
		// |bx, by, bz, bw| * | y | = | 0 |
		// |cx, cy, cz, cw|   | z |   | 0 |
		// | 0,	 0,	 0,	 1|   | 1 |   | 1 |
		// Where normal of plane 1 = (ax, ay, az), plane constant of 1 = aw, normal of plane 2 = (bx, by, bz) etc.
		// This involves inverting the matrix and multiplying it with [0, 0, 0, 1]

		// Fetch the normals and plane constants for the three planes
		Vec4 a = p1.mNormalAndConstant;
		Vec4 b = p2.mNormalAndConstant;
		Vec4 c = p3.mNormalAndConstant;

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

		point = new Vec3(numerator) / denominator;
		return true;
	}

	/// <summary>
	/// XYZ = normal, W = constant, plane: x . normal + constant = 0
	/// </summary>
	internal Vec4 mNormalAndConstant;
}
