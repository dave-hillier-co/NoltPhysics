// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// The class template RayCastT<Vec, Mat, RayCastType> exists only as the base of RayCast and RRayCast. It is not
// emitted as a C# type; RayCast and RRayCast repeat its members with the template arguments substituted.
//
// Structure that holds a single ray cast
//
// Constructors
// RayCastT() = default; Allow raycast to be created uninitialized
// RayCastT(typename Vec::ArgType inOrigin, Vec3Arg inDirection) : mOrigin(inOrigin), mDirection(inDirection) { }
// RayCastT(const RayCastT<Vec, Mat, RayCastType> &) = default;
//
// Transform this ray using inTransform
// RayCastType Transformed(typename Mat::ArgType inTransform) const
//
// Translate ray using inTranslation
// RayCastType Translated(typename Vec::ArgType inTranslation) const
//
// Get point with fraction inFraction on ray (0 = start of ray, 1 = end of ray)
// Vec GetPointOnRay(float inFraction) const
//
// Origin of the ray
// Vec mOrigin;
//
// Direction and length of the ray (anything beyond this length will not be reported as a hit)
// Vec3 mDirection;

public struct RayCast
{
	// Members of RayCastT

	/// <summary>
	/// Transform this ray using inTransform
	/// </summary>
	public readonly RayCast Transformed(Mat44Arg inTransform)
	{
		Vec3 ray_origin = inTransform * mOrigin;
		Vec3 ray_direction = inTransform * (mOrigin + mDirection) - ray_origin;
		return new RayCast(ray_origin, ray_direction);
	}

	/// <summary>
	/// Translate ray using inTranslation
	/// </summary>
	public readonly RayCast Translated(Vec3Arg inTranslation)
	{
		return new RayCast(inTranslation + mOrigin, mDirection);
	}

	/// <summary>
	/// Get point with fraction inFraction on ray (0 = start of ray, 1 = end of ray)
	/// </summary>
	public readonly Vec3 GetPointOnRay(float inFraction)
	{
		return mOrigin + inFraction * mDirection;
	}

	/// <summary>
	/// Origin of the ray
	/// </summary>
	public Vec3 mOrigin;

	/// <summary>
	/// Direction and length of the ray (anything beyond this length will not be reported as a hit)
	/// </summary>
	public Vec3 mDirection;

	// Members of RayCast

	// using RayCastT<Vec3, Mat44, RayCast>::RayCastT;
	public RayCast(Vec3Arg inOrigin, Vec3Arg inDirection)
	{
		mOrigin = inOrigin;
		mDirection = inDirection;
	}
}

public struct RRayCast
{
	// Members of RayCastT

	/// <summary>
	/// Transform this ray using inTransform
	/// </summary>
	public readonly RRayCast Transformed(RMat44Arg inTransform)
	{
		RVec3 ray_origin = inTransform * mOrigin;
		Vec3 ray_direction = (Vec3)(inTransform * (mOrigin + mDirection) - ray_origin);
		return new RRayCast(ray_origin, ray_direction);
	}

	/// <summary>
	/// Translate ray using inTranslation
	/// </summary>
	public readonly RRayCast Translated(RVec3Arg inTranslation)
	{
		return new RRayCast(inTranslation + mOrigin, mDirection);
	}

	/// <summary>
	/// Get point with fraction inFraction on ray (0 = start of ray, 1 = end of ray)
	/// </summary>
	public readonly RVec3 GetPointOnRay(float inFraction)
	{
		return mOrigin + inFraction * mDirection;
	}

	/// <summary>
	/// Origin of the ray
	/// </summary>
	public RVec3 mOrigin;

	/// <summary>
	/// Direction and length of the ray (anything beyond this length will not be reported as a hit)
	/// </summary>
	public Vec3 mDirection;

	// Members of RRayCast

	// using RayCastT<RVec3, RMat44, RRayCast>::RayCastT;
	public RRayCast(RVec3Arg inOrigin, Vec3Arg inDirection)
	{
		mOrigin = inOrigin;
		mDirection = inDirection;
	}

	/// <summary>
	/// Convert from RayCast, converts single to double precision
	/// </summary>
	public RRayCast(in RayCast inRay) : this((RVec3)inRay.mOrigin, inRay.mDirection)
	{
	}

	/// <summary>
	/// Convert to RayCast, which implies casting from double precision to single precision
	/// </summary>
	public static explicit operator RayCast(in RRayCast inLHS)
	{
		return new RayCast((Vec3)inLHS.mOrigin, inLHS.mDirection);
	}
}

/// <summary>
/// Settings to be passed with a ray cast
/// </summary>
public struct RayCastSettings
{
	public RayCastSettings()
	{
	}

	/// <summary>
	/// Set the backfacing mode for all shapes
	/// </summary>
	public void SetBackFaceMode(EBackFaceMode inMode) { mBackFaceModeTriangles = mBackFaceModeConvex = inMode; }

	/// <summary>
	/// How backfacing triangles should be treated (should we report back facing hits for triangle based shapes, e.g. MeshShape/HeightFieldShape?)
	/// </summary>
	public EBackFaceMode mBackFaceModeTriangles = EBackFaceMode.IgnoreBackFaces;

	/// <summary>
	/// How backfacing convex objects should be treated (should we report back facing hits for convex shapes?)
	/// </summary>
	public EBackFaceMode mBackFaceModeConvex = EBackFaceMode.IgnoreBackFaces;

	/// <summary>
	/// If convex shapes should be treated as solid. When true, a ray starting inside a convex shape will generate a hit at fraction 0.
	/// </summary>
	public bool mTreatConvexAsSolid = true;
}
