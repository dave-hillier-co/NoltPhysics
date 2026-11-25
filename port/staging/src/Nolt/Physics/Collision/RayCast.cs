// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Structure that holds a single ray cast
/// </summary>
// PORT-TODO(template): Vec and Mat are used through operators and RayCastType is constructed from arguments; the brief gives no template contract for this unit
public struct RayCastT<Vec, Mat, RayCastType>
{
	/// <summary>
	/// Constructors
	/// </summary>
	// RayCastT() = default; Allow raycast to be created uninitialized
	// PORT-TODO(type): Vec::ArgType has no C# form for a generic parameter; written as Vec
	public RayCastT(Vec inOrigin, Vec3Arg inDirection)
	{
		mOrigin = inOrigin;
		mDirection = inDirection;
	}
	// RayCastT(const RayCastT<Vec, Mat, RayCastType> &) = default;

	/// <summary>
	/// Transform this ray using inTransform
	/// </summary>
	// PORT-TODO(template): Mat::ArgType has no C# form for a generic parameter; RayCastType is constructed from arguments
	public readonly RayCastType Transformed(Mat inTransform)
	{
		Vec ray_origin = inTransform * mOrigin;
		Vec3 ray_direction = inTransform * (mOrigin + mDirection) - ray_origin;
		return new RayCastType(ray_origin, ray_direction);
	}

	/// <summary>
	/// Translate ray using inTranslation
	/// </summary>
	// PORT-TODO(type): Vec::ArgType has no C# form for a generic parameter; written as Vec
	public readonly RayCastType Translated(Vec inTranslation)
	{
		return new RayCastType(inTranslation + mOrigin, mDirection);
	}

	/// <summary>
	/// Get point with fraction inFraction on ray (0 = start of ray, 1 = end of ray)
	/// </summary>
	public readonly Vec GetPointOnRay(float inFraction)
	{
		return mOrigin + inFraction * mDirection;
	}

	/// <summary>
	/// Origin of the ray
	/// </summary>
	public Vec mOrigin;

	/// <summary>
	/// Direction and length of the ray (anything beyond this length will not be reported as a hit)
	/// </summary>
	public Vec3 mDirection;
}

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

	public static implicit operator RayCastT<Vec3, Mat44, RayCast>(in RayCast inValue)
	{
		return new RayCastT<Vec3, Mat44, RayCast>(inValue.mOrigin, inValue.mDirection);
	}
}

public struct RRayCast
{
	// Members of RayCastT

	/// <summary>
	/// Transform this ray using inTransform
	/// </summary>
	public readonly RRayCast Transformed(Mat44Arg inTransform)
	{
		RVec3 ray_origin = inTransform * mOrigin;
		Vec3 ray_direction = inTransform * (mOrigin + mDirection) - ray_origin;
		return new RRayCast(ray_origin, ray_direction);
	}

	/// <summary>
	/// Translate ray using inTranslation
	/// </summary>
	public readonly RRayCast Translated(Vec3Arg inTranslation)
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
	public RRayCast(Vec3Arg inOrigin, Vec3Arg inDirection)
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

	public static implicit operator RayCastT<RVec3, RMat44, RRayCast>(in RRayCast inValue)
	{
		return new RayCastT<RVec3, RMat44, RRayCast>(inValue.mOrigin, inValue.mDirection);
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
