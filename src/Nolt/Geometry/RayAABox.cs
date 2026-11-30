// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Helper structure holding the reciprocal of a ray for Ray vs AABox testing
/// </summary>
public struct RayInvDirection
{
	/// <summary>
	/// Constructors
	/// </summary>
	public RayInvDirection(Vec3Arg direction) { Set(direction); }

	/// <summary>
	/// Set reciprocal from ray direction
	/// </summary>
	public void Set(Vec3Arg direction)
	{
		// if (abs(inDirection) <= Epsilon) the ray is nearly parallel to the slab.
		mIsParallel = Vec3.sLessOrEqual(direction.Abs(), Vec3.sReplicate(1.0e-20f));

		// Calculate 1 / direction while avoiding division by zero
		mInvDirection = Vec3.sSelect(direction, Vec3.sOne(), mIsParallel).Reciprocal();
	}

	/// <summary>
	/// 1 / ray direction
	/// </summary>
	public Vec3 mInvDirection;

	/// <summary>
	/// for each component if it is parallel to the coordinate axis
	/// </summary>
	public UVec4 mIsParallel;
}

public static partial class JPH
{
	/// <summary>
	/// Intersect AABB with ray, returns minimal distance along ray or FLT_MAX if no hit
	/// Note: Can return negative value if ray starts in box
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static float RayAABox(Vec3Arg origin, in RayInvDirection invDirection, Vec3Arg boundsMin, Vec3Arg boundsMax)
	{
		// Constants
		Vec3 fltMin = Vec3.sReplicate(-FLT_MAX);
		Vec3 fltMax = Vec3.sReplicate(FLT_MAX);

		// Test against all three axes simultaneously.
		Vec3 t1 = (boundsMin - origin) * invDirection.mInvDirection;
		Vec3 t2 = (boundsMax - origin) * invDirection.mInvDirection;

		// Compute the max of min(t1,t2) and the min of max(t1,t2) ensuring we don't
		// use the results from any directions parallel to the slab.
		Vec3 tMin = Vec3.sSelect(Vec3.sMin(t1, t2), fltMin, invDirection.mIsParallel);
		Vec3 tMax = Vec3.sSelect(Vec3.sMax(t1, t2), fltMax, invDirection.mIsParallel);

		// t_min.xyz = maximum(t_min.x, t_min.y, t_min.z);
		tMin = Vec3.sMax(tMin, tMin.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X));
		tMin = Vec3.sMax(tMin, tMin.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y));

		// t_max.xyz = minimum(t_max.x, t_max.y, t_max.z);
		tMax = Vec3.sMin(tMax, tMax.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X));
		tMax = Vec3.sMin(tMax, tMax.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y));

		// if (t_min > t_max) return FLT_MAX;
		UVec4 noIntersection = Vec3.sGreater(tMin, tMax);

		// if (t_max < 0.0f) return FLT_MAX;
		noIntersection = UVec4.sOr(noIntersection, Vec3.sLess(tMax, Vec3.sZero()));

		// if (inInvDirection.mIsParallel && !(Min <= inOrigin && inOrigin <= Max)) return FLT_MAX; else return t_min;
		UVec4 noParallelOverlap = UVec4.sOr(Vec3.sLess(origin, boundsMin), Vec3.sGreater(origin, boundsMax));
		noIntersection = UVec4.sOr(noIntersection, UVec4.sAnd(invDirection.mIsParallel, noParallelOverlap));
		noIntersection = UVec4.sOr(noIntersection, noIntersection.SplatY());
		noIntersection = UVec4.sOr(noIntersection, noIntersection.SplatZ());
		return Vec3.sSelect(tMin, fltMax, noIntersection).GetX();
	}

	/// <summary>
	/// Intersect 4 AABBs with ray, returns minimal distance along ray or FLT_MAX if no hit
	/// Note: Can return negative value if ray starts in box
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 RayAABox4(Vec3Arg origin, in RayInvDirection invDirection, Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ)
	{
		// Constants
		Vec4 fltMin = Vec4.sReplicate(-FLT_MAX);
		Vec4 fltMax = Vec4.sReplicate(FLT_MAX);

		// Origin
		Vec4 originx = origin.SplatX();
		Vec4 originy = origin.SplatY();
		Vec4 originz = origin.SplatZ();

		// Parallel
		UVec4 parallelx = invDirection.mIsParallel.SplatX();
		UVec4 parallely = invDirection.mIsParallel.SplatY();
		UVec4 parallelz = invDirection.mIsParallel.SplatZ();

		// Inverse direction
		Vec4 invdirx = invDirection.mInvDirection.SplatX();
		Vec4 invdiry = invDirection.mInvDirection.SplatY();
		Vec4 invdirz = invDirection.mInvDirection.SplatZ();

		// Test against all three axes simultaneously.
		Vec4 t1x = (boundsMinX - originx) * invdirx;
		Vec4 t1y = (boundsMinY - originy) * invdiry;
		Vec4 t1z = (boundsMinZ - originz) * invdirz;
		Vec4 t2x = (boundsMaxX - originx) * invdirx;
		Vec4 t2y = (boundsMaxY - originy) * invdiry;
		Vec4 t2z = (boundsMaxZ - originz) * invdirz;

		// Compute the max of min(t1,t2) and the min of max(t1,t2) ensuring we don't
		// use the results from any directions parallel to the slab.
		Vec4 tMinx = Vec4.sSelect(Vec4.sMin(t1x, t2x), fltMin, parallelx);
		Vec4 tMiny = Vec4.sSelect(Vec4.sMin(t1y, t2y), fltMin, parallely);
		Vec4 tMinz = Vec4.sSelect(Vec4.sMin(t1z, t2z), fltMin, parallelz);
		Vec4 tMaxx = Vec4.sSelect(Vec4.sMax(t1x, t2x), fltMax, parallelx);
		Vec4 tMaxy = Vec4.sSelect(Vec4.sMax(t1y, t2y), fltMax, parallely);
		Vec4 tMaxz = Vec4.sSelect(Vec4.sMax(t1z, t2z), fltMax, parallelz);

		// t_min.xyz = maximum(t_min.x, t_min.y, t_min.z);
		Vec4 tMin = Vec4.sMax(Vec4.sMax(tMinx, tMiny), tMinz);

		// t_max.xyz = minimum(t_max.x, t_max.y, t_max.z);
		Vec4 tMax = Vec4.sMin(Vec4.sMin(tMaxx, tMaxy), tMaxz);

		// if (t_min > t_max) return FLT_MAX;
		UVec4 noIntersection = Vec4.sGreater(tMin, tMax);

		// if (t_max < 0.0f) return FLT_MAX;
		noIntersection = UVec4.sOr(noIntersection, Vec4.sLess(tMax, Vec4.sZero()));

		// if bounds are invalid return FLOAT_MAX;
		UVec4 boundsInvalid = UVec4.sOr(UVec4.sOr(Vec4.sGreater(boundsMinX, boundsMaxX), Vec4.sGreater(boundsMinY, boundsMaxY)), Vec4.sGreater(boundsMinZ, boundsMaxZ));
		noIntersection = UVec4.sOr(noIntersection, boundsInvalid);

		// if (inInvDirection.mIsParallel && !(Min <= inOrigin && inOrigin <= Max)) return FLT_MAX; else return t_min;
		UVec4 noParallelOverlapx = UVec4.sAnd(parallelx, UVec4.sOr(Vec4.sLess(originx, boundsMinX), Vec4.sGreater(originx, boundsMaxX)));
		UVec4 noParallelOverlapy = UVec4.sAnd(parallely, UVec4.sOr(Vec4.sLess(originy, boundsMinY), Vec4.sGreater(originy, boundsMaxY)));
		UVec4 noParallelOverlapz = UVec4.sAnd(parallelz, UVec4.sOr(Vec4.sLess(originz, boundsMinZ), Vec4.sGreater(originz, boundsMaxZ)));
		noIntersection = UVec4.sOr(noIntersection, UVec4.sOr(UVec4.sOr(noParallelOverlapx, noParallelOverlapy), noParallelOverlapz));
		return Vec4.sSelect(tMin, fltMax, noIntersection);
	}

	/// <summary>
	/// Intersect AABB with ray, returns minimal and maximal distance along ray or FLT_MAX, -FLT_MAX if no hit
	/// Note: Can return negative value for outMin if ray starts in box
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static void RayAABox(Vec3Arg origin, in RayInvDirection invDirection, Vec3Arg boundsMin, Vec3Arg boundsMax, out float min, out float max)
	{
		// Constants
		Vec3 fltMin = Vec3.sReplicate(-FLT_MAX);
		Vec3 fltMax = Vec3.sReplicate(FLT_MAX);

		// Test against all three axes simultaneously.
		Vec3 t1 = (boundsMin - origin) * invDirection.mInvDirection;
		Vec3 t2 = (boundsMax - origin) * invDirection.mInvDirection;

		// Compute the max of min(t1,t2) and the min of max(t1,t2) ensuring we don't
		// use the results from any directions parallel to the slab.
		Vec3 tMin = Vec3.sSelect(Vec3.sMin(t1, t2), fltMin, invDirection.mIsParallel);
		Vec3 tMax = Vec3.sSelect(Vec3.sMax(t1, t2), fltMax, invDirection.mIsParallel);

		// t_min.xyz = maximum(t_min.x, t_min.y, t_min.z);
		tMin = Vec3.sMax(tMin, tMin.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X));
		tMin = Vec3.sMax(tMin, tMin.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y));

		// t_max.xyz = minimum(t_max.x, t_max.y, t_max.z);
		tMax = Vec3.sMin(tMax, tMax.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X));
		tMax = Vec3.sMin(tMax, tMax.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y));

		// if (t_min > t_max) return FLT_MAX;
		UVec4 noIntersection = Vec3.sGreater(tMin, tMax);

		// if (t_max < 0.0f) return FLT_MAX;
		noIntersection = UVec4.sOr(noIntersection, Vec3.sLess(tMax, Vec3.sZero()));

		// if (inInvDirection.mIsParallel && !(Min <= inOrigin && inOrigin <= Max)) return FLT_MAX; else return t_min;
		UVec4 noParallelOverlap = UVec4.sOr(Vec3.sLess(origin, boundsMin), Vec3.sGreater(origin, boundsMax));
		noIntersection = UVec4.sOr(noIntersection, UVec4.sAnd(invDirection.mIsParallel, noParallelOverlap));
		noIntersection = UVec4.sOr(noIntersection, noIntersection.SplatY());
		noIntersection = UVec4.sOr(noIntersection, noIntersection.SplatZ());
		min = Vec3.sSelect(tMin, fltMax, noIntersection).GetX();
		max = Vec3.sSelect(tMax, fltMin, noIntersection).GetX();
	}

	/// <summary>
	/// Intersect AABB with ray, returns true if there is a hit closer than inClosest
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool RayAABoxHits(Vec3Arg origin, in RayInvDirection invDirection, Vec3Arg boundsMin, Vec3Arg boundsMax, float closest)
	{
		// Constants
		Vec3 fltMin = Vec3.sReplicate(-FLT_MAX);
		Vec3 fltMax = Vec3.sReplicate(FLT_MAX);

		// Test against all three axes simultaneously.
		Vec3 t1 = (boundsMin - origin) * invDirection.mInvDirection;
		Vec3 t2 = (boundsMax - origin) * invDirection.mInvDirection;

		// Compute the max of min(t1,t2) and the min of max(t1,t2) ensuring we don't
		// use the results from any directions parallel to the slab.
		Vec3 tMin = Vec3.sSelect(Vec3.sMin(t1, t2), fltMin, invDirection.mIsParallel);
		Vec3 tMax = Vec3.sSelect(Vec3.sMax(t1, t2), fltMax, invDirection.mIsParallel);

		// t_min.xyz = maximum(t_min.x, t_min.y, t_min.z);
		tMin = Vec3.sMax(tMin, tMin.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X));
		tMin = Vec3.sMax(tMin, tMin.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y));

		// t_max.xyz = minimum(t_max.x, t_max.y, t_max.z);
		tMax = Vec3.sMin(tMax, tMax.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X));
		tMax = Vec3.sMin(tMax, tMax.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y));

		// if (t_min > t_max) return false;
		UVec4 noIntersection = Vec3.sGreater(tMin, tMax);

		// if (t_max < 0.0f) return false;
		noIntersection = UVec4.sOr(noIntersection, Vec3.sLess(tMax, Vec3.sZero()));

		// if (t_min > inClosest) return false;
		noIntersection = UVec4.sOr(noIntersection, Vec3.sGreater(tMin, Vec3.sReplicate(closest)));

		// if (inInvDirection.mIsParallel && !(Min <= inOrigin && inOrigin <= Max)) return false; else return true;
		UVec4 noParallelOverlap = UVec4.sOr(Vec3.sLess(origin, boundsMin), Vec3.sGreater(origin, boundsMax));
		noIntersection = UVec4.sOr(noIntersection, UVec4.sAnd(invDirection.mIsParallel, noParallelOverlap));

		return !noIntersection.TestAnyXYZTrue();
	}

	/// <summary>
	/// Intersect AABB with ray without hit fraction, based on separating axis test
	/// @see http://www.codercorner.com/RayAABB.cpp
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool RayAABoxHits(Vec3Arg origin, Vec3Arg direction, Vec3Arg boundsMin, Vec3Arg boundsMax)
	{
		Vec3 extents = boundsMax - boundsMin;

		Vec3 diff = 2.0f * origin - boundsMin - boundsMax;
		Vec3 absDiff = diff.Abs();

		UVec4 noIntersection = UVec4.sAnd(Vec3.sGreater(absDiff, extents), Vec3.sGreaterOrEqual(diff * direction, Vec3.sZero()));

		Vec3 absDir = direction.Abs();
		Vec3 absDirYzz = absDir.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Z);
		Vec3 absDirXyx = absDir.Swizzle(SWIZZLE_X, SWIZZLE_Y, SWIZZLE_X);

		Vec3 extentsYzz = extents.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Z);
		Vec3 extentsXyx = extents.Swizzle(SWIZZLE_X, SWIZZLE_Y, SWIZZLE_X);

		Vec3 diffYzx = diff.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X);

		Vec3 dirYzx = direction.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X);

		noIntersection = UVec4.sOr(noIntersection, Vec3.sGreater((direction * diffYzx - dirYzx * diff).Abs(), extentsXyx * absDirYzz + extentsYzz * absDirXyx));

		return !noIntersection.TestAnyXYZTrue();
	}
}
