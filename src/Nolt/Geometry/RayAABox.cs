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
		Vec3 flt_min = Vec3.sReplicate(-FLT_MAX);
		Vec3 flt_max = Vec3.sReplicate(FLT_MAX);

		// Test against all three axes simultaneously.
		Vec3 t1 = (boundsMin - origin) * invDirection.mInvDirection;
		Vec3 t2 = (boundsMax - origin) * invDirection.mInvDirection;

		// Compute the max of min(t1,t2) and the min of max(t1,t2) ensuring we don't
		// use the results from any directions parallel to the slab.
		Vec3 t_min = Vec3.sSelect(Vec3.sMin(t1, t2), flt_min, invDirection.mIsParallel);
		Vec3 t_max = Vec3.sSelect(Vec3.sMax(t1, t2), flt_max, invDirection.mIsParallel);

		// t_min.xyz = maximum(t_min.x, t_min.y, t_min.z);
		t_min = Vec3.sMax(t_min, t_min.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X));
		t_min = Vec3.sMax(t_min, t_min.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y));

		// t_max.xyz = minimum(t_max.x, t_max.y, t_max.z);
		t_max = Vec3.sMin(t_max, t_max.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X));
		t_max = Vec3.sMin(t_max, t_max.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y));

		// if (t_min > t_max) return FLT_MAX;
		UVec4 no_intersection = Vec3.sGreater(t_min, t_max);

		// if (t_max < 0.0f) return FLT_MAX;
		no_intersection = UVec4.sOr(no_intersection, Vec3.sLess(t_max, Vec3.sZero()));

		// if (inInvDirection.mIsParallel && !(Min <= inOrigin && inOrigin <= Max)) return FLT_MAX; else return t_min;
		UVec4 no_parallel_overlap = UVec4.sOr(Vec3.sLess(origin, boundsMin), Vec3.sGreater(origin, boundsMax));
		no_intersection = UVec4.sOr(no_intersection, UVec4.sAnd(invDirection.mIsParallel, no_parallel_overlap));
		no_intersection = UVec4.sOr(no_intersection, no_intersection.SplatY());
		no_intersection = UVec4.sOr(no_intersection, no_intersection.SplatZ());
		return Vec3.sSelect(t_min, flt_max, no_intersection).GetX();
	}

	/// <summary>
	/// Intersect 4 AABBs with ray, returns minimal distance along ray or FLT_MAX if no hit
	/// Note: Can return negative value if ray starts in box
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 RayAABox4(Vec3Arg origin, in RayInvDirection invDirection, Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ)
	{
		// Constants
		Vec4 flt_min = Vec4.sReplicate(-FLT_MAX);
		Vec4 flt_max = Vec4.sReplicate(FLT_MAX);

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
		Vec4 t_minx = Vec4.sSelect(Vec4.sMin(t1x, t2x), flt_min, parallelx);
		Vec4 t_miny = Vec4.sSelect(Vec4.sMin(t1y, t2y), flt_min, parallely);
		Vec4 t_minz = Vec4.sSelect(Vec4.sMin(t1z, t2z), flt_min, parallelz);
		Vec4 t_maxx = Vec4.sSelect(Vec4.sMax(t1x, t2x), flt_max, parallelx);
		Vec4 t_maxy = Vec4.sSelect(Vec4.sMax(t1y, t2y), flt_max, parallely);
		Vec4 t_maxz = Vec4.sSelect(Vec4.sMax(t1z, t2z), flt_max, parallelz);

		// t_min.xyz = maximum(t_min.x, t_min.y, t_min.z);
		Vec4 t_min = Vec4.sMax(Vec4.sMax(t_minx, t_miny), t_minz);

		// t_max.xyz = minimum(t_max.x, t_max.y, t_max.z);
		Vec4 t_max = Vec4.sMin(Vec4.sMin(t_maxx, t_maxy), t_maxz);

		// if (t_min > t_max) return FLT_MAX;
		UVec4 no_intersection = Vec4.sGreater(t_min, t_max);

		// if (t_max < 0.0f) return FLT_MAX;
		no_intersection = UVec4.sOr(no_intersection, Vec4.sLess(t_max, Vec4.sZero()));

		// if bounds are invalid return FLOAT_MAX;
		UVec4 bounds_invalid = UVec4.sOr(UVec4.sOr(Vec4.sGreater(boundsMinX, boundsMaxX), Vec4.sGreater(boundsMinY, boundsMaxY)), Vec4.sGreater(boundsMinZ, boundsMaxZ));
		no_intersection = UVec4.sOr(no_intersection, bounds_invalid);

		// if (inInvDirection.mIsParallel && !(Min <= inOrigin && inOrigin <= Max)) return FLT_MAX; else return t_min;
		UVec4 no_parallel_overlapx = UVec4.sAnd(parallelx, UVec4.sOr(Vec4.sLess(originx, boundsMinX), Vec4.sGreater(originx, boundsMaxX)));
		UVec4 no_parallel_overlapy = UVec4.sAnd(parallely, UVec4.sOr(Vec4.sLess(originy, boundsMinY), Vec4.sGreater(originy, boundsMaxY)));
		UVec4 no_parallel_overlapz = UVec4.sAnd(parallelz, UVec4.sOr(Vec4.sLess(originz, boundsMinZ), Vec4.sGreater(originz, boundsMaxZ)));
		no_intersection = UVec4.sOr(no_intersection, UVec4.sOr(UVec4.sOr(no_parallel_overlapx, no_parallel_overlapy), no_parallel_overlapz));
		return Vec4.sSelect(t_min, flt_max, no_intersection);
	}

	/// <summary>
	/// Intersect AABB with ray, returns minimal and maximal distance along ray or FLT_MAX, -FLT_MAX if no hit
	/// Note: Can return negative value for outMin if ray starts in box
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static void RayAABox(Vec3Arg origin, in RayInvDirection invDirection, Vec3Arg boundsMin, Vec3Arg boundsMax, out float min, out float max)
	{
		// Constants
		Vec3 flt_min = Vec3.sReplicate(-FLT_MAX);
		Vec3 flt_max = Vec3.sReplicate(FLT_MAX);

		// Test against all three axes simultaneously.
		Vec3 t1 = (boundsMin - origin) * invDirection.mInvDirection;
		Vec3 t2 = (boundsMax - origin) * invDirection.mInvDirection;

		// Compute the max of min(t1,t2) and the min of max(t1,t2) ensuring we don't
		// use the results from any directions parallel to the slab.
		Vec3 t_min = Vec3.sSelect(Vec3.sMin(t1, t2), flt_min, invDirection.mIsParallel);
		Vec3 t_max = Vec3.sSelect(Vec3.sMax(t1, t2), flt_max, invDirection.mIsParallel);

		// t_min.xyz = maximum(t_min.x, t_min.y, t_min.z);
		t_min = Vec3.sMax(t_min, t_min.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X));
		t_min = Vec3.sMax(t_min, t_min.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y));

		// t_max.xyz = minimum(t_max.x, t_max.y, t_max.z);
		t_max = Vec3.sMin(t_max, t_max.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X));
		t_max = Vec3.sMin(t_max, t_max.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y));

		// if (t_min > t_max) return FLT_MAX;
		UVec4 no_intersection = Vec3.sGreater(t_min, t_max);

		// if (t_max < 0.0f) return FLT_MAX;
		no_intersection = UVec4.sOr(no_intersection, Vec3.sLess(t_max, Vec3.sZero()));

		// if (inInvDirection.mIsParallel && !(Min <= inOrigin && inOrigin <= Max)) return FLT_MAX; else return t_min;
		UVec4 no_parallel_overlap = UVec4.sOr(Vec3.sLess(origin, boundsMin), Vec3.sGreater(origin, boundsMax));
		no_intersection = UVec4.sOr(no_intersection, UVec4.sAnd(invDirection.mIsParallel, no_parallel_overlap));
		no_intersection = UVec4.sOr(no_intersection, no_intersection.SplatY());
		no_intersection = UVec4.sOr(no_intersection, no_intersection.SplatZ());
		min = Vec3.sSelect(t_min, flt_max, no_intersection).GetX();
		max = Vec3.sSelect(t_max, flt_min, no_intersection).GetX();
	}

	/// <summary>
	/// Intersect AABB with ray, returns true if there is a hit closer than inClosest
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool RayAABoxHits(Vec3Arg origin, in RayInvDirection invDirection, Vec3Arg boundsMin, Vec3Arg boundsMax, float closest)
	{
		// Constants
		Vec3 flt_min = Vec3.sReplicate(-FLT_MAX);
		Vec3 flt_max = Vec3.sReplicate(FLT_MAX);

		// Test against all three axes simultaneously.
		Vec3 t1 = (boundsMin - origin) * invDirection.mInvDirection;
		Vec3 t2 = (boundsMax - origin) * invDirection.mInvDirection;

		// Compute the max of min(t1,t2) and the min of max(t1,t2) ensuring we don't
		// use the results from any directions parallel to the slab.
		Vec3 t_min = Vec3.sSelect(Vec3.sMin(t1, t2), flt_min, invDirection.mIsParallel);
		Vec3 t_max = Vec3.sSelect(Vec3.sMax(t1, t2), flt_max, invDirection.mIsParallel);

		// t_min.xyz = maximum(t_min.x, t_min.y, t_min.z);
		t_min = Vec3.sMax(t_min, t_min.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X));
		t_min = Vec3.sMax(t_min, t_min.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y));

		// t_max.xyz = minimum(t_max.x, t_max.y, t_max.z);
		t_max = Vec3.sMin(t_max, t_max.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X));
		t_max = Vec3.sMin(t_max, t_max.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y));

		// if (t_min > t_max) return false;
		UVec4 no_intersection = Vec3.sGreater(t_min, t_max);

		// if (t_max < 0.0f) return false;
		no_intersection = UVec4.sOr(no_intersection, Vec3.sLess(t_max, Vec3.sZero()));

		// if (t_min > inClosest) return false;
		no_intersection = UVec4.sOr(no_intersection, Vec3.sGreater(t_min, Vec3.sReplicate(closest)));

		// if (inInvDirection.mIsParallel && !(Min <= inOrigin && inOrigin <= Max)) return false; else return true;
		UVec4 no_parallel_overlap = UVec4.sOr(Vec3.sLess(origin, boundsMin), Vec3.sGreater(origin, boundsMax));
		no_intersection = UVec4.sOr(no_intersection, UVec4.sAnd(invDirection.mIsParallel, no_parallel_overlap));

		return !no_intersection.TestAnyXYZTrue();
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
		Vec3 abs_diff = diff.Abs();

		UVec4 no_intersection = UVec4.sAnd(Vec3.sGreater(abs_diff, extents), Vec3.sGreaterOrEqual(diff * direction, Vec3.sZero()));

		Vec3 abs_dir = direction.Abs();
		Vec3 abs_dir_yzz = abs_dir.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Z);
		Vec3 abs_dir_xyx = abs_dir.Swizzle(SWIZZLE_X, SWIZZLE_Y, SWIZZLE_X);

		Vec3 extents_yzz = extents.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_Z);
		Vec3 extents_xyx = extents.Swizzle(SWIZZLE_X, SWIZZLE_Y, SWIZZLE_X);

		Vec3 diff_yzx = diff.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X);

		Vec3 dir_yzx = direction.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X);

		no_intersection = UVec4.sOr(no_intersection, Vec3.sGreater((direction * diff_yzx - dir_yzx * diff).Abs(), extents_xyx * abs_dir_yzz + extents_yzz * abs_dir_xyx));

		return !no_intersection.TestAnyXYZTrue();
	}
}
