// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public static partial class JPH
{
	/// <summary>
	/// Helper functions that process 4 axis aligned boxes at the same time using SIMD
	/// Test if 4 bounding boxes overlap with 1 bounding box, splat 1 box
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 AABox4VsBox(in AABox box1, Vec4Arg box2MinX, Vec4Arg box2MinY, Vec4Arg box2MinZ, Vec4Arg box2MaxX, Vec4Arg box2MaxY, Vec4Arg box2MaxZ)
	{
		// Splat values of box 1
		Vec4 box1_minx = box1.mMin.SplatX();
		Vec4 box1_miny = box1.mMin.SplatY();
		Vec4 box1_minz = box1.mMin.SplatZ();
		Vec4 box1_maxx = box1.mMax.SplatX();
		Vec4 box1_maxy = box1.mMax.SplatY();
		Vec4 box1_maxz = box1.mMax.SplatZ();

		// Test separation over each axis
		UVec4 nooverlapx = UVec4.sOr(Vec4.sGreater(box1_minx, box2MaxX), Vec4.sGreater(box2MinX, box1_maxx));
		UVec4 nooverlapy = UVec4.sOr(Vec4.sGreater(box1_miny, box2MaxY), Vec4.sGreater(box2MinY, box1_maxy));
		UVec4 nooverlapz = UVec4.sOr(Vec4.sGreater(box1_minz, box2MaxZ), Vec4.sGreater(box2MinZ, box1_maxz));

		// Return overlap
		return UVec4.sNot(UVec4.sOr(UVec4.sOr(nooverlapx, nooverlapy), nooverlapz));
	}

	/// <summary>
	/// Scale 4 axis aligned boxes
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static void AABox4Scale(Vec3Arg scale, Vec4Arg boxMinX, Vec4Arg boxMinY, Vec4Arg boxMinZ, Vec4Arg boxMaxX, Vec4Arg boxMaxY, Vec4Arg boxMaxZ, out Vec4 boundsMinX, out Vec4 boundsMinY, out Vec4 boundsMinZ, out Vec4 boundsMaxX, out Vec4 boundsMaxY, out Vec4 boundsMaxZ)
	{
		Vec4 scale_x = scale.SplatX();
		Vec4 scaled_min_x = scale_x * boxMinX;
		Vec4 scaled_max_x = scale_x * boxMaxX;
		boundsMinX = Vec4.sMin(scaled_min_x, scaled_max_x); // Negative scale can flip min and max
		boundsMaxX = Vec4.sMax(scaled_min_x, scaled_max_x);

		Vec4 scale_y = scale.SplatY();
		Vec4 scaled_min_y = scale_y * boxMinY;
		Vec4 scaled_max_y = scale_y * boxMaxY;
		boundsMinY = Vec4.sMin(scaled_min_y, scaled_max_y);
		boundsMaxY = Vec4.sMax(scaled_min_y, scaled_max_y);

		Vec4 scale_z = scale.SplatZ();
		Vec4 scaled_min_z = scale_z * boxMinZ;
		Vec4 scaled_max_z = scale_z * boxMaxZ;
		boundsMinZ = Vec4.sMin(scaled_min_z, scaled_max_z);
		boundsMaxZ = Vec4.sMax(scaled_min_z, scaled_max_z);
	}

	/// <summary>
	/// Enlarge 4 bounding boxes with extent (add to both sides)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static void AABox4EnlargeWithExtent(Vec3Arg extent, ref Vec4 boundsMinX, ref Vec4 boundsMinY, ref Vec4 boundsMinZ, ref Vec4 boundsMaxX, ref Vec4 boundsMaxY, ref Vec4 boundsMaxZ)
	{
		Vec4 extent_x = extent.SplatX();
		boundsMinX -= extent_x;
		boundsMaxX += extent_x;

		Vec4 extent_y = extent.SplatY();
		boundsMinY -= extent_y;
		boundsMaxY += extent_y;

		Vec4 extent_z = extent.SplatZ();
		boundsMinZ -= extent_z;
		boundsMaxZ += extent_z;
	}

	/// <summary>
	/// Test if 4 bounding boxes overlap with a point
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 AABox4VsPoint(Vec3Arg point, Vec4Arg boxMinX, Vec4Arg boxMinY, Vec4Arg boxMinZ, Vec4Arg boxMaxX, Vec4Arg boxMaxY, Vec4Arg boxMaxZ)
	{
		// Splat point to 4 component vectors
		Vec4 point_x = new Vec4(point).SplatX();
		Vec4 point_y = new Vec4(point).SplatY();
		Vec4 point_z = new Vec4(point).SplatZ();

		// Test if point overlaps with box
		UVec4 overlapx = UVec4.sAnd(Vec4.sGreaterOrEqual(point_x, boxMinX), Vec4.sLessOrEqual(point_x, boxMaxX));
		UVec4 overlapy = UVec4.sAnd(Vec4.sGreaterOrEqual(point_y, boxMinY), Vec4.sLessOrEqual(point_y, boxMaxY));
		UVec4 overlapz = UVec4.sAnd(Vec4.sGreaterOrEqual(point_z, boxMinZ), Vec4.sLessOrEqual(point_z, boxMaxZ));

		// Test if all are overlapping
		return UVec4.sAnd(UVec4.sAnd(overlapx, overlapy), overlapz);
	}

	/// <summary>
	/// Test if 4 bounding boxes overlap with an oriented box
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 AABox4VsBox(Mat44Arg orientation, Vec3Arg halfExtents, Vec4Arg boxMinX, Vec4Arg boxMinY, Vec4Arg boxMinZ, Vec4Arg boxMaxX, Vec4Arg boxMaxY, Vec4Arg boxMaxZ, float inEpsilon = 1.0e-6f)
	{
		// Taken from: Real Time Collision Detection - Christer Ericson
		// Chapter 4.4.1, page 103-105.
		// Note that the code is swapped around: A is the aabox and B is the oriented box (this saves us from having to invert the orientation of the oriented box)

		// Compute translation vector t (the translation of B in the space of A)
		// Port: the source's local arrays are fixed-size inline arrays here, not heap arrays, so the test allocates nothing
		Unsafe.SkipInit(out Vec4x3 t);
		t[0] = orientation.GetTranslation().SplatX() - 0.5f * (boxMinX + boxMaxX);
		t[1] = orientation.GetTranslation().SplatY() - 0.5f * (boxMinY + boxMaxY);
		t[2] = orientation.GetTranslation().SplatZ() - 0.5f * (boxMinZ + boxMaxZ);

		// Compute common subexpressions. Add in an epsilon term to
		// counteract arithmetic errors when two edges are parallel and
		// their cross product is (near) null (see text for details)
		Vec3 epsilon = Vec3.sReplicate(inEpsilon);
		Unsafe.SkipInit(out Vec3x3 abs_r);
		abs_r[0] = orientation.GetAxisX().Abs() + epsilon;
		abs_r[1] = orientation.GetAxisY().Abs() + epsilon;
		abs_r[2] = orientation.GetAxisZ().Abs() + epsilon;

		// Half extents for a
		Unsafe.SkipInit(out Vec4x3 a_half_extents);
		a_half_extents[0] = 0.5f * (boxMaxX - boxMinX);
		a_half_extents[1] = 0.5f * (boxMaxY - boxMinY);
		a_half_extents[2] = 0.5f * (boxMaxZ - boxMinZ);

		// Half extents of b
		Vec4 b_half_extents_x = halfExtents.SplatX();
		Vec4 b_half_extents_y = halfExtents.SplatY();
		Vec4 b_half_extents_z = halfExtents.SplatZ();

		// Each component corresponds to 1 overlapping OBB vs ABB
		UVec4 overlaps = new(0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff);

		// Test axes L = A0, L = A1, L = A2
		Vec4 ra, rb;
		for (int i = 0; i < 3; i++)
		{
			ra = a_half_extents[i];
			rb = b_half_extents_x * abs_r[0][(uint)i] + b_half_extents_y * abs_r[1][(uint)i] + b_half_extents_z * abs_r[2][(uint)i];
			overlaps = UVec4.sAnd(overlaps, Vec4.sLessOrEqual(t[i].Abs(), ra + rb));
		}

		// Test axes L = B0, L = B1, L = B2
		for (int i = 0; i < 3; i++)
		{
			ra = a_half_extents[0] * abs_r[i][0] + a_half_extents[1] * abs_r[i][1] + a_half_extents[2] * abs_r[i][2];
			rb = Vec4.sReplicate(halfExtents[(uint)i]);
			overlaps = UVec4.sAnd(overlaps, Vec4.sLessOrEqual((t[0] * orientation[0, (uint)i] + t[1] * orientation[1, (uint)i] + t[2] * orientation[2, (uint)i]).Abs(), ra + rb));
		}

		// Test axis L = A0 x B0
		ra = a_half_extents[1] * abs_r[0][2] + a_half_extents[2] * abs_r[0][1];
		rb = b_half_extents_y * abs_r[2][0] + b_half_extents_z * abs_r[1][0];
		overlaps = UVec4.sAnd(overlaps, Vec4.sLessOrEqual((t[2] * orientation[1, 0] - t[1] * orientation[2, 0]).Abs(), ra + rb));

		// Test axis L = A0 x B1
		ra = a_half_extents[1] * abs_r[1][2] + a_half_extents[2] * abs_r[1][1];
		rb = b_half_extents_x * abs_r[2][0] + b_half_extents_z * abs_r[0][0];
		overlaps = UVec4.sAnd(overlaps, Vec4.sLessOrEqual((t[2] * orientation[1, 1] - t[1] * orientation[2, 1]).Abs(), ra + rb));

		// Test axis L = A0 x B2
		ra = a_half_extents[1] * abs_r[2][2] + a_half_extents[2] * abs_r[2][1];
		rb = b_half_extents_x * abs_r[1][0] + b_half_extents_y * abs_r[0][0];
		overlaps = UVec4.sAnd(overlaps, Vec4.sLessOrEqual((t[2] * orientation[1, 2] - t[1] * orientation[2, 2]).Abs(), ra + rb));

		// Test axis L = A1 x B0
		ra = a_half_extents[0] * abs_r[0][2] + a_half_extents[2] * abs_r[0][0];
		rb = b_half_extents_y * abs_r[2][1] + b_half_extents_z * abs_r[1][1];
		overlaps = UVec4.sAnd(overlaps, Vec4.sLessOrEqual((t[0] * orientation[2, 0] - t[2] * orientation[0, 0]).Abs(), ra + rb));

		// Test axis L = A1 x B1
		ra = a_half_extents[0] * abs_r[1][2] + a_half_extents[2] * abs_r[1][0];
		rb = b_half_extents_x * abs_r[2][1] + b_half_extents_z * abs_r[0][1];
		overlaps = UVec4.sAnd(overlaps, Vec4.sLessOrEqual((t[0] * orientation[2, 1] - t[2] * orientation[0, 1]).Abs(), ra + rb));

		// Test axis L = A1 x B2
		ra = a_half_extents[0] * abs_r[2][2] + a_half_extents[2] * abs_r[2][0];
		rb = b_half_extents_x * abs_r[1][1] + b_half_extents_y * abs_r[0][1];
		overlaps = UVec4.sAnd(overlaps, Vec4.sLessOrEqual((t[0] * orientation[2, 2] - t[2] * orientation[0, 2]).Abs(), ra + rb));

		// Test axis L = A2 x B0
		ra = a_half_extents[0] * abs_r[0][1] + a_half_extents[1] * abs_r[0][0];
		rb = b_half_extents_y * abs_r[2][2] + b_half_extents_z * abs_r[1][2];
		overlaps = UVec4.sAnd(overlaps, Vec4.sLessOrEqual((t[1] * orientation[0, 0] - t[0] * orientation[1, 0]).Abs(), ra + rb));

		// Test axis L = A2 x B1
		ra = a_half_extents[0] * abs_r[1][1] + a_half_extents[1] * abs_r[1][0];
		rb = b_half_extents_x * abs_r[2][2] + b_half_extents_z * abs_r[0][2];
		overlaps = UVec4.sAnd(overlaps, Vec4.sLessOrEqual((t[1] * orientation[0, 1] - t[0] * orientation[1, 1]).Abs(), ra + rb));

		// Test axis L = A2 x B2
		ra = a_half_extents[0] * abs_r[2][1] + a_half_extents[1] * abs_r[2][0];
		rb = b_half_extents_x * abs_r[1][2] + b_half_extents_y * abs_r[0][2];
		overlaps = UVec4.sAnd(overlaps, Vec4.sLessOrEqual((t[1] * orientation[0, 2] - t[0] * orientation[1, 2]).Abs(), ra + rb));

		// Return if the OBB vs AABBs are intersecting
		return overlaps;
	}

	/// <summary>
	/// Convenience function that tests 4 AABoxes vs OrientedBox
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 AABox4VsBox(in OrientedBox box, Vec4Arg boxMinX, Vec4Arg boxMinY, Vec4Arg boxMinZ, Vec4Arg boxMaxX, Vec4Arg boxMaxY, Vec4Arg boxMaxZ, float epsilon = 1.0e-6f) => AABox4VsBox(box.mOrientation, box.mHalfExtents, boxMinX, boxMinY, boxMinZ, boxMaxX, boxMaxY, boxMaxZ, epsilon);

	/// <summary>
	/// Get the squared distance between 4 AABoxes and a point
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 AABox4DistanceSqToPoint(Vec4Arg pointX, Vec4Arg pointY, Vec4Arg pointZ, Vec4Arg boxMinX, Vec4Arg boxMinY, Vec4Arg boxMinZ, Vec4Arg boxMaxX, Vec4Arg boxMaxY, Vec4Arg boxMaxZ)
	{
		// Get closest point on box
		Vec4 closest_x = Vec4.sMin(Vec4.sMax(pointX, boxMinX), boxMaxX);
		Vec4 closest_y = Vec4.sMin(Vec4.sMax(pointY, boxMinY), boxMaxY);
		Vec4 closest_z = Vec4.sMin(Vec4.sMax(pointZ, boxMinZ), boxMaxZ);

		// Return the squared distance between the box and point
		Vec4 dx = closest_x - pointX;
		Vec4 dy = closest_y - pointY;
		Vec4 dz = closest_z - pointZ;
		return dx * dx + dy * dy + dz * dz;
	}

	/// <summary>
	/// Get the squared distance between 4 AABoxes and a point
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 AABox4DistanceSqToPoint(Vec3 point, Vec4Arg boxMinX, Vec4Arg boxMinY, Vec4Arg boxMinZ, Vec4Arg boxMaxX, Vec4Arg boxMaxY, Vec4Arg boxMaxZ) => AABox4DistanceSqToPoint(point.SplatX(), point.SplatY(), point.SplatZ(), boxMinX, boxMinY, boxMinZ, boxMaxX, boxMaxY, boxMaxZ);

	/// <summary>
	/// Test 4 AABoxes vs a sphere
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 AABox4VsSphere(Vec4Arg centerX, Vec4Arg centerY, Vec4Arg centerZ, Vec4Arg radiusSq, Vec4Arg boxMinX, Vec4Arg boxMinY, Vec4Arg boxMinZ, Vec4Arg boxMaxX, Vec4Arg boxMaxY, Vec4Arg boxMaxZ)
	{
		// Test the distance from the center of the sphere to the box is smaller than the radius
		Vec4 distance_sq = AABox4DistanceSqToPoint(centerX, centerY, centerZ, boxMinX, boxMinY, boxMinZ, boxMaxX, boxMaxY, boxMaxZ);
		return Vec4.sLessOrEqual(distance_sq, radiusSq);
	}

	/// <summary>
	/// Test 4 AABoxes vs a sphere
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 AABox4VsSphere(Vec3Arg center, float radiusSq, Vec4Arg boxMinX, Vec4Arg boxMinY, Vec4Arg boxMinZ, Vec4Arg boxMaxX, Vec4Arg boxMaxY, Vec4Arg boxMaxZ) => AABox4VsSphere(center.SplatX(), center.SplatY(), center.SplatZ(), Vec4.sReplicate(radiusSq), boxMinX, boxMinY, boxMinZ, boxMaxX, boxMaxY, boxMaxZ);

	// Port: three-element local arrays of AABox4VsBox
	[System.Runtime.CompilerServices.InlineArray(3)] private struct Vec4x3 { private Vec4 mElement0; }
	[System.Runtime.CompilerServices.InlineArray(3)] private struct Vec3x3 { private Vec3 mElement0; }
}
