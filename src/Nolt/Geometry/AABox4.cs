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
		Vec4 box1Minx = box1.mMin.SplatX();
		Vec4 box1Miny = box1.mMin.SplatY();
		Vec4 box1Minz = box1.mMin.SplatZ();
		Vec4 box1Maxx = box1.mMax.SplatX();
		Vec4 box1Maxy = box1.mMax.SplatY();
		Vec4 box1Maxz = box1.mMax.SplatZ();

		// Test separation over each axis
		UVec4 nooverlapx = UVec4.sOr(Vec4.sGreater(box1Minx, box2MaxX), Vec4.sGreater(box2MinX, box1Maxx));
		UVec4 nooverlapy = UVec4.sOr(Vec4.sGreater(box1Miny, box2MaxY), Vec4.sGreater(box2MinY, box1Maxy));
		UVec4 nooverlapz = UVec4.sOr(Vec4.sGreater(box1Minz, box2MaxZ), Vec4.sGreater(box2MinZ, box1Maxz));

		// Return overlap
		return UVec4.sNot(UVec4.sOr(UVec4.sOr(nooverlapx, nooverlapy), nooverlapz));
	}

	/// <summary>
	/// Scale 4 axis aligned boxes
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static void AABox4Scale(Vec3Arg scale, Vec4Arg boxMinX, Vec4Arg boxMinY, Vec4Arg boxMinZ, Vec4Arg boxMaxX, Vec4Arg boxMaxY, Vec4Arg boxMaxZ, out Vec4 boundsMinX, out Vec4 boundsMinY, out Vec4 boundsMinZ, out Vec4 boundsMaxX, out Vec4 boundsMaxY, out Vec4 boundsMaxZ)
	{
		Vec4 scaleX = scale.SplatX();
		Vec4 scaledMinX = scaleX * boxMinX;
		Vec4 scaledMaxX = scaleX * boxMaxX;
		boundsMinX = Vec4.sMin(scaledMinX, scaledMaxX); // Negative scale can flip min and max
		boundsMaxX = Vec4.sMax(scaledMinX, scaledMaxX);

		Vec4 scaleY = scale.SplatY();
		Vec4 scaledMinY = scaleY * boxMinY;
		Vec4 scaledMaxY = scaleY * boxMaxY;
		boundsMinY = Vec4.sMin(scaledMinY, scaledMaxY);
		boundsMaxY = Vec4.sMax(scaledMinY, scaledMaxY);

		Vec4 scaleZ = scale.SplatZ();
		Vec4 scaledMinZ = scaleZ * boxMinZ;
		Vec4 scaledMaxZ = scaleZ * boxMaxZ;
		boundsMinZ = Vec4.sMin(scaledMinZ, scaledMaxZ);
		boundsMaxZ = Vec4.sMax(scaledMinZ, scaledMaxZ);
	}

	/// <summary>
	/// Enlarge 4 bounding boxes with extent (add to both sides)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static void AABox4EnlargeWithExtent(Vec3Arg extent, ref Vec4 boundsMinX, ref Vec4 boundsMinY, ref Vec4 boundsMinZ, ref Vec4 boundsMaxX, ref Vec4 boundsMaxY, ref Vec4 boundsMaxZ)
	{
		Vec4 extentX = extent.SplatX();
		boundsMinX -= extentX;
		boundsMaxX += extentX;

		Vec4 extentY = extent.SplatY();
		boundsMinY -= extentY;
		boundsMaxY += extentY;

		Vec4 extentZ = extent.SplatZ();
		boundsMinZ -= extentZ;
		boundsMaxZ += extentZ;
	}

	/// <summary>
	/// Test if 4 bounding boxes overlap with a point
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 AABox4VsPoint(Vec3Arg point, Vec4Arg boxMinX, Vec4Arg boxMinY, Vec4Arg boxMinZ, Vec4Arg boxMaxX, Vec4Arg boxMaxY, Vec4Arg boxMaxZ)
	{
		// Splat point to 4 component vectors
		Vec4 pointX = new Vec4(point).SplatX();
		Vec4 pointY = new Vec4(point).SplatY();
		Vec4 pointZ = new Vec4(point).SplatZ();

		// Test if point overlaps with box
		UVec4 overlapx = UVec4.sAnd(Vec4.sGreaterOrEqual(pointX, boxMinX), Vec4.sLessOrEqual(pointX, boxMaxX));
		UVec4 overlapy = UVec4.sAnd(Vec4.sGreaterOrEqual(pointY, boxMinY), Vec4.sLessOrEqual(pointY, boxMaxY));
		UVec4 overlapz = UVec4.sAnd(Vec4.sGreaterOrEqual(pointZ, boxMinZ), Vec4.sLessOrEqual(pointZ, boxMaxZ));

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
		Unsafe.SkipInit(out Vec3x3 absR);
		absR[0] = orientation.GetAxisX().Abs() + epsilon;
		absR[1] = orientation.GetAxisY().Abs() + epsilon;
		absR[2] = orientation.GetAxisZ().Abs() + epsilon;

		// Half extents for a
		Unsafe.SkipInit(out Vec4x3 aHalfExtents);
		aHalfExtents[0] = 0.5f * (boxMaxX - boxMinX);
		aHalfExtents[1] = 0.5f * (boxMaxY - boxMinY);
		aHalfExtents[2] = 0.5f * (boxMaxZ - boxMinZ);

		// Half extents of b
		Vec4 bHalfExtentsX = halfExtents.SplatX();
		Vec4 bHalfExtentsY = halfExtents.SplatY();
		Vec4 bHalfExtentsZ = halfExtents.SplatZ();

		// Each component corresponds to 1 overlapping OBB vs ABB
		UVec4 overlaps = new(0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff);

		// Test axes L = A0, L = A1, L = A2
		Vec4 ra, rb;
		for (int i = 0; i < 3; i++)
		{
			ra = aHalfExtents[i];
			rb = bHalfExtentsX * absR[0][(uint)i] + bHalfExtentsY * absR[1][(uint)i] + bHalfExtentsZ * absR[2][(uint)i];
			overlaps = UVec4.sAnd(overlaps, Vec4.sLessOrEqual(t[i].Abs(), ra + rb));
		}

		// Test axes L = B0, L = B1, L = B2
		for (int i = 0; i < 3; i++)
		{
			ra = aHalfExtents[0] * absR[i][0] + aHalfExtents[1] * absR[i][1] + aHalfExtents[2] * absR[i][2];
			rb = Vec4.sReplicate(halfExtents[(uint)i]);
			overlaps = UVec4.sAnd(overlaps, Vec4.sLessOrEqual((t[0] * orientation[0, (uint)i] + t[1] * orientation[1, (uint)i] + t[2] * orientation[2, (uint)i]).Abs(), ra + rb));
		}

		// Test axis L = A0 x B0
		ra = aHalfExtents[1] * absR[0][2] + aHalfExtents[2] * absR[0][1];
		rb = bHalfExtentsY * absR[2][0] + bHalfExtentsZ * absR[1][0];
		overlaps = UVec4.sAnd(overlaps, Vec4.sLessOrEqual((t[2] * orientation[1, 0] - t[1] * orientation[2, 0]).Abs(), ra + rb));

		// Test axis L = A0 x B1
		ra = aHalfExtents[1] * absR[1][2] + aHalfExtents[2] * absR[1][1];
		rb = bHalfExtentsX * absR[2][0] + bHalfExtentsZ * absR[0][0];
		overlaps = UVec4.sAnd(overlaps, Vec4.sLessOrEqual((t[2] * orientation[1, 1] - t[1] * orientation[2, 1]).Abs(), ra + rb));

		// Test axis L = A0 x B2
		ra = aHalfExtents[1] * absR[2][2] + aHalfExtents[2] * absR[2][1];
		rb = bHalfExtentsX * absR[1][0] + bHalfExtentsY * absR[0][0];
		overlaps = UVec4.sAnd(overlaps, Vec4.sLessOrEqual((t[2] * orientation[1, 2] - t[1] * orientation[2, 2]).Abs(), ra + rb));

		// Test axis L = A1 x B0
		ra = aHalfExtents[0] * absR[0][2] + aHalfExtents[2] * absR[0][0];
		rb = bHalfExtentsY * absR[2][1] + bHalfExtentsZ * absR[1][1];
		overlaps = UVec4.sAnd(overlaps, Vec4.sLessOrEqual((t[0] * orientation[2, 0] - t[2] * orientation[0, 0]).Abs(), ra + rb));

		// Test axis L = A1 x B1
		ra = aHalfExtents[0] * absR[1][2] + aHalfExtents[2] * absR[1][0];
		rb = bHalfExtentsX * absR[2][1] + bHalfExtentsZ * absR[0][1];
		overlaps = UVec4.sAnd(overlaps, Vec4.sLessOrEqual((t[0] * orientation[2, 1] - t[2] * orientation[0, 1]).Abs(), ra + rb));

		// Test axis L = A1 x B2
		ra = aHalfExtents[0] * absR[2][2] + aHalfExtents[2] * absR[2][0];
		rb = bHalfExtentsX * absR[1][1] + bHalfExtentsY * absR[0][1];
		overlaps = UVec4.sAnd(overlaps, Vec4.sLessOrEqual((t[0] * orientation[2, 2] - t[2] * orientation[0, 2]).Abs(), ra + rb));

		// Test axis L = A2 x B0
		ra = aHalfExtents[0] * absR[0][1] + aHalfExtents[1] * absR[0][0];
		rb = bHalfExtentsY * absR[2][2] + bHalfExtentsZ * absR[1][2];
		overlaps = UVec4.sAnd(overlaps, Vec4.sLessOrEqual((t[1] * orientation[0, 0] - t[0] * orientation[1, 0]).Abs(), ra + rb));

		// Test axis L = A2 x B1
		ra = aHalfExtents[0] * absR[1][1] + aHalfExtents[1] * absR[1][0];
		rb = bHalfExtentsX * absR[2][2] + bHalfExtentsZ * absR[0][2];
		overlaps = UVec4.sAnd(overlaps, Vec4.sLessOrEqual((t[1] * orientation[0, 1] - t[0] * orientation[1, 1]).Abs(), ra + rb));

		// Test axis L = A2 x B2
		ra = aHalfExtents[0] * absR[2][1] + aHalfExtents[1] * absR[2][0];
		rb = bHalfExtentsX * absR[1][2] + bHalfExtentsY * absR[0][2];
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
		Vec4 closestX = Vec4.sMin(Vec4.sMax(pointX, boxMinX), boxMaxX);
		Vec4 closestY = Vec4.sMin(Vec4.sMax(pointY, boxMinY), boxMaxY);
		Vec4 closestZ = Vec4.sMin(Vec4.sMax(pointZ, boxMinZ), boxMaxZ);

		// Return the squared distance between the box and point
		Vec4 dx = closestX - pointX;
		Vec4 dy = closestY - pointY;
		Vec4 dz = closestZ - pointZ;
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
		Vec4 distanceSq = AABox4DistanceSqToPoint(centerX, centerY, centerZ, boxMinX, boxMinY, boxMinZ, boxMaxX, boxMaxY, boxMaxZ);
		return Vec4.sLessOrEqual(distanceSq, radiusSq);
	}

	/// <summary>
	/// Test 4 AABoxes vs a sphere
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 AABox4VsSphere(Vec3Arg center, float radiusSq, Vec4Arg boxMinX, Vec4Arg boxMinY, Vec4Arg boxMinZ, Vec4Arg boxMaxX, Vec4Arg boxMaxY, Vec4Arg boxMaxZ) => AABox4VsSphere(center.SplatX(), center.SplatY(), center.SplatZ(), Vec4.sReplicate(radiusSq), boxMinX, boxMinY, boxMinZ, boxMaxX, boxMaxY, boxMaxZ);

	// Port: three-element local arrays of AABox4VsBox
	[System.Runtime.CompilerServices.InlineArray(3)] private struct Vec4x3 { private Vec4 _element0; }
	[System.Runtime.CompilerServices.InlineArray(3)] private struct Vec3x3 { private Vec3 _element0; }
}
