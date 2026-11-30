// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Axis aligned box
/// </summary>
public struct AABox : ISupport
{
	/// <summary>
	/// Constructor
	/// </summary>
	public AABox()
	{
		mMin = Vec3.sReplicate(FLT_MAX);
		mMax = Vec3.sReplicate(-FLT_MAX);
	}

	public AABox(Vec3Arg inMin, Vec3Arg inMax)
	{
		mMin = inMin;
		mMax = inMax;
	}

	public AABox(DVec3Arg inMin, DVec3Arg inMax)
	{
		mMin = inMin.ToVec3RoundDown();
		mMax = inMax.ToVec3RoundUp();
	}

	public AABox(Vec3Arg inCenter, float inRadius)
	{
		mMin = inCenter - Vec3.sReplicate(inRadius);
		mMax = inCenter + Vec3.sReplicate(inRadius);
	}

	/// <summary>
	/// Create box from 2 points
	/// </summary>
	public static AABox sFromTwoPoints(Vec3Arg inP1, Vec3Arg inP2)
	{
		return new AABox(Vec3.sMin(inP1, inP2), Vec3.sMax(inP1, inP2));
	}

	/// <summary>
	/// Create box from indexed triangle
	/// </summary>
	public static AABox sFromTriangle(VertexList inVertices, in IndexedTriangle inTriangle)
	{
		AABox box = sFromTwoPoints(Vec3.sLoadFloat3Unsafe(inVertices[(int)inTriangle.mIdx[0]]), Vec3.sLoadFloat3Unsafe(inVertices[(int)inTriangle.mIdx[1]]));
		box.Encapsulate(Vec3.sLoadFloat3Unsafe(inVertices[(int)inTriangle.mIdx[2]]));
		return box;
	}

	/// <summary>
	/// Get bounding box of size FLT_MAX
	/// </summary>
	public static AABox sBiggest()
	{
		/// Max half extent of AABox is 0.5 * FLT_MAX so that GetSize() remains finite
		return new AABox(Vec3.sReplicate(-0.5f * FLT_MAX), Vec3.sReplicate(0.5f * FLT_MAX));
	}

	/// <summary>
	/// Comparison operators
	/// </summary>
	public static bool operator ==(in AABox inLHS, in AABox inRHS)
	{
		return inLHS.mMin == inRHS.mMin && inLHS.mMax == inRHS.mMax;
	}

	public static bool operator !=(in AABox inLHS, in AABox inRHS)
	{
		return inLHS.mMin != inRHS.mMin || inLHS.mMax != inRHS.mMax;
	}

	public override readonly bool Equals(object obj)
	{
		return obj is AABox other && this == other;
	}

	public override int GetHashCode()
	{
		throw new NotSupportedException();
	}

	/// <summary>
	/// Reset the bounding box to an empty bounding box
	/// </summary>
	public void SetEmpty()
	{
		mMin = Vec3.sReplicate(FLT_MAX);
		mMax = Vec3.sReplicate(-FLT_MAX);
	}

	/// <summary>
	/// Check if the bounding box is valid (max &gt;= min)
	/// </summary>
	public readonly bool IsValid()
	{
		return mMin.GetX() <= mMax.GetX() && mMin.GetY() <= mMax.GetY() && mMin.GetZ() <= mMax.GetZ();
	}

	/// <summary>
	/// Encapsulate point in bounding box
	/// </summary>
	public void Encapsulate(Vec3Arg inPos)
	{
		mMin = Vec3.sMin(mMin, inPos);
		mMax = Vec3.sMax(mMax, inPos);
	}

	/// <summary>
	/// Encapsulate bounding box in bounding box
	/// </summary>
	public void Encapsulate(in AABox inRHS)
	{
		mMin = Vec3.sMin(mMin, inRHS.mMin);
		mMax = Vec3.sMax(mMax, inRHS.mMax);
	}

	/// <summary>
	/// Encapsulate triangle in bounding box
	/// </summary>
	public void Encapsulate(in Triangle inRHS)
	{
		Vec3 v = Vec3.sLoadFloat3Unsafe(inRHS.mV[0]);
		Encapsulate(v);
		v = Vec3.sLoadFloat3Unsafe(inRHS.mV[1]);
		Encapsulate(v);
		v = Vec3.sLoadFloat3Unsafe(inRHS.mV[2]);
		Encapsulate(v);
	}

	/// <summary>
	/// Encapsulate triangle in bounding box
	/// </summary>
	public void Encapsulate(VertexList inVertices, in IndexedTriangle inTriangle)
	{
		foreach (uint32 idx in inTriangle.mIdx)
			Encapsulate(Vec3.sLoadFloat3Unsafe(inVertices[(int)idx]));
	}

	/// <summary>
	/// Intersect this bounding box with inOther, returns the intersection
	/// </summary>
	public readonly AABox Intersect(in AABox inOther)
	{
		return new AABox(Vec3.sMax(mMin, inOther.mMin), Vec3.sMin(mMax, inOther.mMax));
	}

	/// <summary>
	/// Make sure that each edge of the bounding box has a minimal length
	/// </summary>
	public void EnsureMinimalEdgeLength(float inMinEdgeLength)
	{
		Vec3 min_length = Vec3.sReplicate(inMinEdgeLength);
		mMax = Vec3.sSelect(mMax, mMin + min_length, Vec3.sLess(mMax - mMin, min_length));
	}

	/// <summary>
	/// Widen the box on both sides by inVector
	/// </summary>
	public void ExpandBy(Vec3Arg inVector)
	{
		mMin -= inVector;
		mMax += inVector;
	}

	/// <summary>
	/// Get center of bounding box
	/// </summary>
	public readonly Vec3 GetCenter()
	{
		return 0.5f * (mMin + mMax);
	}

	/// <summary>
	/// Get extent of bounding box (half of the size)
	/// </summary>
	public readonly Vec3 GetExtent()
	{
		return 0.5f * (mMax - mMin);
	}

	/// <summary>
	/// Get size of bounding box
	/// </summary>
	public readonly Vec3 GetSize()
	{
		return mMax - mMin;
	}

	/// <summary>
	/// Get surface area of bounding box
	/// </summary>
	public readonly float GetSurfaceArea()
	{
		Vec3 extent = mMax - mMin;
		return 2.0f * (extent.GetX() * extent.GetY() + extent.GetX() * extent.GetZ() + extent.GetY() * extent.GetZ());
	}

	/// <summary>
	/// Get volume of bounding box
	/// </summary>
	public readonly float GetVolume()
	{
		Vec3 extent = mMax - mMin;
		return extent.GetX() * extent.GetY() * extent.GetZ();
	}

	/// <summary>
	/// Check if this box contains another box
	/// </summary>
	public readonly bool Contains(in AABox inOther)
	{
		return UVec4.sAnd(Vec3.sLessOrEqual(mMin, inOther.mMin), Vec3.sGreaterOrEqual(mMax, inOther.mMax)).TestAllXYZTrue();
	}

	/// <summary>
	/// Check if this box contains a point
	/// </summary>
	public readonly bool Contains(Vec3Arg inOther)
	{
		return UVec4.sAnd(Vec3.sLessOrEqual(mMin, inOther), Vec3.sGreaterOrEqual(mMax, inOther)).TestAllXYZTrue();
	}

	/// <summary>
	/// Check if this box contains a point
	/// </summary>
	public readonly bool Contains(DVec3Arg inOther)
	{
		return Contains((Vec3)inOther);
	}

	/// <summary>
	/// Check if this box overlaps with another box
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)] // Perf: JPH_INLINE-sized, a call in the per-triangle early out of the mesh and height field visitors
	public readonly bool Overlaps(in AABox inOther)
	{
		return !UVec4.sOr(Vec3.sGreater(mMin, inOther.mMax), Vec3.sLess(mMax, inOther.mMin)).TestAnyXYZTrue();
	}

	/// <summary>
	/// Check if this box overlaps with a plane
	/// </summary>
	public readonly bool Overlaps(in Plane inPlane)
	{
		Vec3 normal = inPlane.GetNormal();
		float dist_normal = inPlane.SignedDistance(GetSupport(normal));
		float dist_min_normal = inPlane.SignedDistance(GetSupport(-normal));
		return dist_normal * dist_min_normal <= 0.0f; // If both support points are on the same side of the plane we don't overlap
	}

	/// <summary>
	/// Translate bounding box
	/// </summary>
	public void Translate(Vec3Arg inTranslation)
	{
		mMin += inTranslation;
		mMax += inTranslation;
	}

	/// <summary>
	/// Translate bounding box
	/// </summary>
	public void Translate(DVec3Arg inTranslation)
	{
		mMin = (new DVec3(mMin) + inTranslation).ToVec3RoundDown();
		mMax = (new DVec3(mMax) + inTranslation).ToVec3RoundUp();
	}

	/// <summary>
	/// Transform bounding box
	/// </summary>
	[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
	public readonly AABox Transformed(Mat44Arg inMatrix)
	{
		// Start with the translation of the matrix
		Vec3 new_min, new_max;
		new_min = new_max = inMatrix.GetTranslation();

		// Now find the extreme points by considering the product of the min and max with each column of inMatrix
		// Port: the loop is unrolled by hand (the compiler spilled mMin and mMax to the stack to index them), same operations in the same order
		{
			Vec3 col = inMatrix.GetColumn3(0);
			Vec3 a = col * mMin.GetX();
			Vec3 b = col * mMax.GetX();
			new_min += Vec3.sMin(a, b);
			new_max += Vec3.sMax(a, b);
		}
		{
			Vec3 col = inMatrix.GetColumn3(1);
			Vec3 a = col * mMin.GetY();
			Vec3 b = col * mMax.GetY();
			new_min += Vec3.sMin(a, b);
			new_max += Vec3.sMax(a, b);
		}
		{
			Vec3 col = inMatrix.GetColumn3(2);
			Vec3 a = col * mMin.GetZ();
			Vec3 b = col * mMax.GetZ();
			new_min += Vec3.sMin(a, b);
			new_max += Vec3.sMax(a, b);
		}

		// Return the new bounding box
		return new AABox(new_min, new_max);
	}

	/// <summary>
	/// Transform bounding box
	/// </summary>
	public readonly AABox Transformed(DMat44Arg inMatrix)
	{
		AABox transformed = Transformed(inMatrix.GetRotation());
		transformed.Translate(inMatrix.GetTranslation());
		return transformed;
	}

	/// <summary>
	/// Scale this bounding box, can handle non-uniform and negative scaling
	/// </summary>
	public readonly AABox Scaled(Vec3Arg inScale)
	{
		return AABox.sFromTwoPoints(mMin * inScale, mMax * inScale);
	}

	/// <summary>
	/// Calculate the support vector for this convex shape.
	/// </summary>
	public readonly Vec3 GetSupport(Vec3Arg inDirection)
	{
		return Vec3.sSelect(mMax, mMin, Vec3.sLess(inDirection, Vec3.sZero()));
	}

	/// <summary>
	/// Get the vertices of the face that faces inDirection the most
	/// </summary>
	public readonly void GetSupportingFace<VERTEX_ARRAY>(Vec3Arg inDirection, ref VERTEX_ARRAY outVertices) where VERTEX_ARRAY : IList<Vec3>, allows ref struct
	{
		while (outVertices.Count > 4)
			outVertices.RemoveAt(outVertices.Count - 1);
		while (outVertices.Count < 4)
			outVertices.Add(default);

		int axis = inDirection.Abs().GetHighestComponentIndex();
		if (inDirection[(uint)axis] < 0.0f)
		{
			switch (axis)
			{
			case 0:
				outVertices[0] = new Vec3(mMax.GetX(), mMin.GetY(), mMin.GetZ());
				outVertices[1] = new Vec3(mMax.GetX(), mMax.GetY(), mMin.GetZ());
				outVertices[2] = new Vec3(mMax.GetX(), mMax.GetY(), mMax.GetZ());
				outVertices[3] = new Vec3(mMax.GetX(), mMin.GetY(), mMax.GetZ());
				break;

			case 1:
				outVertices[0] = new Vec3(mMin.GetX(), mMax.GetY(), mMin.GetZ());
				outVertices[1] = new Vec3(mMin.GetX(), mMax.GetY(), mMax.GetZ());
				outVertices[2] = new Vec3(mMax.GetX(), mMax.GetY(), mMax.GetZ());
				outVertices[3] = new Vec3(mMax.GetX(), mMax.GetY(), mMin.GetZ());
				break;

			case 2:
				outVertices[0] = new Vec3(mMin.GetX(), mMin.GetY(), mMax.GetZ());
				outVertices[1] = new Vec3(mMax.GetX(), mMin.GetY(), mMax.GetZ());
				outVertices[2] = new Vec3(mMax.GetX(), mMax.GetY(), mMax.GetZ());
				outVertices[3] = new Vec3(mMin.GetX(), mMax.GetY(), mMax.GetZ());
				break;
			}
		}
		else
		{
			switch (axis)
			{
			case 0:
				outVertices[0] = new Vec3(mMin.GetX(), mMin.GetY(), mMin.GetZ());
				outVertices[1] = new Vec3(mMin.GetX(), mMin.GetY(), mMax.GetZ());
				outVertices[2] = new Vec3(mMin.GetX(), mMax.GetY(), mMax.GetZ());
				outVertices[3] = new Vec3(mMin.GetX(), mMax.GetY(), mMin.GetZ());
				break;

			case 1:
				outVertices[0] = new Vec3(mMin.GetX(), mMin.GetY(), mMin.GetZ());
				outVertices[1] = new Vec3(mMax.GetX(), mMin.GetY(), mMin.GetZ());
				outVertices[2] = new Vec3(mMax.GetX(), mMin.GetY(), mMax.GetZ());
				outVertices[3] = new Vec3(mMin.GetX(), mMin.GetY(), mMax.GetZ());
				break;

			case 2:
				outVertices[0] = new Vec3(mMin.GetX(), mMin.GetY(), mMin.GetZ());
				outVertices[1] = new Vec3(mMin.GetX(), mMax.GetY(), mMin.GetZ());
				outVertices[2] = new Vec3(mMax.GetX(), mMax.GetY(), mMin.GetZ());
				outVertices[3] = new Vec3(mMax.GetX(), mMin.GetY(), mMin.GetZ());
				break;
			}
		}
	}

	/// <summary>
	/// Get the closest point on or in this box to inPoint
	/// </summary>
	public readonly Vec3 GetClosestPoint(Vec3Arg inPoint)
	{
		return Vec3.sMin(Vec3.sMax(inPoint, mMin), mMax);
	}

	/// <summary>
	/// Get the squared distance between inPoint and this box (will be 0 if in Point is inside the box)
	/// </summary>
	public readonly float GetSqDistanceTo(Vec3Arg inPoint)
	{
		return (GetClosestPoint(inPoint) - inPoint).LengthSq();
	}

	/// <summary>
	/// Bounding box min and max
	/// </summary>
	public Vec3 mMin;
	public Vec3 mMax;
}
