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
		mMin = Vec3.Replicate(FLT_MAX);
		mMax = Vec3.Replicate(-FLT_MAX);
	}

	public AABox(Vec3Arg min, Vec3Arg max)
	{
		mMin = min;
		mMax = max;
	}

	public AABox(DVec3Arg min, DVec3Arg max)
	{
		mMin = min.ToVec3RoundDown();
		mMax = max.ToVec3RoundUp();
	}

	public AABox(Vec3Arg center, float radius)
	{
		mMin = center - Vec3.Replicate(radius);
		mMax = center + Vec3.Replicate(radius);
	}

	/// <summary>
	/// Create box from 2 points
	/// </summary>
	public static AABox FromTwoPoints(Vec3Arg p1, Vec3Arg p2) => new AABox(Vec3.Min(p1, p2), Vec3.Max(p1, p2));

	/// <summary>
	/// Create box from indexed triangle
	/// </summary>
	public static AABox FromTriangle(VertexList vertices, in IndexedTriangle triangle)
	{
		AABox box = FromTwoPoints(Vec3.LoadFloat3Unsafe(vertices[(int)triangle.mIdx[0]]), Vec3.LoadFloat3Unsafe(vertices[(int)triangle.mIdx[1]]));
		box.Encapsulate(Vec3.LoadFloat3Unsafe(vertices[(int)triangle.mIdx[2]]));
		return box;
	}

	/// <summary>
	/// Get bounding box of size FLT_MAX
	/// </summary>
	// Max half extent of AABox is 0.5 * FLT_MAX so that GetSize() remains finite
	public static AABox Biggest() => new AABox(Vec3.Replicate(-0.5f * FLT_MAX), Vec3.Replicate(0.5f * FLT_MAX));

	/// <summary>
	/// Comparison operators
	/// </summary>
	public static bool operator ==(in AABox lhs, in AABox rhs) => lhs.mMin == rhs.mMin && lhs.mMax == rhs.mMax;

	public static bool operator !=(in AABox lhs, in AABox rhs) => lhs.mMin != rhs.mMin || lhs.mMax != rhs.mMax;

	public override readonly bool Equals(object obj) => obj is AABox other && this == other;

	public override int GetHashCode() => throw new NotSupportedException();

	/// <summary>
	/// Reset the bounding box to an empty bounding box
	/// </summary>
	public void SetEmpty()
	{
		mMin = Vec3.Replicate(FLT_MAX);
		mMax = Vec3.Replicate(-FLT_MAX);
	}

	/// <summary>
	/// Check if the bounding box is valid (max &gt;= min)
	/// </summary>
	public readonly bool IsValid() => mMin.GetX() <= mMax.GetX() && mMin.GetY() <= mMax.GetY() && mMin.GetZ() <= mMax.GetZ();

	/// <summary>
	/// Encapsulate point in bounding box
	/// </summary>
	public void Encapsulate(Vec3Arg pos)
	{
		mMin = Vec3.Min(mMin, pos);
		mMax = Vec3.Max(mMax, pos);
	}

	/// <summary>
	/// Encapsulate bounding box in bounding box
	/// </summary>
	public void Encapsulate(in AABox rhs)
	{
		mMin = Vec3.Min(mMin, rhs.mMin);
		mMax = Vec3.Max(mMax, rhs.mMax);
	}

	/// <summary>
	/// Encapsulate triangle in bounding box
	/// </summary>
	public void Encapsulate(in Triangle rhs)
	{
		Vec3 v = Vec3.LoadFloat3Unsafe(rhs.mV[0]);
		Encapsulate(v);
		v = Vec3.LoadFloat3Unsafe(rhs.mV[1]);
		Encapsulate(v);
		v = Vec3.LoadFloat3Unsafe(rhs.mV[2]);
		Encapsulate(v);
	}

	/// <summary>
	/// Encapsulate triangle in bounding box
	/// </summary>
	public void Encapsulate(VertexList vertices, in IndexedTriangle triangle)
	{
		foreach (uint32 idx in triangle.mIdx)
			Encapsulate(Vec3.LoadFloat3Unsafe(vertices[(int)idx]));
	}

	/// <summary>
	/// Intersect this bounding box with inOther, returns the intersection
	/// </summary>
	public readonly AABox Intersect(in AABox other) => new AABox(Vec3.Max(mMin, other.mMin), Vec3.Min(mMax, other.mMax));

	/// <summary>
	/// Make sure that each edge of the bounding box has a minimal length
	/// </summary>
	public void EnsureMinimalEdgeLength(float minEdgeLength)
	{
		Vec3 minLength = Vec3.Replicate(minEdgeLength);
		mMax = Vec3.Select(mMax, mMin + minLength, Vec3.Less(mMax - mMin, minLength));
	}

	/// <summary>
	/// Widen the box on both sides by inVector
	/// </summary>
	public void ExpandBy(Vec3Arg vector)
	{
		mMin -= vector;
		mMax += vector;
	}

	/// <summary>
	/// Get center of bounding box
	/// </summary>
	public readonly Vec3 GetCenter() => 0.5f * (mMin + mMax);

	/// <summary>
	/// Get extent of bounding box (half of the size)
	/// </summary>
	public readonly Vec3 GetExtent() => 0.5f * (mMax - mMin);

	/// <summary>
	/// Get size of bounding box
	/// </summary>
	public readonly Vec3 GetSize() => mMax - mMin;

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
	public readonly bool Contains(in AABox other) => UVec4.And(Vec3.LessOrEqual(mMin, other.mMin), Vec3.GreaterOrEqual(mMax, other.mMax)).TestAllXYZTrue();

	/// <summary>
	/// Check if this box contains a point
	/// </summary>
	public readonly bool Contains(Vec3Arg other) => UVec4.And(Vec3.LessOrEqual(mMin, other), Vec3.GreaterOrEqual(mMax, other)).TestAllXYZTrue();

	/// <summary>
	/// Check if this box contains a point
	/// </summary>
	public readonly bool Contains(DVec3Arg other) => Contains((Vec3)other);

	/// <summary>
	/// Check if this box overlaps with another box
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)] // Perf: JPH_INLINE-sized, a call in the per-triangle early out of the mesh and height field visitors
	public readonly bool Overlaps(in AABox other) => !UVec4.Or(Vec3.Greater(mMin, other.mMax), Vec3.Less(mMax, other.mMin)).TestAnyXYZTrue();

	/// <summary>
	/// Check if this box overlaps with a plane
	/// </summary>
	public readonly bool Overlaps(in Plane plane)
	{
		Vec3 normal = plane.GetNormal();
		float distNormal = plane.SignedDistance(GetSupport(normal));
		float distMinNormal = plane.SignedDistance(GetSupport(-normal));
		return distNormal * distMinNormal <= 0.0f; // If both support points are on the same side of the plane we don't overlap
	}

	/// <summary>
	/// Translate bounding box
	/// </summary>
	public void Translate(Vec3Arg translation)
	{
		mMin += translation;
		mMax += translation;
	}

	/// <summary>
	/// Translate bounding box
	/// </summary>
	public void Translate(DVec3Arg translation)
	{
		mMin = (new DVec3(mMin) + translation).ToVec3RoundDown();
		mMax = (new DVec3(mMax) + translation).ToVec3RoundUp();
	}

	/// <summary>
	/// Transform bounding box
	/// </summary>
	[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
	public readonly AABox Transformed(Mat44Arg matrix)
	{
		// Start with the translation of the matrix
		Vec3 newMin, newMax;
		newMin = newMax = matrix.GetTranslation();

		// Now find the extreme points by considering the product of the min and max with each column of inMatrix
		// Port: the loop is unrolled by hand (the compiler spilled mMin and mMax to the stack to index them), same operations in the same order
		{
			Vec3 col = matrix.GetColumn3(0);
			Vec3 a = col * mMin.GetX();
			Vec3 b = col * mMax.GetX();
			newMin += Vec3.Min(a, b);
			newMax += Vec3.Max(a, b);
		}
		{
			Vec3 col = matrix.GetColumn3(1);
			Vec3 a = col * mMin.GetY();
			Vec3 b = col * mMax.GetY();
			newMin += Vec3.Min(a, b);
			newMax += Vec3.Max(a, b);
		}
		{
			Vec3 col = matrix.GetColumn3(2);
			Vec3 a = col * mMin.GetZ();
			Vec3 b = col * mMax.GetZ();
			newMin += Vec3.Min(a, b);
			newMax += Vec3.Max(a, b);
		}

		// Return the new bounding box
		return new AABox(newMin, newMax);
	}

	/// <summary>
	/// Transform bounding box
	/// </summary>
	public readonly AABox Transformed(DMat44Arg matrix)
	{
		AABox transformed = Transformed(matrix.GetRotation());
		transformed.Translate(matrix.GetTranslation());
		return transformed;
	}

	/// <summary>
	/// Scale this bounding box, can handle non-uniform and negative scaling
	/// </summary>
	public readonly AABox Scaled(Vec3Arg scale) => AABox.FromTwoPoints(mMin * scale, mMax * scale);

	/// <summary>
	/// Calculate the support vector for this convex shape.
	/// </summary>
	public readonly Vec3 GetSupport(Vec3Arg direction) => Vec3.Select(mMax, mMin, Vec3.Less(direction, Vec3.Zero()));

	/// <summary>
	/// Get the vertices of the face that faces inDirection the most
	/// </summary>
	public readonly void GetSupportingFace<VERTEX_ARRAY>(Vec3Arg direction, ref VERTEX_ARRAY vertices) where VERTEX_ARRAY : IList<Vec3>, allows ref struct
	{
		while (vertices.Count > 4)
			vertices.RemoveAt(vertices.Count - 1);
		while (vertices.Count < 4)
			vertices.Add(default);

		int axis = direction.Abs().GetHighestComponentIndex();
		if (direction[(uint)axis] < 0.0f)
		{
			switch (axis)
			{
			case 0:
				vertices[0] = new Vec3(mMax.GetX(), mMin.GetY(), mMin.GetZ());
				vertices[1] = new Vec3(mMax.GetX(), mMax.GetY(), mMin.GetZ());
				vertices[2] = new Vec3(mMax.GetX(), mMax.GetY(), mMax.GetZ());
				vertices[3] = new Vec3(mMax.GetX(), mMin.GetY(), mMax.GetZ());
				break;

			case 1:
				vertices[0] = new Vec3(mMin.GetX(), mMax.GetY(), mMin.GetZ());
				vertices[1] = new Vec3(mMin.GetX(), mMax.GetY(), mMax.GetZ());
				vertices[2] = new Vec3(mMax.GetX(), mMax.GetY(), mMax.GetZ());
				vertices[3] = new Vec3(mMax.GetX(), mMax.GetY(), mMin.GetZ());
				break;

			case 2:
				vertices[0] = new Vec3(mMin.GetX(), mMin.GetY(), mMax.GetZ());
				vertices[1] = new Vec3(mMax.GetX(), mMin.GetY(), mMax.GetZ());
				vertices[2] = new Vec3(mMax.GetX(), mMax.GetY(), mMax.GetZ());
				vertices[3] = new Vec3(mMin.GetX(), mMax.GetY(), mMax.GetZ());
				break;
			}
		}
		else
		{
			switch (axis)
			{
			case 0:
				vertices[0] = new Vec3(mMin.GetX(), mMin.GetY(), mMin.GetZ());
				vertices[1] = new Vec3(mMin.GetX(), mMin.GetY(), mMax.GetZ());
				vertices[2] = new Vec3(mMin.GetX(), mMax.GetY(), mMax.GetZ());
				vertices[3] = new Vec3(mMin.GetX(), mMax.GetY(), mMin.GetZ());
				break;

			case 1:
				vertices[0] = new Vec3(mMin.GetX(), mMin.GetY(), mMin.GetZ());
				vertices[1] = new Vec3(mMax.GetX(), mMin.GetY(), mMin.GetZ());
				vertices[2] = new Vec3(mMax.GetX(), mMin.GetY(), mMax.GetZ());
				vertices[3] = new Vec3(mMin.GetX(), mMin.GetY(), mMax.GetZ());
				break;

			case 2:
				vertices[0] = new Vec3(mMin.GetX(), mMin.GetY(), mMin.GetZ());
				vertices[1] = new Vec3(mMin.GetX(), mMax.GetY(), mMin.GetZ());
				vertices[2] = new Vec3(mMax.GetX(), mMax.GetY(), mMin.GetZ());
				vertices[3] = new Vec3(mMax.GetX(), mMin.GetY(), mMin.GetZ());
				break;
			}
		}
	}

	/// <summary>
	/// Get the closest point on or in this box to inPoint
	/// </summary>
	public readonly Vec3 GetClosestPoint(Vec3Arg point) => Vec3.Min(Vec3.Max(point, mMin), mMax);

	/// <summary>
	/// Get the squared distance between inPoint and this box (will be 0 if in Point is inside the box)
	/// </summary>
	public readonly float GetSqDistanceTo(Vec3Arg point) => (GetClosestPoint(point) - point).LengthSq();

	/// <summary>
	/// Bounding box min and max
	/// </summary>
	public Vec3 mMin;
	public Vec3 mMax;
}
