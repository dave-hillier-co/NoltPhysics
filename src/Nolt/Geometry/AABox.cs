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
		Min = Vec3.Replicate(FLT_MAX);
		Max = Vec3.Replicate(-FLT_MAX);
	}

	public AABox(Vec3 min, Vec3 max)
	{
		Min = min;
		Max = max;
	}

	public AABox(DVec3 min, DVec3 max)
	{
		Min = min.ToVec3RoundDown();
		Max = max.ToVec3RoundUp();
	}

	public AABox(Vec3 center, float radius)
	{
		Min = center - Vec3.Replicate(radius);
		Max = center + Vec3.Replicate(radius);
	}

	/// <summary>
	/// Create box from 2 points
	/// </summary>
	public static AABox FromTwoPoints(Vec3 p1, Vec3 p2) => new AABox(Vec3.Min(p1, p2), Vec3.Max(p1, p2));

	/// <summary>
	/// Create box from indexed triangle
	/// </summary>
	public static AABox FromTriangle(VertexList vertices, in IndexedTriangle triangle)
	{
		AABox box = FromTwoPoints(Vec3.LoadFloat3Unsafe(vertices[(int)triangle.Idx[0]]), Vec3.LoadFloat3Unsafe(vertices[(int)triangle.Idx[1]]));
		box.Encapsulate(Vec3.LoadFloat3Unsafe(vertices[(int)triangle.Idx[2]]));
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
	public static bool operator ==(in AABox lhs, in AABox rhs) => lhs.Min == rhs.Min && lhs.Max == rhs.Max;

	public static bool operator !=(in AABox lhs, in AABox rhs) => lhs.Min != rhs.Min || lhs.Max != rhs.Max;

	public override readonly bool Equals(object obj) => obj is AABox other && this == other;

	public override int GetHashCode() => throw new NotSupportedException();

	/// <summary>
	/// Reset the bounding box to an empty bounding box
	/// </summary>
	public void SetEmpty()
	{
		Min = Vec3.Replicate(FLT_MAX);
		Max = Vec3.Replicate(-FLT_MAX);
	}

	/// <summary>
	/// Check if the bounding box is valid (max &gt;= min)
	/// </summary>
	public readonly bool IsValid() => Min.GetX() <= Max.GetX() && Min.GetY() <= Max.GetY() && Min.GetZ() <= Max.GetZ();

	/// <summary>
	/// Encapsulate point in bounding box
	/// </summary>
	public void Encapsulate(Vec3 pos)
	{
		Min = Vec3.Min(Min, pos);
		Max = Vec3.Max(Max, pos);
	}

	/// <summary>
	/// Encapsulate bounding box in bounding box
	/// </summary>
	public void Encapsulate(in AABox rhs)
	{
		Min = Vec3.Min(Min, rhs.Min);
		Max = Vec3.Max(Max, rhs.Max);
	}

	/// <summary>
	/// Encapsulate triangle in bounding box
	/// </summary>
	public void Encapsulate(in Triangle rhs)
	{
		Vec3 v = Vec3.LoadFloat3Unsafe(rhs.V[0]);
		Encapsulate(v);
		v = Vec3.LoadFloat3Unsafe(rhs.V[1]);
		Encapsulate(v);
		v = Vec3.LoadFloat3Unsafe(rhs.V[2]);
		Encapsulate(v);
	}

	/// <summary>
	/// Encapsulate triangle in bounding box
	/// </summary>
	public void Encapsulate(VertexList vertices, in IndexedTriangle triangle)
	{
		foreach (uint idx in triangle.Idx)
			Encapsulate(Vec3.LoadFloat3Unsafe(vertices[(int)idx]));
	}

	/// <summary>
	/// Intersect this bounding box with inOther, returns the intersection
	/// </summary>
	public readonly AABox Intersect(in AABox other) => new AABox(Vec3.Max(Min, other.Min), Vec3.Min(Max, other.Max));

	/// <summary>
	/// Make sure that each edge of the bounding box has a minimal length
	/// </summary>
	public void EnsureMinimalEdgeLength(float minEdgeLength)
	{
		Vec3 minLength = Vec3.Replicate(minEdgeLength);
		Max = Vec3.Select(Max, Min + minLength, Vec3.Less(Max - Min, minLength));
	}

	/// <summary>
	/// Widen the box on both sides by inVector
	/// </summary>
	public void ExpandBy(Vec3 vector)
	{
		Min -= vector;
		Max += vector;
	}

	/// <summary>
	/// Get center of bounding box
	/// </summary>
	public readonly Vec3 GetCenter() => 0.5f * (Min + Max);

	/// <summary>
	/// Get extent of bounding box (half of the size)
	/// </summary>
	public readonly Vec3 GetExtent() => 0.5f * (Max - Min);

	/// <summary>
	/// Get size of bounding box
	/// </summary>
	public readonly Vec3 GetSize() => Max - Min;

	/// <summary>
	/// Get surface area of bounding box
	/// </summary>
	public readonly float GetSurfaceArea()
	{
		Vec3 extent = Max - Min;
		return 2.0f * (extent.GetX() * extent.GetY() + extent.GetX() * extent.GetZ() + extent.GetY() * extent.GetZ());
	}

	/// <summary>
	/// Get volume of bounding box
	/// </summary>
	public readonly float GetVolume()
	{
		Vec3 extent = Max - Min;
		return extent.GetX() * extent.GetY() * extent.GetZ();
	}

	/// <summary>
	/// Check if this box contains another box
	/// </summary>
	public readonly bool Contains(in AABox other) => UVec4.And(Vec3.LessOrEqual(Min, other.Min), Vec3.GreaterOrEqual(Max, other.Max)).TestAllXYZTrue();

	/// <summary>
	/// Check if this box contains a point
	/// </summary>
	public readonly bool Contains(Vec3 other) => UVec4.And(Vec3.LessOrEqual(Min, other), Vec3.GreaterOrEqual(Max, other)).TestAllXYZTrue();

	/// <summary>
	/// Check if this box contains a point
	/// </summary>
	public readonly bool Contains(DVec3 other) => Contains((Vec3)other);

	/// <summary>
	/// Check if this box overlaps with another box
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)] // Perf: JPH_INLINE-sized, a call in the per-triangle early out of the mesh and height field visitors
	public readonly bool Overlaps(in AABox other) => !UVec4.Or(Vec3.Greater(Min, other.Max), Vec3.Less(Max, other.Min)).TestAnyXYZTrue();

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
	public void Translate(Vec3 translation)
	{
		Min += translation;
		Max += translation;
	}

	/// <summary>
	/// Translate bounding box
	/// </summary>
	public void Translate(DVec3 translation)
	{
		Min = (new DVec3(Min) + translation).ToVec3RoundDown();
		Max = (new DVec3(Max) + translation).ToVec3RoundUp();
	}

	/// <summary>
	/// Transform bounding box
	/// </summary>
	[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
	public readonly AABox Transformed(Mat44 matrix)
	{
		// Start with the translation of the matrix
		Vec3 newMin, newMax;
		newMin = newMax = matrix.GetTranslation();

		// Now find the extreme points by considering the product of the min and max with each column of inMatrix
		// Port: the loop is unrolled by hand (the compiler spilled mMin and mMax to the stack to index them), same operations in the same order
		{
			Vec3 col = matrix.GetColumn3(0);
			Vec3 a = col * Min.GetX();
			Vec3 b = col * Max.GetX();
			newMin += Vec3.Min(a, b);
			newMax += Vec3.Max(a, b);
		}
		{
			Vec3 col = matrix.GetColumn3(1);
			Vec3 a = col * Min.GetY();
			Vec3 b = col * Max.GetY();
			newMin += Vec3.Min(a, b);
			newMax += Vec3.Max(a, b);
		}
		{
			Vec3 col = matrix.GetColumn3(2);
			Vec3 a = col * Min.GetZ();
			Vec3 b = col * Max.GetZ();
			newMin += Vec3.Min(a, b);
			newMax += Vec3.Max(a, b);
		}

		// Return the new bounding box
		return new AABox(newMin, newMax);
	}

	/// <summary>
	/// Transform bounding box
	/// </summary>
	public readonly AABox Transformed(DMat44 matrix)
	{
		AABox transformed = Transformed(matrix.GetRotation());
		transformed.Translate(matrix.GetTranslation());
		return transformed;
	}

	/// <summary>
	/// Scale this bounding box, can handle non-uniform and negative scaling
	/// </summary>
	public readonly AABox Scaled(Vec3 scale) => AABox.FromTwoPoints(Min * scale, Max * scale);

	/// <summary>
	/// Calculate the support vector for this convex shape.
	/// </summary>
	public readonly Vec3 GetSupport(Vec3 direction) => Vec3.Select(Max, Min, Vec3.Less(direction, Vec3.Zero()));

	/// <summary>
	/// Get the vertices of the face that faces inDirection the most
	/// </summary>
	public readonly void GetSupportingFace<VERTEX_ARRAY>(Vec3 direction, ref VERTEX_ARRAY vertices) where VERTEX_ARRAY : IList<Vec3>, allows ref struct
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
				vertices[0] = new Vec3(Max.GetX(), Min.GetY(), Min.GetZ());
				vertices[1] = new Vec3(Max.GetX(), Max.GetY(), Min.GetZ());
				vertices[2] = new Vec3(Max.GetX(), Max.GetY(), Max.GetZ());
				vertices[3] = new Vec3(Max.GetX(), Min.GetY(), Max.GetZ());
				break;

			case 1:
				vertices[0] = new Vec3(Min.GetX(), Max.GetY(), Min.GetZ());
				vertices[1] = new Vec3(Min.GetX(), Max.GetY(), Max.GetZ());
				vertices[2] = new Vec3(Max.GetX(), Max.GetY(), Max.GetZ());
				vertices[3] = new Vec3(Max.GetX(), Max.GetY(), Min.GetZ());
				break;

			case 2:
				vertices[0] = new Vec3(Min.GetX(), Min.GetY(), Max.GetZ());
				vertices[1] = new Vec3(Max.GetX(), Min.GetY(), Max.GetZ());
				vertices[2] = new Vec3(Max.GetX(), Max.GetY(), Max.GetZ());
				vertices[3] = new Vec3(Min.GetX(), Max.GetY(), Max.GetZ());
				break;
			}
		}
		else
		{
			switch (axis)
			{
			case 0:
				vertices[0] = new Vec3(Min.GetX(), Min.GetY(), Min.GetZ());
				vertices[1] = new Vec3(Min.GetX(), Min.GetY(), Max.GetZ());
				vertices[2] = new Vec3(Min.GetX(), Max.GetY(), Max.GetZ());
				vertices[3] = new Vec3(Min.GetX(), Max.GetY(), Min.GetZ());
				break;

			case 1:
				vertices[0] = new Vec3(Min.GetX(), Min.GetY(), Min.GetZ());
				vertices[1] = new Vec3(Max.GetX(), Min.GetY(), Min.GetZ());
				vertices[2] = new Vec3(Max.GetX(), Min.GetY(), Max.GetZ());
				vertices[3] = new Vec3(Min.GetX(), Min.GetY(), Max.GetZ());
				break;

			case 2:
				vertices[0] = new Vec3(Min.GetX(), Min.GetY(), Min.GetZ());
				vertices[1] = new Vec3(Min.GetX(), Max.GetY(), Min.GetZ());
				vertices[2] = new Vec3(Max.GetX(), Max.GetY(), Min.GetZ());
				vertices[3] = new Vec3(Max.GetX(), Min.GetY(), Min.GetZ());
				break;
			}
		}
	}

	/// <summary>
	/// Get the closest point on or in this box to inPoint
	/// </summary>
	public readonly Vec3 GetClosestPoint(Vec3 point) => Vec3.Min(Vec3.Max(point, Min), Max);

	/// <summary>
	/// Get the squared distance between inPoint and this box (will be 0 if in Point is inside the box)
	/// </summary>
	public readonly float GetSqDistanceTo(Vec3 point) => (GetClosestPoint(point) - point).LengthSq();

	/// <summary>
	/// Bounding box min and max
	/// </summary>
	public Vec3 Min;
	public Vec3 Max;
}
