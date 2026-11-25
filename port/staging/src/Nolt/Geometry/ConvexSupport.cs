// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// PORT-TODO(template): ConvexObject has no contract in the brief; GetSupport and GetSupportingFace are called on it
/// <summary>
/// Helper functions to get the support point for a convex object
/// Structure that transforms a convex object (supports only uniform scaling)
/// </summary>
public struct TransformedConvexObject<ConvexObject>
{
	/// <summary>
	/// Create transformed convex object.
	/// </summary>
	public TransformedConvexObject(Mat44Arg inTransform, in ConvexObject inObject)
	{
		mTransform = inTransform;
		mObject = inObject;
	}

	/// <summary>
	/// Calculate the support vector for this convex shape.
	/// </summary>
	public readonly Vec3 GetSupport(Vec3Arg inDirection)
	{
		return mTransform * mObject.GetSupport(mTransform.Multiply3x3Transposed(inDirection));
	}

	/// <summary>
	/// Get the vertices of the face that faces inDirection the most
	/// </summary>
	public readonly void GetSupportingFace<VERTEX_ARRAY>(Vec3Arg inDirection, ref VERTEX_ARRAY outVertices)
		where VERTEX_ARRAY : IList<Vec3>, allows ref struct
	{
		mObject.GetSupportingFace(mTransform.Multiply3x3Transposed(inDirection), outVertices);

		for (int vIndex = 0; vIndex < outVertices.Count; ++vIndex)
		{
			Vec3 v = outVertices[vIndex];
			outVertices[vIndex] = mTransform * v;
		}
	}

	public Mat44 mTransform;
	// PORT-TODO(type): reference member of a struct; the C# field holds a value copy of ConvexObject
	public ConvexObject mObject;
}

// PORT-TODO(template): ConvexObject has no contract in the brief; GetSupport is called on it
/// <summary>
/// Structure that adds a convex radius
/// </summary>
public struct AddConvexRadius<ConvexObject>
{
	public AddConvexRadius(in ConvexObject inObject, float inRadius)
	{
		mObject = inObject;
		mRadius = inRadius;
	}

	/// <summary>
	/// Calculate the support vector for this convex shape.
	/// </summary>
	public readonly Vec3 GetSupport(Vec3Arg inDirection)
	{
		float length = inDirection.Length();
		return length > 0.0f ? mObject.GetSupport(inDirection) + (mRadius / length) * inDirection : mObject.GetSupport(inDirection);
	}

	// PORT-TODO(type): reference member of a struct; the C# field holds a value copy of ConvexObject
	public ConvexObject mObject;
	public float mRadius;
}

// PORT-TODO(template): ConvexObjectA and ConvexObjectB have no contract in the brief; GetSupport is called on both
/// <summary>
/// Structure that performs a Minkowski difference A - B
/// </summary>
public struct MinkowskiDifference<ConvexObjectA, ConvexObjectB>
{
	public MinkowskiDifference(in ConvexObjectA inObjectA, in ConvexObjectB inObjectB)
	{
		mObjectA = inObjectA;
		mObjectB = inObjectB;
	}

	/// <summary>
	/// Calculate the support vector for this convex shape.
	/// </summary>
	public readonly Vec3 GetSupport(Vec3Arg inDirection)
	{
		return mObjectA.GetSupport(inDirection) - mObjectB.GetSupport(-inDirection);
	}

	// PORT-TODO(type): reference member of a struct; the C# field holds a value copy of ConvexObjectA
	public ConvexObjectA mObjectA;
	// PORT-TODO(type): reference member of a struct; the C# field holds a value copy of ConvexObjectB
	public ConvexObjectB mObjectB;
}

/// <summary>
/// Class that wraps a point so that it can be used with convex collision detection
/// </summary>
public struct PointConvexSupport
{
	/// <summary>
	/// Calculate the support vector for this convex shape.
	/// </summary>
	public readonly Vec3 GetSupport(Vec3Arg inDirection)
	{
		return mPoint;
	}

	public Vec3 mPoint;
}

/// <summary>
/// Class that wraps a triangle so that it can used with convex collision detection
/// </summary>
public struct TriangleConvexSupport
{
	/// <summary>
	/// Constructor
	/// </summary>
	public TriangleConvexSupport(Vec3Arg inV1, Vec3Arg inV2, Vec3Arg inV3)
	{
		mV1 = inV1;
		mV2 = inV2;
		mV3 = inV3;
	}

	/// <summary>
	/// Calculate the support vector for this convex shape.
	/// </summary>
	public readonly Vec3 GetSupport(Vec3Arg inDirection)
	{
		// Project vertices on inDirection
		float d1 = mV1.Dot(inDirection);
		float d2 = mV2.Dot(inDirection);
		float d3 = mV3.Dot(inDirection);

		// Return vertex with biggest projection
		if (d1 > d2)
		{
			if (d1 > d3)
				return mV1;
			else
				return mV3;
		}
		else
		{
			if (d2 > d3)
				return mV2;
			else
				return mV3;
		}
	}

	/// <summary>
	/// Get the vertices of the face that faces inDirection the most
	/// </summary>
	public readonly void GetSupportingFace<VERTEX_ARRAY>(Vec3Arg inDirection, ref VERTEX_ARRAY outVertices)
		where VERTEX_ARRAY : IList<Vec3>, allows ref struct
	{
		outVertices.Add(mV1);
		outVertices.Add(mV2);
		outVertices.Add(mV3);
	}

	/// <summary>
	/// The three vertices of the triangle
	/// </summary>
	public Vec3 mV1;
	public Vec3 mV2;
	public Vec3 mV3;
}

// PORT-TODO(template): VERTEX_ARRAY has no contract in the brief for the class; indexer, Count, iteration and foreach are used on it
/// <summary>
/// Class that wraps a polygon so that it can used with convex collision detection
/// </summary>
public struct PolygonConvexSupport<VERTEX_ARRAY>
{
	/// <summary>
	/// Constructor
	/// </summary>
	public PolygonConvexSupport(in VERTEX_ARRAY inVertices)
	{
		mVertices = inVertices;
	}

	/// <summary>
	/// Calculate the support vector for this convex shape.
	/// </summary>
	public readonly Vec3 GetSupport(Vec3Arg inDirection)
	{
		Vec3 support_point = mVertices[0];
		float best_dot = mVertices[0].Dot(inDirection);

		// PORT-TODO(type): iterator loop over VERTEX_ARRAY; the brief gives no iterator form, so this is an index loop from 1 to Count
		for (int vIndex = 1; vIndex < mVertices.Count; ++vIndex)
		{
			Vec3 v = mVertices[vIndex];
			float dot = v.Dot(inDirection);
			if (dot > best_dot)
			{
				best_dot = dot;
				support_point = v;
			}
		}

		return support_point;
	}

	/// <summary>
	/// Get the vertices of the face that faces inDirection the most
	/// </summary>
	public readonly void GetSupportingFace<VERTEX_ARRAY_ARG>(Vec3Arg inDirection, ref VERTEX_ARRAY_ARG outVertices)
		where VERTEX_ARRAY_ARG : IList<Vec3>, allows ref struct
	{
		foreach (Vec3 v in mVertices)
			outVertices.Add(v);
	}

	/// <summary>
	/// The vertices of the polygon
	/// </summary>
	// PORT-TODO(type): reference member of a struct; the C# field holds a value copy of VERTEX_ARRAY
	public VERTEX_ARRAY mVertices;
}
