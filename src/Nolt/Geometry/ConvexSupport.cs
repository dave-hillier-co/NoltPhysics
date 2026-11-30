// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Collections.Generic;

namespace Nolt;

// Not in the source: C++ calls GetSupportingFace on a template parameter and checks it when the template is
// instantiated; C# needs the member declared on an interface. Implemented by the convex objects in this file
// that have GetSupportingFace (TriangleConvexSupport, PolygonConvexSupport) and by any other convex object
// that has one, with the same signature and constraint.
public interface ISupportingFace
{
	void GetSupportingFace<VERTEX_ARRAY>(Vec3Arg inDirection, ref VERTEX_ARRAY outVertices)
		where VERTEX_ARRAY : IList<Vec3>, allows ref struct;
}

/// <summary>
/// Helper functions to get the support point for a convex object
/// Structure that transforms a convex object (supports only uniform scaling)
/// </summary>
// Deviation: a ref struct so that it can hold a ConvexObject that is itself a ref struct (the ISupport
// contract allows ref struct). C++ holds a const reference; C# cannot hold a ref field of a type that may be a
// ref struct, so the field holds a copy, which is equivalent because the object is const for the wrapper's lifetime.
public ref struct TransformedConvexObject<ConvexObject> : ISupport
	where ConvexObject : ISupport, allows ref struct
{
	/// <summary>
	/// Create transformed convex object.
	/// </summary>
	public TransformedConvexObject(Mat44Arg inTransform, in ConvexObject inObject)
	{
		mTransform = inTransform;
		// Port: the source's Multiply3x3Transposed transposes the matrix on every call and clang hoists that out of the GJK loop;
		// RyuJIT does not hoist the shuffles, so the transpose is done once here. Same values, same operations.
		mTransformTransposed3x3 = inTransform.Transposed3x3();
		mObject = inObject;
	}

	/// <summary>
	/// Calculate the support vector for this convex shape.
	/// </summary>
	public readonly Vec3 GetSupport(Vec3Arg inDirection)
	{
		// Port: the object's support is evaluated into a local first so the matrix columns are read after the call rather than
		// held in registers across it (the source's expression evaluates the matrix first, which costs spills around the call)
		Vec3 support = mObject.GetSupport(mTransformTransposed3x3.Multiply3x3(inDirection));
		return mTransform * support;
	}

	// GetSupportingFace is declared in TransformedConvexObject_GetSupportingFace below: it needs ConvexObject to
	// implement ISupportingFace, which C# can only require on an extension, not on this member.

	public Mat44 mTransform;
	// Port: mTransform.Transposed3x3(), see the constructor
	public Mat44 mTransformTransposed3x3;
	public ConvexObject mObject;
}

// Not in the source: holds TransformedConvexObject::GetSupportingFace as an extension member, because it calls
// GetSupportingFace on ConvexObject and the wrapped objects passed to TransformedConvexObject (ConvexShape.Support,
// AddConvexRadius) do not have one. C++ only checks this when the member is instantiated; the extension's
// constraint is the C# equivalent. Callers write transformed.GetSupportingFace(direction, ref vertices) as in C++.
public static class TransformedConvexObject_GetSupportingFace
{
	extension<ConvexObject>(in TransformedConvexObject<ConvexObject> self)
		where ConvexObject : ISupport, ISupportingFace, allows ref struct
	{
		/// <summary>
		/// Get the vertices of the face that faces inDirection the most
		/// </summary>
		public void GetSupportingFace<VERTEX_ARRAY>(Vec3Arg inDirection, ref VERTEX_ARRAY outVertices)
			where VERTEX_ARRAY : IList<Vec3>, allows ref struct
		{
			self.mObject.GetSupportingFace(self.mTransformTransposed3x3.Multiply3x3(inDirection), ref outVertices);

			for (int vIndex = 0; vIndex < outVertices.Count; ++vIndex)
			{
				Vec3 v = outVertices[vIndex];
				outVertices[vIndex] = self.mTransform * v;
			}
		}
	}
}

/// <summary>
/// Structure that adds a convex radius
/// </summary>
// Deviation: a ref struct holding a copy of the object, see TransformedConvexObject.
public ref struct AddConvexRadius<ConvexObject> : ISupport
	where ConvexObject : ISupport, allows ref struct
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

	public ConvexObject mObject;
	public float mRadius;
}

/// <summary>
/// Structure that performs a Minkowski difference A - B
/// </summary>
// Deviation: a ref struct holding copies of the objects, see TransformedConvexObject.
public ref struct MinkowskiDifference<ConvexObjectA, ConvexObjectB> : ISupport
	where ConvexObjectA : ISupport, allows ref struct
	where ConvexObjectB : ISupport, allows ref struct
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

	public ConvexObjectA mObjectA;
	public ConvexObjectB mObjectB;
}

/// <summary>
/// Class that wraps a point so that it can be used with convex collision detection
/// </summary>
public struct PointConvexSupport : ISupport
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
public struct TriangleConvexSupport : ISupport, ISupportingFace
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
	[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 GetSupport(Vec3Arg inDirection)
	{
		// Project vertices on inDirection
		float d1 = mV1.Dot(inDirection);
		float d2 = mV2.Dot(inDirection);
		float d3 = mV3.Dot(inDirection);

		// Return vertex with biggest projection
		// Port: the C++ if/else tree as compare masks and bitwise selects (no data-dependent branch); same choice, including ties and NaN
		Vector128<float> dv1 = Vector128.Create(d1);
		Vector128<float> dv2 = Vector128.Create(d2);
		Vector128<float> d1_bigger = Vector128.GreaterThan(dv1, dv2);
		Vector128<float> v12 = Vector128.ConditionalSelect(d1_bigger, mV1.mValue, mV2.mValue);
		Vector128<float> d12 = Vector128.ConditionalSelect(d1_bigger, dv1, dv2);
		Vector128<float> d12_bigger = Vector128.GreaterThan(d12, Vector128.Create(d3));
		return Vector128.ConditionalSelect(d12_bigger, v12, mV3.mValue);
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

/// <summary>
/// Class that wraps a polygon so that it can used with convex collision detection
/// </summary>
public struct PolygonConvexSupport<VERTEX_ARRAY> : ISupport, ISupportingFace
	where VERTEX_ARRAY : IList<Vec3>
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
		// Port: branch-free compare mask and selects instead of "if (dot > best_dot)", see ConvexHullShape.HullNoConvex
		Vector128<float> support_point = mVertices[0].mValue;
		Vector128<float> best_dot = Vector128.Create(mVertices[0].Dot(inDirection));

		for (int vIndex = 1; vIndex < mVertices.Count; ++vIndex)
		{
			Vec3 v = mVertices[vIndex];
			Vector128<float> dot = Vector128.Create(v.Dot(inDirection));
			Vector128<float> better = Vector128.GreaterThan(dot, best_dot);
			best_dot = Vector128.ConditionalSelect(better, dot, best_dot);
			support_point = Vector128.ConditionalSelect(better, v.mValue, support_point);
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
	// Deviation: C++ holds a const reference to the vertex array; the field holds a copy (a reference copy for
	// List<Vec3>, a value copy for StaticArray), which is equivalent because the array is const for the wrapper's lifetime.
	public VERTEX_ARRAY mVertices;
}
