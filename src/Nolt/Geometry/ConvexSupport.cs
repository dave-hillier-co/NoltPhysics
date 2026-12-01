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
	void GetSupportingFace<VERTEX_ARRAY>(Vec3 direction, ref VERTEX_ARRAY vertices)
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
	public TransformedConvexObject(Mat44 transform, in ConvexObject inObject)
	{
		Transform = transform;
		// Port: the source's Multiply3x3Transposed transposes the matrix on every call and clang hoists that out of the GJK loop;
		// RyuJIT does not hoist the shuffles, so the transpose is done once here. Same values, same operations.
		TransformTransposed3x3 = transform.Transposed3x3();
		Object = inObject;
	}

	/// <summary>
	/// Calculate the support vector for this convex shape.
	/// </summary>
	public readonly Vec3 GetSupport(Vec3 direction)
	{
		// Port: the object's support is evaluated into a local first so the matrix columns are read after the call rather than
		// held in registers across it (the source's expression evaluates the matrix first, which costs spills around the call)
		Vec3 support = Object.GetSupport(TransformTransposed3x3.Multiply3x3(direction));
		return Transform * support;
	}

	// GetSupportingFace is declared in TransformedConvexObject_GetSupportingFace below: it needs ConvexObject to
	// implement ISupportingFace, which C# can only require on an extension, not on this member.

	public Mat44 Transform;
	// Port: Transform.Transposed3x3(), see the constructor
	public Mat44 TransformTransposed3x3;
	public ConvexObject Object;
}

// Not in the source: holds TransformedConvexObject.GetSupportingFace as an extension member, because it calls
// GetSupportingFace on ConvexObject and the wrapped objects passed to TransformedConvexObject (ConvexShape.Support,
// AddConvexRadius) do not have one. C++ only checks this when the member is instantiated; the extension's
// constraint is the C# equivalent. Callers write transformed.GetSupportingFace(direction, ref vertices) as in C++.
public static class TransformedConvexObject_GetSupportingFace
{
	extension<ConvexObject>(in TransformedConvexObject<ConvexObject> self)
		where ConvexObject : ISupport, ISupportingFace, allows ref struct
	{
		/// <summary>
		/// Get the vertices of the face that faces direction the most
		/// </summary>
		public void GetSupportingFace<VERTEX_ARRAY>(Vec3 direction, ref VERTEX_ARRAY vertices)
			where VERTEX_ARRAY : IList<Vec3>, allows ref struct
		{
			self.Object.GetSupportingFace(self.TransformTransposed3x3.Multiply3x3(direction), ref vertices);

			for (int vIndex = 0; vIndex < vertices.Count; ++vIndex)
			{
				Vec3 v = vertices[vIndex];
				vertices[vIndex] = self.Transform * v;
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
	public AddConvexRadius(in ConvexObject inObject, float radius)
	{
		Object = inObject;
		Radius = radius;
	}

	/// <summary>
	/// Calculate the support vector for this convex shape.
	/// </summary>
	public readonly Vec3 GetSupport(Vec3 direction)
	{
		float length = direction.Length();
		return length > 0.0f ? Object.GetSupport(direction) + (Radius / length) * direction : Object.GetSupport(direction);
	}

	public ConvexObject Object;
	public float Radius;
}

/// <summary>
/// Structure that performs a Minkowski difference A - B
/// </summary>
// Deviation: a ref struct holding copies of the objects, see TransformedConvexObject.
public ref struct MinkowskiDifference<ConvexObjectA, ConvexObjectB> : ISupport
	where ConvexObjectA : ISupport, allows ref struct
	where ConvexObjectB : ISupport, allows ref struct
{
	public MinkowskiDifference(in ConvexObjectA objectA, in ConvexObjectB objectB)
	{
		ObjectA = objectA;
		ObjectB = objectB;
	}

	/// <summary>
	/// Calculate the support vector for this convex shape.
	/// </summary>
	public readonly Vec3 GetSupport(Vec3 direction) => ObjectA.GetSupport(direction) - ObjectB.GetSupport(-direction);

	public ConvexObjectA ObjectA;
	public ConvexObjectB ObjectB;
}

/// <summary>
/// Class that wraps a point so that it can be used with convex collision detection
/// </summary>
public struct PointConvexSupport : ISupport
{
	/// <summary>
	/// Calculate the support vector for this convex shape.
	/// </summary>
	public readonly Vec3 GetSupport(Vec3 direction) => Point;

	public Vec3 Point;
}

/// <summary>
/// Class that wraps a triangle so that it can used with convex collision detection
/// </summary>
public struct TriangleConvexSupport : ISupport, ISupportingFace
{
	/// <summary>
	/// Constructor
	/// </summary>
	public TriangleConvexSupport(Vec3 v1, Vec3 v2, Vec3 v3)
	{
		V1 = v1;
		V2 = v2;
		V3 = v3;
	}

	/// <summary>
	/// Calculate the support vector for this convex shape.
	/// </summary>
	[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 GetSupport(Vec3 direction)
	{
		// Project vertices on direction
		float d1 = V1.Dot(direction);
		float d2 = V2.Dot(direction);
		float d3 = V3.Dot(direction);

		// Return vertex with biggest projection
		// Port: the C++ if/else tree as compare masks and bitwise selects (no data-dependent branch); same choice, including ties and NaN
		Vector128<float> dv1 = Vector128.Create(d1);
		Vector128<float> dv2 = Vector128.Create(d2);
		Vector128<float> d1Bigger = Vector128.GreaterThan(dv1, dv2);
		Vector128<float> v12 = Vector128.ConditionalSelect(d1Bigger, V1.Value, V2.Value);
		Vector128<float> d12 = Vector128.ConditionalSelect(d1Bigger, dv1, dv2);
		Vector128<float> d12Bigger = Vector128.GreaterThan(d12, Vector128.Create(d3));
		return Vector128.ConditionalSelect(d12Bigger, v12, V3.Value);
	}

	/// <summary>
	/// Get the vertices of the face that faces direction the most
	/// </summary>
	public readonly void GetSupportingFace<VERTEX_ARRAY>(Vec3 direction, ref VERTEX_ARRAY vertices)
		where VERTEX_ARRAY : IList<Vec3>, allows ref struct
	{
		vertices.Add(V1);
		vertices.Add(V2);
		vertices.Add(V3);
	}

	/// <summary>
	/// The three vertices of the triangle
	/// </summary>
	public Vec3 V1;
	public Vec3 V2;
	public Vec3 V3;
}

/// <summary>
/// Class that wraps a polygon so that it can used with convex collision detection
/// </summary>
public ref struct PolygonConvexSupport<VERTEX_ARRAY> : ISupport, ISupportingFace
	where VERTEX_ARRAY : IList<Vec3>
{
	/// <summary>
	/// Constructor
	/// </summary>
	public PolygonConvexSupport(ref readonly VERTEX_ARRAY vertices)
	{
		Vertices = ref vertices;
	}

	/// <summary>
	/// Calculate the support vector for this convex shape.
	/// </summary>
	public readonly Vec3 GetSupport(Vec3 direction)
	{
		// Port: branch-free compare mask and selects instead of "if (dot > best_dot)", see ConvexHullShape.HullNoConvex
		Vector128<float> supportPoint = Vertices[0].Value;
		Vector128<float> bestDot = Vector128.Create(Vertices[0].Dot(direction));

		for (int vIndex = 1; vIndex < Vertices.Count; ++vIndex)
		{
			Vec3 v = Vertices[vIndex];
			Vector128<float> dot = Vector128.Create(v.Dot(direction));
			Vector128<float> better = Vector128.GreaterThan(dot, bestDot);
			bestDot = Vector128.ConditionalSelect(better, dot, bestDot);
			supportPoint = Vector128.ConditionalSelect(better, v.Value, supportPoint);
		}

		return supportPoint;
	}

	/// <summary>
	/// Get the vertices of the face that faces direction the most
	/// </summary>
	public readonly void GetSupportingFace<VERTEX_ARRAY_ARG>(Vec3 direction, ref VERTEX_ARRAY_ARG vertices)
		where VERTEX_ARRAY_ARG : IList<Vec3>, allows ref struct
	{
		foreach (Vec3 v in Vertices)
			vertices.Add(v);
	}

	/// <summary>
	/// The vertices of the polygon
	/// </summary>
	// Port: a reference to the vertex array, as the source's const reference. A copy of a StaticArray of 32 points was 512 bytes,
	// copied again into each wrapper (AddConvexRadius, MinkowskiDifference) that holds this struct by value.
	public readonly ref readonly VERTEX_ARRAY Vertices;
}
