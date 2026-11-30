// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public static partial class JPH
{
	/// <summary>
	/// Clip inPolygonToClip against the positive halfspace of plane defined by inPlaneOrigin and inPlaneNormal.
	/// inPlaneNormal does not need to be normalized.
	/// </summary>
	public static void ClipPolyVsPlane<VERTEX_ARRAY>(ref VERTEX_ARRAY polygonToClip, Vec3Arg planeOrigin, Vec3Arg planeNormal, ref VERTEX_ARRAY clippedPolygon) where VERTEX_ARRAY : IList<Vec3>, allows ref struct
	{
		JPH.Assert(polygonToClip.Count >= 2);
		JPH.Assert(clippedPolygon.Count == 0);

		// Determine state of last point
		Vec3 e1 = polygonToClip[polygonToClip.Count - 1];
		float prevNum = (planeOrigin - e1).Dot(planeNormal);
		bool prevInside = prevNum < 0.0f;

		// Loop through all vertices
		for (int j = 0; j < polygonToClip.Count; ++j)
		{
			// Check if second point is inside
			Vec3Arg e2 = polygonToClip[j];
			float num = (planeOrigin - e2).Dot(planeNormal);
			bool curInside = num < 0.0f;

			// In -> Out or Out -> In: Add point on clipping plane
			if (curInside != prevInside)
			{
				// Solve: (X - inPlaneOrigin) . inPlaneNormal = 0 and X = e1 + t * (e2 - e1) for X
				Vec3 e12 = e2 - e1;
				float denom = e12.Dot(planeNormal);
				if (denom != 0.0f)
					clippedPolygon.Add(e1 + (prevNum / denom) * e12);
				else
					curInside = prevInside; // Edge is parallel to plane, treat point as if it were on the same side as the last point
			}

			// Point inside, add it
			if (curInside)
				clippedPolygon.Add(e2);

			// Update previous state
			prevNum = num;
			prevInside = curInside;
			e1 = e2;
		}
	}

	/// <summary>
	/// Clip polygon versus polygon.
	/// Both polygons are assumed to be in counter clockwise order.
	/// @param inClippingPolygonNormal is used to create planes of all edges in inClippingPolygon against which inPolygonToClip is clipped, inClippingPolygonNormal does not need to be normalized
	/// @param inClippingPolygon is the polygon which inClippedPolygon is clipped against
	/// @param inPolygonToClip is the polygon that is clipped
	/// @param outClippedPolygon will contain clipped polygon when function returns
	/// </summary>
	[SkipLocalsInit]
	public static void ClipPolyVsPoly<VERTEX_ARRAY>(ref VERTEX_ARRAY polygonToClip, ref VERTEX_ARRAY clippingPolygon, Vec3Arg clippingPolygonNormal, ref VERTEX_ARRAY clippedPolygon) where VERTEX_ARRAY : IList<Vec3>, new(), allows ref struct
	{
		JPH.Assert(polygonToClip.Count >= 2);
		JPH.Assert(clippingPolygon.Count >= 3);

		VERTEX_ARRAY tmpVertices0, tmpVertices1; // C# cannot declare an array of a possible ref struct: two locals stand in for tmp_vertices[2]
		// Perf: new VERTEX_ARRAY() in generic code is Activator.CreateInstance and a copy. The source's arrays start empty with
		// their storage uninitialised, and each one is cleared as a target before it is read, so an array type that holds no
		// references is left uninitialised (cost rule for a local the source declares and then fills)
		if (RuntimeHelpers.IsReferenceOrContainsReferences<VERTEX_ARRAY>())
		{
			tmpVertices0 = new VERTEX_ARRAY();
			tmpVertices1 = new VERTEX_ARRAY();
		}
		else
		{
			Unsafe.SkipInit(out tmpVertices0);
			Unsafe.SkipInit(out tmpVertices1);
		}
		int tmpVerticesIdx = 0;

		for (int i = 0; i < clippingPolygon.Count; ++i)
		{
			// Get edge to clip against
			Vec3 clipE1 = clippingPolygon[i];
			Vec3 clipE2 = clippingPolygon[(i + 1) % clippingPolygon.Count];
			Vec3 clipNormal = clippingPolygonNormal.Cross(clipE2 - clipE1); // Pointing inward to the clipping polygon

			// Get source and target polygon
			ref VERTEX_ARRAY srcPolygon = ref (i != 0 ? ref (tmpVerticesIdx == 0 ? ref tmpVertices0 : ref tmpVertices1) : ref polygonToClip);
			tmpVerticesIdx ^= 1;
			ref VERTEX_ARRAY tgtPolygon = ref (i != clippingPolygon.Count - 1 ? ref (tmpVerticesIdx == 0 ? ref tmpVertices0 : ref tmpVertices1) : ref clippedPolygon);
			tgtPolygon.Clear();

			// Clip against the edge
			ClipPolyVsPlane(ref srcPolygon, clipE1, clipNormal, ref tgtPolygon);

			// Break out if no polygon left
			if (tgtPolygon.Count < 3)
			{
				clippedPolygon.Clear();
				break;
			}
		}
	}

	/// <summary>
	/// Clip inPolygonToClip against an edge, the edge is projected on inPolygonToClip using inClippingEdgeNormal.
	/// The positive half space (the side on the edge in the direction of inClippingEdgeNormal) is cut away.
	/// </summary>
	public static void ClipPolyVsEdge<VERTEX_ARRAY>(ref VERTEX_ARRAY polygonToClip, Vec3Arg edgeVertex1, Vec3Arg edgeVertex2, Vec3Arg clippingEdgeNormal, ref VERTEX_ARRAY clippedPolygon) where VERTEX_ARRAY : IList<Vec3>, allows ref struct
	{
		JPH.Assert(polygonToClip.Count >= 3);
		JPH.Assert(clippedPolygon.Count == 0);

		// Get normal that is perpendicular to the edge and the clipping edge normal
		Vec3 edge = edgeVertex2 - edgeVertex1;
		Vec3 edgeNormal = clippingEdgeNormal.Cross(edge);

		// Project vertices of edge on inPolygonToClip
		Vec3 polygonNormal = (polygonToClip[2] - polygonToClip[0]).Cross(polygonToClip[1] - polygonToClip[0]);
		float polygonNormalLenSq = polygonNormal.LengthSq();
		Vec3 v1 = edgeVertex1 + polygonNormal.Dot(polygonToClip[0] - edgeVertex1) * polygonNormal / polygonNormalLenSq;
		Vec3 v2 = edgeVertex2 + polygonNormal.Dot(polygonToClip[0] - edgeVertex2) * polygonNormal / polygonNormalLenSq;
		Vec3 v12 = v2 - v1;
		float v12LenSq = v12.LengthSq();

		// Determine state of last point
		Vec3 e1 = polygonToClip[polygonToClip.Count - 1];
		float prevNum = (edgeVertex1 - e1).Dot(edgeNormal);
		bool prevInside = prevNum < 0.0f;

		// Loop through all vertices
		for (int j = 0; j < polygonToClip.Count; ++j)
		{
			// Check if second point is inside
			Vec3 e2 = polygonToClip[j];
			float num = (edgeVertex1 - e2).Dot(edgeNormal);
			bool curInside = num < 0.0f;

			// In -> Out or Out -> In: Add point on clipping plane
			if (curInside != prevInside)
			{
				// Solve: (inEdgeVertex1 - X) . edge_normal = 0 and X = e1 + t * (e2 - e1) for X
				Vec3 e12 = e2 - e1;
				float denom = e12.Dot(edgeNormal);
				Vec3 clippedPoint = denom != 0.0f ? e1 + (prevNum / denom) * e12 : e1;

				// Project point on line segment v1, v2 so see if it falls outside if the edge
				float projection = (clippedPoint - v1).Dot(v12);
				if (projection < 0.0f)
					clippedPolygon.Add(v1);
				else if (projection > v12LenSq)
					clippedPolygon.Add(v2);
				else
					clippedPolygon.Add(clippedPoint);
			}

			// Update previous state
			prevNum = num;
			prevInside = curInside;
			e1 = e2;
		}
	}

	/// <summary>
	/// Clip polygon vs axis aligned box, inPolygonToClip is assume to be in counter clockwise order.
	/// Output will be stored in outClippedPolygon. Everything inside inAABox will be kept.
	/// </summary>
	[SkipLocalsInit]
	public static void ClipPolyVsAABox<VERTEX_ARRAY>(ref VERTEX_ARRAY polygonToClip, in AABox aaBox, ref VERTEX_ARRAY clippedPolygon) where VERTEX_ARRAY : IList<Vec3>, new(), allows ref struct
	{
		JPH.Assert(polygonToClip.Count >= 2);

		VERTEX_ARRAY tmpVertices0, tmpVertices1; // C# cannot declare an array of a possible ref struct: two locals stand in for tmp_vertices[2]
		// Perf: new VERTEX_ARRAY() in generic code is Activator.CreateInstance and a copy. The source's arrays start empty with
		// their storage uninitialised, and each one is cleared as a target before it is read, so an array type that holds no
		// references is left uninitialised (cost rule for a local the source declares and then fills)
		if (RuntimeHelpers.IsReferenceOrContainsReferences<VERTEX_ARRAY>())
		{
			tmpVertices0 = new VERTEX_ARRAY();
			tmpVertices1 = new VERTEX_ARRAY();
		}
		else
		{
			Unsafe.SkipInit(out tmpVertices0);
			Unsafe.SkipInit(out tmpVertices1);
		}
		int tmpVerticesIdx = 0;

		for (int coord = 0; coord < 3; ++coord)
			for (int side = 0; side < 2; ++side)
			{
				// Get plane to clip against
				Vec3 origin = Vec3.sZero(), normal = Vec3.sZero();
				if (side == 0)
				{
					normal.SetComponent((uint)coord, 1.0f);
					origin.SetComponent((uint)coord, aaBox.mMin[(uint)coord]);
				}
				else
				{
					normal.SetComponent((uint)coord, -1.0f);
					origin.SetComponent((uint)coord, aaBox.mMax[(uint)coord]);
				}

				// Get source and target polygon
				ref VERTEX_ARRAY srcPolygon = ref (tmpVerticesIdx != 0 ? ref ((tmpVerticesIdx & 1) == 0 ? ref tmpVertices0 : ref tmpVertices1) : ref polygonToClip);
				tmpVerticesIdx++;
				ref VERTEX_ARRAY tgtPolygon = ref (tmpVerticesIdx != 6 ? ref ((tmpVerticesIdx & 1) == 0 ? ref tmpVertices0 : ref tmpVertices1) : ref clippedPolygon);
				tgtPolygon.Clear();

				// Clip against the edge
				ClipPolyVsPlane(ref srcPolygon, origin, normal, ref tgtPolygon);

				// Break out if no polygon left
				if (tgtPolygon.Count < 3)
				{
					clippedPolygon.Clear();
					return;
				}

				// Flip normal
				normal = -normal;
			}
	}
}
