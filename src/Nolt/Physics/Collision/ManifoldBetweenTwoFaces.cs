// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Runtime.CompilerServices;

namespace Nolt;

public static partial class JPH
{
	/// <summary>
	/// Remove contact points if there are &gt; 4 (no more than 4 are needed for a stable solution)
	/// </summary>
	/// <param name="penetrationAxis">is the world space penetration axis (must be normalized)</param>
	/// <param name="contactPointsOn1">The contact points on shape 1 relative to centerOfMass</param>
	/// <param name="contactPointsOn2">The contact points on shape 2 relative to centerOfMass
	/// On output contactPointsOn1/2 are reduced to 4 or less points</param>
#if JPH_DEBUG_RENDERER
	/// <param name="centerOfMass">Center of mass position of body 1</param>
#endif
	// Perf: locals are not zeroed on entry (the source leaves them uninitialised); every local is written before it is read, and the method has no stackalloc
	[SkipLocalsInit]
	public static void PruneContactPoints(Vec3 penetrationAxis, ref ContactPoints contactPointsOn1, ref ContactPoints contactPointsOn2
#if JPH_DEBUG_RENDERER
		, RVec3Arg centerOfMass
#endif
		)
	{
		// Makes no sense to call this with 4 or less points
		JPH.Assert(contactPointsOn1.size() > 4);

		// Both arrays should have the same size
		JPH.Assert(contactPointsOn1.size() == contactPointsOn2.size());

		// Penetration axis must be normalized
		JPH.Assert(penetrationAxis.IsNormalized());

		// We use a heuristic of (distance to center of mass) * (penetration depth) to find the contact point that we should keep
		// Neither of those two terms should ever become zero, so we clamp against this minimum value
		const float MinDistanceSq = 1.0e-6f; // 1 mm

		ContactPoints projected = new();
		StaticArray<float, Storage_64<float>> penetrationDepthSq = new();
		for (uint i = 0; i < contactPointsOn1.size(); ++i)
		{
			// Project contact points on the plane through centerOfMass with normal penetrationAxis and center around the center of mass of body 1
			// (note that since all points are relative to centerOfMass we can project onto the plane through the origin)
			Vec3 v1 = contactPointsOn1[(int)i];
			projected.push_back(v1 - v1.Dot(penetrationAxis) * penetrationAxis);

			// Calculate penetration depth^2 of each point and clamp against the minimal distance
			Vec3 v2 = contactPointsOn2[(int)i];
			penetrationDepthSq.push_back(MinDistanceSq < (v2 - v1).LengthSq() ? (v2 - v1).LengthSq() : MinDistanceSq);
		}

		// Find the point that is furthest away from the center of mass (its torque will have the biggest influence)
		// and the point that has the deepest penetration depth. Use the heuristic (distance to center of mass) * (penetration depth) for this.
		uint point1 = 0;
		float val = (MinDistanceSq < projected[0].LengthSq() ? projected[0].LengthSq() : MinDistanceSq) * penetrationDepthSq[0];
		for (uint i = 0; i < projected.size(); ++i)
		{
			float v = (MinDistanceSq < projected[(int)i].LengthSq() ? projected[(int)i].LengthSq() : MinDistanceSq) * penetrationDepthSq[(int)i];
			if (v > val)
			{
				val = v;
				point1 = i;
			}
		}
		Vec3 point1v = projected[(int)point1];

		// Find point furthest from the first point forming a line segment with point1. Again combine this with the heuristic
		// for deepest point as per above.
		uint point2 = unchecked((uint)(-1));
		val = -FLT_MAX;
		for (uint i = 0; i < projected.size(); ++i)
			if (i != point1)
			{
				float v = (MinDistanceSq < (projected[(int)i] - point1v).LengthSq() ? (projected[(int)i] - point1v).LengthSq() : MinDistanceSq) * penetrationDepthSq[(int)i];
				if (v > val)
				{
					val = v;
					point2 = i;
				}
			}
		JPH.Assert(point2 != unchecked((uint)(-1)));
		Vec3 point2v = projected[(int)point2];

		// Find furthest points on both sides of the line segment in order to maximize the area
		uint point3 = unchecked((uint)(-1));
		uint point4 = unchecked((uint)(-1));
		float minVal = 0.0f;
		float maxVal = 0.0f;
		Vec3 perp = (point2v - point1v).Cross(penetrationAxis);
		for (uint i = 0; i < projected.size(); ++i)
			if (i != point1 && i != point2)
			{
				float v = perp.Dot(projected[(int)i] - point1v);
				if (v < minVal)
				{
					minVal = v;
					point3 = i;
				}
				else if (v > maxVal)
				{
					maxVal = v;
					point4 = i;
				}
			}

		// Add points to array (in order so they form a polygon)
		StaticArray<Vec3, Storage_4<Vec3>> pointsToKeepOn1 = new(), pointsToKeepOn2 = new();
		pointsToKeepOn1.push_back(contactPointsOn1[(int)point1]);
		pointsToKeepOn2.push_back(contactPointsOn2[(int)point1]);
		if (point3 != unchecked((uint)(-1)))
		{
			pointsToKeepOn1.push_back(contactPointsOn1[(int)point3]);
			pointsToKeepOn2.push_back(contactPointsOn2[(int)point3]);
		}
		pointsToKeepOn1.push_back(contactPointsOn1[(int)point2]);
		pointsToKeepOn2.push_back(contactPointsOn2[(int)point2]);
		if (point4 != unchecked((uint)(-1)))
		{
			JPH.Assert(point3 != point4);
			pointsToKeepOn1.push_back(contactPointsOn1[(int)point4]);
			pointsToKeepOn2.push_back(contactPointsOn2[(int)point4]);
		}

#if JPH_DEBUG_RENDERER
		if (ContactConstraintManager.DrawContactPointReduction)
		{
			// Draw input polygon
			DebugRenderer.Instance.DrawWirePolygon(RMat44.Translation(centerOfMass), ref contactPointsOn1, Color.Orange, 0.05f);

			// Draw primary axis
			DebugRenderer.Instance.DrawArrow(centerOfMass + contactPointsOn1[(int)point1], centerOfMass + contactPointsOn1[(int)point2], Color.Red, 0.05f);

			// Draw contact points we kept
			foreach (Vec3 p in pointsToKeepOn1)
				DebugRenderer.Instance.DrawMarker(centerOfMass + p, Color.Green, 0.1f);
		}
#endif // JPH_DEBUG_RENDERER

		// Copy the points back to the input buffer
		contactPointsOn1.Assign(pointsToKeepOn1.AsSpan());
		contactPointsOn2.Assign(pointsToKeepOn2.AsSpan());
	}

	/// <summary>
	/// Determine contact points between 2 faces of 2 shapes and return them in contactPoints 1 &amp; 2
	/// </summary>
	/// <param name="contactPoint1">The contact point on shape 1 relative to centerOfMass</param>
	/// <param name="contactPoint2">The contact point on shape 2 relative to centerOfMass</param>
	/// <param name="penetrationAxis">The local space penetration axis in world space</param>
	/// <param name="maxContactDistance">After face 2 is clipped against face 1, each remaining point on face 2 is tested against the plane of face 1. If the distance on the positive side of the plane is larger than this distance, the point will be discarded as a contact point.</param>
	/// <param name="shape1Face">The supporting faces on shape 1 relative to centerOfMass</param>
	/// <param name="shape2Face">The supporting faces on shape 2 relative to centerOfMass</param>
	/// <param name="contactPoints1">Returns the contact points between the two shapes for shape 1 relative to centerOfMass (any existing points in the output array are left as is)</param>
	/// <param name="contactPoints2">Returns the contact points between the two shapes for shape 2 relative to centerOfMass (any existing points in the output array are left as is)</param>
#if JPH_DEBUG_RENDERER
	/// <param name="centerOfMass">Center of mass position of body 1</param>
#endif
	// Perf: locals are not zeroed on entry (the source leaves them uninitialised); every local is written before it is read, and the method has no stackalloc
	[SkipLocalsInit]
	public static void ManifoldBetweenTwoFaces(Vec3 contactPoint1, Vec3 contactPoint2, Vec3 penetrationAxis, float maxContactDistance, in StaticArray<Vec3, Storage_32<Vec3>> shape1Face, in StaticArray<Vec3, Storage_32<Vec3>> shape2Face, ref ContactPoints contactPoints1, ref ContactPoints contactPoints2
#if JPH_DEBUG_RENDERER
		, RVec3Arg centerOfMass
#endif
		)
	{
		JPH.Assert(maxContactDistance > 0.0f);

#if JPH_DEBUG_RENDERER
		if (ContactConstraintManager.DrawContactPoint)
		{
			RVec3 cp1 = centerOfMass + contactPoint1;
			RVec3 cp2 = centerOfMass + contactPoint2;

			// Draw contact points
			DebugRenderer.Instance.DrawMarker(cp1, Color.Red, 0.1f);
			DebugRenderer.Instance.DrawMarker(cp2, Color.Green, 0.1f);

			// Draw contact normal
			DebugRenderer.Instance.DrawArrow(cp1, cp1 + penetrationAxis.Normalized(), Color.Red, 0.05f);
		}
#endif // JPH_DEBUG_RENDERER

		// Remember size before adding new points, to check at the end if we added some
		uint oldSize = contactPoints1.size();

		// Both faces need to have at least 2 points or else there can never be more than 1 contact point
		// At least one face needs to have at least 3 points (in the case that it has 2 points only if the edges match exactly you can have 2 contact points, but this situation is unstable anyhow)
		if ((shape2Face.size() < shape1Face.size() ? shape2Face.size() : shape1Face.size()) >= 2
			&& (shape1Face.size() < shape2Face.size() ? shape2Face.size() : shape1Face.size()) >= 3)
		{
			// Swap the shapes if the 2nd face doesn't have enough vertices
			// Port: the source points at the faces (const SupportingFace *); they are ref locals here, as the contact points are, instead of 512 byte copies.
			// ClipPolyVsPoly and ClipPolyVsEdge take the faces by ref but only read the polygon to clip and the clipping polygon
			ref StaticArray<Vec3, Storage_32<Vec3>> shape1_face = ref Unsafe.AsRef(in shape1Face);
			ref StaticArray<Vec3, Storage_32<Vec3>> shape2_face = ref Unsafe.AsRef(in shape2Face);
			ref ContactPoints contact_points1 = ref contactPoints1;
			ref ContactPoints contact_points2 = ref contactPoints2;
			Vec3 penetration_axis;
			if (shape2Face.size() >= 3)
			{
				shape1_face = ref Unsafe.AsRef(in shape1Face);
				shape2_face = ref Unsafe.AsRef(in shape2Face);
				contact_points1 = ref contactPoints1;
				contact_points2 = ref contactPoints2;
				penetration_axis = penetrationAxis;
			}
			else
			{
				shape1_face = ref Unsafe.AsRef(in shape2Face);
				shape2_face = ref Unsafe.AsRef(in shape1Face);
				contact_points1 = ref contactPoints2;
				contact_points2 = ref contactPoints1;
				penetration_axis = -penetrationAxis;
			}

			// Determine plane origin and first edge direction
			Vec3 planeOrigin = shape1_face.at(0);
			Vec3 firstEdge = shape1_face.at(1) - planeOrigin;

			Vec3 planeNormal;
			StaticArray<Vec3, Storage_32<Vec3>> clippedFace = new();
			if (shape1_face.size() >= 3)
			{
				// Clip the polygon of face 2 against that of 1
				ClipPolyVsPoly(ref shape2_face, ref shape1_face, penetration_axis, ref clippedFace);

				// Three vertices, can just calculate the normal
				planeNormal = firstEdge.Cross(shape1_face.at(2) - planeOrigin);
			}
			else
			{
				// Clip the polygon of face 2 against edge of 1
				ClipPolyVsEdge(ref shape2_face, shape1_face.at(0), shape1_face.at(1), penetration_axis, ref clippedFace);

				// Two vertices, first find a perpendicular to the edge and penetration axis and then use the perpendicular together with the edge to form a normal
				planeNormal = firstEdge.Cross(penetration_axis).Cross(firstEdge);
			}

			// If penetration axis and plane normal are perpendicular, fall back to the contact points
			float penetrationAxisDotPlaneNormal = penetration_axis.Dot(planeNormal);
			if (penetrationAxisDotPlaneNormal != 0.0f)
			{
				float penetrationAxisLen = penetration_axis.Length();

				foreach (Vec3 p2 in clippedFace)
				{
					// Project clipped face back onto the plane of face 1, we do this by solving:
					// p1 = p2 + distance * penetration_axis / |penetration_axis|
					// (p1 - plane_origin) . plane_normal = 0
					// This gives us:
					// distance = -|penetration_axis| * (p2 - plane_origin) . plane_normal / penetration_axis . plane_normal
					float distance = (p2 - planeOrigin).Dot(planeNormal) / penetrationAxisDotPlaneNormal; // note left out -|penetration_axis| term

					// If the point is less than maxContactDistance in front of the plane of face 2, add it as a contact point
					if (distance * penetrationAxisLen < maxContactDistance)
					{
						Vec3 p1 = p2 - distance * penetration_axis;
						contact_points1.push_back(p1);
						contact_points2.push_back(p2);
					}
				}
			}

#if JPH_DEBUG_RENDERER
			if (ContactConstraintManager.DrawSupportingFaces)
			{
				RMat44 com = RMat44.Translation(centerOfMass);

				// Draw clipped poly
				DebugRenderer.Instance.DrawWirePolygon(com, ref clippedFace, Color.Orange);

				// Draw supporting faces
				StaticArray<Vec3, Storage_32<Vec3>> shape1FaceCopy = shape1Face;
				StaticArray<Vec3, Storage_32<Vec3>> shape2FaceCopy = shape2Face;
				DebugRenderer.Instance.DrawWirePolygon(com, ref shape1FaceCopy, Color.Red, 0.05f);
				DebugRenderer.Instance.DrawWirePolygon(com, ref shape2FaceCopy, Color.Green, 0.05f);

				// Draw normal
				float planeNormalLen = planeNormal.Length();
				if (planeNormalLen > 0.0f)
				{
					RVec3 planeOriginWs = centerOfMass + planeOrigin;
					DebugRenderer.Instance.DrawArrow(planeOriginWs, planeOriginWs + planeNormal / planeNormalLen, Color.Yellow, 0.05f);
				}

				// Draw contact points that remain after distance check
				for (uint p = oldSize; p < contactPoints1.size(); ++p)
				{
					DebugRenderer.Instance.DrawMarker(centerOfMass + contactPoints1[(int)p], Color.Yellow, 0.1f);
					DebugRenderer.Instance.DrawMarker(centerOfMass + contactPoints2[(int)p], Color.Orange, 0.1f);
				}
			}
#endif // JPH_DEBUG_RENDERER
		}

		// If the clipping result is empty, use the contact point itself
		if (contactPoints1.size() == oldSize)
		{
			contactPoints1.push_back(contactPoint1);
			contactPoints2.push_back(contactPoint2);
		}
	}
}
