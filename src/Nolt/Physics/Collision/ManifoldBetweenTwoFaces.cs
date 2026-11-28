// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Runtime.CompilerServices;

namespace Nolt;

public static partial class JPH
{
	/// <summary>
	/// Remove contact points if there are &gt; 4 (no more than 4 are needed for a stable solution)
	/// @param inPenetrationAxis is the world space penetration axis (must be normalized)
	/// @param ioContactPointsOn1 The contact points on shape 1 relative to inCenterOfMass
	/// @param ioContactPointsOn2 The contact points on shape 2 relative to inCenterOfMass
	/// On output ioContactPointsOn1/2 are reduced to 4 or less points
#if JPH_DEBUG_RENDERER
	/// @param inCenterOfMass Center of mass position of body 1
#endif
	/// </summary>
	// Perf: locals are not zeroed on entry (the source leaves them uninitialised); every local is written before it is read, and the method has no stackalloc
	[SkipLocalsInit]
	public static void PruneContactPoints(Vec3Arg inPenetrationAxis, ref ContactPoints ioContactPointsOn1, ref ContactPoints ioContactPointsOn2
#if JPH_DEBUG_RENDERER
		, RVec3Arg inCenterOfMass
#endif
		)
	{
		// Makes no sense to call this with 4 or less points
		JPH.Assert(ioContactPointsOn1.size() > 4);

		// Both arrays should have the same size
		JPH.Assert(ioContactPointsOn1.size() == ioContactPointsOn2.size());

		// Penetration axis must be normalized
		JPH.Assert(inPenetrationAxis.IsNormalized());

		// We use a heuristic of (distance to center of mass) * (penetration depth) to find the contact point that we should keep
		// Neither of those two terms should ever become zero, so we clamp against this minimum value
		const float cMinDistanceSq = 1.0e-6f; // 1 mm

		ContactPoints projected = new ContactPoints();
		StaticArray<float, Storage_64<float>> penetration_depth_sq = new StaticArray<float, Storage_64<float>>();
		for (uint i = 0; i < ioContactPointsOn1.size(); ++i)
		{
			// Project contact points on the plane through inCenterOfMass with normal inPenetrationAxis and center around the center of mass of body 1
			// (note that since all points are relative to inCenterOfMass we can project onto the plane through the origin)
			Vec3 v1 = ioContactPointsOn1[(int)i];
			projected.push_back(v1 - v1.Dot(inPenetrationAxis) * inPenetrationAxis);

			// Calculate penetration depth^2 of each point and clamp against the minimal distance
			Vec3 v2 = ioContactPointsOn2[(int)i];
			penetration_depth_sq.push_back(cMinDistanceSq < (v2 - v1).LengthSq() ? (v2 - v1).LengthSq() : cMinDistanceSq);
		}

		// Find the point that is furthest away from the center of mass (its torque will have the biggest influence)
		// and the point that has the deepest penetration depth. Use the heuristic (distance to center of mass) * (penetration depth) for this.
		uint point1 = 0;
		float val = (cMinDistanceSq < projected[0].LengthSq() ? projected[0].LengthSq() : cMinDistanceSq) * penetration_depth_sq[0];
		for (uint i = 0; i < projected.size(); ++i)
		{
			float v = (cMinDistanceSq < projected[(int)i].LengthSq() ? projected[(int)i].LengthSq() : cMinDistanceSq) * penetration_depth_sq[(int)i];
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
				float v = (cMinDistanceSq < (projected[(int)i] - point1v).LengthSq() ? (projected[(int)i] - point1v).LengthSq() : cMinDistanceSq) * penetration_depth_sq[(int)i];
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
		float min_val = 0.0f;
		float max_val = 0.0f;
		Vec3 perp = (point2v - point1v).Cross(inPenetrationAxis);
		for (uint i = 0; i < projected.size(); ++i)
			if (i != point1 && i != point2)
			{
				float v = perp.Dot(projected[(int)i] - point1v);
				if (v < min_val)
				{
					min_val = v;
					point3 = i;
				}
				else if (v > max_val)
				{
					max_val = v;
					point4 = i;
				}
			}

		// Add points to array (in order so they form a polygon)
		StaticArray<Vec3, Storage_4<Vec3>> points_to_keep_on_1 = new StaticArray<Vec3, Storage_4<Vec3>>(), points_to_keep_on_2 = new StaticArray<Vec3, Storage_4<Vec3>>();
		points_to_keep_on_1.push_back(ioContactPointsOn1[(int)point1]);
		points_to_keep_on_2.push_back(ioContactPointsOn2[(int)point1]);
		if (point3 != unchecked((uint)(-1)))
		{
			points_to_keep_on_1.push_back(ioContactPointsOn1[(int)point3]);
			points_to_keep_on_2.push_back(ioContactPointsOn2[(int)point3]);
		}
		points_to_keep_on_1.push_back(ioContactPointsOn1[(int)point2]);
		points_to_keep_on_2.push_back(ioContactPointsOn2[(int)point2]);
		if (point4 != unchecked((uint)(-1)))
		{
			JPH.Assert(point3 != point4);
			points_to_keep_on_1.push_back(ioContactPointsOn1[(int)point4]);
			points_to_keep_on_2.push_back(ioContactPointsOn2[(int)point4]);
		}

#if JPH_DEBUG_RENDERER
		if (ContactConstraintManager.sDrawContactPointReduction)
		{
			// Draw input polygon
			DebugRenderer.sInstance.DrawWirePolygon(RMat44.sTranslation(inCenterOfMass), ref ioContactPointsOn1, Color.sOrange, 0.05f);

			// Draw primary axis
			DebugRenderer.sInstance.DrawArrow(inCenterOfMass + ioContactPointsOn1[(int)point1], inCenterOfMass + ioContactPointsOn1[(int)point2], Color.sRed, 0.05f);

			// Draw contact points we kept
			foreach (Vec3 p in points_to_keep_on_1)
				DebugRenderer.sInstance.DrawMarker(inCenterOfMass + p, Color.sGreen, 0.1f);
		}
#endif // JPH_DEBUG_RENDERER

		// Copy the points back to the input buffer
		ioContactPointsOn1.Assign(points_to_keep_on_1.AsSpan());
		ioContactPointsOn2.Assign(points_to_keep_on_2.AsSpan());
	}

	/// <summary>
	/// Determine contact points between 2 faces of 2 shapes and return them in outContactPoints 1 &amp; 2
	/// @param inContactPoint1 The contact point on shape 1 relative to inCenterOfMass
	/// @param inContactPoint2 The contact point on shape 2 relative to inCenterOfMass
	/// @param inPenetrationAxis The local space penetration axis in world space
	/// @param inMaxContactDistance After face 2 is clipped against face 1, each remaining point on face 2 is tested against the plane of face 1. If the distance on the positive side of the plane is larger than this distance, the point will be discarded as a contact point.
	/// @param inShape1Face The supporting faces on shape 1 relative to inCenterOfMass
	/// @param inShape2Face The supporting faces on shape 2 relative to inCenterOfMass
	/// @param outContactPoints1 Returns the contact points between the two shapes for shape 1 relative to inCenterOfMass (any existing points in the output array are left as is)
	/// @param outContactPoints2 Returns the contact points between the two shapes for shape 2 relative to inCenterOfMass (any existing points in the output array are left as is)
#if JPH_DEBUG_RENDERER
	/// @param inCenterOfMass Center of mass position of body 1
#endif
	/// </summary>
	// Perf: locals are not zeroed on entry (the source leaves them uninitialised); every local is written before it is read, and the method has no stackalloc
	[SkipLocalsInit]
	public static void ManifoldBetweenTwoFaces(Vec3Arg inContactPoint1, Vec3Arg inContactPoint2, Vec3Arg inPenetrationAxis, float inMaxContactDistance, in StaticArray<Vec3, Storage_32<Vec3>> inShape1Face, in StaticArray<Vec3, Storage_32<Vec3>> inShape2Face, ref ContactPoints outContactPoints1, ref ContactPoints outContactPoints2
#if JPH_DEBUG_RENDERER
		, RVec3Arg inCenterOfMass
#endif
		)
	{
		JPH.Assert(inMaxContactDistance > 0.0f);

#if JPH_DEBUG_RENDERER
		if (ContactConstraintManager.sDrawContactPoint)
		{
			RVec3 cp1 = inCenterOfMass + inContactPoint1;
			RVec3 cp2 = inCenterOfMass + inContactPoint2;

			// Draw contact points
			DebugRenderer.sInstance.DrawMarker(cp1, Color.sRed, 0.1f);
			DebugRenderer.sInstance.DrawMarker(cp2, Color.sGreen, 0.1f);

			// Draw contact normal
			DebugRenderer.sInstance.DrawArrow(cp1, cp1 + inPenetrationAxis.Normalized(), Color.sRed, 0.05f);
		}
#endif // JPH_DEBUG_RENDERER

		// Remember size before adding new points, to check at the end if we added some
		uint old_size = outContactPoints1.size();

		// Both faces need to have at least 2 points or else there can never be more than 1 contact point
		// At least one face needs to have at least 3 points (in the case that it has 2 points only if the edges match exactly you can have 2 contact points, but this situation is unstable anyhow)
		if ((inShape2Face.size() < inShape1Face.size() ? inShape2Face.size() : inShape1Face.size()) >= 2
			&& (inShape1Face.size() < inShape2Face.size() ? inShape2Face.size() : inShape1Face.size()) >= 3)
		{
			// Swap the shapes if the 2nd face doesn't have enough vertices
			// Port: the source points at the faces (const SupportingFace *); they are ref locals here, as the contact points are, instead of 512 byte copies.
			// ClipPolyVsPoly and ClipPolyVsEdge take the faces by ref but only read the polygon to clip and the clipping polygon
			ref StaticArray<Vec3, Storage_32<Vec3>> shape1_face = ref Unsafe.AsRef(in inShape1Face);
			ref StaticArray<Vec3, Storage_32<Vec3>> shape2_face = ref Unsafe.AsRef(in inShape2Face);
			ref ContactPoints contact_points1 = ref outContactPoints1;
			ref ContactPoints contact_points2 = ref outContactPoints2;
			Vec3 penetration_axis;
			if (inShape2Face.size() >= 3)
			{
				shape1_face = ref Unsafe.AsRef(in inShape1Face);
				shape2_face = ref Unsafe.AsRef(in inShape2Face);
				contact_points1 = ref outContactPoints1;
				contact_points2 = ref outContactPoints2;
				penetration_axis = inPenetrationAxis;
			}
			else
			{
				shape1_face = ref Unsafe.AsRef(in inShape2Face);
				shape2_face = ref Unsafe.AsRef(in inShape1Face);
				contact_points1 = ref outContactPoints2;
				contact_points2 = ref outContactPoints1;
				penetration_axis = -inPenetrationAxis;
			}

			// Determine plane origin and first edge direction
			Vec3 plane_origin = shape1_face.at(0);
			Vec3 first_edge = shape1_face.at(1) - plane_origin;

			Vec3 plane_normal;
			StaticArray<Vec3, Storage_32<Vec3>> clipped_face = new StaticArray<Vec3, Storage_32<Vec3>>();
			if (shape1_face.size() >= 3)
			{
				// Clip the polygon of face 2 against that of 1
				ClipPolyVsPoly(ref shape2_face, ref shape1_face, penetration_axis, ref clipped_face);

				// Three vertices, can just calculate the normal
				plane_normal = first_edge.Cross(shape1_face.at(2) - plane_origin);
			}
			else
			{
				// Clip the polygon of face 2 against edge of 1
				ClipPolyVsEdge(ref shape2_face, shape1_face.at(0), shape1_face.at(1), penetration_axis, ref clipped_face);

				// Two vertices, first find a perpendicular to the edge and penetration axis and then use the perpendicular together with the edge to form a normal
				plane_normal = first_edge.Cross(penetration_axis).Cross(first_edge);
			}

			// If penetration axis and plane normal are perpendicular, fall back to the contact points
			float penetration_axis_dot_plane_normal = penetration_axis.Dot(plane_normal);
			if (penetration_axis_dot_plane_normal != 0.0f)
			{
				float penetration_axis_len = penetration_axis.Length();

				foreach (Vec3 p2 in clipped_face)
				{
					// Project clipped face back onto the plane of face 1, we do this by solving:
					// p1 = p2 + distance * penetration_axis / |penetration_axis|
					// (p1 - plane_origin) . plane_normal = 0
					// This gives us:
					// distance = -|penetration_axis| * (p2 - plane_origin) . plane_normal / penetration_axis . plane_normal
					float distance = (p2 - plane_origin).Dot(plane_normal) / penetration_axis_dot_plane_normal; // note left out -|penetration_axis| term

					// If the point is less than inMaxContactDistance in front of the plane of face 2, add it as a contact point
					if (distance * penetration_axis_len < inMaxContactDistance)
					{
						Vec3 p1 = p2 - distance * penetration_axis;
						contact_points1.push_back(p1);
						contact_points2.push_back(p2);
					}
				}
			}

#if JPH_DEBUG_RENDERER
			if (ContactConstraintManager.sDrawSupportingFaces)
			{
				RMat44 com = RMat44.sTranslation(inCenterOfMass);

				// Draw clipped poly
				DebugRenderer.sInstance.DrawWirePolygon(com, ref clipped_face, Color.sOrange);

				// Draw supporting faces
				StaticArray<Vec3, Storage_32<Vec3>> shape1_face_copy = inShape1Face;
				StaticArray<Vec3, Storage_32<Vec3>> shape2_face_copy = inShape2Face;
				DebugRenderer.sInstance.DrawWirePolygon(com, ref shape1_face_copy, Color.sRed, 0.05f);
				DebugRenderer.sInstance.DrawWirePolygon(com, ref shape2_face_copy, Color.sGreen, 0.05f);

				// Draw normal
				float plane_normal_len = plane_normal.Length();
				if (plane_normal_len > 0.0f)
				{
					RVec3 plane_origin_ws = inCenterOfMass + plane_origin;
					DebugRenderer.sInstance.DrawArrow(plane_origin_ws, plane_origin_ws + plane_normal / plane_normal_len, Color.sYellow, 0.05f);
				}

				// Draw contact points that remain after distance check
				for (uint p = old_size; p < outContactPoints1.size(); ++p)
				{
					DebugRenderer.sInstance.DrawMarker(inCenterOfMass + outContactPoints1[(int)p], Color.sYellow, 0.1f);
					DebugRenderer.sInstance.DrawMarker(inCenterOfMass + outContactPoints2[(int)p], Color.sOrange, 0.1f);
				}
			}
#endif // JPH_DEBUG_RENDERER
		}

		// If the clipping result is empty, use the contact point itself
		if (outContactPoints1.size() == old_size)
		{
			outContactPoints1.push_back(inContactPoint1);
			outContactPoints2.push_back(inContactPoint2);
		}
	}
}
