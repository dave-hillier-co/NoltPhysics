// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// An active edge is an edge that either has no neighbouring edge or if the angle between the two connecting faces is too large.
/// </summary>
public static partial class ActiveEdges
{
	/// <summary>
	/// Helper function to check if an edge is active or not
	/// </summary>
	/// <param name="normal1">Triangle normal of triangle on the left side of the edge (when looking along the edge from the top)</param>
	/// <param name="normal2">Triangle normal of triangle on the right side of the edge</param>
	/// <param name="edgeDirection">Vector that points along the edge</param>
	/// <param name="cosThresholdAngle">Cosine of the threshold angle (if the angle between the two triangles is bigger than this, the edge is active, note that a concave edge is always inactive)</param>
	public static bool IsEdgeActive(Vec3 normal1, Vec3 normal2, Vec3 edgeDirection, float cosThresholdAngle)
	{
		// If normals are opposite the edges are active (the triangles are back to back)
		float cosAngleNormals = normal1.Dot(normal2);
		if (cosAngleNormals < -0.999848f) // cos(179 degrees)
			return true;

		// Check if concave edge, if so we are not active
		if (normal1.Cross(normal2).Dot(edgeDirection) < 0.0f)
			return false;

		// Convex edge, active when angle bigger than threshold
		return cosAngleNormals < cosThresholdAngle;
	}

	/// <summary>
	/// Replace normal by triangle normal if a hit is hitting an inactive edge
	/// </summary>
	/// <param name="v0">v0 , v1 , v2 form the triangle</param>
	/// <param name="triangleNormal">is the normal of the provided triangle (does not need to be normalized)</param>
	/// <param name="activeEdges">bit 0 = edge v0..v1 is active, bit 1 = edge v1..v2 is active, bit 2 = edge v2..v0 is active</param>
	/// <param name="point">Collision point on the triangle</param>
	/// <param name="normal">Collision normal on the triangle (does not need to be normalized)</param>
	/// <param name="movementDirection">Can be zero. This gives an indication of in which direction the motion is to determine if when we hit an inactive edge/triangle we should return the triangle normal.</param>
	/// <returns>Returns normal if an active edge was hit, otherwise returns triangleNormal</returns>
	public static Vec3 FixNormal(Vec3 v0, Vec3 v1, Vec3 v2, Vec3 triangleNormal, byte activeEdges, Vec3 point, Vec3 normal, Vec3 movementDirection)
	{
		// Check: All of the edges are active, we have the correct normal already. No need to call this function!
		JPH.Assert(activeEdges != 0b111);

		// If normal would affect movement less than triangleNormal use normal
		// This is done since it is really hard to make a distinction between sliding over a horizontal triangulated grid and hitting an edge (in this case you want to use the triangle normal)
		// and sliding over a triangulated grid and grazing a vertical triangle with an inactive edge (in this case using the triangle normal will cause the object to bounce back so we want to use the calculated normal).
		// To solve this we take a movement hint to give an indication of what direction our object is moving. If the edge normal results in less motion difference than the triangle normal we use the edge normal.
		float normalLength = normal.Length();
		float triangleNormalLength = triangleNormal.Length();
		if (movementDirection.Dot(normal) * triangleNormalLength < movementDirection.Dot(triangleNormal) * normalLength)
			return normal;

		// Check: None of the edges are active, we need to use the triangle normal
		if (activeEdges == 0)
			return triangleNormal;

		// Some edges are active.
		// If normal is parallel to the triangle normal we don't need to check the active edges.
		if (triangleNormal.Dot(normal) > 0.999848f * normalLength * triangleNormalLength) // cos(1 degree)
			return normal;

		const float Epsilon = 1.0e-4f;
		const float OneMinusEpsilon = 1.0f - Epsilon;

		uint collidingEdge;

		// Test where the contact point is in the triangle
		float u, v, w;
		ClosestPoint.GetBaryCentricCoordinates(v0 - point, v1 - point, v2 - point, out u, out v, out w);
		if (u > OneMinusEpsilon)
		{
			// Colliding with v0, edge 0 or 2 needs to be active
			collidingEdge = 0b101;
		}
		else if (v > OneMinusEpsilon)
		{
			// Colliding with v1, edge 0 or 1 needs to be active
			collidingEdge = 0b011;
		}
		else if (w > OneMinusEpsilon)
		{
			// Colliding with v2, edge 1 or 2 needs to be active
			collidingEdge = 0b110;
		}
		else if (u < Epsilon)
		{
			// Colliding with edge v1, v2, edge 1 needs to be active
			collidingEdge = 0b010;
		}
		else if (v < Epsilon)
		{
			// Colliding with edge v0, v2, edge 2 needs to be active
			collidingEdge = 0b100;
		}
		else if (w < Epsilon)
		{
			// Colliding with edge v0, v1, edge 0 needs to be active
			collidingEdge = 0b001;
		}
		else
		{
			// Interior hit
			return triangleNormal;
		}

		// If this edge is active, use the provided normal instead of the triangle normal
		return (activeEdges & collidingEdge) != 0 ? normal : triangleNormal;
	}
}
