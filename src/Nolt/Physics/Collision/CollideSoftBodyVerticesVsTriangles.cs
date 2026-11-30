// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Collision detection helper that collides soft body vertices vs triangles
/// </summary>
public struct CollideSoftBodyVerticesVsTriangles
{
	public CollideSoftBodyVerticesVsTriangles(Mat44Arg centerOfMassTransform, Vec3Arg scale)
	{
		mTransform = centerOfMassTransform;
		mInvTransform = mTransform.InversedRotationTranslation();
		mScale = scale;
		mNormalSign = ScaleHelpers.IsInsideOut(scale) ? -1.0f : 1.0f;
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void StartVertex(in CollideSoftBodyVertexIterator vertex)
	{
		mLocalPosition = mInvTransform * vertex.GetPosition();
		mClosestDistanceSq = FLT_MAX;
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void ProcessTriangle(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2)
	{
		// Apply the scale to the triangle
		Vec3 v0 = mScale * inV0;
		Vec3 v1 = mScale * inV1;
		Vec3 v2 = mScale * inV2;

		// Get the closest point from the vertex to the triangle
		uint32 set;
		Vec3 closestPoint = ClosestPoint.GetClosestPointOnTriangle(v0 - mLocalPosition, v1 - mLocalPosition, v2 - mLocalPosition, out set);
		float distSq = closestPoint.LengthSq();
		if (distSq < mClosestDistanceSq)
		{
			mV0 = v0;
			mV1 = v1;
			mV2 = v2;
			mClosestPoint = closestPoint;
			mClosestDistanceSq = distSq;
			mSet = set;
		}
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly void FinishVertex(in CollideSoftBodyVertexIterator vertex, int collidingShapeIndex)
	{
		if (mClosestDistanceSq < FLT_MAX)
		{
			// Convert triangle to world space
			Vec3 v0 = mTransform * mV0;
			Vec3 v1 = mTransform * mV1;
			Vec3 v2 = mTransform * mV2;
			Vec3 triangleNormal = mNormalSign * (v1 - v0).Cross(v2 - v0).NormalizedOr(Vec3.sAxisY());

			if (mSet == 0b111)
			{
				// Closest is interior to the triangle, use plane as collision plane but don't allow more than sTriangleThickness penetration
				// because otherwise a triangle half a level a way will have a huge penetration if it is back facing
				float penetration = triangleNormal.Dot(v0 - vertex.GetPosition());
				if (penetration < sTriangleThickness && vertex.UpdatePenetration(penetration))
					vertex.SetCollision(Plane.sFromPointAndNormal(v0, triangleNormal), collidingShapeIndex);
			}
			else
			{
				// Closest point is on an edge or vertex, use closest point as collision plane
				Vec3 closestPoint = mTransform * (mLocalPosition + mClosestPoint);
				Vec3 normal = vertex.GetPosition() - closestPoint;
				if (normal.Dot(triangleNormal) > 0.0f) // Ignore back facing edges
				{
					float normalLength = normal.Length();
					float penetration = -normalLength;
					if (vertex.UpdatePenetration(penetration))
						vertex.SetCollision(Plane.sFromPointAndNormal(closestPoint, normalLength > 0.0f ? normal / normalLength : triangleNormal), collidingShapeIndex);
				}
			}
		}
	}

	/// <summary>
	/// Triangles are considered to have some thickness. This thickness extends backwards along the negative triangle normal.
	/// Make this value smaller than the smallest 'wall thickness' so that the back side of the triangle doesn't protrude through the other side.
	/// Make this value too small and tunneling is more likely to occur.
	/// </summary>
	public static float sTriangleThickness = 0.1f;

	public Mat44 mTransform;
	public Mat44 mInvTransform;
	public Vec3 mScale;
	public Vec3 mLocalPosition;
	public Vec3 mV0, mV1, mV2;
	public Vec3 mClosestPoint;
	public float mNormalSign;
	public float mClosestDistanceSq;
	public uint32 mSet;
}
