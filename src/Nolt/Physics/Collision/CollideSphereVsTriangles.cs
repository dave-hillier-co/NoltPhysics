// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Collision detection helper that collides a sphere vs one or more triangles
/// </summary>
public struct CollideSphereVsTriangles
{
	// Members from CollideSphereVsTriangles.cpp
	private static readonly byte[] s_closestFeatureToActiveEdgesMask = {
		0b000,		// 0b000: Invalid, guarded by an assert
		0b101,		// 0b001: Vertex 1 -> edge 1 or 3
		0b011,		// 0b010: Vertex 2 -> edge 1 or 2
		0b001,		// 0b011: Vertex 1 & 2 -> edge 1
		0b110,		// 0b100: Vertex 3 -> edge 2 or 3
		0b100,		// 0b101: Vertex 1 & 3 -> edge 3
		0b010,		// 0b110: Vertex 2 & 3 -> edge 2
		// 0b111: Vertex 1, 2 & 3 -> interior, guarded by an if
	};

	// Members of CollideSphereVsTriangles
	/// <summary>
	/// Constructor
	/// </summary>
	/// <param name="shape1">The sphere to collide against triangles</param>
	/// <param name="scale1">Local space scale for the sphere (scales relative to its center of mass)</param>
	/// <param name="scale2">Local space scale for the triangles</param>
	/// <param name="centerOfMassTransform1">Transform that takes the center of mass of 1 into world space</param>
	/// <param name="centerOfMassTransform2">Transform that takes the center of mass of 2 into world space</param>
	/// <param name="subShapeID1">Sub shape ID of the convex object</param>
	/// <param name="collideShapeSettings">Settings for the collide shape query</param>
	/// <param name="collector">The collector that will receive the results</param>
	public CollideSphereVsTriangles(SphereShape shape1, Vec3 scale1, Vec3 scale2, Mat44 centerOfMassTransform1, Mat44 centerOfMassTransform2, in SubShapeID subShapeID1, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector)
	{
		_collideShapeSettings = collideShapeSettings;
		_collector = collector;
		_shape1 = shape1;
		_scale2 = scale2;
		_transform2 = centerOfMassTransform2;
		_subShapeID1 = subShapeID1;

		// Calculate the center of the sphere in the space of 2
		_sphereCenterIn2 = centerOfMassTransform2.Multiply3x3Transposed(centerOfMassTransform1.GetTranslation() - centerOfMassTransform2.GetTranslation());

		// Determine if shape 2 is inside out or not
		_scaleSign2 = ScaleHelpers.IsInsideOut(scale2) ? -1.0f : 1.0f;

		// Check that the sphere is uniformly scaled
		JPH.Assert(ScaleHelpers.IsUniformScale(scale1.Abs()));
		_radius = MathF.Abs(scale1.GetX()) * shape1.Radius;
		_radiusPlusMaxSeparationSq = Square(_radius + collideShapeSettings.MaxSeparationDistance);
	}

	/// <summary>
	/// Collide sphere with a single triangle
	/// </summary>
	/// <param name="inV0">, inV1 , inV2: CCW triangle vertices</param>
	/// <param name="activeEdges">bit 0 = edge v0..v1 is active, bit 1 = edge v1..v2 is active, bit 2 = edge v2..v0 is active
	/// An active edge is an edge that is not connected to another triangle in such a way that it is impossible to collide with the edge</param>
	/// <param name="subShapeID2">The sub shape ID for the triangle</param>
	// Perf: locals are not zeroed on entry (the source leaves them uninitialised); every local is written before it is read, and the method has no stackalloc
	[System.Runtime.CompilerServices.SkipLocalsInit]
	public readonly void Collide(Vec3 inV0, Vec3 inV1, Vec3 inV2, byte activeEdges, in SubShapeID subShapeID2)
	{
		// Scale triangle and make it relative to the center of the sphere
		Vec3 v0 = _scale2 * inV0 - _sphereCenterIn2;
		Vec3 v1 = _scale2 * inV1 - _sphereCenterIn2;
		Vec3 v2 = _scale2 * inV2 - _sphereCenterIn2;

		// Calculate triangle normal
		Vec3 triangleNormal = _scaleSign2 * (v1 - v0).Cross(v2 - v0);

		// Backface check
		bool backFacing = triangleNormal.Dot(v0) > 0.0f;
		if (_collideShapeSettings.BackFaceMode == BackFaceMode.IgnoreBackFaces && backFacing)
			return;

		// Check if we collide with the sphere
		uint closestFeature;
		Vec3 point2 = ClosestPoint.GetClosestPointOnTriangle(v0, v1, v2, out closestFeature);
		float point2LenSq = point2.LengthSq();
		if (point2LenSq > _radiusPlusMaxSeparationSq)
			return;

		// Calculate penetration depth
		float penetrationDepth = _radius - Sqrt(point2LenSq);
		if (-penetrationDepth >= _collector.GetEarlyOutFraction())
			return;

		// Calculate penetration axis, direction along which to push 2 to move it out of collision (this is always away from the sphere center)
		Vec3 penetrationAxis = point2.NormalizedOr(Vec3.AxisY());

		// Calculate the point on the sphere
		Vec3 point1 = _radius * penetrationAxis;

		// Check if we have enabled active edge detection
		JPH.Assert(closestFeature != 0);
		if (_collideShapeSettings.ActiveEdgeMode == ActiveEdgeMode.CollideOnlyWithActive
			&& closestFeature != 0b111 // For an interior hit we should already have the right normal
			&& (activeEdges & s_closestFeatureToActiveEdgesMask[closestFeature]) == 0 // If we didn't hit an active edge we should take the triangle normal
			&& !triangleNormal.IsNearZero()) // Shouldn't take triangle normal if it's degenerate
		{
			// Convert the active edge velocity hint to local space
			Vec3 activeEdgeMovementDirection = _transform2.Multiply3x3Transposed(_collideShapeSettings.ActiveEdgeMovementDirection);

			// See ActiveEdges.FixNormal. If penetrationAxis affects the movement less than the triangle normal we keep penetrationAxis.
			Vec3 newPenetrationAxis = backFacing ? triangleNormal : -triangleNormal;
			if (activeEdgeMovementDirection.Dot(penetrationAxis) * newPenetrationAxis.Length() >= activeEdgeMovementDirection.Dot(newPenetrationAxis))
				penetrationAxis = newPenetrationAxis;
		}

		// Convert to world space
		point1 = _transform2 * (_sphereCenterIn2 + point1);
		point2 = _transform2 * (_sphereCenterIn2 + point2);
		Vec3 penetrationAxisWorld = _transform2.Multiply3x3(penetrationAxis);

		// Create collision result
		CollideShapeResult result = new(point1, point2, penetrationAxisWorld, penetrationDepth, _subShapeID1, subShapeID2, TransformedShape.GetBodyID(_collector.GetContext()));

		// Gather faces
		if (_collideShapeSettings.CollectFacesMode == CollectFacesMode.CollectFaces)
		{
			// The sphere doesn't have a supporting face

			// Get face of triangle 2
			result.Shape2Face.resize(3);
			result.Shape2Face[0] = _transform2 * (_sphereCenterIn2 + v0);
			result.Shape2Face[1] = _transform2 * (_sphereCenterIn2 + v1);
			result.Shape2Face[2] = _transform2 * (_sphereCenterIn2 + v2);

			// When inside out, we need to swap the triangle winding
			if (_scaleSign2 < 0.0f)
				(result.Shape2Face[1], result.Shape2Face[2]) = (result.Shape2Face[2], result.Shape2Face[1]);
		}

		// Notify the collector
		_collector.AddHit(result);
	}

	/// <summary>Settings for this collision operation</summary>
	internal CollideShapeSettings _collideShapeSettings;
	/// <summary>The collector that will receive the results</summary>
	internal CollideShapeCollector _collector;
	/// <summary>The shape that we're colliding with</summary>
	internal SphereShape _shape1;
	/// <summary>The scale of the shape (in shape local space) of the shape we're colliding against</summary>
	internal Vec3 _scale2;
	/// <summary>Transform of the shape we're colliding against</summary>
	internal Mat44 _transform2;
	/// <summary>The center of the sphere in the space of 2</summary>
	internal Vec3 _sphereCenterIn2;
	/// <summary>Sub shape ID of colliding shape</summary>
	internal SubShapeID _subShapeID1;
	/// <summary>Sign of the scale of object 2, -1 if object is inside out, 1 if not</summary>
	internal float _scaleSign2;
	/// <summary>Radius of the sphere</summary>
	internal float _radius;
	/// <summary>(Radius + Max SeparationDistance)^2</summary>
	internal float _radiusPlusMaxSeparationSq;
}
