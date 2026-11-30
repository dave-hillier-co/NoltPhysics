// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// class CollideShapeSettings;

/// <summary>
/// Collision detection helper that collides a convex object vs one or more triangles
/// </summary>
public struct CollideConvexVsTriangles
{
	public CollideConvexVsTriangles()
	{
	}

	/// <summary>
	/// Constructor
	/// </summary>
	/// <param name="shape1">The convex shape to collide against triangles</param>
	/// <param name="scale1">Local space scale for the convex object (scales relative to its center of mass)</param>
	/// <param name="scale2">Local space scale for the triangles</param>
	/// <param name="centerOfMassTransform1">Transform that takes the center of mass of 1 into world space</param>
	/// <param name="centerOfMassTransform2">Transform that takes the center of mass of 2 into world space</param>
	/// <param name="subShapeID1">Sub shape ID of the convex object</param>
	/// <param name="collideShapeSettings">Settings for the collide shape query</param>
	/// <param name="collector">The collector that will receive the results</param>
	public CollideConvexVsTriangles(ConvexShape shape1, Vec3 scale1, Vec3 scale2, Mat44 centerOfMassTransform1, Mat44 centerOfMassTransform2, in SubShapeID subShapeID1, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector)
	{
		_collideShapeSettings = collideShapeSettings;
		_collector = collector;
		_shape1 = shape1;
		_scale1 = scale1;
		_scale2 = scale2;
		_transform1 = centerOfMassTransform1;
		_subShapeID1 = subShapeID1;

		// Get transforms
		Mat44 inverseTransform2 = centerOfMassTransform2.InversedRotationTranslation();
		Mat44 transform1To2 = inverseTransform2 * centerOfMassTransform1;
		_transform2To1 = transform1To2.InversedRotationTranslation();

		// Calculate bounds
		_boundsOf1 = shape1.GetLocalBounds().Scaled(scale1);
		_boundsOf1.ExpandBy(Vec3.Replicate(collideShapeSettings.MaxSeparationDistance));
		_boundsOf1InSpaceOf2 = _boundsOf1.Transformed(transform1To2);	// Convert bounding box of 1 into space of 2

		// Determine if shape 2 is inside out or not
		_scaleSign2 = ScaleHelpers.IsInsideOut(scale2) ? -1.0f : 1.0f;
	}

	/// <summary>
	/// Collide convex object with a single triangle
	/// @param inV0 , inV1 , inV2: CCW triangle vertices
	/// @param inV0 , inV1 , inV2: CCW triangle vertices
	/// </summary>
	/// <param name="activeEdges">bit 0 = edge v0..v1 is active, bit 1 = edge v1..v2 is active, bit 2 = edge v2..v0 is active
	/// An active edge is an edge that is not connected to another triangle in such a way that it is impossible to collide with the edge</param>
	/// <param name="subShapeID2">The sub shape ID for the triangle</param>
	// Perf: locals are not zeroed on entry (the source leaves them uninitialised); every local is written before it is read, and the method has no stackalloc
	[System.Runtime.CompilerServices.SkipLocalsInit]
	public void Collide(Vec3 inV0, Vec3 inV1, Vec3 inV2, byte activeEdges, in SubShapeID subShapeID2)
	{
		// Scale triangle and transform it to the space of 1
		Vec3 v0 = _transform2To1 * (_scale2 * inV0);
		Vec3 v1 = _transform2To1 * (_scale2 * inV1);
		Vec3 v2 = _transform2To1 * (_scale2 * inV2);

		// Calculate triangle normal
		Vec3 triangleNormal = _scaleSign2 * (v1 - v0).Cross(v2 - v0);

		// Backface check
		bool backFacing = triangleNormal.Dot(v0) > 0.0f;
		if (_collideShapeSettings.BackFaceMode == BackFaceMode.IgnoreBackFaces && backFacing)
			return;

		// Get bounding box for triangle
		AABox triangleBbox = AABox.FromTwoPoints(v0, v1);
		triangleBbox.Encapsulate(v2);

		// Get intersection between triangle and shape box, if there is none, we're done
		if (!triangleBbox.Overlaps(_boundsOf1))
			return;

		// Create triangle support function
		TriangleConvexSupport triangle = new(v0, v1, v2);

		// Perform collision detection
		// Note: As we don't remember the penetration axis from the last iteration, and it is likely that the shape (A) we're colliding the triangle (B) against is in front of the triangle,
		// and the penetration axis is the shortest distance along to push B out of collision, we use the inverse of the triangle normal as an initial penetration axis. This has been seen
		// to improve performance by approx. 5% over using a fixed axis like (1, 0, 0).
		bool triangleDegenerate = triangleNormal.IsNearZero();
		Vec3 penetrationAxis = triangleDegenerate ? Vec3.AxisY() : -triangleNormal;
		Vec3 point1, point2;
		System.Runtime.CompilerServices.Unsafe.SkipInit(out EPAPenetrationDepth penDepth); penDepth.Init(); // Port: the source leaves the GJK simplex arrays uninitialised, a constructed struct zeroes them (228 bytes) per call
		EPAPenetrationDepth.Status status;

		// Get the support function
		_shape1ExCvxRadius ??= _shape1.GetSupportFunction(ConvexShape.SupportMode.ExcludeConvexRadius, ref _bufferExCvxRadius, _scale1);

		// Perform GJK step
		float maxSeparationDistance = _collideShapeSettings.MaxSeparationDistance;
		status = penDepth.GetPenetrationDepthStepGJK(_shape1ExCvxRadius, _shape1ExCvxRadius.GetConvexRadius() + maxSeparationDistance, ref triangle, 0.0f, _collideShapeSettings.CollisionTolerance, ref penetrationAxis, out point1, out point2);

		// Check result of collision detection
		if (status == EPAPenetrationDepth.Status.NotColliding)
			return;
		else if (status == EPAPenetrationDepth.Status.Indeterminate)
		{
			// Need to run expensive EPA algorithm

			// We know we're overlapping at this point, so we can set the max separation distance to 0.
			// Numerically it is possible that GJK finds that the shapes are overlapping but EPA finds that they're separated.
			// In order to avoid this, we clamp the max separation distance to 1 so that we don't excessively inflate the shape,
			// but we still inflate it enough to avoid the case where EPA misses the collision.
			maxSeparationDistance = (1.0f < maxSeparationDistance ? 1.0f : maxSeparationDistance);

			// Get the support function
			_shape1IncCvxRadius ??= _shape1.GetSupportFunction(ConvexShape.SupportMode.IncludeConvexRadius, ref _bufferIncCvxRadius, _scale1);

			// Add convex radius
			AddConvexRadius<ConvexShape.Support> shape1AddMaxSeparationDistance = new(_shape1IncCvxRadius, maxSeparationDistance);

			// Perform EPA step
			if (!penDepth.GetPenetrationDepthStepEPA(ref shape1AddMaxSeparationDistance, ref triangle, _collideShapeSettings.PenetrationTolerance, out penetrationAxis, out point1, out point2))
				return;
		}

		// Check if the penetration is bigger than the early out fraction
		float penetrationDepth = (point2 - point1).Length() - maxSeparationDistance;
		if (-penetrationDepth >= _collector.GetEarlyOutFraction())
			return;

		// Correct point1 for the added separation distance
		float penetrationAxisLen = penetrationAxis.Length();
		if (penetrationAxisLen > 0.0f)
			point1 -= penetrationAxis * (maxSeparationDistance / penetrationAxisLen);

		// Check if we have enabled active edge detection
		if (_collideShapeSettings.ActiveEdgeMode == ActiveEdgeMode.CollideOnlyWithActive
			&& activeEdges != 0b111
			&& !triangleDegenerate) // Shouldn't take triangle normal if it's degenerate
		{
			// Convert the active edge velocity hint to local space
			Vec3 activeEdgeMovementDirection = _transform1.Multiply3x3Transposed(_collideShapeSettings.ActiveEdgeMovementDirection);

			// Update the penetration axis to account for active edges
			// Note that we flip the triangle normal as the penetration axis is pointing towards the triangle instead of away
			penetrationAxis = ActiveEdges.FixNormal(v0, v1, v2, backFacing ? triangleNormal : -triangleNormal, activeEdges, point2, penetrationAxis, activeEdgeMovementDirection);
		}

		// Convert to world space
		point1 = _transform1 * point1;
		point2 = _transform1 * point2;
		Vec3 penetrationAxisWorld = _transform1.Multiply3x3(penetrationAxis);

		// Create collision result
		CollideShapeResult result = new(point1, point2, penetrationAxisWorld, penetrationDepth, _subShapeID1, subShapeID2, TransformedShape.GetBodyID(_collector.GetContext()));

		// Gather faces
		if (_collideShapeSettings.CollectFacesMode == CollectFacesMode.CollectFaces)
		{
			// Get supporting face of shape 1
			_shape1.GetSupportingFace(new SubShapeID(), -penetrationAxis, _scale1, _transform1, ref result.Shape1Face);

			// Get face of the triangle
			result.Shape2Face.resize(3);
			result.Shape2Face[0] = _transform1 * v0;
			result.Shape2Face[1] = _transform1 * v1;
			result.Shape2Face[2] = _transform1 * v2;

			// When inside out, we need to swap the triangle winding
			if (_scaleSign2 < 0.0f)
				(result.Shape2Face[1], result.Shape2Face[2]) = (result.Shape2Face[2], result.Shape2Face[1]);
		}

		// Notify the collector
		_collector.AddHit(result);
	}

	internal CollideShapeSettings _collideShapeSettings;

	internal CollideShapeCollector _collector;

	/// <summary>
	/// The shape that we're colliding with
	/// </summary>
	internal ConvexShape _shape1;

	/// <summary>
	/// The scale of the shape (in shape local space) of the shape we're colliding with
	/// </summary>
	internal Vec3 _scale1;

	/// <summary>
	/// The scale of the shape (in shape local space) of the shape we're colliding against
	/// </summary>
	internal Vec3 _scale2;

	/// <summary>
	/// Transform of the shape we're colliding with
	/// </summary>
	internal Mat44 _transform1;

	/// <summary>
	/// Transform that takes a point in space of the colliding shape to the shape we're colliding with
	/// </summary>
	internal Mat44 _transform2To1;

	/// <summary>
	/// Bounds of the colliding shape in local space
	/// </summary>
	internal AABox _boundsOf1 = new();

	/// <summary>
	/// Bounds of the colliding shape in space of shape we're colliding with
	/// </summary>
	internal AABox _boundsOf1InSpaceOf2 = new();

	/// <summary>
	/// Sub shape ID of colliding shape
	/// </summary>
	internal SubShapeID _subShapeID1;

	/// <summary>
	/// Sign of the scale of object 2, -1 if object is inside out, 1 if not
	/// </summary>
	internal float _scaleSign2;

	/// <summary>
	/// Buffer that holds the support function data excluding convex radius
	/// </summary>
	internal ConvexShape.SupportBuffer _bufferExCvxRadius = ConvexShape.SupportBuffer.FromThreadPool(); // Port: storage from this thread's pool, released in Dispose

	/// <summary>
	/// Buffer that holds the support function data including convex radius
	/// </summary>
	internal ConvexShape.SupportBuffer _bufferIncCvxRadius = ConvexShape.SupportBuffer.FromThreadPool(); // Port: storage from this thread's pool, released in Dispose

	/// <summary>Port: the end of this object's scope in the source, where its SupportBuffer members go out of scope. Returns their storage to the thread's pool; the Support objects must not be used after this.</summary>
	public void Dispose()
	{
		_bufferIncCvxRadius.Release();
		_bufferExCvxRadius.Release();
	}

	/// <summary>
	/// Actual support function object excluding convex radius
	/// </summary>
	internal ConvexShape.Support? _shape1ExCvxRadius = null;

	/// <summary>
	/// Actual support function object including convex radius
	/// </summary>
	internal ConvexShape.Support? _shape1IncCvxRadius = null;
}
