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
	/// @param inShape1 The convex shape to collide against triangles
	/// @param inScale1 Local space scale for the convex object (scales relative to its center of mass)
	/// @param inScale2 Local space scale for the triangles
	/// @param inCenterOfMassTransform1 Transform that takes the center of mass of 1 into world space
	/// @param inCenterOfMassTransform2 Transform that takes the center of mass of 2 into world space
	/// @param inSubShapeID1 Sub shape ID of the convex object
	/// @param inCollideShapeSettings Settings for the collide shape query
	/// @param ioCollector The collector that will receive the results
	/// </summary>
	public CollideConvexVsTriangles(ConvexShape inShape1, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, in SubShapeID inSubShapeID1, in CollideShapeSettings inCollideShapeSettings, CollideShapeCollector ioCollector)
	{
		mCollideShapeSettings = inCollideShapeSettings;
		mCollector = ioCollector;
		mShape1 = inShape1;
		mScale1 = inScale1;
		mScale2 = inScale2;
		mTransform1 = inCenterOfMassTransform1;
		mSubShapeID1 = inSubShapeID1;

		// Get transforms
		Mat44 inverse_transform2 = inCenterOfMassTransform2.InversedRotationTranslation();
		Mat44 transform1_to_2 = inverse_transform2 * inCenterOfMassTransform1;
		mTransform2To1 = transform1_to_2.InversedRotationTranslation();

		// Calculate bounds
		mBoundsOf1 = inShape1.GetLocalBounds().Scaled(inScale1);
		mBoundsOf1.ExpandBy(Vec3.sReplicate(inCollideShapeSettings.mMaxSeparationDistance));
		mBoundsOf1InSpaceOf2 = mBoundsOf1.Transformed(transform1_to_2);	// Convert bounding box of 1 into space of 2

		// Determine if shape 2 is inside out or not
		mScaleSign2 = ScaleHelpers.IsInsideOut(inScale2) ? -1.0f : 1.0f;
	}

	/// <summary>
	/// Collide convex object with a single triangle
	/// @param inV0 , inV1 , inV2: CCW triangle vertices
	/// @param inActiveEdges bit 0 = edge v0..v1 is active, bit 1 = edge v1..v2 is active, bit 2 = edge v2..v0 is active
	/// An active edge is an edge that is not connected to another triangle in such a way that it is impossible to collide with the edge
	/// @param inSubShapeID2 The sub shape ID for the triangle
	/// </summary>
	// Perf: locals are not zeroed on entry (the source leaves them uninitialised); every local is written before it is read, and the method has no stackalloc
	[System.Runtime.CompilerServices.SkipLocalsInit]
	public void Collide(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2, uint8 inActiveEdges, in SubShapeID inSubShapeID2)
	{
		// Scale triangle and transform it to the space of 1
		Vec3 v0 = mTransform2To1 * (mScale2 * inV0);
		Vec3 v1 = mTransform2To1 * (mScale2 * inV1);
		Vec3 v2 = mTransform2To1 * (mScale2 * inV2);

		// Calculate triangle normal
		Vec3 triangle_normal = mScaleSign2 * (v1 - v0).Cross(v2 - v0);

		// Backface check
		bool back_facing = triangle_normal.Dot(v0) > 0.0f;
		if (mCollideShapeSettings.mBackFaceMode == EBackFaceMode.IgnoreBackFaces && back_facing)
			return;

		// Get bounding box for triangle
		AABox triangle_bbox = AABox.sFromTwoPoints(v0, v1);
		triangle_bbox.Encapsulate(v2);

		// Get intersection between triangle and shape box, if there is none, we're done
		if (!triangle_bbox.Overlaps(mBoundsOf1))
			return;

		// Create triangle support function
		TriangleConvexSupport triangle = new TriangleConvexSupport(v0, v1, v2);

		// Perform collision detection
		// Note: As we don't remember the penetration axis from the last iteration, and it is likely that the shape (A) we're colliding the triangle (B) against is in front of the triangle,
		// and the penetration axis is the shortest distance along to push B out of collision, we use the inverse of the triangle normal as an initial penetration axis. This has been seen
		// to improve performance by approx. 5% over using a fixed axis like (1, 0, 0).
		bool triangle_degenerate = triangle_normal.IsNearZero();
		Vec3 penetration_axis = triangle_degenerate ? Vec3.sAxisY() : -triangle_normal;
		Vec3 point1, point2;
		System.Runtime.CompilerServices.Unsafe.SkipInit(out EPAPenetrationDepth pen_depth); pen_depth.Init(); // Port: the source leaves the GJK simplex arrays uninitialised, a constructed struct zeroes them (228 bytes) per call
		EPAPenetrationDepth.EStatus status;

		// Get the support function
		if (mShape1ExCvxRadius == null)
			mShape1ExCvxRadius = mShape1.GetSupportFunction(ConvexShape.ESupportMode.ExcludeConvexRadius, ref mBufferExCvxRadius, mScale1);

		// Perform GJK step
		float max_separation_distance = mCollideShapeSettings.mMaxSeparationDistance;
		status = pen_depth.GetPenetrationDepthStepGJK(ref mShape1ExCvxRadius, mShape1ExCvxRadius.GetConvexRadius() + max_separation_distance, ref triangle, 0.0f, mCollideShapeSettings.mCollisionTolerance, ref penetration_axis, out point1, out point2);

		// Check result of collision detection
		if (status == EPAPenetrationDepth.EStatus.NotColliding)
			return;
		else if (status == EPAPenetrationDepth.EStatus.Indeterminate)
		{
			// Need to run expensive EPA algorithm

			// We know we're overlapping at this point, so we can set the max separation distance to 0.
			// Numerically it is possible that GJK finds that the shapes are overlapping but EPA finds that they're separated.
			// In order to avoid this, we clamp the max separation distance to 1 so that we don't excessively inflate the shape,
			// but we still inflate it enough to avoid the case where EPA misses the collision.
			max_separation_distance = (1.0f < max_separation_distance ? 1.0f : max_separation_distance);

			// Get the support function
			if (mShape1IncCvxRadius == null)
				mShape1IncCvxRadius = mShape1.GetSupportFunction(ConvexShape.ESupportMode.IncludeConvexRadius, ref mBufferIncCvxRadius, mScale1);

			// Add convex radius
			AddConvexRadius<ConvexShape.Support> shape1_add_max_separation_distance = new AddConvexRadius<ConvexShape.Support>(mShape1IncCvxRadius, max_separation_distance);

			// Perform EPA step
			if (!pen_depth.GetPenetrationDepthStepEPA(ref shape1_add_max_separation_distance, ref triangle, mCollideShapeSettings.mPenetrationTolerance, out penetration_axis, out point1, out point2))
				return;
		}

		// Check if the penetration is bigger than the early out fraction
		float penetration_depth = (point2 - point1).Length() - max_separation_distance;
		if (-penetration_depth >= mCollector.GetEarlyOutFraction())
			return;

		// Correct point1 for the added separation distance
		float penetration_axis_len = penetration_axis.Length();
		if (penetration_axis_len > 0.0f)
			point1 -= penetration_axis * (max_separation_distance / penetration_axis_len);

		// Check if we have enabled active edge detection
		if (mCollideShapeSettings.mActiveEdgeMode == EActiveEdgeMode.CollideOnlyWithActive
			&& inActiveEdges != 0b111
			&& !triangle_degenerate) // Shouldn't take triangle normal if it's degenerate
		{
			// Convert the active edge velocity hint to local space
			Vec3 active_edge_movement_direction = mTransform1.Multiply3x3Transposed(mCollideShapeSettings.mActiveEdgeMovementDirection);

			// Update the penetration axis to account for active edges
			// Note that we flip the triangle normal as the penetration axis is pointing towards the triangle instead of away
			penetration_axis = ActiveEdges.FixNormal(v0, v1, v2, back_facing ? triangle_normal : -triangle_normal, inActiveEdges, point2, penetration_axis, active_edge_movement_direction);
		}

		// Convert to world space
		point1 = mTransform1 * point1;
		point2 = mTransform1 * point2;
		Vec3 penetration_axis_world = mTransform1.Multiply3x3(penetration_axis);

		// Create collision result
		CollideShapeResult result = new CollideShapeResult(point1, point2, penetration_axis_world, penetration_depth, mSubShapeID1, inSubShapeID2, TransformedShape.sGetBodyID(mCollector.GetContext()));

		// Gather faces
		if (mCollideShapeSettings.mCollectFacesMode == ECollectFacesMode.CollectFaces)
		{
			// Get supporting face of shape 1
			mShape1.GetSupportingFace(new SubShapeID(), -penetration_axis, mScale1, mTransform1, ref result.mShape1Face);

			// Get face of the triangle
			result.mShape2Face.resize(3);
			result.mShape2Face[0] = mTransform1 * v0;
			result.mShape2Face[1] = mTransform1 * v1;
			result.mShape2Face[2] = mTransform1 * v2;

			// When inside out, we need to swap the triangle winding
			if (mScaleSign2 < 0.0f)
				(result.mShape2Face[1], result.mShape2Face[2]) = (result.mShape2Face[2], result.mShape2Face[1]);
		}

		// Notify the collector
		mCollector.AddHit(result);
	}

	internal CollideShapeSettings mCollideShapeSettings;

	internal CollideShapeCollector mCollector;

	/// <summary>
	/// The shape that we're colliding with
	/// </summary>
	internal ConvexShape mShape1;

	/// <summary>
	/// The scale of the shape (in shape local space) of the shape we're colliding with
	/// </summary>
	internal Vec3 mScale1;

	/// <summary>
	/// The scale of the shape (in shape local space) of the shape we're colliding against
	/// </summary>
	internal Vec3 mScale2;

	/// <summary>
	/// Transform of the shape we're colliding with
	/// </summary>
	internal Mat44 mTransform1;

	/// <summary>
	/// Transform that takes a point in space of the colliding shape to the shape we're colliding with
	/// </summary>
	internal Mat44 mTransform2To1;

	/// <summary>
	/// Bounds of the colliding shape in local space
	/// </summary>
	internal AABox mBoundsOf1 = new AABox();

	/// <summary>
	/// Bounds of the colliding shape in space of shape we're colliding with
	/// </summary>
	internal AABox mBoundsOf1InSpaceOf2 = new AABox();

	/// <summary>
	/// Sub shape ID of colliding shape
	/// </summary>
	internal SubShapeID mSubShapeID1;

	/// <summary>
	/// Sign of the scale of object 2, -1 if object is inside out, 1 if not
	/// </summary>
	internal float mScaleSign2;

	/// <summary>
	/// Buffer that holds the support function data excluding convex radius
	/// </summary>
	internal ConvexShape.SupportBuffer mBufferExCvxRadius = ConvexShape.SupportBuffer.sFromThreadPool(); // Port: storage from this thread's pool, released in Dispose

	/// <summary>
	/// Buffer that holds the support function data including convex radius
	/// </summary>
	internal ConvexShape.SupportBuffer mBufferIncCvxRadius = ConvexShape.SupportBuffer.sFromThreadPool(); // Port: storage from this thread's pool, released in Dispose

	/// <summary>Port: the end of this object's scope in the source, where its SupportBuffer members go out of scope. Returns their storage to the thread's pool; the Support objects must not be used after this.</summary>
	public void Dispose()
	{
		mBufferIncCvxRadius.Release();
		mBufferExCvxRadius.Release();
	}

	/// <summary>
	/// Actual support function object excluding convex radius
	/// </summary>
	internal ConvexShape.Support? mShape1ExCvxRadius = null;

	/// <summary>
	/// Actual support function object including convex radius
	/// </summary>
	internal ConvexShape.Support? mShape1IncCvxRadius = null;
}
