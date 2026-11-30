// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Collision detection helper that casts a sphere vs one or more triangles
/// </summary>
public struct CastSphereVsTriangles
{
	/// <summary>
	/// Constructor
	/// @param inShapeCast The sphere to cast against the triangles and its start and direction
	/// @param inShapeCastSettings Settings for performing the cast
	/// @param inScale Local space scale for the shape to cast against (scales relative to its center of mass).
	/// @param inCenterOfMassTransform2 Is the center of mass transform of shape 2 (excluding scale), this is used to provide a transform to the shape cast result so that local quantities can be transformed into world space.
	/// @param inSubShapeIDCreator1 Class that tracks the current sub shape ID for the casting shape
	/// @param ioCollector The collector that receives the results.
	/// </summary>
	public CastSphereVsTriangles(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Vec3Arg scale, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, CastShapeCollector collector)
	{
		mStart = shapeCast.mCenterOfMassStart.GetTranslation();
		mDirection = shapeCast.mDirection;
		mShapeCastSettings = shapeCastSettings;
		mCenterOfMassTransform2 = centerOfMassTransform2;
		mScale = scale;
		mSubShapeIDCreator1 = subShapeIDCreator1;
		mCollector = collector;

		// Cast to sphere shape
		JPH.Assert(shapeCast.mShape.GetSubType() == EShapeSubType.Sphere);
		SphereShape sphere = JPH.sStaticCast<SphereShape>(shapeCast.mShape);

		// Scale the radius
		mRadius = sphere.GetRadius() * MathF.Abs(shapeCast.mScale.GetX()) + shapeCastSettings.mExtraConvexRadius;

		// Determine if shape is inside out or not
		mScaleSign = ScaleHelpers.IsInsideOut(scale) ? -1.0f : 1.0f;
	}

	/// <summary>
	/// Cast sphere with a single triangle
	/// @param inV0 , inV1 , inV2: CCW triangle vertices
	/// @param inActiveEdges bit 0 = edge v0..v1 is active, bit 1 = edge v1..v2 is active, bit 2 = edge v2..v0 is active
	/// An active edge is an edge that is not connected to another triangle in such a way that it is impossible to collide with the edge
	/// @param inSubShapeID2 The sub shape ID for the triangle
	/// </summary>
	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
	public void Cast(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2, uint8 activeEdges, in SubShapeID subShapeID2)
	{
		// Scale triangle and make it relative to the start of the cast
		Vec3 v0 = mScale * inV0 - mStart;
		Vec3 v1 = mScale * inV1 - mStart;
		Vec3 v2 = mScale * inV2 - mStart;

		// Calculate triangle normal
		Vec3 triangleNormal = mScaleSign * (v1 - v0).Cross(v2 - v0);
		float triangleNormalLen = triangleNormal.Length();
		bool triangleDegenerate = triangleNormalLen < 1.0e-6f;
		if (!triangleDegenerate)
			triangleNormal /= triangleNormalLen;

		// Backface check
		float normalDotDirection = triangleNormal.Dot(mDirection);
		bool backFacing = normalDotDirection > 0.0f;
		if (mShapeCastSettings.mBackFaceModeTriangles == EBackFaceMode.IgnoreBackFaces && backFacing)
			return;

		// Test if distance between the sphere and plane of triangle is smaller or equal than the radius.
		// For a degenerate triangle, we cannot test a hit against the triangle plane, so we check only if there is an initial collision
		if (MathF.Abs(v0.Dot(triangleNormal)) <= mRadius || triangleDegenerate)
		{
			// Check if the sphere intersects at the start of the cast
			uint32 closestFeature;
			Vec3 q = ClosestPoint.GetClosestPointOnTriangle(v0, v1, v2, out closestFeature);
			float qLenSq = q.LengthSq();
			if (qLenSq <= Square(mRadius))
			{
				// Early out if this hit is deeper than the collector's early out value
				float qLen = Sqrt(qLenSq);
				float penetrationDepth = mRadius - qLen;
				if (-penetrationDepth >= mCollector.GetEarlyOutFraction())
					return;

				// Generate contact point
				Vec3 contactNormal = qLen > 0.0f ? q / qLen : Vec3.sAxisY();
				Vec3 contactPointA = q + contactNormal * penetrationDepth;
				Vec3 contactPointB = q;
				AddHitWithActiveEdgeDetection(v0, v1, v2, backFacing, triangleNormal, activeEdges, subShapeID2, 0.0f, contactPointA, contactPointB, contactNormal);
				return;
			}
		}
		else
		{
			// Check if cast is not parallel to the plane of the triangle
			float absNormalDotDirection = MathF.Abs(normalDotDirection);
			if (absNormalDotDirection > 1.0e-6f)
			{
				// Calculate the point on the sphere that will hit the triangle's plane first and calculate a fraction where it will do so
				Vec3 d = Sign(normalDotDirection) * mRadius * triangleNormal;
				float planeIntersection = (v0 - d).Dot(triangleNormal) / normalDotDirection;

				// Check if sphere will hit in the interval that we're interested in
				if (planeIntersection * absNormalDotDirection < -mRadius	// Sphere hits the plane before the sweep, cannot intersect
					|| planeIntersection >= mCollector.GetEarlyOutFraction())	// Sphere hits the plane after the sweep / early out fraction, cannot intersect
					return;

				// We can only report an interior hit if we're hitting the plane during our sweep and not before
				if (planeIntersection >= 0.0f)
				{
					// Calculate the point of contact on the plane
					Vec3 p = d + planeIntersection * mDirection;

					// Check if this is an interior point
					float u, v, w;
					if (ClosestPoint.GetBaryCentricCoordinates(v0 - p, v1 - p, v2 - p, out u, out v, out w)
						&& u >= 0.0f && v >= 0.0f && w >= 0.0f)
					{
						// Interior point, we found the collision point. We don't need to check active edges.
						AddHit(backFacing, subShapeID2, planeIntersection, p, p, backFacing ? triangleNormal : -triangleNormal);
						return;
					}
				}
			}
		}

		// Test 3 edges
		float fraction = RayCylinder(mDirection, v0, v1, mRadius);
		fraction = RayCylinder(mDirection, v1, v2, mRadius) < fraction ? RayCylinder(mDirection, v1, v2, mRadius) : fraction;
		fraction = RayCylinder(mDirection, v2, v0, mRadius) < fraction ? RayCylinder(mDirection, v2, v0, mRadius) : fraction;

		// Test 3 vertices
		fraction = RaySphere(Vec3.sZero(), mDirection, v0, mRadius) < fraction ? RaySphere(Vec3.sZero(), mDirection, v0, mRadius) : fraction;
		fraction = RaySphere(Vec3.sZero(), mDirection, v1, mRadius) < fraction ? RaySphere(Vec3.sZero(), mDirection, v1, mRadius) : fraction;
		fraction = RaySphere(Vec3.sZero(), mDirection, v2, mRadius) < fraction ? RaySphere(Vec3.sZero(), mDirection, v2, mRadius) : fraction;

		// Check if we have a collision
		JPH.Assert(fraction >= 0.0f);
		if (fraction < mCollector.GetEarlyOutFraction())
		{
			// Calculate the center of the sphere at the point of contact
			Vec3 p = fraction * mDirection;

			// Get contact point and normal
			uint32 closestFeature;
			Vec3 q = ClosestPoint.GetClosestPointOnTriangle(v0 - p, v1 - p, v2 - p, out closestFeature);
			// The distance between p and the triangle should be mRadius, but for very long casts,
			// floating point accuracy can become low enough so that p is on the plane and q is zero.
			// For a degenerate triangle we don't have a triangle normal, so we fall back to the cast direction
			Vec3 contactNormal = q.NormalizedOr(triangleDegenerate ? mDirection : (backFacing ? triangleNormal : -triangleNormal));
			Vec3 contactPointAb = p + q;
			AddHitWithActiveEdgeDetection(v0, v1, v2, backFacing, triangleNormal, activeEdges, subShapeID2, fraction, contactPointAb, contactPointAb, contactNormal);
		}
	}

	/// <summary>
	/// Starting location of the sphere
	/// </summary>
	internal Vec3 mStart;

	/// <summary>
	/// Direction and length of movement of sphere
	/// </summary>
	internal Vec3 mDirection;

	/// <summary>
	/// Scaled radius of sphere
	/// </summary>
	internal float mRadius;

	internal ShapeCastSettings mShapeCastSettings;

	internal Mat44 mCenterOfMassTransform2;

	internal Vec3 mScale;

	internal SubShapeIDCreator mSubShapeIDCreator1;

	internal CastShapeCollector mCollector;

	private readonly void AddHit(bool backFacing, in SubShapeID subShapeID2, float fraction, Vec3Arg contactPointA, Vec3Arg contactPointB, Vec3Arg contactNormal)
	{
		// Convert to world space
		Vec3 contact_point_a = mCenterOfMassTransform2 * (mStart + contactPointA);
		Vec3 contact_point_b = mCenterOfMassTransform2 * (mStart + contactPointB);
		Vec3 contactNormalWorld = mCenterOfMassTransform2.Multiply3x3(contactNormal);

		// Its a hit, store the sub shape id's
		ShapeCastResult result = new(fraction, contact_point_a, contact_point_b, contactNormalWorld, backFacing, mSubShapeIDCreator1.GetID(), subShapeID2, TransformedShape.sGetBodyID(mCollector.GetContext()));

		// Note: We don't gather faces here because that's only useful if both shapes have a face. Since the sphere always has only 1 contact point, the manifold is always a point.

		mCollector.AddHit(result);
	}

	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
	private void AddHitWithActiveEdgeDetection(Vec3Arg v0, Vec3Arg v1, Vec3Arg v2, bool backFacing, Vec3Arg triangleNormal, uint8 activeEdges, in SubShapeID subShapeID2, float fraction, Vec3Arg contactPointA, Vec3Arg contactPointB, Vec3Arg contactNormal)
	{
		// Check if we have enabled active edge detection
		Vec3 contact_normal = contactNormal;
		if (mShapeCastSettings.mActiveEdgeMode == EActiveEdgeMode.CollideOnlyWithActive
			&& activeEdges != 0b111
			&& !triangleNormal.IsNearZero()) // Shouldn't take triangle normal if it's degenerate
		{
			// Convert the active edge velocity hint to local space
			Vec3 activeEdgeMovementDirection = mCenterOfMassTransform2.Multiply3x3Transposed(mShapeCastSettings.mActiveEdgeMovementDirection);

			// Update the contact normal to account for active edges
			// Note that we flip the triangle normal as the penetration axis is pointing towards the triangle instead of away
			contact_normal = ActiveEdges.FixNormal(v0, v1, v2, backFacing ? triangleNormal : -triangleNormal, activeEdges, contactPointB, contactNormal, activeEdgeMovementDirection);
		}

		AddHit(backFacing, subShapeID2, fraction, contactPointA, contactPointB, contact_normal);
	}

	// This is a simplified version of the ray cylinder test from: Real Time Collision Detection - Christer Ericson
	// Chapter 5.3.7, page 194-197. Some conditions have been removed as we're not interested in hitting the caps of the cylinder.
	// Note that the ray origin is assumed to be the origin here.
	private readonly float RayCylinder(Vec3Arg rayDirection, Vec3Arg cylinderA, Vec3Arg cylinderB, float radius)
	{
		// Calculate cylinder axis
		Vec3 axis = cylinderB - cylinderA;

		// Make ray start relative to cylinder side A (moving cylinder A to the origin)
		Vec3 start = -cylinderA;

		// Test if segment is fully on the A side of the cylinder
		float startDotAxis = start.Dot(axis);
		float directionDotAxis = rayDirection.Dot(axis);
		float endDotAxis = startDotAxis + directionDotAxis;
		if (startDotAxis < 0.0f && endDotAxis < 0.0f)
			return FLT_MAX;

		// Test if segment is fully on the B side of the cylinder
		float axisLenSq = axis.LengthSq();
		if (startDotAxis > axisLenSq && endDotAxis > axisLenSq)
			return FLT_MAX;

		// Calculate a, b and c, the factors for quadratic equation
		// We're basically solving the ray: x = start + direction * t
		// The closest point to x on the segment A B is: w = (x . axis) * axis / (axis . axis)
		// The distance between x and w should be radius: (x - w) . (x - w) = radius^2
		// Solving this gives the following:
		float a = axisLenSq * rayDirection.LengthSq() - Square(directionDotAxis);
		if (MathF.Abs(a) < 1.0e-6f)
			return FLT_MAX; // Segment runs parallel to cylinder axis, stop processing, we will either hit at fraction = 0 or we'll hit a vertex
		float b = axisLenSq * start.Dot(rayDirection) - directionDotAxis * startDotAxis; // should be multiplied by 2, instead we'll divide a and c by 2 when we solve the quadratic equation
		float c = axisLenSq * (start.LengthSq() - Square(radius)) - Square(startDotAxis);
		float det = DifferenceOfProducts(b, b, a, c); // normally 4 * a * c but since both a and c need to be divided by 2 we lose the 4
		if (det < 0.0f)
			return FLT_MAX; // No solution to quadratic equation

		// Solve fraction t where the ray hits the cylinder
		float t = -(b + Sqrt(det)) / a; // normally divided by 2 * a but since a should be divided by 2 we lose the 2
		if (t < 0.0f || t > 1.0f)
			return FLT_MAX; // Intersection lies outside segment
		if (startDotAxis + t * directionDotAxis < 0.0f || startDotAxis + t * directionDotAxis > axisLenSq)
			return FLT_MAX; // Intersection outside the end point of the cylinder, stop processing, we will possibly hit a vertex
		return t;
	}

	/// <summary>
	/// Sign of the scale, -1 if object is inside out, 1 if not
	/// </summary>
	private readonly float mScaleSign;
}
