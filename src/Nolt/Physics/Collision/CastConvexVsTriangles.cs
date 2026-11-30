// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Collision detection helper that casts a convex object vs one or more triangles
/// </summary>
public struct CastConvexVsTriangles
{
	/// <summary>
	/// Parameterless constructor required by C# because the source has default member initialisers
	/// </summary>
	public CastConvexVsTriangles()
	{
	}

	/// <summary>
	/// Constructor
	/// @param inShapeCast The shape to cast against the triangles and its start and direction
	/// @param inShapeCastSettings Settings for performing the cast
	/// @param inScale Local space scale for the shape to cast against (scales relative to its center of mass).
	/// @param inCenterOfMassTransform2 Is the center of mass transform of shape 2 (excluding scale), this is used to provide a transform to the shape cast result so that local quantities can be transformed into world space.
	/// @param inSubShapeIDCreator1 Class that tracks the current sub shape ID for the casting shape
	/// @param ioCollector The collector that receives the results.
	/// </summary>
	public CastConvexVsTriangles(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Vec3Arg scale, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, CastShapeCollector collector)
	{
		mShapeCast = shapeCast;
		mShapeCastSettings = shapeCastSettings;
		mCenterOfMassTransform2 = centerOfMassTransform2;
		mScale = scale;
		mSubShapeIDCreator1 = subShapeIDCreator1;
		mCollector = collector;

		JPH.Assert(shapeCast.mShape.GetType() == EShapeType.Convex);

		// Determine if shape is inside out or not
		mScaleSign = ScaleHelpers.IsInsideOut(scale) ? -1.0f : 1.0f;
	}

	/// <summary>
	/// Cast convex object with a single triangle
	/// @param inV0 , inV1 , inV2: CCW triangle vertices
	/// @param inActiveEdges bit 0 = edge v0..v1 is active, bit 1 = edge v1..v2 is active, bit 2 = edge v2..v0 is active
	/// An active edge is an edge that is not connected to another triangle in such a way that it is impossible to collide with the edge
	/// @param inSubShapeID2 The sub shape ID for the triangle
	/// </summary>
	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
	public void Cast(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2, uint8 activeEdges, in SubShapeID subShapeID2)
	{
		// Scale triangle
		Vec3 v0 = mScale * inV0;
		Vec3 v1 = mScale * inV1;
		Vec3 v2 = mScale * inV2;

		// Calculate triangle normal
		Vec3 triangleNormal = mScaleSign * (v1 - v0).Cross(v2 - v0);

		// Backface check
		bool backFacing = triangleNormal.Dot(mShapeCast.mDirection) > 0.0f;
		if (mShapeCastSettings.mBackFaceModeTriangles == EBackFaceMode.IgnoreBackFaces && backFacing)
			return;

		// Create triangle support function
		TriangleConvexSupport triangle = new(v0, v1, v2);

		// Check if we already created the cast shape support function
		if (mSupport == null)
		{
			// Determine if we want to use the actual shape or a shrunken shape with convex radius
			ConvexShape.ESupportMode supportMode = mShapeCastSettings.mUseShrunkenShapeAndConvexRadius ? ConvexShape.ESupportMode.ExcludeConvexRadius : ConvexShape.ESupportMode.Default;

			// Create support function
			mSupport = (JPH.sStaticCast<ConvexShape>(mShapeCast.mShape)).GetSupportFunction(supportMode, ref mSupportBuffer, mShapeCast.mScale);
		}

		System.Runtime.CompilerServices.Unsafe.SkipInit(out EPAPenetrationDepth epa); epa.Init(); // Port: the source leaves the GJK simplex arrays uninitialised, a constructed struct zeroes them (228 bytes) per call
		float fraction = mCollector.GetEarlyOutFraction();
		Vec3 contactPointA = new(), contactPointB = new(), contactNormal = new();
		if (epa.CastShape(mShapeCast.mCenterOfMassStart, mShapeCast.mDirection, mShapeCastSettings.mCollisionTolerance, mShapeCastSettings.mPenetrationTolerance, mSupport, ref triangle, mSupport.GetConvexRadius() + mShapeCastSettings.mExtraConvexRadius, 0.0f, mShapeCastSettings.mReturnDeepestPoint, ref fraction, ref contactPointA, ref contactPointB, ref contactNormal))
		{
			// Check if we have enabled active edge detection
			if (mShapeCastSettings.mActiveEdgeMode == EActiveEdgeMode.CollideOnlyWithActive
				&& activeEdges != 0b111
				&& !triangleNormal.IsNearZero()) // Shouldn't take triangle normal if it's degenerate
			{
				// Convert the active edge velocity hint to local space
				Vec3 activeEdgeMovementDirection = mCenterOfMassTransform2.Multiply3x3Transposed(mShapeCastSettings.mActiveEdgeMovementDirection);

				// Update the contact normal to account for active edges
				// Note that we flip the triangle normal as the penetration axis is pointing towards the triangle instead of away
				contactNormal = ActiveEdges.FixNormal(v0, v1, v2, backFacing ? triangleNormal : -triangleNormal, activeEdges, contactPointB, contactNormal, activeEdgeMovementDirection);
			}

			// Convert to world space
			contactPointA = mCenterOfMassTransform2 * contactPointA;
			contactPointB = mCenterOfMassTransform2 * contactPointB;
			Vec3 contactNormalWorld = mCenterOfMassTransform2.Multiply3x3(contactNormal);

			// Its a hit, store the sub shape id's
			ShapeCastResult result = new(fraction, contactPointA, contactPointB, contactNormalWorld, backFacing, mSubShapeIDCreator1.GetID(), subShapeID2, TransformedShape.sGetBodyID(mCollector.GetContext()));

			// Early out if this hit is deeper than the collector's early out value
			if (fraction == 0.0f && -result.mPenetrationDepth >= mCollector.GetEarlyOutFraction())
				return;

			// Gather faces
			if (mShapeCastSettings.mCollectFacesMode == ECollectFacesMode.CollectFaces)
			{
				// Get supporting face of shape 1
				Mat44 transform1To2 = mShapeCast.mCenterOfMassStart;
				transform1To2.SetTranslation(transform1To2.GetTranslation() + fraction * mShapeCast.mDirection);
				(JPH.sStaticCast<ConvexShape>(mShapeCast.mShape)).GetSupportingFace(new SubShapeID(), transform1To2.Multiply3x3Transposed(-contactNormal), mShapeCast.mScale, mCenterOfMassTransform2 * transform1To2, ref result.mShape1Face);

				// Get face of the triangle
				result.mShape2Face.resize(3);
				result.mShape2Face[0] = mCenterOfMassTransform2 * v0;
				result.mShape2Face[1] = mCenterOfMassTransform2 * v1;
				result.mShape2Face[2] = mCenterOfMassTransform2 * v2;

				// When inside out, we need to swap the triangle winding
				if (mScaleSign < 0.0f)
					(result.mShape2Face[1], result.mShape2Face[2]) = (result.mShape2Face[2], result.mShape2Face[1]);
			}

			mCollector.AddHit(result);
		}
	}

	internal ShapeCast mShapeCast;

	internal ShapeCastSettings mShapeCastSettings;

	internal Mat44 mCenterOfMassTransform2;

	internal Vec3 mScale;

	internal SubShapeIDCreator mSubShapeIDCreator1;

	internal CastShapeCollector mCollector;

	/// <summary>
	/// Buffer that holds the support function of the cast shape
	/// </summary>
	private ConvexShape.SupportBuffer mSupportBuffer = ConvexShape.SupportBuffer.sFromThreadPool(); // Port: storage from this thread's pool, released in Dispose

	/// <summary>Port: the end of this object's scope in the source, where its SupportBuffer members go out of scope. Returns their storage to the thread's pool; the Support objects must not be used after this.</summary>
	public void Dispose() => mSupportBuffer.Release();

	/// <summary>
	/// Support function of the cast shape
	/// </summary>
	private ConvexShape.Support mSupport = null;

	/// <summary>
	/// Sign of the scale, -1 if object is inside out, 1 if not
	/// </summary>
	private readonly float mScaleSign;
}
