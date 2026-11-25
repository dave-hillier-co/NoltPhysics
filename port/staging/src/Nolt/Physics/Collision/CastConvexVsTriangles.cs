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
	public CastConvexVsTriangles(in ShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, Vec3Arg inScale, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, ref CastShapeCollector ioCollector)
	{
		mShapeCast = inShapeCast;
		mShapeCastSettings = inShapeCastSettings;
		mCenterOfMassTransform2 = inCenterOfMassTransform2;
		mScale = inScale;
		mSubShapeIDCreator1 = inSubShapeIDCreator1;
		mCollector = ioCollector;

		JPH.Assert(inShapeCast.mShape.GetType() == EShapeType.Convex);

		// Determine if shape is inside out or not
		mScaleSign = ScaleHelpers.IsInsideOut(inScale) ? -1.0f : 1.0f;
	}

	/// <summary>
	/// Cast convex object with a single triangle
	/// @param inV0 , inV1 , inV2: CCW triangle vertices
	/// @param inActiveEdges bit 0 = edge v0..v1 is active, bit 1 = edge v1..v2 is active, bit 2 = edge v2..v0 is active
	/// An active edge is an edge that is not connected to another triangle in such a way that it is impossible to collide with the edge
	/// @param inSubShapeID2 The sub shape ID for the triangle
	/// </summary>
	public void Cast(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2, uint8 inActiveEdges, in SubShapeID inSubShapeID2)
	{
		// Scale triangle
		Vec3 v0 = mScale * inV0;
		Vec3 v1 = mScale * inV1;
		Vec3 v2 = mScale * inV2;

		// Calculate triangle normal
		Vec3 triangle_normal = mScaleSign * (v1 - v0).Cross(v2 - v0);

		// Backface check
		bool back_facing = triangle_normal.Dot(mShapeCast.mDirection) > 0.0f;
		if (mShapeCastSettings.mBackFaceModeTriangles == EBackFaceMode.IgnoreBackFaces && back_facing)
			return;

		// Create triangle support function
		TriangleConvexSupport triangle = new TriangleConvexSupport(v0, v1, v2);

		// Check if we already created the cast shape support function
		if (mSupport == null)
		{
			// Determine if we want to use the actual shape or a shrunken shape with convex radius
			ConvexShape.ESupportMode support_mode = mShapeCastSettings.mUseShrunkenShapeAndConvexRadius ? ConvexShape.ESupportMode.ExcludeConvexRadius : ConvexShape.ESupportMode.Default;

			// Create support function
			mSupport = ((ConvexShape)mShapeCast.mShape).GetSupportFunction(support_mode, mSupportBuffer, mShapeCast.mScale);
		}

		EPAPenetrationDepth epa = new EPAPenetrationDepth();
		float fraction = mCollector.GetEarlyOutFraction();
		Vec3 contact_point_a, contact_point_b, contact_normal;
		if (epa.CastShape(mShapeCast.mCenterOfMassStart, mShapeCast.mDirection, mShapeCastSettings.mCollisionTolerance, mShapeCastSettings.mPenetrationTolerance, mSupport, triangle, mSupport.GetConvexRadius() + mShapeCastSettings.mExtraConvexRadius, 0.0f, mShapeCastSettings.mReturnDeepestPoint, fraction, contact_point_a, contact_point_b, contact_normal))
		{
			// Check if we have enabled active edge detection
			if (mShapeCastSettings.mActiveEdgeMode == EActiveEdgeMode.CollideOnlyWithActive
				&& inActiveEdges != 0b111
				&& !triangle_normal.IsNearZero()) // Shouldn't take triangle normal if it's degenerate
			{
				// Convert the active edge velocity hint to local space
				Vec3 active_edge_movement_direction = mCenterOfMassTransform2.Multiply3x3Transposed(mShapeCastSettings.mActiveEdgeMovementDirection);

				// Update the contact normal to account for active edges
				// Note that we flip the triangle normal as the penetration axis is pointing towards the triangle instead of away
				contact_normal = ActiveEdges.FixNormal(v0, v1, v2, back_facing ? triangle_normal : -triangle_normal, inActiveEdges, contact_point_b, contact_normal, active_edge_movement_direction);
			}

			// Convert to world space
			contact_point_a = mCenterOfMassTransform2 * contact_point_a;
			contact_point_b = mCenterOfMassTransform2 * contact_point_b;
			Vec3 contact_normal_world = mCenterOfMassTransform2.Multiply3x3(contact_normal);

			// Its a hit, store the sub shape id's
			ShapeCastResult result = new ShapeCastResult(fraction, contact_point_a, contact_point_b, contact_normal_world, back_facing, mSubShapeIDCreator1.GetID(), inSubShapeID2, TransformedShape.sGetBodyID(mCollector.GetContext()));

			// Early out if this hit is deeper than the collector's early out value
			if (fraction == 0.0f && -result.mPenetrationDepth >= mCollector.GetEarlyOutFraction())
				return;

			// Gather faces
			if (mShapeCastSettings.mCollectFacesMode == ECollectFacesMode.CollectFaces)
			{
				// Get supporting face of shape 1
				Mat44 transform_1_to_2 = mShapeCast.mCenterOfMassStart;
				transform_1_to_2.SetTranslation(transform_1_to_2.GetTranslation() + fraction * mShapeCast.mDirection);
				((ConvexShape)mShapeCast.mShape).GetSupportingFace(new SubShapeID(), transform_1_to_2.Multiply3x3Transposed(-contact_normal), mShapeCast.mScale, mCenterOfMassTransform2 * transform_1_to_2, result.mShape1Face);

				// Get face of the triangle
				// PORT-TODO(type): Array<T> resize and indexing are not covered by a type map entry for this unit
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

	// PORT-TODO(other): protected is not valid on a C# struct member and no convention covers struct access levels
	// PORT-TODO(other): const ShapeCast & field of a struct; a C# struct cannot hold a reference field
	protected ShapeCast mShapeCast;

	// PORT-TODO(other): const ShapeCastSettings & field of a struct; a C# struct cannot hold a reference field
	protected ShapeCastSettings mShapeCastSettings;

	// PORT-TODO(other): protected is not valid on a C# struct member and no convention covers struct access levels
	protected Mat44 mCenterOfMassTransform2;

	// PORT-TODO(other): protected is not valid on a C# struct member and no convention covers struct access levels
	protected Vec3 mScale;

	// PORT-TODO(other): protected is not valid on a C# struct member and no convention covers struct access levels
	protected SubShapeIDCreator mSubShapeIDCreator1;

	// PORT-TODO(type): kind of CollisionCollector is not in the brief; reference to a collector is taken as a plain reference
	// PORT-TODO(other): protected is not valid on a C# struct member and no convention covers struct access levels
	protected CastShapeCollector mCollector;

	/// <summary>
	/// Buffer that holds the support function of the cast shape
	/// </summary>
	private ConvexShape.SupportBuffer mSupportBuffer;

	/// <summary>
	/// Support function of the cast shape
	/// </summary>
	private ConvexShape.Support mSupport = null;

	/// <summary>
	/// Sign of the scale, -1 if object is inside out, 1 if not
	/// </summary>
	private float mScaleSign;
}
