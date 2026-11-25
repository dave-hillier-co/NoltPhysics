// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Temporary data structure that contains a shape and a transform.
/// This structure can be obtained from a body (e.g. after a broad phase query) under lock protection.
/// The lock can then be released and collision detection operations can be safely performed since
/// the class takes a reference on the shape and does not use anything from the body anymore.
/// </summary>
public struct TransformedShape
{
	/// <summary>
	/// Constructor
	/// </summary>
	public TransformedShape() { }

	/// <summary>
	/// Constructor
	/// </summary>
	public TransformedShape(RVec3Arg inPositionCOM, QuatArg inRotation, Shape inShape, in BodyID inBodyID, in SubShapeIDCreator inSubShapeIDCreator = default)
	{
		mShapePositionCOM = inPositionCOM;
		mShapeRotation = inRotation;
		mShape = inShape;
		mBodyID = inBodyID;
		mSubShapeIDCreator = inSubShapeIDCreator;
	}

	/// <summary>
	/// Cast a ray and find the closest hit. Returns true if it finds a hit. Hits further than ioHit.mFraction will not be considered and in this case ioHit will remain unmodified (and the function will return false).
	/// Convex objects will be treated as solid (meaning if the ray starts inside, you'll get a hit fraction of 0) and back face hits are returned.
	/// If you want the surface normal of the hit use GetWorldSpaceSurfaceNormal(ioHit.mSubShapeID2, inRay.GetPointOnRay(ioHit.mFraction)) on this object.
	/// </summary>
	public readonly bool CastRay(in RRayCast inRay, ref RayCastResult ioHit)
	{
		if (mShape != null)
		{
			// Transform the ray to local space, note that this drops precision which is possible because we're in local space now
			RayCast ray = new RayCast(inRay.Transformed(GetInverseCenterOfMassTransform()));

			// Scale the ray
			Vec3 inv_scale = GetShapeScale().Reciprocal();
			ray.mOrigin *= inv_scale;
			ray.mDirection *= inv_scale;

			// Cast the ray on the shape
			SubShapeIDCreator sub_shape_id = mSubShapeIDCreator;
			if (mShape.CastRay(ray, sub_shape_id, ioHit))
			{
				// Set body ID on the hit result
				ioHit.mBodyID = mBodyID;

				return true;
			}
		}

		return false;
	}

	/// <summary>
	/// Cast a ray, allows collecting multiple hits. Note that this version is more flexible but also slightly slower than the CastRay function that returns only a single hit.
	/// If you want the surface normal of the hit use GetWorldSpaceSurfaceNormal(collected sub shape ID, inRay.GetPointOnRay(collected fraction)) on this object.
	/// </summary>
	// PORT-TODO(other): C++ default argument is a new ShapeFilter; a C# default value must be a constant, so the null default needs a caller-side or overload fix
	public readonly void CastRay(in RRayCast inRay, in RayCastSettings inRayCastSettings, ref CastRayCollector ioCollector, ShapeFilter inShapeFilter = null)
	{
		if (mShape != null)
		{
			// Set the context on the collector and filter
			// PORT-TODO(type): SetContext receives a pointer to this struct; a struct this cannot be passed as an object reference
			ioCollector.SetContext(this);
			inShapeFilter.mBodyID2 = mBodyID;

			// Transform the ray to local space, note that this drops precision which is possible because we're in local space now
			RayCast ray = new RayCast(inRay.Transformed(GetInverseCenterOfMassTransform()));

			// Scale the ray
			Vec3 inv_scale = GetShapeScale().Reciprocal();
			ray.mOrigin *= inv_scale;
			ray.mDirection *= inv_scale;

			// Cast the ray on the shape
			SubShapeIDCreator sub_shape_id = mSubShapeIDCreator;
			mShape.CastRay(ray, inRayCastSettings, sub_shape_id, ioCollector, inShapeFilter);
		}
	}

	/// <summary>
	/// Check if inPoint is inside any shapes. For this tests all shapes are treated as if they were solid.
	/// For a mesh shape, this test will only provide sensible information if the mesh is a closed manifold.
	/// For each shape that collides, ioCollector will receive a hit
	/// </summary>
	// PORT-TODO(other): C++ default argument is a new ShapeFilter; a C# default value must be a constant, so the null default needs a caller-side or overload fix
	public readonly void CollidePoint(RVec3Arg inPoint, ref CollidePointCollector ioCollector, ShapeFilter inShapeFilter = null)
	{
		if (mShape != null)
		{
			// Set the context on the collector and filter
			// PORT-TODO(type): SetContext receives a pointer to this struct; a struct this cannot be passed as an object reference
			ioCollector.SetContext(this);
			inShapeFilter.mBodyID2 = mBodyID;

			// Transform and scale the point to local space
			Vec3 point = (Vec3)(GetInverseCenterOfMassTransform() * inPoint) / GetShapeScale();

			// Do point collide on the shape
			SubShapeIDCreator sub_shape_id = mSubShapeIDCreator;
			mShape.CollidePoint(point, sub_shape_id, ioCollector, inShapeFilter);
		}
	}

	/// <summary>
	/// Collide a shape and report any hits to ioCollector
	/// @param inShape Shape to test
	/// @param inShapeScale Scale in local space of shape
	/// @param inCenterOfMassTransform Center of mass transform for the shape
	/// @param inCollideShapeSettings Settings
	/// @param inBaseOffset All hit results will be returned relative to this offset, can be zero to get results in world position, but when you're testing far from the origin you get better precision by picking a position that's closer e.g. mShapePositionCOM since floats are most accurate near the origin
	/// @param ioCollector Collector that receives the hits
	/// @param inShapeFilter Filter that allows you to reject collisions
	/// </summary>
	// PORT-TODO(other): C++ default argument is a new ShapeFilter; a C# default value must be a constant, so the null default needs a caller-side or overload fix
	public readonly void CollideShape(Shape inShape, Vec3Arg inShapeScale, RMat44Arg inCenterOfMassTransform, in CollideShapeSettings inCollideShapeSettings, RVec3Arg inBaseOffset, ref CollideShapeCollector ioCollector, ShapeFilter inShapeFilter = null)
	{
		if (mShape != null)
		{
			// Set the context on the collector and filter
			// PORT-TODO(type): SetContext receives a pointer to this struct; a struct this cannot be passed as an object reference
			ioCollector.SetContext(this);
			inShapeFilter.mBodyID2 = mBodyID;

			SubShapeIDCreator sub_shape_id1 = new SubShapeIDCreator();
			SubShapeIDCreator sub_shape_id2 = mSubShapeIDCreator;
			Mat44 transform1 = inCenterOfMassTransform.PostTranslated(-inBaseOffset).ToMat44();
			Mat44 transform2 = GetCenterOfMassTransform().PostTranslated(-inBaseOffset).ToMat44();
			CollisionDispatch.sCollideShapeVsShape(inShape, mShape, inShapeScale, GetShapeScale(), transform1, transform2, sub_shape_id1, sub_shape_id2, inCollideShapeSettings, ioCollector, inShapeFilter);
		}
	}

	/// <summary>
	/// Cast a shape and report any hits to ioCollector
	/// @param inShapeCast The shape cast and its position and direction
	/// @param inShapeCastSettings Settings for the shape cast
	/// @param inBaseOffset All hit results will be returned relative to this offset, can be zero to get results in world position, but when you're testing far from the origin you get better precision by picking a position that's closer e.g. mShapePositionCOM or inShapeCast.mCenterOfMassStart.GetTranslation() since floats are most accurate near the origin
	/// @param ioCollector Collector that receives the hits
	/// @param inShapeFilter Filter that allows you to reject collisions
	/// </summary>
	// PORT-TODO(other): C++ default argument is a new ShapeFilter; a C# default value must be a constant, so the null default needs a caller-side or overload fix
	public readonly void CastShape(in RShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, RVec3Arg inBaseOffset, ref CastShapeCollector ioCollector, ShapeFilter inShapeFilter = null)
	{
		if (mShape != null)
		{
			// Set the context on the collector and filter
			// PORT-TODO(type): SetContext receives a pointer to this struct; a struct this cannot be passed as an object reference
			ioCollector.SetContext(this);
			inShapeFilter.mBodyID2 = mBodyID;

			// Get the shape cast relative to the base offset and convert it to floats
			ShapeCast shape_cast = new ShapeCast(inShapeCast.PostTranslated(-inBaseOffset));

			// Get center of mass of object we're casting against relative to the base offset and convert it to floats
			Mat44 center_of_mass_transform2 = GetCenterOfMassTransform().PostTranslated(-inBaseOffset).ToMat44();

			SubShapeIDCreator sub_shape_id1 = new SubShapeIDCreator();
			SubShapeIDCreator sub_shape_id2 = mSubShapeIDCreator;
			CollisionDispatch.sCastShapeVsShapeWorldSpace(shape_cast, inShapeCastSettings, mShape, GetShapeScale(), inShapeFilter, center_of_mass_transform2, sub_shape_id1, sub_shape_id2, ioCollector);
		}
	}

	private class CollectTransformedShapes_MyCollector : TransformedShapeCollector
	{
		public CollectTransformedShapes_MyCollector(ref TransformedShapeCollector ioCollector, RVec3 inShapePositionCOM) :
			base(ioCollector)
		{
			mCollector = ioCollector;
			mShapePositionCOM = inShapePositionCOM;
		}

		public override void AddHit(in TransformedShape inResult)
		{
			// Apply the center of mass offset
			TransformedShape ts = inResult;
			ts.mShapePositionCOM += mShapePositionCOM;

			// Pass hit on to child collector
			mCollector.AddHit(ts);

			// Update early out fraction based on child collector
			UpdateEarlyOutFraction(mCollector.GetEarlyOutFraction());
		}

		public TransformedShapeCollector mCollector;
		public RVec3 mShapePositionCOM;
	}

	/// <summary>
	/// Collect the leaf transformed shapes of all leaf shapes of this shape
	/// inBox is the world space axis aligned box which leaf shapes should collide with
	/// </summary>
	// PORT-TODO(other): C++ default argument is a new ShapeFilter; a C# default value must be a constant, so the null default needs a caller-side or overload fix
	public readonly void CollectTransformedShapes(in AABox inBox, ref TransformedShapeCollector ioCollector, ShapeFilter inShapeFilter = null)
	{
		if (mShape != null)
		{
			// Set the context on the collector
			// PORT-TODO(type): SetContext receives a pointer to this struct; a struct this cannot be passed as an object reference
			ioCollector.SetContext(this);

			// Wrap the collector so we can add the center of mass precision, we do this to avoid losing precision because CollectTransformedShapes uses single precision floats
			CollectTransformedShapes_MyCollector collector = new CollectTransformedShapes_MyCollector(ref ioCollector, mShapePositionCOM);

			// Take box to local space for the shape
			AABox box = inBox;
			box.Translate(-mShapePositionCOM);

			mShape.CollectTransformedShapes(box, Vec3.sZero(), mShapeRotation, GetShapeScale(), mSubShapeIDCreator, collector, inShapeFilter);
		}
	}

	/// <summary>
	/// Use the context from Shape
	/// </summary>
	// using GetTrianglesContext = Shape::GetTrianglesContext;

	/// <summary>
	/// To start iterating over triangles, call this function first.
	/// To get the actual triangles call GetTrianglesNext.
	/// @param ioContext A temporary buffer and should remain untouched until the last call to GetTrianglesNext.
	/// @param inBox The world space bounding in which you want to get the triangles.
	/// @param inBaseOffset All hit results will be returned relative to this offset, can be zero to get results in world position, but when you're testing far from the origin you get better precision by picking a position that's closer e.g. inBox.GetCenter() since floats are most accurate near the origin
	/// </summary>
	public readonly void GetTrianglesStart(ref GetTrianglesContext ioContext, in AABox inBox, RVec3Arg inBaseOffset)
	{
		if (mShape != null)
		{
			// Take box to local space for the shape
			AABox box = inBox;
			box.Translate(-inBaseOffset);

			mShape.GetTrianglesStart(ioContext, box, (Vec3)(mShapePositionCOM - inBaseOffset), mShapeRotation, GetShapeScale());
		}
	}

	/// <summary>
	/// Call this repeatedly to get all triangles in the box.
	/// outTriangleVertices should be large enough to hold 3 * inMaxTriangleRequested entries
	/// outMaterials (if it is not null) should contain inMaxTrianglesRequested entries
	/// The function returns the amount of triangles that it found (which will be &lt;= inMaxTrianglesRequested), or 0 if there are no more triangles.
	/// Note that the function can return a value &lt; inMaxTrianglesRequested and still have more triangles to process (triangles can be returned in blocks)
	/// Note that the function may return triangles outside of the requested box, only coarse culling is performed on the returned triangles
	/// </summary>
	public readonly int GetTrianglesNext(ref GetTrianglesContext ioContext, int inMaxTrianglesRequested, Span<Float3> outTriangleVertices, Span<PhysicsMaterial> outMaterials = default)
	{
		if (mShape != null)
			return mShape.GetTrianglesNext(ioContext, inMaxTrianglesRequested, outTriangleVertices, outMaterials);
		else
			return 0;
	}

	/// <summary>
	/// Get/set the scale of the shape as a Vec3
	/// </summary>
	public readonly Vec3 GetShapeScale() { return Vec3.sLoadFloat3Unsafe(mShapeScale); }
	public void SetShapeScale(Vec3Arg inScale) { inScale.StoreFloat3(mShapeScale); }

	/// <summary>
	/// Calculates the transform for this shape's center of mass (excluding scale)
	/// </summary>
	public readonly RMat44 GetCenterOfMassTransform() { return RMat44.sRotationTranslation(mShapeRotation, mShapePositionCOM); }

	/// <summary>
	/// Calculates the inverse of the transform for this shape's center of mass (excluding scale)
	/// </summary>
	public readonly RMat44 GetInverseCenterOfMassTransform() { return RMat44.sInverseRotationTranslation(mShapeRotation, mShapePositionCOM); }

	/// <summary>
	/// Sets the world transform (including scale) of this transformed shape (not from the center of mass but in the space the shape was created)
	/// </summary>
	public void SetWorldTransform(RVec3Arg inPosition, QuatArg inRotation, Vec3Arg inScale)
	{
		mShapePositionCOM = inPosition + inRotation * (inScale * mShape.GetCenterOfMass());
		mShapeRotation = inRotation;
		SetShapeScale(inScale);
	}

	/// <summary>
	/// Sets the world transform (including scale) of this transformed shape (not from the center of mass but in the space the shape was created)
	/// </summary>
	public void SetWorldTransform(RMat44Arg inTransform)
	{
		Vec3 scale;
		RMat44 rot_trans = inTransform.Decompose(scale);
		SetWorldTransform(rot_trans.GetTranslation(), rot_trans.GetQuaternion(), scale);
	}

	/// <summary>
	/// Calculates the world transform including scale of this shape (not from the center of mass but in the space the shape was created)
	/// </summary>
	public readonly RMat44 GetWorldTransform()
	{
		RMat44 transform = RMat44.sRotation(mShapeRotation).PreScaled(GetShapeScale());
		transform.SetTranslation(mShapePositionCOM - transform.Multiply3x3(mShape.GetCenterOfMass()));
		return transform;
	}

	/// <summary>
	/// Get the world space bounding box for this transformed shape
	/// </summary>
	public readonly AABox GetWorldSpaceBounds() { return mShape != null ? mShape.GetWorldSpaceBounds(GetCenterOfMassTransform(), GetShapeScale()) : new AABox(); }

	/// <summary>
	/// Make inSubShapeID relative to mShape. When mSubShapeIDCreator is not empty, this is needed in order to get the correct path to the sub shape.
	/// </summary>
	public readonly SubShapeID MakeSubShapeIDRelativeToShape(in SubShapeID inSubShapeID)
	{
		// Take off the sub shape ID part that comes from mSubShapeIDCreator and validate that it is the same
		SubShapeID sub_shape_id = new SubShapeID();
		uint num_bits_written = mSubShapeIDCreator.GetNumBitsWritten();
#if JPH_ENABLE_ASSERTS
		uint32 root_id = inSubShapeID.PopID(num_bits_written, sub_shape_id);
		JPH.Assert(root_id == (mSubShapeIDCreator.GetID().GetValue() & (uint)((1 << (int)num_bits_written) - 1)));
#else
		inSubShapeID.PopID(num_bits_written, sub_shape_id);
#endif
		return sub_shape_id;
	}

	/// <summary>
	/// Get surface normal of a particular sub shape and its world space surface position on this body.
	/// Note: When you have a CollideShapeResult or ShapeCastResult you should use -mPenetrationAxis.Normalized() as contact normal as GetWorldSpaceSurfaceNormal will only return face normals (and not vertex or edge normals).
	/// </summary>
	public readonly Vec3 GetWorldSpaceSurfaceNormal(in SubShapeID inSubShapeID, RVec3Arg inPosition)
	{
		RMat44 inv_com = GetInverseCenterOfMassTransform();
		Vec3 scale = GetShapeScale(); // See comment at ScaledShape::GetSurfaceNormal for the math behind the scaling of the normal
		return inv_com.Multiply3x3Transposed(mShape.GetSurfaceNormal(MakeSubShapeIDRelativeToShape(inSubShapeID), (Vec3)(inv_com * inPosition) / scale) / scale).Normalized();
	}

	/// <summary>
	/// Get the vertices of the face that faces inDirection the most (includes any convex radius). Note that this function can only return faces of
	/// convex shapes or triangles, which is why a sub shape ID to get to that leaf must be provided.
	/// @param inSubShapeID Sub shape ID of target shape
	/// @param inDirection Direction that the face should be facing (in world space)
	/// @param inBaseOffset The vertices will be returned relative to this offset, can be zero to get results in world position, but when you're testing far from the origin you get better precision by picking a position that's closer e.g. mShapePositionCOM since floats are most accurate near the origin
	/// @param outVertices Resulting face. Note the returned face can have a single point if the shape doesn't have polygons to return (e.g. because it's a sphere). The face will be returned in world space.
	/// </summary>
	public readonly void GetSupportingFace(in SubShapeID inSubShapeID, Vec3Arg inDirection, RVec3Arg inBaseOffset, ref StaticArray<Vec3, 32> outVertices)
	{
		Mat44 com = GetCenterOfMassTransform().PostTranslated(-inBaseOffset).ToMat44();
		mShape.GetSupportingFace(MakeSubShapeIDRelativeToShape(inSubShapeID), com.Multiply3x3Transposed(inDirection), GetShapeScale(), com, outVertices);
	}

	/// <summary>
	/// Get material of a particular sub shape
	/// </summary>
	public readonly PhysicsMaterial GetMaterial(in SubShapeID inSubShapeID)
	{
		return mShape.GetMaterial(MakeSubShapeIDRelativeToShape(inSubShapeID));
	}

	/// <summary>
	/// Get the user data of a particular sub shape
	/// </summary>
	public readonly uint64 GetSubShapeUserData(in SubShapeID inSubShapeID)
	{
		return mShape.GetSubShapeUserData(MakeSubShapeIDRelativeToShape(inSubShapeID));
	}

	/// <summary>
	/// Get the direct child sub shape and its transform for a sub shape ID.
	/// @param inSubShapeID Sub shape ID that indicates the path to the leaf shape
	/// @param outRemainder The remainder of the sub shape ID after removing the sub shape
	/// @return Direct child sub shape and its transform, note that the body ID and sub shape ID will be invalid
	/// </summary>
	public readonly TransformedShape GetSubShapeTransformedShape(in SubShapeID inSubShapeID, out SubShapeID outRemainder)
	{
		TransformedShape ts = mShape.GetSubShapeTransformedShape(inSubShapeID, Vec3.sZero(), mShapeRotation, GetShapeScale(), outRemainder);
		ts.mShapePositionCOM += mShapePositionCOM;
		return ts;
	}

	/// <summary>
	/// Helper function to return the body id from a transformed shape. If the transformed shape is null an invalid body ID will be returned.
	/// </summary>
	// PORT-TODO(type): pointer to struct TransformedShape that is tested against nullptr; Nullable<T> copies, so the nullable form needs a decision
	public static BodyID sGetBodyID(in TransformedShape inTS) { return inTS != null ? inTS.mBodyID : new BodyID(); }

	/// <summary>
	/// Center of mass world position of the shape
	/// </summary>
	public RVec3 mShapePositionCOM;

	/// <summary>
	/// Rotation of the shape
	/// </summary>
	public Quat mShapeRotation;

	/// <summary>
	/// The shape itself
	/// </summary>
	public Shape mShape;

	/// <summary>
	/// Not stored as Vec3 to get a nicely packed structure
	/// </summary>
	public Float3 mShapeScale = new Float3(1, 1, 1);

	/// <summary>
	/// Optional body ID from which this shape comes
	/// </summary>
	public BodyID mBodyID;

	/// <summary>
	/// Optional sub shape ID creator for the shape (can be used when expanding compound shapes into multiple transformed shapes)
	/// </summary>
	public SubShapeIDCreator mSubShapeIDCreator;
}

// static_assert(sizeof(void *) != 8 || JPH_RVECTOR_ALIGNMENT < 16 || sizeof(TransformedShape) == JPH_IF_SINGLE_PRECISION_ELSE(64, 96), "Not properly packed");
// static_assert(alignof(TransformedShape) == max(JPH_VECTOR_ALIGNMENT, JPH_RVECTOR_ALIGNMENT), "Not properly aligned");
