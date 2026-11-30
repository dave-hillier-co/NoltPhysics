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
	public TransformedShape(RVec3Arg positionCOM, Quat rotation, Shape shape, in BodyID bodyID) : this(positionCOM, rotation, shape, bodyID, new SubShapeIDCreator()) { }

	public TransformedShape(RVec3Arg positionCOM, Quat rotation, Shape shape, in BodyID bodyID, in SubShapeIDCreator subShapeIDCreator)
	{
		ShapePositionCOM = positionCOM;
		ShapeRotation = rotation;
		Shape = shape;
		BodyID = bodyID;
		SubShapeIDCreator = subShapeIDCreator;
	}

	/// <summary>
	/// Cast a ray and find the closest hit. Returns true if it finds a hit. Hits further than hit.Fraction will not be considered and in this case hit will remain unmodified (and the function will return false).
	/// Convex objects will be treated as solid (meaning if the ray starts inside, you'll get a hit fraction of 0) and back face hits are returned.
	/// If you want the surface normal of the hit use GetWorldSpaceSurfaceNormal(hit.SubShapeID2, inRay.GetPointOnRay(hit.Fraction)) on this object.
	/// </summary>
	public readonly bool CastRay(in RRayCast inRay, ref RayCastResult hit)
	{
		if (Shape != null)
		{
			// Transform the ray to local space, note that this drops precision which is possible because we're in local space now
			RayCast ray = (RayCast)inRay.Transformed(GetInverseCenterOfMassTransform());

			// Scale the ray
			Vec3 invScale = GetShapeScale().Reciprocal();
			ray.Origin *= invScale;
			ray.Direction *= invScale;

			// Cast the ray on the shape
			SubShapeIDCreator subShapeId = SubShapeIDCreator;
			if (Shape.CastRay(ray, subShapeId, ref hit))
			{
				// Set body ID on the hit result
				hit.BodyID = BodyID;

				return true;
			}
		}

		return false;
	}

	/// <summary>
	/// Cast a ray, allows collecting multiple hits. Note that this version is more flexible but also slightly slower than the CastRay function that returns only a single hit.
	/// If you want the surface normal of the hit use GetWorldSpaceSurfaceNormal(collected sub shape ID, inRay.GetPointOnRay(collected fraction)) on this object.
	/// </summary>
	public readonly void CastRay(in RRayCast inRay, in RayCastSettings rayCastSettings, CastRayCollector collector, ShapeFilter shapeFilter = null)
	{
		shapeFilter ??= new ShapeFilter();

		if (Shape != null)
		{
			// Set the context on the collector and filter
				collector.SetContext(this);
			shapeFilter.BodyID2 = BodyID;

			// Transform the ray to local space, note that this drops precision which is possible because we're in local space now
			RayCast ray = (RayCast)inRay.Transformed(GetInverseCenterOfMassTransform());

			// Scale the ray
			Vec3 invScale = GetShapeScale().Reciprocal();
			ray.Origin *= invScale;
			ray.Direction *= invScale;

			// Cast the ray on the shape
			SubShapeIDCreator subShapeId = SubShapeIDCreator;
			Shape.CastRay(ray, rayCastSettings, subShapeId, collector, shapeFilter);
		}
	}

	/// <summary>
	/// Check if inPoint is inside any shapes. For this tests all shapes are treated as if they were solid.
	/// For a mesh shape, this test will only provide sensible information if the mesh is a closed manifold.
	/// For each shape that collides, collector will receive a hit
	/// </summary>
	public readonly void CollidePoint(RVec3Arg inPoint, CollidePointCollector collector, ShapeFilter shapeFilter = null)
	{
		shapeFilter ??= new ShapeFilter();

		if (Shape != null)
		{
			// Set the context on the collector and filter
				collector.SetContext(this);
			shapeFilter.BodyID2 = BodyID;

			// Transform and scale the point to local space
			Vec3 point = (Vec3)(GetInverseCenterOfMassTransform() * inPoint) / GetShapeScale();

			// Do point collide on the shape
			SubShapeIDCreator subShapeId = SubShapeIDCreator;
			Shape.CollidePoint(point, subShapeId, collector, shapeFilter);
		}
	}

	/// <summary>
	/// Collide a shape and report any hits to collector
	/// </summary>
	/// <param name="shape">Shape to test</param>
	/// <param name="shapeScale">Scale in local space of shape</param>
	/// <param name="centerOfMassTransform">Center of mass transform for the shape</param>
	/// <param name="collideShapeSettings">Settings</param>
	/// <param name="baseOffset">All hit results will be returned relative to this offset, can be zero to get results in world position, but when you're testing far from the origin you get better precision by picking a position that's closer e.g. ShapePositionCOM since floats are most accurate near the origin</param>
	/// <param name="collector">Collector that receives the hits</param>
	/// <param name="shapeFilter">Filter that allows you to reject collisions</param>
	public readonly void CollideShape(Shape shape, Vec3 shapeScale, RMat44Arg centerOfMassTransform, in CollideShapeSettings collideShapeSettings, RVec3Arg baseOffset, CollideShapeCollector collector, ShapeFilter shapeFilter = null)
	{
		shapeFilter ??= new ShapeFilter();

		if (Shape != null)
		{
			// Set the context on the collector and filter
				collector.SetContext(this);
			shapeFilter.BodyID2 = BodyID;

			SubShapeIDCreator subShapeId1 = new();
			SubShapeIDCreator subShapeId2 = SubShapeIDCreator;
			Mat44 transform1 = centerOfMassTransform.PostTranslated(-baseOffset).ToMat44();
			Mat44 transform2 = GetCenterOfMassTransform().PostTranslated(-baseOffset).ToMat44();
			CollisionDispatch.CollideShapeVsShape(shape, Shape, shapeScale, GetShapeScale(), transform1, transform2, subShapeId1, subShapeId2, collideShapeSettings, collector, shapeFilter);
		}
	}

	/// <summary>
	/// Cast a shape and report any hits to collector
	/// </summary>
	/// <param name="shapeCast">The shape cast and its position and direction</param>
	/// <param name="shapeCastSettings">Settings for the shape cast</param>
	/// <param name="baseOffset">All hit results will be returned relative to this offset, can be zero to get results in world position, but when you're testing far from the origin you get better precision by picking a position that's closer e.g. ShapePositionCOM or shapeCast.CenterOfMassStart.GetTranslation() since floats are most accurate near the origin</param>
	/// <param name="collector">Collector that receives the hits</param>
	/// <param name="shapeFilter">Filter that allows you to reject collisions</param>
	public readonly void CastShape(in RShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, RVec3Arg baseOffset, CastShapeCollector collector, ShapeFilter shapeFilter = null)
	{
		shapeFilter ??= new ShapeFilter();

		if (Shape != null)
		{
			// Set the context on the collector and filter
				collector.SetContext(this);
			shapeFilter.BodyID2 = BodyID;

			// Get the shape cast relative to the base offset and convert it to floats
			ShapeCast shape_cast = (ShapeCast)shapeCast.PostTranslated(-baseOffset);

			// Get center of mass of object we're casting against relative to the base offset and convert it to floats
			Mat44 centerOfMassTransform2 = GetCenterOfMassTransform().PostTranslated(-baseOffset).ToMat44();

			SubShapeIDCreator subShapeId1 = new();
			SubShapeIDCreator subShapeId2 = SubShapeIDCreator;
			CollisionDispatch.CastShapeVsShapeWorldSpace(shape_cast, shapeCastSettings, Shape, GetShapeScale(), shapeFilter, centerOfMassTransform2, subShapeId1, subShapeId2, collector);
		}
	}

	private class CollectTransformedShapes_MyCollector : TransformedShapeCollector
	{
		public CollectTransformedShapes_MyCollector(TransformedShapeCollector collector, RVec3 shapePositionCOM) :
			base(collector)
		{
			Collector = collector;
			ShapePositionCOM = shapePositionCOM;
		}

		public override void AddHit(in TransformedShape result)
		{
			// Apply the center of mass offset
			TransformedShape ts = result;
			ts.ShapePositionCOM += ShapePositionCOM;

			// Pass hit on to child collector
			Collector.AddHit(ts);

			// Update early out fraction based on child collector
			UpdateEarlyOutFraction(Collector.GetEarlyOutFraction());
		}

		public TransformedShapeCollector Collector;
		public RVec3 ShapePositionCOM;
	}

	/// <summary>
	/// Collect the leaf transformed shapes of all leaf shapes of this shape
	/// inBox is the world space axis aligned box which leaf shapes should collide with
	/// </summary>
	public readonly void CollectTransformedShapes(in AABox inBox, TransformedShapeCollector ioCollector, ShapeFilter shapeFilter = null)
	{
		shapeFilter ??= new ShapeFilter();

		if (Shape != null)
		{
			// Set the context on the collector
				ioCollector.SetContext(this);

			// Wrap the collector so we can add the center of mass precision, we do this to avoid losing precision because CollectTransformedShapes uses single precision floats
			TransformedShapeCollector collector = new CollectTransformedShapes_MyCollector(ioCollector, ShapePositionCOM);

			// Take box to local space for the shape
			AABox box = inBox;
			box.Translate(-ShapePositionCOM);

			Shape.CollectTransformedShapes(box, Vec3.Zero(), ShapeRotation, GetShapeScale(), SubShapeIDCreator, collector, shapeFilter);
		}
	}

	/// <summary>
	/// Use the context from Shape
	/// </summary>

	/// <summary>
	/// To start iterating over triangles, call this function first.
	/// To get the actual triangles call GetTrianglesNext.
	/// </summary>
	/// <param name="context">A temporary buffer and should remain untouched until the last call to GetTrianglesNext.</param>
	/// <param name="inBox">The world space bounding in which you want to get the triangles.</param>
	/// <param name="baseOffset">All hit results will be returned relative to this offset, can be zero to get results in world position, but when you're testing far from the origin you get better precision by picking a position that's closer e.g. inBox.GetCenter() since floats are most accurate near the origin</param>
	public readonly void GetTrianglesStart(ref Shape.GetTrianglesContext context, in AABox inBox, RVec3Arg baseOffset)
	{
		if (Shape != null)
		{
			// Take box to local space for the shape
			AABox box = inBox;
			box.Translate(-baseOffset);

			Shape.GetTrianglesStart(ref context, box, (Vec3)(ShapePositionCOM - baseOffset), ShapeRotation, GetShapeScale());
		}
	}

	/// <summary>
	/// Call this repeatedly to get all triangles in the box.
	/// triangleVertices should be large enough to hold 3 * maxTrianglesRequested entries
	/// materials (if it is not null) should contain maxTrianglesRequested entries
	/// The function returns the amount of triangles that it found (which will be &lt;= inMaxTrianglesRequested), or 0 if there are no more triangles.
	/// Note that the function can return a value &lt; inMaxTrianglesRequested and still have more triangles to process (triangles can be returned in blocks)
	/// Note that the function may return triangles outside of the requested box, only coarse culling is performed on the returned triangles
	/// </summary>
	public readonly int GetTrianglesNext(ref Shape.GetTrianglesContext context, int maxTrianglesRequested, Span<Float3> triangleVertices, PhysicsMaterial[] materials = null)
	{
		if (Shape != null)
			return Shape.GetTrianglesNext(ref context, maxTrianglesRequested, triangleVertices, materials);
		else
			return 0;
	}

	/// <summary>
	/// Get/set the scale of the shape as a Vec3
	/// </summary>
	public readonly Vec3 GetShapeScale() => Vec3.LoadFloat3Unsafe(ShapeScale);
	public void SetShapeScale(Vec3 scale) => scale.StoreFloat3(out ShapeScale);

	/// <summary>
	/// Calculates the transform for this shape's center of mass (excluding scale)
	/// </summary>
	public readonly RMat44 GetCenterOfMassTransform() => RMat44.RotationTranslation(ShapeRotation, ShapePositionCOM);

	/// <summary>
	/// Calculates the inverse of the transform for this shape's center of mass (excluding scale)
	/// </summary>
	public readonly RMat44 GetInverseCenterOfMassTransform() => RMat44.InverseRotationTranslation(ShapeRotation, ShapePositionCOM);

	/// <summary>
	/// Sets the world transform (including scale) of this transformed shape (not from the center of mass but in the space the shape was created)
	/// </summary>
	public void SetWorldTransform(RVec3Arg position, Quat rotation, Vec3 scale)
	{
		ShapePositionCOM = position + rotation * (scale * Shape.GetCenterOfMass());
		ShapeRotation = rotation;
		SetShapeScale(scale);
	}

	/// <summary>
	/// Sets the world transform (including scale) of this transformed shape (not from the center of mass but in the space the shape was created)
	/// </summary>
	public void SetWorldTransform(RMat44Arg transform)
	{
		Vec3 scale;
		RMat44 rotTrans = transform.Decompose(out scale);
		SetWorldTransform(rotTrans.GetTranslation(), rotTrans.GetQuaternion(), scale);
	}

	/// <summary>
	/// Calculates the world transform including scale of this shape (not from the center of mass but in the space the shape was created)
	/// </summary>
	public readonly RMat44 GetWorldTransform()
	{
		RMat44 transform = RMat44.Rotation(ShapeRotation).PreScaled(GetShapeScale());
		transform.SetTranslation(ShapePositionCOM - transform.Multiply3x3(Shape.GetCenterOfMass()));
		return transform;
	}

	/// <summary>
	/// Get the world space bounding box for this transformed shape
	/// </summary>
	public readonly AABox GetWorldSpaceBounds() => Shape != null ? Shape.GetWorldSpaceBounds(GetCenterOfMassTransform(), GetShapeScale()) : new AABox();

	/// <summary>
	/// Make subShapeID relative to Shape. When SubShapeIDCreator is not empty, this is needed in order to get the correct path to the sub shape.
	/// </summary>
	public readonly SubShapeID MakeSubShapeIDRelativeToShape(in SubShapeID subShapeID)
	{
		// Take off the sub shape ID part that comes from SubShapeIDCreator and validate that it is the same
		SubShapeID subShapeId = new();
		uint numBitsWritten = SubShapeIDCreator.NumBitsWritten;
#if JPH_ENABLE_ASSERTS
		uint rootId = subShapeID.PopID(numBitsWritten, out subShapeId);
		JPH.Assert(rootId == (SubShapeIDCreator.ID.Value & (uint)((1 << (int)numBitsWritten) - 1)));
#else
		subShapeID.PopID(numBitsWritten, out subShapeId);
#endif
		return subShapeId;
	}

	/// <summary>
	/// Get surface normal of a particular sub shape and its world space surface position on this body.
	/// Note: When you have a CollideShapeResult or ShapeCastResult you should use -PenetrationAxis.Normalized() as contact normal as GetWorldSpaceSurfaceNormal will only return face normals (and not vertex or edge normals).
	/// </summary>
	public readonly Vec3 GetWorldSpaceSurfaceNormal(in SubShapeID subShapeID, RVec3Arg position)
	{
		RMat44 invCom = GetInverseCenterOfMassTransform();
		Vec3 scale = GetShapeScale(); // See comment at ScaledShape.GetSurfaceNormal for the math behind the scaling of the normal
		return invCom.Multiply3x3Transposed(Shape.GetSurfaceNormal(MakeSubShapeIDRelativeToShape(subShapeID), (Vec3)(invCom * position) / scale) / scale).Normalized();
	}

	/// <summary>
	/// Get the vertices of the face that faces direction the most (includes any convex radius). Note that this function can only return faces of
	/// convex shapes or triangles, which is why a sub shape ID to get to that leaf must be provided.
	/// </summary>
	/// <param name="subShapeID">Sub shape ID of target shape</param>
	/// <param name="direction">Direction that the face should be facing (in world space)</param>
	/// <param name="baseOffset">The vertices will be returned relative to this offset, can be zero to get results in world position, but when you're testing far from the origin you get better precision by picking a position that's closer e.g. ShapePositionCOM since floats are most accurate near the origin</param>
	/// <param name="vertices">Resulting face. Note the returned face can have a single point if the shape doesn't have polygons to return (e.g. because it's a sphere). The face will be returned in world space.</param>
	public readonly void GetSupportingFace(in SubShapeID subShapeID, Vec3 direction, RVec3Arg baseOffset, ref StaticArray<Vec3, Storage_32<Vec3>> vertices)
	{
		Mat44 com = GetCenterOfMassTransform().PostTranslated(-baseOffset).ToMat44();
		Shape.GetSupportingFace(MakeSubShapeIDRelativeToShape(subShapeID), com.Multiply3x3Transposed(direction), GetShapeScale(), com, ref vertices);
	}

	/// <summary>
	/// Get material of a particular sub shape
	/// </summary>
	public readonly PhysicsMaterial GetMaterial(in SubShapeID subShapeID) => Shape.GetMaterial(MakeSubShapeIDRelativeToShape(subShapeID));

	/// <summary>
	/// Get the user data of a particular sub shape
	/// </summary>
	public readonly ulong GetSubShapeUserData(in SubShapeID subShapeID) => Shape.GetSubShapeUserData(MakeSubShapeIDRelativeToShape(subShapeID));

	/// <summary>
	/// Get the direct child sub shape and its transform for a sub shape ID.
	/// </summary>
	/// <param name="subShapeID">Sub shape ID that indicates the path to the leaf shape</param>
	/// <param name="remainder">The remainder of the sub shape ID after removing the sub shape</param>
	/// <returns>Direct child sub shape and its transform, note that the body ID and sub shape ID will be invalid</returns>
	public readonly TransformedShape GetSubShapeTransformedShape(in SubShapeID subShapeID, out SubShapeID remainder)
	{
		TransformedShape ts = Shape.GetSubShapeTransformedShape(subShapeID, Vec3.Zero(), ShapeRotation, GetShapeScale(), out remainder);
		ts.ShapePositionCOM += ShapePositionCOM;
		return ts;
	}

	/// <summary>
	/// Helper function to return the body id from a transformed shape. If the transformed shape is null an invalid body ID will be returned.
	/// </summary>
	public static BodyID GetBodyID(in TransformedShape ts) => ts.Shape != null ? ts.BodyID : new BodyID();

	/// <summary>
	/// Center of mass world position of the shape
	/// </summary>
	public RVec3 ShapePositionCOM;

	/// <summary>
	/// Rotation of the shape
	/// </summary>
	public Quat ShapeRotation;

	/// <summary>
	/// The shape itself
	/// </summary>
	public Shape Shape;

	/// <summary>
	/// Not stored as Vec3 to get a nicely packed structure
	/// </summary>
	public Float3 ShapeScale = new(1, 1, 1);

	/// <summary>
	/// Optional body ID from which this shape comes
	/// </summary>
	public BodyID BodyID = new();

	/// <summary>
	/// Optional sub shape ID creator for the shape (can be used when expanding compound shapes into multiple transformed shapes)
	/// </summary>
	public SubShapeIDCreator SubShapeIDCreator;
}

// static_assert(sizeof(void *) != 8 || JPH_RVECTOR_ALIGNMENT < 16 || sizeof(TransformedShape) == JPH_IF_SINGLE_PRECISION_ELSE(64, 96), "Not properly packed");
// static_assert(alignof(TransformedShape) == max(JPH_VECTOR_ALIGNMENT, JPH_RVECTOR_ALIGNMENT), "Not properly aligned");
