// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Class that constructs an OffsetCenterOfMassShape
/// </summary>
public sealed class OffsetCenterOfMassShapeSettings : DecoratedShapeSettings
{
	/// <summary>
	/// Constructor
	/// </summary>
	public OffsetCenterOfMassShapeSettings() { }

	/// <summary>
	/// Construct with shape settings, can be serialized.
	/// </summary>
	public OffsetCenterOfMassShapeSettings(Vec3Arg offset, ShapeSettings shape) : base(shape)
	{
		mOffset = offset;
	}

	/// <summary>
	/// Variant that uses a concrete shape, which means this object cannot be serialized.
	/// </summary>
	public OffsetCenterOfMassShapeSettings(Vec3Arg offset, Shape shape) : base(shape)
	{
		mOffset = offset;
	}

	// See: ShapeSettings
	public override Result<Shape> Create()
	{
		if (mCachedResult.IsEmpty())
		{
			Shape shape = new OffsetCenterOfMassShape(this, out mCachedResult);
		}
		return mCachedResult;
	}

	/// <summary>
	/// Offset to be applied to the center of mass of the child shape
	/// </summary>
	[Serialize(0)]
	public Vec3 mOffset;
}

/// <summary>
/// This shape will shift the center of mass of a child shape, it can e.g. be used to lower the center of mass of an unstable object like a boat to make it stable
/// </summary>
public sealed class OffsetCenterOfMassShape : DecoratedShape
{
	/// <summary>
	/// Constructor
	/// </summary>
	public OffsetCenterOfMassShape() : base(EShapeSubType.OffsetCenterOfMass) { }

	public OffsetCenterOfMassShape(OffsetCenterOfMassShapeSettings settings, out Result<Shape> result) : base(EShapeSubType.OffsetCenterOfMass, settings, out result)
	{
		_offset = settings.mOffset;

		if (result.HasError())
			return;

		result.Set(this);
	}

	public OffsetCenterOfMassShape(Shape shape, Vec3Arg offset) : base(EShapeSubType.OffsetCenterOfMass, shape)
	{
		_offset = offset;
	}

	/// <summary>
	/// Access the offset that is applied to the center of mass
	/// </summary>
	public Vec3 GetOffset() => _offset;

	// See Shape::GetCenterOfMass
	public override Vec3 GetCenterOfMass() => mInnerShape.GetCenterOfMass() + _offset;

	// See Shape::GetLocalBounds
	public override AABox GetLocalBounds()
	{
		AABox bounds = mInnerShape.GetLocalBounds();
		bounds.mMin -= _offset;
		bounds.mMax -= _offset;
		return bounds;
	}

	// See Shape::GetWorldSpaceBounds
	public override AABox GetWorldSpaceBounds(Mat44Arg centerOfMassTransform, Vec3Arg scale) => mInnerShape.GetWorldSpaceBounds(centerOfMassTransform.PreTranslated(-scale * _offset), scale);
	// using Shape::GetWorldSpaceBounds;

	// See Shape::GetInnerRadius
	public override float GetInnerRadius() => mInnerShape.GetInnerRadius();

	// See Shape::GetMassProperties
	public override MassProperties GetMassProperties()
	{
		MassProperties mp = mInnerShape.GetMassProperties();
		mp.Translate(_offset);
		return mp;
	}

	// See Shape::GetSubShapeTransformedShape
	public override TransformedShape GetSubShapeTransformedShape(in SubShapeID subShapeID, Vec3Arg positionCOM, QuatArg rotation, Vec3Arg scale, out SubShapeID remainder)
	{
		// We don't use any bits in the sub shape ID
		remainder = subShapeID;

		TransformedShape ts = new((RVec3)(positionCOM - rotation * (scale * _offset)), rotation, mInnerShape, new BodyID());
		ts.SetShapeScale(scale);
		return ts;
	}

	// See Shape::GetSurfaceNormal
	public override Vec3 GetSurfaceNormal(in SubShapeID subShapeID, Vec3Arg localSurfacePosition) =>
		// Transform surface position to local space and pass call on
		mInnerShape.GetSurfaceNormal(subShapeID, localSurfacePosition + _offset);

	// See Shape::GetSupportingFace
	public override void GetSupportingFace(in SubShapeID subShapeID, Vec3Arg direction, Vec3Arg scale, Mat44Arg centerOfMassTransform, ref StaticArray<Vec3, Storage_32<Vec3>> vertices) => mInnerShape.GetSupportingFace(subShapeID, direction, scale, centerOfMassTransform.PreTranslated(-scale * _offset), ref vertices);

	// See Shape::GetSubmergedVolume
	public override void GetSubmergedVolume(Mat44Arg centerOfMassTransform, Vec3Arg scale, in Plane surface, out float totalVolume, out float submergedVolume, out Vec3 centerOfBuoyancy
#if JPH_DEBUG_RENDERER
		, RVec3Arg baseOffset
#endif
	)
	{
		mInnerShape.GetSubmergedVolume(centerOfMassTransform.PreTranslated(-scale * _offset), scale, surface, out totalVolume, out submergedVolume, out centerOfBuoyancy
#if JPH_DEBUG_RENDERER
			, baseOffset
#endif
		);
	}

#if JPH_DEBUG_RENDERER
	// See Shape::Draw
	public override void Draw(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3Arg scale, ColorArg color, bool useMaterialColors, bool drawWireframe)
	{
		mInnerShape.Draw(renderer, centerOfMassTransform.PreTranslated(-scale * _offset), scale, color, useMaterialColors, drawWireframe);
	}

	// See Shape::DrawGetSupportFunction
	public override void DrawGetSupportFunction(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3Arg scale, ColorArg color, bool drawSupportDirection)
	{
		mInnerShape.DrawGetSupportFunction(renderer, centerOfMassTransform.PreTranslated(-scale * _offset), scale, color, drawSupportDirection);
	}

	// See Shape::DrawGetSupportingFace
	public override void DrawGetSupportingFace(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3Arg scale)
	{
		mInnerShape.DrawGetSupportingFace(renderer, centerOfMassTransform.PreTranslated(-scale * _offset), scale);
	}
#endif // JPH_DEBUG_RENDERER

	// See Shape::CastRay
	public override bool CastRay(in RayCast inRay, in SubShapeIDCreator subShapeIDCreator, ref RayCastResult hit)
	{
		// Transform the ray to local space
		RayCast ray = inRay;
		ray.mOrigin += _offset;

		return mInnerShape.CastRay(ray, subShapeIDCreator, ref hit);
	}

	public override void CastRay(in RayCast inRay, in RayCastSettings rayCastSettings, in SubShapeIDCreator subShapeIDCreator, CastRayCollector collector, ShapeFilter shapeFilter = null)
	{
		shapeFilter ??= new ShapeFilter();

		// Test shape filter
		if (!shapeFilter.ShouldCollide(this, subShapeIDCreator.GetID()))
			return;

		// Transform the ray to local space
		RayCast ray = inRay;
		ray.mOrigin += _offset;

		mInnerShape.CastRay(ray, rayCastSettings, subShapeIDCreator, collector, shapeFilter);
	}

	// See: Shape::CollidePoint
	public override void CollidePoint(Vec3Arg point, in SubShapeIDCreator subShapeIDCreator, CollidePointCollector collector, ShapeFilter shapeFilter = null)
	{
		shapeFilter ??= new ShapeFilter();

		// Test shape filter
		if (!shapeFilter.ShouldCollide(this, subShapeIDCreator.GetID()))
			return;

		// Pass the point on to the inner shape in local space
		mInnerShape.CollidePoint(point + _offset, subShapeIDCreator, collector, shapeFilter);
	}

	// See: Shape::CollideSoftBodyVertices
	public override void CollideSoftBodyVertices(Mat44Arg centerOfMassTransform, Vec3Arg scale, in CollideSoftBodyVertexIterator vertices, uint numVertices, int collidingShapeIndex) => mInnerShape.CollideSoftBodyVertices(centerOfMassTransform.PreTranslated(-scale * _offset), scale, vertices, numVertices, collidingShapeIndex);

	// See Shape::CollectTransformedShapes
	public override void CollectTransformedShapes(in AABox box, Vec3Arg positionCOM, QuatArg rotation, Vec3Arg scale, in SubShapeIDCreator subShapeIDCreator, TransformedShapeCollector collector, ShapeFilter shapeFilter)
	{
		// Test shape filter
		if (!shapeFilter.ShouldCollide(this, subShapeIDCreator.GetID()))
			return;

		mInnerShape.CollectTransformedShapes(box, positionCOM - rotation * (scale * _offset), rotation, scale, subShapeIDCreator, collector, shapeFilter);
	}

	// See Shape::TransformShape
	public override void TransformShape(Mat44Arg centerOfMassTransform, TransformedShapeCollector collector) => mInnerShape.TransformShape(centerOfMassTransform.PreTranslated(-_offset), collector);

	// See Shape::GetTrianglesStart
	public override void GetTrianglesStart(ref GetTrianglesContext context, in AABox box, Vec3Arg positionCOM, QuatArg rotation, Vec3Arg scale) => JPH.Assert(false, "Cannot call on non-leaf shapes, use CollectTransformedShapes to collect the leaves first!");

	// See Shape::GetTrianglesNext
	public override int GetTrianglesNext(ref GetTrianglesContext context, int maxTrianglesRequested, Span<Float3> triangleVertices, Span<PhysicsMaterial> materials = default)
	{
		JPH.Assert(false, "Cannot call on non-leaf shapes, use CollectTransformedShapes to collect the leaves first!");
		return 0;
	}

	// See Shape
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(_offset);
	}

	// See Shape::GetStats
	public override Stats GetStats() => new Stats((size_t)Unsafe.SizeOf<OffsetCenterOfMassShape>(), 0);

	// See Shape::GetVolume
	public override float GetVolume() => mInnerShape.GetVolume();

	// Register shape functions with the registry
	public static unsafe void sRegister()
	{
		ref ShapeFunctions f = ref ShapeFunctions.sGet(EShapeSubType.OffsetCenterOfMass);
		f.mConstruct = () => new OffsetCenterOfMassShape();
		f.mColor = Color.sCyan;

		foreach (EShapeSubType s in sAllSubShapeTypes)
		{
			CollisionDispatch.sRegisterCollideShape(EShapeSubType.OffsetCenterOfMass, s, &sCollideOffsetCenterOfMassVsShape);
			CollisionDispatch.sRegisterCollideShape(s, EShapeSubType.OffsetCenterOfMass, &sCollideShapeVsOffsetCenterOfMass);
			CollisionDispatch.sRegisterCastShape(EShapeSubType.OffsetCenterOfMass, s, &sCastOffsetCenterOfMassVsShape);
			CollisionDispatch.sRegisterCastShape(s, EShapeSubType.OffsetCenterOfMass, &sCastShapeVsOffsetCenterOfMass);
		}
	}

	// See: Shape::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref _offset);
	}

	// Helper functions called by CollisionDispatch
	private static void sCollideOffsetCenterOfMassVsShape(Shape inShape1, Shape shape2, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
	{
		JPH.Assert(inShape1.GetSubType() == EShapeSubType.OffsetCenterOfMass);
		OffsetCenterOfMassShape shape1 = JPH.sStaticCast<OffsetCenterOfMassShape>(inShape1);

		CollisionDispatch.sCollideShapeVsShape(shape1.mInnerShape, shape2, scale1, scale2, centerOfMassTransform1.PreTranslated(-scale1 * shape1._offset), centerOfMassTransform2, subShapeIDCreator1, subShapeIDCreator2, collideShapeSettings, collector, shapeFilter);
	}

	private static void sCollideShapeVsOffsetCenterOfMass(Shape shape1, Shape inShape2, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
	{
		JPH.Assert(inShape2.GetSubType() == EShapeSubType.OffsetCenterOfMass);
		OffsetCenterOfMassShape shape2 = JPH.sStaticCast<OffsetCenterOfMassShape>(inShape2);

		CollisionDispatch.sCollideShapeVsShape(shape1, shape2.mInnerShape, scale1, scale2, centerOfMassTransform1, centerOfMassTransform2.PreTranslated(-scale2 * shape2._offset), subShapeIDCreator1, subShapeIDCreator2, collideShapeSettings, collector, shapeFilter);
	}

	private static void sCastOffsetCenterOfMassVsShape(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Shape shape, Vec3Arg scale, ShapeFilter shapeFilter, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
	{
		// Fetch offset center of mass shape from cast shape
		JPH.Assert(shapeCast.mShape.GetSubType() == EShapeSubType.OffsetCenterOfMass);
		OffsetCenterOfMassShape shape1 = JPH.sStaticCast<OffsetCenterOfMassShape>(shapeCast.mShape);

		// Transform the shape cast and update the shape
		ShapeCast shape_cast = new(shape1.mInnerShape, shapeCast.mScale, shapeCast.mCenterOfMassStart.PreTranslated(-shapeCast.mScale * shape1._offset), shapeCast.mDirection);

		CollisionDispatch.sCastShapeVsShapeLocalSpace(shape_cast, shapeCastSettings, shape, scale, shapeFilter, centerOfMassTransform2, subShapeIDCreator1, subShapeIDCreator2, collector);
	}

	private static void sCastShapeVsOffsetCenterOfMass(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Shape inShape, Vec3Arg scale, ShapeFilter shapeFilter, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
	{
		JPH.Assert(inShape.GetSubType() == EShapeSubType.OffsetCenterOfMass);
		OffsetCenterOfMassShape shape = JPH.sStaticCast<OffsetCenterOfMassShape>(inShape);

		// Transform the shape cast
		ShapeCast shape_cast = shapeCast.PostTransformed(Mat44.sTranslation(scale * shape._offset));

		CollisionDispatch.sCastShapeVsShapeLocalSpace(shape_cast, shapeCastSettings, shape.mInnerShape, scale, shapeFilter, centerOfMassTransform2.PreTranslated(-scale * shape._offset), subShapeIDCreator1, subShapeIDCreator2, collector);
	}

	/// <summary>
	/// Offset of the center of mass
	/// </summary>
	private Vec3 _offset;
}
