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
	public OffsetCenterOfMassShapeSettings(Vec3Arg inOffset, ShapeSettings inShape) : base(inShape)
	{
		mOffset = inOffset;
	}

	/// <summary>
	/// Variant that uses a concrete shape, which means this object cannot be serialized.
	/// </summary>
	public OffsetCenterOfMassShapeSettings(Vec3Arg inOffset, Shape inShape) : base(inShape)
	{
		mOffset = inOffset;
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

	public OffsetCenterOfMassShape(OffsetCenterOfMassShapeSettings inSettings, out Result<Shape> outResult) : base(EShapeSubType.OffsetCenterOfMass, inSettings, outResult)
	{
		mOffset = inSettings.mOffset;

		if (outResult.HasError())
			return;

		outResult.Set(this);
	}

	public OffsetCenterOfMassShape(Shape inShape, Vec3Arg inOffset) : base(EShapeSubType.OffsetCenterOfMass, inShape)
	{
		mOffset = inOffset;
	}

	/// <summary>
	/// Access the offset that is applied to the center of mass
	/// </summary>
	public Vec3 GetOffset() { return mOffset; }

	// See Shape::GetCenterOfMass
	public override Vec3 GetCenterOfMass() { return mInnerShape.GetCenterOfMass() + mOffset; }

	// See Shape::GetLocalBounds
	public override AABox GetLocalBounds()
	{
		AABox bounds = mInnerShape.GetLocalBounds();
		bounds.mMin -= mOffset;
		bounds.mMax -= mOffset;
		return bounds;
	}

	// See Shape::GetWorldSpaceBounds
	public override AABox GetWorldSpaceBounds(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale)
	{
		return mInnerShape.GetWorldSpaceBounds(inCenterOfMassTransform.PreTranslated(-inScale * mOffset), inScale);
	}
	// using Shape::GetWorldSpaceBounds;

	// See Shape::GetInnerRadius
	public override float GetInnerRadius() { return mInnerShape.GetInnerRadius(); }

	// See Shape::GetMassProperties
	public override MassProperties GetMassProperties()
	{
		MassProperties mp = mInnerShape.GetMassProperties();
		mp.Translate(mOffset);
		return mp;
	}

	// See Shape::GetSubShapeTransformedShape
	public override TransformedShape GetSubShapeTransformedShape(in SubShapeID inSubShapeID, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale, out SubShapeID outRemainder)
	{
		// We don't use any bits in the sub shape ID
		outRemainder = inSubShapeID;

		TransformedShape ts = new TransformedShape((RVec3)(inPositionCOM - inRotation * (inScale * mOffset)), inRotation, mInnerShape, new BodyID());
		ts.SetShapeScale(inScale);
		return ts;
	}

	// See Shape::GetSurfaceNormal
	public override Vec3 GetSurfaceNormal(in SubShapeID inSubShapeID, Vec3Arg inLocalSurfacePosition)
	{
		// Transform surface position to local space and pass call on
		return mInnerShape.GetSurfaceNormal(inSubShapeID, inLocalSurfacePosition + mOffset);
	}

	// See Shape::GetSupportingFace
	// PORT-TODO(type): SupportingFace is not given in the brief's type map; the aliased type is unknown
	public override void GetSupportingFace(in SubShapeID inSubShapeID, Vec3Arg inDirection, Vec3Arg inScale, Mat44Arg inCenterOfMassTransform, out SupportingFace outVertices)
	{
		mInnerShape.GetSupportingFace(inSubShapeID, inDirection, inScale, inCenterOfMassTransform.PreTranslated(-inScale * mOffset), outVertices);
	}

	// See Shape::GetSubmergedVolume
	public override void GetSubmergedVolume(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale, in Plane inSurface, out float outTotalVolume, out float outSubmergedVolume, out Vec3 outCenterOfBuoyancy
#if JPH_DEBUG_RENDERER
		, RVec3Arg inBaseOffset
#endif
	)
	{
		mInnerShape.GetSubmergedVolume(inCenterOfMassTransform.PreTranslated(-inScale * mOffset), inScale, inSurface, outTotalVolume, outSubmergedVolume, outCenterOfBuoyancy
#if JPH_DEBUG_RENDERER
			, inBaseOffset
#endif
		);
	}

#if JPH_DEBUG_RENDERER
	// See Shape::Draw
	public override void Draw(DebugRenderer inRenderer, RMat44Arg inCenterOfMassTransform, Vec3Arg inScale, ColorArg inColor, bool inUseMaterialColors, bool inDrawWireframe)
	{
		mInnerShape.Draw(inRenderer, inCenterOfMassTransform.PreTranslated(-inScale * mOffset), inScale, inColor, inUseMaterialColors, inDrawWireframe);
	}

	// See Shape::DrawGetSupportFunction
	public override void DrawGetSupportFunction(DebugRenderer inRenderer, RMat44Arg inCenterOfMassTransform, Vec3Arg inScale, ColorArg inColor, bool inDrawSupportDirection)
	{
		mInnerShape.DrawGetSupportFunction(inRenderer, inCenterOfMassTransform.PreTranslated(-inScale * mOffset), inScale, inColor, inDrawSupportDirection);
	}

	// See Shape::DrawGetSupportingFace
	public override void DrawGetSupportingFace(DebugRenderer inRenderer, RMat44Arg inCenterOfMassTransform, Vec3Arg inScale)
	{
		mInnerShape.DrawGetSupportingFace(inRenderer, inCenterOfMassTransform.PreTranslated(-inScale * mOffset), inScale);
	}
#endif // JPH_DEBUG_RENDERER

	// See Shape::CastRay
	public override bool CastRay(in RayCast inRay, in SubShapeIDCreator inSubShapeIDCreator, ref RayCastResult ioHit)
	{
		// Transform the ray to local space
		RayCast ray = inRay;
		ray.mOrigin += mOffset;

		return mInnerShape.CastRay(ray, inSubShapeIDCreator, ioHit);
	}

	public override void CastRay(in RayCast inRay, in RayCastSettings inRayCastSettings, in SubShapeIDCreator inSubShapeIDCreator, ref CastRayCollector ioCollector, ShapeFilter inShapeFilter = null) // PORT-TODO(other): default `{ }` of a class-kind parameter has no C# constant form; null is passed here and must be replaced with an empty ShapeFilter
	{
		// Test shape filter
		if (!inShapeFilter.ShouldCollide(this, inSubShapeIDCreator.GetID()))
			return;

		// Transform the ray to local space
		RayCast ray = inRay;
		ray.mOrigin += mOffset;

		mInnerShape.CastRay(ray, inRayCastSettings, inSubShapeIDCreator, ioCollector, inShapeFilter);
	}

	// See: Shape::CollidePoint
	public override void CollidePoint(Vec3Arg inPoint, in SubShapeIDCreator inSubShapeIDCreator, ref CollidePointCollector ioCollector, ShapeFilter inShapeFilter = null) // PORT-TODO(other): default `{ }` of a class-kind parameter has no C# constant form; null is passed here and must be replaced with an empty ShapeFilter
	{
		// Test shape filter
		if (!inShapeFilter.ShouldCollide(this, inSubShapeIDCreator.GetID()))
			return;

		// Pass the point on to the inner shape in local space
		mInnerShape.CollidePoint(inPoint + mOffset, inSubShapeIDCreator, ioCollector, inShapeFilter);
	}

	// See: Shape::CollideSoftBodyVertices
	public override void CollideSoftBodyVertices(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale, in CollideSoftBodyVertexIterator inVertices, uint inNumVertices, int inCollidingShapeIndex)
	{
		mInnerShape.CollideSoftBodyVertices(inCenterOfMassTransform.PreTranslated(-inScale * mOffset), inScale, inVertices, inNumVertices, inCollidingShapeIndex);
	}

	// See Shape::CollectTransformedShapes
	public override void CollectTransformedShapes(in AABox inBox, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale, in SubShapeIDCreator inSubShapeIDCreator, ref TransformedShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
		// Test shape filter
		if (!inShapeFilter.ShouldCollide(this, inSubShapeIDCreator.GetID()))
			return;

		mInnerShape.CollectTransformedShapes(inBox, inPositionCOM - inRotation * (inScale * mOffset), inRotation, inScale, inSubShapeIDCreator, ioCollector, inShapeFilter);
	}

	// See Shape::TransformShape
	public override void TransformShape(Mat44Arg inCenterOfMassTransform, ref TransformedShapeCollector ioCollector)
	{
		mInnerShape.TransformShape(inCenterOfMassTransform.PreTranslated(-mOffset), ioCollector);
	}

	// See Shape::GetTrianglesStart
	public override void GetTrianglesStart(ref GetTrianglesContext ioContext, in AABox inBox, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale)
	{
		JPH.Assert(false, "Cannot call on non-leaf shapes, use CollectTransformedShapes to collect the leaves first!");
	}

	// See Shape::GetTrianglesNext
	// PORT-TODO(type): pointer parameters with no count; the body does not show whether they address one object or many
	public override int GetTrianglesNext(ref GetTrianglesContext ioContext, int inMaxTrianglesRequested, Span<Float3> outTriangleVertices, Span<PhysicsMaterial> outMaterials = default)
	{
		JPH.Assert(false, "Cannot call on non-leaf shapes, use CollectTransformedShapes to collect the leaves first!");
		return 0;
	}

	// See Shape
	public override void SaveBinaryState(StreamOut inStream)
	{
		base.SaveBinaryState(inStream);

		inStream.Write(mOffset);
	}

	// See Shape::GetStats
	public override Stats GetStats() { return new Stats(Unsafe.SizeOf<OffsetCenterOfMassShape>(), 0); }

	// See Shape::GetVolume
	public override float GetVolume() { return mInnerShape.GetVolume(); }

	// Register shape functions with the registry
	public static void sRegister()
	{
		ref ShapeFunctions f = ref ShapeFunctions.sGet(EShapeSubType.OffsetCenterOfMass);
		f.mConstruct = () => new OffsetCenterOfMassShape();
		f.mColor = Color.sCyan;

		foreach (EShapeSubType s in sAllSubShapeTypes)
		{
			CollisionDispatch.sRegisterCollideShape(EShapeSubType.OffsetCenterOfMass, s, sCollideOffsetCenterOfMassVsShape);
			CollisionDispatch.sRegisterCollideShape(s, EShapeSubType.OffsetCenterOfMass, sCollideShapeVsOffsetCenterOfMass);
			CollisionDispatch.sRegisterCastShape(EShapeSubType.OffsetCenterOfMass, s, sCastOffsetCenterOfMassVsShape);
			CollisionDispatch.sRegisterCastShape(s, EShapeSubType.OffsetCenterOfMass, sCastShapeVsOffsetCenterOfMass);
		}
	}

	// See: Shape::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn inStream)
	{
		base.RestoreBinaryState(inStream);

		inStream.Read(mOffset);
	}

	// Helper functions called by CollisionDispatch
	private static void sCollideOffsetCenterOfMassVsShape(Shape inShape1, Shape inShape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, in CollideShapeSettings inCollideShapeSettings, ref CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
		JPH.Assert(inShape1.GetSubType() == EShapeSubType.OffsetCenterOfMass);
		OffsetCenterOfMassShape shape1 = (OffsetCenterOfMassShape)inShape1;

		CollisionDispatch.sCollideShapeVsShape(shape1.mInnerShape, inShape2, inScale1, inScale2, inCenterOfMassTransform1.PreTranslated(-inScale1 * shape1.mOffset), inCenterOfMassTransform2, inSubShapeIDCreator1, inSubShapeIDCreator2, inCollideShapeSettings, ioCollector, inShapeFilter);
	}

	private static void sCollideShapeVsOffsetCenterOfMass(Shape inShape1, Shape inShape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, in CollideShapeSettings inCollideShapeSettings, ref CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
		JPH.Assert(inShape2.GetSubType() == EShapeSubType.OffsetCenterOfMass);
		OffsetCenterOfMassShape shape2 = (OffsetCenterOfMassShape)inShape2;

		CollisionDispatch.sCollideShapeVsShape(inShape1, shape2.mInnerShape, inScale1, inScale2, inCenterOfMassTransform1, inCenterOfMassTransform2.PreTranslated(-inScale2 * shape2.mOffset), inSubShapeIDCreator1, inSubShapeIDCreator2, inCollideShapeSettings, ioCollector, inShapeFilter);
	}

	private static void sCastOffsetCenterOfMassVsShape(in ShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, Shape inShape, Vec3Arg inScale, ShapeFilter inShapeFilter, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, ref CastShapeCollector ioCollector)
	{
		// Fetch offset center of mass shape from cast shape
		JPH.Assert(inShapeCast.mShape.GetSubType() == EShapeSubType.OffsetCenterOfMass);
		OffsetCenterOfMassShape shape1 = (OffsetCenterOfMassShape)inShapeCast.mShape;

		// Transform the shape cast and update the shape
		ShapeCast shape_cast = new ShapeCast(shape1.mInnerShape, inShapeCast.mScale, inShapeCast.mCenterOfMassStart.PreTranslated(-inShapeCast.mScale * shape1.mOffset), inShapeCast.mDirection);

		CollisionDispatch.sCastShapeVsShapeLocalSpace(shape_cast, inShapeCastSettings, inShape, inScale, inShapeFilter, inCenterOfMassTransform2, inSubShapeIDCreator1, inSubShapeIDCreator2, ioCollector);
	}

	private static void sCastShapeVsOffsetCenterOfMass(in ShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, Shape inShape, Vec3Arg inScale, ShapeFilter inShapeFilter, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, ref CastShapeCollector ioCollector)
	{
		JPH.Assert(inShape.GetSubType() == EShapeSubType.OffsetCenterOfMass);
		OffsetCenterOfMassShape shape = (OffsetCenterOfMassShape)inShape;

		// Transform the shape cast
		ShapeCast shape_cast = inShapeCast.PostTransformed(Mat44.sTranslation(inScale * shape.mOffset));

		CollisionDispatch.sCastShapeVsShapeLocalSpace(shape_cast, inShapeCastSettings, shape.mInnerShape, inScale, inShapeFilter, inCenterOfMassTransform2.PreTranslated(-inScale * shape.mOffset), inSubShapeIDCreator1, inSubShapeIDCreator2, ioCollector);
	}

	/// <summary>
	/// Offset of the center of mass
	/// </summary>
	private Vec3 mOffset;
}
