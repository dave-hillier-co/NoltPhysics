// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Class that constructs a ScaledShape
/// </summary>
public sealed class ScaledShapeSettings : DecoratedShapeSettings
{
	/// <summary>
	/// Default constructor for deserialization
	/// </summary>
	public ScaledShapeSettings() { }

	/// <summary>
	/// Constructor that decorates another shape with a scale
	/// </summary>
	public ScaledShapeSettings(ShapeSettings inShape, Vec3Arg inScale) : base(inShape)
	{
		mScale = inScale;
	}

	/// <summary>
	/// Variant that uses a concrete shape, which means this object cannot be serialized.
	/// </summary>
	public ScaledShapeSettings(Shape inShape, Vec3Arg inScale) : base(inShape)
	{
		mScale = inScale;
	}

	// See: ShapeSettings
	public override Result<Shape> Create()
	{
		if (mCachedResult.IsEmpty())
		{
			Shape shape = new ScaledShape(this, ref mCachedResult);
		}
		return mCachedResult;
	}

	[Serialize(0)]
	public Vec3 mScale = new Vec3(1, 1, 1);
}

/// <summary>
/// A shape that scales a child shape in local space of that shape. The scale can be non-uniform and can even turn it inside out when one or three components of the scale are negative.
/// </summary>
public sealed class ScaledShape : DecoratedShape
{
	/// <summary>
	/// Constructor
	/// </summary>
	public ScaledShape() : base(EShapeSubType.Scaled) { }

	public ScaledShape(ScaledShapeSettings inSettings, ref Result<Shape> outResult) : base(EShapeSubType.Scaled, inSettings, outResult)
	{
		mScale = inSettings.mScale;

		if (outResult.HasError())
			return;

		if (ScaleHelpers.IsZeroScale(inSettings.mScale))
		{
			outResult.SetError("Can't use zero scale!");
			return;
		}

		outResult.Set(this);
	}

	/// <summary>
	/// Constructor that decorates another shape with a scale
	/// </summary>
	public ScaledShape(Shape inShape, Vec3Arg inScale) : base(EShapeSubType.Scaled, inShape)
	{
		mScale = inScale;
		JPH.Assert(!ScaleHelpers.IsZeroScale(mScale));
	}

	/// <summary>
	/// Get the scale
	/// </summary>
	public Vec3 GetScale() { return mScale; }

	// See Shape::GetCenterOfMass
	public override Vec3 GetCenterOfMass() { return mScale * mInnerShape.GetCenterOfMass(); }

	// See Shape::GetLocalBounds
	public override AABox GetLocalBounds()
	{
		return mInnerShape.GetLocalBounds().Scaled(mScale);
	}

	// See Shape::GetWorldSpaceBounds
	public override AABox GetWorldSpaceBounds(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale)
	{
		return mInnerShape.GetWorldSpaceBounds(inCenterOfMassTransform, inScale * mScale);
	}
	// using Shape::GetWorldSpaceBounds;

	// See Shape::GetInnerRadius
	public override float GetInnerRadius() { return mScale.ReduceMin() * mInnerShape.GetInnerRadius(); }

	// See Shape::GetMassProperties
	public override MassProperties GetMassProperties()
	{
		MassProperties p = mInnerShape.GetMassProperties();
		p.Scale(mScale);
		return p;
	}

	// See Shape::GetSubShapeTransformedShape
	public override TransformedShape GetSubShapeTransformedShape(in SubShapeID inSubShapeID, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale, out SubShapeID outRemainder)
	{
		// We don't use any bits in the sub shape ID
		outRemainder = inSubShapeID;

		TransformedShape ts = new TransformedShape((RVec3)inPositionCOM, inRotation, mInnerShape, new BodyID());
		ts.SetShapeScale(inScale * mScale);
		return ts;
	}

	// See Shape::GetSurfaceNormal
	public override Vec3 GetSurfaceNormal(in SubShapeID inSubShapeID, Vec3Arg inLocalSurfacePosition)
	{
		// Transform the surface point to local space and pass the query on
		Vec3 normal = mInnerShape.GetSurfaceNormal(inSubShapeID, inLocalSurfacePosition / mScale);

		// Need to transform the plane normals using inScale
		// Transforming a direction with matrix M is done through multiplying by (M^-1)^T
		// In this case M is a diagonal matrix with the scale vector, so we need to multiply our normal by 1 / scale and renormalize afterwards
		return (normal / mScale).Normalized();
	}

	// See Shape::GetSupportingFace
	public override void GetSupportingFace(in SubShapeID inSubShapeID, Vec3Arg inDirection, Vec3Arg inScale, Mat44Arg inCenterOfMassTransform, ref SupportingFace outVertices)
	{
		mInnerShape.GetSupportingFace(inSubShapeID, inDirection, inScale * mScale, inCenterOfMassTransform, outVertices);
	}

	// See Shape::GetSubmergedVolume
	public override void GetSubmergedVolume(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale, in Plane inSurface, out float outTotalVolume, out float outSubmergedVolume, out Vec3 outCenterOfBuoyancy
#if JPH_DEBUG_RENDERER
		, RVec3Arg inBaseOffset
#endif
		)
	{
		mInnerShape.GetSubmergedVolume(inCenterOfMassTransform, inScale * mScale, inSurface, outTotalVolume, outSubmergedVolume, outCenterOfBuoyancy
#if JPH_DEBUG_RENDERER
			, inBaseOffset
#endif
		);
	}

#if JPH_DEBUG_RENDERER
	// See Shape::Draw
	public override void Draw(DebugRenderer inRenderer, RMat44Arg inCenterOfMassTransform, Vec3Arg inScale, ColorArg inColor, bool inUseMaterialColors, bool inDrawWireframe)
	{
		mInnerShape.Draw(inRenderer, inCenterOfMassTransform, inScale * mScale, inColor, inUseMaterialColors, inDrawWireframe);
	}

	// See Shape::DrawGetSupportFunction
	public override void DrawGetSupportFunction(DebugRenderer inRenderer, RMat44Arg inCenterOfMassTransform, Vec3Arg inScale, ColorArg inColor, bool inDrawSupportDirection)
	{
		mInnerShape.DrawGetSupportFunction(inRenderer, inCenterOfMassTransform, inScale * mScale, inColor, inDrawSupportDirection);
	}

	// See Shape::DrawGetSupportingFace
	public override void DrawGetSupportingFace(DebugRenderer inRenderer, RMat44Arg inCenterOfMassTransform, Vec3Arg inScale)
	{
		mInnerShape.DrawGetSupportingFace(inRenderer, inCenterOfMassTransform, inScale * mScale);
	}
#endif // JPH_DEBUG_RENDERER

	// See Shape::CastRay
	public override bool CastRay(in RayCast inRay, in SubShapeIDCreator inSubShapeIDCreator, ref RayCastResult ioHit)
	{
		Vec3 inv_scale = mScale.Reciprocal();
		RayCast scaled_ray = new RayCast(inv_scale * inRay.mOrigin, inv_scale * inRay.mDirection);
		return mInnerShape.CastRay(scaled_ray, inSubShapeIDCreator, ioHit);
	}

	// PORT-TODO(other): the source default is a default-constructed ShapeFilter, which C# cannot express as a constant; null is used here and the body dereferences it
	public override void CastRay(in RayCast inRay, in RayCastSettings inRayCastSettings, in SubShapeIDCreator inSubShapeIDCreator, ref CastRayCollector ioCollector, ShapeFilter inShapeFilter = null)
	{
		// Test shape filter
		if (!inShapeFilter.ShouldCollide(this, inSubShapeIDCreator.GetID()))
			return;

		Vec3 inv_scale = mScale.Reciprocal();
		RayCast scaled_ray = new RayCast(inv_scale * inRay.mOrigin, inv_scale * inRay.mDirection);
		mInnerShape.CastRay(scaled_ray, inRayCastSettings, inSubShapeIDCreator, ioCollector, inShapeFilter);
		return;
	}

	// See: Shape::CollidePoint
	// PORT-TODO(other): the source default is a default-constructed ShapeFilter, which C# cannot express as a constant; null is used here and the body dereferences it
	public override void CollidePoint(Vec3Arg inPoint, in SubShapeIDCreator inSubShapeIDCreator, ref CollidePointCollector ioCollector, ShapeFilter inShapeFilter = null)
	{
		// Test shape filter
		if (!inShapeFilter.ShouldCollide(this, inSubShapeIDCreator.GetID()))
			return;

		Vec3 inv_scale = mScale.Reciprocal();
		mInnerShape.CollidePoint(inv_scale * inPoint, inSubShapeIDCreator, ioCollector, inShapeFilter);
	}

	// See: Shape::CollideSoftBodyVertices
	public override void CollideSoftBodyVertices(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale, in CollideSoftBodyVertexIterator inVertices, uint inNumVertices, int inCollidingShapeIndex)
	{
		mInnerShape.CollideSoftBodyVertices(inCenterOfMassTransform, inScale * mScale, inVertices, inNumVertices, inCollidingShapeIndex);
	}

	// See Shape::CollectTransformedShapes
	public override void CollectTransformedShapes(in AABox inBox, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale, in SubShapeIDCreator inSubShapeIDCreator, ref TransformedShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
		// Test shape filter
		if (!inShapeFilter.ShouldCollide(this, inSubShapeIDCreator.GetID()))
			return;

		mInnerShape.CollectTransformedShapes(inBox, inPositionCOM, inRotation, inScale * mScale, inSubShapeIDCreator, ioCollector, inShapeFilter);
	}

	// See Shape::TransformShape
	public override void TransformShape(Mat44Arg inCenterOfMassTransform, ref TransformedShapeCollector ioCollector)
	{
		mInnerShape.TransformShape(inCenterOfMassTransform * Mat44.sScale(mScale), ioCollector);
	}

	// See Shape::GetTrianglesStart
	public override void GetTrianglesStart(ref GetTrianglesContext ioContext, in AABox inBox, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale)
	{
		JPH.Assert(false, "Cannot call on non-leaf shapes, use CollectTransformedShapes to collect the leaves first!");
	}

	// See Shape::GetTrianglesNext
	// PORT-TODO(type): Float3 pointer is an output buffer sized by inMaxTrianglesRequested; the pointer rule for a count that is not adjacent is unresolved
	// PORT-TODO(type): const PhysicsMaterial ** is a pointer to a pointer to a class kind; the output array form is unresolved
	public override int GetTrianglesNext(ref GetTrianglesContext ioContext, int inMaxTrianglesRequested, Span<Float3> outTriangleVertices, PhysicsMaterial[] outMaterials = null)
	{
		JPH.Assert(false, "Cannot call on non-leaf shapes, use CollectTransformedShapes to collect the leaves first!");
		return 0;
	}

	// See Shape
	public override void SaveBinaryState(StreamOut inStream)
	{
		base.SaveBinaryState(inStream);

		inStream.Write(mScale);
	}

	// See Shape::GetStats
	public override Stats GetStats() { return new Stats(Unsafe.SizeOf<ScaledShape>(), 0); }

	// See Shape::GetVolume
	public override float GetVolume()
	{
		return MathF.Abs(mScale.GetX() * mScale.GetY() * mScale.GetZ()) * mInnerShape.GetVolume();
	}

	// See Shape::IsValidScale
	public override bool IsValidScale(Vec3Arg inScale)
	{
		return mInnerShape.IsValidScale(inScale * mScale);
	}

	// See Shape::MakeScaleValid
	public override Vec3 MakeScaleValid(Vec3Arg inScale)
	{
		return mInnerShape.MakeScaleValid(mScale * inScale) / mScale;
	}

	// Register shape functions with the registry
	public static void sRegister()
	{
		ref ShapeFunctions f = ref ShapeFunctions.sGet(EShapeSubType.Scaled);
		f.mConstruct = () => new ScaledShape();
		f.mColor = Color.sYellow;

		foreach (EShapeSubType s in sAllSubShapeTypes)
		{
			CollisionDispatch.sRegisterCollideShape(EShapeSubType.Scaled, s, sCollideScaledVsShape);
			CollisionDispatch.sRegisterCollideShape(s, EShapeSubType.Scaled, sCollideShapeVsScaled);
			CollisionDispatch.sRegisterCastShape(EShapeSubType.Scaled, s, sCastScaledVsShape);
			CollisionDispatch.sRegisterCastShape(s, EShapeSubType.Scaled, sCastShapeVsScaled);
		}
	}

	// See: Shape::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn inStream)
	{
		base.RestoreBinaryState(inStream);

		inStream.Read(mScale);
	}

	// Helper functions called by CollisionDispatch
	private static void sCollideScaledVsShape(Shape inShape1, Shape inShape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, in CollideShapeSettings inCollideShapeSettings, ref CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
		JPH.Assert(inShape1.GetSubType() == EShapeSubType.Scaled);
		ScaledShape shape1 = (ScaledShape)inShape1;

		CollisionDispatch.sCollideShapeVsShape(shape1.GetInnerShape(), inShape2, inScale1 * shape1.GetScale(), inScale2, inCenterOfMassTransform1, inCenterOfMassTransform2, inSubShapeIDCreator1, inSubShapeIDCreator2, inCollideShapeSettings, ioCollector, inShapeFilter);
	}

	private static void sCollideShapeVsScaled(Shape inShape1, Shape inShape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, in CollideShapeSettings inCollideShapeSettings, ref CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
		JPH.Assert(inShape2.GetSubType() == EShapeSubType.Scaled);
		ScaledShape shape2 = (ScaledShape)inShape2;

		CollisionDispatch.sCollideShapeVsShape(inShape1, shape2.GetInnerShape(), inScale1, inScale2 * shape2.GetScale(), inCenterOfMassTransform1, inCenterOfMassTransform2, inSubShapeIDCreator1, inSubShapeIDCreator2, inCollideShapeSettings, ioCollector, inShapeFilter);
	}

	private static void sCastScaledVsShape(in ShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, Shape inShape, Vec3Arg inScale, ShapeFilter inShapeFilter, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, ref CastShapeCollector ioCollector)
	{
		JPH.Assert(inShapeCast.mShape.GetSubType() == EShapeSubType.Scaled);
		ScaledShape shape = (ScaledShape)inShapeCast.mShape;

		ShapeCast scaled_cast = new ShapeCast(shape.GetInnerShape(), inShapeCast.mScale * shape.GetScale(), inShapeCast.mCenterOfMassStart, inShapeCast.mDirection);
		CollisionDispatch.sCastShapeVsShapeLocalSpace(scaled_cast, inShapeCastSettings, inShape, inScale, inShapeFilter, inCenterOfMassTransform2, inSubShapeIDCreator1, inSubShapeIDCreator2, ioCollector);
	}

	private static void sCastShapeVsScaled(in ShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, Shape inShape, Vec3Arg inScale, ShapeFilter inShapeFilter, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, ref CastShapeCollector ioCollector)
	{
		JPH.Assert(inShape.GetSubType() == EShapeSubType.Scaled);
		ScaledShape shape = (ScaledShape)inShape;

		CollisionDispatch.sCastShapeVsShapeLocalSpace(inShapeCast, inShapeCastSettings, shape.mInnerShape, inScale * shape.mScale, inShapeFilter, inCenterOfMassTransform2, inSubShapeIDCreator1, inSubShapeIDCreator2, ioCollector);
	}

	private Vec3 mScale = new Vec3(1, 1, 1);
}
