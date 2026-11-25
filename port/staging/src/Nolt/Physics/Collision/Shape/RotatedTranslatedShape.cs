// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Class that constructs a RotatedTranslatedShape
/// </summary>
public sealed class RotatedTranslatedShapeSettings : DecoratedShapeSettings
{
	/// <summary>
	/// Constructor
	/// </summary>
	public RotatedTranslatedShapeSettings() { }

	/// <summary>
	/// Construct with shape settings, can be serialized.
	/// </summary>
	public RotatedTranslatedShapeSettings(Vec3Arg inPosition, QuatArg inRotation, ShapeSettings inShape) : DecoratedShapeSettings(inShape)
	{
		mPosition = inPosition;
		mRotation = inRotation;
	}

	/// <summary>
	/// Variant that uses a concrete shape, which means this object cannot be serialized.
	/// </summary>
	public RotatedTranslatedShapeSettings(Vec3Arg inPosition, QuatArg inRotation, Shape inShape) : DecoratedShapeSettings(inShape)
	{
		mPosition = inPosition;
		mRotation = inRotation;
	}

	// See: ShapeSettings
	public override Result<Shape> Create()
	{
		if (mCachedResult.IsEmpty())
		{
			Shape shape = new RotatedTranslatedShape(this, ref mCachedResult);
		}
		return mCachedResult;
	}

	/// <summary>
	/// Position of the sub shape
	/// </summary>
	[Serialize(0)]
	public Vec3 mPosition;

	/// <summary>
	/// Rotation of the sub shape
	/// </summary>
	[Serialize(1)]
	public Quat mRotation;
}

/// <summary>
/// A rotated translated shape will rotate and translate a child shape.
/// Shifts the child object so that it is centered around the center of mass.
/// </summary>
public sealed class RotatedTranslatedShape : DecoratedShape
{
	/// <summary>
	/// Constructor
	/// </summary>
	public RotatedTranslatedShape() : DecoratedShape(EShapeSubType.RotatedTranslated) { }

	public RotatedTranslatedShape(RotatedTranslatedShapeSettings inSettings, ref Result<Shape> outResult) : DecoratedShape(EShapeSubType.RotatedTranslated, inSettings, outResult)
	{
		if (outResult.HasError())
			return;

		// Calculate center of mass position
		mCenterOfMass = inSettings.mPosition + inSettings.mRotation * mInnerShape.GetCenterOfMass();

		// Store rotation (position is always zero because we center around the center of mass)
		mRotation = inSettings.mRotation;
		mIsRotationIdentity = mRotation.IsClose(Quat.sIdentity());

		outResult.Set(this);
	}

	public RotatedTranslatedShape(Vec3Arg inPosition, QuatArg inRotation, Shape inShape) : DecoratedShape(EShapeSubType.RotatedTranslated, inShape)
	{
		// Calculate center of mass position
		mCenterOfMass = inPosition + inRotation * mInnerShape.GetCenterOfMass();

		// Store rotation (position is always zero because we center around the center of mass)
		mRotation = inRotation;
		mIsRotationIdentity = mRotation.IsClose(Quat.sIdentity());
	}

	/// <summary>
	/// Access the rotation that is applied to the inner shape
	/// </summary>
	public Quat GetRotation() { return mRotation; }

	/// <summary>
	/// Access the translation that has been applied to the inner shape
	/// </summary>
	public Vec3 GetPosition() { return mCenterOfMass - mRotation * mInnerShape.GetCenterOfMass(); }

	// See Shape::GetCenterOfMass
	public override Vec3 GetCenterOfMass() { return mCenterOfMass; }

	// See Shape::GetLocalBounds
	public override AABox GetLocalBounds()
	{
		return mInnerShape.GetLocalBounds().Transformed(Mat44.sRotation(mRotation));
	}

	// See Shape::GetWorldSpaceBounds
	public override AABox GetWorldSpaceBounds(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale)
	{
		Mat44 transform = inCenterOfMassTransform * Mat44.sRotation(mRotation);
		return mInnerShape.GetWorldSpaceBounds(transform, TransformScale(inScale));
	}
	// using Shape::GetWorldSpaceBounds;

	// See Shape::GetInnerRadius
	public override float GetInnerRadius() { return mInnerShape.GetInnerRadius(); }

	// See Shape::GetMassProperties
	public override MassProperties GetMassProperties()
	{
		// Rotate inertia of child into place
		MassProperties p = mInnerShape.GetMassProperties();
		p.Rotate(Mat44.sRotation(mRotation));
		return p;
	}

	// See Shape::GetSubShapeTransformedShape
	public override TransformedShape GetSubShapeTransformedShape(in SubShapeID inSubShapeID, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale, out SubShapeID outRemainder)
	{
		// We don't use any bits in the sub shape ID
		outRemainder = inSubShapeID;

		TransformedShape ts = new TransformedShape((RVec3)inPositionCOM, inRotation * mRotation, mInnerShape, new BodyID());
		ts.SetShapeScale(TransformScale(inScale));
		return ts;
	}

	// See Shape::GetSurfaceNormal
	public override Vec3 GetSurfaceNormal(in SubShapeID inSubShapeID, Vec3Arg inLocalSurfacePosition)
	{
		// Transform surface position to local space and pass call on
		Mat44 transform = Mat44.sRotation(mRotation.Conjugated());
		Vec3 normal = mInnerShape.GetSurfaceNormal(inSubShapeID, transform * inLocalSurfacePosition);

		// Transform normal to this shape's space
		return transform.Multiply3x3Transposed(normal);
	}

	// See Shape::GetSupportingFace
	// PORT-TODO(type): SupportingFace is a type alias nested in Shape and the brief does not give its aliased type
	public override void GetSupportingFace(in SubShapeID inSubShapeID, Vec3Arg inDirection, Vec3Arg inScale, Mat44Arg inCenterOfMassTransform, out SupportingFace outVertices)
	{
		Mat44 transform = Mat44.sRotation(mRotation);
		mInnerShape.GetSupportingFace(inSubShapeID, transform.Multiply3x3Transposed(inDirection), TransformScale(inScale), inCenterOfMassTransform * transform, outVertices);
	}

	// See Shape::GetSubmergedVolume
	public override void GetSubmergedVolume(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale, in Plane inSurface, out float outTotalVolume, out float outSubmergedVolume, out Vec3 outCenterOfBuoyancy
#if JPH_DEBUG_RENDERER
		, RVec3Arg inBaseOffset
#endif
	)
	{
		// Get center of mass transform of child
		Mat44 transform = inCenterOfMassTransform * Mat44.sRotation(mRotation);

		// Recurse to child
		mInnerShape.GetSubmergedVolume(transform, TransformScale(inScale), inSurface, outTotalVolume, outSubmergedVolume, outCenterOfBuoyancy
#if JPH_DEBUG_RENDERER
			, inBaseOffset
#endif
		);
	}

#if JPH_DEBUG_RENDERER
	// See Shape::Draw
	public override void Draw(DebugRenderer inRenderer, RMat44Arg inCenterOfMassTransform, Vec3Arg inScale, ColorArg inColor, bool inUseMaterialColors, bool inDrawWireframe)
	{
		mInnerShape.Draw(inRenderer, inCenterOfMassTransform * Mat44.sRotation(mRotation), TransformScale(inScale), inColor, inUseMaterialColors, inDrawWireframe);
	}

	// See Shape::DrawGetSupportFunction
	public override void DrawGetSupportFunction(DebugRenderer inRenderer, RMat44Arg inCenterOfMassTransform, Vec3Arg inScale, ColorArg inColor, bool inDrawSupportDirection)
	{
		mInnerShape.DrawGetSupportFunction(inRenderer, inCenterOfMassTransform * Mat44.sRotation(mRotation), TransformScale(inScale), inColor, inDrawSupportDirection);
	}

	// See Shape::DrawGetSupportingFace
	public override void DrawGetSupportingFace(DebugRenderer inRenderer, RMat44Arg inCenterOfMassTransform, Vec3Arg inScale)
	{
		mInnerShape.DrawGetSupportingFace(inRenderer, inCenterOfMassTransform * Mat44.sRotation(mRotation), TransformScale(inScale));
	}
#endif // JPH_DEBUG_RENDERER

	// See Shape::CastRay
	public override bool CastRay(in RayCast inRay, in SubShapeIDCreator inSubShapeIDCreator, ref RayCastResult ioHit)
	{
		// Transform the ray
		Mat44 transform = Mat44.sRotation(mRotation.Conjugated());
		RayCast ray = inRay.Transformed(transform);

		return mInnerShape.CastRay(ray, inSubShapeIDCreator, ref ioHit);
	}

	// PORT-TODO(other): default argument { } constructs a ShapeFilter; C# default values must be constants
	public override void CastRay(in RayCast inRay, in RayCastSettings inRayCastSettings, in SubShapeIDCreator inSubShapeIDCreator, ref CastRayCollector ioCollector, ShapeFilter inShapeFilter)
	{
		// Test shape filter
		if (!inShapeFilter.ShouldCollide(this, inSubShapeIDCreator.GetID()))
			return;

		// Transform the ray
		Mat44 transform = Mat44.sRotation(mRotation.Conjugated());
		RayCast ray = inRay.Transformed(transform);

		mInnerShape.CastRay(ray, inRayCastSettings, inSubShapeIDCreator, ref ioCollector, inShapeFilter);
		return;
	}

	// PORT-TODO(other): default argument { } constructs a ShapeFilter; C# default values must be constants
	public override void CollidePoint(Vec3Arg inPoint, in SubShapeIDCreator inSubShapeIDCreator, ref CollidePointCollector ioCollector, ShapeFilter inShapeFilter)
	{
		// Test shape filter
		if (!inShapeFilter.ShouldCollide(this, inSubShapeIDCreator.GetID()))
			return;

		// Transform the point
		Mat44 transform = Mat44.sRotation(mRotation.Conjugated());
		mInnerShape.CollidePoint(transform * inPoint, inSubShapeIDCreator, ref ioCollector, inShapeFilter);
	}

	// See: Shape::CollideSoftBodyVertices
	public override void CollideSoftBodyVertices(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale, in CollideSoftBodyVertexIterator inVertices, uint inNumVertices, int inCollidingShapeIndex)
	{
		mInnerShape.CollideSoftBodyVertices(inCenterOfMassTransform * Mat44.sRotation(mRotation), TransformScale(inScale), inVertices, inNumVertices, inCollidingShapeIndex);
	}

	// See Shape::CollectTransformedShapes
	public override void CollectTransformedShapes(in AABox inBox, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale, in SubShapeIDCreator inSubShapeIDCreator, ref TransformedShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
		// Test shape filter
		if (!inShapeFilter.ShouldCollide(this, inSubShapeIDCreator.GetID()))
			return;

		mInnerShape.CollectTransformedShapes(inBox, inPositionCOM, inRotation * mRotation, TransformScale(inScale), inSubShapeIDCreator, ref ioCollector, inShapeFilter);
	}

	// See Shape::TransformShape
	public override void TransformShape(Mat44Arg inCenterOfMassTransform, ref TransformedShapeCollector ioCollector)
	{
		mInnerShape.TransformShape(inCenterOfMassTransform * Mat44.sRotation(mRotation), ref ioCollector);
	}

	// See Shape::GetTrianglesStart
	public override void GetTrianglesStart(ref GetTrianglesContext ioContext, in AABox inBox, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale)
	{
		JPH.Assert(false, "Cannot call on non-leaf shapes, use CollectTransformedShapes to collect the leaves first!");
	}

	// See Shape::GetTrianglesNext
	// PORT-TODO(type): Float3 * and const PhysicsMaterial ** are pointers with no count that the body does not use; span or single object is not determined
	public override int GetTrianglesNext(ref GetTrianglesContext ioContext, int inMaxTrianglesRequested, Span<Float3> outTriangleVertices, PhysicsMaterial[] outMaterials = null)
	{
		JPH.Assert(false, "Cannot call on non-leaf shapes, use CollectTransformedShapes to collect the leaves first!");
		return 0;
	}

	// See Shape
	public override void SaveBinaryState(StreamOut inStream)
	{
		base.SaveBinaryState(inStream);

		inStream.Write(mCenterOfMass);
		inStream.Write(mRotation);
	}

	// See Shape::GetStats
	// PORT-TODO(other): Unsafe.SizeOf requires an unmanaged type; the object size of a class has no C# form
	public override Stats GetStats() { return new Stats(Unsafe.SizeOf<RotatedTranslatedShape>(), 0); }

	// See Shape::GetVolume
	public override float GetVolume() { return mInnerShape.GetVolume(); }

	// See Shape::IsValidScale
	// PORT-TODO(other): Shape::IsValidScale is called non-virtually in the source; C# base reaches DecoratedShape's implementation
	public override bool IsValidScale(Vec3Arg inScale)
	{
		if (!base.IsValidScale(inScale))
			return false;

		if (mIsRotationIdentity || ScaleHelpers.IsUniformScale(inScale))
			return mInnerShape.IsValidScale(inScale);

		if (!ScaleHelpers.CanScaleBeRotated(mRotation, inScale))
			return false;

		return mInnerShape.IsValidScale(ScaleHelpers.RotateScale(mRotation, inScale));
	}

	// See Shape::MakeScaleValid
	public override Vec3 MakeScaleValid(Vec3Arg inScale)
	{
		Vec3 scale = ScaleHelpers.MakeNonZeroScale(inScale);

		if (mIsRotationIdentity || ScaleHelpers.IsUniformScale(scale))
			return mInnerShape.MakeScaleValid(scale);

		if (ScaleHelpers.CanScaleBeRotated(mRotation, scale))
			return ScaleHelpers.RotateScale(mRotation.Conjugated(), mInnerShape.MakeScaleValid(ScaleHelpers.RotateScale(mRotation, scale)));

		Vec3 abs_uniform_scale = ScaleHelpers.MakeUniformScale(scale.Abs());
		Vec3 uniform_scale = scale.GetSign() * abs_uniform_scale;
		if (ScaleHelpers.CanScaleBeRotated(mRotation, uniform_scale))
			return uniform_scale;

		return Sign(scale.GetX()) * abs_uniform_scale;
	}

	/// <summary>
	/// Transform the scale to the local space of the child shape
	/// </summary>
	public Vec3 TransformScale(Vec3Arg inScale)
	{
		// We don't need to transform uniform scale or if the rotation is identity
		if (mIsRotationIdentity || ScaleHelpers.IsUniformScale(inScale))
			return inScale;

		return ScaleHelpers.RotateScale(mRotation, inScale);
	}

	// Register shape functions with the registry
	public static void sRegister()
	{
		ref ShapeFunctions f = ref ShapeFunctions.sGet(EShapeSubType.RotatedTranslated);
		f.mConstruct = () => new RotatedTranslatedShape();
		f.mColor = Color.sBlue;

		foreach (EShapeSubType s in sAllSubShapeTypes)
		{
			CollisionDispatch.sRegisterCollideShape(EShapeSubType.RotatedTranslated, s, sCollideRotatedTranslatedVsShape);
			CollisionDispatch.sRegisterCollideShape(s, EShapeSubType.RotatedTranslated, sCollideShapeVsRotatedTranslated);
			CollisionDispatch.sRegisterCastShape(EShapeSubType.RotatedTranslated, s, sCastRotatedTranslatedVsShape);
			CollisionDispatch.sRegisterCastShape(s, EShapeSubType.RotatedTranslated, sCastShapeVsRotatedTranslated);
		}

		CollisionDispatch.sRegisterCollideShape(EShapeSubType.RotatedTranslated, EShapeSubType.RotatedTranslated, sCollideRotatedTranslatedVsRotatedTranslated);
		CollisionDispatch.sRegisterCastShape(EShapeSubType.RotatedTranslated, EShapeSubType.RotatedTranslated, sCastRotatedTranslatedVsRotatedTranslated);
	}

	// See: Shape::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn inStream)
	{
		base.RestoreBinaryState(inStream);

		inStream.Read(mCenterOfMass);
		inStream.Read(mRotation);
		mIsRotationIdentity = mRotation.IsClose(Quat.sIdentity());
	}

	// Helper functions called by CollisionDispatch
	private static void sCollideRotatedTranslatedVsShape(Shape inShape1, Shape inShape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, in CollideShapeSettings inCollideShapeSettings, ref CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
		JPH.Assert(inShape1.GetSubType() == EShapeSubType.RotatedTranslated);
		RotatedTranslatedShape shape1 = (RotatedTranslatedShape)inShape1;

		// Get world transform of 1
		Mat44 transform1 = inCenterOfMassTransform1 * Mat44.sRotation(shape1.mRotation);

		CollisionDispatch.sCollideShapeVsShape(shape1.mInnerShape, inShape2, shape1.TransformScale(inScale1), inScale2, transform1, inCenterOfMassTransform2, inSubShapeIDCreator1, inSubShapeIDCreator2, inCollideShapeSettings, ref ioCollector, inShapeFilter);
	}

	private static void sCollideShapeVsRotatedTranslated(Shape inShape1, Shape inShape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, in CollideShapeSettings inCollideShapeSettings, ref CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
		JPH.Assert(inShape2.GetSubType() == EShapeSubType.RotatedTranslated);
		RotatedTranslatedShape shape2 = (RotatedTranslatedShape)inShape2;

		// Get world transform of 2
		Mat44 transform2 = inCenterOfMassTransform2 * Mat44.sRotation(shape2.mRotation);

		CollisionDispatch.sCollideShapeVsShape(inShape1, shape2.mInnerShape, inScale1, shape2.TransformScale(inScale2), inCenterOfMassTransform1, transform2, inSubShapeIDCreator1, inSubShapeIDCreator2, inCollideShapeSettings, ref ioCollector, inShapeFilter);
	}

	private static void sCollideRotatedTranslatedVsRotatedTranslated(Shape inShape1, Shape inShape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, in CollideShapeSettings inCollideShapeSettings, ref CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
		JPH.Assert(inShape1.GetSubType() == EShapeSubType.RotatedTranslated);
		RotatedTranslatedShape shape1 = (RotatedTranslatedShape)inShape1;
		JPH.Assert(inShape2.GetSubType() == EShapeSubType.RotatedTranslated);
		RotatedTranslatedShape shape2 = (RotatedTranslatedShape)inShape2;

		// Get world transform of 1 and 2
		Mat44 transform1 = inCenterOfMassTransform1 * Mat44.sRotation(shape1.mRotation);
		Mat44 transform2 = inCenterOfMassTransform2 * Mat44.sRotation(shape2.mRotation);

		CollisionDispatch.sCollideShapeVsShape(shape1.mInnerShape, shape2.mInnerShape, shape1.TransformScale(inScale1), shape2.TransformScale(inScale2), transform1, transform2, inSubShapeIDCreator1, inSubShapeIDCreator2, inCollideShapeSettings, ref ioCollector, inShapeFilter);
	}

	private static void sCastRotatedTranslatedVsShape(in ShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, Shape inShape, Vec3Arg inScale, ShapeFilter inShapeFilter, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, ref CastShapeCollector ioCollector)
	{
		// Fetch rotated translated shape from cast shape
		JPH.Assert(inShapeCast.mShape.GetSubType() == EShapeSubType.RotatedTranslated);
		RotatedTranslatedShape shape1 = (RotatedTranslatedShape)inShapeCast.mShape;

		// Transform the shape cast and update the shape
		Mat44 transform = inShapeCast.mCenterOfMassStart * Mat44.sRotation(shape1.mRotation);
		Vec3 scale = shape1.TransformScale(inShapeCast.mScale);
		ShapeCast shape_cast = new ShapeCast(shape1.mInnerShape, scale, transform, inShapeCast.mDirection);

		CollisionDispatch.sCastShapeVsShapeLocalSpace(shape_cast, inShapeCastSettings, inShape, inScale, inShapeFilter, inCenterOfMassTransform2, inSubShapeIDCreator1, inSubShapeIDCreator2, ref ioCollector);
	}

	private static void sCastShapeVsRotatedTranslated(in ShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, Shape inShape, Vec3Arg inScale, ShapeFilter inShapeFilter, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, ref CastShapeCollector ioCollector)
	{
		JPH.Assert(inShape.GetSubType() == EShapeSubType.RotatedTranslated);
		RotatedTranslatedShape shape = (RotatedTranslatedShape)inShape;

		// Determine the local transform
		Mat44 local_transform = Mat44.sRotation(shape.mRotation);

		// Transform the shape cast
		ShapeCast shape_cast = inShapeCast.PostTransformed(local_transform.Transposed3x3());

		CollisionDispatch.sCastShapeVsShapeLocalSpace(shape_cast, inShapeCastSettings, shape.mInnerShape, shape.TransformScale(inScale), inShapeFilter, inCenterOfMassTransform2 * local_transform, inSubShapeIDCreator1, inSubShapeIDCreator2, ref ioCollector);
	}

	private static void sCastRotatedTranslatedVsRotatedTranslated(in ShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, Shape inShape, Vec3Arg inScale, ShapeFilter inShapeFilter, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, ref CastShapeCollector ioCollector)
	{
		JPH.Assert(inShapeCast.mShape.GetSubType() == EShapeSubType.RotatedTranslated);
		RotatedTranslatedShape shape1 = (RotatedTranslatedShape)inShapeCast.mShape;
		JPH.Assert(inShape.GetSubType() == EShapeSubType.RotatedTranslated);
		RotatedTranslatedShape shape2 = (RotatedTranslatedShape)inShape;

		// Determine the local transform of shape 2
		Mat44 local_transform2 = Mat44.sRotation(shape2.mRotation);
		Mat44 local_transform2_transposed = local_transform2.Transposed3x3();

		// Transform the shape cast and update the shape
		Mat44 transform = (local_transform2_transposed * inShapeCast.mCenterOfMassStart) * Mat44.sRotation(shape1.mRotation);
		Vec3 scale = shape1.TransformScale(inShapeCast.mScale);
		ShapeCast shape_cast = new ShapeCast(shape1.mInnerShape, scale, transform, local_transform2_transposed.Multiply3x3(inShapeCast.mDirection));

		CollisionDispatch.sCastShapeVsShapeLocalSpace(shape_cast, inShapeCastSettings, shape2.mInnerShape, shape2.TransformScale(inScale), inShapeFilter, inCenterOfMassTransform2 * local_transform2, inSubShapeIDCreator1, inSubShapeIDCreator2, ref ioCollector);
	}

	/// <summary>
	/// If mRotation is close to identity (put here because it falls in padding bytes)
	/// </summary>
	private bool mIsRotationIdentity;

	/// <summary>
	/// Position of the center of mass
	/// </summary>
	private Vec3 mCenterOfMass;

	/// <summary>
	/// Rotation of the child shape
	/// </summary>
	private Quat mRotation;
}
