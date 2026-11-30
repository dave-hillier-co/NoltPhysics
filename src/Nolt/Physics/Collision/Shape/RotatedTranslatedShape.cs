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
	public RotatedTranslatedShapeSettings(Vec3Arg position, QuatArg rotation, ShapeSettings shape) : base(shape)
	{
		mPosition = position;
		mRotation = rotation;
	}

	/// <summary>
	/// Variant that uses a concrete shape, which means this object cannot be serialized.
	/// </summary>
	public RotatedTranslatedShapeSettings(Vec3Arg position, QuatArg rotation, Shape shape) : base(shape)
	{
		mPosition = position;
		mRotation = rotation;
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
	public RotatedTranslatedShape() : base(EShapeSubType.RotatedTranslated) { }

	public RotatedTranslatedShape(RotatedTranslatedShapeSettings settings, ref Result<Shape> result) : base(EShapeSubType.RotatedTranslated, settings, out result)
	{
		if (result.HasError())
			return;

		// Calculate center of mass position
		mCenterOfMass = settings.mPosition + settings.mRotation * mInnerShape.GetCenterOfMass();

		// Store rotation (position is always zero because we center around the center of mass)
		mRotation = settings.mRotation;
		mIsRotationIdentity = mRotation.IsClose(Quat.sIdentity());

		result.Set(this);
	}

	public RotatedTranslatedShape(Vec3Arg position, QuatArg rotation, Shape shape) : base(EShapeSubType.RotatedTranslated, shape)
	{
		// Calculate center of mass position
		mCenterOfMass = position + rotation * mInnerShape.GetCenterOfMass();

		// Store rotation (position is always zero because we center around the center of mass)
		mRotation = rotation;
		mIsRotationIdentity = mRotation.IsClose(Quat.sIdentity());
	}

	/// <summary>
	/// Access the rotation that is applied to the inner shape
	/// </summary>
	public Quat GetRotation() => mRotation;

	/// <summary>
	/// Access the translation that has been applied to the inner shape
	/// </summary>
	public Vec3 GetPosition() => mCenterOfMass - mRotation * mInnerShape.GetCenterOfMass();

	// See Shape::GetCenterOfMass
	public override Vec3 GetCenterOfMass() => mCenterOfMass;

	// See Shape::GetLocalBounds
	public override AABox GetLocalBounds() => mInnerShape.GetLocalBounds().Transformed(Mat44.sRotation(mRotation));

	// See Shape::GetWorldSpaceBounds
	// Port: SkipLocalsInit, the source's Mat44 temporaries are uninitialised; a zeroed frame costs 4 stores per call
	[System.Runtime.CompilerServices.SkipLocalsInit]
	public override AABox GetWorldSpaceBounds(Mat44Arg centerOfMassTransform, Vec3Arg scale)
	{
		Mat44 transform = centerOfMassTransform * Mat44.sRotation(mRotation);
		return mInnerShape.GetWorldSpaceBounds(transform, TransformScale(scale));
	}
	// using Shape::GetWorldSpaceBounds;

	// See Shape::GetInnerRadius
	public override float GetInnerRadius() => mInnerShape.GetInnerRadius();

	// See Shape::GetMassProperties
	public override MassProperties GetMassProperties()
	{
		// Rotate inertia of child into place
		MassProperties p = mInnerShape.GetMassProperties();
		p.Rotate(Mat44.sRotation(mRotation));
		return p;
	}

	// See Shape::GetSubShapeTransformedShape
	public override TransformedShape GetSubShapeTransformedShape(in SubShapeID subShapeID, Vec3Arg positionCOM, QuatArg rotation, Vec3Arg scale, out SubShapeID remainder)
	{
		// We don't use any bits in the sub shape ID
		remainder = subShapeID;

		TransformedShape ts = new((RVec3)positionCOM, rotation * mRotation, mInnerShape, new BodyID());
		ts.SetShapeScale(TransformScale(scale));
		return ts;
	}

	// See Shape::GetSurfaceNormal
	public override Vec3 GetSurfaceNormal(in SubShapeID subShapeID, Vec3Arg localSurfacePosition)
	{
		// Transform surface position to local space and pass call on
		Mat44 transform = Mat44.sRotation(mRotation.Conjugated());
		Vec3 normal = mInnerShape.GetSurfaceNormal(subShapeID, transform * localSurfacePosition);

		// Transform normal to this shape's space
		return transform.Multiply3x3Transposed(normal);
	}

	// See Shape::GetSupportingFace
	public override void GetSupportingFace(in SubShapeID subShapeID, Vec3Arg direction, Vec3Arg scale, Mat44Arg centerOfMassTransform, ref StaticArray<Vec3, Storage_32<Vec3>> vertices)
	{
		Mat44 transform = Mat44.sRotation(mRotation);
		mInnerShape.GetSupportingFace(subShapeID, transform.Multiply3x3Transposed(direction), TransformScale(scale), centerOfMassTransform * transform, ref vertices);
	}

	// See Shape::GetSubmergedVolume
	public override void GetSubmergedVolume(Mat44Arg centerOfMassTransform, Vec3Arg scale, in Plane surface, out float totalVolume, out float submergedVolume, out Vec3 centerOfBuoyancy
#if JPH_DEBUG_RENDERER
		, RVec3Arg baseOffset
#endif
	)
	{
		// Get center of mass transform of child
		Mat44 transform = centerOfMassTransform * Mat44.sRotation(mRotation);

		// Recurse to child
		mInnerShape.GetSubmergedVolume(transform, TransformScale(scale), surface, out totalVolume, out submergedVolume, out centerOfBuoyancy
#if JPH_DEBUG_RENDERER
			, baseOffset
#endif
		);
	}

#if JPH_DEBUG_RENDERER
	// See Shape::Draw
	public override void Draw(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3Arg scale, ColorArg color, bool useMaterialColors, bool drawWireframe)
	{
		mInnerShape.Draw(renderer, centerOfMassTransform * Mat44.sRotation(mRotation), TransformScale(scale), color, useMaterialColors, drawWireframe);
	}

	// See Shape::DrawGetSupportFunction
	public override void DrawGetSupportFunction(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3Arg scale, ColorArg color, bool drawSupportDirection)
	{
		mInnerShape.DrawGetSupportFunction(renderer, centerOfMassTransform * Mat44.sRotation(mRotation), TransformScale(scale), color, drawSupportDirection);
	}

	// See Shape::DrawGetSupportingFace
	public override void DrawGetSupportingFace(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3Arg scale)
	{
		mInnerShape.DrawGetSupportingFace(renderer, centerOfMassTransform * Mat44.sRotation(mRotation), TransformScale(scale));
	}
#endif // JPH_DEBUG_RENDERER

	// See Shape::CastRay
	public override bool CastRay(in RayCast inRay, in SubShapeIDCreator subShapeIDCreator, ref RayCastResult hit)
	{
		// Transform the ray
		Mat44 transform = Mat44.sRotation(mRotation.Conjugated());
		RayCast ray = inRay.Transformed(transform);

		return mInnerShape.CastRay(ray, subShapeIDCreator, ref hit);
	}

	public override void CastRay(in RayCast inRay, in RayCastSettings rayCastSettings, in SubShapeIDCreator subShapeIDCreator, CastRayCollector collector, ShapeFilter shapeFilter = null)
	{
		shapeFilter ??= new ShapeFilter();
		// Test shape filter
		if (!shapeFilter.ShouldCollide(this, subShapeIDCreator.GetID()))
			return;

		// Transform the ray
		Mat44 transform = Mat44.sRotation(mRotation.Conjugated());
		RayCast ray = inRay.Transformed(transform);

		mInnerShape.CastRay(ray, rayCastSettings, subShapeIDCreator, collector, shapeFilter);
		return;
	}

	public override void CollidePoint(Vec3Arg point, in SubShapeIDCreator subShapeIDCreator, CollidePointCollector collector, ShapeFilter shapeFilter = null)
	{
		shapeFilter ??= new ShapeFilter();
		// Test shape filter
		if (!shapeFilter.ShouldCollide(this, subShapeIDCreator.GetID()))
			return;

		// Transform the point
		Mat44 transform = Mat44.sRotation(mRotation.Conjugated());
		mInnerShape.CollidePoint(transform * point, subShapeIDCreator, collector, shapeFilter);
	}

	// See: Shape::CollideSoftBodyVertices
	public override void CollideSoftBodyVertices(Mat44Arg centerOfMassTransform, Vec3Arg scale, in CollideSoftBodyVertexIterator vertices, uint numVertices, int collidingShapeIndex) => mInnerShape.CollideSoftBodyVertices(centerOfMassTransform * Mat44.sRotation(mRotation), TransformScale(scale), vertices, numVertices, collidingShapeIndex);

	// See Shape::CollectTransformedShapes
	public override void CollectTransformedShapes(in AABox box, Vec3Arg positionCOM, QuatArg rotation, Vec3Arg scale, in SubShapeIDCreator subShapeIDCreator, TransformedShapeCollector collector, ShapeFilter shapeFilter)
	{
		// Test shape filter
		if (!shapeFilter.ShouldCollide(this, subShapeIDCreator.GetID()))
			return;

		mInnerShape.CollectTransformedShapes(box, positionCOM, rotation * mRotation, TransformScale(scale), subShapeIDCreator, collector, shapeFilter);
	}

	// See Shape::TransformShape
	public override void TransformShape(Mat44Arg centerOfMassTransform, TransformedShapeCollector collector) => mInnerShape.TransformShape(centerOfMassTransform * Mat44.sRotation(mRotation), collector);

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

		stream.Write(mCenterOfMass);
		stream.Write(mRotation);
	}

	// See Shape::GetStats
	public override Stats GetStats() => new Stats((size_t)Unsafe.SizeOf<RotatedTranslatedShape>(), 0);

	// See Shape::GetVolume
	public override float GetVolume() => mInnerShape.GetVolume();

	// See Shape::IsValidScale
	public override bool IsValidScale(Vec3Arg scale)
	{
		if (ScaleHelpers.IsZeroScale(scale)) // Shape::IsValidScale inlined: the source calls it non-virtually
			return false;

		if (mIsRotationIdentity || ScaleHelpers.IsUniformScale(scale))
			return mInnerShape.IsValidScale(scale);

		if (!ScaleHelpers.CanScaleBeRotated(mRotation, scale))
			return false;

		return mInnerShape.IsValidScale(ScaleHelpers.RotateScale(mRotation, scale));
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
	public Vec3 TransformScale(Vec3Arg scale)
	{
		// We don't need to transform uniform scale or if the rotation is identity
		if (mIsRotationIdentity || ScaleHelpers.IsUniformScale(scale))
			return scale;

		return ScaleHelpers.RotateScale(mRotation, scale);
	}

	// Register shape functions with the registry
	public static unsafe void sRegister()
	{
		ref ShapeFunctions f = ref ShapeFunctions.sGet(EShapeSubType.RotatedTranslated);
		f.mConstruct = () => new RotatedTranslatedShape();
		f.mColor = Color.sBlue;

		foreach (EShapeSubType s in sAllSubShapeTypes)
		{
			CollisionDispatch.sRegisterCollideShape(EShapeSubType.RotatedTranslated, s, &sCollideRotatedTranslatedVsShape);
			CollisionDispatch.sRegisterCollideShape(s, EShapeSubType.RotatedTranslated, &sCollideShapeVsRotatedTranslated);
			CollisionDispatch.sRegisterCastShape(EShapeSubType.RotatedTranslated, s, &sCastRotatedTranslatedVsShape);
			CollisionDispatch.sRegisterCastShape(s, EShapeSubType.RotatedTranslated, &sCastShapeVsRotatedTranslated);
		}

		CollisionDispatch.sRegisterCollideShape(EShapeSubType.RotatedTranslated, EShapeSubType.RotatedTranslated, &sCollideRotatedTranslatedVsRotatedTranslated);
		CollisionDispatch.sRegisterCastShape(EShapeSubType.RotatedTranslated, EShapeSubType.RotatedTranslated, &sCastRotatedTranslatedVsRotatedTranslated);
	}

	// See: Shape::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref mCenterOfMass);
		stream.Read(ref mRotation);
		mIsRotationIdentity = mRotation.IsClose(Quat.sIdentity());
	}

	// Helper functions called by CollisionDispatch
	private static void sCollideRotatedTranslatedVsShape(Shape inShape1, Shape shape2, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
	{
		JPH.Assert(inShape1.GetSubType() == EShapeSubType.RotatedTranslated);
		RotatedTranslatedShape shape1 = JPH.sStaticCast<RotatedTranslatedShape>(inShape1);

		// Get world transform of 1
		Mat44 transform1 = centerOfMassTransform1 * Mat44.sRotation(shape1.mRotation);

		CollisionDispatch.sCollideShapeVsShape(shape1.mInnerShape, shape2, shape1.TransformScale(scale1), scale2, transform1, centerOfMassTransform2, subShapeIDCreator1, subShapeIDCreator2, collideShapeSettings, collector, shapeFilter);
	}

	private static void sCollideShapeVsRotatedTranslated(Shape shape1, Shape inShape2, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
	{
		JPH.Assert(inShape2.GetSubType() == EShapeSubType.RotatedTranslated);
		RotatedTranslatedShape shape2 = JPH.sStaticCast<RotatedTranslatedShape>(inShape2);

		// Get world transform of 2
		Mat44 transform2 = centerOfMassTransform2 * Mat44.sRotation(shape2.mRotation);

		CollisionDispatch.sCollideShapeVsShape(shape1, shape2.mInnerShape, scale1, shape2.TransformScale(scale2), centerOfMassTransform1, transform2, subShapeIDCreator1, subShapeIDCreator2, collideShapeSettings, collector, shapeFilter);
	}

	private static void sCollideRotatedTranslatedVsRotatedTranslated(Shape inShape1, Shape inShape2, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
	{
		JPH.Assert(inShape1.GetSubType() == EShapeSubType.RotatedTranslated);
		RotatedTranslatedShape shape1 = JPH.sStaticCast<RotatedTranslatedShape>(inShape1);
		JPH.Assert(inShape2.GetSubType() == EShapeSubType.RotatedTranslated);
		RotatedTranslatedShape shape2 = JPH.sStaticCast<RotatedTranslatedShape>(inShape2);

		// Get world transform of 1 and 2
		Mat44 transform1 = centerOfMassTransform1 * Mat44.sRotation(shape1.mRotation);
		Mat44 transform2 = centerOfMassTransform2 * Mat44.sRotation(shape2.mRotation);

		CollisionDispatch.sCollideShapeVsShape(shape1.mInnerShape, shape2.mInnerShape, shape1.TransformScale(scale1), shape2.TransformScale(scale2), transform1, transform2, subShapeIDCreator1, subShapeIDCreator2, collideShapeSettings, collector, shapeFilter);
	}

	private static void sCastRotatedTranslatedVsShape(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Shape shape, Vec3Arg inScale, ShapeFilter shapeFilter, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
	{
		// Fetch rotated translated shape from cast shape
		JPH.Assert(shapeCast.mShape.GetSubType() == EShapeSubType.RotatedTranslated);
		RotatedTranslatedShape shape1 = JPH.sStaticCast<RotatedTranslatedShape>(shapeCast.mShape);

		// Transform the shape cast and update the shape
		Mat44 transform = shapeCast.mCenterOfMassStart * Mat44.sRotation(shape1.mRotation);
		Vec3 scale = shape1.TransformScale(shapeCast.mScale);
		ShapeCast shape_cast = new(shape1.mInnerShape, scale, transform, shapeCast.mDirection);

		CollisionDispatch.sCastShapeVsShapeLocalSpace(shape_cast, shapeCastSettings, shape, inScale, shapeFilter, centerOfMassTransform2, subShapeIDCreator1, subShapeIDCreator2, collector);
	}

	private static void sCastShapeVsRotatedTranslated(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Shape inShape, Vec3Arg scale, ShapeFilter shapeFilter, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
	{
		JPH.Assert(inShape.GetSubType() == EShapeSubType.RotatedTranslated);
		RotatedTranslatedShape shape = JPH.sStaticCast<RotatedTranslatedShape>(inShape);

		// Determine the local transform
		Mat44 local_transform = Mat44.sRotation(shape.mRotation);

		// Transform the shape cast
		ShapeCast shape_cast = shapeCast.PostTransformed(local_transform.Transposed3x3());

		CollisionDispatch.sCastShapeVsShapeLocalSpace(shape_cast, shapeCastSettings, shape.mInnerShape, shape.TransformScale(scale), shapeFilter, centerOfMassTransform2 * local_transform, subShapeIDCreator1, subShapeIDCreator2, collector);
	}

	private static void sCastRotatedTranslatedVsRotatedTranslated(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Shape shape, Vec3Arg inScale, ShapeFilter shapeFilter, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
	{
		JPH.Assert(shapeCast.mShape.GetSubType() == EShapeSubType.RotatedTranslated);
		RotatedTranslatedShape shape1 = JPH.sStaticCast<RotatedTranslatedShape>(shapeCast.mShape);
		JPH.Assert(shape.GetSubType() == EShapeSubType.RotatedTranslated);
		RotatedTranslatedShape shape2 = JPH.sStaticCast<RotatedTranslatedShape>(shape);

		// Determine the local transform of shape 2
		Mat44 local_transform2 = Mat44.sRotation(shape2.mRotation);
		Mat44 local_transform2_transposed = local_transform2.Transposed3x3();

		// Transform the shape cast and update the shape
		Mat44 transform = (local_transform2_transposed * shapeCast.mCenterOfMassStart) * Mat44.sRotation(shape1.mRotation);
		Vec3 scale = shape1.TransformScale(shapeCast.mScale);
		ShapeCast shape_cast = new(shape1.mInnerShape, scale, transform, local_transform2_transposed.Multiply3x3(shapeCast.mDirection));

		CollisionDispatch.sCastShapeVsShapeLocalSpace(shape_cast, shapeCastSettings, shape2.mInnerShape, shape2.TransformScale(inScale), shapeFilter, centerOfMassTransform2 * local_transform2, subShapeIDCreator1, subShapeIDCreator2, collector);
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
