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
	public ScaledShapeSettings(ShapeSettings shape, Vec3Arg scale) : base(shape)
	{
		mScale = scale;
	}

	/// <summary>
	/// Variant that uses a concrete shape, which means this object cannot be serialized.
	/// </summary>
	public ScaledShapeSettings(Shape shape, Vec3Arg scale) : base(shape)
	{
		mScale = scale;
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
	public Vec3 mScale = new(1, 1, 1);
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

	public ScaledShape(ScaledShapeSettings settings, ref Result<Shape> result) : base(EShapeSubType.Scaled, settings, out result)
	{
		mScale = settings.mScale;

		if (result.HasError())
			return;

		if (ScaleHelpers.IsZeroScale(settings.mScale))
		{
			result.SetError("Can't use zero scale!");
			return;
		}

		result.Set(this);
	}

	/// <summary>
	/// Constructor that decorates another shape with a scale
	/// </summary>
	public ScaledShape(Shape shape, Vec3Arg scale) : base(EShapeSubType.Scaled, shape)
	{
		mScale = scale;
		JPH.Assert(!ScaleHelpers.IsZeroScale(mScale));
	}

	/// <summary>
	/// Get the scale
	/// </summary>
	public Vec3 GetScale() => mScale;

	// See Shape::GetCenterOfMass
	public override Vec3 GetCenterOfMass() => mScale * mInnerShape.GetCenterOfMass();

	// See Shape::GetLocalBounds
	public override AABox GetLocalBounds() => mInnerShape.GetLocalBounds().Scaled(mScale);

	// See Shape::GetWorldSpaceBounds
	public override AABox GetWorldSpaceBounds(Mat44Arg centerOfMassTransform, Vec3Arg scale) => mInnerShape.GetWorldSpaceBounds(centerOfMassTransform, scale * mScale);
	// using Shape::GetWorldSpaceBounds;

	// See Shape::GetInnerRadius
	public override float GetInnerRadius() => mScale.ReduceMin() * mInnerShape.GetInnerRadius();

	// See Shape::GetMassProperties
	public override MassProperties GetMassProperties()
	{
		MassProperties p = mInnerShape.GetMassProperties();
		p.Scale(mScale);
		return p;
	}

	// See Shape::GetSubShapeTransformedShape
	public override TransformedShape GetSubShapeTransformedShape(in SubShapeID subShapeID, Vec3Arg positionCOM, QuatArg rotation, Vec3Arg scale, out SubShapeID remainder)
	{
		// We don't use any bits in the sub shape ID
		remainder = subShapeID;

		TransformedShape ts = new((RVec3)positionCOM, rotation, mInnerShape, new BodyID());
		ts.SetShapeScale(scale * mScale);
		return ts;
	}

	// See Shape::GetSurfaceNormal
	public override Vec3 GetSurfaceNormal(in SubShapeID subShapeID, Vec3Arg localSurfacePosition)
	{
		// Transform the surface point to local space and pass the query on
		Vec3 normal = mInnerShape.GetSurfaceNormal(subShapeID, localSurfacePosition / mScale);

		// Need to transform the plane normals using inScale
		// Transforming a direction with matrix M is done through multiplying by (M^-1)^T
		// In this case M is a diagonal matrix with the scale vector, so we need to multiply our normal by 1 / scale and renormalize afterwards
		return (normal / mScale).Normalized();
	}

	// See Shape::GetSupportingFace
	public override void GetSupportingFace(in SubShapeID subShapeID, Vec3Arg direction, Vec3Arg scale, Mat44Arg centerOfMassTransform, ref StaticArray<Vec3, Storage_32<Vec3>> vertices) => mInnerShape.GetSupportingFace(subShapeID, direction, scale * mScale, centerOfMassTransform, ref vertices);

	// See Shape::GetSubmergedVolume
	public override void GetSubmergedVolume(Mat44Arg centerOfMassTransform, Vec3Arg scale, in Plane surface, out float totalVolume, out float submergedVolume, out Vec3 centerOfBuoyancy
#if JPH_DEBUG_RENDERER
		, RVec3Arg baseOffset
#endif
		)
	{
		mInnerShape.GetSubmergedVolume(centerOfMassTransform, scale * mScale, surface, out totalVolume, out submergedVolume, out centerOfBuoyancy
#if JPH_DEBUG_RENDERER
			, baseOffset
#endif
		);
	}

#if JPH_DEBUG_RENDERER
	// See Shape::Draw
	public override void Draw(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3Arg scale, ColorArg color, bool useMaterialColors, bool drawWireframe)
	{
		mInnerShape.Draw(renderer, centerOfMassTransform, scale * mScale, color, useMaterialColors, drawWireframe);
	}

	// See Shape::DrawGetSupportFunction
	public override void DrawGetSupportFunction(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3Arg scale, ColorArg color, bool drawSupportDirection)
	{
		mInnerShape.DrawGetSupportFunction(renderer, centerOfMassTransform, scale * mScale, color, drawSupportDirection);
	}

	// See Shape::DrawGetSupportingFace
	public override void DrawGetSupportingFace(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3Arg scale)
	{
		mInnerShape.DrawGetSupportingFace(renderer, centerOfMassTransform, scale * mScale);
	}
#endif // JPH_DEBUG_RENDERER

	// See Shape::CastRay
	public override bool CastRay(in RayCast ray, in SubShapeIDCreator subShapeIDCreator, ref RayCastResult hit)
	{
		Vec3 inv_scale = mScale.Reciprocal();
		RayCast scaled_ray = new(inv_scale * ray.mOrigin, inv_scale * ray.mDirection);
		return mInnerShape.CastRay(scaled_ray, subShapeIDCreator, ref hit);
	}

	public override void CastRay(in RayCast ray, in RayCastSettings rayCastSettings, in SubShapeIDCreator subShapeIDCreator, CastRayCollector collector, ShapeFilter shapeFilter = null)
	{
		shapeFilter ??= new ShapeFilter();

		// Test shape filter
		if (!shapeFilter.ShouldCollide(this, subShapeIDCreator.GetID()))
			return;

		Vec3 inv_scale = mScale.Reciprocal();
		RayCast scaled_ray = new(inv_scale * ray.mOrigin, inv_scale * ray.mDirection);
		mInnerShape.CastRay(scaled_ray, rayCastSettings, subShapeIDCreator, collector, shapeFilter);
		return;
	}

	// See: Shape::CollidePoint
	public override void CollidePoint(Vec3Arg point, in SubShapeIDCreator subShapeIDCreator, CollidePointCollector collector, ShapeFilter shapeFilter = null)
	{
		shapeFilter ??= new ShapeFilter();

		// Test shape filter
		if (!shapeFilter.ShouldCollide(this, subShapeIDCreator.GetID()))
			return;

		Vec3 inv_scale = mScale.Reciprocal();
		mInnerShape.CollidePoint(inv_scale * point, subShapeIDCreator, collector, shapeFilter);
	}

	// See: Shape::CollideSoftBodyVertices
	public override void CollideSoftBodyVertices(Mat44Arg centerOfMassTransform, Vec3Arg scale, in CollideSoftBodyVertexIterator vertices, uint numVertices, int collidingShapeIndex) => mInnerShape.CollideSoftBodyVertices(centerOfMassTransform, scale * mScale, vertices, numVertices, collidingShapeIndex);

	// See Shape::CollectTransformedShapes
	public override void CollectTransformedShapes(in AABox box, Vec3Arg positionCOM, QuatArg rotation, Vec3Arg scale, in SubShapeIDCreator subShapeIDCreator, TransformedShapeCollector collector, ShapeFilter shapeFilter)
	{
		// Test shape filter
		if (!shapeFilter.ShouldCollide(this, subShapeIDCreator.GetID()))
			return;

		mInnerShape.CollectTransformedShapes(box, positionCOM, rotation, scale * mScale, subShapeIDCreator, collector, shapeFilter);
	}

	// See Shape::TransformShape
	public override void TransformShape(Mat44Arg centerOfMassTransform, TransformedShapeCollector collector) => mInnerShape.TransformShape(centerOfMassTransform * Mat44.sScale(mScale), collector);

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

		stream.Write(mScale);
	}

	// See Shape::GetStats
	public override Stats GetStats() => new Stats((size_t)Unsafe.SizeOf<ScaledShape>(), 0);

	// See Shape::GetVolume
	public override float GetVolume() => MathF.Abs(mScale.GetX() * mScale.GetY() * mScale.GetZ()) * mInnerShape.GetVolume();

	// See Shape::IsValidScale
	public override bool IsValidScale(Vec3Arg scale) => mInnerShape.IsValidScale(scale * mScale);

	// See Shape::MakeScaleValid
	public override Vec3 MakeScaleValid(Vec3Arg scale) => mInnerShape.MakeScaleValid(mScale * scale) / mScale;

	// Register shape functions with the registry
	public static unsafe void sRegister()
	{
		ref ShapeFunctions f = ref ShapeFunctions.sGet(EShapeSubType.Scaled);
		f.mConstruct = () => new ScaledShape();
		f.mColor = Color.sYellow;

		foreach (EShapeSubType s in sAllSubShapeTypes)
		{
			CollisionDispatch.sRegisterCollideShape(EShapeSubType.Scaled, s, &sCollideScaledVsShape);
			CollisionDispatch.sRegisterCollideShape(s, EShapeSubType.Scaled, &sCollideShapeVsScaled);
			CollisionDispatch.sRegisterCastShape(EShapeSubType.Scaled, s, &sCastScaledVsShape);
			CollisionDispatch.sRegisterCastShape(s, EShapeSubType.Scaled, &sCastShapeVsScaled);
		}
	}

	// See: Shape::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref mScale);
	}

	// Helper functions called by CollisionDispatch
	private static void sCollideScaledVsShape(Shape inShape1, Shape shape2, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
	{
		JPH.Assert(inShape1.GetSubType() == EShapeSubType.Scaled);
		ScaledShape shape1 = JPH.sStaticCast<ScaledShape>(inShape1);

		CollisionDispatch.sCollideShapeVsShape(shape1.GetInnerShape(), shape2, scale1 * shape1.GetScale(), scale2, centerOfMassTransform1, centerOfMassTransform2, subShapeIDCreator1, subShapeIDCreator2, collideShapeSettings, collector, shapeFilter);
	}

	private static void sCollideShapeVsScaled(Shape shape1, Shape inShape2, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
	{
		JPH.Assert(inShape2.GetSubType() == EShapeSubType.Scaled);
		ScaledShape shape2 = JPH.sStaticCast<ScaledShape>(inShape2);

		CollisionDispatch.sCollideShapeVsShape(shape1, shape2.GetInnerShape(), scale1, scale2 * shape2.GetScale(), centerOfMassTransform1, centerOfMassTransform2, subShapeIDCreator1, subShapeIDCreator2, collideShapeSettings, collector, shapeFilter);
	}

	private static void sCastScaledVsShape(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Shape inShape, Vec3Arg scale, ShapeFilter shapeFilter, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
	{
		JPH.Assert(shapeCast.mShape.GetSubType() == EShapeSubType.Scaled);
		ScaledShape shape = JPH.sStaticCast<ScaledShape>(shapeCast.mShape);

		ShapeCast scaled_cast = new(shape.GetInnerShape(), shapeCast.mScale * shape.GetScale(), shapeCast.mCenterOfMassStart, shapeCast.mDirection);
		CollisionDispatch.sCastShapeVsShapeLocalSpace(scaled_cast, shapeCastSettings, inShape, scale, shapeFilter, centerOfMassTransform2, subShapeIDCreator1, subShapeIDCreator2, collector);
	}

	private static void sCastShapeVsScaled(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Shape inShape, Vec3Arg scale, ShapeFilter shapeFilter, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
	{
		JPH.Assert(inShape.GetSubType() == EShapeSubType.Scaled);
		ScaledShape shape = JPH.sStaticCast<ScaledShape>(inShape);

		CollisionDispatch.sCastShapeVsShapeLocalSpace(shapeCast, shapeCastSettings, shape.mInnerShape, scale * shape.mScale, shapeFilter, centerOfMassTransform2, subShapeIDCreator1, subShapeIDCreator2, collector);
	}

	private Vec3 mScale = new(1, 1, 1);
}
