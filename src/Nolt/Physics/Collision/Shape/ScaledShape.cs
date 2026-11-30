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
	public ScaledShapeSettings(ShapeSettings shape, Vec3 scale) : base(shape)
	{
		Scale = scale;
	}

	/// <summary>
	/// Variant that uses a concrete shape, which means this object cannot be serialized.
	/// </summary>
	public ScaledShapeSettings(Shape shape, Vec3 scale) : base(shape)
	{
		Scale = scale;
	}

	// See: ShapeSettings
	public override Result<Shape> Create()
	{
		if (CachedResult.IsEmpty())
		{
			Shape shape = new ScaledShape(this, ref CachedResult);
		}
		return CachedResult;
	}

	[Serialize(0, "mScale")]
	public Vec3 Scale = new(1, 1, 1);
}

/// <summary>
/// A shape that scales a child shape in local space of that shape. The scale can be non-uniform and can even turn it inside out when one or three components of the scale are negative.
/// </summary>
public sealed class ScaledShape : DecoratedShape
{
	/// <summary>
	/// Constructor
	/// </summary>
	public ScaledShape() : base(ShapeSubType.Scaled) { }

	public ScaledShape(ScaledShapeSettings settings, ref Result<Shape> result) : base(ShapeSubType.Scaled, settings, out result)
	{
		_scale = settings.Scale;

		if (result.HasError())
			return;

		if (ScaleHelpers.IsZeroScale(settings.Scale))
		{
			result.SetError("Can't use zero scale!");
			return;
		}

		result.Set(this);
	}

	/// <summary>
	/// Constructor that decorates another shape with a scale
	/// </summary>
	public ScaledShape(Shape shape, Vec3 scale) : base(ShapeSubType.Scaled, shape)
	{
		_scale = scale;
		JPH.Assert(!ScaleHelpers.IsZeroScale(_scale));
	}

	/// <summary>
	/// Get the scale
	/// </summary>
	public Vec3 GetScale() => _scale;

	// See Shape::GetCenterOfMass
	public override Vec3 GetCenterOfMass() => _scale * InnerShape.GetCenterOfMass();

	// See Shape::GetLocalBounds
	public override AABox GetLocalBounds() => InnerShape.GetLocalBounds().Scaled(_scale);

	// See Shape::GetWorldSpaceBounds
	public override AABox GetWorldSpaceBounds(Mat44 centerOfMassTransform, Vec3 scale) => InnerShape.GetWorldSpaceBounds(centerOfMassTransform, scale * _scale);
	// using Shape::GetWorldSpaceBounds;

	// See Shape::GetInnerRadius
	public override float GetInnerRadius() => _scale.ReduceMin() * InnerShape.GetInnerRadius();

	// See Shape::GetMassProperties
	public override MassProperties GetMassProperties()
	{
		MassProperties p = InnerShape.GetMassProperties();
		p.Scale(_scale);
		return p;
	}

	// See Shape::GetSubShapeTransformedShape
	public override TransformedShape GetSubShapeTransformedShape(in SubShapeID subShapeID, Vec3 positionCOM, Quat rotation, Vec3 scale, out SubShapeID remainder)
	{
		// We don't use any bits in the sub shape ID
		remainder = subShapeID;

		TransformedShape ts = new((RVec3)positionCOM, rotation, InnerShape, new BodyID());
		ts.SetShapeScale(scale * _scale);
		return ts;
	}

	// See Shape::GetSurfaceNormal
	public override Vec3 GetSurfaceNormal(in SubShapeID subShapeID, Vec3 localSurfacePosition)
	{
		// Transform the surface point to local space and pass the query on
		Vec3 normal = InnerShape.GetSurfaceNormal(subShapeID, localSurfacePosition / _scale);

		// Need to transform the plane normals using inScale
		// Transforming a direction with matrix M is done through multiplying by (M^-1)^T
		// In this case M is a diagonal matrix with the scale vector, so we need to multiply our normal by 1 / scale and renormalize afterwards
		return (normal / _scale).Normalized();
	}

	// See Shape::GetSupportingFace
	public override void GetSupportingFace(in SubShapeID subShapeID, Vec3 direction, Vec3 scale, Mat44 centerOfMassTransform, ref StaticArray<Vec3, Storage_32<Vec3>> vertices) => InnerShape.GetSupportingFace(subShapeID, direction, scale * _scale, centerOfMassTransform, ref vertices);

	// See Shape::GetSubmergedVolume
	public override void GetSubmergedVolume(Mat44 centerOfMassTransform, Vec3 scale, in Plane surface, out float totalVolume, out float submergedVolume, out Vec3 centerOfBuoyancy
#if JPH_DEBUG_RENDERER
		, RVec3Arg baseOffset
#endif
		)
	{
		InnerShape.GetSubmergedVolume(centerOfMassTransform, scale * _scale, surface, out totalVolume, out submergedVolume, out centerOfBuoyancy
#if JPH_DEBUG_RENDERER
			, baseOffset
#endif
		);
	}

#if JPH_DEBUG_RENDERER
	// See Shape::Draw
	public override void Draw(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3 scale, Color color, bool useMaterialColors, bool drawWireframe)
	{
		InnerShape.Draw(renderer, centerOfMassTransform, scale * _scale, color, useMaterialColors, drawWireframe);
	}

	// See Shape::DrawGetSupportFunction
	public override void DrawGetSupportFunction(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3 scale, Color color, bool drawSupportDirection)
	{
		InnerShape.DrawGetSupportFunction(renderer, centerOfMassTransform, scale * _scale, color, drawSupportDirection);
	}

	// See Shape::DrawGetSupportingFace
	public override void DrawGetSupportingFace(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3 scale)
	{
		InnerShape.DrawGetSupportingFace(renderer, centerOfMassTransform, scale * _scale);
	}
#endif // JPH_DEBUG_RENDERER

	// See Shape::CastRay
	public override bool CastRay(in RayCast ray, in SubShapeIDCreator subShapeIDCreator, ref RayCastResult hit)
	{
		Vec3 invScale = _scale.Reciprocal();
		RayCast scaledRay = new(invScale * ray.Origin, invScale * ray.Direction);
		return InnerShape.CastRay(scaledRay, subShapeIDCreator, ref hit);
	}

	public override void CastRay(in RayCast ray, in RayCastSettings rayCastSettings, in SubShapeIDCreator subShapeIDCreator, CastRayCollector collector, ShapeFilter shapeFilter = null)
	{
		shapeFilter ??= new ShapeFilter();

		// Test shape filter
		if (!shapeFilter.ShouldCollide(this, subShapeIDCreator.GetID()))
			return;

		Vec3 invScale = _scale.Reciprocal();
		RayCast scaledRay = new(invScale * ray.Origin, invScale * ray.Direction);
		InnerShape.CastRay(scaledRay, rayCastSettings, subShapeIDCreator, collector, shapeFilter);
		return;
	}

	// See: Shape::CollidePoint
	public override void CollidePoint(Vec3 point, in SubShapeIDCreator subShapeIDCreator, CollidePointCollector collector, ShapeFilter shapeFilter = null)
	{
		shapeFilter ??= new ShapeFilter();

		// Test shape filter
		if (!shapeFilter.ShouldCollide(this, subShapeIDCreator.GetID()))
			return;

		Vec3 invScale = _scale.Reciprocal();
		InnerShape.CollidePoint(invScale * point, subShapeIDCreator, collector, shapeFilter);
	}

	// See: Shape::CollideSoftBodyVertices
	public override void CollideSoftBodyVertices(Mat44 centerOfMassTransform, Vec3 scale, in CollideSoftBodyVertexIterator vertices, uint numVertices, int collidingShapeIndex) => InnerShape.CollideSoftBodyVertices(centerOfMassTransform, scale * _scale, vertices, numVertices, collidingShapeIndex);

	// See Shape::CollectTransformedShapes
	public override void CollectTransformedShapes(in AABox box, Vec3 positionCOM, Quat rotation, Vec3 scale, in SubShapeIDCreator subShapeIDCreator, TransformedShapeCollector collector, ShapeFilter shapeFilter)
	{
		// Test shape filter
		if (!shapeFilter.ShouldCollide(this, subShapeIDCreator.GetID()))
			return;

		InnerShape.CollectTransformedShapes(box, positionCOM, rotation, scale * _scale, subShapeIDCreator, collector, shapeFilter);
	}

	// See Shape::TransformShape
	public override void TransformShape(Mat44 centerOfMassTransform, TransformedShapeCollector collector) => InnerShape.TransformShape(centerOfMassTransform * Mat44.Scale(_scale), collector);

	// See Shape::GetTrianglesStart
	public override void GetTrianglesStart(ref GetTrianglesContext context, in AABox box, Vec3 positionCOM, Quat rotation, Vec3 scale) => JPH.Assert(false, "Cannot call on non-leaf shapes, use CollectTransformedShapes to collect the leaves first!");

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

		stream.Write(_scale);
	}

	// See Shape::GetStats
	public override Stats GetStats() => new Stats((nuint)Unsafe.SizeOf<ScaledShape>(), 0);

	// See Shape::GetVolume
	public override float GetVolume() => MathF.Abs(_scale.GetX() * _scale.GetY() * _scale.GetZ()) * InnerShape.GetVolume();

	// See Shape::IsValidScale
	public override bool IsValidScale(Vec3 scale) => InnerShape.IsValidScale(scale * _scale);

	// See Shape::MakeScaleValid
	public override Vec3 MakeScaleValid(Vec3 scale) => InnerShape.MakeScaleValid(_scale * scale) / _scale;

	// Register shape functions with the registry
	public static unsafe void Register()
	{
		ref ShapeFunctions f = ref ShapeFunctions.Get(ShapeSubType.Scaled);
		f.Construct = () => new ScaledShape();
		f.Color = Color.Yellow;

		foreach (ShapeSubType s in AllSubShapeTypes)
		{
			CollisionDispatch.RegisterCollideShape(ShapeSubType.Scaled, s, &CollideScaledVsShape);
			CollisionDispatch.RegisterCollideShape(s, ShapeSubType.Scaled, &CollideShapeVsScaled);
			CollisionDispatch.RegisterCastShape(ShapeSubType.Scaled, s, &CastScaledVsShape);
			CollisionDispatch.RegisterCastShape(s, ShapeSubType.Scaled, &CastShapeVsScaled);
		}
	}

	// See: Shape::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref _scale);
	}

	// Helper functions called by CollisionDispatch
	private static void CollideScaledVsShape(Shape inShape1, Shape shape2, Vec3 scale1, Vec3 scale2, Mat44 centerOfMassTransform1, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
	{
		JPH.Assert(inShape1.GetSubType() == ShapeSubType.Scaled);
		ScaledShape shape1 = JPH.StaticCast<ScaledShape>(inShape1);

		CollisionDispatch.CollideShapeVsShape(shape1.GetInnerShape(), shape2, scale1 * shape1.GetScale(), scale2, centerOfMassTransform1, centerOfMassTransform2, subShapeIDCreator1, subShapeIDCreator2, collideShapeSettings, collector, shapeFilter);
	}

	private static void CollideShapeVsScaled(Shape shape1, Shape inShape2, Vec3 scale1, Vec3 scale2, Mat44 centerOfMassTransform1, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
	{
		JPH.Assert(inShape2.GetSubType() == ShapeSubType.Scaled);
		ScaledShape shape2 = JPH.StaticCast<ScaledShape>(inShape2);

		CollisionDispatch.CollideShapeVsShape(shape1, shape2.GetInnerShape(), scale1, scale2 * shape2.GetScale(), centerOfMassTransform1, centerOfMassTransform2, subShapeIDCreator1, subShapeIDCreator2, collideShapeSettings, collector, shapeFilter);
	}

	private static void CastScaledVsShape(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Shape inShape, Vec3 scale, ShapeFilter shapeFilter, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
	{
		JPH.Assert(shapeCast.Shape.GetSubType() == ShapeSubType.Scaled);
		ScaledShape shape = JPH.StaticCast<ScaledShape>(shapeCast.Shape);

		ShapeCast scaledCast = new(shape.GetInnerShape(), shapeCast.Scale * shape.GetScale(), shapeCast.CenterOfMassStart, shapeCast.Direction);
		CollisionDispatch.CastShapeVsShapeLocalSpace(scaledCast, shapeCastSettings, inShape, scale, shapeFilter, centerOfMassTransform2, subShapeIDCreator1, subShapeIDCreator2, collector);
	}

	private static void CastShapeVsScaled(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Shape inShape, Vec3 scale, ShapeFilter shapeFilter, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
	{
		JPH.Assert(inShape.GetSubType() == ShapeSubType.Scaled);
		ScaledShape shape = JPH.StaticCast<ScaledShape>(inShape);

		CollisionDispatch.CastShapeVsShapeLocalSpace(shapeCast, shapeCastSettings, shape.InnerShape, scale * shape._scale, shapeFilter, centerOfMassTransform2, subShapeIDCreator1, subShapeIDCreator2, collector);
	}

	private Vec3 _scale = new(1, 1, 1);
}
