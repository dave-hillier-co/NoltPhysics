// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Class that constructs an EmptyShape
/// </summary>
public sealed class EmptyShapeSettings : ShapeSettings
{
	public EmptyShapeSettings()
	{
	}

	public EmptyShapeSettings(Vec3 centerOfMass)
	{
		CenterOfMass = centerOfMass;
	}

	public override Result<Shape> Create()
	{
		if (CachedResult.IsEmpty())
		{
			Shape shape = new EmptyShape(this, ref CachedResult);
		}
		return CachedResult;
	}

	/// <summary>
	/// Determines the center of mass for this shape
	/// </summary>
	[Serialize(0, "mCenterOfMass")]
	public Vec3 CenterOfMass = Vec3.Zero();
}

/// <summary>
/// An empty shape that has no volume and collides with nothing.
///
/// Possible use cases:
/// - As a placeholder for a shape that will be created later. E.g. if you first need to create a body and only then know what shape it will have.
/// - If you need a kinematic body to attach a constraint to, but you don't want the body to collide with anything.
///
/// Note that, if possible, you should also put your body in an ObjectLayer that doesn't collide with anything.
/// This ensures that collisions will be filtered out at broad phase level instead of at narrow phase level, this is more efficient.
/// </summary>
public sealed class EmptyShape : Shape
{
	public EmptyShape() : base(ShapeType.Empty, ShapeSubType.Empty)
	{
	}

	// Constructor
	public EmptyShape(Vec3 centerOfMass) : base(ShapeType.Empty, ShapeSubType.Empty)
	{
		_centerOfMass = centerOfMass;
	}

	public EmptyShape(EmptyShapeSettings settings, ref Result<Shape> result) : base(ShapeType.Empty, ShapeSubType.Empty, settings, out result)
	{
		_centerOfMass = settings.CenterOfMass;
		result.Set(this);
	}

	// See: Shape
	public override Vec3 GetCenterOfMass() => _centerOfMass;

	public override AABox GetLocalBounds() => new AABox(Vec3.Zero(), Vec3.Zero());

	public override uint GetSubShapeIDBitsRecursive() => 0;

	public override float GetInnerRadius() => 0.0f;

	public override MassProperties GetMassProperties()
	{
		MassProperties massProperties = new();
		massProperties.Mass = 1.0f;
		massProperties.Inertia = Mat44.Identity();
		return massProperties;
	}

	public override PhysicsMaterial GetMaterial(in SubShapeID subShapeID) => PhysicsMaterial.Default;

	public override Vec3 GetSurfaceNormal(in SubShapeID subShapeID, Vec3 localSurfacePosition) => Vec3.Zero();

	public override void GetSubmergedVolume(Mat44 centerOfMassTransform, Vec3 scale, in Plane surface, out float totalVolume, out float submergedVolume, out Vec3 centerOfBuoyancy
#if JPH_DEBUG_RENDERER // Not using JPH_IF_DEBUG_RENDERER for Doxygen
		, RVec3Arg baseOffset
#endif
		)
	{
		totalVolume = 0.0f;
		submergedVolume = 0.0f;
		centerOfBuoyancy = Vec3.Zero();
	}

#if JPH_DEBUG_RENDERER
	public override void Draw(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3 scale, Color color, bool useMaterialColors, bool drawWireframe)
	{
		renderer.DrawMarker(centerOfMassTransform.GetTranslation(), color, MathF.Abs(scale.GetX()) * 0.1f);
	}
#endif // JPH_DEBUG_RENDERER

	public override bool CastRay(in RayCast ray, in SubShapeIDCreator subShapeIDCreator, ref RayCastResult hit) => false;

	public override void CastRay(in RayCast ray, in RayCastSettings rayCastSettings, in SubShapeIDCreator subShapeIDCreator, CastRayCollector collector, ShapeFilter shapeFilter = null)
	{
		/* Do nothing */
	}

	public override void CollidePoint(Vec3 point, in SubShapeIDCreator subShapeIDCreator, CollidePointCollector collector, ShapeFilter shapeFilter = null)
	{
		/* Do nothing */
	}

	public override void CollideSoftBodyVertices(Mat44 centerOfMassTransform, Vec3 scale, in CollideSoftBodyVertexIterator vertices, uint numVertices, int collidingShapeIndex)
	{
		/* Do nothing */
	}

	public override void GetTrianglesStart(ref GetTrianglesContext context, in AABox box, Vec3 positionCOM, Quat rotation, Vec3 scale)
	{
		/* Do nothing */
	}

	public override int GetTrianglesNext(ref GetTrianglesContext context, int maxTrianglesRequested, Span<Float3> triangleVertices, Span<PhysicsMaterial> materials = default) => 0;

	public override Stats GetStats() => new Stats((nuint)Unsafe.SizeOf<EmptyShape>(), 0);

	public override float GetVolume() => 0.0f;

	public override bool IsValidScale(Vec3 scale) => true;

	// Register shape functions with the registry
	public static unsafe void Register()
	{
		ref ShapeFunctions f = ref ShapeFunctions.Get(ShapeSubType.Empty);
		f.Construct = () => new EmptyShape();
		f.Color = Color.Black;

		static void CollideEmpty(Shape shape1, Shape shape2, Vec3 scale1, Vec3 scale2, Mat44 centerOfMassTransform1, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter) { /* Do Nothing */ }
		static void CastEmpty(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Shape shape, Vec3 scale, ShapeFilter shapeFilter, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector) { /* Do nothing */ }

		foreach (ShapeSubType s in AllSubShapeTypes)
		{
			CollisionDispatch.RegisterCollideShape(ShapeSubType.Empty, s, &CollideEmpty);
			CollisionDispatch.RegisterCollideShape(s, ShapeSubType.Empty, &CollideEmpty);

			CollisionDispatch.RegisterCastShape(ShapeSubType.Empty, s, &CastEmpty);
			CollisionDispatch.RegisterCastShape(s, ShapeSubType.Empty, &CastEmpty);
		}
	}

	private Vec3 _centerOfMass = Vec3.Zero();
}
