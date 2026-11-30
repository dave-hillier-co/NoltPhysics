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

	public EmptyShapeSettings(Vec3Arg centerOfMass)
	{
		mCenterOfMass = centerOfMass;
	}

	public override Result<Shape> Create()
	{
		if (mCachedResult.IsEmpty())
		{
			Shape shape = new EmptyShape(this, ref mCachedResult);
		}
		return mCachedResult;
	}

	/// <summary>
	/// Determines the center of mass for this shape
	/// </summary>
	[Serialize(0)]
	public Vec3 mCenterOfMass = Vec3.sZero();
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
	public EmptyShape() : base(EShapeType.Empty, EShapeSubType.Empty)
	{
	}

	// Constructor
	public EmptyShape(Vec3Arg centerOfMass) : base(EShapeType.Empty, EShapeSubType.Empty)
	{
		mCenterOfMass = centerOfMass;
	}

	public EmptyShape(EmptyShapeSettings settings, ref Result<Shape> result) : base(EShapeType.Empty, EShapeSubType.Empty, settings, out result)
	{
		mCenterOfMass = settings.mCenterOfMass;
		result.Set(this);
	}

	// See: Shape
	public override Vec3 GetCenterOfMass() => mCenterOfMass;

	public override AABox GetLocalBounds() => new AABox(Vec3.sZero(), Vec3.sZero());

	public override uint GetSubShapeIDBitsRecursive() => 0;

	public override float GetInnerRadius() => 0.0f;

	public override MassProperties GetMassProperties()
	{
		MassProperties mass_properties = new();
		mass_properties.mMass = 1.0f;
		mass_properties.mInertia = Mat44.sIdentity();
		return mass_properties;
	}

	public override PhysicsMaterial GetMaterial(in SubShapeID subShapeID) => PhysicsMaterial.sDefault;

	public override Vec3 GetSurfaceNormal(in SubShapeID subShapeID, Vec3Arg localSurfacePosition) => Vec3.sZero();

	public override void GetSubmergedVolume(Mat44Arg centerOfMassTransform, Vec3Arg scale, in Plane surface, out float totalVolume, out float submergedVolume, out Vec3 centerOfBuoyancy
#if JPH_DEBUG_RENDERER // Not using JPH_IF_DEBUG_RENDERER for Doxygen
		, RVec3Arg baseOffset
#endif
		)
	{
		totalVolume = 0.0f;
		submergedVolume = 0.0f;
		centerOfBuoyancy = Vec3.sZero();
	}

#if JPH_DEBUG_RENDERER
	public override void Draw(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3Arg scale, ColorArg color, bool useMaterialColors, bool drawWireframe)
	{
		renderer.DrawMarker(centerOfMassTransform.GetTranslation(), color, MathF.Abs(scale.GetX()) * 0.1f);
	}
#endif // JPH_DEBUG_RENDERER

	public override bool CastRay(in RayCast ray, in SubShapeIDCreator subShapeIDCreator, ref RayCastResult hit) => false;

	public override void CastRay(in RayCast ray, in RayCastSettings rayCastSettings, in SubShapeIDCreator subShapeIDCreator, CastRayCollector collector, ShapeFilter shapeFilter = null)
	{
		/* Do nothing */
	}

	public override void CollidePoint(Vec3Arg point, in SubShapeIDCreator subShapeIDCreator, CollidePointCollector collector, ShapeFilter shapeFilter = null)
	{
		/* Do nothing */
	}

	public override void CollideSoftBodyVertices(Mat44Arg centerOfMassTransform, Vec3Arg scale, in CollideSoftBodyVertexIterator vertices, uint numVertices, int collidingShapeIndex)
	{
		/* Do nothing */
	}

	public override void GetTrianglesStart(ref GetTrianglesContext context, in AABox box, Vec3Arg positionCOM, QuatArg rotation, Vec3Arg scale)
	{
		/* Do nothing */
	}

	public override int GetTrianglesNext(ref GetTrianglesContext context, int maxTrianglesRequested, Span<Float3> triangleVertices, Span<PhysicsMaterial> materials = default) => 0;

	public override Stats GetStats() => new Stats((size_t)Unsafe.SizeOf<EmptyShape>(), 0);

	public override float GetVolume() => 0.0f;

	public override bool IsValidScale(Vec3Arg scale) => true;

	// Register shape functions with the registry
	public static unsafe void sRegister()
	{
		ref ShapeFunctions f = ref ShapeFunctions.sGet(EShapeSubType.Empty);
		f.mConstruct = () => new EmptyShape();
		f.mColor = Color.sBlack;

		static void collide_empty(Shape shape1, Shape shape2, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter) { /* Do Nothing */ }
		static void cast_empty(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Shape shape, Vec3Arg scale, ShapeFilter shapeFilter, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector) { /* Do nothing */ }

		foreach (EShapeSubType s in sAllSubShapeTypes)
		{
			CollisionDispatch.sRegisterCollideShape(EShapeSubType.Empty, s, &collide_empty);
			CollisionDispatch.sRegisterCollideShape(s, EShapeSubType.Empty, &collide_empty);

			CollisionDispatch.sRegisterCastShape(EShapeSubType.Empty, s, &cast_empty);
			CollisionDispatch.sRegisterCastShape(s, EShapeSubType.Empty, &cast_empty);
		}
	}

	private Vec3 mCenterOfMass = Vec3.sZero();
}
