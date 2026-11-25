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

	public EmptyShapeSettings(Vec3Arg inCenterOfMass)
	{
		mCenterOfMass = inCenterOfMass;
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
	public EmptyShape(Vec3Arg inCenterOfMass) : base(EShapeType.Empty, EShapeSubType.Empty)
	{
		mCenterOfMass = inCenterOfMass;
	}

	public EmptyShape(EmptyShapeSettings inSettings, ref Result<Shape> outResult) : base(EShapeType.Empty, EShapeSubType.Empty, inSettings, outResult)
	{
		mCenterOfMass = inSettings.mCenterOfMass;
		outResult.Set(this);
	}

	// See: Shape
	public override Vec3 GetCenterOfMass()
	{
		return mCenterOfMass;
	}

	public override AABox GetLocalBounds()
	{
		return new AABox(Vec3.sZero(), Vec3.sZero());
	}

	public override uint GetSubShapeIDBitsRecursive()
	{
		return 0;
	}

	public override float GetInnerRadius()
	{
		return 0.0f;
	}

	public override MassProperties GetMassProperties()
	{
		MassProperties mass_properties = new MassProperties();
		mass_properties.mMass = 1.0f;
		mass_properties.mInertia = Mat44.sIdentity();
		return mass_properties;
	}

	public override PhysicsMaterial GetMaterial(in SubShapeID inSubShapeID)
	{
		return PhysicsMaterial.sDefault;
	}

	public override Vec3 GetSurfaceNormal(in SubShapeID inSubShapeID, Vec3Arg inLocalSurfacePosition)
	{
		return Vec3.sZero();
	}

	public override void GetSubmergedVolume(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale, in Plane inSurface, out float outTotalVolume, out float outSubmergedVolume, out Vec3 outCenterOfBuoyancy
#if JPH_DEBUG_RENDERER // Not using JPH_IF_DEBUG_RENDERER for Doxygen
		, RVec3Arg inBaseOffset
#endif
		)
	{
		outTotalVolume = 0.0f;
		outSubmergedVolume = 0.0f;
		outCenterOfBuoyancy = Vec3.sZero();
	}

#if JPH_DEBUG_RENDERER
	public override void Draw(DebugRenderer inRenderer, RMat44Arg inCenterOfMassTransform, Vec3Arg inScale, ColorArg inColor, bool inUseMaterialColors, bool inDrawWireframe)
	{
		inRenderer.DrawMarker(inCenterOfMassTransform.GetTranslation(), inColor, MathF.Abs(inScale.GetX()) * 0.1f);
	}
#endif // JPH_DEBUG_RENDERER

	public override bool CastRay(in RayCast inRay, in SubShapeIDCreator inSubShapeIDCreator, ref RayCastResult ioHit)
	{
		return false;
	}

	// PORT-TODO(other): default of ShapeFilter is a constructed value; a C# optional parameter cannot construct a class
	public override void CastRay(in RayCast inRay, in RayCastSettings inRayCastSettings, in SubShapeIDCreator inSubShapeIDCreator, ref CastRayCollector ioCollector, ShapeFilter inShapeFilter = null)
	{
		/* Do nothing */
	}

	// PORT-TODO(other): default of ShapeFilter is a constructed value; a C# optional parameter cannot construct a class
	public override void CollidePoint(Vec3Arg inPoint, in SubShapeIDCreator inSubShapeIDCreator, ref CollidePointCollector ioCollector, ShapeFilter inShapeFilter = null)
	{
		/* Do nothing */
	}

	public override void CollideSoftBodyVertices(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale, in CollideSoftBodyVertexIterator inVertices, uint inNumVertices, int inCollidingShapeIndex)
	{
		/* Do nothing */
	}

	public override void GetTrianglesStart(ref GetTrianglesContext ioContext, in AABox inBox, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale)
	{
		/* Do nothing */
	}

	// PORT-TODO(other): Float3 * with no count after it (the count parameter precedes it); the span length is not implied by the signature
	// PORT-TODO(other): const PhysicsMaterial ** out array of class pointers; element type and the nullptr default are not covered by the rules
	public override int GetTrianglesNext(ref GetTrianglesContext ioContext, int inMaxTrianglesRequested, Span<Float3> outTriangleVertices, Span<PhysicsMaterial> outMaterials = default)
	{
		return 0;
	}

	public override Stats GetStats()
	{
		return new Stats(Unsafe.SizeOf<EmptyShape>(), 0);
	}

	public override float GetVolume()
	{
		return 0.0f;
	}

	public override bool IsValidScale(Vec3Arg inScale)
	{
		return true;
	}

	// Register shape functions with the registry
	public static void sRegister()
	{
		ref ShapeFunctions f = ref ShapeFunctions.sGet(EShapeSubType.Empty);
		f.mConstruct = () => { return new EmptyShape(); };
		f.mColor = Color.sBlack;

		// PORT-TODO(other): the delegate type of collide_empty is set by CollisionDispatch.sRegisterCollideShape; lambda with in/ref parameters has no natural type
		var collide_empty = (Shape inShape1, Shape inShape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, in CollideShapeSettings inCollideShapeSettings, ref CollideShapeCollector ioCollector, in ShapeFilter inShapeFilter) => { /* Do Nothing */ };
		// PORT-TODO(other): the delegate type of cast_empty is set by CollisionDispatch.sRegisterCastShape; lambda with in/ref parameters has no natural type
		var cast_empty = (in ShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, Shape inShape, Vec3Arg inScale, ShapeFilter inShapeFilter, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, ref CastShapeCollector ioCollector) => { /* Do nothing */ };

		foreach (EShapeSubType s in sAllSubShapeTypes)
		{
			CollisionDispatch.sRegisterCollideShape(EShapeSubType.Empty, s, collide_empty);
			CollisionDispatch.sRegisterCollideShape(s, EShapeSubType.Empty, collide_empty);

			CollisionDispatch.sRegisterCastShape(EShapeSubType.Empty, s, cast_empty);
			CollisionDispatch.sRegisterCastShape(s, EShapeSubType.Empty, cast_empty);
		}
	}

	private Vec3 mCenterOfMass = Vec3.sZero();
}
