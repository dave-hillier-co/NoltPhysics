// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// Class that constructs a TriangleShape
public sealed class TriangleShapeSettings : ConvexShapeSettings
{
	// Default constructor for deserialization
	public TriangleShapeSettings() { }

	/// Create a triangle with points (inV1, inV2, inV3) (counter clockwise) and convex radius inConvexRadius.
	/// Note that the convex radius is currently only used for shape vs shape collision, for all other purposes the triangle is infinitely thin.
	public TriangleShapeSettings(Vec3Arg inV1, Vec3Arg inV2, Vec3Arg inV3, float inConvexRadius = 0.0f, PhysicsMaterial? inMaterial = null) : base(inMaterial)
	{
		mV1 = inV1;
		mV2 = inV2;
		mV3 = inV3;
		mConvexRadius = inConvexRadius;
	}

	// See: ShapeSettings
	public override Result<Shape> Create()
	{
		if (mCachedResult.IsEmpty())
			Shape shape = new TriangleShape(this, out mCachedResult);
		return mCachedResult;
	}

	[Serialize(0)]
	public Vec3 mV1;
	[Serialize(1)]
	public Vec3 mV2;
	[Serialize(2)]
	public Vec3 mV3;
	[Serialize(3)]
	public float mConvexRadius = 0.0f;
}

/// A single triangle, not the most efficient way of creating a world filled with triangles but can be used as a query shape for example.
public sealed class TriangleShape : ConvexShape
{
	/// Constructor
	public TriangleShape() : base(EShapeSubType.Triangle) { }

	public TriangleShape(TriangleShapeSettings inSettings, out Result<Shape> outResult) : base(EShapeSubType.Triangle, inSettings, outResult)
	{
		mV1 = inSettings.mV1;
		mV2 = inSettings.mV2;
		mV3 = inSettings.mV3;
		mConvexRadius = inSettings.mConvexRadius;

		if (inSettings.mConvexRadius < 0.0f)
		{
			outResult.SetError("Invalid convex radius");
			return;
		}

		outResult.Set(this);
	}

	/// Create a triangle with points (inV1, inV2, inV3) (counter clockwise) and convex radius inConvexRadius.
	/// Note that the convex radius is currently only used for shape vs shape collision, for all other purposes the triangle is infinitely thin.
	public TriangleShape(Vec3Arg inV1, Vec3Arg inV2, Vec3Arg inV3, float inConvexRadius = 0.0f, PhysicsMaterial? inMaterial = null) : base(EShapeSubType.Triangle, inMaterial)
	{
		mV1 = inV1;
		mV2 = inV2;
		mV3 = inV3;
		mConvexRadius = inConvexRadius;
		JPH.Assert(inConvexRadius >= 0.0f);
	}

	/// Get the vertices of the triangle
	public Vec3 GetVertex1() { return mV1; }
	public Vec3 GetVertex2() { return mV2; }
	public Vec3 GetVertex3() { return mV3; }

	/// Convex radius
	public float GetConvexRadius() { return mConvexRadius; }

	// See Shape::GetLocalBounds
	public override AABox GetLocalBounds()
	{
		AABox bounds = new AABox(mV1, mV1);
		bounds.Encapsulate(mV2);
		bounds.Encapsulate(mV3);
		bounds.ExpandBy(Vec3.sReplicate(mConvexRadius));
		return bounds;
	}

	// See Shape::GetWorldSpaceBounds
	public override AABox GetWorldSpaceBounds(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale)
	{
		JPH.Assert(IsValidScale(inScale));

		Vec3 v1 = inCenterOfMassTransform * (inScale * mV1);
		Vec3 v2 = inCenterOfMassTransform * (inScale * mV2);
		Vec3 v3 = inCenterOfMassTransform * (inScale * mV3);

		AABox bounds = new AABox(v1, v1);
		bounds.Encapsulate(v2);
		bounds.Encapsulate(v3);
		bounds.ExpandBy(inScale * mConvexRadius);
		return bounds;
	}
	// using Shape::GetWorldSpaceBounds;

	// See Shape::GetInnerRadius
	public override float GetInnerRadius() { return mConvexRadius; }

	// See Shape::GetMassProperties
	public override MassProperties GetMassProperties()
	{
		// We cannot calculate the volume for a triangle, so we return invalid mass properties.
		// If you want your triangle to be dynamic, then you should provide the mass properties yourself when
		// creating a Body:
		//
		// BodyCreationSettings::mOverrideMassProperties = EOverrideMassProperties::MassAndInertiaProvided;
		// BodyCreationSettings::mMassPropertiesOverride.SetMassAndInertiaOfSolidBox(Vec3::sOne(), 1000.0f);
		//
		// Note that this makes the triangle shape behave the same as a mesh shape with a single triangle.
		// In practice there is very little use for a dynamic triangle shape as back side collisions will be ignored
		// so if the triangle falls the wrong way it will sink through the floor.
		return new MassProperties();
	}

	// See Shape::GetSurfaceNormal
	public override Vec3 GetSurfaceNormal(in SubShapeID inSubShapeID, Vec3Arg inLocalSurfacePosition)
	{
		JPH.Assert(inSubShapeID.IsEmpty(), "Invalid subshape ID");

		Vec3 cross = (mV2 - mV1).Cross(mV3 - mV1);
		float len = cross.Length();
		return len != 0.0f ? cross / len : Vec3.sAxisY();
	}

	// See Shape::GetSupportingFace
	// PORT-TODO(type): SupportingFace is not in this brief's alias list; its C# form comes from the project type map
	public override void GetSupportingFace(in SubShapeID inSubShapeID, Vec3Arg inDirection, Vec3Arg inScale, Mat44Arg inCenterOfMassTransform, ref SupportingFace outVertices)
	{
		JPH.Assert(inSubShapeID.IsEmpty(), "Invalid subshape ID");

		// Calculate transform with scale
		Mat44 transform = inCenterOfMassTransform.PreScaled(inScale);

		// Flip triangle if scaled inside out
		if (ScaleHelpers.IsInsideOut(inScale))
		{
			outVertices.Add(transform * mV1);
			outVertices.Add(transform * mV3);
			outVertices.Add(transform * mV2);
		}
		else
		{
			outVertices.Add(transform * mV1);
			outVertices.Add(transform * mV2);
			outVertices.Add(transform * mV3);
		}
	}

	// See ConvexShape::GetSupportFunction
	public override Support? GetSupportFunction(ESupportMode inMode, ref SupportBuffer inBuffer, Vec3Arg inScale)
	{
		// Calculate scaled convex radius
		float convex_radius = MathF.Abs(inScale.GetX()) * mConvexRadius;

		switch (inMode)
		{
		case ESupportMode.IncludeConvexRadius:
			if (convex_radius > 0.0f)
				// PORT-TODO(memory): placement new into inBuffer has no C# form; the support object is allocated instead
				return new TriangleWithConvex(inScale * mV1, inScale * mV2, inScale * mV3, convex_radius);
			// PORT-TODO(flow): C++ [[fallthrough]] into the next case label; C# requires an explicit goto case
			goto case ESupportMode.ExcludeConvexRadius;

		case ESupportMode.ExcludeConvexRadius:
		case ESupportMode.Default:
			// PORT-TODO(memory): placement new into inBuffer has no C# form; the support object is allocated instead
			return new TriangleNoConvex(inScale * mV1, inScale * mV2, inScale * mV3, convex_radius);
		}

		JPH.Assert(false);
		return null;
	}

	// See Shape::GetSubmergedVolume
	public override void GetSubmergedVolume(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale, in Plane inSurface, out float outTotalVolume, out float outSubmergedVolume, out Vec3 outCenterOfBuoyancy
#if JPH_DEBUG_RENDERER
		, RVec3Arg inBaseOffset
#endif
	)
	{
		// A triangle has no volume
		outTotalVolume = outSubmergedVolume = 0.0f;
		outCenterOfBuoyancy = Vec3.sZero();
	}

#if JPH_DEBUG_RENDERER
	// See Shape::Draw
	public override void Draw(DebugRenderer inRenderer, RMat44Arg inCenterOfMassTransform, Vec3Arg inScale, ColorArg inColor, bool inUseMaterialColors, bool inDrawWireframe)
	{
		RVec3 v1 = inCenterOfMassTransform * (inScale * mV1);
		RVec3 v2 = inCenterOfMassTransform * (inScale * mV2);
		RVec3 v3 = inCenterOfMassTransform * (inScale * mV3);

		if (ScaleHelpers.IsInsideOut(inScale))
			(v1, v2) = (v2, v1);

		if (inDrawWireframe)
			inRenderer.DrawWireTriangle(v1, v2, v3, inUseMaterialColors ? GetMaterial().GetDebugColor() : inColor);
		else
			inRenderer.DrawTriangle(v1, v2, v3, inUseMaterialColors ? GetMaterial().GetDebugColor() : inColor);
	}
#endif // JPH_DEBUG_RENDERER

	// See Shape::CastRay
	public override bool CastRay(in RayCast inRay, in SubShapeIDCreator inSubShapeIDCreator, ref RayCastResult ioHit)
	{
		float fraction = RayTriangle(inRay.mOrigin, inRay.mDirection, mV1, mV2, mV3);
		if (fraction < ioHit.mFraction)
		{
			ioHit.mFraction = fraction;
			ioHit.mSubShapeID2 = inSubShapeIDCreator.GetID();
			return true;
		}
		return false;
	}

	public override void CastRay(in RayCast inRay, in RayCastSettings inRayCastSettings, in SubShapeIDCreator inSubShapeIDCreator, CastRayCollector ioCollector, ShapeFilter inShapeFilter = null)
	{
		// PORT-TODO(other): C++ default '{ }' constructs a ShapeFilter; a C# default argument cannot construct a class
		// Test shape filter
		if (!inShapeFilter.ShouldCollide(this, inSubShapeIDCreator.GetID()))
			return;

		// Back facing check
		if (inRayCastSettings.mBackFaceModeTriangles == EBackFaceMode.IgnoreBackFaces && (mV2 - mV1).Cross(mV3 - mV1).Dot(inRay.mDirection) > 0.0f)
			return;

		// Test ray against triangle
		float fraction = RayTriangle(inRay.mOrigin, inRay.mDirection, mV1, mV2, mV3);
		if (fraction < ioCollector.GetEarlyOutFraction())
		{
			// Better hit than the current hit
			RayCastResult hit = new RayCastResult();
			hit.mBodyID = TransformedShape.sGetBodyID(ioCollector.GetContext());
			hit.mFraction = fraction;
			hit.mSubShapeID2 = inSubShapeIDCreator.GetID();
			ioCollector.AddHit(hit);
		}
	}

	// See: Shape::CollidePoint
	public override void CollidePoint(Vec3Arg inPoint, in SubShapeIDCreator inSubShapeIDCreator, CollidePointCollector ioCollector, ShapeFilter inShapeFilter = null)
	{
		// PORT-TODO(other): C++ default '{ }' constructs a ShapeFilter; a C# default argument cannot construct a class
		// Can't be inside a triangle
	}

	// See: Shape::CollideSoftBodyVertices
	public override void CollideSoftBodyVertices(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale, in CollideSoftBodyVertexIterator inVertices, uint inNumVertices, int inCollidingShapeIndex)
	{
		CollideSoftBodyVerticesVsTriangles collider = new CollideSoftBodyVerticesVsTriangles(inCenterOfMassTransform, inScale);

		for (CollideSoftBodyVertexIterator v = inVertices, sbv_end = inVertices + inNumVertices; v != sbv_end; ++v)
			if (v.GetInvMass() > 0.0f)
			{
				collider.StartVertex(v);
				collider.ProcessTriangle(mV1, mV2, mV3);
				collider.FinishVertex(v, inCollidingShapeIndex);
			}
	}

	// See Shape::GetTrianglesStart
	public override void GetTrianglesStart(ref GetTrianglesContext ioContext, in AABox inBox, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale)
	{
		// static_assert(sizeof(TSGetTrianglesContext) <= sizeof(GetTrianglesContext), "GetTrianglesContext too small");
		// PORT-TODO(other): alignment check on a managed reference has no C# form
		// JPH.Assert(IsAligned(&ioContext, alignof(TSGetTrianglesContext)));

		Mat44 m = Mat44.sRotationTranslation(inRotation, inPositionCOM) * Mat44.sScale(inScale);

		// PORT-TODO(memory): placement new of TSGetTrianglesContext into ioContext has no C# form
		// new (&ioContext) TSGetTrianglesContext(m * mV1, m * mV2, m * mV3);
	}

	// See Shape::GetTrianglesNext
	// PORT-TODO(type): outMaterials is a PhysicsMaterial** with a nullptr default; modelled as a span whose null test is IsEmpty
	public override int GetTrianglesNext(ref GetTrianglesContext ioContext, int inMaxTrianglesRequested, Span<Float3> outTriangleVertices, Span<PhysicsMaterial?> outMaterials = default)
	{
		// static_assert(cGetTrianglesMinTrianglesRequested >= 3, "cGetTrianglesMinTrianglesRequested is too small");
		JPH.Assert(inMaxTrianglesRequested >= cGetTrianglesMinTrianglesRequested);

		// PORT-TODO(cast): C-style reference cast of GetTrianglesContext to TSGetTrianglesContext; the object was placement-constructed in GetTrianglesStart
		ref TSGetTrianglesContext context = ref Unsafe.Unbox<TSGetTrianglesContext>(ioContext.mData);

		// Only return the triangle the 1st time
		if (context.mIsDone)
			return 0;
		context.mIsDone = true;

		// Store triangle
		context.mV1.StoreFloat3(outTriangleVertices);
		context.mV2.StoreFloat3(outTriangleVertices.Slice(1));
		context.mV3.StoreFloat3(outTriangleVertices.Slice(2));

		// Store material
		if (!outMaterials.IsEmpty)
			outMaterials[0] = GetMaterial();

		return 1;
	}

	// See Shape
	public override void SaveBinaryState(StreamOut inStream)
	{
		base.SaveBinaryState(inStream);

		inStream.Write(mV1);
		inStream.Write(mV2);
		inStream.Write(mV3);
		inStream.Write(mConvexRadius);
	}

	// See Shape::GetStats
	public override Stats GetStats() { return new Stats(Unsafe.SizeOf<TriangleShape>(), 1); }

	// See Shape::GetVolume
	public override float GetVolume() { return 0; }

	// See Shape::IsValidScale
	public override bool IsValidScale(Vec3Arg inScale)
	{
		return base.IsValidScale(inScale) && (mConvexRadius == 0.0f || ScaleHelpers.IsUniformScale(inScale.Abs()));
	}

	// See Shape::MakeScaleValid
	public override Vec3 MakeScaleValid(Vec3Arg inScale)
	{
		Vec3 scale = ScaleHelpers.MakeNonZeroScale(inScale);

		if (mConvexRadius == 0.0f)
			return scale;

		return scale.GetSign() * ScaleHelpers.MakeUniformScale(scale.Abs());
	}

	// Register shape functions with the registry
	public static void sRegister()
	{
		ref ShapeFunctions f = ref ShapeFunctions.sGet(EShapeSubType.Triangle);
		f.mConstruct = () => new TriangleShape();
		f.mColor = Color.sGreen;

		foreach (EShapeSubType s in sConvexSubShapeTypes)
		{
			CollisionDispatch.sRegisterCollideShape(s, EShapeSubType.Triangle, sCollideConvexVsTriangle);
			CollisionDispatch.sRegisterCastShape(s, EShapeSubType.Triangle, sCastConvexVsTriangle);

			// Avoid registering triangle vs triangle as a reversed test to prevent infinite recursion
			if (s != EShapeSubType.Triangle)
			{
				CollisionDispatch.sRegisterCollideShape(EShapeSubType.Triangle, s, CollisionDispatch.sReversedCollideShape);
				CollisionDispatch.sRegisterCastShape(EShapeSubType.Triangle, s, CollisionDispatch.sReversedCastShape);
			}
		}

		// Specialized collision functions
		CollisionDispatch.sRegisterCollideShape(EShapeSubType.Sphere, EShapeSubType.Triangle, sCollideSphereVsTriangle);
		CollisionDispatch.sRegisterCastShape(EShapeSubType.Sphere, EShapeSubType.Triangle, sCastSphereVsTriangle);
	}

	// See: Shape::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn inStream)
	{
		base.RestoreBinaryState(inStream);

		inStream.Read(mV1);
		inStream.Read(mV2);
		inStream.Read(mV3);
		inStream.Read(mConvexRadius);
	}

	// Helper functions called by CollisionDispatch
	private static void sCollideConvexVsTriangle(Shape inShape1, Shape inShape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, in CollideShapeSettings inCollideShapeSettings, ref CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
		JPH.Assert(inShape1.GetType() == EShapeType.Convex);
		ConvexShape shape1 = (ConvexShape)inShape1;
		JPH.Assert(inShape2.GetSubType() == EShapeSubType.Triangle);
		TriangleShape shape2 = (TriangleShape)inShape2;

		CollideConvexVsTriangles collider = new CollideConvexVsTriangles(shape1, inScale1, inScale2, inCenterOfMassTransform1, inCenterOfMassTransform2, inSubShapeIDCreator1.GetID(), inCollideShapeSettings, ioCollector);
		collider.Collide(shape2.mV1, shape2.mV2, shape2.mV3, 0b111, inSubShapeIDCreator2.GetID());
	}

	private static void sCollideSphereVsTriangle(Shape inShape1, Shape inShape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, in CollideShapeSettings inCollideShapeSettings, ref CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
		JPH.Assert(inShape1.GetSubType() == EShapeSubType.Sphere);
		SphereShape shape1 = (SphereShape)inShape1;
		JPH.Assert(inShape2.GetSubType() == EShapeSubType.Triangle);
		TriangleShape shape2 = (TriangleShape)inShape2;

		CollideSphereVsTriangles collider = new CollideSphereVsTriangles(shape1, inScale1, inScale2, inCenterOfMassTransform1, inCenterOfMassTransform2, inSubShapeIDCreator1.GetID(), inCollideShapeSettings, ioCollector);
		collider.Collide(shape2.mV1, shape2.mV2, shape2.mV3, 0b111, inSubShapeIDCreator2.GetID());
	}

	private static void sCastConvexVsTriangle(in ShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, Shape inShape, Vec3Arg inScale, ShapeFilter inShapeFilter, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, ref CastShapeCollector ioCollector)
	{
		JPH.Assert(inShape.GetSubType() == EShapeSubType.Triangle);
		TriangleShape shape = (TriangleShape)inShape;

		CastConvexVsTriangles caster = new CastConvexVsTriangles(inShapeCast, inShapeCastSettings, inScale, inCenterOfMassTransform2, inSubShapeIDCreator1, ioCollector);
		caster.Cast(shape.mV1, shape.mV2, shape.mV3, 0b111, inSubShapeIDCreator2.GetID());
	}

	private static void sCastSphereVsTriangle(in ShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, Shape inShape, Vec3Arg inScale, ShapeFilter inShapeFilter, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, ref CastShapeCollector ioCollector)
	{
		JPH.Assert(inShape.GetSubType() == EShapeSubType.Triangle);
		TriangleShape shape = (TriangleShape)inShape;

		CastSphereVsTriangles caster = new CastSphereVsTriangles(inShapeCast, inShapeCastSettings, inScale, inCenterOfMassTransform2, inSubShapeIDCreator1, ioCollector);
		caster.Cast(shape.mV1, shape.mV2, shape.mV3, 0b111, inSubShapeIDCreator2.GetID());
	}

	// Context for GetTrianglesStart/Next
	private struct TSGetTrianglesContext
	{
		public TSGetTrianglesContext(Vec3Arg inV1, Vec3Arg inV2, Vec3Arg inV3) { mV1 = inV1; mV2 = inV2; mV3 = inV3; }

		public TSGetTrianglesContext() { }

		public Vec3 mV1;
		public Vec3 mV2;
		public Vec3 mV3;

		public bool mIsDone = false;
	}

	// Classes for GetSupportFunction
	private sealed class TriangleNoConvex : Support
	{
		public TriangleNoConvex(Vec3Arg inV1, Vec3Arg inV2, Vec3Arg inV3, float inConvexRadius)
		{
			mTriangleSupport = new TriangleConvexSupport(inV1, inV2, inV3);
			mConvexRadius = inConvexRadius;
			// static_assert(sizeof(TriangleNoConvex) <= sizeof(SupportBuffer), "Buffer size too small");
			// PORT-TODO(other): alignment check on a managed reference has no C# form
			// JPH.Assert(IsAligned(this, alignof(TriangleNoConvex)));
		}

		public override Vec3 GetSupport(Vec3Arg inDirection)
		{
			return mTriangleSupport.GetSupport(inDirection);
		}

		public override float GetConvexRadius()
		{
			return mConvexRadius;
		}

		private TriangleConvexSupport mTriangleSupport;
		private float mConvexRadius;
	}

	private sealed class TriangleWithConvex : Support
	{
		public TriangleWithConvex(Vec3Arg inV1, Vec3Arg inV2, Vec3Arg inV3, float inConvexRadius)
		{
			mConvexRadius = inConvexRadius;
			mTriangleSupport = new TriangleConvexSupport(inV1, inV2, inV3);
			// static_assert(sizeof(TriangleWithConvex) <= sizeof(SupportBuffer), "Buffer size too small");
			// PORT-TODO(other): alignment check on a managed reference has no C# form
			// JPH.Assert(IsAligned(this, alignof(TriangleWithConvex)));
		}

		public override Vec3 GetSupport(Vec3Arg inDirection)
		{
			Vec3 support = mTriangleSupport.GetSupport(inDirection);
			float len = inDirection.Length();
			if (len > 0.0f)
				support += (mConvexRadius / len) * inDirection;
			return support;
		}

		public override float GetConvexRadius()
		{
			return 0.0f;
		}

		private float mConvexRadius;
		private TriangleConvexSupport mTriangleSupport;
	}

	private Vec3 mV1;
	private Vec3 mV2;
	private Vec3 mV3;
	private float mConvexRadius = 0.0f;
}
