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
	public TriangleShapeSettings(Vec3Arg v1, Vec3Arg v2, Vec3Arg v3, float convexRadius = 0.0f, PhysicsMaterial? material = null) : base(material)
	{
		mV1 = v1;
		mV2 = v2;
		mV3 = v3;
		mConvexRadius = convexRadius;
	}

	// See: ShapeSettings
	public override Result<Shape> Create()
	{
		if (mCachedResult.IsEmpty())
		{
			Shape shape = new TriangleShape(this, out mCachedResult);
		}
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

	public TriangleShape(TriangleShapeSettings settings, out Result<Shape> result) : base(EShapeSubType.Triangle, settings, out result)
	{
		mV1 = settings.mV1;
		mV2 = settings.mV2;
		mV3 = settings.mV3;
		mConvexRadius = settings.mConvexRadius;

		if (settings.mConvexRadius < 0.0f)
		{
			result.SetError("Invalid convex radius");
			return;
		}

		result.Set(this);
	}

	/// Create a triangle with points (inV1, inV2, inV3) (counter clockwise) and convex radius inConvexRadius.
	/// Note that the convex radius is currently only used for shape vs shape collision, for all other purposes the triangle is infinitely thin.
	public TriangleShape(Vec3Arg v1, Vec3Arg v2, Vec3Arg v3, float convexRadius = 0.0f, PhysicsMaterial? material = null) : base(EShapeSubType.Triangle, material)
	{
		mV1 = v1;
		mV2 = v2;
		mV3 = v3;
		mConvexRadius = convexRadius;
		JPH.Assert(convexRadius >= 0.0f);
	}

	/// Get the vertices of the triangle
	public Vec3 GetVertex1() => mV1;
	public Vec3 GetVertex2() => mV2;
	public Vec3 GetVertex3() => mV3;

	/// Convex radius
	public float GetConvexRadius() => mConvexRadius;

	// See Shape::GetLocalBounds
	public override AABox GetLocalBounds()
	{
		AABox bounds = new(mV1, mV1);
		bounds.Encapsulate(mV2);
		bounds.Encapsulate(mV3);
		bounds.ExpandBy(Vec3.sReplicate(mConvexRadius));
		return bounds;
	}

	// See Shape::GetWorldSpaceBounds
	public override AABox GetWorldSpaceBounds(Mat44Arg centerOfMassTransform, Vec3Arg scale)
	{
		JPH.Assert(IsValidScale(scale));

		Vec3 v1 = centerOfMassTransform * (scale * mV1);
		Vec3 v2 = centerOfMassTransform * (scale * mV2);
		Vec3 v3 = centerOfMassTransform * (scale * mV3);

		AABox bounds = new(v1, v1);
		bounds.Encapsulate(v2);
		bounds.Encapsulate(v3);
		bounds.ExpandBy(scale * mConvexRadius);
		return bounds;
	}
	// using Shape::GetWorldSpaceBounds;

	// See Shape::GetInnerRadius
	public override float GetInnerRadius() => mConvexRadius;

	// See Shape::GetMassProperties
	public override MassProperties GetMassProperties() =>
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
		new MassProperties();

	// See Shape::GetSurfaceNormal
	public override Vec3 GetSurfaceNormal(in SubShapeID subShapeID, Vec3Arg localSurfacePosition)
	{
		JPH.Assert(subShapeID.IsEmpty(), "Invalid subshape ID");

		Vec3 cross = (mV2 - mV1).Cross(mV3 - mV1);
		float len = cross.Length();
		return len != 0.0f ? cross / len : Vec3.sAxisY();
	}

	// See Shape::GetSupportingFace
	public override void GetSupportingFace(in SubShapeID subShapeID, Vec3Arg direction, Vec3Arg scale, Mat44Arg centerOfMassTransform, ref StaticArray<Vec3, Storage_32<Vec3>> vertices)
	{
		JPH.Assert(subShapeID.IsEmpty(), "Invalid subshape ID");

		// Calculate transform with scale
		Mat44 transform = centerOfMassTransform.PreScaled(scale);

		// Flip triangle if scaled inside out
		if (ScaleHelpers.IsInsideOut(scale))
		{
			vertices.Add(transform * mV1);
			vertices.Add(transform * mV3);
			vertices.Add(transform * mV2);
		}
		else
		{
			vertices.Add(transform * mV1);
			vertices.Add(transform * mV2);
			vertices.Add(transform * mV3);
		}
	}

	// See ConvexShape::GetSupportFunction
	public override Support? GetSupportFunction(ESupportMode mode, ref SupportBuffer buffer, Vec3Arg scale)
	{
		// Calculate scaled convex radius
		float convex_radius = MathF.Abs(scale.GetX()) * mConvexRadius;

		switch (mode)
		{
		case ESupportMode.IncludeConvexRadius:
			if (convex_radius > 0.0f)
				return buffer.Construct<TriangleWithConvex>().Init(scale * mV1, scale * mV2, scale * mV3, convex_radius);
			goto case ESupportMode.ExcludeConvexRadius;

		case ESupportMode.ExcludeConvexRadius:
		case ESupportMode.Default:
			return buffer.Construct<TriangleNoConvex>().Init(scale * mV1, scale * mV2, scale * mV3, convex_radius);
		}

		JPH.Assert(false);
		return null;
	}

	// See Shape::GetSubmergedVolume
	public override void GetSubmergedVolume(Mat44Arg centerOfMassTransform, Vec3Arg scale, in Plane surface, out float totalVolume, out float submergedVolume, out Vec3 centerOfBuoyancy
#if JPH_DEBUG_RENDERER
		, RVec3Arg baseOffset
#endif
	)
	{
		// A triangle has no volume
		totalVolume = submergedVolume = 0.0f;
		centerOfBuoyancy = Vec3.sZero();
	}

#if JPH_DEBUG_RENDERER
	// See Shape::Draw
	public override void Draw(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3Arg scale, ColorArg color, bool useMaterialColors, bool drawWireframe)
	{
		RVec3 v1 = centerOfMassTransform * (scale * mV1);
		RVec3 v2 = centerOfMassTransform * (scale * mV2);
		RVec3 v3 = centerOfMassTransform * (scale * mV3);

		if (ScaleHelpers.IsInsideOut(scale))
			(v1, v2) = (v2, v1);

		if (drawWireframe)
			renderer.DrawWireTriangle(v1, v2, v3, useMaterialColors ? GetMaterial().GetDebugColor() : color);
		else
			renderer.DrawTriangle(v1, v2, v3, useMaterialColors ? GetMaterial().GetDebugColor() : color);
	}
#endif // JPH_DEBUG_RENDERER

	// See Shape::CastRay
	public override bool CastRay(in RayCast ray, in SubShapeIDCreator subShapeIDCreator, ref RayCastResult hit)
	{
		float fraction = RayTriangle(ray.mOrigin, ray.mDirection, mV1, mV2, mV3);
		if (fraction < hit.mFraction)
		{
			hit.mFraction = fraction;
			hit.mSubShapeID2 = subShapeIDCreator.GetID();
			return true;
		}
		return false;
	}

	public override void CastRay(in RayCast ray, in RayCastSettings rayCastSettings, in SubShapeIDCreator subShapeIDCreator, CastRayCollector collector, ShapeFilter shapeFilter = null)
	{
		shapeFilter ??= new ShapeFilter();
		// Test shape filter
		if (!shapeFilter.ShouldCollide(this, subShapeIDCreator.GetID()))
			return;

		// Back facing check
		if (rayCastSettings.mBackFaceModeTriangles == EBackFaceMode.IgnoreBackFaces && (mV2 - mV1).Cross(mV3 - mV1).Dot(ray.mDirection) > 0.0f)
			return;

		// Test ray against triangle
		float fraction = RayTriangle(ray.mOrigin, ray.mDirection, mV1, mV2, mV3);
		if (fraction < collector.GetEarlyOutFraction())
		{
			// Better hit than the current hit
			RayCastResult hit = new();
			hit.mBodyID = TransformedShape.sGetBodyID(collector.GetContext());
			hit.mFraction = fraction;
			hit.mSubShapeID2 = subShapeIDCreator.GetID();
			collector.AddHit(hit);
		}
	}

	// See: Shape::CollidePoint
	public override void CollidePoint(Vec3Arg point, in SubShapeIDCreator subShapeIDCreator, CollidePointCollector collector, ShapeFilter shapeFilter = null)
	{
		// Can't be inside a triangle
	}

	// See: Shape::CollideSoftBodyVertices
	public override void CollideSoftBodyVertices(Mat44Arg centerOfMassTransform, Vec3Arg scale, in CollideSoftBodyVertexIterator vertices, uint numVertices, int collidingShapeIndex)
	{
		CollideSoftBodyVerticesVsTriangles collider = new(centerOfMassTransform, scale);

		for (CollideSoftBodyVertexIterator v = vertices, sbv_end = vertices + (int)numVertices; v != sbv_end; ++v)
			if (v.GetInvMass() > 0.0f)
			{
				collider.StartVertex(v);
				collider.ProcessTriangle(mV1, mV2, mV3);
				collider.FinishVertex(v, collidingShapeIndex);
			}
	}

	// See Shape::GetTrianglesStart
	public override void GetTrianglesStart(ref GetTrianglesContext context, in AABox box, Vec3Arg positionCOM, QuatArg rotation, Vec3Arg scale)
	{
		// static_assert(sizeof(TSGetTrianglesContext) <= sizeof(GetTrianglesContext), "GetTrianglesContext too small");
		// JPH.Assert(IsAligned(&ioContext, alignof(TSGetTrianglesContext)));

		Mat44 m = Mat44.sRotationTranslation(rotation, positionCOM) * Mat44.sScale(scale);

		// new (&ioContext) TSGetTrianglesContext(m * mV1, m * mV2, m * mV3);
		context.mData = new TSGetTrianglesContext(m * mV1, m * mV2, m * mV3);
	}

	// See Shape::GetTrianglesNext
	public override int GetTrianglesNext(ref GetTrianglesContext ioContext, int maxTrianglesRequested, Span<Float3> triangleVertices, Span<PhysicsMaterial> materials = default)
	{
		// static_assert(cGetTrianglesMinTrianglesRequested >= 3, "cGetTrianglesMinTrianglesRequested is too small");
		JPH.Assert(maxTrianglesRequested >= cGetTrianglesMinTrianglesRequested);

		ref TSGetTrianglesContext context = ref Unsafe.Unbox<TSGetTrianglesContext>(ioContext.mData);

		// Only return the triangle the 1st time
		if (context.mIsDone)
			return 0;
		context.mIsDone = true;

		// Store triangle
		context.mV1.StoreFloat3(out triangleVertices[0]);
		context.mV2.StoreFloat3(out triangleVertices[1]);
		context.mV3.StoreFloat3(out triangleVertices[2]);

		// Store material
		if (!materials.IsEmpty)
			materials[0] = GetMaterial();

		return 1;
	}

	// See Shape
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(mV1);
		stream.Write(mV2);
		stream.Write(mV3);
		stream.Write(mConvexRadius);
	}

	// See Shape::GetStats
	public override Stats GetStats() => new Stats((size_t)Unsafe.SizeOf<TriangleShape>(), 1);

	// See Shape::GetVolume
	public override float GetVolume() => 0;

	// See Shape::IsValidScale
	public override bool IsValidScale(Vec3Arg scale) => base.IsValidScale(scale) && (mConvexRadius == 0.0f || ScaleHelpers.IsUniformScale(scale.Abs()));

	// See Shape::MakeScaleValid
	public override Vec3 MakeScaleValid(Vec3Arg inScale)
	{
		Vec3 scale = ScaleHelpers.MakeNonZeroScale(inScale);

		if (mConvexRadius == 0.0f)
			return scale;

		return scale.GetSign() * ScaleHelpers.MakeUniformScale(scale.Abs());
	}

	// Register shape functions with the registry
	public static unsafe void sRegister()
	{
		ref ShapeFunctions f = ref ShapeFunctions.sGet(EShapeSubType.Triangle);
		f.mConstruct = () => new TriangleShape();
		f.mColor = Color.sGreen;

		foreach (EShapeSubType s in sConvexSubShapeTypes)
		{
			CollisionDispatch.sRegisterCollideShape(s, EShapeSubType.Triangle, &sCollideConvexVsTriangle);
			CollisionDispatch.sRegisterCastShape(s, EShapeSubType.Triangle, &sCastConvexVsTriangle);

			// Avoid registering triangle vs triangle as a reversed test to prevent infinite recursion
			if (s != EShapeSubType.Triangle)
			{
				CollisionDispatch.sRegisterCollideShape(EShapeSubType.Triangle, s, &CollisionDispatch.sReversedCollideShape);
				CollisionDispatch.sRegisterCastShape(EShapeSubType.Triangle, s, &CollisionDispatch.sReversedCastShape);
			}
		}

		// Specialized collision functions
		CollisionDispatch.sRegisterCollideShape(EShapeSubType.Sphere, EShapeSubType.Triangle, &sCollideSphereVsTriangle);
		CollisionDispatch.sRegisterCastShape(EShapeSubType.Sphere, EShapeSubType.Triangle, &sCastSphereVsTriangle);
	}

	// See: Shape::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref mV1);
		stream.Read(ref mV2);
		stream.Read(ref mV3);
		stream.Read(ref mConvexRadius);
	}

	// Helper functions called by CollisionDispatch
	private static void sCollideConvexVsTriangle(Shape inShape1, Shape inShape2, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
	{
		JPH.Assert(inShape1.GetType() == EShapeType.Convex);
		ConvexShape shape1 = JPH.sStaticCast<ConvexShape>(inShape1);
		JPH.Assert(inShape2.GetSubType() == EShapeSubType.Triangle);
		TriangleShape shape2 = JPH.sStaticCast<TriangleShape>(inShape2);

		CollideConvexVsTriangles collider = new(shape1, scale1, scale2, centerOfMassTransform1, centerOfMassTransform2, subShapeIDCreator1.GetID(), collideShapeSettings, collector);
		try
		{
			collider.Collide(shape2.mV1, shape2.mV2, shape2.mV3, 0b111, subShapeIDCreator2.GetID());
		}
		finally
		{
			collider.Dispose(); // Port: end of scope of the C++ object and its SupportBuffer
		}
	}

	private static void sCollideSphereVsTriangle(Shape inShape1, Shape inShape2, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
	{
		JPH.Assert(inShape1.GetSubType() == EShapeSubType.Sphere);
		SphereShape shape1 = JPH.sStaticCast<SphereShape>(inShape1);
		JPH.Assert(inShape2.GetSubType() == EShapeSubType.Triangle);
		TriangleShape shape2 = JPH.sStaticCast<TriangleShape>(inShape2);

		CollideSphereVsTriangles collider = new(shape1, scale1, scale2, centerOfMassTransform1, centerOfMassTransform2, subShapeIDCreator1.GetID(), collideShapeSettings, collector);
		collider.Collide(shape2.mV1, shape2.mV2, shape2.mV3, 0b111, subShapeIDCreator2.GetID());
	}

	private static void sCastConvexVsTriangle(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Shape inShape, Vec3Arg scale, ShapeFilter shapeFilter, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
	{
		JPH.Assert(inShape.GetSubType() == EShapeSubType.Triangle);
		TriangleShape shape = JPH.sStaticCast<TriangleShape>(inShape);

		CastConvexVsTriangles caster = new(shapeCast, shapeCastSettings, scale, centerOfMassTransform2, subShapeIDCreator1, collector);
		try
		{
			caster.Cast(shape.mV1, shape.mV2, shape.mV3, 0b111, subShapeIDCreator2.GetID());
		}
		finally
		{
			caster.Dispose(); // Port: end of scope of the C++ object and its SupportBuffer
		}
	}

	private static void sCastSphereVsTriangle(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Shape inShape, Vec3Arg scale, ShapeFilter shapeFilter, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
	{
		JPH.Assert(inShape.GetSubType() == EShapeSubType.Triangle);
		TriangleShape shape = JPH.sStaticCast<TriangleShape>(inShape);

		CastSphereVsTriangles caster = new(shapeCast, shapeCastSettings, scale, centerOfMassTransform2, subShapeIDCreator1, collector);
		caster.Cast(shape.mV1, shape.mV2, shape.mV3, 0b111, subShapeIDCreator2.GetID());
	}

	// Context for GetTrianglesStart/Next
	private struct TSGetTrianglesContext
	{
		public TSGetTrianglesContext(Vec3Arg v1, Vec3Arg v2, Vec3Arg v3) { mV1 = v1; mV2 = v2; mV3 = v3; }

		public TSGetTrianglesContext() { }

		public Vec3 mV1;
		public Vec3 mV2;
		public Vec3 mV3;

		public bool mIsDone = false;
	}

	// Classes for GetSupportFunction
	private sealed class TriangleNoConvex : Support
	{
		// Port: the C++ constructor, run by GetSupportFunction on the object its SupportBuffer holds (the placement new)
		public TriangleNoConvex Init(Vec3Arg v1, Vec3Arg v2, Vec3Arg v3, float convexRadius)
		{
			mTriangleSupport = new TriangleConvexSupport(v1, v2, v3);
			mConvexRadius = convexRadius;
			// static_assert(sizeof(TriangleNoConvex) <= sizeof(SupportBuffer), "Buffer size too small");
			// JPH.Assert(IsAligned(this, alignof(TriangleNoConvex)));
			return this;
		}

		public override Vec3 GetSupport(Vec3Arg direction) => mTriangleSupport.GetSupport(direction);

		public override float GetConvexRadius() => mConvexRadius;

		private TriangleConvexSupport mTriangleSupport;
		private float mConvexRadius;
	}

	private sealed class TriangleWithConvex : Support
	{
		// Port: the C++ constructor, run by GetSupportFunction on the object its SupportBuffer holds (the placement new)
		public TriangleWithConvex Init(Vec3Arg v1, Vec3Arg v2, Vec3Arg v3, float convexRadius)
		{
			mConvexRadius = convexRadius;
			mTriangleSupport = new TriangleConvexSupport(v1, v2, v3);
			// static_assert(sizeof(TriangleWithConvex) <= sizeof(SupportBuffer), "Buffer size too small");
			// JPH.Assert(IsAligned(this, alignof(TriangleWithConvex)));
			return this;
		}

		public override Vec3 GetSupport(Vec3Arg direction)
		{
			Vec3 support = mTriangleSupport.GetSupport(direction);
			float len = direction.Length();
			if (len > 0.0f)
				support += (mConvexRadius / len) * direction;
			return support;
		}

		public override float GetConvexRadius() => 0.0f;

		private float mConvexRadius;
		private TriangleConvexSupport mTriangleSupport;
	}

	private Vec3 mV1;
	private Vec3 mV2;
	private Vec3 mV3;
	private float mConvexRadius = 0.0f;
}
