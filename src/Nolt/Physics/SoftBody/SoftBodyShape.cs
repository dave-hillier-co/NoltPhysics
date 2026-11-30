// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Shape used exclusively for soft bodies. Adds the ability to perform collision checks against soft bodies.
/// </summary>
public sealed class SoftBodyShape : Shape
{
	/// <summary>
	/// Constructor
	/// </summary>
	public SoftBodyShape() : base(EShapeType.SoftBody, EShapeSubType.SoftBody) { }

	/// <summary>
	/// Determine amount of bits needed to encode sub shape id
	/// </summary>
	public uint GetSubShapeIDBits()
	{
		// Ensure we have enough bits to encode our shape [0, n - 1]
		uint32 n = (uint32)mSoftBodyMotionProperties.GetFaces().Count - 1;
		return 32 - CountLeadingZeros(n);
	}

	/// <summary>
	/// Convert a sub shape ID back to a face index
	/// </summary>
	public uint32 GetFaceIndex(in SubShapeID subShapeID)
	{
		SubShapeID remainder = new();
		uint32 face_index = subShapeID.PopID(GetSubShapeIDBits(), out remainder);
		JPH.Assert(remainder.IsEmpty());
		return face_index;
	}

	// See Shape
	public override bool MustBeStatic() => false;
	public override Vec3 GetCenterOfMass() => Vec3.sZero();
	public override AABox GetLocalBounds() => mSoftBodyMotionProperties.GetLocalBounds();
	public override uint GetSubShapeIDBitsRecursive() => GetSubShapeIDBits();
	public override float GetInnerRadius() => 0.0f;
	public override MassProperties GetMassProperties() => new MassProperties();
	public override PhysicsMaterial? GetMaterial(in SubShapeID subShapeID)
	{
		SubShapeID remainder = new();
		uint triangle_idx = subShapeID.PopID(GetSubShapeIDBits(), out remainder);
		JPH.Assert(remainder.IsEmpty());

		ref readonly SoftBodySharedSettings.Face f = ref mSoftBodyMotionProperties.GetFace(triangle_idx);
		return mSoftBodyMotionProperties.GetMaterials()[(int)f.mMaterialIndex];
	}
	public override Vec3 GetSurfaceNormal(in SubShapeID subShapeID, Vec3Arg localSurfacePosition)
	{
		SubShapeID remainder = new();
		uint triangle_idx = subShapeID.PopID(GetSubShapeIDBits(), out remainder);
		JPH.Assert(remainder.IsEmpty());

		ref readonly SoftBodySharedSettings.Face f = ref mSoftBodyMotionProperties.GetFace(triangle_idx);
		List<SoftBodyVertex> vertices = mSoftBodyMotionProperties.GetVertices();

		Vec3 x1 = vertices[(int)f.mVertex[0]].mPosition;
		Vec3 x2 = vertices[(int)f.mVertex[1]].mPosition;
		Vec3 x3 = vertices[(int)f.mVertex[2]].mPosition;

		return (x2 - x1).Cross(x3 - x1).NormalizedOr(Vec3.sAxisY());
	}
	public override void GetSupportingFace(in SubShapeID subShapeID, Vec3Arg direction, Vec3Arg scale, Mat44Arg centerOfMassTransform, ref StaticArray<Vec3, Storage_32<Vec3>> outVertices)
	{
		SubShapeID remainder = new();
		uint triangle_idx = subShapeID.PopID(GetSubShapeIDBits(), out remainder);
		JPH.Assert(remainder.IsEmpty());

		ref readonly SoftBodySharedSettings.Face f = ref mSoftBodyMotionProperties.GetFace(triangle_idx);
		List<SoftBodyVertex> vertices = mSoftBodyMotionProperties.GetVertices();

		foreach (uint32 i in f.mVertex)
			outVertices.Add(centerOfMassTransform * (scale * vertices[(int)i].mPosition));
	}
	public override void GetSubmergedVolume(Mat44Arg centerOfMassTransform, Vec3Arg scale, in Plane surface, out float totalVolume, out float submergedVolume, out Vec3 centerOfBuoyancy
#if JPH_DEBUG_RENDERER // Not using JPH_IF_DEBUG_RENDERER for Doxygen
		, RVec3Arg baseOffset
#endif
		)
	{
		submergedVolume = 0.0f;
		totalVolume = mSoftBodyMotionProperties.GetVolume();
		centerOfBuoyancy = Vec3.sZero();
	}
#if JPH_DEBUG_RENDERER
	public override void Draw(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3Arg scale, ColorArg color, bool useMaterialColors, bool drawWireframe)
	{
		List<SoftBodyVertex> vertices = mSoftBodyMotionProperties.GetVertices();
		foreach (SoftBodySharedSettings.Face f in mSoftBodyMotionProperties.GetFaces())
		{
			RVec3 x1 = centerOfMassTransform * vertices[(int)f.mVertex[0]].mPosition;
			RVec3 x2 = centerOfMassTransform * vertices[(int)f.mVertex[1]].mPosition;
			RVec3 x3 = centerOfMassTransform * vertices[(int)f.mVertex[2]].mPosition;

			renderer.DrawTriangle(x1, x2, x3, color, DebugRenderer.ECastShadow.On);
		}
	}
#endif // JPH_DEBUG_RENDERER
	public override bool CastRay(in RayCast ray, in SubShapeIDCreator subShapeIDCreator, ref RayCastResult hit)
	{
		uint num_triangle_bits = GetSubShapeIDBits();
		uint triangle_idx = unchecked((uint)-1);

		List<SoftBodyVertex> vertices = mSoftBodyMotionProperties.GetVertices();
		List<SoftBodySharedSettings.Face> faces = mSoftBodyMotionProperties.GetFaces();
		for (int faceIndex = 0; faceIndex < faces.Count; ++faceIndex)
		{
			SoftBodySharedSettings.Face f = faces[faceIndex];
			Vec3 x1 = vertices[(int)f.mVertex[0]].mPosition;
			Vec3 x2 = vertices[(int)f.mVertex[1]].mPosition;
			Vec3 x3 = vertices[(int)f.mVertex[2]].mPosition;

			float fraction = RayTriangle(ray.mOrigin, ray.mDirection, x1, x2, x3);
			if (fraction < hit.mFraction)
			{
				// Store fraction
				hit.mFraction = fraction;

				// Store triangle index
				triangle_idx = (uint)faceIndex;
			}
		}

		if (triangle_idx == unchecked((uint)-1))
			return false;

		hit.mSubShapeID2 = subShapeIDCreator.PushID(triangle_idx, num_triangle_bits).GetID();
		return true;
	}
	public override void CastRay(in RayCast ray, in RayCastSettings rayCastSettings, in SubShapeIDCreator subShapeIDCreator, CastRayCollector collector, ShapeFilter shapeFilter = null)
	{
		// Test shape filter
		if (!shapeFilter.ShouldCollide(this, subShapeIDCreator.GetID()))
			return;

		uint num_triangle_bits = GetSubShapeIDBits();
		bool check_backfaces = rayCastSettings.mBackFaceModeTriangles == EBackFaceMode.IgnoreBackFaces && !mSoftBodyMotionProperties.GetFacesDoubleSided();

		List<SoftBodyVertex> vertices = mSoftBodyMotionProperties.GetVertices();
		List<SoftBodySharedSettings.Face> faces = mSoftBodyMotionProperties.GetFaces();
		for (int faceIndex = 0; faceIndex < faces.Count; ++faceIndex)
		{
			SoftBodySharedSettings.Face f = faces[faceIndex];
			Vec3 x1 = vertices[(int)f.mVertex[0]].mPosition;
			Vec3 x2 = vertices[(int)f.mVertex[1]].mPosition;
			Vec3 x3 = vertices[(int)f.mVertex[2]].mPosition;

			// Back facing check
			if (check_backfaces && (x2 - x1).Cross(x3 - x1).Dot(ray.mDirection) > 0.0f)
				continue;

			// Test ray against triangle
			float fraction = RayTriangle(ray.mOrigin, ray.mDirection, x1, x2, x3);
			if (fraction < collector.GetEarlyOutFraction())
			{
				// Better hit than the current hit
				RayCastResult hit = new();
				hit.mBodyID = TransformedShape.sGetBodyID(collector.GetContext());
				hit.mFraction = fraction;
				hit.mSubShapeID2 = subShapeIDCreator.PushID((uint)faceIndex, num_triangle_bits).GetID();
				collector.AddHit(hit);
			}
		}
	}
	public override void CollidePoint(Vec3Arg point, in SubShapeIDCreator subShapeIDCreator, CollidePointCollector collector, ShapeFilter shapeFilter = null) => sCollidePointUsingRayCast(this, point, subShapeIDCreator, collector, shapeFilter);
	public override void CollideSoftBodyVertices(Mat44Arg centerOfMassTransform, Vec3Arg scale, in CollideSoftBodyVertexIterator vertices, uint numVertices, int collidingShapeIndex)
	{
		/* Not implemented */
	}
	// Register shape functions with the registry
	public static unsafe void sRegister()
	{
		ref ShapeFunctions f = ref ShapeFunctions.sGet(EShapeSubType.SoftBody);
		f.mConstruct = null; // Not supposed to be constructed by users!
		f.mColor = Color.sDarkGreen;

		foreach (EShapeSubType s in sConvexSubShapeTypes)
		{
			CollisionDispatch.sRegisterCollideShape(s, EShapeSubType.SoftBody, &sCollideConvexVsSoftBody);
			CollisionDispatch.sRegisterCastShape(s, EShapeSubType.SoftBody, &sCastConvexVsSoftBody);

			CollisionDispatch.sRegisterCollideShape(EShapeSubType.SoftBody, s, &CollisionDispatch.sReversedCollideShape);
			CollisionDispatch.sRegisterCastShape(EShapeSubType.SoftBody, s, &CollisionDispatch.sReversedCastShape);
		}

		// Specialized collision functions
		CollisionDispatch.sRegisterCollideShape(EShapeSubType.Sphere, EShapeSubType.SoftBody, &sCollideSphereVsSoftBody);
		CollisionDispatch.sRegisterCastShape(EShapeSubType.Sphere, EShapeSubType.SoftBody, &sCastSphereVsSoftBody);
	}

	// Helper functions called by CollisionDispatch
	internal static void sCollideConvexVsSoftBody(Shape inShape1, Shape inShape2, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
	{
		JPH.Assert(inShape1.GetType() == EShapeType.Convex);
		ConvexShape shape1 = JPH.sStaticCast<ConvexShape>(inShape1);
		JPH.Assert(inShape2.GetSubType() == EShapeSubType.SoftBody);
		SoftBodyShape shape2 = JPH.sStaticCast<SoftBodyShape>(inShape2);

		List<SoftBodyVertex> vertices = shape2.mSoftBodyMotionProperties.GetVertices();
		List<SoftBodySharedSettings.Face> faces = shape2.mSoftBodyMotionProperties.GetFaces();
		uint num_triangle_bits = shape2.GetSubShapeIDBits();

		CollideShapeSettings settings = collideShapeSettings;
		if (shape2.mSoftBodyMotionProperties.GetFacesDoubleSided())
			settings.mBackFaceMode = EBackFaceMode.CollideWithBackFaces;
		CollideConvexVsTriangles collider = new(shape1, scale1, scale2, centerOfMassTransform1, centerOfMassTransform2, subShapeIDCreator1.GetID(), settings, collector);
		try
		{
			for (int faceIndex = 0; faceIndex < faces.Count; ++faceIndex)
			{
				SoftBodySharedSettings.Face f = faces[faceIndex];
				Vec3 x1 = vertices[(int)f.mVertex[0]].mPosition;
				Vec3 x2 = vertices[(int)f.mVertex[1]].mPosition;
				Vec3 x3 = vertices[(int)f.mVertex[2]].mPosition;

				collider.Collide(x1, x2, x3, 0b111, subShapeIDCreator2.PushID((uint)faceIndex, num_triangle_bits).GetID());
			}
		}
		finally
		{
			collider.Dispose(); // Port: end of scope of the C++ object and its SupportBuffer
		}
	}

	internal static void sCollideSphereVsSoftBody(Shape inShape1, Shape inShape2, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
	{
		JPH.Assert(inShape1.GetSubType() == EShapeSubType.Sphere);
		SphereShape shape1 = JPH.sStaticCast<SphereShape>(inShape1);
		JPH.Assert(inShape2.GetSubType() == EShapeSubType.SoftBody);
		SoftBodyShape shape2 = JPH.sStaticCast<SoftBodyShape>(inShape2);

		List<SoftBodyVertex> vertices = shape2.mSoftBodyMotionProperties.GetVertices();
		List<SoftBodySharedSettings.Face> faces = shape2.mSoftBodyMotionProperties.GetFaces();
		uint num_triangle_bits = shape2.GetSubShapeIDBits();

		CollideShapeSettings settings = collideShapeSettings;
		if (shape2.mSoftBodyMotionProperties.GetFacesDoubleSided())
			settings.mBackFaceMode = EBackFaceMode.CollideWithBackFaces;
		CollideSphereVsTriangles collider = new(shape1, scale1, scale2, centerOfMassTransform1, centerOfMassTransform2, subShapeIDCreator1.GetID(), settings, collector);
		for (int faceIndex = 0; faceIndex < faces.Count; ++faceIndex)
		{
			SoftBodySharedSettings.Face f = faces[faceIndex];
			Vec3 x1 = vertices[(int)f.mVertex[0]].mPosition;
			Vec3 x2 = vertices[(int)f.mVertex[1]].mPosition;
			Vec3 x3 = vertices[(int)f.mVertex[2]].mPosition;

			collider.Collide(x1, x2, x3, 0b111, subShapeIDCreator2.PushID((uint)faceIndex, num_triangle_bits).GetID());
		}
	}
	internal static void sCastConvexVsSoftBody(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Shape inShape, Vec3Arg scale, ShapeFilter shapeFilter, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
	{
		JPH.Assert(inShape.GetSubType() == EShapeSubType.SoftBody);
		SoftBodyShape shape = JPH.sStaticCast<SoftBodyShape>(inShape);

		List<SoftBodyVertex> vertices = shape.mSoftBodyMotionProperties.GetVertices();
		List<SoftBodySharedSettings.Face> faces = shape.mSoftBodyMotionProperties.GetFaces();
		uint num_triangle_bits = shape.GetSubShapeIDBits();

		ShapeCastSettings settings = shapeCastSettings;
		if (shape.mSoftBodyMotionProperties.GetFacesDoubleSided())
			settings.mBackFaceModeTriangles = EBackFaceMode.CollideWithBackFaces;
		CastConvexVsTriangles caster = new(shapeCast, settings, scale, centerOfMassTransform2, subShapeIDCreator1, collector);
		try
		{
			for (int faceIndex = 0; faceIndex < faces.Count; ++faceIndex)
			{
				SoftBodySharedSettings.Face f = faces[faceIndex];
				Vec3 x1 = vertices[(int)f.mVertex[0]].mPosition;
				Vec3 x2 = vertices[(int)f.mVertex[1]].mPosition;
				Vec3 x3 = vertices[(int)f.mVertex[2]].mPosition;

				caster.Cast(x1, x2, x3, 0b111, subShapeIDCreator2.PushID((uint)faceIndex, num_triangle_bits).GetID());
			}
		}
		finally
		{
			caster.Dispose(); // Port: end of scope of the C++ object and its SupportBuffer
		}
	}

	internal static void sCastSphereVsSoftBody(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Shape inShape, Vec3Arg scale, ShapeFilter shapeFilter, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
	{
		JPH.Assert(inShape.GetSubType() == EShapeSubType.SoftBody);
		SoftBodyShape shape = JPH.sStaticCast<SoftBodyShape>(inShape);

		List<SoftBodyVertex> vertices = shape.mSoftBodyMotionProperties.GetVertices();
		List<SoftBodySharedSettings.Face> faces = shape.mSoftBodyMotionProperties.GetFaces();
		uint num_triangle_bits = shape.GetSubShapeIDBits();

		ShapeCastSettings settings = shapeCastSettings;
		if (shape.mSoftBodyMotionProperties.GetFacesDoubleSided())
			settings.mBackFaceModeTriangles = EBackFaceMode.CollideWithBackFaces;
		CastSphereVsTriangles caster = new(shapeCast, settings, scale, centerOfMassTransform2, subShapeIDCreator1, collector);
		for (int faceIndex = 0; faceIndex < faces.Count; ++faceIndex)
		{
			SoftBodySharedSettings.Face f = faces[faceIndex];
			Vec3 x1 = vertices[(int)f.mVertex[0]].mPosition;
			Vec3 x2 = vertices[(int)f.mVertex[1]].mPosition;
			Vec3 x3 = vertices[(int)f.mVertex[2]].mPosition;

			caster.Cast(x1, x2, x3, 0b111, subShapeIDCreator2.PushID((uint)faceIndex, num_triangle_bits).GetID());
		}
	}

	internal struct SBSGetTrianglesContext
	{
		public Mat44 mCenterOfMassTransform;
		public int mTriangleIndex;
	}

	internal SoftBodyMotionProperties mSoftBodyMotionProperties;

	public override void GetTrianglesStart(ref GetTrianglesContext ioContext, in AABox box, Vec3Arg positionCOM, QuatArg rotation, Vec3Arg scale)
	{
		// SBSGetTrianglesContext &context = reinterpret_cast<SBSGetTrianglesContext &>(ioContext);
		ref SBSGetTrianglesContext context = ref Unsafe.Unbox<SBSGetTrianglesContext>(ioContext.mData);
		context.mCenterOfMassTransform = Mat44.sRotationTranslation(rotation, positionCOM) * Mat44.sScale(scale);
		context.mTriangleIndex = 0;
	}
	public override int GetTrianglesNext(ref GetTrianglesContext ioContext, int maxTrianglesRequested, Span<Float3> triangleVertices, Span<PhysicsMaterial> outMaterials = default)
	{
		// SBSGetTrianglesContext &context = reinterpret_cast<SBSGetTrianglesContext &>(ioContext);
		ref SBSGetTrianglesContext context = ref Unsafe.Unbox<SBSGetTrianglesContext>(ioContext.mData);

		List<SoftBodySharedSettings.Face> faces = mSoftBodyMotionProperties.GetFaces();
		List<SoftBodyVertex> vertices = mSoftBodyMotionProperties.GetVertices();
		PhysicsMaterialList materials = mSoftBodyMotionProperties.GetMaterials();

		int num_triangles = (((int)faces.Count - context.mTriangleIndex) < maxTrianglesRequested ? ((int)faces.Count - context.mTriangleIndex) : maxTrianglesRequested);
		int outMaterialsIndex = 0;
		for (int i = 0; i < num_triangles; ++i)
		{
			SoftBodySharedSettings.Face f = faces[context.mTriangleIndex + i];

			Vec3 x1 = context.mCenterOfMassTransform * vertices[(int)f.mVertex[0]].mPosition;
			Vec3 x2 = context.mCenterOfMassTransform * vertices[(int)f.mVertex[1]].mPosition;
			Vec3 x3 = context.mCenterOfMassTransform * vertices[(int)f.mVertex[2]].mPosition;

			x1.StoreFloat3(out triangleVertices[0]);
			triangleVertices = triangleVertices[1..];
			x2.StoreFloat3(out triangleVertices[0]);
			triangleVertices = triangleVertices[1..];
			x3.StoreFloat3(out triangleVertices[0]);
			triangleVertices = triangleVertices[1..];

			if (!outMaterials.IsEmpty)
			{
				outMaterials[outMaterialsIndex++] = materials[(int)f.mMaterialIndex];
			}
		}

		context.mTriangleIndex += num_triangles;
		return num_triangles;
	}
	public override Stats GetStats() => new Stats((nuint)Unsafe.SizeOf<SoftBodyShape>(), (uint)mSoftBodyMotionProperties.GetFaces().Count);
	public override float GetVolume() => mSoftBodyMotionProperties.GetVolume();
}
