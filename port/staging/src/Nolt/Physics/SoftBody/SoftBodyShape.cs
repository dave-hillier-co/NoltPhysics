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
	public uint32 GetFaceIndex(in SubShapeID inSubShapeID)
	{
		SubShapeID remainder = new SubShapeID();
		uint32 face_index = inSubShapeID.PopID(GetSubShapeIDBits(), remainder);
		JPH.Assert(remainder.IsEmpty());
		return face_index;
	}

	// See Shape
	public override bool MustBeStatic() { return false; }
	public override Vec3 GetCenterOfMass() { return Vec3.sZero(); }
	public override AABox GetLocalBounds()
	{
		return mSoftBodyMotionProperties.GetLocalBounds();
	}
	public override uint GetSubShapeIDBitsRecursive() { return GetSubShapeIDBits(); }
	public override float GetInnerRadius() { return 0.0f; }
	public override MassProperties GetMassProperties() { return new MassProperties(); }
	public override PhysicsMaterial? GetMaterial(in SubShapeID inSubShapeID)
	{
		SubShapeID remainder = new SubShapeID();
		uint triangle_idx = inSubShapeID.PopID(GetSubShapeIDBits(), remainder);
		JPH.Assert(remainder.IsEmpty());

		ref readonly SoftBodySharedSettings.Face f = ref mSoftBodyMotionProperties.GetFace(triangle_idx);
		return mSoftBodyMotionProperties.GetMaterials()[(int)f.mMaterialIndex];
	}
	public override Vec3 GetSurfaceNormal(in SubShapeID inSubShapeID, Vec3Arg inLocalSurfacePosition)
	{
		SubShapeID remainder = new SubShapeID();
		uint triangle_idx = inSubShapeID.PopID(GetSubShapeIDBits(), remainder);
		JPH.Assert(remainder.IsEmpty());

		ref readonly SoftBodySharedSettings.Face f = ref mSoftBodyMotionProperties.GetFace(triangle_idx);
		List<SoftBodyVertex> vertices = mSoftBodyMotionProperties.GetVertices();

		Vec3 x1 = vertices[(int)f.mVertex[0]].mPosition;
		Vec3 x2 = vertices[(int)f.mVertex[1]].mPosition;
		Vec3 x3 = vertices[(int)f.mVertex[2]].mPosition;

		return (x2 - x1).Cross(x3 - x1).NormalizedOr(Vec3.sAxisY());
	}
	// PORT-TODO(type): SupportingFace is not in the brief's type map; push_back is written as Add, which holds for List<Vec3> and StaticArray
	public override void GetSupportingFace(in SubShapeID inSubShapeID, Vec3Arg inDirection, Vec3Arg inScale, Mat44Arg inCenterOfMassTransform, ref SupportingFace outVertices)
	{
		SubShapeID remainder = new SubShapeID();
		uint triangle_idx = inSubShapeID.PopID(GetSubShapeIDBits(), remainder);
		JPH.Assert(remainder.IsEmpty());

		ref readonly SoftBodySharedSettings.Face f = ref mSoftBodyMotionProperties.GetFace(triangle_idx);
		List<SoftBodyVertex> vertices = mSoftBodyMotionProperties.GetVertices();

		foreach (uint32 i in f.mVertex)
			outVertices.Add(inCenterOfMassTransform * (inScale * vertices[(int)i].mPosition));
	}
	public override void GetSubmergedVolume(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale, in Plane inSurface, out float outTotalVolume, out float outSubmergedVolume, out Vec3 outCenterOfBuoyancy
#if JPH_DEBUG_RENDERER // Not using JPH_IF_DEBUG_RENDERER for Doxygen
		, RVec3Arg inBaseOffset
#endif
		)
	{
		outSubmergedVolume = 0.0f;
		outTotalVolume = mSoftBodyMotionProperties.GetVolume();
		outCenterOfBuoyancy = Vec3.sZero();
	}
#if JPH_DEBUG_RENDERER
	public override void Draw(DebugRenderer inRenderer, RMat44Arg inCenterOfMassTransform, Vec3Arg inScale, ColorArg inColor, bool inUseMaterialColors, bool inDrawWireframe)
	{
		List<SoftBodyVertex> vertices = mSoftBodyMotionProperties.GetVertices();
		foreach (SoftBodySharedSettings.Face f in mSoftBodyMotionProperties.GetFaces())
		{
			RVec3 x1 = inCenterOfMassTransform * vertices[(int)f.mVertex[0]].mPosition;
			RVec3 x2 = inCenterOfMassTransform * vertices[(int)f.mVertex[1]].mPosition;
			RVec3 x3 = inCenterOfMassTransform * vertices[(int)f.mVertex[2]].mPosition;

			inRenderer.DrawTriangle(x1, x2, x3, inColor, DebugRenderer.ECastShadow.On);
		}
	}
#endif // JPH_DEBUG_RENDERER
	public override bool CastRay(in RayCast inRay, in SubShapeIDCreator inSubShapeIDCreator, ref RayCastResult ioHit)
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

			float fraction = RayTriangle(inRay.mOrigin, inRay.mDirection, x1, x2, x3);
			if (fraction < ioHit.mFraction)
			{
				// Store fraction
				ioHit.mFraction = fraction;

				// Store triangle index
				triangle_idx = (uint)faceIndex;
			}
		}

		if (triangle_idx == unchecked((uint)-1))
			return false;

		ioHit.mSubShapeID2 = inSubShapeIDCreator.PushID(triangle_idx, num_triangle_bits).GetID();
		return true;
	}
	public override void CastRay(in RayCast inRay, in RayCastSettings inRayCastSettings, in SubShapeIDCreator inSubShapeIDCreator, CastRayCollector ioCollector, ShapeFilter inShapeFilter)
	{
		// PORT-TODO(other): default argument { } for class kind ShapeFilter has no C# constant form; callers must pass it
		// Test shape filter
		if (!inShapeFilter.ShouldCollide(this, inSubShapeIDCreator.GetID()))
			return;

		uint num_triangle_bits = GetSubShapeIDBits();
		bool check_backfaces = inRayCastSettings.mBackFaceModeTriangles == EBackFaceMode.IgnoreBackFaces && !mSoftBodyMotionProperties.GetFacesDoubleSided();

		List<SoftBodyVertex> vertices = mSoftBodyMotionProperties.GetVertices();
		List<SoftBodySharedSettings.Face> faces = mSoftBodyMotionProperties.GetFaces();
		for (int faceIndex = 0; faceIndex < faces.Count; ++faceIndex)
		{
			SoftBodySharedSettings.Face f = faces[faceIndex];
			Vec3 x1 = vertices[(int)f.mVertex[0]].mPosition;
			Vec3 x2 = vertices[(int)f.mVertex[1]].mPosition;
			Vec3 x3 = vertices[(int)f.mVertex[2]].mPosition;

			// Back facing check
			if (check_backfaces && (x2 - x1).Cross(x3 - x1).Dot(inRay.mDirection) > 0.0f)
				continue;

			// Test ray against triangle
			float fraction = RayTriangle(inRay.mOrigin, inRay.mDirection, x1, x2, x3);
			if (fraction < ioCollector.GetEarlyOutFraction())
			{
				// Better hit than the current hit
				RayCastResult hit = new RayCastResult();
				hit.mBodyID = TransformedShape.sGetBodyID(ioCollector.GetContext());
				hit.mFraction = fraction;
				hit.mSubShapeID2 = inSubShapeIDCreator.PushID((uint)faceIndex, num_triangle_bits).GetID();
				ioCollector.AddHit(hit);
			}
		}
	}
	// PORT-TODO(other): default argument { } for class kind ShapeFilter has no C# constant form; callers must pass it
	public override void CollidePoint(Vec3Arg inPoint, in SubShapeIDCreator inSubShapeIDCreator, ref CollidePointCollector ioCollector, ShapeFilter inShapeFilter)
	{
		sCollidePointUsingRayCast(this, inPoint, inSubShapeIDCreator, ioCollector, inShapeFilter);
	}
	public override void CollideSoftBodyVertices(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale, in CollideSoftBodyVertexIterator inVertices, uint inNumVertices, int inCollidingShapeIndex)
	{
		/* Not implemented */
	}
	// Register shape functions with the registry
	public static void sRegister()
	{
		ref ShapeFunctions f = ref ShapeFunctions.sGet(EShapeSubType.SoftBody);
		f.mConstruct = null; // Not supposed to be constructed by users!
		f.mColor = Color.sDarkGreen;

		foreach (EShapeSubType s in sConvexSubShapeTypes)
		{
			CollisionDispatch.sRegisterCollideShape(s, EShapeSubType.SoftBody, sCollideConvexVsSoftBody);
			CollisionDispatch.sRegisterCastShape(s, EShapeSubType.SoftBody, sCastConvexVsSoftBody);

			CollisionDispatch.sRegisterCollideShape(EShapeSubType.SoftBody, s, CollisionDispatch.sReversedCollideShape);
			CollisionDispatch.sRegisterCastShape(EShapeSubType.SoftBody, s, CollisionDispatch.sReversedCastShape);
		}

		// Specialized collision functions
		CollisionDispatch.sRegisterCollideShape(EShapeSubType.Sphere, EShapeSubType.SoftBody, sCollideSphereVsSoftBody);
		CollisionDispatch.sRegisterCastShape(EShapeSubType.Sphere, EShapeSubType.SoftBody, sCastSphereVsSoftBody);
	}

	// Helper functions called by CollisionDispatch
	internal static void sCollideConvexVsSoftBody(Shape inShape1, Shape inShape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, in CollideShapeSettings inCollideShapeSettings, ref CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
		JPH.Assert(inShape1.GetType() == EShapeType.Convex);
		ConvexShape shape1 = (ConvexShape)inShape1;
		JPH.Assert(inShape2.GetSubType() == EShapeSubType.SoftBody);
		SoftBodyShape shape2 = (SoftBodyShape)inShape2;

		List<SoftBodyVertex> vertices = shape2.mSoftBodyMotionProperties.GetVertices();
		List<SoftBodySharedSettings.Face> faces = shape2.mSoftBodyMotionProperties.GetFaces();
		uint num_triangle_bits = shape2.GetSubShapeIDBits();

		CollideShapeSettings settings = inCollideShapeSettings;
		if (shape2.mSoftBodyMotionProperties.GetFacesDoubleSided())
			settings.mBackFaceMode = EBackFaceMode.CollideWithBackFaces;
		CollideConvexVsTriangles collider = new CollideConvexVsTriangles(shape1, inScale1, inScale2, inCenterOfMassTransform1, inCenterOfMassTransform2, inSubShapeIDCreator1.GetID(), settings, ioCollector);
		for (int faceIndex = 0; faceIndex < faces.Count; ++faceIndex)
		{
			SoftBodySharedSettings.Face f = faces[faceIndex];
			Vec3 x1 = vertices[(int)f.mVertex[0]].mPosition;
			Vec3 x2 = vertices[(int)f.mVertex[1]].mPosition;
			Vec3 x3 = vertices[(int)f.mVertex[2]].mPosition;

			collider.Collide(x1, x2, x3, 0b111, inSubShapeIDCreator2.PushID((uint)faceIndex, num_triangle_bits).GetID());
		}
	}
	internal static void sCollideSphereVsSoftBody(Shape inShape1, Shape inShape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, in CollideShapeSettings inCollideShapeSettings, ref CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
		JPH.Assert(inShape1.GetSubType() == EShapeSubType.Sphere);
		SphereShape shape1 = (SphereShape)inShape1;
		JPH.Assert(inShape2.GetSubType() == EShapeSubType.SoftBody);
		SoftBodyShape shape2 = (SoftBodyShape)inShape2;

		List<SoftBodyVertex> vertices = shape2.mSoftBodyMotionProperties.GetVertices();
		List<SoftBodySharedSettings.Face> faces = shape2.mSoftBodyMotionProperties.GetFaces();
		uint num_triangle_bits = shape2.GetSubShapeIDBits();

		CollideShapeSettings settings = inCollideShapeSettings;
		if (shape2.mSoftBodyMotionProperties.GetFacesDoubleSided())
			settings.mBackFaceMode = EBackFaceMode.CollideWithBackFaces;
		CollideSphereVsTriangles collider = new CollideSphereVsTriangles(shape1, inScale1, inScale2, inCenterOfMassTransform1, inCenterOfMassTransform2, inSubShapeIDCreator1.GetID(), settings, ioCollector);
		for (int faceIndex = 0; faceIndex < faces.Count; ++faceIndex)
		{
			SoftBodySharedSettings.Face f = faces[faceIndex];
			Vec3 x1 = vertices[(int)f.mVertex[0]].mPosition;
			Vec3 x2 = vertices[(int)f.mVertex[1]].mPosition;
			Vec3 x3 = vertices[(int)f.mVertex[2]].mPosition;

			collider.Collide(x1, x2, x3, 0b111, inSubShapeIDCreator2.PushID((uint)faceIndex, num_triangle_bits).GetID());
		}
	}
	internal static void sCastConvexVsSoftBody(in ShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, Shape inShape, Vec3Arg inScale, ShapeFilter inShapeFilter, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, ref CastShapeCollector ioCollector)
	{
		JPH.Assert(inShape.GetSubType() == EShapeSubType.SoftBody);
		SoftBodyShape shape = (SoftBodyShape)inShape;

		List<SoftBodyVertex> vertices = shape.mSoftBodyMotionProperties.GetVertices();
		List<SoftBodySharedSettings.Face> faces = shape.mSoftBodyMotionProperties.GetFaces();
		uint num_triangle_bits = shape.GetSubShapeIDBits();

		ShapeCastSettings settings = inShapeCastSettings;
		if (shape.mSoftBodyMotionProperties.GetFacesDoubleSided())
			settings.mBackFaceModeTriangles = EBackFaceMode.CollideWithBackFaces;
		CastConvexVsTriangles caster = new CastConvexVsTriangles(inShapeCast, settings, inScale, inCenterOfMassTransform2, inSubShapeIDCreator1, ioCollector);
		for (int faceIndex = 0; faceIndex < faces.Count; ++faceIndex)
		{
			SoftBodySharedSettings.Face f = faces[faceIndex];
			Vec3 x1 = vertices[(int)f.mVertex[0]].mPosition;
			Vec3 x2 = vertices[(int)f.mVertex[1]].mPosition;
			Vec3 x3 = vertices[(int)f.mVertex[2]].mPosition;

			caster.Cast(x1, x2, x3, 0b111, inSubShapeIDCreator2.PushID((uint)faceIndex, num_triangle_bits).GetID());
		}
	}
	internal static void sCastSphereVsSoftBody(in ShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, Shape inShape, Vec3Arg inScale, ShapeFilter inShapeFilter, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, ref CastShapeCollector ioCollector)
	{
		JPH.Assert(inShape.GetSubType() == EShapeSubType.SoftBody);
		SoftBodyShape shape = (SoftBodyShape)inShape;

		List<SoftBodyVertex> vertices = shape.mSoftBodyMotionProperties.GetVertices();
		List<SoftBodySharedSettings.Face> faces = shape.mSoftBodyMotionProperties.GetFaces();
		uint num_triangle_bits = shape.GetSubShapeIDBits();

		ShapeCastSettings settings = inShapeCastSettings;
		if (shape.mSoftBodyMotionProperties.GetFacesDoubleSided())
			settings.mBackFaceModeTriangles = EBackFaceMode.CollideWithBackFaces;
		CastSphereVsTriangles caster = new CastSphereVsTriangles(inShapeCast, settings, inScale, inCenterOfMassTransform2, inSubShapeIDCreator1, ioCollector);
		for (int faceIndex = 0; faceIndex < faces.Count; ++faceIndex)
		{
			SoftBodySharedSettings.Face f = faces[faceIndex];
			Vec3 x1 = vertices[(int)f.mVertex[0]].mPosition;
			Vec3 x2 = vertices[(int)f.mVertex[1]].mPosition;
			Vec3 x3 = vertices[(int)f.mVertex[2]].mPosition;

			caster.Cast(x1, x2, x3, 0b111, inSubShapeIDCreator2.PushID((uint)faceIndex, num_triangle_bits).GetID());
		}
	}

	internal struct SBSGetTrianglesContext
	{
		public Mat44 mCenterOfMassTransform;
		public int mTriangleIndex;
	}

	internal SoftBodyMotionProperties mSoftBodyMotionProperties;

	public override void GetTrianglesStart(ref GetTrianglesContext ioContext, in AABox inBox, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale)
	{
		// PORT-TODO(cast): reinterpret_cast of GetTrianglesContext to SBSGetTrianglesContext between unrelated struct kinds has no C# form
		// SBSGetTrianglesContext &context = reinterpret_cast<SBSGetTrianglesContext &>(ioContext);
		context.mCenterOfMassTransform = Mat44.sRotationTranslation(inRotation, inPositionCOM) * Mat44.sScale(inScale);
		context.mTriangleIndex = 0;
	}
	public override int GetTrianglesNext(ref GetTrianglesContext ioContext, int inMaxTrianglesRequested, Span<Float3> outTriangleVertices, Span<PhysicsMaterial?> outMaterials = default)
	{
		// PORT-TODO(cast): reinterpret_cast of GetTrianglesContext to SBSGetTrianglesContext between unrelated struct kinds has no C# form
		// SBSGetTrianglesContext &context = reinterpret_cast<SBSGetTrianglesContext &>(ioContext);

		List<SoftBodySharedSettings.Face> faces = mSoftBodyMotionProperties.GetFaces();
		List<SoftBodyVertex> vertices = mSoftBodyMotionProperties.GetVertices();
		PhysicsMaterialList materials = mSoftBodyMotionProperties.GetMaterials();

		int num_triangles = (((int)faces.Count - context.mTriangleIndex) < inMaxTrianglesRequested ? ((int)faces.Count - context.mTriangleIndex) : inMaxTrianglesRequested);
		for (int i = 0; i < num_triangles; ++i)
		{
			SoftBodySharedSettings.Face f = faces[context.mTriangleIndex + i];

			Vec3 x1 = context.mCenterOfMassTransform * vertices[(int)f.mVertex[0]].mPosition;
			Vec3 x2 = context.mCenterOfMassTransform * vertices[(int)f.mVertex[1]].mPosition;
			Vec3 x3 = context.mCenterOfMassTransform * vertices[(int)f.mVertex[2]].mPosition;

			x1.StoreFloat3(outTriangleVertices[0]);
			outTriangleVertices = outTriangleVertices[1..];
			x2.StoreFloat3(outTriangleVertices[0]);
			outTriangleVertices = outTriangleVertices[1..];
			x3.StoreFloat3(outTriangleVertices[0]);
			outTriangleVertices = outTriangleVertices[1..];

			// PORT-TODO(type): nullptr test on an optional pointer to an array becomes an empty-span test; confirm callers pass default for none
			if (!outMaterials.IsEmpty)
			{
				outMaterials[0] = materials[(int)f.mMaterialIndex];
				outMaterials = outMaterials[1..];
			}
		}

		context.mTriangleIndex += num_triangles;
		return num_triangles;
	}
	public override Stats GetStats()
	{
		// PORT-TODO(other): sizeof(*this) of a class kind; Unsafe.SizeOf gives the reference size, not the object size
		return new Stats(Unsafe.SizeOf<SoftBodyShape>(), (uint)mSoftBodyMotionProperties.GetFaces().Count);
	}
	public override float GetVolume()
	{
		return mSoftBodyMotionProperties.GetVolume();
	}
}
