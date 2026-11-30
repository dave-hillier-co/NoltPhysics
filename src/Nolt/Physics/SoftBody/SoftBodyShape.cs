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
	public SoftBodyShape() : base(ShapeType.SoftBody, ShapeSubType.SoftBody) { }

	/// <summary>
	/// Determine amount of bits needed to encode sub shape id
	/// </summary>
	public uint GetSubShapeIDBits()
	{
		// Ensure we have enough bits to encode our shape [0, n - 1]
		uint n = (uint)_softBodyMotionProperties.GetFaces().Count - 1;
		return 32 - CountLeadingZeros(n);
	}

	/// <summary>
	/// Convert a sub shape ID back to a face index
	/// </summary>
	public uint GetFaceIndex(in SubShapeID subShapeID)
	{
		SubShapeID remainder = new();
		uint faceIndex = subShapeID.PopID(GetSubShapeIDBits(), out remainder);
		JPH.Assert(remainder.IsEmpty());
		return faceIndex;
	}

	// See Shape
	public override bool MustBeStatic() => false;
	public override Vec3 GetCenterOfMass() => Vec3.Zero();
	public override AABox GetLocalBounds() => _softBodyMotionProperties.GetLocalBounds();
	public override uint GetSubShapeIDBitsRecursive() => GetSubShapeIDBits();
	public override float GetInnerRadius() => 0.0f;
	public override MassProperties GetMassProperties() => new MassProperties();
	public override PhysicsMaterial? GetMaterial(in SubShapeID subShapeID)
	{
		SubShapeID remainder = new();
		uint triangleIdx = subShapeID.PopID(GetSubShapeIDBits(), out remainder);
		JPH.Assert(remainder.IsEmpty());

		ref readonly SoftBodySharedSettings.Face f = ref _softBodyMotionProperties.GetFace(triangleIdx);
		return _softBodyMotionProperties.GetMaterials()[(int)f.MaterialIndex];
	}
	public override Vec3 GetSurfaceNormal(in SubShapeID subShapeID, Vec3 localSurfacePosition)
	{
		SubShapeID remainder = new();
		uint triangleIdx = subShapeID.PopID(GetSubShapeIDBits(), out remainder);
		JPH.Assert(remainder.IsEmpty());

		ref readonly SoftBodySharedSettings.Face f = ref _softBodyMotionProperties.GetFace(triangleIdx);
		List<SoftBodyVertex> vertices = _softBodyMotionProperties.GetVertices();

		Vec3 x1 = vertices[(int)f.mVertex[0]].Position;
		Vec3 x2 = vertices[(int)f.mVertex[1]].Position;
		Vec3 x3 = vertices[(int)f.mVertex[2]].Position;

		return (x2 - x1).Cross(x3 - x1).NormalizedOr(Vec3.AxisY());
	}
	public override void GetSupportingFace(in SubShapeID subShapeID, Vec3 direction, Vec3 scale, Mat44 centerOfMassTransform, ref StaticArray<Vec3, Storage_32<Vec3>> outVertices)
	{
		SubShapeID remainder = new();
		uint triangleIdx = subShapeID.PopID(GetSubShapeIDBits(), out remainder);
		JPH.Assert(remainder.IsEmpty());

		ref readonly SoftBodySharedSettings.Face f = ref _softBodyMotionProperties.GetFace(triangleIdx);
		List<SoftBodyVertex> vertices = _softBodyMotionProperties.GetVertices();

		foreach (uint i in f.mVertex)
			outVertices.Add(centerOfMassTransform * (scale * vertices[(int)i].Position));
	}
	public override void GetSubmergedVolume(Mat44 centerOfMassTransform, Vec3 scale, in Plane surface, out float totalVolume, out float submergedVolume, out Vec3 centerOfBuoyancy
#if JPH_DEBUG_RENDERER // Not using JPH_IF_DEBUG_RENDERER for Doxygen
		, RVec3Arg baseOffset
#endif
		)
	{
		submergedVolume = 0.0f;
		totalVolume = _softBodyMotionProperties.GetVolume();
		centerOfBuoyancy = Vec3.Zero();
	}
#if JPH_DEBUG_RENDERER
	public override void Draw(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3 scale, Color color, bool useMaterialColors, bool drawWireframe)
	{
		List<SoftBodyVertex> vertices = _softBodyMotionProperties.GetVertices();
		foreach (SoftBodySharedSettings.Face f in _softBodyMotionProperties.GetFaces())
		{
			RVec3 x1 = centerOfMassTransform * vertices[(int)f.mVertex[0]].Position;
			RVec3 x2 = centerOfMassTransform * vertices[(int)f.mVertex[1]].Position;
			RVec3 x3 = centerOfMassTransform * vertices[(int)f.mVertex[2]].Position;

			renderer.DrawTriangle(x1, x2, x3, color, DebugRenderer.CastShadow.On);
		}
	}
#endif // JPH_DEBUG_RENDERER
	public override bool CastRay(in RayCast ray, in SubShapeIDCreator subShapeIDCreator, ref RayCastResult hit)
	{
		uint numTriangleBits = GetSubShapeIDBits();
		uint triangleIdx = unchecked((uint)-1);

		List<SoftBodyVertex> vertices = _softBodyMotionProperties.GetVertices();
		List<SoftBodySharedSettings.Face> faces = _softBodyMotionProperties.GetFaces();
		for (int faceIndex = 0; faceIndex < faces.Count; ++faceIndex)
		{
			SoftBodySharedSettings.Face f = faces[faceIndex];
			Vec3 x1 = vertices[(int)f.mVertex[0]].Position;
			Vec3 x2 = vertices[(int)f.mVertex[1]].Position;
			Vec3 x3 = vertices[(int)f.mVertex[2]].Position;

			float fraction = RayTriangle(ray.Origin, ray.Direction, x1, x2, x3);
			if (fraction < hit.Fraction)
			{
				// Store fraction
				hit.Fraction = fraction;

				// Store triangle index
				triangleIdx = (uint)faceIndex;
			}
		}

		if (triangleIdx == unchecked((uint)-1))
			return false;

		hit.SubShapeID2 = subShapeIDCreator.PushID(triangleIdx, numTriangleBits).GetID();
		return true;
	}
	public override void CastRay(in RayCast ray, in RayCastSettings rayCastSettings, in SubShapeIDCreator subShapeIDCreator, CastRayCollector collector, ShapeFilter shapeFilter = null)
	{
		// Test shape filter
		if (!shapeFilter.ShouldCollide(this, subShapeIDCreator.GetID()))
			return;

		uint numTriangleBits = GetSubShapeIDBits();
		bool checkBackfaces = rayCastSettings.BackFaceModeTriangles == BackFaceMode.IgnoreBackFaces && !_softBodyMotionProperties.GetFacesDoubleSided();

		List<SoftBodyVertex> vertices = _softBodyMotionProperties.GetVertices();
		List<SoftBodySharedSettings.Face> faces = _softBodyMotionProperties.GetFaces();
		for (int faceIndex = 0; faceIndex < faces.Count; ++faceIndex)
		{
			SoftBodySharedSettings.Face f = faces[faceIndex];
			Vec3 x1 = vertices[(int)f.mVertex[0]].Position;
			Vec3 x2 = vertices[(int)f.mVertex[1]].Position;
			Vec3 x3 = vertices[(int)f.mVertex[2]].Position;

			// Back facing check
			if (checkBackfaces && (x2 - x1).Cross(x3 - x1).Dot(ray.Direction) > 0.0f)
				continue;

			// Test ray against triangle
			float fraction = RayTriangle(ray.Origin, ray.Direction, x1, x2, x3);
			if (fraction < collector.GetEarlyOutFraction())
			{
				// Better hit than the current hit
				RayCastResult hit = new();
				hit.BodyID = TransformedShape.GetBodyID(collector.GetContext());
				hit.Fraction = fraction;
				hit.SubShapeID2 = subShapeIDCreator.PushID((uint)faceIndex, numTriangleBits).GetID();
				collector.AddHit(hit);
			}
		}
	}
	public override void CollidePoint(Vec3 point, in SubShapeIDCreator subShapeIDCreator, CollidePointCollector collector, ShapeFilter shapeFilter = null) => CollidePointUsingRayCast(this, point, subShapeIDCreator, collector, shapeFilter);
	public override void CollideSoftBodyVertices(Mat44 centerOfMassTransform, Vec3 scale, in CollideSoftBodyVertexIterator vertices, uint numVertices, int collidingShapeIndex)
	{
		/* Not implemented */
	}
	// Register shape functions with the registry
	public static unsafe void Register()
	{
		ref ShapeFunctions f = ref ShapeFunctions.Get(ShapeSubType.SoftBody);
		f.Construct = null; // Not supposed to be constructed by users!
		f.Color = Color.DarkGreen;

		foreach (ShapeSubType s in ConvexSubShapeTypes)
		{
			CollisionDispatch.RegisterCollideShape(s, ShapeSubType.SoftBody, &CollideConvexVsSoftBody);
			CollisionDispatch.RegisterCastShape(s, ShapeSubType.SoftBody, &CastConvexVsSoftBody);

			CollisionDispatch.RegisterCollideShape(ShapeSubType.SoftBody, s, &CollisionDispatch.ReversedCollideShape);
			CollisionDispatch.RegisterCastShape(ShapeSubType.SoftBody, s, &CollisionDispatch.ReversedCastShape);
		}

		// Specialized collision functions
		CollisionDispatch.RegisterCollideShape(ShapeSubType.Sphere, ShapeSubType.SoftBody, &CollideSphereVsSoftBody);
		CollisionDispatch.RegisterCastShape(ShapeSubType.Sphere, ShapeSubType.SoftBody, &CastSphereVsSoftBody);
	}

	// Helper functions called by CollisionDispatch
	internal static void CollideConvexVsSoftBody(Shape inShape1, Shape inShape2, Vec3 scale1, Vec3 scale2, Mat44 centerOfMassTransform1, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
	{
		JPH.Assert(inShape1.GetType() == ShapeType.Convex);
		ConvexShape shape1 = JPH.StaticCast<ConvexShape>(inShape1);
		JPH.Assert(inShape2.GetSubType() == ShapeSubType.SoftBody);
		SoftBodyShape shape2 = JPH.StaticCast<SoftBodyShape>(inShape2);

		List<SoftBodyVertex> vertices = shape2._softBodyMotionProperties.GetVertices();
		List<SoftBodySharedSettings.Face> faces = shape2._softBodyMotionProperties.GetFaces();
		uint numTriangleBits = shape2.GetSubShapeIDBits();

		CollideShapeSettings settings = collideShapeSettings;
		if (shape2._softBodyMotionProperties.GetFacesDoubleSided())
			settings.BackFaceMode = BackFaceMode.CollideWithBackFaces;
		CollideConvexVsTriangles collider = new(shape1, scale1, scale2, centerOfMassTransform1, centerOfMassTransform2, subShapeIDCreator1.GetID(), settings, collector);
		try
		{
			for (int faceIndex = 0; faceIndex < faces.Count; ++faceIndex)
			{
				SoftBodySharedSettings.Face f = faces[faceIndex];
				Vec3 x1 = vertices[(int)f.mVertex[0]].Position;
				Vec3 x2 = vertices[(int)f.mVertex[1]].Position;
				Vec3 x3 = vertices[(int)f.mVertex[2]].Position;

				collider.Collide(x1, x2, x3, 0b111, subShapeIDCreator2.PushID((uint)faceIndex, numTriangleBits).GetID());
			}
		}
		finally
		{
			collider.Dispose(); // Port: end of scope of the C++ object and its SupportBuffer
		}
	}

	internal static void CollideSphereVsSoftBody(Shape inShape1, Shape inShape2, Vec3 scale1, Vec3 scale2, Mat44 centerOfMassTransform1, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
	{
		JPH.Assert(inShape1.GetSubType() == ShapeSubType.Sphere);
		SphereShape shape1 = JPH.StaticCast<SphereShape>(inShape1);
		JPH.Assert(inShape2.GetSubType() == ShapeSubType.SoftBody);
		SoftBodyShape shape2 = JPH.StaticCast<SoftBodyShape>(inShape2);

		List<SoftBodyVertex> vertices = shape2._softBodyMotionProperties.GetVertices();
		List<SoftBodySharedSettings.Face> faces = shape2._softBodyMotionProperties.GetFaces();
		uint numTriangleBits = shape2.GetSubShapeIDBits();

		CollideShapeSettings settings = collideShapeSettings;
		if (shape2._softBodyMotionProperties.GetFacesDoubleSided())
			settings.BackFaceMode = BackFaceMode.CollideWithBackFaces;
		CollideSphereVsTriangles collider = new(shape1, scale1, scale2, centerOfMassTransform1, centerOfMassTransform2, subShapeIDCreator1.GetID(), settings, collector);
		for (int faceIndex = 0; faceIndex < faces.Count; ++faceIndex)
		{
			SoftBodySharedSettings.Face f = faces[faceIndex];
			Vec3 x1 = vertices[(int)f.mVertex[0]].Position;
			Vec3 x2 = vertices[(int)f.mVertex[1]].Position;
			Vec3 x3 = vertices[(int)f.mVertex[2]].Position;

			collider.Collide(x1, x2, x3, 0b111, subShapeIDCreator2.PushID((uint)faceIndex, numTriangleBits).GetID());
		}
	}
	internal static void CastConvexVsSoftBody(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Shape inShape, Vec3 scale, ShapeFilter shapeFilter, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
	{
		JPH.Assert(inShape.GetSubType() == ShapeSubType.SoftBody);
		SoftBodyShape shape = JPH.StaticCast<SoftBodyShape>(inShape);

		List<SoftBodyVertex> vertices = shape._softBodyMotionProperties.GetVertices();
		List<SoftBodySharedSettings.Face> faces = shape._softBodyMotionProperties.GetFaces();
		uint numTriangleBits = shape.GetSubShapeIDBits();

		ShapeCastSettings settings = shapeCastSettings;
		if (shape._softBodyMotionProperties.GetFacesDoubleSided())
			settings.BackFaceModeTriangles = BackFaceMode.CollideWithBackFaces;
		CastConvexVsTriangles caster = new(shapeCast, settings, scale, centerOfMassTransform2, subShapeIDCreator1, collector);
		try
		{
			for (int faceIndex = 0; faceIndex < faces.Count; ++faceIndex)
			{
				SoftBodySharedSettings.Face f = faces[faceIndex];
				Vec3 x1 = vertices[(int)f.mVertex[0]].Position;
				Vec3 x2 = vertices[(int)f.mVertex[1]].Position;
				Vec3 x3 = vertices[(int)f.mVertex[2]].Position;

				caster.Cast(x1, x2, x3, 0b111, subShapeIDCreator2.PushID((uint)faceIndex, numTriangleBits).GetID());
			}
		}
		finally
		{
			caster.Dispose(); // Port: end of scope of the C++ object and its SupportBuffer
		}
	}

	internal static void CastSphereVsSoftBody(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Shape inShape, Vec3 scale, ShapeFilter shapeFilter, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
	{
		JPH.Assert(inShape.GetSubType() == ShapeSubType.SoftBody);
		SoftBodyShape shape = JPH.StaticCast<SoftBodyShape>(inShape);

		List<SoftBodyVertex> vertices = shape._softBodyMotionProperties.GetVertices();
		List<SoftBodySharedSettings.Face> faces = shape._softBodyMotionProperties.GetFaces();
		uint numTriangleBits = shape.GetSubShapeIDBits();

		ShapeCastSettings settings = shapeCastSettings;
		if (shape._softBodyMotionProperties.GetFacesDoubleSided())
			settings.BackFaceModeTriangles = BackFaceMode.CollideWithBackFaces;
		CastSphereVsTriangles caster = new(shapeCast, settings, scale, centerOfMassTransform2, subShapeIDCreator1, collector);
		for (int faceIndex = 0; faceIndex < faces.Count; ++faceIndex)
		{
			SoftBodySharedSettings.Face f = faces[faceIndex];
			Vec3 x1 = vertices[(int)f.mVertex[0]].Position;
			Vec3 x2 = vertices[(int)f.mVertex[1]].Position;
			Vec3 x3 = vertices[(int)f.mVertex[2]].Position;

			caster.Cast(x1, x2, x3, 0b111, subShapeIDCreator2.PushID((uint)faceIndex, numTriangleBits).GetID());
		}
	}

	internal struct SBSGetTrianglesContext
	{
		public Mat44 CenterOfMassTransform;
		public int TriangleIndex;
	}

	internal SoftBodyMotionProperties _softBodyMotionProperties;

	public override void GetTrianglesStart(ref GetTrianglesContext ioContext, in AABox box, Vec3 positionCOM, Quat rotation, Vec3 scale)
	{
		// SBSGetTrianglesContext &context = reinterpret_cast<SBSGetTrianglesContext &>(ioContext);
		ref SBSGetTrianglesContext context = ref Unsafe.Unbox<SBSGetTrianglesContext>(ioContext.Data);
		context.CenterOfMassTransform = Mat44.RotationTranslation(rotation, positionCOM) * Mat44.Scale(scale);
		context.TriangleIndex = 0;
	}
	public override int GetTrianglesNext(ref GetTrianglesContext ioContext, int maxTrianglesRequested, Span<Float3> triangleVertices, Span<PhysicsMaterial> outMaterials = default)
	{
		// SBSGetTrianglesContext &context = reinterpret_cast<SBSGetTrianglesContext &>(ioContext);
		ref SBSGetTrianglesContext context = ref Unsafe.Unbox<SBSGetTrianglesContext>(ioContext.Data);

		List<SoftBodySharedSettings.Face> faces = _softBodyMotionProperties.GetFaces();
		List<SoftBodyVertex> vertices = _softBodyMotionProperties.GetVertices();
		PhysicsMaterialList materials = _softBodyMotionProperties.GetMaterials();

		int numTriangles = (((int)faces.Count - context.TriangleIndex) < maxTrianglesRequested ? ((int)faces.Count - context.TriangleIndex) : maxTrianglesRequested);
		int outMaterialsIndex = 0;
		for (int i = 0; i < numTriangles; ++i)
		{
			SoftBodySharedSettings.Face f = faces[context.TriangleIndex + i];

			Vec3 x1 = context.CenterOfMassTransform * vertices[(int)f.mVertex[0]].Position;
			Vec3 x2 = context.CenterOfMassTransform * vertices[(int)f.mVertex[1]].Position;
			Vec3 x3 = context.CenterOfMassTransform * vertices[(int)f.mVertex[2]].Position;

			x1.StoreFloat3(out triangleVertices[0]);
			triangleVertices = triangleVertices[1..];
			x2.StoreFloat3(out triangleVertices[0]);
			triangleVertices = triangleVertices[1..];
			x3.StoreFloat3(out triangleVertices[0]);
			triangleVertices = triangleVertices[1..];

			if (!outMaterials.IsEmpty)
			{
				outMaterials[outMaterialsIndex++] = materials[(int)f.MaterialIndex];
			}
		}

		context.TriangleIndex += numTriangles;
		return numTriangles;
	}
	public override Stats GetStats() => new Stats((nuint)Unsafe.SizeOf<SoftBodyShape>(), (uint)_softBodyMotionProperties.GetFaces().Count);
	public override float GetVolume() => _softBodyMotionProperties.GetVolume();
}
