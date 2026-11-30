// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Class that constructs a PlaneShape
/// </summary>
public sealed class PlaneShapeSettings : ShapeSettings
{
	/// <summary>
	/// Default constructor for deserialization
	/// </summary>
	public PlaneShapeSettings()
	{
	}

	/// <summary>
	/// Create a plane shape.
	/// </summary>
	public PlaneShapeSettings(in Plane plane, PhysicsMaterial? material = null, float halfExtent = cDefaultHalfExtent)
	{
		mPlane = plane;
		mMaterial = material;
		mHalfExtent = halfExtent;
	}

	// See: ShapeSettings
	public override Result<Shape> Create()
	{
		if (mCachedResult.IsEmpty())
		{
			Shape shape = new PlaneShape(this, ref mCachedResult);
		}
		return mCachedResult;
	}

	/// <summary>
	/// Plane that describes the shape. The negative half space is considered solid.
	/// </summary>
	[Serialize(0)]
	public Plane mPlane;

	/// <summary>
	/// Surface material of the plane
	/// </summary>
	[Serialize(1)]
	public PhysicsMaterial? mMaterial;

	/// <summary>
	/// Default half-extent of the plane (total size along 1 axis will be 2 * half-extent)
	/// </summary>
	public const float cDefaultHalfExtent = 1000.0f;

	/// <summary>
	/// The bounding box of this plane will run from [-half_extent, half_extent]. Keep this as low as possible for better broad phase performance.
	/// </summary>
	[Serialize(2)]
	public float mHalfExtent = cDefaultHalfExtent;
}

/// <summary>
/// A plane shape. The negative half space is considered solid. Planes cannot be dynamic objects, only static or kinematic.
/// The plane is considered an infinite shape, but testing collision outside of its bounding box (defined by the half-extent parameter) will not return a collision result.
/// At the edge of the bounding box collision with the plane will be inconsistent. If you need something of a well defined size, a box shape may be better.
/// </summary>
public sealed class PlaneShape : Shape
{
	/// <summary>
	/// Constructor
	/// </summary>
	public PlaneShape() : base(EShapeType.Plane, EShapeSubType.Plane)
	{
	}

	public PlaneShape(in Plane plane, PhysicsMaterial? material = null, float halfExtent = PlaneShapeSettings.cDefaultHalfExtent) : base(EShapeType.Plane, EShapeSubType.Plane)
	{
		_plane = plane;
		_material = material;
		_halfExtent = halfExtent;
		CalculateLocalBounds();
	}

	public PlaneShape(PlaneShapeSettings settings, ref Result<Shape> result) : base(EShapeType.Plane, EShapeSubType.Plane, settings, out result)
	{
		_plane = settings.mPlane;
		_material = settings.mMaterial;
		_halfExtent = settings.mHalfExtent;

		if (!_plane.GetNormal().IsNormalized())
		{
			result.SetError("Plane normal needs to be normalized!");
			return;
		}

		CalculateLocalBounds();

		result.Set(this);
	}

	/// <summary>
	/// Get the plane
	/// </summary>
	public ref readonly Plane GetPlane() => ref _plane;

	/// <summary>
	/// Get the half-extent of the bounding box of the plane
	/// </summary>
	public float GetHalfExtent() => _halfExtent;

	// See Shape::MustBeStatic
	public override bool MustBeStatic() => true;

	// See Shape::GetLocalBounds
	public override AABox GetLocalBounds() => _localBounds;

	// See Shape::GetSubShapeIDBitsRecursive
	public override uint GetSubShapeIDBitsRecursive() => 0;

	// See Shape::GetInnerRadius
	public override float GetInnerRadius() => 0.0f;

	// See Shape::GetMassProperties
	public override MassProperties GetMassProperties() =>
		// Object should always be static, return default mass properties
		new MassProperties();

	// See Shape::GetMaterial
	public override PhysicsMaterial? GetMaterial(in SubShapeID subShapeID)
	{
		JPH.Assert(subShapeID.IsEmpty(), "Invalid subshape ID");
		return GetMaterial();
	}

	// See Shape::GetSurfaceNormal
	public override Vec3 GetSurfaceNormal(in SubShapeID subShapeID, Vec3Arg localSurfacePosition)
	{
		JPH.Assert(subShapeID.IsEmpty(), "Invalid subshape ID");
		return _plane.GetNormal();
	}

	// See Shape::GetSupportingFace
	public override void GetSupportingFace(in SubShapeID subShapeID, Vec3Arg direction, Vec3Arg scale, Mat44Arg centerOfMassTransform, ref StaticArray<Vec3, Storage_32<Vec3>> outVertices)
	{
		// Get the vertices of the plane
		Span<Vec3> vertices = stackalloc Vec3[4];
		GetVertices(vertices);

		// Reverse if scale is inside out
		if (ScaleHelpers.IsInsideOut(scale))
		{
			(vertices[0], vertices[3]) = (vertices[3], vertices[0]);
			(vertices[1], vertices[2]) = (vertices[2], vertices[1]);
		}

		// Transform them to world space
		outVertices.Clear();
		Mat44 com = centerOfMassTransform.PreScaled(scale);
		foreach (Vec3 v in vertices)
			outVertices.Add(com * v);
	}

#if JPH_DEBUG_RENDERER
	// See Shape::Draw
	public override void Draw(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3Arg scale, ColorArg inColor, bool useMaterialColors, bool drawWireframe)
	{
		// Get the vertices of the plane
		Span<Vec3> localVertices = stackalloc Vec3[4];
		GetVertices(localVertices);

		// Reverse if scale is inside out
		if (ScaleHelpers.IsInsideOut(scale))
		{
			(localVertices[0], localVertices[3]) = (localVertices[3], localVertices[0]);
			(localVertices[1], localVertices[2]) = (localVertices[2], localVertices[1]);
		}

		// Transform them to world space
		RMat44 com = centerOfMassTransform.PreScaled(scale);
		Span<RVec3> vertices = stackalloc RVec3[4];
		for (uint i = 0; i < 4; ++i)
			vertices[(int)i] = com * localVertices[(int)i];

		// Determine the color
		Color color = useMaterialColors ? GetMaterial(new SubShapeID()).GetDebugColor() : inColor;

		// Draw the plane
		if (drawWireframe)
		{
			renderer.DrawWireTriangle(vertices[0], vertices[1], vertices[2], color);
			renderer.DrawWireTriangle(vertices[0], vertices[2], vertices[3], color);
		}
		else
		{
			renderer.DrawTriangle(vertices[0], vertices[1], vertices[2], color, DebugRenderer.ECastShadow.On);
			renderer.DrawTriangle(vertices[0], vertices[2], vertices[3], color, DebugRenderer.ECastShadow.On);
		}
	}
#endif // JPH_DEBUG_RENDERER

	// See Shape::CastRay
	public override bool CastRay(in RayCast ray, in SubShapeIDCreator subShapeIDCreator, ref RayCastResult hit)
	{
		// Test starting inside of negative half space
		float distance = _plane.SignedDistance(ray.mOrigin);
		if (distance <= 0.0f)
		{
			hit.mFraction = 0.0f;
			hit.mSubShapeID2 = subShapeIDCreator.GetID();
			return true;
		}

		// Test ray parallel to plane
		float dot = ray.mDirection.Dot(_plane.GetNormal());
		if (dot == 0.0f)
			return false;

		// Calculate hit fraction
		float fraction = -distance / dot;
		if (fraction >= 0.0f && fraction < hit.mFraction)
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

		// Inside solid half space?
		float distance = _plane.SignedDistance(ray.mOrigin);
		if (rayCastSettings.mTreatConvexAsSolid
			&& distance <= 0.0f // Inside plane
			&& collector.GetEarlyOutFraction() > 0.0f) // Willing to accept hits at fraction 0
		{
			// Hit at fraction 0
			RayCastResult hit = new();
			hit.mBodyID = TransformedShape.sGetBodyID(collector.GetContext());
			hit.mFraction = 0.0f;
			hit.mSubShapeID2 = subShapeIDCreator.GetID();
			collector.AddHit(hit);
		}

		float dot = ray.mDirection.Dot(_plane.GetNormal());
		if (dot != 0.0f // Parallel ray will not hit plane
			&& (rayCastSettings.mBackFaceModeConvex == EBackFaceMode.CollideWithBackFaces || dot < 0.0f)) // Back face culling
		{
			// Calculate hit with plane
			float fraction = -distance / dot;
			if (fraction >= 0.0f && fraction < collector.GetEarlyOutFraction())
			{
				RayCastResult hit = new();
				hit.mBodyID = TransformedShape.sGetBodyID(collector.GetContext());
				hit.mFraction = fraction;
				hit.mSubShapeID2 = subShapeIDCreator.GetID();
				collector.AddHit(hit);
			}
		}
	}

	// See: Shape::CollidePoint
	public override void CollidePoint(Vec3Arg point, in SubShapeIDCreator subShapeIDCreator, CollidePointCollector collector, ShapeFilter shapeFilter = null)
	{
		shapeFilter ??= new ShapeFilter();
		// Test shape filter
		if (!shapeFilter.ShouldCollide(this, subShapeIDCreator.GetID()))
			return;

		// Check if the point is inside the plane
		if (_plane.SignedDistance(point) < 0.0f)
			collector.AddHit(new CollidePointResult { mBodyID = TransformedShape.sGetBodyID(collector.GetContext()), mSubShapeID2 = subShapeIDCreator.GetID() });
	}

	// See: Shape::CollideSoftBodyVertices
	public override void CollideSoftBodyVertices(Mat44Arg centerOfMassTransform, Vec3Arg scale, in CollideSoftBodyVertexIterator vertices, uint numVertices, int collidingShapeIndex)
	{
		// Convert plane to world space
		Plane plane = _plane.Scaled(scale).GetTransformed(centerOfMassTransform);

		for (CollideSoftBodyVertexIterator v = vertices, sbvEnd = vertices + (int)numVertices; v != sbvEnd; ++v)
			if (v.GetInvMass() > 0.0f)
			{
				// Calculate penetration
				float penetration = -plane.SignedDistance(v.GetPosition());
				if (v.UpdatePenetration(penetration))
					v.SetCollision(plane, collidingShapeIndex);
			}
	}

	// See Shape::GetTrianglesStart
	public override void GetTrianglesStart(ref GetTrianglesContext ioContext, in AABox box, Vec3Arg positionCOM, QuatArg rotation, Vec3Arg scale)
	{
		// static_assert(sizeof(PSGetTrianglesContext) <= sizeof(GetTrianglesContext), "GetTrianglesContext too small");
		// JPH.Assert(IsAligned(&ioContext, alignof(PSGetTrianglesContext)));

		ioContext.mData = new PSGetTrianglesContext();
		ref PSGetTrianglesContext context = ref Unsafe.Unbox<PSGetTrianglesContext>(ioContext.mData);

		// Get the vertices of the plane
		Span<Vec3> vertices = stackalloc Vec3[4];
		GetVertices(vertices);

		// Reverse if scale is inside out
		if (ScaleHelpers.IsInsideOut(scale))
		{
			(vertices[0], vertices[3]) = (vertices[3], vertices[0]);
			(vertices[1], vertices[2]) = (vertices[2], vertices[1]);
		}

		// Transform them to world space
		Mat44 com = Mat44.sRotationTranslation(rotation, positionCOM).PreScaled(scale);
		for (uint i = 0; i < 4; ++i)
			(com * vertices[(int)i]).StoreFloat3(out context.mVertices[(int)i]);
	}

	// See Shape::GetTrianglesNext
	public override int GetTrianglesNext(ref GetTrianglesContext ioContext, int maxTrianglesRequested, Span<Float3> triangleVertices, Span<PhysicsMaterial> materials = default)
	{
		// static_assert(cGetTrianglesMinTrianglesRequested >= 2, "cGetTrianglesMinTrianglesRequested is too small");
		JPH.Assert(maxTrianglesRequested >= cGetTrianglesMinTrianglesRequested);

		// Check if we're done
		ref PSGetTrianglesContext context = ref Unsafe.Unbox<PSGetTrianglesContext>(ioContext.mData);
		if (context.mDone)
			return 0;
		context.mDone = true;

		// 1st triangle
		triangleVertices[0] = context.mVertices[0];
		triangleVertices[1] = context.mVertices[1];
		triangleVertices[2] = context.mVertices[2];

		// 2nd triangle
		triangleVertices[3] = context.mVertices[0];
		triangleVertices[4] = context.mVertices[2];
		triangleVertices[5] = context.mVertices[3];

		if (!materials.IsEmpty)
		{
			// Get material
			PhysicsMaterial? material = GetMaterial(new SubShapeID());
			materials[0] = material;
			materials[1] = material;
		}

		return 2;
	}

	// See Shape::GetSubmergedVolume
	public override void GetSubmergedVolume(Mat44Arg centerOfMassTransform, Vec3Arg scale, in Plane surface, out float totalVolume, out float submergedVolume, out Vec3 centerOfBuoyancy
#if JPH_DEBUG_RENDERER
		, RVec3Arg baseOffset
#endif
		)
	{
		totalVolume = default;
		submergedVolume = default;
		centerOfBuoyancy = default;
		JPH.Assert(false, "Not supported");
	}

	// See Shape
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(_plane);
		stream.Write(_halfExtent);
	}

	public override void SaveMaterialState(PhysicsMaterialList materials)
	{
		materials.Clear();
		materials.Add(_material);
	}

	public override void RestoreMaterialState(ReadOnlySpan<PhysicsMaterialRefC> materials)
	{
		JPH.Assert(materials.Length == 1);
		_material = materials[0];
	}

	// See Shape::GetStats
	public override Stats GetStats() => new Stats((size_t)Unsafe.SizeOf<PlaneShape>(), 0);

	// See Shape::GetVolume
	public override float GetVolume() => 0;

	/// <summary>
	/// Material of the shape
	/// </summary>
	public void SetMaterial(PhysicsMaterial? material) => _material = material;

	public PhysicsMaterial? GetMaterial() => _material ?? PhysicsMaterialRefC.sDefault;

	// Register shape functions with the registry
	public static unsafe void sRegister()
	{
		ref ShapeFunctions f = ref ShapeFunctions.sGet(EShapeSubType.Plane);
		f.mConstruct = () => new PlaneShape();
		f.mColor = Color.sDarkRed;

		foreach (EShapeSubType s in sConvexSubShapeTypes)
		{
			CollisionDispatch.sRegisterCollideShape(s, EShapeSubType.Plane, &sCollideConvexVsPlane);
			CollisionDispatch.sRegisterCastShape(s, EShapeSubType.Plane, &sCastConvexVsPlane);

			CollisionDispatch.sRegisterCastShape(EShapeSubType.Plane, s, &CollisionDispatch.sReversedCastShape);
			CollisionDispatch.sRegisterCollideShape(EShapeSubType.Plane, s, &CollisionDispatch.sReversedCollideShape);
		}
	}

	// See: Shape::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref _plane);
		stream.Read(ref _halfExtent);

		CalculateLocalBounds();
	}

	// Context class for GetTrianglesStart/Next
	private struct PSGetTrianglesContext
	{
		[System.Runtime.CompilerServices.InlineArray(4)]
		public struct mVertices_Array
		{
			private Float3 _element0;
		}

		public mVertices_Array mVertices;
		public bool mDone = false;

		public PSGetTrianglesContext()
		{
		}
	}

	// Get 4 vertices that form the plane
	private void GetVertices(Span<Vec3> vertices)
	{
		// Create orthogonal basis
		Vec3 normal = _plane.GetNormal();
		Vec3 perp1, perp2;
		sPlaneGetOrthogonalBasis(normal, out perp1, out perp2);

		// Scale basis
		perp1 *= _halfExtent;
		perp2 *= _halfExtent;

		// Calculate corners
		Vec3 point = -normal * _plane.GetConstant();
		vertices[0] = point + perp1 + perp2;
		vertices[1] = point + perp1 - perp2;
		vertices[2] = point - perp1 - perp2;
		vertices[3] = point - perp1 + perp2;
	}

	// Cache the local bounds
	private void CalculateLocalBounds()
	{
		// Get the vertices of the plane
		Span<Vec3> vertices = stackalloc Vec3[4];
		GetVertices(vertices);

		// Encapsulate the vertices and a point mHalfExtent behind the plane
		_localBounds = new AABox();
		Vec3 normal = _plane.GetNormal();
		foreach (Vec3 v in vertices)
		{
			_localBounds.Encapsulate(v);
			_localBounds.Encapsulate(v - _halfExtent * normal);
		}
	}

	// Helper functions called by CollisionDispatch
	private static void sCollideConvexVsPlane(Shape inShape1, Shape inShape2, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
	{
		// Get the shapes
		JPH.Assert(inShape1.GetType() == EShapeType.Convex);
		JPH.Assert(inShape2.GetType() == EShapeType.Plane);
		ConvexShape shape1 = JPH.sStaticCast<ConvexShape>(inShape1);
		PlaneShape shape2 = JPH.sStaticCast<PlaneShape>(inShape2);

		// Transform the plane to the space of the convex shape
		Plane scaledPlane = shape2._plane.Scaled(scale2);
		Plane plane = scaledPlane.GetTransformed(centerOfMassTransform1.InversedRotationTranslation() * centerOfMassTransform2);
		Vec3 normal = plane.GetNormal();

		// Get support function
		ConvexShape.SupportBuffer shape1SupportBuffer = new();
		ConvexShape.Support shape1Support = shape1.GetSupportFunction(ConvexShape.ESupportMode.Default, ref shape1SupportBuffer, scale1);

		// Get the support point of the convex shape in the opposite direction of the plane normal
		Vec3 supportPoint = shape1Support.GetSupport(-normal);
		float signedDistance = plane.SignedDistance(supportPoint);
		float convexRadius = shape1Support.GetConvexRadius();
		float penetrationDepth = -signedDistance + convexRadius;
		if (penetrationDepth > -collideShapeSettings.mMaxSeparationDistance)
		{
			// Get contact point
			Vec3 point1 = centerOfMassTransform1 * (supportPoint - normal * convexRadius);
			Vec3 point2 = centerOfMassTransform1 * (supportPoint - normal * signedDistance);
			Vec3 penetrationAxisWorld = centerOfMassTransform1.Multiply3x3(-normal);

			// Create collision result
			CollideShapeResult result = new(point1, point2, penetrationAxisWorld, penetrationDepth, subShapeIDCreator1.GetID(), subShapeIDCreator2.GetID(), TransformedShape.sGetBodyID(collector.GetContext()));

			// Gather faces
			if (collideShapeSettings.mCollectFacesMode == ECollectFacesMode.CollectFaces)
			{
				// Get supporting face of shape 1
				shape1.GetSupportingFace(new SubShapeID(), normal, scale1, centerOfMassTransform1, ref result.mShape1Face);

				// Get supporting face of shape 2
				if (result.mShape1Face.Count != 0)
					sGetSupportingFace(shape1, centerOfMassTransform1.GetTranslation(), scaledPlane, centerOfMassTransform2, ref result.mShape2Face);
			}

			// Notify the collector
			collector.AddHit(result);
		}
	}

	// Helper functions called by CollisionDispatch
	private static void sCastConvexVsPlane(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Shape shape, Vec3Arg scale, ShapeFilter shapeFilter, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
	{
		// Get the shapes
		JPH.Assert(shapeCast.mShape.GetType() == EShapeType.Convex);
		JPH.Assert(shape.GetType() == EShapeType.Plane);
		ConvexShape convexShape = JPH.sStaticCast<ConvexShape>(shapeCast.mShape);
		PlaneShape planeShape = JPH.sStaticCast<PlaneShape>(shape);

		// Shape cast is provided relative to COM of inShape, so all we need to do is transform our plane with inScale
		Plane plane = planeShape._plane.Scaled(scale);
		Vec3 normal = plane.GetNormal();

		// Get support function
		ConvexShape.SupportBuffer shape1SupportBuffer = new();
		ConvexShape.Support shape1Support = convexShape.GetSupportFunction(ConvexShape.ESupportMode.Default, ref shape1SupportBuffer, shapeCast.mScale);

		// Get the support point of the convex shape in the opposite direction of the plane normal in our local space
		Vec3 normalInConvexShapeSpace = shapeCast.mCenterOfMassStart.Multiply3x3Transposed(normal);
		Vec3 supportPoint = shapeCast.mCenterOfMassStart * shape1Support.GetSupport(-normalInConvexShapeSpace);
		float signedDistance = plane.SignedDistance(supportPoint);
		float convexRadius = shape1Support.GetConvexRadius() + shapeCastSettings.mExtraConvexRadius;
		float penetrationDepth = -signedDistance + convexRadius;
		float dot = shapeCast.mDirection.Dot(normal);

		// Collision output
		Mat44 comHit;
		Vec3 point1, point2;
		float fraction;

		// Do we start in collision?
		if (penetrationDepth > 0.0f)
		{
			// Back face culling?
			if (shapeCastSettings.mBackFaceModeConvex == EBackFaceMode.IgnoreBackFaces && dot > 0.0f)
				return;

			// Shallower hit?
			if (penetrationDepth <= -collector.GetEarlyOutFraction())
				return;

			// We're hitting at fraction 0
			fraction = 0.0f;

			// Get contact point
			comHit = centerOfMassTransform2;
			point1 = centerOfMassTransform2 * (supportPoint - normal * convexRadius);
			point2 = centerOfMassTransform2 * (supportPoint - normal * signedDistance);
		}
		else if (dot < 0.0f) // Moving towards the plane?
		{
			// Calculate hit fraction
			fraction = penetrationDepth / dot;
			JPH.Assert(fraction >= 0.0f);

			// Further than early out fraction?
			if (fraction >= collector.GetEarlyOutFraction())
				return;

			// Get contact point
			comHit = centerOfMassTransform2.PostTranslated(fraction * shapeCast.mDirection);
			point1 = point2 = comHit * (supportPoint - normal * convexRadius);
		}
		else
		{
			// Moving away from the plane
			return;
		}

		// Create cast result
		Vec3 penetrationAxisWorld = comHit.Multiply3x3(-normal);
		bool backFacing = dot > 0.0f;
		ShapeCastResult result = new(fraction, point1, point2, penetrationAxisWorld, backFacing, subShapeIDCreator1.GetID(), subShapeIDCreator2.GetID(), TransformedShape.sGetBodyID(collector.GetContext()));

		// Gather faces
		if (shapeCastSettings.mCollectFacesMode == ECollectFacesMode.CollectFaces)
		{
			// Get supporting face of convex shape
			Mat44 shapeToWorld = comHit * shapeCast.mCenterOfMassStart;
			convexShape.GetSupportingFace(new SubShapeID(), normalInConvexShapeSpace, shapeCast.mScale, shapeToWorld, ref result.mShape1Face);

			// Get supporting face of plane
			if (result.mShape1Face.Count != 0)
				sGetSupportingFace(convexShape, shapeToWorld.GetTranslation(), plane, centerOfMassTransform2, ref result.mShape2Face);
		}

		// Notify the collector
		collector.AddHit(result);
	}

	private Plane _plane;
	private PhysicsMaterial? _material;
	private float _halfExtent;
	private AABox _localBounds = new();

	// Static helper functions private to this file
	private static void sPlaneGetOrthogonalBasis(Vec3Arg normal, out Vec3 perp1, out Vec3 perp2)
	{
		perp1 = normal.Cross(Vec3.sAxisY()).NormalizedOr(Vec3.sAxisX());
		perp2 = perp1.Cross(normal).Normalized();
		perp1 = normal.Cross(perp2);
	}

	// This is a version of GetSupportingFace that returns a face that is large enough to cover the shape we're colliding with but not as large as the regular GetSupportedFace to avoid numerical precision issues
	private static void sGetSupportingFace(ConvexShape shape, Vec3Arg shapeCOM, in Plane plane, Mat44Arg planeToWorld, ref StaticArray<Vec3, Storage_32<Vec3>> planeFace)
	{
		// Project COM of shape onto plane
		Plane worldPlane = plane.GetTransformed(planeToWorld);
		Vec3 center = worldPlane.ProjectPointOnPlane(shapeCOM);

		// Create orthogonal basis for the plane
		Vec3 normal = worldPlane.GetNormal();
		Vec3 perp1, perp2;
		sPlaneGetOrthogonalBasis(normal, out perp1, out perp2);

		// Base the size of the face on the bounding box of the shape, ensuring that it is large enough to cover the entire shape
		float size = shape.GetLocalBounds().GetSize().Length();
		perp1 *= size;
		perp2 *= size;

		// Emit the vertices
		planeFace.resize(4);
		planeFace[0] = center + perp1 + perp2;
		planeFace[1] = center + perp1 - perp2;
		planeFace[2] = center - perp1 - perp2;
		planeFace[3] = center - perp1 + perp2;
	}
}
