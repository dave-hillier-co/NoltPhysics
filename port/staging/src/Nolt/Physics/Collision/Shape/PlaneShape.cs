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
	public PlaneShapeSettings(in Plane inPlane, PhysicsMaterial? inMaterial = null, float inHalfExtent = cDefaultHalfExtent)
	{
		mPlane = inPlane;
		mMaterial = inMaterial;
		mHalfExtent = inHalfExtent;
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

	public PlaneShape(in Plane inPlane, PhysicsMaterial? inMaterial = null, float inHalfExtent = PlaneShapeSettings.cDefaultHalfExtent) : base(EShapeType.Plane, EShapeSubType.Plane)
	{
		mPlane = inPlane;
		mMaterial = inMaterial;
		mHalfExtent = inHalfExtent;
		CalculateLocalBounds();
	}

	public PlaneShape(PlaneShapeSettings inSettings, ref Result<Shape> outResult) : base(EShapeType.Plane, EShapeSubType.Plane, inSettings, outResult)
	{
		mPlane = inSettings.mPlane;
		mMaterial = inSettings.mMaterial;
		mHalfExtent = inSettings.mHalfExtent;

		if (!mPlane.GetNormal().IsNormalized())
		{
			outResult.SetError("Plane normal needs to be normalized!");
			return;
		}

		CalculateLocalBounds();

		outResult.Set(this);
	}

	/// <summary>
	/// Get the plane
	/// </summary>
	public ref readonly Plane GetPlane()
	{
		return ref mPlane;
	}

	/// <summary>
	/// Get the half-extent of the bounding box of the plane
	/// </summary>
	public float GetHalfExtent()
	{
		return mHalfExtent;
	}

	// See Shape::MustBeStatic
	public override bool MustBeStatic()
	{
		return true;
	}

	// See Shape::GetLocalBounds
	public override AABox GetLocalBounds()
	{
		return mLocalBounds;
	}

	// See Shape::GetSubShapeIDBitsRecursive
	public override uint GetSubShapeIDBitsRecursive()
	{
		return 0;
	}

	// See Shape::GetInnerRadius
	public override float GetInnerRadius()
	{
		return 0.0f;
	}

	// See Shape::GetMassProperties
	public override MassProperties GetMassProperties()
	{
		// Object should always be static, return default mass properties
		return new MassProperties();
	}

	// See Shape::GetMaterial
	public override PhysicsMaterial? GetMaterial(in SubShapeID inSubShapeID)
	{
		JPH.Assert(inSubShapeID.IsEmpty(), "Invalid subshape ID");
		return GetMaterial();
	}

	// See Shape::GetSurfaceNormal
	public override Vec3 GetSurfaceNormal(in SubShapeID inSubShapeID, Vec3Arg inLocalSurfacePosition)
	{
		JPH.Assert(inSubShapeID.IsEmpty(), "Invalid subshape ID");
		return mPlane.GetNormal();
	}

	// See Shape::GetSupportingFace
	public override void GetSupportingFace(in SubShapeID inSubShapeID, Vec3Arg inDirection, Vec3Arg inScale, Mat44Arg inCenterOfMassTransform, ref SupportingFace outVertices)
	{
		// Get the vertices of the plane
		Span<Vec3> vertices = stackalloc Vec3[4];
		GetVertices(vertices);

		// Reverse if scale is inside out
		if (ScaleHelpers.IsInsideOut(inScale))
		{
			(vertices[0], vertices[3]) = (vertices[3], vertices[0]);
			(vertices[1], vertices[2]) = (vertices[2], vertices[1]);
		}

		// Transform them to world space
		outVertices.Clear();
		Mat44 com = inCenterOfMassTransform.PreScaled(inScale);
		foreach (Vec3 v in vertices)
			outVertices.Add(com * v);
	}

#if JPH_DEBUG_RENDERER
	// See Shape::Draw
	public override void Draw(DebugRenderer inRenderer, RMat44Arg inCenterOfMassTransform, Vec3Arg inScale, ColorArg inColor, bool inUseMaterialColors, bool inDrawWireframe)
	{
		// Get the vertices of the plane
		Span<Vec3> local_vertices = stackalloc Vec3[4];
		GetVertices(local_vertices);

		// Reverse if scale is inside out
		if (ScaleHelpers.IsInsideOut(inScale))
		{
			(local_vertices[0], local_vertices[3]) = (local_vertices[3], local_vertices[0]);
			(local_vertices[1], local_vertices[2]) = (local_vertices[2], local_vertices[1]);
		}

		// Transform them to world space
		RMat44 com = inCenterOfMassTransform.PreScaled(inScale);
		Span<RVec3> vertices = stackalloc RVec3[4];
		for (uint i = 0; i < 4; ++i)
			vertices[(int)i] = com * local_vertices[(int)i];

		// Determine the color
		Color color = inUseMaterialColors ? GetMaterial(new SubShapeID()).GetDebugColor() : inColor;

		// Draw the plane
		if (inDrawWireframe)
		{
			inRenderer.DrawWireTriangle(vertices[0], vertices[1], vertices[2], color);
			inRenderer.DrawWireTriangle(vertices[0], vertices[2], vertices[3], color);
		}
		else
		{
			inRenderer.DrawTriangle(vertices[0], vertices[1], vertices[2], color, DebugRenderer.ECastShadow.On);
			inRenderer.DrawTriangle(vertices[0], vertices[2], vertices[3], color, DebugRenderer.ECastShadow.On);
		}
	}
#endif // JPH_DEBUG_RENDERER

	// See Shape::CastRay
	public override bool CastRay(in RayCast inRay, in SubShapeIDCreator inSubShapeIDCreator, ref RayCastResult ioHit)
	{
		// Test starting inside of negative half space
		float distance = mPlane.SignedDistance(inRay.mOrigin);
		if (distance <= 0.0f)
		{
			ioHit.mFraction = 0.0f;
			ioHit.mSubShapeID2 = inSubShapeIDCreator.GetID();
			return true;
		}

		// Test ray parallel to plane
		float dot = inRay.mDirection.Dot(mPlane.GetNormal());
		if (dot == 0.0f)
			return false;

		// Calculate hit fraction
		float fraction = -distance / dot;
		if (fraction >= 0.0f && fraction < ioHit.mFraction)
		{
			ioHit.mFraction = fraction;
			ioHit.mSubShapeID2 = inSubShapeIDCreator.GetID();
			return true;
		}

		return false;
	}

	public override void CastRay(in RayCast inRay, in RayCastSettings inRayCastSettings, in SubShapeIDCreator inSubShapeIDCreator, ref CastRayCollector ioCollector, ShapeFilter inShapeFilter = null)
	{
		// PORT-TODO(other): default argument ShapeFilter { } has no C# constant form
		// Test shape filter
		if (!inShapeFilter.ShouldCollide(this, inSubShapeIDCreator.GetID()))
			return;

		// Inside solid half space?
		float distance = mPlane.SignedDistance(inRay.mOrigin);
		if (inRayCastSettings.mTreatConvexAsSolid
			&& distance <= 0.0f // Inside plane
			&& ioCollector.GetEarlyOutFraction() > 0.0f) // Willing to accept hits at fraction 0
		{
			// Hit at fraction 0
			RayCastResult hit = new RayCastResult();
			hit.mBodyID = TransformedShape.sGetBodyID(ioCollector.GetContext());
			hit.mFraction = 0.0f;
			hit.mSubShapeID2 = inSubShapeIDCreator.GetID();
			ioCollector.AddHit(hit);
		}

		float dot = inRay.mDirection.Dot(mPlane.GetNormal());
		if (dot != 0.0f // Parallel ray will not hit plane
			&& (inRayCastSettings.mBackFaceModeConvex == EBackFaceMode.CollideWithBackFaces || dot < 0.0f)) // Back face culling
		{
			// Calculate hit with plane
			float fraction = -distance / dot;
			if (fraction >= 0.0f && fraction < ioCollector.GetEarlyOutFraction())
			{
				RayCastResult hit = new RayCastResult();
				hit.mBodyID = TransformedShape.sGetBodyID(ioCollector.GetContext());
				hit.mFraction = fraction;
				hit.mSubShapeID2 = inSubShapeIDCreator.GetID();
				ioCollector.AddHit(hit);
			}
		}
	}

	// See: Shape::CollidePoint
	public override void CollidePoint(Vec3Arg inPoint, in SubShapeIDCreator inSubShapeIDCreator, ref CollidePointCollector ioCollector, ShapeFilter inShapeFilter = null)
	{
		// PORT-TODO(other): default argument ShapeFilter { } has no C# constant form
		// Test shape filter
		if (!inShapeFilter.ShouldCollide(this, inSubShapeIDCreator.GetID()))
			return;

		// Check if the point is inside the plane
		if (mPlane.SignedDistance(inPoint) < 0.0f)
			ioCollector.AddHit(new CollidePointResult(TransformedShape.sGetBodyID(ioCollector.GetContext()), inSubShapeIDCreator.GetID()));
	}

	// See: Shape::CollideSoftBodyVertices
	public override void CollideSoftBodyVertices(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale, in CollideSoftBodyVertexIterator inVertices, uint inNumVertices, int inCollidingShapeIndex)
	{
		// Convert plane to world space
		Plane plane = mPlane.Scaled(inScale).GetTransformed(inCenterOfMassTransform);

		for (CollideSoftBodyVertexIterator v = inVertices, sbv_end = inVertices + inNumVertices; v != sbv_end; ++v)
			if (v.GetInvMass() > 0.0f)
			{
				// Calculate penetration
				float penetration = -plane.SignedDistance(v.GetPosition());
				if (v.UpdatePenetration(penetration))
					v.SetCollision(plane, inCollidingShapeIndex);
			}
	}

	// See Shape::GetTrianglesStart
	public override void GetTrianglesStart(ref GetTrianglesContext ioContext, in AABox inBox, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale)
	{
		// static_assert(sizeof(PSGetTrianglesContext) <= sizeof(GetTrianglesContext), "GetTrianglesContext too small");
		// PORT-TODO(memory): alignment check on the address of ioContext has no C# form
		// JPH.Assert(IsAligned(&ioContext, alignof(PSGetTrianglesContext)));

		// PORT-TODO(cast): reinterpret of the GetTrianglesContext storage as PSGetTrianglesContext
		ref PSGetTrianglesContext context = ref Unsafe.Unbox<PSGetTrianglesContext>(ioContext.mData);
		// PORT-TODO(memory): placement new of PSGetTrianglesContext over ioContext
		context = new PSGetTrianglesContext();

		// Get the vertices of the plane
		Span<Vec3> vertices = stackalloc Vec3[4];
		GetVertices(vertices);

		// Reverse if scale is inside out
		if (ScaleHelpers.IsInsideOut(inScale))
		{
			(vertices[0], vertices[3]) = (vertices[3], vertices[0]);
			(vertices[1], vertices[2]) = (vertices[2], vertices[1]);
		}

		// Transform them to world space
		Mat44 com = Mat44.sRotationTranslation(inRotation, inPositionCOM).PreScaled(inScale);
		for (uint i = 0; i < 4; ++i)
			(com * vertices[(int)i]).StoreFloat3(context.mVertices[(int)i]);
	}

	// See Shape::GetTrianglesNext
	// PORT-TODO(type): outMaterials is a nullable pointer to an array of materials; the null test below uses IsEmpty
	public override int GetTrianglesNext(ref GetTrianglesContext ioContext, int inMaxTrianglesRequested, Span<Float3> outTriangleVertices, Span<PhysicsMaterial> outMaterials = default)
	{
		// static_assert(cGetTrianglesMinTrianglesRequested >= 2, "cGetTrianglesMinTrianglesRequested is too small");
		JPH.Assert(inMaxTrianglesRequested >= cGetTrianglesMinTrianglesRequested);

		// Check if we're done
		// PORT-TODO(cast): C-style reinterpret of GetTrianglesContext as PSGetTrianglesContext
		ref PSGetTrianglesContext context = ref Unsafe.Unbox<PSGetTrianglesContext>(ioContext.mData);
		if (context.mDone)
			return 0;
		context.mDone = true;

		// 1st triangle
		outTriangleVertices[0] = context.mVertices[0];
		outTriangleVertices[1] = context.mVertices[1];
		outTriangleVertices[2] = context.mVertices[2];

		// 2nd triangle
		outTriangleVertices[3] = context.mVertices[0];
		outTriangleVertices[4] = context.mVertices[2];
		outTriangleVertices[5] = context.mVertices[3];

		if (!outMaterials.IsEmpty)
		{
			// Get material
			PhysicsMaterial? material = GetMaterial(new SubShapeID());
			outMaterials[0] = material;
			outMaterials[1] = material;
		}

		return 2;
	}

	// See Shape::GetSubmergedVolume
	public override void GetSubmergedVolume(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale, in Plane inSurface, out float outTotalVolume, out float outSubmergedVolume, out Vec3 outCenterOfBuoyancy
#if JPH_DEBUG_RENDERER
		, RVec3Arg inBaseOffset
#endif
		)
	{
		outTotalVolume = default;
		outSubmergedVolume = default;
		outCenterOfBuoyancy = default;
		JPH.Assert(false, "Not supported");
	}

	// See Shape
	public override void SaveBinaryState(StreamOut inStream)
	{
		base.SaveBinaryState(inStream);

		inStream.Write(mPlane);
		inStream.Write(mHalfExtent);
	}

	public override void SaveMaterialState(out PhysicsMaterialList outMaterials)
	{
		outMaterials = [mMaterial];
	}

	public override void RestoreMaterialState(ReadOnlySpan<PhysicsMaterialRefC> inMaterials)
	{
		JPH.Assert(inMaterials.Length == 1);
		mMaterial = inMaterials[0];
	}

	// See Shape::GetStats
	public override Stats GetStats()
	{
		// PORT-TODO(memory): sizeof(*this) of a class has no C# form
		return new Stats(Unsafe.SizeOf<PlaneShape>(), 0);
	}

	// See Shape::GetVolume
	public override float GetVolume()
	{
		return 0;
	}

	/// <summary>
	/// Material of the shape
	/// </summary>
	public void SetMaterial(PhysicsMaterial? inMaterial)
	{
		mMaterial = inMaterial;
	}

	public PhysicsMaterial? GetMaterial()
	{
		return mMaterial != null ? mMaterial : PhysicsMaterial.sDefault;
	}

	// Register shape functions with the registry
	public static void sRegister()
	{
		ref ShapeFunctions f = ref ShapeFunctions.sGet(EShapeSubType.Plane);
		f.mConstruct = () => new PlaneShape();
		f.mColor = Color.sDarkRed;

		foreach (EShapeSubType s in sConvexSubShapeTypes)
		{
			CollisionDispatch.sRegisterCollideShape(s, EShapeSubType.Plane, sCollideConvexVsPlane);
			CollisionDispatch.sRegisterCastShape(s, EShapeSubType.Plane, sCastConvexVsPlane);

			CollisionDispatch.sRegisterCastShape(EShapeSubType.Plane, s, CollisionDispatch.sReversedCastShape);
			CollisionDispatch.sRegisterCollideShape(EShapeSubType.Plane, s, CollisionDispatch.sReversedCollideShape);
		}
	}

	// See: Shape::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn inStream)
	{
		base.RestoreBinaryState(inStream);

		inStream.Read(mPlane);
		inStream.Read(mHalfExtent);

		CalculateLocalBounds();
	}

	// Context class for GetTrianglesStart/Next
	private struct PSGetTrianglesContext
	{
		[System.Runtime.CompilerServices.InlineArray(4)]
		public struct mVertices_Array
		{
			private Float3 mElement0;
		}

		public mVertices_Array mVertices;
		public bool mDone = false;

		public PSGetTrianglesContext()
		{
		}
	}

	// Get 4 vertices that form the plane
	private void GetVertices(Span<Vec3> outVertices)
	{
		// Create orthogonal basis
		Vec3 normal = mPlane.GetNormal();
		Vec3 perp1, perp2;
		sPlaneGetOrthogonalBasis(normal, out perp1, out perp2);

		// Scale basis
		perp1 *= mHalfExtent;
		perp2 *= mHalfExtent;

		// Calculate corners
		Vec3 point = -normal * mPlane.GetConstant();
		outVertices[0] = point + perp1 + perp2;
		outVertices[1] = point + perp1 - perp2;
		outVertices[2] = point - perp1 - perp2;
		outVertices[3] = point - perp1 + perp2;
	}

	// Cache the local bounds
	private void CalculateLocalBounds()
	{
		// Get the vertices of the plane
		Span<Vec3> vertices = stackalloc Vec3[4];
		GetVertices(vertices);

		// Encapsulate the vertices and a point mHalfExtent behind the plane
		mLocalBounds = new AABox();
		Vec3 normal = mPlane.GetNormal();
		foreach (Vec3 v in vertices)
		{
			mLocalBounds.Encapsulate(v);
			mLocalBounds.Encapsulate(v - mHalfExtent * normal);
		}
	}

	// Helper functions called by CollisionDispatch
	private static void sCollideConvexVsPlane(Shape inShape1, Shape inShape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, in CollideShapeSettings inCollideShapeSettings, ref CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
		// Get the shapes
		JPH.Assert(inShape1.GetType() == EShapeType.Convex);
		JPH.Assert(inShape2.GetType() == EShapeType.Plane);
		ConvexShape shape1 = (ConvexShape)inShape1;
		PlaneShape shape2 = (PlaneShape)inShape2;

		// Transform the plane to the space of the convex shape
		Plane scaled_plane = shape2.mPlane.Scaled(inScale2);
		Plane plane = scaled_plane.GetTransformed(inCenterOfMassTransform1.InversedRotationTranslation() * inCenterOfMassTransform2);
		Vec3 normal = plane.GetNormal();

		// Get support function
		ConvexShape.SupportBuffer shape1_support_buffer = new ConvexShape.SupportBuffer();
		ConvexShape.Support shape1_support = shape1.GetSupportFunction(ConvexShape.ESupportMode.Default, shape1_support_buffer, inScale1);

		// Get the support point of the convex shape in the opposite direction of the plane normal
		Vec3 support_point = shape1_support.GetSupport(-normal);
		float signed_distance = plane.SignedDistance(support_point);
		float convex_radius = shape1_support.GetConvexRadius();
		float penetration_depth = -signed_distance + convex_radius;
		if (penetration_depth > -inCollideShapeSettings.mMaxSeparationDistance)
		{
			// Get contact point
			Vec3 point1 = inCenterOfMassTransform1 * (support_point - normal * convex_radius);
			Vec3 point2 = inCenterOfMassTransform1 * (support_point - normal * signed_distance);
			Vec3 penetration_axis_world = inCenterOfMassTransform1.Multiply3x3(-normal);

			// Create collision result
			CollideShapeResult result = new CollideShapeResult(point1, point2, penetration_axis_world, penetration_depth, inSubShapeIDCreator1.GetID(), inSubShapeIDCreator2.GetID(), TransformedShape.sGetBodyID(ioCollector.GetContext()));

			// Gather faces
			if (inCollideShapeSettings.mCollectFacesMode == ECollectFacesMode.CollectFaces)
			{
				// Get supporting face of shape 1
				shape1.GetSupportingFace(new SubShapeID(), normal, inScale1, inCenterOfMassTransform1, result.mShape1Face);

				// Get supporting face of shape 2
				if (result.mShape1Face.Count != 0)
					sGetSupportingFace(shape1, inCenterOfMassTransform1.GetTranslation(), scaled_plane, inCenterOfMassTransform2, ref result.mShape2Face);
			}

			// Notify the collector
			ioCollector.AddHit(result);
		}
	}

	// Helper functions called by CollisionDispatch
	private static void sCastConvexVsPlane(in ShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, Shape inShape, Vec3Arg inScale, ShapeFilter inShapeFilter, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, ref CastShapeCollector ioCollector)
	{
		// Get the shapes
		JPH.Assert(inShapeCast.mShape.GetType() == EShapeType.Convex);
		JPH.Assert(inShape.GetType() == EShapeType.Plane);
		ConvexShape convex_shape = (ConvexShape)inShapeCast.mShape;
		PlaneShape plane_shape = (PlaneShape)inShape;

		// Shape cast is provided relative to COM of inShape, so all we need to do is transform our plane with inScale
		Plane plane = plane_shape.mPlane.Scaled(inScale);
		Vec3 normal = plane.GetNormal();

		// Get support function
		ConvexShape.SupportBuffer shape1_support_buffer = new ConvexShape.SupportBuffer();
		ConvexShape.Support shape1_support = convex_shape.GetSupportFunction(ConvexShape.ESupportMode.Default, shape1_support_buffer, inShapeCast.mScale);

		// Get the support point of the convex shape in the opposite direction of the plane normal in our local space
		Vec3 normal_in_convex_shape_space = inShapeCast.mCenterOfMassStart.Multiply3x3Transposed(normal);
		Vec3 support_point = inShapeCast.mCenterOfMassStart * shape1_support.GetSupport(-normal_in_convex_shape_space);
		float signed_distance = plane.SignedDistance(support_point);
		float convex_radius = shape1_support.GetConvexRadius() + inShapeCastSettings.mExtraConvexRadius;
		float penetration_depth = -signed_distance + convex_radius;
		float dot = inShapeCast.mDirection.Dot(normal);

		// Collision output
		Mat44 com_hit;
		Vec3 point1, point2;
		float fraction;

		// Do we start in collision?
		if (penetration_depth > 0.0f)
		{
			// Back face culling?
			if (inShapeCastSettings.mBackFaceModeConvex == EBackFaceMode.IgnoreBackFaces && dot > 0.0f)
				return;

			// Shallower hit?
			if (penetration_depth <= -ioCollector.GetEarlyOutFraction())
				return;

			// We're hitting at fraction 0
			fraction = 0.0f;

			// Get contact point
			com_hit = inCenterOfMassTransform2;
			point1 = inCenterOfMassTransform2 * (support_point - normal * convex_radius);
			point2 = inCenterOfMassTransform2 * (support_point - normal * signed_distance);
		}
		else if (dot < 0.0f) // Moving towards the plane?
		{
			// Calculate hit fraction
			fraction = penetration_depth / dot;
			JPH.Assert(fraction >= 0.0f);

			// Further than early out fraction?
			if (fraction >= ioCollector.GetEarlyOutFraction())
				return;

			// Get contact point
			com_hit = inCenterOfMassTransform2.PostTranslated(fraction * inShapeCast.mDirection);
			point1 = point2 = com_hit * (support_point - normal * convex_radius);
		}
		else
		{
			// Moving away from the plane
			return;
		}

		// Create cast result
		Vec3 penetration_axis_world = com_hit.Multiply3x3(-normal);
		bool back_facing = dot > 0.0f;
		ShapeCastResult result = new ShapeCastResult(fraction, point1, point2, penetration_axis_world, back_facing, inSubShapeIDCreator1.GetID(), inSubShapeIDCreator2.GetID(), TransformedShape.sGetBodyID(ioCollector.GetContext()));

		// Gather faces
		if (inShapeCastSettings.mCollectFacesMode == ECollectFacesMode.CollectFaces)
		{
			// Get supporting face of convex shape
			Mat44 shape_to_world = com_hit * inShapeCast.mCenterOfMassStart;
			convex_shape.GetSupportingFace(new SubShapeID(), normal_in_convex_shape_space, inShapeCast.mScale, shape_to_world, result.mShape1Face);

			// Get supporting face of plane
			if (result.mShape1Face.Count != 0)
				sGetSupportingFace(convex_shape, shape_to_world.GetTranslation(), plane, inCenterOfMassTransform2, ref result.mShape2Face);
		}

		// Notify the collector
		ioCollector.AddHit(result);
	}

	// Static helper functions private to this file
	private static void sPlaneGetOrthogonalBasis(Vec3Arg inNormal, out Vec3 outPerp1, out Vec3 outPerp2)
	{
		outPerp1 = inNormal.Cross(Vec3.sAxisY()).NormalizedOr(Vec3.sAxisX());
		outPerp2 = outPerp1.Cross(inNormal).Normalized();
		outPerp1 = inNormal.Cross(outPerp2);
	}

	// This is a version of GetSupportingFace that returns a face that is large enough to cover the shape we're colliding with but not as large as the regular GetSupportedFace to avoid numerical precision issues
	private static void sGetSupportingFace(ConvexShape inShape, Vec3Arg inShapeCOM, in Plane inPlane, Mat44Arg inPlaneToWorld, ref ConvexShape.SupportingFace outPlaneFace)
	{
		// Project COM of shape onto plane
		Plane world_plane = inPlane.GetTransformed(inPlaneToWorld);
		Vec3 center = world_plane.ProjectPointOnPlane(inShapeCOM);

		// Create orthogonal basis for the plane
		Vec3 normal = world_plane.GetNormal();
		Vec3 perp1, perp2;
		sPlaneGetOrthogonalBasis(normal, out perp1, out perp2);

		// Base the size of the face on the bounding box of the shape, ensuring that it is large enough to cover the entire shape
		float size = inShape.GetLocalBounds().GetSize().Length();
		perp1 *= size;
		perp2 *= size;

		// Emit the vertices
		outPlaneFace.resize(4);
		outPlaneFace[0] = center + perp1 + perp2;
		outPlaneFace[1] = center + perp1 - perp2;
		outPlaneFace[2] = center - perp1 - perp2;
		outPlaneFace[3] = center - perp1 + perp2;
	}
}
