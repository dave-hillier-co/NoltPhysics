// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Class that constructs a SphereShape
/// </summary>
public sealed class SphereShapeSettings : ConvexShapeSettings
{
	// JPH_DECLARE_SERIALIZABLE_VIRTUAL(JPH_EXPORT, SphereShapeSettings): the type needs an accessible parameterless constructor for creation by type

	/// <summary>
	/// Default constructor for deserialization
	/// </summary>
	public SphereShapeSettings() { }

	/// <summary>
	/// Create a sphere with radius inRadius
	/// </summary>
	public SphereShapeSettings(float inRadius, PhysicsMaterial? inMaterial = null) : base(inMaterial)
	{
		mRadius = inRadius;
	}

	// See: ShapeSettings
	public override Result<Shape> Create()
	{
		if (mCachedResult.IsEmpty())
		{
			Shape shape = new SphereShape(this, ref mCachedResult);
		}
		return mCachedResult;
	}

	[Serialize(0)]
	public float mRadius = 0.0f;
}

/// <summary>
/// A sphere, centered around the origin.
/// Note that it is implemented as a point with convex radius.
/// </summary>
public sealed class SphereShape : ConvexShape
{
	/// <summary>
	/// Constructor
	/// </summary>
	public SphereShape() : base(EShapeSubType.Sphere) { }

	public SphereShape(SphereShapeSettings inSettings, ref Result<Shape> outResult) : base(EShapeSubType.Sphere, inSettings, outResult)
	{
		mRadius = inSettings.mRadius;

		if (inSettings.mRadius <= 0.0f)
		{
			outResult.SetError("Invalid radius");
			return;
		}

		outResult.Set(this);
	}

	/// <summary>
	/// Create a sphere with radius inRadius
	/// </summary>
	public SphereShape(float inRadius, PhysicsMaterial? inMaterial = null) : base(EShapeSubType.Sphere, inMaterial)
	{
		mRadius = inRadius;
		JPH.Assert(inRadius > 0.0f);
	}

	/// <summary>
	/// Radius of the sphere
	/// </summary>
	public float GetRadius() { return mRadius; }

	// See Shape::GetLocalBounds
	public override AABox GetLocalBounds()
	{
		Vec3 half_extent = Vec3.sReplicate(mRadius);
		return new AABox(-half_extent, half_extent);
	}

	// See Shape::GetWorldSpaceBounds
	public override AABox GetWorldSpaceBounds(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale)
	{
		float scaled_radius = GetScaledRadius(inScale);
		Vec3 half_extent = Vec3.sReplicate(scaled_radius);
		AABox bounds = new AABox(-half_extent, half_extent);
		bounds.Translate(inCenterOfMassTransform.GetTranslation());
		return bounds;
	}
	// using Shape::GetWorldSpaceBounds;

	// See Shape::GetInnerRadius
	public override float GetInnerRadius() { return mRadius; }

	// See Shape::GetMassProperties
	public override MassProperties GetMassProperties()
	{
		MassProperties p = new MassProperties();

		// Calculate mass
		float r2 = mRadius * mRadius;
		p.mMass = (4.0f / 3.0f * JPH_PI) * mRadius * r2 * GetDensity();

		// Calculate inertia
		float inertia = (2.0f / 5.0f) * p.mMass * r2;
		p.mInertia = Mat44.sScale(inertia);

		return p;
	}

	// See Shape::GetSurfaceNormal
	public override Vec3 GetSurfaceNormal(in SubShapeID inSubShapeID, Vec3Arg inLocalSurfacePosition)
	{
		JPH.Assert(inSubShapeID.IsEmpty(), "Invalid subshape ID");

		float len = inLocalSurfacePosition.Length();
		return len != 0.0f ? inLocalSurfacePosition / len : Vec3.sAxisY();
	}

	// See Shape::GetSupportingFace
	public override void GetSupportingFace(in SubShapeID inSubShapeID, Vec3Arg inDirection, Vec3Arg inScale, Mat44Arg inCenterOfMassTransform, out SupportingFace outVertices)
	{
		outVertices = default;
		/* Hit is always a single point, no point in returning anything */
	}

	// See ConvexShape::GetSupportFunction
	public override Support GetSupportFunction(ESupportMode inMode, ref SupportBuffer inBuffer, Vec3Arg inScale)
	{
		float scaled_radius = GetScaledRadius(inScale);

		switch (inMode)
		{
		case ESupportMode.IncludeConvexRadius:
			// PORT-TODO(memory): placement new constructs the support object in inBuffer
			return new SphereWithConvex(scaled_radius);

		case ESupportMode.ExcludeConvexRadius:
		case ESupportMode.Default:
			// PORT-TODO(memory): placement new constructs the support object in inBuffer
			return new SphereNoConvex(scaled_radius);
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
		float scaled_radius = GetScaledRadius(inScale);
		outTotalVolume = (4.0f / 3.0f * JPH_PI) * Cubed(scaled_radius);

		float distance_to_surface = inSurface.SignedDistance(inCenterOfMassTransform.GetTranslation());
		if (distance_to_surface >= scaled_radius)
		{
			// Above surface
			outSubmergedVolume = 0.0f;
			outCenterOfBuoyancy = Vec3.sZero();
		}
		else if (distance_to_surface <= -scaled_radius)
		{
			// Under surface
			outSubmergedVolume = outTotalVolume;
			outCenterOfBuoyancy = inCenterOfMassTransform.GetTranslation();
		}
		else
		{
			// Intersecting surface

			// Calculate submerged volume, see: https://en.wikipedia.org/wiki/Spherical_cap
			float h = scaled_radius - distance_to_surface;
			outSubmergedVolume = (JPH_PI / 3.0f) * Square(h) * (3.0f * scaled_radius - h);

			// Calculate center of buoyancy, see: http://mathworld.wolfram.com/SphericalCap.html (eq 10)
			float z = (3.0f / 4.0f) * Square(2.0f * scaled_radius - h) / (3.0f * scaled_radius - h);
			outCenterOfBuoyancy = inCenterOfMassTransform.GetTranslation() - z * inSurface.GetNormal(); // Negative normal since we want the portion under the water

#if JPH_DEBUG_RENDERER
			// Draw intersection between sphere and water plane
			if (sDrawSubmergedVolumes)
			{
				Vec3 circle_center = inCenterOfMassTransform.GetTranslation() - distance_to_surface * inSurface.GetNormal();
				float circle_radius = Sqrt(Square(scaled_radius) - Square(distance_to_surface));
				DebugRenderer.sInstance.DrawPie(inBaseOffset + circle_center, circle_radius, inSurface.GetNormal(), inSurface.GetNormal().GetNormalizedPerpendicular(), -JPH_PI, JPH_PI, Color.sGreen, DebugRenderer.ECastShadow.Off);
			}
#endif // JPH_DEBUG_RENDERER
		}

#if JPH_DEBUG_RENDERER
		// Draw center of buoyancy
		if (sDrawSubmergedVolumes)
			DebugRenderer.sInstance.DrawWireSphere(inBaseOffset + outCenterOfBuoyancy, 0.05f, Color.sRed, 1);
#endif // JPH_DEBUG_RENDERER
	}

#if JPH_DEBUG_RENDERER
	// See Shape::Draw
	public override void Draw(DebugRenderer inRenderer, RMat44Arg inCenterOfMassTransform, Vec3Arg inScale, ColorArg inColor, bool inUseMaterialColors, bool inDrawWireframe)
	{
		DebugRenderer.EDrawMode draw_mode = inDrawWireframe ? DebugRenderer.EDrawMode.Wireframe : DebugRenderer.EDrawMode.Solid;
		inRenderer.DrawUnitSphere(inCenterOfMassTransform * Mat44.sScale(mRadius * inScale.Abs().GetX()), inUseMaterialColors ? GetMaterial().GetDebugColor() : inColor, DebugRenderer.ECastShadow.On, draw_mode);
	}
#endif // JPH_DEBUG_RENDERER

	// See Shape::CastRay
	public override bool CastRay(in RayCast inRay, in SubShapeIDCreator inSubShapeIDCreator, ref RayCastResult ioHit)
	{
		float fraction = RaySphere(inRay.mOrigin, inRay.mDirection, Vec3.sZero(), mRadius);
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
		// PORT-TODO(other): the source default { } constructs a ShapeFilter; a C# default must be a constant, so the null default is not the source default
		// Test shape filter
		if (!inShapeFilter.ShouldCollide(this, inSubShapeIDCreator.GetID()))
			return;

		float min_fraction, max_fraction;
		int num_results = RaySphere(inRay.mOrigin, inRay.mDirection, Vec3.sZero(), mRadius, min_fraction, max_fraction);
		if (num_results > 0 // Ray should intersect
			&& max_fraction >= 0.0f // End of ray should be inside sphere
			&& min_fraction < ioCollector.GetEarlyOutFraction()) // Start of ray should be before early out fraction
		{
			// Better hit than the current hit
			RayCastResult hit = new RayCastResult();
			hit.mBodyID = TransformedShape.sGetBodyID(ioCollector.GetContext());
			hit.mSubShapeID2 = inSubShapeIDCreator.GetID();

			// Check front side hit
			if (inRayCastSettings.mTreatConvexAsSolid || min_fraction > 0.0f)
			{
				hit.mFraction = (0.0f < min_fraction ? min_fraction : 0.0f);
				ioCollector.AddHit(hit);
			}

			// Check back side hit
			if (inRayCastSettings.mBackFaceModeConvex == EBackFaceMode.CollideWithBackFaces
				&& num_results > 1 // Ray should have 2 intersections
				&& max_fraction < ioCollector.GetEarlyOutFraction()) // End of ray should be before early out fraction
			{
				hit.mFraction = max_fraction;
				ioCollector.AddHit(hit);
			}
		}
	}

	// See: Shape::CollidePoint
	public override void CollidePoint(Vec3Arg inPoint, in SubShapeIDCreator inSubShapeIDCreator, CollidePointCollector ioCollector, ShapeFilter inShapeFilter = null)
	{
		// PORT-TODO(other): the source default { } constructs a ShapeFilter; a C# default must be a constant, so the null default is not the source default
		// Test shape filter
		if (!inShapeFilter.ShouldCollide(this, inSubShapeIDCreator.GetID()))
			return;

		if (inPoint.LengthSq() <= Square(mRadius))
			ioCollector.AddHit(new CollidePointResult(TransformedShape.sGetBodyID(ioCollector.GetContext()), inSubShapeIDCreator.GetID()));
	}

	// See: Shape::CollideSoftBodyVertices
	public override void CollideSoftBodyVertices(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale, in CollideSoftBodyVertexIterator inVertices, uint inNumVertices, int inCollidingShapeIndex)
	{
		Vec3 center = inCenterOfMassTransform.GetTranslation();
		float radius = GetScaledRadius(inScale);

		for (CollideSoftBodyVertexIterator v = inVertices, sbv_end = inVertices + inNumVertices; v != sbv_end; ++v)
			if (v.GetInvMass() > 0.0f)
			{
				// Calculate penetration
				Vec3 delta = v.GetPosition() - center;
				float distance = delta.Length();
				float penetration = radius - distance;
				if (v.UpdatePenetration(penetration))
				{
					// Calculate contact point and normal
					Vec3 normal = distance > 0.0f ? delta / distance : Vec3.sAxisY();
					Vec3 point = center + radius * normal;

					// Store collision
					v.SetCollision(Plane.sFromPointAndNormal(point, normal), inCollidingShapeIndex);
				}
			}
	}

	// See Shape::GetTrianglesStart
	public override void GetTrianglesStart(ref GetTrianglesContext ioContext, in AABox inBox, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale)
	{
		float scaled_radius = GetScaledRadius(inScale);
		// PORT-TODO(memory): placement new constructs the context in place over ioContext
		ioContext.mData = new GetTrianglesContextVertexList(inPositionCOM, inRotation, Vec3.sOne(), Mat44.sScale(scaled_radius), CollectionsMarshal.AsSpan(sUnitSphereTriangles), GetMaterial());
	}

	// See Shape::GetTrianglesNext
	// PORT-TODO(type): outMaterials is an optional pointer to several elements with no count; a span cannot be null, so the nullable default is unresolved
	public override int GetTrianglesNext(ref GetTrianglesContext ioContext, int inMaxTrianglesRequested, Span<Float3> outTriangleVertices, PhysicsMaterial[]? outMaterials = null)
	{
		// PORT-TODO(cast): C-style reference cast from GetTrianglesContext to GetTrianglesContextVertexList is reinterpret_cast on a struct reference
		return Unsafe.Unbox<GetTrianglesContextVertexList>(ioContext.mData).GetTrianglesNext(inMaxTrianglesRequested, outTriangleVertices, outMaterials);
	}

	// See Shape
	public override void SaveBinaryState(StreamOut inStream)
	{
		base.SaveBinaryState(inStream);

		inStream.Write(mRadius);
	}

	// See Shape::GetStats
	public override Stats GetStats() { return new Stats(Unsafe.SizeOf<SphereShape>(), 0); }

	// See Shape::GetVolume
	public override float GetVolume() { return 4.0f / 3.0f * JPH_PI * Cubed(mRadius); }

	// See Shape::IsValidScale
	public override bool IsValidScale(Vec3Arg inScale)
	{
		return base.IsValidScale(inScale) && ScaleHelpers.IsUniformScale(inScale.Abs());
	}

	// See Shape::MakeScaleValid
	public override Vec3 MakeScaleValid(Vec3Arg inScale)
	{
		Vec3 scale = ScaleHelpers.MakeNonZeroScale(inScale);

		return scale.GetSign() * ScaleHelpers.MakeUniformScale(scale.Abs());
	}

	// Register shape functions with the registry
	public static void sRegister()
	{
		ref ShapeFunctions f = ref ShapeFunctions.sGet(EShapeSubType.Sphere);
		f.mConstruct = () => new SphereShape();
		f.mColor = Color.sGreen;
	}

	// See: Shape::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn inStream)
	{
		base.RestoreBinaryState(inStream);

		inStream.Read(mRadius);
	}

	// Get the radius of this sphere scaled by inScale
	private float GetScaledRadius(Vec3Arg inScale)
	{
		JPH.Assert(IsValidScale(inScale));

		Vec3 abs_scale = inScale.Abs();
		return abs_scale.GetX() * mRadius;
	}

	// Classes for GetSupportFunction
	private sealed class SphereNoConvex : Support
	{
		public SphereNoConvex(float inRadius)
		{
			mRadius = inRadius;
			// static_assert(sizeof(SphereNoConvex) <= sizeof(SupportBuffer), "Buffer size too small");
			// PORT-TODO(memory): the alignment check of an object placed in a SupportBuffer has no managed equivalent
			// JPH.Assert(IsAligned(this, alignof(SphereNoConvex)));
		}

		public override Vec3 GetSupport(Vec3Arg inDirection)
		{
			return Vec3.sZero();
		}

		public override float GetConvexRadius()
		{
			return mRadius;
		}

		private float mRadius;
	}

	private sealed class SphereWithConvex : Support
	{
		public SphereWithConvex(float inRadius)
		{
			mRadius = inRadius;
			// static_assert(sizeof(SphereWithConvex) <= sizeof(SupportBuffer), "Buffer size too small");
			// PORT-TODO(memory): the alignment check of an object placed in a SupportBuffer has no managed equivalent
			// JPH.Assert(IsAligned(this, alignof(SphereWithConvex)));
		}

		public override Vec3 GetSupport(Vec3Arg inDirection)
		{
			float len = inDirection.Length();
			return len > 0.0f ? (mRadius / len) * inDirection : Vec3.sZero();
		}

		public override float GetConvexRadius()
		{
			return 0.0f;
		}

		private float mRadius;
	}

	private float mRadius = 0.0f;
}
