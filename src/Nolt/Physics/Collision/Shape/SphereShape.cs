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
	public SphereShapeSettings(float radius, PhysicsMaterial? material = null) : base(material)
	{
		mRadius = radius;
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

	public SphereShape(SphereShapeSettings settings, ref Result<Shape> result) : base(EShapeSubType.Sphere, settings, out result)
	{
		mRadius = settings.mRadius;

		if (settings.mRadius <= 0.0f)
		{
			result.SetError("Invalid radius");
			return;
		}

		result.Set(this);
	}

	/// <summary>
	/// Create a sphere with radius inRadius
	/// </summary>
	public SphereShape(float radius, PhysicsMaterial? material = null) : base(EShapeSubType.Sphere, material)
	{
		mRadius = radius;
		JPH.Assert(radius > 0.0f);
	}

	/// <summary>
	/// Radius of the sphere
	/// </summary>
	public float GetRadius() => mRadius;

	// See Shape::GetLocalBounds
	public override AABox GetLocalBounds()
	{
		Vec3 half_extent = Vec3.sReplicate(mRadius);
		return new AABox(-half_extent, half_extent);
	}

	// See Shape::GetWorldSpaceBounds
	public override AABox GetWorldSpaceBounds(Mat44Arg centerOfMassTransform, Vec3Arg scale)
	{
		float scaled_radius = GetScaledRadius(scale);
		Vec3 half_extent = Vec3.sReplicate(scaled_radius);
		AABox bounds = new(-half_extent, half_extent);
		bounds.Translate(centerOfMassTransform.GetTranslation());
		return bounds;
	}
	// using Shape::GetWorldSpaceBounds;

	// See Shape::GetInnerRadius
	public override float GetInnerRadius() => mRadius;

	// See Shape::GetMassProperties
	public override MassProperties GetMassProperties()
	{
		MassProperties p = new();

		// Calculate mass
		float r2 = mRadius * mRadius;
		p.mMass = (4.0f / 3.0f * JPH_PI) * mRadius * r2 * GetDensity();

		// Calculate inertia
		float inertia = (2.0f / 5.0f) * p.mMass * r2;
		p.mInertia = Mat44.sScale(inertia);

		return p;
	}

	// See Shape::GetSurfaceNormal
	public override Vec3 GetSurfaceNormal(in SubShapeID subShapeID, Vec3Arg localSurfacePosition)
	{
		JPH.Assert(subShapeID.IsEmpty(), "Invalid subshape ID");

		float len = localSurfacePosition.Length();
		return len != 0.0f ? localSurfacePosition / len : Vec3.sAxisY();
	}

	// See Shape::GetSupportingFace
	public override void GetSupportingFace(in SubShapeID subShapeID, Vec3Arg direction, Vec3Arg scale, Mat44Arg centerOfMassTransform, ref StaticArray<Vec3, Storage_32<Vec3>> vertices)
	{
		/* Hit is always a single point, no point in returning anything */
	}

	// See ConvexShape::GetSupportFunction
	public override Support GetSupportFunction(ESupportMode mode, ref SupportBuffer buffer, Vec3Arg scale)
	{
		float scaled_radius = GetScaledRadius(scale);

		switch (mode)
		{
		case ESupportMode.IncludeConvexRadius:
			return buffer.Construct<SphereWithConvex>().Init(scaled_radius);

		case ESupportMode.ExcludeConvexRadius:
		case ESupportMode.Default:
			return buffer.Construct<SphereNoConvex>().Init(scaled_radius);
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
		float scaled_radius = GetScaledRadius(scale);
		totalVolume = (4.0f / 3.0f * JPH_PI) * Cubed(scaled_radius);

		float distance_to_surface = surface.SignedDistance(centerOfMassTransform.GetTranslation());
		if (distance_to_surface >= scaled_radius)
		{
			// Above surface
			submergedVolume = 0.0f;
			centerOfBuoyancy = Vec3.sZero();
		}
		else if (distance_to_surface <= -scaled_radius)
		{
			// Under surface
			submergedVolume = totalVolume;
			centerOfBuoyancy = centerOfMassTransform.GetTranslation();
		}
		else
		{
			// Intersecting surface

			// Calculate submerged volume, see: https://en.wikipedia.org/wiki/Spherical_cap
			float h = scaled_radius - distance_to_surface;
			submergedVolume = (JPH_PI / 3.0f) * Square(h) * (3.0f * scaled_radius - h);

			// Calculate center of buoyancy, see: http://mathworld.wolfram.com/SphericalCap.html (eq 10)
			float z = (3.0f / 4.0f) * Square(2.0f * scaled_radius - h) / (3.0f * scaled_radius - h);
			centerOfBuoyancy = centerOfMassTransform.GetTranslation() - z * surface.GetNormal(); // Negative normal since we want the portion under the water

#if JPH_DEBUG_RENDERER
			// Draw intersection between sphere and water plane
			if (sDrawSubmergedVolumes)
			{
				Vec3 circle_center = centerOfMassTransform.GetTranslation() - distance_to_surface * surface.GetNormal();
				float circle_radius = Sqrt(Square(scaled_radius) - Square(distance_to_surface));
				DebugRenderer.sInstance.DrawPie(baseOffset + circle_center, circle_radius, surface.GetNormal(), surface.GetNormal().GetNormalizedPerpendicular(), -JPH_PI, JPH_PI, Color.sGreen, DebugRenderer.ECastShadow.Off);
			}
#endif // JPH_DEBUG_RENDERER
		}

#if JPH_DEBUG_RENDERER
		// Draw center of buoyancy
		if (sDrawSubmergedVolumes)
			DebugRenderer.sInstance.DrawWireSphere(baseOffset + centerOfBuoyancy, 0.05f, Color.sRed, 1);
#endif // JPH_DEBUG_RENDERER
	}

#if JPH_DEBUG_RENDERER
	// See Shape::Draw
	public override void Draw(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3Arg scale, ColorArg color, bool useMaterialColors, bool drawWireframe)
	{
		DebugRenderer.EDrawMode draw_mode = drawWireframe ? DebugRenderer.EDrawMode.Wireframe : DebugRenderer.EDrawMode.Solid;
		renderer.DrawUnitSphere(centerOfMassTransform * Mat44.sScale(mRadius * scale.Abs().GetX()), useMaterialColors ? GetMaterial().GetDebugColor() : color, DebugRenderer.ECastShadow.On, draw_mode);
	}
#endif // JPH_DEBUG_RENDERER

	// See Shape::CastRay
	public override bool CastRay(in RayCast ray, in SubShapeIDCreator subShapeIDCreator, ref RayCastResult hit)
	{
		float fraction = RaySphere(ray.mOrigin, ray.mDirection, Vec3.sZero(), mRadius);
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

		float min_fraction, max_fraction;
		int num_results = RaySphere(ray.mOrigin, ray.mDirection, Vec3.sZero(), mRadius, out min_fraction, out max_fraction);
		if (num_results > 0 // Ray should intersect
			&& max_fraction >= 0.0f // End of ray should be inside sphere
			&& min_fraction < collector.GetEarlyOutFraction()) // Start of ray should be before early out fraction
		{
			// Better hit than the current hit
			RayCastResult hit = new();
			hit.mBodyID = TransformedShape.sGetBodyID(collector.GetContext());
			hit.mSubShapeID2 = subShapeIDCreator.GetID();

			// Check front side hit
			if (rayCastSettings.mTreatConvexAsSolid || min_fraction > 0.0f)
			{
				hit.mFraction = (0.0f < min_fraction ? min_fraction : 0.0f);
				collector.AddHit(hit);
			}

			// Check back side hit
			if (rayCastSettings.mBackFaceModeConvex == EBackFaceMode.CollideWithBackFaces
				&& num_results > 1 // Ray should have 2 intersections
				&& max_fraction < collector.GetEarlyOutFraction()) // End of ray should be before early out fraction
			{
				hit.mFraction = max_fraction;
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

		if (point.LengthSq() <= Square(mRadius))
			collector.AddHit(new CollidePointResult { mBodyID = TransformedShape.sGetBodyID(collector.GetContext()), mSubShapeID2 = subShapeIDCreator.GetID() });
	}

	// See: Shape::CollideSoftBodyVertices
	public override void CollideSoftBodyVertices(Mat44Arg centerOfMassTransform, Vec3Arg scale, in CollideSoftBodyVertexIterator vertices, uint numVertices, int collidingShapeIndex)
	{
		Vec3 center = centerOfMassTransform.GetTranslation();
		float radius = GetScaledRadius(scale);

		for (CollideSoftBodyVertexIterator v = vertices, sbv_end = vertices + (int)numVertices; v != sbv_end; ++v)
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
					v.SetCollision(Plane.sFromPointAndNormal(point, normal), collidingShapeIndex);
				}
			}
	}

	// See Shape::GetTrianglesStart
	public override void GetTrianglesStart(ref GetTrianglesContext context, in AABox box, Vec3Arg positionCOM, QuatArg rotation, Vec3Arg scale)
	{
		float scaled_radius = GetScaledRadius(scale);
		context.mData = new GetTrianglesContextVertexList(positionCOM, rotation, Vec3.sOne(), Mat44.sScale(scaled_radius), sUnitSphereTriangles.AsSpan(), GetMaterial());
	}

	// See Shape::GetTrianglesNext
	public override int GetTrianglesNext(ref GetTrianglesContext context, int maxTrianglesRequested, Span<Float3> triangleVertices, Span<PhysicsMaterial> materials = default) => Unsafe.Unbox<GetTrianglesContextVertexList>(context.mData).GetTrianglesNext(maxTrianglesRequested, triangleVertices, materials);

	// See Shape
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(mRadius);
	}

	// See Shape::GetStats
	public override Stats GetStats() => new Stats((size_t)Unsafe.SizeOf<SphereShape>(), 0);

	// See Shape::GetVolume
	public override float GetVolume() => 4.0f / 3.0f * JPH_PI * Cubed(mRadius);

	// See Shape::IsValidScale
	public override bool IsValidScale(Vec3Arg scale) => base.IsValidScale(scale) && ScaleHelpers.IsUniformScale(scale.Abs());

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
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref mRadius);
	}

	// Get the radius of this sphere scaled by inScale
	private float GetScaledRadius(Vec3Arg scale)
	{
		JPH.Assert(IsValidScale(scale));

		Vec3 abs_scale = scale.Abs();
		return abs_scale.GetX() * mRadius;
	}

	// Classes for GetSupportFunction
	private sealed class SphereNoConvex : Support
	{
		// Port: the C++ constructor, run by GetSupportFunction on the object its SupportBuffer holds (the placement new)
		public SphereNoConvex Init(float radius)
		{
			mRadius = radius;
			// static_assert(sizeof(SphereNoConvex) <= sizeof(SupportBuffer), "Buffer size too small");
			// The alignment check of an object placed in a SupportBuffer has no managed equivalent
			// JPH.Assert(IsAligned(this, alignof(SphereNoConvex)));
			return this;
		}

		public override Vec3 GetSupport(Vec3Arg direction) => Vec3.sZero();

		public override float GetConvexRadius() => mRadius;

		private float mRadius;
	}

	private sealed class SphereWithConvex : Support
	{
		// Port: the C++ constructor, run by GetSupportFunction on the object its SupportBuffer holds (the placement new)
		public SphereWithConvex Init(float radius)
		{
			mRadius = radius;
			// static_assert(sizeof(SphereWithConvex) <= sizeof(SupportBuffer), "Buffer size too small");
			// The alignment check of an object placed in a SupportBuffer has no managed equivalent
			// JPH.Assert(IsAligned(this, alignof(SphereWithConvex)));
			return this;
		}

		public override Vec3 GetSupport(Vec3Arg direction)
		{
			float len = direction.Length();
			return len > 0.0f ? (mRadius / len) * direction : Vec3.sZero();
		}

		public override float GetConvexRadius() => 0.0f;

		private float mRadius;
	}

	private float mRadius = 0.0f;
}
