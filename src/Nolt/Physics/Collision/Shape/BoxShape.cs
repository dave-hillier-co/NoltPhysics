// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Class that constructs a BoxShape
/// </summary>
public sealed class BoxShapeSettings : ConvexShapeSettings
{
	/// <summary>
	/// Default constructor for deserialization
	/// </summary>
	public BoxShapeSettings() { }

	/// <summary>
	/// Create a box with half edge length inHalfExtent and convex radius inConvexRadius.
	/// (internally the convex radius will be subtracted from the half extent so the total box will not grow with the convex radius).
	/// </summary>
	public BoxShapeSettings(Vec3Arg halfExtent, float convexRadius = cDefaultConvexRadius, PhysicsMaterial material = null) : base(material)
	{
		mHalfExtent = halfExtent;
		mConvexRadius = convexRadius;
	}

	// See: ShapeSettings
	public override Result<Shape> Create()
	{
		if (mCachedResult.IsEmpty())
		{
			Shape shape = new BoxShape(this, ref mCachedResult);
		}
		return mCachedResult;
	}

	/// <summary>
	/// Half the size of the box (including convex radius)
	/// </summary>
	[Serialize(0)]
	public Vec3 mHalfExtent = Vec3.sZero();

	[Serialize(1)]
	public float mConvexRadius = 0.0f;
}

/// <summary>
/// A box, centered around the origin
/// </summary>
public sealed class BoxShape : ConvexShape
{
	// Unit box triangles used by GetTrianglesStart (static const in the source .cpp)
	private static readonly Vec3[] sUnitBoxTriangles = {
		new(-1, 1, -1),	new(-1, 1, 1),		new(1, 1, 1),
		new(-1, 1, -1),	new(1, 1, 1),		new(1, 1, -1),
		new(-1, -1, -1),	new(1, -1, -1),	new(1, -1, 1),
		new(-1, -1, -1),	new(1, -1, 1),		new(-1, -1, 1),
		new(-1, 1, -1),	new(-1, -1, -1),	new(-1, -1, 1),
		new(-1, 1, -1),	new(-1, -1, 1),	new(-1, 1, 1),
		new(1, 1, 1),		new(1, -1, 1),		new(1, -1, -1),
		new(1, 1, 1),		new(1, -1, -1),	new(1, 1, -1),
		new(-1, 1, 1),		new(-1, -1, 1),	new(1, -1, 1),
		new(-1, 1, 1),		new(1, -1, 1),		new(1, 1, 1),
		new(-1, 1, -1),	new(1, 1, -1),		new(1, -1, -1),
		new(-1, 1, -1),	new(1, -1, -1),	new(-1, -1, -1)
	};

	public BoxShape() : base(EShapeSubType.Box) { }

	public BoxShape(BoxShapeSettings settings, ref Result<Shape> result) : base(EShapeSubType.Box, settings, out result)
	{
		mHalfExtent = settings.mHalfExtent;
		mConvexRadius = (settings.mHalfExtent.ReduceMin() < settings.mConvexRadius ? settings.mHalfExtent.ReduceMin() : settings.mConvexRadius);

		// Check half extents
		if (settings.mHalfExtent.ReduceMin() < 0.0f)
		{
			result.SetError("Invalid half extent");
			return;
		}

		// Check convex radius
		if (settings.mConvexRadius < 0.0f)
		{
			result.SetError("Invalid convex radius");
			return;
		}

		// Result is valid
		result.Set(this);
	}

	/// <summary>
	/// Create a box with half edge length inHalfExtent and convex radius inConvexRadius.
	/// (internally the convex radius will be subtracted from the half extent so the total box will not grow with the convex radius).
	/// </summary>
	public BoxShape(Vec3Arg halfExtent, float convexRadius = cDefaultConvexRadius, PhysicsMaterial material = null) : base(EShapeSubType.Box, material)
	{
		mHalfExtent = halfExtent;
		mConvexRadius = (halfExtent.ReduceMin() < convexRadius ? halfExtent.ReduceMin() : convexRadius);
		JPH.Assert(halfExtent.ReduceMin() >= 0.0f);
		JPH.Assert(convexRadius >= 0.0f);
	}

	/// <summary>
	/// Get half extent of box
	/// </summary>
	public Vec3 GetHalfExtent() => mHalfExtent;

	// See Shape::GetLocalBounds
	public override AABox GetLocalBounds() => new AABox(-mHalfExtent, mHalfExtent);

	// See Shape::GetInnerRadius
	public override float GetInnerRadius() => mHalfExtent.ReduceMin();

	// See Shape::GetMassProperties
	public override MassProperties GetMassProperties()
	{
		MassProperties p = new();
		p.SetMassAndInertiaOfSolidBox(2.0f * mHalfExtent, GetDensity());
		return p;
	}

	// See Shape::GetSurfaceNormal
	public override Vec3 GetSurfaceNormal(in SubShapeID subShapeID, Vec3Arg localSurfacePosition)
	{
		JPH.Assert(subShapeID.IsEmpty(), "Invalid subshape ID");

		// Get component that is closest to the surface of the box
		int index = (localSurfacePosition.Abs() - mHalfExtent).Abs().GetLowestComponentIndex();

		// Calculate normal
		Vec3 normal = Vec3.sZero();
		normal.SetComponent((uint)index, localSurfacePosition[(uint)index] > 0.0f ? 1.0f : -1.0f);
		return normal;
	}

	// See Shape::GetSupportingFace
	public override void GetSupportingFace(in SubShapeID subShapeID, Vec3Arg direction, Vec3Arg scale, Mat44Arg centerOfMassTransform, ref StaticArray<Vec3, Storage_32<Vec3>> vertices)
	{
		JPH.Assert(subShapeID.IsEmpty(), "Invalid subshape ID");

		Vec3 scaled_half_extent = scale.Abs() * mHalfExtent;
		AABox box = new(-scaled_half_extent, scaled_half_extent);
		box.GetSupportingFace(direction, ref vertices);

		// Transform to world space (range-for by reference: assign whole elements, the indexer returns a copy)
		// Port: a span over the elements in use, so the loop has no indexer bounds check or throw path
		foreach (ref Vec3 v in vertices.AsSpan())
			v = centerOfMassTransform * v;
	}

	// See ConvexShape::GetSupportFunction
	public override Support GetSupportFunction(ESupportMode mode, ref SupportBuffer buffer, Vec3Arg scale)
	{
		// Scale our half extents
		Vec3 scaled_half_extent = scale.Abs() * mHalfExtent;

		switch (mode)
		{
		case ESupportMode.IncludeConvexRadius:
		case ESupportMode.Default:
			{
				// Make box out of our half extents
				AABox box = new(-scaled_half_extent, scaled_half_extent);
				JPH.Assert(box.IsValid());
				return buffer.Construct<Box>().Init(box, 0.0f);
			}

		case ESupportMode.ExcludeConvexRadius:
			{
				// Reduce the box by our convex radius
				float convex_radius = ScaleHelpers.ScaleConvexRadius(mConvexRadius, scale);
				Vec3 convex_radius3 = Vec3.sReplicate(convex_radius);
				Vec3 reduced_half_extent = scaled_half_extent - convex_radius3;
				AABox box = new(-reduced_half_extent, reduced_half_extent);
				JPH.Assert(box.IsValid());
				return buffer.Construct<Box>().Init(box, convex_radius);
			}
		}

		JPH.Assert(false);
		return null;
	}

#if JPH_DEBUG_RENDERER
	// See Shape::Draw
	public override void Draw(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3Arg scale, ColorArg color, bool useMaterialColors, bool drawWireframe)
	{
		DebugRenderer.EDrawMode draw_mode = drawWireframe ? DebugRenderer.EDrawMode.Wireframe : DebugRenderer.EDrawMode.Solid;
		renderer.DrawBox(centerOfMassTransform * Mat44.sScale(scale.Abs()), GetLocalBounds(), useMaterialColors ? GetMaterial().GetDebugColor() : color, DebugRenderer.ECastShadow.On, draw_mode);
	}
#endif // JPH_DEBUG_RENDERER

	// See Shape::CastRay
	public override bool CastRay(in RayCast ray, in SubShapeIDCreator subShapeIDCreator, ref RayCastResult hit)
	{
		// Test hit against box
		float ray_aabox_result = RayAABox(ray.mOrigin, new RayInvDirection(ray.mDirection), -mHalfExtent, mHalfExtent);
		float fraction = (ray_aabox_result < 0.0f ? 0.0f : ray_aabox_result);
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
		RayAABox(ray.mOrigin, new RayInvDirection(ray.mDirection), -mHalfExtent, mHalfExtent, out min_fraction, out max_fraction);
		if (min_fraction <= max_fraction // Ray should intersect
			&& max_fraction >= 0.0f // End of ray should be inside box
			&& min_fraction < collector.GetEarlyOutFraction()) // Start of ray should be before early out fraction
		{
			// Better hit than the current hit
			RayCastResult hit = new();
			hit.mBodyID = TransformedShape.sGetBodyID(collector.GetContext());
			hit.mSubShapeID2 = subShapeIDCreator.GetID();

			// Check front side
			if (rayCastSettings.mTreatConvexAsSolid || min_fraction > 0.0f)
			{
				hit.mFraction = (0.0f < min_fraction ? min_fraction : 0.0f);
				collector.AddHit(hit);
			}

			// Check back side hit
			if (rayCastSettings.mBackFaceModeConvex == EBackFaceMode.CollideWithBackFaces
				&& max_fraction < collector.GetEarlyOutFraction())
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

		if (Vec3.sLessOrEqual(point.Abs(), mHalfExtent).TestAllXYZTrue())
			collector.AddHit(new CollidePointResult { mBodyID = TransformedShape.sGetBodyID(collector.GetContext()), mSubShapeID2 = subShapeIDCreator.GetID() });
	}

	// See: Shape::CollideSoftBodyVertices
	public override void CollideSoftBodyVertices(Mat44Arg centerOfMassTransform, Vec3Arg scale, in CollideSoftBodyVertexIterator vertices, uint numVertices, int collidingShapeIndex)
	{
		Mat44 inverse_transform = centerOfMassTransform.InversedRotationTranslation();
		Vec3 half_extent = scale.Abs() * mHalfExtent;

		for (CollideSoftBodyVertexIterator v = vertices, sbv_end = vertices + (int)numVertices; v != sbv_end; ++v)
			if (v.GetInvMass() > 0.0f)
			{
				// Convert to local space
				Vec3 local_pos = inverse_transform * v.GetPosition();

				// Clamp point to inside box
				Vec3 clamped_point = Vec3.sMax(Vec3.sMin(local_pos, half_extent), -half_extent);

				// Test if point was inside
				if (clamped_point == local_pos)
				{
					// Calculate closest distance to surface
					Vec3 delta = half_extent - local_pos.Abs();
					int index = delta.GetLowestComponentIndex();
					float penetration = delta[(uint)index];
					if (v.UpdatePenetration(penetration))
					{
						// Calculate contact point and normal
						Vec3[] possible_normals = { Vec3.sAxisX(), Vec3.sAxisY(), Vec3.sAxisZ() };
						Vec3 normal = local_pos.GetSign() * possible_normals[index];
						Vec3 point = normal * half_extent;

						// Store collision
						v.SetCollision(Plane.sFromPointAndNormal(point, normal).GetTransformed(centerOfMassTransform), collidingShapeIndex);
					}
				}
				else
				{
					// Calculate normal
					Vec3 normal = local_pos - clamped_point;
					float normal_length = normal.Length();

					// Penetration will be negative since we're not penetrating
					float penetration = -normal_length;
					if (v.UpdatePenetration(penetration))
					{
						normal /= normal_length;

						// Store collision
						v.SetCollision(Plane.sFromPointAndNormal(clamped_point, normal).GetTransformed(centerOfMassTransform), collidingShapeIndex);
					}
				}
			}
	}

	// See Shape::GetTrianglesStart
	public override void GetTrianglesStart(ref GetTrianglesContext context, in AABox box, Vec3Arg positionCOM, QuatArg rotation, Vec3Arg scale) => context.mData = new GetTrianglesContextVertexList(positionCOM, rotation, scale, Mat44.sScale(mHalfExtent), sUnitBoxTriangles, GetMaterial());

	// See Shape::GetTrianglesNext
	public override int GetTrianglesNext(ref GetTrianglesContext context, int maxTrianglesRequested, Span<Float3> triangleVertices, Span<PhysicsMaterial> materials = default) => Unsafe.Unbox<GetTrianglesContextVertexList>(context.mData).GetTrianglesNext(maxTrianglesRequested, triangleVertices, materials);

	// See Shape
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(mHalfExtent);
		stream.Write(mConvexRadius);
	}

	// See Shape::GetStats
	public override Stats GetStats() => new Stats((size_t)Unsafe.SizeOf<BoxShape>(), 12);

	// See Shape::GetVolume
	public override float GetVolume() => GetLocalBounds().GetVolume();

	/// <summary>
	/// Get the convex radius of this box
	/// </summary>
	public float GetConvexRadius() => mConvexRadius;

	// Register shape functions with the registry
	public static void sRegister()
	{
		ref ShapeFunctions f = ref ShapeFunctions.sGet(EShapeSubType.Box);
		f.mConstruct = () => new BoxShape();
		f.mColor = Color.sGreen;
	}

	// See: Shape::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref mHalfExtent);
		stream.Read(ref mConvexRadius);
	}

	// Class for GetSupportFunction
	private sealed class Box : Support
	{
		// Port: the C++ constructor, run by GetSupportFunction on the object its SupportBuffer holds (the placement new)
		public Box Init(in AABox box, float convexRadius)
		{
			mBox = box;
			mConvexRadius = convexRadius;
			// static_assert(sizeof(Box) <= sizeof(SupportBuffer), "Buffer size too small");
			// JPH.Assert(IsAligned(this, alignof(Box)));
			return this;
		}

		public override Vec3 GetSupport(Vec3Arg direction) => mBox.GetSupport(direction);

		public override float GetConvexRadius() => mConvexRadius;

		private AABox mBox = new();
		private float mConvexRadius;
	}

	private Vec3 mHalfExtent = Vec3.sZero();
	private float mConvexRadius = 0.0f;
}
