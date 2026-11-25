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
	public BoxShapeSettings(Vec3Arg inHalfExtent, float inConvexRadius = cDefaultConvexRadius, PhysicsMaterial inMaterial = null) : base(inMaterial)
	{
		mHalfExtent = inHalfExtent;
		mConvexRadius = inConvexRadius;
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
		new Vec3(-1, 1, -1),	new Vec3(-1, 1, 1),		new Vec3(1, 1, 1),
		new Vec3(-1, 1, -1),	new Vec3(1, 1, 1),		new Vec3(1, 1, -1),
		new Vec3(-1, -1, -1),	new Vec3(1, -1, -1),	new Vec3(1, -1, 1),
		new Vec3(-1, -1, -1),	new Vec3(1, -1, 1),		new Vec3(-1, -1, 1),
		new Vec3(-1, 1, -1),	new Vec3(-1, -1, -1),	new Vec3(-1, -1, 1),
		new Vec3(-1, 1, -1),	new Vec3(-1, -1, 1),	new Vec3(-1, 1, 1),
		new Vec3(1, 1, 1),		new Vec3(1, -1, 1),		new Vec3(1, -1, -1),
		new Vec3(1, 1, 1),		new Vec3(1, -1, -1),	new Vec3(1, 1, -1),
		new Vec3(-1, 1, 1),		new Vec3(-1, -1, 1),	new Vec3(1, -1, 1),
		new Vec3(-1, 1, 1),		new Vec3(1, -1, 1),		new Vec3(1, 1, 1),
		new Vec3(-1, 1, -1),	new Vec3(1, 1, -1),		new Vec3(1, -1, -1),
		new Vec3(-1, 1, -1),	new Vec3(1, -1, -1),	new Vec3(-1, -1, -1)
	};

	public BoxShape() : base(EShapeSubType.Box) { }

	public BoxShape(BoxShapeSettings inSettings, ref Result<Shape> outResult) : base(EShapeSubType.Box, inSettings, ref outResult)
	{
		mHalfExtent = inSettings.mHalfExtent;
		mConvexRadius = min(inSettings.mConvexRadius, inSettings.mHalfExtent.ReduceMin());

		// Check half extents
		if (inSettings.mHalfExtent.ReduceMin() < 0.0f)
		{
			outResult.SetError("Invalid half extent");
			return;
		}

		// Check convex radius
		if (inSettings.mConvexRadius < 0.0f)
		{
			outResult.SetError("Invalid convex radius");
			return;
		}

		// Result is valid
		outResult.Set(this);
	}

	/// <summary>
	/// Create a box with half edge length inHalfExtent and convex radius inConvexRadius.
	/// (internally the convex radius will be subtracted from the half extent so the total box will not grow with the convex radius).
	/// </summary>
	public BoxShape(Vec3Arg inHalfExtent, float inConvexRadius = cDefaultConvexRadius, PhysicsMaterial inMaterial = null) : base(EShapeSubType.Box, inMaterial)
	{
		mHalfExtent = inHalfExtent;
		mConvexRadius = min(inConvexRadius, inHalfExtent.ReduceMin());
		JPH.Assert(inHalfExtent.ReduceMin() >= 0.0f);
		JPH.Assert(inConvexRadius >= 0.0f);
	}

	/// <summary>
	/// Get half extent of box
	/// </summary>
	public Vec3 GetHalfExtent()
	{
		return mHalfExtent;
	}

	// See Shape::GetLocalBounds
	public override AABox GetLocalBounds()
	{
		return new AABox(-mHalfExtent, mHalfExtent);
	}

	// See Shape::GetInnerRadius
	public override float GetInnerRadius()
	{
		return mHalfExtent.ReduceMin();
	}

	// See Shape::GetMassProperties
	public override MassProperties GetMassProperties()
	{
		MassProperties p = new MassProperties();
		p.SetMassAndInertiaOfSolidBox(2.0f * mHalfExtent, GetDensity());
		return p;
	}

	// See Shape::GetSurfaceNormal
	public override Vec3 GetSurfaceNormal(in SubShapeID inSubShapeID, Vec3Arg inLocalSurfacePosition)
	{
		JPH.Assert(inSubShapeID.IsEmpty(), "Invalid subshape ID");

		// Get component that is closest to the surface of the box
		int index = (inLocalSurfacePosition.Abs() - mHalfExtent).Abs().GetLowestComponentIndex();

		// Calculate normal
		Vec3 normal = Vec3.sZero();
		normal.SetComponent(index, inLocalSurfacePosition[index] > 0.0f ? 1.0f : -1.0f);
		return normal;
	}

	// See Shape::GetSupportingFace
	public override void GetSupportingFace(in SubShapeID inSubShapeID, Vec3Arg inDirection, Vec3Arg inScale, Mat44Arg inCenterOfMassTransform, ref SupportingFace outVertices)
	{
		JPH.Assert(inSubShapeID.IsEmpty(), "Invalid subshape ID");

		Vec3 scaled_half_extent = inScale.Abs() * mHalfExtent;
		AABox box = new AABox(-scaled_half_extent, scaled_half_extent);
		box.GetSupportingFace(inDirection, outVertices);

		// Transform to world space (range-for by reference: assign whole elements, the indexer returns a copy)
		for (int i = 0; i < outVertices.Count; ++i)
			outVertices[i] = inCenterOfMassTransform * outVertices[i];
	}

	// See ConvexShape::GetSupportFunction
	public override Support GetSupportFunction(ESupportMode inMode, ref SupportBuffer inBuffer, Vec3Arg inScale)
	{
		// Scale our half extents
		Vec3 scaled_half_extent = inScale.Abs() * mHalfExtent;

		switch (inMode)
		{
		case ESupportMode.IncludeConvexRadius:
		case ESupportMode.Default:
			{
				// Make box out of our half extents
				AABox box = new AABox(-scaled_half_extent, scaled_half_extent);
				JPH.Assert(box.IsValid());
				// PORT-TODO(memory): placement new into inBuffer; the Box is allocated on the heap instead
				return new Box(box, 0.0f);
			}

		case ESupportMode.ExcludeConvexRadius:
			{
				// Reduce the box by our convex radius
				float convex_radius = ScaleHelpers.ScaleConvexRadius(mConvexRadius, inScale);
				Vec3 convex_radius3 = Vec3.sReplicate(convex_radius);
				Vec3 reduced_half_extent = scaled_half_extent - convex_radius3;
				AABox box = new AABox(-reduced_half_extent, reduced_half_extent);
				JPH.Assert(box.IsValid());
				// PORT-TODO(memory): placement new into inBuffer; the Box is allocated on the heap instead
				return new Box(box, convex_radius);
			}
		}

		JPH.Assert(false);
		return null;
	}

#if JPH_DEBUG_RENDERER
	// See Shape::Draw
	public override void Draw(DebugRenderer inRenderer, RMat44Arg inCenterOfMassTransform, Vec3Arg inScale, ColorArg inColor, bool inUseMaterialColors, bool inDrawWireframe)
	{
		DebugRenderer.EDrawMode draw_mode = inDrawWireframe ? DebugRenderer.EDrawMode.Wireframe : DebugRenderer.EDrawMode.Solid;
		inRenderer.DrawBox(inCenterOfMassTransform * Mat44.sScale(inScale.Abs()), GetLocalBounds(), inUseMaterialColors ? GetMaterial().GetDebugColor() : inColor, DebugRenderer.ECastShadow.On, draw_mode);
	}
#endif // JPH_DEBUG_RENDERER

	// See Shape::CastRay
	public override bool CastRay(in RayCast inRay, in SubShapeIDCreator inSubShapeIDCreator, ref RayCastResult ioHit)
	{
		// Test hit against box
		float fraction = max(RayAABox(inRay.mOrigin, new RayInvDirection(inRay.mDirection), -mHalfExtent, mHalfExtent), 0.0f);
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
		// PORT-TODO(other): C++ default argument { } constructs a ShapeFilter; a C# default parameter cannot construct one
		inShapeFilter ??= new ShapeFilter();

		// Test shape filter
		if (!inShapeFilter.ShouldCollide(this, inSubShapeIDCreator.GetID()))
			return;

		float min_fraction, max_fraction;
		RayAABox(inRay.mOrigin, new RayInvDirection(inRay.mDirection), -mHalfExtent, mHalfExtent, min_fraction, max_fraction);
		if (min_fraction <= max_fraction // Ray should intersect
			&& max_fraction >= 0.0f // End of ray should be inside box
			&& min_fraction < ioCollector.GetEarlyOutFraction()) // Start of ray should be before early out fraction
		{
			// Better hit than the current hit
			RayCastResult hit = new RayCastResult();
			hit.mBodyID = TransformedShape.sGetBodyID(ioCollector.GetContext());
			hit.mSubShapeID2 = inSubShapeIDCreator.GetID();

			// Check front side
			if (inRayCastSettings.mTreatConvexAsSolid || min_fraction > 0.0f)
			{
				hit.mFraction = max(0.0f, min_fraction);
				ioCollector.AddHit(hit);
			}

			// Check back side hit
			if (inRayCastSettings.mBackFaceModeConvex == EBackFaceMode.CollideWithBackFaces
				&& max_fraction < ioCollector.GetEarlyOutFraction())
			{
				hit.mFraction = max_fraction;
				ioCollector.AddHit(hit);
			}
		}
	}

	// See: Shape::CollidePoint
	public override void CollidePoint(Vec3Arg inPoint, in SubShapeIDCreator inSubShapeIDCreator, CollidePointCollector ioCollector, ShapeFilter inShapeFilter = null)
	{
		// PORT-TODO(other): C++ default argument { } constructs a ShapeFilter; a C# default parameter cannot construct one
		inShapeFilter ??= new ShapeFilter();

		// Test shape filter
		if (!inShapeFilter.ShouldCollide(this, inSubShapeIDCreator.GetID()))
			return;

		if (Vec3.sLessOrEqual(inPoint.Abs(), mHalfExtent).TestAllXYZTrue())
			ioCollector.AddHit(new CollidePointResult(TransformedShape.sGetBodyID(ioCollector.GetContext()), inSubShapeIDCreator.GetID()));
	}

	// See: Shape::CollideSoftBodyVertices
	public override void CollideSoftBodyVertices(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale, in CollideSoftBodyVertexIterator inVertices, uint inNumVertices, int inCollidingShapeIndex)
	{
		Mat44 inverse_transform = inCenterOfMassTransform.InversedRotationTranslation();
		Vec3 half_extent = inScale.Abs() * mHalfExtent;

		for (CollideSoftBodyVertexIterator v = inVertices, sbv_end = inVertices + inNumVertices; v != sbv_end; ++v)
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
					float penetration = delta[index];
					if (v.UpdatePenetration(penetration))
					{
						// Calculate contact point and normal
						Vec3[] possible_normals = { Vec3.sAxisX(), Vec3.sAxisY(), Vec3.sAxisZ() };
						Vec3 normal = local_pos.GetSign() * possible_normals[index];
						Vec3 point = normal * half_extent;

						// Store collision
						v.SetCollision(Plane.sFromPointAndNormal(point, normal).GetTransformed(inCenterOfMassTransform), inCollidingShapeIndex);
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
						v.SetCollision(Plane.sFromPointAndNormal(clamped_point, normal).GetTransformed(inCenterOfMassTransform), inCollidingShapeIndex);
					}
				}
			}
	}

	// See Shape::GetTrianglesStart
	public override void GetTrianglesStart(ref GetTrianglesContext ioContext, in AABox inBox, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale)
	{
		// PORT-TODO(memory): placement new over ioContext; the derived struct is copied into it through the implicit conversion
		ioContext = new GetTrianglesContextVertexList(inPositionCOM, inRotation, inScale, Mat44.sScale(mHalfExtent), sUnitBoxTriangles, sUnitBoxTriangles.Length, GetMaterial());
	}

	// See Shape::GetTrianglesNext
	public override int GetTrianglesNext(ref GetTrianglesContext ioContext, int inMaxTrianglesRequested, Span<Float3> outTriangleVertices, Span<PhysicsMaterial> outMaterials = default)
	{
		// PORT-TODO(cast): C-style reference cast from GetTrianglesContext to GetTrianglesContextVertexList; the source reinterprets the base object in place
		return Unsafe.Unbox<GetTrianglesContextVertexList>(ioContext.mData).GetTrianglesNext(inMaxTrianglesRequested, outTriangleVertices, outMaterials);
	}

	// See Shape
	public override void SaveBinaryState(StreamOut inStream)
	{
		base.SaveBinaryState(inStream);

		inStream.Write(mHalfExtent);
		inStream.Write(mConvexRadius);
	}

	// See Shape::GetStats
	public override Stats GetStats()
	{
		// PORT-TODO(other): sizeof(*this) of a managed object has no C# equivalent; the byte size is unresolved
		return new Stats(sizeof(*this), 12);
	}

	// See Shape::GetVolume
	public override float GetVolume()
	{
		return GetLocalBounds().GetVolume();
	}

	/// <summary>
	/// Get the convex radius of this box
	/// </summary>
	public float GetConvexRadius()
	{
		return mConvexRadius;
	}

	// Register shape functions with the registry
	public static void sRegister()
	{
		ref ShapeFunctions f = ref ShapeFunctions.sGet(EShapeSubType.Box);
		f.mConstruct = () => new BoxShape();
		f.mColor = Color.sGreen;
	}

	// See: Shape::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn inStream)
	{
		base.RestoreBinaryState(inStream);

		inStream.Read(mHalfExtent);
		inStream.Read(mConvexRadius);
	}

	// Class for GetSupportFunction
	private sealed class Box : Support
	{
		public Box(in AABox inBox, float inConvexRadius)
		{
			mBox = inBox;
			mConvexRadius = inConvexRadius;
			// static_assert(sizeof(Box) <= sizeof(SupportBuffer), "Buffer size too small");
			// PORT-TODO(memory): alignment of a managed object has no C# equivalent
			JPH.Assert(IsAligned(this, alignof(Box)));
		}

		public override Vec3 GetSupport(Vec3Arg inDirection)
		{
			return mBox.GetSupport(inDirection);
		}

		public override float GetConvexRadius()
		{
			return mConvexRadius;
		}

		private AABox mBox;
		private float mConvexRadius;
	}

	private Vec3 mHalfExtent = Vec3.sZero();
	private float mConvexRadius = 0.0f;
}
