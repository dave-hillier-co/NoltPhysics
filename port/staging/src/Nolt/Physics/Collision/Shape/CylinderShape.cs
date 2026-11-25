// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Class that constructs a CylinderShape
/// </summary>
public sealed class CylinderShapeSettings : ConvexShapeSettings
{
	/// <summary>
	/// Default constructor for deserialization
	/// </summary>
	public CylinderShapeSettings()
	{
	}

	/// <summary>
	/// Create a shape centered around the origin with one top at (0, -inHalfHeight, 0) and the other at (0, inHalfHeight, 0) and radius inRadius.
	/// (internally the convex radius will be subtracted from the cylinder the total cylinder will not grow with the convex radius, but the edges of the cylinder will be rounded a bit).
	/// </summary>
	public CylinderShapeSettings(float inHalfHeight, float inRadius, float inConvexRadius = cDefaultConvexRadius, PhysicsMaterial inMaterial = null) : base(inMaterial)
	{
		mHalfHeight = inHalfHeight;
		mRadius = inRadius;
		mConvexRadius = inConvexRadius;
	}

	// See: ShapeSettings
	public override Result<Shape> Create()
	{
		if (mCachedResult.IsEmpty())
		{
			Shape shape = new CylinderShape(this, ref mCachedResult);
		}
		return mCachedResult;
	}

	[Serialize(0)]
	public float mHalfHeight = 0.0f;
	[Serialize(1)]
	public float mRadius = 0.0f;
	[Serialize(2)]
	public float mConvexRadius = 0.0f;
}

/// <summary>
/// A cylinder
/// </summary>
public sealed class CylinderShape : ConvexShape
{
	// Approximation of top face with 8 vertices
	private static readonly Vec3[] cCylinderTopFace = new Vec3[]
	{
		new Vec3(0.0f,			1.0f,	1.0f),
		new Vec3(0.707106769f,	1.0f,	0.707106769f),
		new Vec3(1.0f,			1.0f,	0.0f),
		new Vec3(0.707106769f,	1.0f,	-0.707106769f),
		new Vec3(0.0f,			1.0f,	-1.0f),
		new Vec3(-0.707106769f,	1.0f,	-0.707106769f),
		new Vec3(-1.0f,			1.0f,	0.0f),
		new Vec3(-0.707106769f,	1.0f,	0.707106769f)
	};

	private static readonly StaticArray_96<Vec3> sUnitCylinderTriangles = new Func<StaticArray_96<Vec3>>(() =>
	{
		StaticArray_96<Vec3> verts = new StaticArray_96<Vec3>();

		Vec3 bottom_offset = new Vec3(0.0f, -2.0f, 0.0f);

		int num_verts = cCylinderTopFace.Length;
		for (int i = 0; i < num_verts; ++i)
		{
			Vec3 t1 = cCylinderTopFace[i];
			Vec3 t2 = cCylinderTopFace[(i + 1) % num_verts];
			Vec3 b1 = cCylinderTopFace[i] + bottom_offset;
			Vec3 b2 = cCylinderTopFace[(i + 1) % num_verts] + bottom_offset;

			// Top
			verts.emplace_back(new Vec3(0.0f, 1.0f, 0.0f));
			verts.push_back(t1);
			verts.push_back(t2);

			// Bottom
			verts.emplace_back(new Vec3(0.0f, -1.0f, 0.0f));
			verts.push_back(b2);
			verts.push_back(b1);

			// Side
			verts.push_back(t1);
			verts.push_back(b1);
			verts.push_back(t2);

			verts.push_back(t2);
			verts.push_back(b1);
			verts.push_back(b2);
		}

		return verts;
	})();

	/// <summary>
	/// Constructor
	/// </summary>
	public CylinderShape() : base(EShapeSubType.Cylinder)
	{
	}

	public CylinderShape(CylinderShapeSettings inSettings, ref Result<Shape> outResult) : base(EShapeSubType.Cylinder, inSettings, ref outResult)
	{
		mHalfHeight = inSettings.mHalfHeight;
		mRadius = inSettings.mRadius;
		mConvexRadius = (inSettings.mRadius < inSettings.mHalfHeight ? inSettings.mRadius : inSettings.mHalfHeight) < inSettings.mConvexRadius
			? (inSettings.mRadius < inSettings.mHalfHeight ? inSettings.mRadius : inSettings.mHalfHeight)
			: inSettings.mConvexRadius;

		if (inSettings.mHalfHeight < 0.0f)
		{
			outResult.SetError("Invalid height");
			return;
		}

		if (inSettings.mRadius < 0.0f)
		{
			outResult.SetError("Invalid radius");
			return;
		}

		if (inSettings.mConvexRadius < 0.0f)
		{
			outResult.SetError("Invalid convex radius");
			return;
		}

		outResult.Set(this);
	}

	/// <summary>
	/// Create a shape centered around the origin with one top at (0, -inHalfHeight, 0) and the other at (0, inHalfHeight, 0) and radius inRadius.
	/// (internally the convex radius will be subtracted from the cylinder the total cylinder will not grow with the convex radius, but the edges of the cylinder will be rounded a bit).
	/// </summary>
	public CylinderShape(float inHalfHeight, float inRadius, float inConvexRadius = cDefaultConvexRadius, PhysicsMaterial inMaterial = null) : base(EShapeSubType.Cylinder, inMaterial)
	{
		mHalfHeight = inHalfHeight;
		mRadius = inRadius;
		mConvexRadius = (inHalfHeight < inRadius ? inHalfHeight : inRadius) < inConvexRadius
			? (inHalfHeight < inRadius ? inHalfHeight : inRadius)
			: inConvexRadius;

		JPH.Assert(inHalfHeight >= 0.0f);
		JPH.Assert(inRadius >= 0.0f);
		JPH.Assert(inConvexRadius >= 0.0f);
	}

	/// <summary>
	/// Get half height of cylinder
	/// </summary>
	public float GetHalfHeight()
	{
		return mHalfHeight;
	}

	/// <summary>
	/// Get radius of cylinder
	/// </summary>
	public float GetRadius()
	{
		return mRadius;
	}

	// See Shape::GetLocalBounds
	public override AABox GetLocalBounds()
	{
		Vec3 extent = new Vec3(mRadius, mHalfHeight, mRadius);
		return new AABox(-extent, extent);
	}

	// See Shape::GetInnerRadius
	public override float GetInnerRadius()
	{
		return mRadius < mHalfHeight ? mRadius : mHalfHeight;
	}

	// See Shape::GetMassProperties
	public override MassProperties GetMassProperties()
	{
		MassProperties p = new MassProperties();

		// Mass is surface of circle * height
		float radius_sq = Square(mRadius);
		float height = 2.0f * mHalfHeight;
		p.mMass = JPH_PI * radius_sq * height * GetDensity();

		// Inertia according to https://en.wikipedia.org/wiki/List_of_moments_of_inertia:
		float inertia_y = radius_sq * p.mMass * 0.5f;
		float inertia_x = inertia_y * 0.5f + p.mMass * height * height / 12.0f;
		float inertia_z = inertia_x;

		// Set inertia
		p.mInertia = Mat44.sScale(new Vec3(inertia_x, inertia_y, inertia_z));

		return p;
	}

	// See Shape::GetSurfaceNormal
	public override Vec3 GetSurfaceNormal(in SubShapeID inSubShapeID, Vec3Arg inLocalSurfacePosition)
	{
		JPH.Assert(inSubShapeID.IsEmpty(), "Invalid subshape ID");

		// Calculate distance to infinite cylinder surface
		Vec3 local_surface_position_xz = new Vec3(inLocalSurfacePosition.GetX(), 0, inLocalSurfacePosition.GetZ());
		float local_surface_position_xz_len = local_surface_position_xz.Length();
		float distance_to_curved_surface = MathF.Abs(local_surface_position_xz_len - mRadius);

		// Calculate distance to top or bottom plane
		float distance_to_top_or_bottom = MathF.Abs(MathF.Abs(inLocalSurfacePosition.GetY()) - mHalfHeight);

		// Return normal according to closest surface
		if (distance_to_curved_surface < distance_to_top_or_bottom)
			return local_surface_position_xz / local_surface_position_xz_len;
		else
			return inLocalSurfacePosition.GetY() > 0.0f ? Vec3.sAxisY() : -Vec3.sAxisY();
	}

	// See Shape::GetSupportingFace
	// PORT-TODO(type): SupportingFace is not in the brief's type map; its C# form is not decided here
	public override void GetSupportingFace(in SubShapeID inSubShapeID, Vec3Arg inDirection, Vec3Arg inScale, Mat44Arg inCenterOfMassTransform, ref SupportingFace outVertices)
	{
		JPH.Assert(inSubShapeID.IsEmpty(), "Invalid subshape ID");
		JPH.Assert(IsValidScale(inScale));

		// Get scaled cylinder
		Vec3 abs_scale = inScale.Abs();
		float scale_xz = abs_scale.GetX();
		float scale_y = abs_scale.GetY();
		float scaled_half_height = scale_y * mHalfHeight;
		float scaled_radius = scale_xz * mRadius;

		float x = inDirection.GetX(), y = inDirection.GetY(), z = inDirection.GetZ();
		float xz_sq = Square(x) + Square(z);
		float y_sq = Square(y);

		// Check which component is bigger
		if (xz_sq > y_sq)
		{
			// Hitting side
			float f = -scaled_radius / Sqrt(xz_sq);
			float vx = x * f;
			float vz = z * f;
			outVertices.push_back(inCenterOfMassTransform * new Vec3(vx, scaled_half_height, vz));
			outVertices.push_back(inCenterOfMassTransform * new Vec3(vx, -scaled_half_height, vz));
		}
		else
		{
			// Hitting top or bottom

			// When the inDirection is more than 5 degrees from vertical, align the vertices so that 1 of the vertices
			// points towards inDirection in the XZ plane. This ensures that we always have a vertex towards max penetration depth.
			Mat44 transform = inCenterOfMassTransform;
			if (xz_sq > 0.00765427f * y_sq)
			{
				Vec4 base_x = new Vec4(x, 0, z, 0) / Sqrt(xz_sq);
				Vec4 base_z = base_x.Swizzle(SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W) * new Vec4(-1, 0, 1, 0);
				transform = transform * new Mat44(base_x, new Vec4(0, 1, 0, 0), base_z, new Vec4(0, 0, 0, 1));
			}

			// Adjust for scale and height
			Vec3 multiplier = y < 0.0f ? new Vec3(scaled_radius, scaled_half_height, scaled_radius) : new Vec3(-scaled_radius, -scaled_half_height, scaled_radius);
			transform = transform.PreScaled(multiplier);

			foreach (Vec3 v in cCylinderTopFace)
				outVertices.push_back(transform * v);
		}
	}

	// See ConvexShape::GetSupportFunction
	public override Support GetSupportFunction(ESupportMode inMode, ref SupportBuffer inBuffer, Vec3Arg inScale)
	{
		JPH.Assert(IsValidScale(inScale));

		// Get scaled cylinder
		Vec3 abs_scale = inScale.Abs();
		float scale_xz = abs_scale.GetX();
		float scale_y = abs_scale.GetY();
		float scaled_half_height = scale_y * mHalfHeight;
		float scaled_radius = scale_xz * mRadius;
		float scaled_convex_radius = ScaleHelpers.ScaleConvexRadius(mConvexRadius, inScale);

		switch (inMode)
		{
		case ESupportMode.IncludeConvexRadius:
		case ESupportMode.Default:
			// PORT-TODO(memory): placement new of Cylinder into inBuffer; built on the heap instead
			return new Cylinder(scaled_half_height, scaled_radius, 0.0f);

		case ESupportMode.ExcludeConvexRadius:
			// PORT-TODO(memory): placement new of Cylinder into inBuffer; built on the heap instead
			return new Cylinder(scaled_half_height - scaled_convex_radius, scaled_radius - scaled_convex_radius, scaled_convex_radius);
		}

		JPH.Assert(false);
		return null;
	}

	// See Shape::Draw
#if JPH_DEBUG_RENDERER
	public override void Draw(DebugRenderer inRenderer, RMat44Arg inCenterOfMassTransform, Vec3Arg inScale, ColorArg inColor, bool inUseMaterialColors, bool inDrawWireframe)
	{
		DebugRenderer.EDrawMode draw_mode = inDrawWireframe ? DebugRenderer.EDrawMode.Wireframe : DebugRenderer.EDrawMode.Solid;
		inRenderer.DrawCylinder(inCenterOfMassTransform * Mat44.sScale(inScale.Abs()), mHalfHeight, mRadius, inUseMaterialColors ? GetMaterial().GetDebugColor() : inColor, DebugRenderer.ECastShadow.On, draw_mode);
	}
#endif // JPH_DEBUG_RENDERER

	// See Shape::CastRay
	// using ConvexShape::CastRay;
	public override bool CastRay(in RayCast inRay, in SubShapeIDCreator inSubShapeIDCreator, ref RayCastResult ioHit)
	{
		// Test ray against capsule
		float fraction = RayCylinder(inRay.mOrigin, inRay.mDirection, mHalfHeight, mRadius);
		if (fraction < ioHit.mFraction)
		{
			ioHit.mFraction = fraction;
			ioHit.mSubShapeID2 = inSubShapeIDCreator.GetID();
			return true;
		}
		return false;
	}

	// See: Shape::CollidePoint
	// PORT-TODO(other): default argument ShapeFilter { } has no C# constant form; the default is null and a caller must pass a filter
	public override void CollidePoint(Vec3Arg inPoint, in SubShapeIDCreator inSubShapeIDCreator, ref CollidePointCollector ioCollector, ShapeFilter inShapeFilter = null)
	{
		// Test shape filter
		if (!inShapeFilter.ShouldCollide(this, inSubShapeIDCreator.GetID()))
			return;

		// Check if the point is in the cylinder
		if (MathF.Abs(inPoint.GetY()) <= mHalfHeight											// Within the height
			&& Square(inPoint.GetX()) + Square(inPoint.GetZ()) <= Square(mRadius))		// Within the radius
			ioCollector.AddHit(new CollidePointResult(TransformedShape.sGetBodyID(ioCollector.GetContext()), inSubShapeIDCreator.GetID()));
	}

	// See: Shape::CollideSoftBodyVertices
	public override void CollideSoftBodyVertices(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale, in CollideSoftBodyVertexIterator inVertices, uint inNumVertices, int inCollidingShapeIndex)
	{
		JPH.Assert(IsValidScale(inScale));

		Mat44 inverse_transform = inCenterOfMassTransform.InversedRotationTranslation();

		// Get scaled cylinder
		Vec3 abs_scale = inScale.Abs();
		float half_height = abs_scale.GetY() * mHalfHeight;
		float radius = abs_scale.GetX() * mRadius;

		for (CollideSoftBodyVertexIterator v = inVertices, sbv_end = inVertices + inNumVertices; v != sbv_end; ++v)
			if (v.GetInvMass() > 0.0f)
			{
				Vec3 local_pos = inverse_transform * v.GetPosition();

				// Calculate penetration into side surface
				Vec3 side_normal = local_pos;
				side_normal.SetY(0.0f);
				float side_normal_length = side_normal.Length();
				float side_penetration = radius - side_normal_length;

				// Calculate penetration into top or bottom plane
				float top_penetration = half_height - MathF.Abs(local_pos.GetY());

				Vec3 point, normal;
				if (side_penetration < 0.0f && top_penetration < 0.0f)
				{
					// We're outside the cylinder height and radius
					point = side_normal * (radius / side_normal_length) + new Vec3(0, half_height * Sign(local_pos.GetY()), 0);
					normal = (local_pos - point).NormalizedOr(Vec3.sAxisY());
				}
				else if (side_penetration < top_penetration)
				{
					// Side surface is closest
					normal = side_normal_length > 0.0f ? side_normal / side_normal_length : Vec3.sAxisX();
					point = radius * normal;
				}
				else
				{
					// Top or bottom plane is closest
					normal = new Vec3(0, Sign(local_pos.GetY()), 0);
					point = half_height * normal;
				}

				// Calculate penetration
				Plane plane = Plane.sFromPointAndNormal(point, normal);
				float penetration = -plane.SignedDistance(local_pos);
				if (v.UpdatePenetration(penetration))
					v.SetCollision(plane.GetTransformed(inCenterOfMassTransform), inCollidingShapeIndex);
			}
	}

	// See Shape::GetTrianglesStart
	public override void GetTrianglesStart(ref GetTrianglesContext ioContext, in AABox inBox, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale)
	{
		Mat44 unit_cylinder_transform = new Mat44(new Vec4(mRadius, 0, 0, 0), new Vec4(0, mHalfHeight, 0, 0), new Vec4(0, 0, mRadius, 0), new Vec4(0, 0, 0, 1));
		// PORT-TODO(memory): placement new of GetTrianglesContextVertexList over ioContext; the derived struct is built as a copy of its base part
		ioContext = new GetTrianglesContextVertexList(inPositionCOM, inRotation, inScale, unit_cylinder_transform, sUnitCylinderTriangles.AsSpan(), GetMaterial());
	}

	// See Shape::GetTrianglesNext
	// PORT-TODO(type): outTriangleVertices is a Float3 * with no count and outMaterials is a const PhysicsMaterial ** with no count; the body only forwards them, so their C# shape is not decided here
	public override int GetTrianglesNext(ref GetTrianglesContext ioContext, int inMaxTrianglesRequested, Span<Float3> outTriangleVertices, PhysicsMaterial[] outMaterials = null)
	{
		return Unsafe.Unbox<GetTrianglesContextVertexList>(ioContext.mData).GetTrianglesNext(inMaxTrianglesRequested, outTriangleVertices, outMaterials);
	}

	// See Shape
	public override void SaveBinaryState(StreamOut inStream)
	{
		base.SaveBinaryState(inStream);

		inStream.Write(mHalfHeight);
		inStream.Write(mRadius);
		inStream.Write(mConvexRadius);
	}

	// See Shape::GetStats
	// PORT-TODO(other): sizeof(*this) of a class instance; Unsafe.SizeOf gives the reference size, not the object size
	public override Stats GetStats()
	{
		return new Stats(Unsafe.SizeOf<CylinderShape>(), 0);
	}

	// See Shape::GetVolume
	public override float GetVolume()
	{
		return 2.0f * JPH_PI * mHalfHeight * Square(mRadius);
	}

	/// <summary>
	/// Get the convex radius of this cylinder
	/// </summary>
	public float GetConvexRadius()
	{
		return mConvexRadius;
	}

	// See Shape::IsValidScale
	public override bool IsValidScale(Vec3Arg inScale)
	{
		return base.IsValidScale(inScale) && ScaleHelpers.IsUniformScaleXZ(inScale.Abs());
	}

	// See Shape::MakeScaleValid
	public override Vec3 MakeScaleValid(Vec3Arg inScale)
	{
		Vec3 scale = ScaleHelpers.MakeNonZeroScale(inScale);

		return scale.GetSign() * ScaleHelpers.MakeUniformScaleXZ(scale.Abs());
	}

	// Register shape functions with the registry
	public static void sRegister()
	{
		ref ShapeFunctions f = ref ShapeFunctions.sGet(EShapeSubType.Cylinder);
		f.mConstruct = () => new CylinderShape();
		f.mColor = Color.sGreen;
	}

	// See: Shape::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn inStream)
	{
		base.RestoreBinaryState(inStream);

		inStream.Read(mHalfHeight);
		inStream.Read(mRadius);
		inStream.Read(mConvexRadius);
	}

	// Class for GetSupportFunction
	private sealed class Cylinder : Support
	{
		public Cylinder(float inHalfHeight, float inRadius, float inConvexRadius)
		{
			mHalfHeight = inHalfHeight;
			mRadius = inRadius;
			mConvexRadius = inConvexRadius;

			// static_assert(sizeof(Cylinder) <= sizeof(SupportBuffer), "Buffer size too small");
			// PORT-TODO(memory): alignof has no C# form; the alignment assertion is not expressed
			// JPH.Assert(IsAligned(this, alignof(Cylinder)));
		}

		public override Vec3 GetSupport(Vec3Arg inDirection)
		{
			// Support mapping, taken from:
			// A Fast and Robust GJK Implementation for Collision Detection of Convex Objects - Gino van den Bergen
			// page 8
			float x = inDirection.GetX(), y = inDirection.GetY(), z = inDirection.GetZ();
			float o = Sqrt(Square(x) + Square(z));
			if (o > 0.0f)
				return new Vec3((mRadius * x) / o, Sign(y) * mHalfHeight, (mRadius * z) / o);
			else
				return new Vec3(0, Sign(y) * mHalfHeight, 0);
		}

		public override float GetConvexRadius()
		{
			return mConvexRadius;
		}

		private float mHalfHeight;
		private float mRadius;
		private float mConvexRadius;
	}

	private float mHalfHeight = 0.0f;
	private float mRadius = 0.0f;
	private float mConvexRadius = 0.0f;
}
