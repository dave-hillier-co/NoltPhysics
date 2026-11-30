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
	public CylinderShapeSettings(float halfHeight, float radius, float convexRadius = cDefaultConvexRadius, PhysicsMaterial material = null) : base(material)
	{
		mHalfHeight = halfHeight;
		mRadius = radius;
		mConvexRadius = convexRadius;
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
		new(0.0f,			1.0f,	1.0f),
		new(0.707106769f,	1.0f,	0.707106769f),
		new(1.0f,			1.0f,	0.0f),
		new(0.707106769f,	1.0f,	-0.707106769f),
		new(0.0f,			1.0f,	-1.0f),
		new(-0.707106769f,	1.0f,	-0.707106769f),
		new(-1.0f,			1.0f,	0.0f),
		new(-0.707106769f,	1.0f,	0.707106769f)
	};

	private static readonly StaticArray<Vec3, Storage_96<Vec3>> sUnitCylinderTriangles = new Func<StaticArray<Vec3, Storage_96<Vec3>>>(() =>
	{
		StaticArray<Vec3, Storage_96<Vec3>> verts = new();

		Vec3 bottomOffset = new(0.0f, -2.0f, 0.0f);

		int numVerts = cCylinderTopFace.Length;
		for (int i = 0; i < numVerts; ++i)
		{
			Vec3 t1 = cCylinderTopFace[i];
			Vec3 t2 = cCylinderTopFace[(i + 1) % numVerts];
			Vec3 b1 = cCylinderTopFace[i] + bottomOffset;
			Vec3 b2 = cCylinderTopFace[(i + 1) % numVerts] + bottomOffset;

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

	public CylinderShape(CylinderShapeSettings settings, ref Result<Shape> result) : base(EShapeSubType.Cylinder, settings, out result)
	{
		_halfHeight = settings.mHalfHeight;
		_radius = settings.mRadius;
		_convexRadius = (settings.mRadius < settings.mHalfHeight ? settings.mRadius : settings.mHalfHeight) < settings.mConvexRadius
			? (settings.mRadius < settings.mHalfHeight ? settings.mRadius : settings.mHalfHeight)
			: settings.mConvexRadius;

		if (settings.mHalfHeight < 0.0f)
		{
			result.SetError("Invalid height");
			return;
		}

		if (settings.mRadius < 0.0f)
		{
			result.SetError("Invalid radius");
			return;
		}

		if (settings.mConvexRadius < 0.0f)
		{
			result.SetError("Invalid convex radius");
			return;
		}

		result.Set(this);
	}

	/// <summary>
	/// Create a shape centered around the origin with one top at (0, -inHalfHeight, 0) and the other at (0, inHalfHeight, 0) and radius inRadius.
	/// (internally the convex radius will be subtracted from the cylinder the total cylinder will not grow with the convex radius, but the edges of the cylinder will be rounded a bit).
	/// </summary>
	public CylinderShape(float halfHeight, float radius, float convexRadius = cDefaultConvexRadius, PhysicsMaterial material = null) : base(EShapeSubType.Cylinder, material)
	{
		_halfHeight = halfHeight;
		_radius = radius;
		_convexRadius = (halfHeight < radius ? halfHeight : radius) < convexRadius
			? (halfHeight < radius ? halfHeight : radius)
			: convexRadius;

		JPH.Assert(halfHeight >= 0.0f);
		JPH.Assert(radius >= 0.0f);
		JPH.Assert(convexRadius >= 0.0f);
	}

	/// <summary>
	/// Get half height of cylinder
	/// </summary>
	public float GetHalfHeight() => _halfHeight;

	/// <summary>
	/// Get radius of cylinder
	/// </summary>
	public float GetRadius() => _radius;

	// See Shape::GetLocalBounds
	public override AABox GetLocalBounds()
	{
		Vec3 extent = new(_radius, _halfHeight, _radius);
		return new AABox(-extent, extent);
	}

	// See Shape::GetInnerRadius
	public override float GetInnerRadius() => _radius < _halfHeight ? _radius : _halfHeight;

	// See Shape::GetMassProperties
	public override MassProperties GetMassProperties()
	{
		MassProperties p = new();

		// Mass is surface of circle * height
		float radiusSq = Square(_radius);
		float height = 2.0f * _halfHeight;
		p.mMass = JPH_PI * radiusSq * height * GetDensity();

		// Inertia according to https://en.wikipedia.org/wiki/List_of_moments_of_inertia:
		float inertiaY = radiusSq * p.mMass * 0.5f;
		float inertiaX = inertiaY * 0.5f + p.mMass * height * height / 12.0f;
		float inertiaZ = inertiaX;

		// Set inertia
		p.mInertia = Mat44.sScale(new Vec3(inertiaX, inertiaY, inertiaZ));

		return p;
	}

	// See Shape::GetSurfaceNormal
	public override Vec3 GetSurfaceNormal(in SubShapeID subShapeID, Vec3Arg localSurfacePosition)
	{
		JPH.Assert(subShapeID.IsEmpty(), "Invalid subshape ID");

		// Calculate distance to infinite cylinder surface
		Vec3 localSurfacePositionXz = new(localSurfacePosition.GetX(), 0, localSurfacePosition.GetZ());
		float localSurfacePositionXzLen = localSurfacePositionXz.Length();
		float distanceToCurvedSurface = MathF.Abs(localSurfacePositionXzLen - _radius);

		// Calculate distance to top or bottom plane
		float distanceToTopOrBottom = MathF.Abs(MathF.Abs(localSurfacePosition.GetY()) - _halfHeight);

		// Return normal according to closest surface
		if (distanceToCurvedSurface < distanceToTopOrBottom)
			return localSurfacePositionXz / localSurfacePositionXzLen;
		else
			return localSurfacePosition.GetY() > 0.0f ? Vec3.sAxisY() : -Vec3.sAxisY();
	}

	// See Shape::GetSupportingFace
	public override void GetSupportingFace(in SubShapeID subShapeID, Vec3Arg direction, Vec3Arg scale, Mat44Arg centerOfMassTransform, ref StaticArray<Vec3, Storage_32<Vec3>> vertices)
	{
		JPH.Assert(subShapeID.IsEmpty(), "Invalid subshape ID");
		JPH.Assert(IsValidScale(scale));

		// Get scaled cylinder
		Vec3 absScale = scale.Abs();
		float scaleXz = absScale.GetX();
		float scaleY = absScale.GetY();
		float scaledHalfHeight = scaleY * _halfHeight;
		float scaledRadius = scaleXz * _radius;

		float x = direction.GetX(), y = direction.GetY(), z = direction.GetZ();
		float xzSq = Square(x) + Square(z);
		float ySq = Square(y);

		// Check which component is bigger
		if (xzSq > ySq)
		{
			// Hitting side
			float f = -scaledRadius / Sqrt(xzSq);
			float vx = x * f;
			float vz = z * f;
			vertices.push_back(centerOfMassTransform * new Vec3(vx, scaledHalfHeight, vz));
			vertices.push_back(centerOfMassTransform * new Vec3(vx, -scaledHalfHeight, vz));
		}
		else
		{
			// Hitting top or bottom

			// When the inDirection is more than 5 degrees from vertical, align the vertices so that 1 of the vertices
			// points towards inDirection in the XZ plane. This ensures that we always have a vertex towards max penetration depth.
			Mat44 transform = centerOfMassTransform;
			if (xzSq > 0.00765427f * ySq)
			{
				Vec4 baseX = new Vec4(x, 0, z, 0) / Sqrt(xzSq);
				Vec4 baseZ = baseX.Swizzle(SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W) * new Vec4(-1, 0, 1, 0);
				transform *= new Mat44(baseX, new Vec4(0, 1, 0, 0), baseZ, new Vec4(0, 0, 0, 1));
			}

			// Adjust for scale and height
			Vec3 multiplier = y < 0.0f ? new Vec3(scaledRadius, scaledHalfHeight, scaledRadius) : new Vec3(-scaledRadius, -scaledHalfHeight, scaledRadius);
			transform = transform.PreScaled(multiplier);

			foreach (Vec3 v in cCylinderTopFace)
				vertices.push_back(transform * v);
		}
	}

	// See ConvexShape::GetSupportFunction
	public override Support GetSupportFunction(ESupportMode mode, ref SupportBuffer buffer, Vec3Arg scale)
	{
		JPH.Assert(IsValidScale(scale));

		// Get scaled cylinder
		Vec3 absScale = scale.Abs();
		float scaleXz = absScale.GetX();
		float scaleY = absScale.GetY();
		float scaledHalfHeight = scaleY * _halfHeight;
		float scaledRadius = scaleXz * _radius;
		float scaledConvexRadius = ScaleHelpers.ScaleConvexRadius(_convexRadius, scale);

		switch (mode)
		{
		case ESupportMode.IncludeConvexRadius:
		case ESupportMode.Default:
			return buffer.Construct<Cylinder>().Init(scaledHalfHeight, scaledRadius, 0.0f);

		case ESupportMode.ExcludeConvexRadius:
			return buffer.Construct<Cylinder>().Init(scaledHalfHeight - scaledConvexRadius, scaledRadius - scaledConvexRadius, scaledConvexRadius);
		}

		JPH.Assert(false);
		return null;
	}

	// See Shape::Draw
#if JPH_DEBUG_RENDERER
	public override void Draw(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3Arg scale, ColorArg color, bool useMaterialColors, bool drawWireframe)
	{
		DebugRenderer.EDrawMode drawMode = drawWireframe ? DebugRenderer.EDrawMode.Wireframe : DebugRenderer.EDrawMode.Solid;
		renderer.DrawCylinder(centerOfMassTransform * Mat44.sScale(scale.Abs()), _halfHeight, _radius, useMaterialColors ? GetMaterial().GetDebugColor() : color, DebugRenderer.ECastShadow.On, drawMode);
	}
#endif // JPH_DEBUG_RENDERER

	// See Shape::CastRay
	// using ConvexShape::CastRay;
	public override bool CastRay(in RayCast ray, in SubShapeIDCreator subShapeIDCreator, ref RayCastResult hit)
	{
		// Test ray against capsule
		float fraction = RayCylinder(ray.mOrigin, ray.mDirection, _halfHeight, _radius);
		if (fraction < hit.mFraction)
		{
			hit.mFraction = fraction;
			hit.mSubShapeID2 = subShapeIDCreator.GetID();
			return true;
		}
		return false;
	}

	// See: Shape::CollidePoint
	public override void CollidePoint(Vec3Arg point, in SubShapeIDCreator subShapeIDCreator, CollidePointCollector collector, ShapeFilter shapeFilter = null)
	{
		// Default argument ShapeFilter { } has no C# constant form
		shapeFilter ??= new ShapeFilter();

		// Test shape filter
		if (!shapeFilter.ShouldCollide(this, subShapeIDCreator.GetID()))
			return;

		// Check if the point is in the cylinder
		if (MathF.Abs(point.GetY()) <= _halfHeight											// Within the height
			&& Square(point.GetX()) + Square(point.GetZ()) <= Square(_radius))		// Within the radius
			collector.AddHit(new CollidePointResult { mBodyID = TransformedShape.sGetBodyID(collector.GetContext()), mSubShapeID2 = subShapeIDCreator.GetID() });
	}

	// See: Shape::CollideSoftBodyVertices
	public override void CollideSoftBodyVertices(Mat44Arg centerOfMassTransform, Vec3Arg scale, in CollideSoftBodyVertexIterator vertices, uint numVertices, int collidingShapeIndex)
	{
		JPH.Assert(IsValidScale(scale));

		Mat44 inverseTransform = centerOfMassTransform.InversedRotationTranslation();

		// Get scaled cylinder
		Vec3 absScale = scale.Abs();
		float halfHeight = absScale.GetY() * _halfHeight;
		float radius = absScale.GetX() * _radius;

		for (CollideSoftBodyVertexIterator v = vertices, sbvEnd = vertices + (int)numVertices; v != sbvEnd; ++v)
			if (v.GetInvMass() > 0.0f)
			{
				Vec3 localPos = inverseTransform * v.GetPosition();

				// Calculate penetration into side surface
				Vec3 sideNormal = localPos;
				sideNormal.SetY(0.0f);
				float sideNormalLength = sideNormal.Length();
				float sidePenetration = radius - sideNormalLength;

				// Calculate penetration into top or bottom plane
				float topPenetration = halfHeight - MathF.Abs(localPos.GetY());

				Vec3 point, normal;
				if (sidePenetration < 0.0f && topPenetration < 0.0f)
				{
					// We're outside the cylinder height and radius
					point = sideNormal * (radius / sideNormalLength) + new Vec3(0, halfHeight * Sign(localPos.GetY()), 0);
					normal = (localPos - point).NormalizedOr(Vec3.sAxisY());
				}
				else if (sidePenetration < topPenetration)
				{
					// Side surface is closest
					normal = sideNormalLength > 0.0f ? sideNormal / sideNormalLength : Vec3.sAxisX();
					point = radius * normal;
				}
				else
				{
					// Top or bottom plane is closest
					normal = new Vec3(0, Sign(localPos.GetY()), 0);
					point = halfHeight * normal;
				}

				// Calculate penetration
				Plane plane = Plane.sFromPointAndNormal(point, normal);
				float penetration = -plane.SignedDistance(localPos);
				if (v.UpdatePenetration(penetration))
					v.SetCollision(plane.GetTransformed(centerOfMassTransform), collidingShapeIndex);
			}
	}

	// See Shape::GetTrianglesStart
	public override void GetTrianglesStart(ref GetTrianglesContext context, in AABox box, Vec3Arg positionCOM, QuatArg rotation, Vec3Arg scale)
	{
		Mat44 unitCylinderTransform = new(new Vec4(_radius, 0, 0, 0), new Vec4(0, _halfHeight, 0, 0), new Vec4(0, 0, _radius, 0), new Vec4(0, 0, 0, 1));
		context.mData = new GetTrianglesContextVertexList(positionCOM, rotation, scale, unitCylinderTransform, sUnitCylinderTriangles.AsSpan(), GetMaterial());
	}

	// See Shape::GetTrianglesNext
	public override int GetTrianglesNext(ref GetTrianglesContext context, int maxTrianglesRequested, Span<Float3> triangleVertices, Span<PhysicsMaterial> materials = default) => Unsafe.Unbox<GetTrianglesContextVertexList>(context.mData).GetTrianglesNext(maxTrianglesRequested, triangleVertices, materials);

	// See Shape
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(_halfHeight);
		stream.Write(_radius);
		stream.Write(_convexRadius);
	}

	// See Shape::GetStats
	public override Stats GetStats() => new Stats((size_t)Unsafe.SizeOf<CylinderShape>(), 0);

	// See Shape::GetVolume
	public override float GetVolume() => 2.0f * JPH_PI * _halfHeight * Square(_radius);

	/// <summary>
	/// Get the convex radius of this cylinder
	/// </summary>
	public float GetConvexRadius() => _convexRadius;

	// See Shape::IsValidScale
	public override bool IsValidScale(Vec3Arg scale) => base.IsValidScale(scale) && ScaleHelpers.IsUniformScaleXZ(scale.Abs());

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
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref _halfHeight);
		stream.Read(ref _radius);
		stream.Read(ref _convexRadius);
	}

	// Class for GetSupportFunction
	private sealed class Cylinder : Support
	{
		// Port: the C++ constructor, run by GetSupportFunction on the object its SupportBuffer holds (the placement new)
		public Cylinder Init(float halfHeight, float radius, float convexRadius)
		{
			_halfHeight = halfHeight;
			_radius = radius;
			_convexRadius = convexRadius;

			// static_assert(sizeof(Cylinder) <= sizeof(SupportBuffer), "Buffer size too small");
			// JPH.Assert(IsAligned(this, alignof(Cylinder)));
			return this;
		}

		public override Vec3 GetSupport(Vec3Arg direction)
		{
			// Support mapping, taken from:
			// A Fast and Robust GJK Implementation for Collision Detection of Convex Objects - Gino van den Bergen
			// page 8
			float x = direction.GetX(), y = direction.GetY(), z = direction.GetZ();
			float o = Sqrt(Square(x) + Square(z));
			if (o > 0.0f)
				return new Vec3((_radius * x) / o, Sign(y) * _halfHeight, (_radius * z) / o);
			else
				return new Vec3(0, Sign(y) * _halfHeight, 0);
		}

		public override float GetConvexRadius() => _convexRadius;

		private float _halfHeight;
		private float _radius;
		private float _convexRadius;
	}

	private float _halfHeight = 0.0f;
	private float _radius = 0.0f;
	private float _convexRadius = 0.0f;
}
