// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Class that constructs a CapsuleShape
/// </summary>
public sealed class CapsuleShapeSettings : ConvexShapeSettings
{
	/// <summary>
	/// Default constructor for deserialization
	/// </summary>
	public CapsuleShapeSettings()
	{
	}

	/// <summary>
	/// Create a capsule centered around the origin with one sphere cap at (0, -inHalfHeightOfCylinder, 0) and the other at (0, inHalfHeightOfCylinder, 0)
	/// </summary>
	public CapsuleShapeSettings(float halfHeightOfCylinder, float radius, PhysicsMaterial? material = null) : base(material)
	{
		mRadius = radius;
		mHalfHeightOfCylinder = halfHeightOfCylinder;
	}

	/// <summary>
	/// Check if this is a valid capsule shape
	/// </summary>
	public bool IsValid() => mRadius > 0.0f && mHalfHeightOfCylinder >= 0.0f;

	/// <summary>
	/// Checks if the settings of this capsule make this shape a sphere
	/// </summary>
	public bool IsSphere() => mHalfHeightOfCylinder == 0.0f;

	/// <summary>
	/// Create a shape according to the settings specified by this object.
	/// Note when mHalfHeightOfCylinder is 0, this will create a SphereShape instead of a CapsuleShape.
	/// </summary>
	public override Result<Shape> Create()
	{
		if (mCachedResult.IsEmpty())
		{
			Shape shape = null;
			if (IsValid() && IsSphere())
			{
				// If the capsule has no height, use a sphere instead
				shape = new SphereShape(mRadius, mMaterial);
				mCachedResult.Set(shape);
			}
			else
				shape = new CapsuleShape(this, ref mCachedResult);
		}
		return mCachedResult;
	}

	[Serialize(0)]
	public float mRadius = 0.0f;

	[Serialize(1)]
	public float mHalfHeightOfCylinder = 0.0f;
}

/// <summary>
/// A capsule, implemented as a line segment with convex radius
/// </summary>
public sealed class CapsuleShape : ConvexShape
{
	private const int cCapsuleDetailLevel = 2;

	private static readonly StaticArray<Vec3, Storage_192<Vec3>> sCapsuleTopTriangles = new Func<StaticArray<Vec3, Storage_192<Vec3>>>(() =>
	{
		StaticArray<Vec3, Storage_192<Vec3>> verts = new();
		GetTrianglesContextVertexList.sCreateHalfUnitSphereTop(ref verts, cCapsuleDetailLevel);
		return verts;
	})();

	private static readonly StaticArray<Vec3, Storage_96<Vec3>> sCapsuleMiddleTriangles = new Func<StaticArray<Vec3, Storage_96<Vec3>>>(() =>
	{
		StaticArray<Vec3, Storage_96<Vec3>> verts = new();
		GetTrianglesContextVertexList.sCreateUnitOpenCylinder(ref verts, cCapsuleDetailLevel);
		return verts;
	})();

	private static readonly StaticArray<Vec3, Storage_192<Vec3>> sCapsuleBottomTriangles = new Func<StaticArray<Vec3, Storage_192<Vec3>>>(() =>
	{
		StaticArray<Vec3, Storage_192<Vec3>> verts = new();
		GetTrianglesContextVertexList.sCreateHalfUnitSphereBottom(ref verts, cCapsuleDetailLevel);
		return verts;
	})();

	/// <summary>
	/// Constructor
	/// </summary>
	public CapsuleShape() : base(EShapeSubType.Capsule)
	{
	}

	public CapsuleShape(CapsuleShapeSettings settings, ref Result<Shape> result) : base(EShapeSubType.Capsule, settings, out result)
	{
		mRadius = settings.mRadius;
		mHalfHeightOfCylinder = settings.mHalfHeightOfCylinder;

		if (settings.mHalfHeightOfCylinder <= 0.0f)
		{
			result.SetError("Invalid height");
			return;
		}

		if (settings.mRadius <= 0.0f)
		{
			result.SetError("Invalid radius");
			return;
		}

		result.Set(this);
	}

	/// <summary>
	/// Create a capsule centered around the origin with one sphere cap at (0, -inHalfHeightOfCylinder, 0) and the other at (0, inHalfHeightOfCylinder, 0)
	/// </summary>
	public CapsuleShape(float halfHeightOfCylinder, float radius, PhysicsMaterial? material = null) : base(EShapeSubType.Capsule, material)
	{
		mRadius = radius;
		mHalfHeightOfCylinder = halfHeightOfCylinder;
		JPH.Assert(halfHeightOfCylinder > 0.0f);
		JPH.Assert(radius > 0.0f);
	}

	/// <summary>
	/// Radius of the cylinder
	/// </summary>
	public float GetRadius() => mRadius;

	/// <summary>
	/// Get half of the height of the cylinder
	/// </summary>
	public float GetHalfHeightOfCylinder() => mHalfHeightOfCylinder;

	// See Shape::GetLocalBounds
	public override AABox GetLocalBounds()
	{
		Vec3 extent = Vec3.sReplicate(mRadius) + new Vec3(0, mHalfHeightOfCylinder, 0);
		return new AABox(-extent, extent);
	}

	// See Shape::GetWorldSpaceBounds
	public override AABox GetWorldSpaceBounds(Mat44Arg centerOfMassTransform, Vec3Arg inScale)
	{
		JPH.Assert(IsValidScale(inScale));

		Vec3 absScale = inScale.Abs();
		float scale = absScale.GetX();
		Vec3 extent = Vec3.sReplicate(scale * mRadius);
		Vec3 height = new(0, scale * mHalfHeightOfCylinder, 0);
		Vec3 p1 = centerOfMassTransform * -height;
		Vec3 p2 = centerOfMassTransform * height;
		return new AABox(Vec3.sMin(p1, p2) - extent, Vec3.sMax(p1, p2) + extent);
	}
	// using Shape::GetWorldSpaceBounds;

	// See Shape::GetInnerRadius
	public override float GetInnerRadius() => mRadius;

	// See Shape::GetMassProperties
	public override MassProperties GetMassProperties()
	{
		MassProperties p = new();

		float density = GetDensity();

		// Calculate inertia and mass according to:
		// https://www.gamedev.net/resources/_/technical/math-and-physics/capsule-inertia-tensor-r3856
		// Note that there is an error in eq 14, H^2/2 should be H^2/4 in Ixx and Izz, eq 12 does contain the correct value
		float radiusSq = Square(mRadius);
		float height = 2.0f * mHalfHeightOfCylinder;
		float cylinderMass = JPH_PI * height * radiusSq * density;
		float hemisphereMass = (2.0f * JPH_PI / 3.0f) * radiusSq * mRadius * density;

		// From cylinder
		float heightSq = Square(height);
		float inertiaY = radiusSq * cylinderMass * 0.5f;
		float inertiaXz = inertiaY * 0.5f + cylinderMass * heightSq / 12.0f;

		// From hemispheres
		float temp = hemisphereMass * 4.0f * radiusSq / 5.0f;
		inertiaY += temp;
		inertiaXz += temp + hemisphereMass * (0.5f * heightSq + (3.0f / 4.0f) * height * mRadius);

		// Mass is cylinder + hemispheres
		p.mMass = cylinderMass + hemisphereMass * 2.0f;

		// Set inertia
		p.mInertia = Mat44.sScale(new Vec3(inertiaXz, inertiaY, inertiaXz));

		return p;
	}

	// See Shape::GetSurfaceNormal
	public override Vec3 GetSurfaceNormal(in SubShapeID subShapeID, Vec3Arg localSurfacePosition)
	{
		JPH.Assert(subShapeID.IsEmpty(), "Invalid subshape ID");

		if (localSurfacePosition.GetY() > mHalfHeightOfCylinder)
			return (localSurfacePosition - new Vec3(0, mHalfHeightOfCylinder, 0)).Normalized();
		else if (localSurfacePosition.GetY() < -mHalfHeightOfCylinder)
			return (localSurfacePosition - new Vec3(0, -mHalfHeightOfCylinder, 0)).Normalized();
		else
			return new Vec3(localSurfacePosition.GetX(), 0, localSurfacePosition.GetZ()).NormalizedOr(Vec3.sAxisX());
	}

	// See Shape::GetSupportingFace
	public override void GetSupportingFace(in SubShapeID subShapeID, Vec3Arg inDirection, Vec3Arg inScale, Mat44Arg centerOfMassTransform, ref StaticArray<Vec3, Storage_32<Vec3>> vertices)
	{
		JPH.Assert(subShapeID.IsEmpty(), "Invalid subshape ID");
		JPH.Assert(IsValidScale(inScale));

		// Get direction in horizontal plane
		Vec3 direction = inDirection;
		direction.SetComponent(1, 0.0f);

		// Check zero vector, in this case we're hitting from top/bottom so there's no supporting face
		float len = direction.Length();
		if (len == 0.0f)
			return;

		// Get scaled capsule
		Vec3 absScale = inScale.Abs();
		float scale = absScale.GetX();
		Vec3 scaledHalfHeightOfCylinder = new(0, scale * mHalfHeightOfCylinder, 0);
		float scaledRadius = scale * mRadius;

		// Get support point for top and bottom sphere in the opposite of 'direction' (including convex radius)
		Vec3 support = (scaledRadius / len) * direction;
		Vec3 supportTop = scaledHalfHeightOfCylinder - support;
		Vec3 supportBottom = -scaledHalfHeightOfCylinder - support;

		// Get projection on inDirection
		// Note that inDirection is not normalized, so we need to divide by inDirection.Length() to get the actual projection
		// We've multiplied both sides of the if below with inDirection.Length()
		float projTop = supportTop.Dot(inDirection);
		float projBottom = supportBottom.Dot(inDirection);

		// If projection is roughly equal then return line, otherwise we return nothing as there's only 1 point
		if (MathF.Abs(projTop - projBottom) < cCapsuleProjectionSlop * inDirection.Length())
		{
			vertices.push_back(centerOfMassTransform * supportTop);
			vertices.push_back(centerOfMassTransform * supportBottom);
		}
	}

	// See ConvexShape::GetSupportFunction
	public override Support GetSupportFunction(ESupportMode mode, ref SupportBuffer buffer, Vec3Arg inScale)
	{
		JPH.Assert(IsValidScale(inScale));

		// Get scaled capsule
		Vec3 absScale = inScale.Abs();
		float scale = absScale.GetX();
		Vec3 scaledHalfHeightOfCylinder = new(0, scale * mHalfHeightOfCylinder, 0);
		float scaledRadius = scale * mRadius;

		switch (mode)
		{
		case ESupportMode.IncludeConvexRadius:
			return buffer.Construct<CapsuleWithConvex>().Init(scaledHalfHeightOfCylinder, scaledRadius);

		case ESupportMode.ExcludeConvexRadius:
		case ESupportMode.Default:
			return buffer.Construct<CapsuleNoConvex>().Init(scaledHalfHeightOfCylinder, scaledRadius);
		}

		JPH.Assert(false);
		return null;
	}

#if JPH_DEBUG_RENDERER
	// See Shape::Draw
	public override void Draw(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3Arg scale, ColorArg color, bool useMaterialColors, bool drawWireframe)
	{
		DebugRenderer.EDrawMode drawMode = drawWireframe ? DebugRenderer.EDrawMode.Wireframe : DebugRenderer.EDrawMode.Solid;
		renderer.DrawCapsule(centerOfMassTransform * Mat44.sScale(scale.Abs().GetX()), mHalfHeightOfCylinder, mRadius, useMaterialColors ? GetMaterial().GetDebugColor() : color, DebugRenderer.ECastShadow.On, drawMode);
	}
#endif // JPH_DEBUG_RENDERER

	// See Shape::CastRay
	// using ConvexShape::CastRay;
	public override bool CastRay(in RayCast ray, in SubShapeIDCreator subShapeIDCreator, ref RayCastResult hit)
	{
		// Test ray against capsule
		float fraction = RayCapsule(ray.mOrigin, ray.mDirection, mHalfHeightOfCylinder, mRadius);
		if (fraction < hit.mFraction)
		{
			hit.mFraction = fraction;
			hit.mSubShapeID2 = subShapeIDCreator.GetID();
			return true;
		}
		return false;
	}

	// See: Shape::CollidePoint
	public override void CollidePoint(Vec3Arg point, in SubShapeIDCreator subShapeIDCreator, CollidePointCollector collector, ShapeFilter? shapeFilter = null)
	{
		shapeFilter ??= new ShapeFilter();

		// Test shape filter
		if (!shapeFilter.ShouldCollide(this, subShapeIDCreator.GetID()))
			return;

		float radiusSq = Square(mRadius);

		// Get vertical distance to the top/bottom sphere centers
		float deltaY = MathF.Abs(point.GetY()) - mHalfHeightOfCylinder;

		// Get distance in horizontal plane
		float xzSq = Square(point.GetX()) + Square(point.GetZ());

		// Check if the point is in one of the two spheres
		bool inSphere = xzSq + Square(deltaY) <= radiusSq;

		// Check if the point is in the cylinder in the middle
		bool inCylinder = deltaY <= 0.0f && xzSq <= radiusSq;

		if (inSphere || inCylinder)
			collector.AddHit(new CollidePointResult { mBodyID = TransformedShape.sGetBodyID(collector.GetContext()), mSubShapeID2 = subShapeIDCreator.GetID() });
	}

	// See: Shape::CollideSoftBodyVertices
	public override void CollideSoftBodyVertices(Mat44Arg centerOfMassTransform, Vec3Arg inScale, in CollideSoftBodyVertexIterator vertices, uint numVertices, int collidingShapeIndex)
	{
		JPH.Assert(IsValidScale(inScale));

		Mat44 inverseTransform = centerOfMassTransform.InversedRotationTranslation();

		// Get scaled capsule
		float scale = MathF.Abs(inScale.GetX());
		float halfHeightOfCylinder = scale * mHalfHeightOfCylinder;
		float radius = scale * mRadius;

		for (CollideSoftBodyVertexIterator v = vertices, sbvEnd = vertices + (int)numVertices; v != sbvEnd; ++v)
			if (v.GetInvMass() > 0.0f)
			{
				// Calculate penetration
				Vec3 localPos = inverseTransform * v.GetPosition();
				if (MathF.Abs(localPos.GetY()) <= halfHeightOfCylinder)
				{
					// Near cylinder
					Vec3 normal = localPos;
					normal.SetY(0.0f);
					float normalLength = normal.Length();
					float penetration = radius - normalLength;
					if (v.UpdatePenetration(penetration))
					{
						// Calculate contact point and normal
						normal = normalLength > 0.0f ? normal / normalLength : Vec3.sAxisX();
						Vec3 point = radius * normal;

						// Store collision
						v.SetCollision(Plane.sFromPointAndNormal(point, normal).GetTransformed(centerOfMassTransform), collidingShapeIndex);
					}
				}
				else
				{
					// Near cap
					Vec3 center = new(0, Sign(localPos.GetY()) * halfHeightOfCylinder, 0);
					Vec3 delta = localPos - center;
					float distance = delta.Length();
					float penetration = radius - distance;
					if (v.UpdatePenetration(penetration))
					{
						// Calculate contact point and normal
						Vec3 normal = delta / distance;
						Vec3 point = center + radius * normal;

						// Store collision
						v.SetCollision(Plane.sFromPointAndNormal(point, normal).GetTransformed(centerOfMassTransform), collidingShapeIndex);
					}
				}
			}
	}

	// See Shape::GetTrianglesStart
	public override void GetTrianglesStart(ref GetTrianglesContext ioContext, in AABox box, Vec3Arg positionCOM, QuatArg rotation, Vec3Arg inScale)
	{
		JPH.Assert(IsValidScale(inScale));

		Vec3 absScale = inScale.Abs();
		float scale = absScale.GetX();

		ioContext.mData = new GetTrianglesContextMultiVertexList(false, GetMaterial());
		ref GetTrianglesContextMultiVertexList context = ref Unsafe.Unbox<GetTrianglesContextMultiVertexList>(ioContext.mData);

		Mat44 worldMatrix = Mat44.sRotationTranslation(rotation, positionCOM) * Mat44.sScale(scale);

		Mat44 topMatrix = worldMatrix * new Mat44(new Vec4(mRadius, 0, 0, 0), new Vec4(0, mRadius, 0, 0), new Vec4(0, 0, mRadius, 0), new Vec4(0, mHalfHeightOfCylinder, 0, 1));
		context.AddPart(topMatrix, sCapsuleTopTriangles.AsSpan());

		Mat44 middleMatrix = worldMatrix * Mat44.sScale(new Vec3(mRadius, mHalfHeightOfCylinder, mRadius));
		context.AddPart(middleMatrix, sCapsuleMiddleTriangles.AsSpan());

		Mat44 bottomMatrix = worldMatrix * new Mat44(new Vec4(mRadius, 0, 0, 0), new Vec4(0, mRadius, 0, 0), new Vec4(0, 0, mRadius, 0), new Vec4(0, -mHalfHeightOfCylinder, 0, 1));
		context.AddPart(bottomMatrix, sCapsuleBottomTriangles.AsSpan());
	}

	// See Shape::GetTrianglesNext
	public override int GetTrianglesNext(ref GetTrianglesContext context, int maxTrianglesRequested, Span<Float3> triangleVertices, Span<PhysicsMaterial> materials = default) => Unsafe.Unbox<GetTrianglesContextMultiVertexList>(context.mData).GetTrianglesNext(maxTrianglesRequested, triangleVertices, materials);

	// See Shape
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(mRadius);
		stream.Write(mHalfHeightOfCylinder);
	}

	// See Shape::GetStats
	public override Stats GetStats() => new Stats((size_t)Unsafe.SizeOf<CapsuleShape>(), 0);

	// See Shape::GetVolume
	public override float GetVolume() => 4.0f / 3.0f * JPH_PI * Cubed(mRadius) + 2.0f * JPH_PI * mHalfHeightOfCylinder * Square(mRadius);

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
		ref ShapeFunctions f = ref ShapeFunctions.sGet(EShapeSubType.Capsule);
		f.mConstruct = () => new CapsuleShape();
		f.mColor = Color.sGreen;
	}

	// See: Shape::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref mRadius);
		stream.Read(ref mHalfHeightOfCylinder);
	}

	// Classes for GetSupportFunction
	// Port: internal rather than private, so that the specialised GJK loops for a triangle can test for it and call GetSupport directly (see GJKClosestPoint.SupportOf)
	internal sealed class CapsuleNoConvex : ConvexShape.Support
	{
		// Port: the C++ constructor, run by GetSupportFunction on the object its SupportBuffer holds (the placement new)
		public CapsuleNoConvex Init(Vec3Arg halfHeightOfCylinder, float convexRadius)
		{
			mHalfHeightOfCylinder = halfHeightOfCylinder;
			mConvexRadius = convexRadius;
			// static_assert(sizeof(CapsuleNoConvex) <= sizeof(SupportBuffer), "Buffer size too small");
			// JPH.Assert(IsAligned(this, alignof(CapsuleNoConvex)));
			return this;
		}

		public override Vec3 GetSupport(Vec3Arg direction)
		{
			if (direction.GetY() > 0)
				return mHalfHeightOfCylinder;
			else
				return -mHalfHeightOfCylinder;
		}

		public override float GetConvexRadius() => mConvexRadius;

		// Port: not in the source, for CapsuleNoConvexSupport
		internal Vec3 GetHalfHeightOfCylinder() => mHalfHeightOfCylinder;

		private Vec3 mHalfHeightOfCylinder;
		private float mConvexRadius;
	}

	// Port: not in the source. CapsuleNoConvex.GetSupport as a struct, so that GJK instantiated over it (see GJKClosestPoint.GetClosestPoints and CastShape for
	// a triangle) calls it directly and inlined instead of through a virtual call, and keeps the half height in a register. Same value as CapsuleNoConvex.GetSupport.
	internal readonly struct CapsuleNoConvexSupport : ISupport
	{
		public CapsuleNoConvexSupport(Vec3Arg halfHeightOfCylinder) { mHalfHeightOfCylinder = halfHeightOfCylinder; }

		[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
		public Vec3 GetSupport(Vec3Arg direction)
		{
			if (direction.GetY() > 0)
				return mHalfHeightOfCylinder;
			else
				return -mHalfHeightOfCylinder;
		}

		private readonly Vec3 mHalfHeightOfCylinder;
	}

	private sealed class CapsuleWithConvex : ConvexShape.Support
	{
		// Port: the C++ constructor, run by GetSupportFunction on the object its SupportBuffer holds (the placement new)
		public CapsuleWithConvex Init(Vec3Arg halfHeightOfCylinder, float radius)
		{
			mHalfHeightOfCylinder = halfHeightOfCylinder;
			mRadius = radius;
			// static_assert(sizeof(CapsuleWithConvex) <= sizeof(SupportBuffer), "Buffer size too small");
			// JPH.Assert(IsAligned(this, alignof(CapsuleWithConvex)));
			return this;
		}

		public override Vec3 GetSupport(Vec3Arg direction)
		{
			float len = direction.Length();
			Vec3 radius = len > 0.0f ? direction * (mRadius / len) : Vec3.sZero();

			if (direction.GetY() > 0)
				return radius + mHalfHeightOfCylinder;
			else
				return radius - mHalfHeightOfCylinder;
		}

		public override float GetConvexRadius() => 0.0f;

		private Vec3 mHalfHeightOfCylinder;
		private float mRadius;
	}

	private float mRadius = 0.0f;
	private float mHalfHeightOfCylinder = 0.0f;
}
