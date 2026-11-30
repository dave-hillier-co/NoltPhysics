// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Class that constructs a TaperedCapsuleShape
/// </summary>
public class TaperedCapsuleShapeSettings : ConvexShapeSettings
{
	/// <summary>
	/// Default constructor for deserialization
	/// </summary>
	public TaperedCapsuleShapeSettings()
	{
	}

	/// <summary>
	/// Create a tapered capsule centered around the origin with one sphere cap at (0, -inHalfHeightOfTaperedCylinder, 0) with radius inBottomRadius and the other at (0, inHalfHeightOfTaperedCylinder, 0) with radius inTopRadius
	/// </summary>
	public TaperedCapsuleShapeSettings(float halfHeightOfTaperedCylinder, float topRadius, float bottomRadius, PhysicsMaterial? material = null) : base(material)
	{
		mHalfHeightOfTaperedCylinder = halfHeightOfTaperedCylinder;
		mTopRadius = topRadius;
		mBottomRadius = bottomRadius;
	}

	/// <summary>
	/// Check if the settings are valid
	/// </summary>
	public bool IsValid() => mTopRadius > 0.0f && mBottomRadius > 0.0f && mHalfHeightOfTaperedCylinder >= 0.0f;

	/// <summary>
	/// Checks if the settings of this tapered capsule make this shape a sphere
	/// </summary>
	public bool IsSphere() => MathF.Abs(mTopRadius - mBottomRadius) >= 2.0f * mHalfHeightOfTaperedCylinder;

	/// <summary>
	/// Create a shape according to the settings specified by this object.
	/// Note that when one sphere fully contains the other sphere, this will return a RotatedTranslatedShape with a SphereShape, or a SphereShape if mHalfHeightOfTaperedCylinder is 0.
	/// </summary>
	public override Result<Shape> Create()
	{
		if (mCachedResult.IsEmpty())
		{
			Shape? shape = null;
			if (IsValid() && IsSphere())
			{
				// Determine sphere center and radius
				float radius, center;
				if (mTopRadius > mBottomRadius)
				{
					radius = mTopRadius;
					center = mHalfHeightOfTaperedCylinder;
				}
				else
				{
					radius = mBottomRadius;
					center = -mHalfHeightOfTaperedCylinder;
				}

				// Create sphere
				shape = new SphereShape(radius, mMaterial);

				// Offset sphere if needed
				if (MathF.Abs(center) > 1.0e-6f)
				{
					RotatedTranslatedShapeSettings rotTrans = new(new Vec3(0, center, 0), Quat.sIdentity(), shape);
					mCachedResult = rotTrans.Create();
				}
				else
					mCachedResult.Set(shape);
			}
			else if (mTopRadius == mBottomRadius)
			{
				// Create capsule
				CapsuleShapeSettings settings = new(mHalfHeightOfTaperedCylinder, mTopRadius, mMaterial);
				shape = new CapsuleShape(settings, ref mCachedResult);
			}
			else
			{
				// Normal tapered capsule shape
				shape = new TaperedCapsuleShape(this, ref mCachedResult);
			}
		}
		return mCachedResult;
	}

	[Serialize(0)]
	public float mHalfHeightOfTaperedCylinder = 0.0f;

	[Serialize(1)]
	public float mTopRadius = 0.0f;

	[Serialize(2)]
	public float mBottomRadius = 0.0f;
}

/// <summary>
/// A capsule with different top and bottom radii
/// </summary>
public class TaperedCapsuleShape : ConvexShape
{
	/// <summary>
	/// Constructor
	/// </summary>
	public TaperedCapsuleShape() : base(EShapeSubType.TaperedCapsule) { }

	public TaperedCapsuleShape(TaperedCapsuleShapeSettings settings, ref Result<Shape> result) : base(EShapeSubType.TaperedCapsule, settings, out result)
	{
		mTopRadius = settings.mTopRadius;
		mBottomRadius = settings.mBottomRadius;

		if (mTopRadius <= 0.0f)
		{
			result.SetError("Invalid top radius");
			return;
		}

		if (mBottomRadius <= 0.0f)
		{
			result.SetError("Invalid bottom radius");
			return;
		}

		if (settings.mHalfHeightOfTaperedCylinder <= 0.0f)
		{
			result.SetError("Invalid height");
			return;
		}

		// If this goes off one of the sphere ends falls totally inside the other and you should use a sphere instead
		if (settings.IsSphere())
		{
			result.SetError("One sphere embedded in other sphere, please use sphere shape instead");
			return;
		}

		// Approximation: The center of mass is exactly half way between the top and bottom cap of the tapered capsule
		mTopCenter = settings.mHalfHeightOfTaperedCylinder + 0.5f * (mBottomRadius - mTopRadius);
		mBottomCenter = -settings.mHalfHeightOfTaperedCylinder + 0.5f * (mBottomRadius - mTopRadius);

		// Calculate center of mass
		mCenterOfMass = new Vec3(0, settings.mHalfHeightOfTaperedCylinder - mTopCenter, 0);

		// Calculate convex radius
		mConvexRadius = mBottomRadius < mTopRadius ? mBottomRadius : mTopRadius;
		JPH.Assert(mConvexRadius > 0.0f);

		// Calculate the sin and tan of the angle that the cone surface makes with the Y axis
		// See: TaperedCapsuleShape.gliffy
		mSinAlpha = (mBottomRadius - mTopRadius) / (mTopCenter - mBottomCenter);
		JPH.Assert(mSinAlpha > -1.0f && mSinAlpha < 1.0f);
		mTanAlpha = mSinAlpha / Sqrt(1.0f - Square(mSinAlpha));

		result.Set(this);
	}

	/// <summary>
	/// Get top radius of the tapered capsule
	/// </summary>
	public float GetTopRadius() => mTopRadius;

	/// <summary>
	/// Get bottom radius of the tapered capsule
	/// </summary>
	public float GetBottomRadius() => mBottomRadius;

	/// <summary>
	/// Get half height between the top and bottom sphere center
	/// </summary>
	public float GetHalfHeight() => 0.5f * (mTopCenter - mBottomCenter);

	// See Shape::GetCenterOfMass
	public override Vec3 GetCenterOfMass() => mCenterOfMass;

	// See Shape::GetLocalBounds
	public override AABox GetLocalBounds()
	{
		float maxRadius = mTopRadius < mBottomRadius ? mBottomRadius : mTopRadius;
		return new AABox(new Vec3(-maxRadius, mBottomCenter - mBottomRadius, -maxRadius), new Vec3(maxRadius, mTopCenter + mTopRadius, maxRadius));
	}

	// See Shape::GetWorldSpaceBounds
	public override AABox GetWorldSpaceBounds(Mat44Arg centerOfMassTransform, Vec3Arg scale)
	{
		JPH.Assert(IsValidScale(scale));

		Vec3 absScale = scale.Abs();
		float scaleXz = absScale.GetX();
		float scaleY = scale.GetY(); // The sign of y is important as it flips the tapered capsule
		Vec3 bottomExtent = Vec3.sReplicate(scaleXz * mBottomRadius);
		Vec3 bottomCenter = centerOfMassTransform * new Vec3(0, scaleY * mBottomCenter, 0);
		Vec3 topExtent = Vec3.sReplicate(scaleXz * mTopRadius);
		Vec3 topCenter = centerOfMassTransform * new Vec3(0, scaleY * mTopCenter, 0);
		Vec3 p1 = Vec3.sMin(topCenter - topExtent, bottomCenter - bottomExtent);
		Vec3 p2 = Vec3.sMax(topCenter + topExtent, bottomCenter + bottomExtent);
		return new AABox(p1, p2);
	}
	// using Shape::GetWorldSpaceBounds;

	// See Shape::GetInnerRadius
	public override float GetInnerRadius() => mBottomRadius < mTopRadius ? mBottomRadius : mTopRadius;

	// See Shape::GetMassProperties
	public override MassProperties GetMassProperties()
	{
		AABox box = GetInertiaApproximation();

		MassProperties p = new();
		p.SetMassAndInertiaOfSolidBox(box.GetSize(), GetDensity());
		return p;
	}

	// See Shape::GetSurfaceNormal
	public override Vec3 GetSurfaceNormal(in SubShapeID subShapeID, Vec3Arg localSurfacePosition)
	{
		JPH.Assert(subShapeID.IsEmpty(), "Invalid subshape ID");

		// See: TaperedCapsuleShape.gliffy
		// We need to calculate ty and by in order to see if the position is on the top or bottom sphere
		// sin(alpha) = by / br = ty / tr
		// => by = sin(alpha) * br, ty = sin(alpha) * tr

		if (localSurfacePosition.GetY() > mTopCenter + mSinAlpha * mTopRadius)
			return (localSurfacePosition - new Vec3(0, mTopCenter, 0)).Normalized();
		else if (localSurfacePosition.GetY() < mBottomCenter + mSinAlpha * mBottomRadius)
			return (localSurfacePosition - new Vec3(0, mBottomCenter, 0)).Normalized();
		else
		{
			// Get perpendicular vector to the surface in the xz plane
			Vec3 perpendicular = new Vec3(localSurfacePosition.GetX(), 0, localSurfacePosition.GetZ()).NormalizedOr(Vec3.sAxisX());

			// We know that the perpendicular has length 1 and that it needs a y component where tan(alpha) = y / 1 in order to align it to the surface
			perpendicular.SetY(mTanAlpha);
			return perpendicular.Normalized();
		}
	}

	// See Shape::GetSupportingFace
	public override void GetSupportingFace(in SubShapeID subShapeID, Vec3Arg direction, Vec3Arg scale, Mat44Arg centerOfMassTransform, ref StaticArray<Vec3, Storage_32<Vec3>> vertices)
	{
		JPH.Assert(subShapeID.IsEmpty(), "Invalid subshape ID");
		JPH.Assert(IsValidScale(scale));

		// Check zero vector
		float len = direction.Length();
		if (len == 0.0f)
			return;

		// Get scaled tapered capsule
		Vec3 absScale = scale.Abs();
		float scaleXz = absScale.GetX();
		float scaleY = scale.GetY(); // The sign of y is important as it flips the tapered capsule
		Vec3 scaledTopCenter = new(0, scaleY * mTopCenter, 0);
		Vec3 scaledBottomCenter = new(0, scaleY * mBottomCenter, 0);
		float scaledTopRadius = scaleXz * mTopRadius;
		float scaledBottomRadius = scaleXz * mBottomRadius;

		// Get support point for top and bottom sphere in the opposite of inDirection (including convex radius)
		Vec3 supportTop = scaledTopCenter - (scaledTopRadius / len) * direction;
		Vec3 supportBottom = scaledBottomCenter - (scaledBottomRadius / len) * direction;

		// Get projection on inDirection
		float projTop = supportTop.Dot(direction);
		float projBottom = supportBottom.Dot(direction);

		// If projection is roughly equal then return line, otherwise we return nothing as there's only 1 point
		if (MathF.Abs(projTop - projBottom) < cCapsuleProjectionSlop * len)
		{
			vertices.Add(centerOfMassTransform * supportTop);
			vertices.Add(centerOfMassTransform * supportBottom);
		}
	}

	// See ConvexShape::GetSupportFunction
	public override Support? GetSupportFunction(ESupportMode mode, ref SupportBuffer buffer, Vec3Arg scale)
	{
		JPH.Assert(IsValidScale(scale));

		// Get scaled tapered capsule
		Vec3 absScale = scale.Abs();
		float scaleXz = absScale.GetX();
		float scaleY = scale.GetY(); // The sign of y is important as it flips the tapered capsule
		Vec3 scaledTopCenter = new(0, scaleY * mTopCenter, 0);
		Vec3 scaledBottomCenter = new(0, scaleY * mBottomCenter, 0);
		float scaledTopRadius = scaleXz * mTopRadius;
		float scaledBottomRadius = scaleXz * mBottomRadius;
		float scaledConvexRadius = scaleXz * mConvexRadius;

		switch (mode)
		{
		case ESupportMode.IncludeConvexRadius:
			return buffer.Construct<TaperedCapsule>().Init(scaledTopCenter, scaledBottomCenter, scaledTopRadius, scaledBottomRadius, 0.0f);

		case ESupportMode.ExcludeConvexRadius:
		case ESupportMode.Default:
			{
				// Get radii reduced by convex radius
				float tr = scaledTopRadius - scaledConvexRadius;
				float br = scaledBottomRadius - scaledConvexRadius;
				JPH.Assert(tr >= 0.0f && br >= 0.0f);
				JPH.Assert(tr == 0.0f || br == 0.0f, "Convex radius should be that of the smallest sphere");
				return buffer.Construct<TaperedCapsule>().Init(scaledTopCenter, scaledBottomCenter, tr, br, scaledConvexRadius);
			}
		}

		JPH.Assert(false);
		return null;
	}

	// See: Shape::CollideSoftBodyVertices
	public override void CollideSoftBodyVertices(Mat44Arg centerOfMassTransform, Vec3Arg scale, in CollideSoftBodyVertexIterator vertices, uint numVertices, int collidingShapeIndex)
	{
		JPH.Assert(IsValidScale(scale));

		Mat44 inverseTransform = centerOfMassTransform.InversedRotationTranslation();

		// Get scaled tapered capsule
		Vec3 absScale = scale.Abs();
		float scaleY = absScale.GetY();
		float scaleXz = absScale.GetX();
		Vec3 scaleYFlip = new(1, Sign(scale.GetY()), 1);
		Vec3 scaledTopCenter = new(0, scaleY * mTopCenter, 0);
		Vec3 scaledBottomCenter = new(0, scaleY * mBottomCenter, 0);
		float scaledTopRadius = scaleXz * mTopRadius;
		float scaledBottomRadius = scaleXz * mBottomRadius;

		for (CollideSoftBodyVertexIterator v = vertices, sbvEnd = vertices + (int)numVertices; v != sbvEnd; ++v)
			if (v.GetInvMass() > 0.0f)
			{
				Vec3 localPos = scaleYFlip * (inverseTransform * v.GetPosition());

				Vec3 position, normal;

				// If the vertex is inside the cone starting at the top center pointing along the y-axis with angle PI/2 - alpha then the closest point is on the top sphere
				// This corresponds to: Dot(y-axis, (local_pos - top_center) / |local_pos - top_center|) >= cos(PI/2 - alpha)
				// <=> (local_pos - top_center).y >= sin(alpha) * |local_pos - top_center|
				Vec3 topCenterToLocalPos = localPos - scaledTopCenter;
				float topCenterToLocalPosLen = topCenterToLocalPos.Length();
				if (topCenterToLocalPos.GetY() >= mSinAlpha * topCenterToLocalPosLen)
				{
					// Top sphere
					normal = topCenterToLocalPosLen != 0.0f ? topCenterToLocalPos / topCenterToLocalPosLen : Vec3.sAxisY();
					position = scaledTopCenter + scaledTopRadius * normal;
				}
				else
				{
					// If the vertex is outside the cone starting at the bottom center pointing along the y-axis with angle PI/2 - alpha then the closest point is on the bottom sphere
					// This corresponds to: Dot(y-axis, (local_pos - bottom_center) / |local_pos - bottom_center|) <= cos(PI/2 - alpha)
					// <=> (local_pos - bottom_center).y <= sin(alpha) * |local_pos - bottom_center|
					Vec3 bottomCenterToLocalPos = localPos - scaledBottomCenter;
					float bottomCenterToLocalPosLen = bottomCenterToLocalPos.Length();
					if (bottomCenterToLocalPos.GetY() <= mSinAlpha * bottomCenterToLocalPosLen)
					{
						// Bottom sphere
						normal = bottomCenterToLocalPosLen != 0.0f ? bottomCenterToLocalPos / bottomCenterToLocalPosLen : -Vec3.sAxisY();
					}
					else
					{
						// Tapered cylinder
						normal = new Vec3(localPos.GetX(), 0, localPos.GetZ()).NormalizedOr(Vec3.sAxisX());
						normal.SetY(mTanAlpha);
						normal = normal.NormalizedOr(Vec3.sAxisX());
					}
					position = scaledBottomCenter + scaledBottomRadius * normal;
				}

				Plane plane = Plane.sFromPointAndNormal(position, normal);
				float penetration = -plane.SignedDistance(localPos);
				if (v.UpdatePenetration(penetration))
				{
					// Need to flip the normal's y if capsule is flipped (this corresponds to flipping both the point and the normal around y)
					plane.SetNormal(scaleYFlip * plane.GetNormal());

					// Store collision
					v.SetCollision(plane.GetTransformed(centerOfMassTransform), collidingShapeIndex);
				}
			}
	}

#if JPH_DEBUG_RENDERER
	// See Shape::Draw
	public override void Draw(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3Arg inScale, ColorArg inColor, bool useMaterialColors, bool drawWireframe)
	{
		if (mGeometry == null)
		{
			SupportBuffer buffer = new SupportBuffer();
			Support? support = GetSupportFunction(ESupportMode.IncludeConvexRadius, ref buffer, Vec3.sOne());
			mGeometry = renderer.CreateTriangleGeometryForConvex((Vec3Arg direction) => support.GetSupport(direction));
		}

		// Preserve flip along y axis but make sure we're not inside out
		Vec3 scale = ScaleHelpers.IsInsideOut(inScale) ? inScale.FlipSign(-1, 1, 1) : inScale;
		RMat44 worldTransform = centerOfMassTransform * Mat44.sScale(scale);

		AABox bounds = base.GetWorldSpaceBounds(centerOfMassTransform, inScale);

		float lodScaleSq = Square(mTopRadius < mBottomRadius ? mBottomRadius : mTopRadius);

		Color color = useMaterialColors ? GetMaterial().GetDebugColor() : inColor;

		DebugRenderer.EDrawMode drawMode = drawWireframe ? DebugRenderer.EDrawMode.Wireframe : DebugRenderer.EDrawMode.Solid;

		renderer.DrawGeometry(worldTransform, bounds, lodScaleSq, color, mGeometry, DebugRenderer.ECullMode.CullBackFace, DebugRenderer.ECastShadow.On, drawMode);
	}
#endif // JPH_DEBUG_RENDERER

	// See Shape
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(mCenterOfMass);
		stream.Write(mTopRadius);
		stream.Write(mBottomRadius);
		stream.Write(mTopCenter);
		stream.Write(mBottomCenter);
		stream.Write(mConvexRadius);
		stream.Write(mSinAlpha);
		stream.Write(mTanAlpha);
	}

	// See Shape::GetStats
	public override Stats GetStats() => new Stats((size_t)Unsafe.SizeOf<TaperedCapsuleShape>(), 0);

	// See Shape::GetVolume
	public override float GetVolume() => GetLocalBounds().GetVolume(); // Volume is approximate!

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
		ref ShapeFunctions f = ref ShapeFunctions.sGet(EShapeSubType.TaperedCapsule);
		f.mConstruct = () => new TaperedCapsuleShape();
		f.mColor = Color.sGreen;
	}

	// See: Shape::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref mCenterOfMass);
		stream.Read(ref mTopRadius);
		stream.Read(ref mBottomRadius);
		stream.Read(ref mTopCenter);
		stream.Read(ref mBottomCenter);
		stream.Read(ref mConvexRadius);
		stream.Read(ref mSinAlpha);
		stream.Read(ref mTanAlpha);
	}

	// Class for GetSupportFunction
	private class TaperedCapsule : Support
	{
		// Port: the C++ constructor, run by GetSupportFunction on the object its SupportBuffer holds (the placement new)
		public TaperedCapsule Init(Vec3Arg topCenter, Vec3Arg bottomCenter, float topRadius, float bottomRadius, float convexRadius)
		{
			mTopCenter = topCenter;
			mBottomCenter = bottomCenter;
			mTopRadius = topRadius;
			mBottomRadius = bottomRadius;
			mConvexRadius = convexRadius;

			// static_assert(sizeof(TaperedCapsule) <= sizeof(SupportBuffer), "Buffer size too small");
			// JPH.Assert(IsAligned(this, alignof(TaperedCapsule)));
			return this;
		}

		public override Vec3 GetSupport(Vec3Arg direction)
		{
			// Check zero vector
			float len = direction.Length();
			if (len == 0.0f)
				return mTopCenter + new Vec3(0, mTopRadius, 0); // Return top

			// Check if the support of the top sphere or bottom sphere is bigger
			Vec3 supportTop = mTopCenter + (mTopRadius / len) * direction;
			Vec3 supportBottom = mBottomCenter + (mBottomRadius / len) * direction;
			// Port: branch free select (the C++ compiler emits a compare and bsl); GreaterThan is false for NaN like the scalar >
			Vector128<float> topBigger = Vector128.GreaterThan(Vector128.Create(supportTop.Dot(direction)), Vector128.Create(supportBottom.Dot(direction)));
			return Vector128.ConditionalSelect(topBigger, supportTop.mValue, supportBottom.mValue);
		}

		public override float GetConvexRadius() => mConvexRadius;

		private Vec3 mTopCenter;
		private Vec3 mBottomCenter;
		private float mTopRadius;
		private float mBottomRadius;
		private float mConvexRadius;
	}

	/// <summary>
	/// Returns box that approximates the inertia
	/// </summary>
	private AABox GetInertiaApproximation()
	{
		// TODO: For now the mass and inertia is that of a box
		float avgRadius = 0.5f * (mTopRadius + mBottomRadius);
		return new AABox(new Vec3(-avgRadius, mBottomCenter - mBottomRadius, -avgRadius), new Vec3(avgRadius, mTopCenter + mTopRadius, avgRadius));
	}

	private Vec3 mCenterOfMass = Vec3.sZero();
	private float mTopRadius = 0.0f;
	private float mBottomRadius = 0.0f;
	private float mTopCenter = 0.0f;
	private float mBottomCenter = 0.0f;
	private float mConvexRadius = 0.0f;
	private float mSinAlpha = 0.0f;
	private float mTanAlpha = 0.0f;

#if JPH_DEBUG_RENDERER
	private DebugRenderer.Geometry? mGeometry = null;
#endif // JPH_DEBUG_RENDERER
}
