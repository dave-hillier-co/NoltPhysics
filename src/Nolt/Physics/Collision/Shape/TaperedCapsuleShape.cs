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
	public TaperedCapsuleShapeSettings(float inHalfHeightOfTaperedCylinder, float inTopRadius, float inBottomRadius, PhysicsMaterial? inMaterial = null) : base(inMaterial)
	{
		mHalfHeightOfTaperedCylinder = inHalfHeightOfTaperedCylinder;
		mTopRadius = inTopRadius;
		mBottomRadius = inBottomRadius;
	}

	/// <summary>
	/// Check if the settings are valid
	/// </summary>
	public bool IsValid()
	{
		return mTopRadius > 0.0f && mBottomRadius > 0.0f && mHalfHeightOfTaperedCylinder >= 0.0f;
	}

	/// <summary>
	/// Checks if the settings of this tapered capsule make this shape a sphere
	/// </summary>
	public bool IsSphere()
	{
		return MathF.Abs(mTopRadius - mBottomRadius) >= 2.0f * mHalfHeightOfTaperedCylinder;
	}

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
					RotatedTranslatedShapeSettings rot_trans = new RotatedTranslatedShapeSettings(new Vec3(0, center, 0), Quat.sIdentity(), shape);
					mCachedResult = rot_trans.Create();
				}
				else
					mCachedResult.Set(shape);
			}
			else if (mTopRadius == mBottomRadius)
			{
				// Create capsule
				CapsuleShapeSettings settings = new CapsuleShapeSettings(mHalfHeightOfTaperedCylinder, mTopRadius, mMaterial);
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

	public TaperedCapsuleShape(TaperedCapsuleShapeSettings inSettings, ref Result<Shape> outResult) : base(EShapeSubType.TaperedCapsule, inSettings, out outResult)
	{
		mTopRadius = inSettings.mTopRadius;
		mBottomRadius = inSettings.mBottomRadius;

		if (mTopRadius <= 0.0f)
		{
			outResult.SetError("Invalid top radius");
			return;
		}

		if (mBottomRadius <= 0.0f)
		{
			outResult.SetError("Invalid bottom radius");
			return;
		}

		if (inSettings.mHalfHeightOfTaperedCylinder <= 0.0f)
		{
			outResult.SetError("Invalid height");
			return;
		}

		// If this goes off one of the sphere ends falls totally inside the other and you should use a sphere instead
		if (inSettings.IsSphere())
		{
			outResult.SetError("One sphere embedded in other sphere, please use sphere shape instead");
			return;
		}

		// Approximation: The center of mass is exactly half way between the top and bottom cap of the tapered capsule
		mTopCenter = inSettings.mHalfHeightOfTaperedCylinder + 0.5f * (mBottomRadius - mTopRadius);
		mBottomCenter = -inSettings.mHalfHeightOfTaperedCylinder + 0.5f * (mBottomRadius - mTopRadius);

		// Calculate center of mass
		mCenterOfMass = new Vec3(0, inSettings.mHalfHeightOfTaperedCylinder - mTopCenter, 0);

		// Calculate convex radius
		mConvexRadius = mBottomRadius < mTopRadius ? mBottomRadius : mTopRadius;
		JPH.Assert(mConvexRadius > 0.0f);

		// Calculate the sin and tan of the angle that the cone surface makes with the Y axis
		// See: TaperedCapsuleShape.gliffy
		mSinAlpha = (mBottomRadius - mTopRadius) / (mTopCenter - mBottomCenter);
		JPH.Assert(mSinAlpha > -1.0f && mSinAlpha < 1.0f);
		mTanAlpha = mSinAlpha / Sqrt(1.0f - Square(mSinAlpha));

		outResult.Set(this);
	}

	/// <summary>
	/// Get top radius of the tapered capsule
	/// </summary>
	public float GetTopRadius()
	{
		return mTopRadius;
	}

	/// <summary>
	/// Get bottom radius of the tapered capsule
	/// </summary>
	public float GetBottomRadius()
	{
		return mBottomRadius;
	}

	/// <summary>
	/// Get half height between the top and bottom sphere center
	/// </summary>
	public float GetHalfHeight()
	{
		return 0.5f * (mTopCenter - mBottomCenter);
	}

	// See Shape::GetCenterOfMass
	public override Vec3 GetCenterOfMass()
	{
		return mCenterOfMass;
	}

	// See Shape::GetLocalBounds
	public override AABox GetLocalBounds()
	{
		float max_radius = mTopRadius < mBottomRadius ? mBottomRadius : mTopRadius;
		return new AABox(new Vec3(-max_radius, mBottomCenter - mBottomRadius, -max_radius), new Vec3(max_radius, mTopCenter + mTopRadius, max_radius));
	}

	// See Shape::GetWorldSpaceBounds
	public override AABox GetWorldSpaceBounds(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale)
	{
		JPH.Assert(IsValidScale(inScale));

		Vec3 abs_scale = inScale.Abs();
		float scale_xz = abs_scale.GetX();
		float scale_y = inScale.GetY(); // The sign of y is important as it flips the tapered capsule
		Vec3 bottom_extent = Vec3.sReplicate(scale_xz * mBottomRadius);
		Vec3 bottom_center = inCenterOfMassTransform * new Vec3(0, scale_y * mBottomCenter, 0);
		Vec3 top_extent = Vec3.sReplicate(scale_xz * mTopRadius);
		Vec3 top_center = inCenterOfMassTransform * new Vec3(0, scale_y * mTopCenter, 0);
		Vec3 p1 = Vec3.sMin(top_center - top_extent, bottom_center - bottom_extent);
		Vec3 p2 = Vec3.sMax(top_center + top_extent, bottom_center + bottom_extent);
		return new AABox(p1, p2);
	}
	// using Shape::GetWorldSpaceBounds;

	// See Shape::GetInnerRadius
	public override float GetInnerRadius()
	{
		return mBottomRadius < mTopRadius ? mBottomRadius : mTopRadius;
	}

	// See Shape::GetMassProperties
	public override MassProperties GetMassProperties()
	{
		AABox box = GetInertiaApproximation();

		MassProperties p = new MassProperties();
		p.SetMassAndInertiaOfSolidBox(box.GetSize(), GetDensity());
		return p;
	}

	// See Shape::GetSurfaceNormal
	public override Vec3 GetSurfaceNormal(in SubShapeID inSubShapeID, Vec3Arg inLocalSurfacePosition)
	{
		JPH.Assert(inSubShapeID.IsEmpty(), "Invalid subshape ID");

		// See: TaperedCapsuleShape.gliffy
		// We need to calculate ty and by in order to see if the position is on the top or bottom sphere
		// sin(alpha) = by / br = ty / tr
		// => by = sin(alpha) * br, ty = sin(alpha) * tr

		if (inLocalSurfacePosition.GetY() > mTopCenter + mSinAlpha * mTopRadius)
			return (inLocalSurfacePosition - new Vec3(0, mTopCenter, 0)).Normalized();
		else if (inLocalSurfacePosition.GetY() < mBottomCenter + mSinAlpha * mBottomRadius)
			return (inLocalSurfacePosition - new Vec3(0, mBottomCenter, 0)).Normalized();
		else
		{
			// Get perpendicular vector to the surface in the xz plane
			Vec3 perpendicular = new Vec3(inLocalSurfacePosition.GetX(), 0, inLocalSurfacePosition.GetZ()).NormalizedOr(Vec3.sAxisX());

			// We know that the perpendicular has length 1 and that it needs a y component where tan(alpha) = y / 1 in order to align it to the surface
			perpendicular.SetY(mTanAlpha);
			return perpendicular.Normalized();
		}
	}

	// See Shape::GetSupportingFace
	public override void GetSupportingFace(in SubShapeID inSubShapeID, Vec3Arg inDirection, Vec3Arg inScale, Mat44Arg inCenterOfMassTransform, ref StaticArray<Vec3, Storage_32<Vec3>> outVertices)
	{
		JPH.Assert(inSubShapeID.IsEmpty(), "Invalid subshape ID");
		JPH.Assert(IsValidScale(inScale));

		// Check zero vector
		float len = inDirection.Length();
		if (len == 0.0f)
			return;

		// Get scaled tapered capsule
		Vec3 abs_scale = inScale.Abs();
		float scale_xz = abs_scale.GetX();
		float scale_y = inScale.GetY(); // The sign of y is important as it flips the tapered capsule
		Vec3 scaled_top_center = new Vec3(0, scale_y * mTopCenter, 0);
		Vec3 scaled_bottom_center = new Vec3(0, scale_y * mBottomCenter, 0);
		float scaled_top_radius = scale_xz * mTopRadius;
		float scaled_bottom_radius = scale_xz * mBottomRadius;

		// Get support point for top and bottom sphere in the opposite of inDirection (including convex radius)
		Vec3 support_top = scaled_top_center - (scaled_top_radius / len) * inDirection;
		Vec3 support_bottom = scaled_bottom_center - (scaled_bottom_radius / len) * inDirection;

		// Get projection on inDirection
		float proj_top = support_top.Dot(inDirection);
		float proj_bottom = support_bottom.Dot(inDirection);

		// If projection is roughly equal then return line, otherwise we return nothing as there's only 1 point
		if (MathF.Abs(proj_top - proj_bottom) < cCapsuleProjectionSlop * len)
		{
			outVertices.Add(inCenterOfMassTransform * support_top);
			outVertices.Add(inCenterOfMassTransform * support_bottom);
		}
	}

	// See ConvexShape::GetSupportFunction
	public override Support? GetSupportFunction(ESupportMode inMode, ref SupportBuffer inBuffer, Vec3Arg inScale)
	{
		JPH.Assert(IsValidScale(inScale));

		// Get scaled tapered capsule
		Vec3 abs_scale = inScale.Abs();
		float scale_xz = abs_scale.GetX();
		float scale_y = inScale.GetY(); // The sign of y is important as it flips the tapered capsule
		Vec3 scaled_top_center = new Vec3(0, scale_y * mTopCenter, 0);
		Vec3 scaled_bottom_center = new Vec3(0, scale_y * mBottomCenter, 0);
		float scaled_top_radius = scale_xz * mTopRadius;
		float scaled_bottom_radius = scale_xz * mBottomRadius;
		float scaled_convex_radius = scale_xz * mConvexRadius;

		switch (inMode)
		{
		case ESupportMode.IncludeConvexRadius:
			return inBuffer.Construct<TaperedCapsule>().Init(scaled_top_center, scaled_bottom_center, scaled_top_radius, scaled_bottom_radius, 0.0f);

		case ESupportMode.ExcludeConvexRadius:
		case ESupportMode.Default:
			{
				// Get radii reduced by convex radius
				float tr = scaled_top_radius - scaled_convex_radius;
				float br = scaled_bottom_radius - scaled_convex_radius;
				JPH.Assert(tr >= 0.0f && br >= 0.0f);
				JPH.Assert(tr == 0.0f || br == 0.0f, "Convex radius should be that of the smallest sphere");
				return inBuffer.Construct<TaperedCapsule>().Init(scaled_top_center, scaled_bottom_center, tr, br, scaled_convex_radius);
			}
		}

		JPH.Assert(false);
		return null;
	}

	// See: Shape::CollideSoftBodyVertices
	public override void CollideSoftBodyVertices(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale, in CollideSoftBodyVertexIterator inVertices, uint inNumVertices, int inCollidingShapeIndex)
	{
		JPH.Assert(IsValidScale(inScale));

		Mat44 inverse_transform = inCenterOfMassTransform.InversedRotationTranslation();

		// Get scaled tapered capsule
		Vec3 abs_scale = inScale.Abs();
		float scale_y = abs_scale.GetY();
		float scale_xz = abs_scale.GetX();
		Vec3 scale_y_flip = new Vec3(1, Sign(inScale.GetY()), 1);
		Vec3 scaled_top_center = new Vec3(0, scale_y * mTopCenter, 0);
		Vec3 scaled_bottom_center = new Vec3(0, scale_y * mBottomCenter, 0);
		float scaled_top_radius = scale_xz * mTopRadius;
		float scaled_bottom_radius = scale_xz * mBottomRadius;

		for (CollideSoftBodyVertexIterator v = inVertices, sbv_end = inVertices + (int)inNumVertices; v != sbv_end; ++v)
			if (v.GetInvMass() > 0.0f)
			{
				Vec3 local_pos = scale_y_flip * (inverse_transform * v.GetPosition());

				Vec3 position, normal;

				// If the vertex is inside the cone starting at the top center pointing along the y-axis with angle PI/2 - alpha then the closest point is on the top sphere
				// This corresponds to: Dot(y-axis, (local_pos - top_center) / |local_pos - top_center|) >= cos(PI/2 - alpha)
				// <=> (local_pos - top_center).y >= sin(alpha) * |local_pos - top_center|
				Vec3 top_center_to_local_pos = local_pos - scaled_top_center;
				float top_center_to_local_pos_len = top_center_to_local_pos.Length();
				if (top_center_to_local_pos.GetY() >= mSinAlpha * top_center_to_local_pos_len)
				{
					// Top sphere
					normal = top_center_to_local_pos_len != 0.0f ? top_center_to_local_pos / top_center_to_local_pos_len : Vec3.sAxisY();
					position = scaled_top_center + scaled_top_radius * normal;
				}
				else
				{
					// If the vertex is outside the cone starting at the bottom center pointing along the y-axis with angle PI/2 - alpha then the closest point is on the bottom sphere
					// This corresponds to: Dot(y-axis, (local_pos - bottom_center) / |local_pos - bottom_center|) <= cos(PI/2 - alpha)
					// <=> (local_pos - bottom_center).y <= sin(alpha) * |local_pos - bottom_center|
					Vec3 bottom_center_to_local_pos = local_pos - scaled_bottom_center;
					float bottom_center_to_local_pos_len = bottom_center_to_local_pos.Length();
					if (bottom_center_to_local_pos.GetY() <= mSinAlpha * bottom_center_to_local_pos_len)
					{
						// Bottom sphere
						normal = bottom_center_to_local_pos_len != 0.0f ? bottom_center_to_local_pos / bottom_center_to_local_pos_len : -Vec3.sAxisY();
					}
					else
					{
						// Tapered cylinder
						normal = new Vec3(local_pos.GetX(), 0, local_pos.GetZ()).NormalizedOr(Vec3.sAxisX());
						normal.SetY(mTanAlpha);
						normal = normal.NormalizedOr(Vec3.sAxisX());
					}
					position = scaled_bottom_center + scaled_bottom_radius * normal;
				}

				Plane plane = Plane.sFromPointAndNormal(position, normal);
				float penetration = -plane.SignedDistance(local_pos);
				if (v.UpdatePenetration(penetration))
				{
					// Need to flip the normal's y if capsule is flipped (this corresponds to flipping both the point and the normal around y)
					plane.SetNormal(scale_y_flip * plane.GetNormal());

					// Store collision
					v.SetCollision(plane.GetTransformed(inCenterOfMassTransform), inCollidingShapeIndex);
				}
			}
	}

#if JPH_DEBUG_RENDERER
	// See Shape::Draw
	public override void Draw(DebugRenderer inRenderer, RMat44Arg inCenterOfMassTransform, Vec3Arg inScale, ColorArg inColor, bool inUseMaterialColors, bool inDrawWireframe)
	{
		if (mGeometry == null)
		{
			SupportBuffer buffer = new SupportBuffer();
			Support? support = GetSupportFunction(ESupportMode.IncludeConvexRadius, ref buffer, Vec3.sOne());
			mGeometry = inRenderer.CreateTriangleGeometryForConvex((Vec3Arg inDirection) => support.GetSupport(inDirection));
		}

		// Preserve flip along y axis but make sure we're not inside out
		Vec3 scale = ScaleHelpers.IsInsideOut(inScale) ? inScale.FlipSign(-1, 1, 1) : inScale;
		RMat44 world_transform = inCenterOfMassTransform * Mat44.sScale(scale);

		AABox bounds = base.GetWorldSpaceBounds(inCenterOfMassTransform, inScale);

		float lod_scale_sq = Square(mTopRadius < mBottomRadius ? mBottomRadius : mTopRadius);

		Color color = inUseMaterialColors ? GetMaterial().GetDebugColor() : inColor;

		DebugRenderer.EDrawMode draw_mode = inDrawWireframe ? DebugRenderer.EDrawMode.Wireframe : DebugRenderer.EDrawMode.Solid;

		inRenderer.DrawGeometry(world_transform, bounds, lod_scale_sq, color, mGeometry, DebugRenderer.ECullMode.CullBackFace, DebugRenderer.ECastShadow.On, draw_mode);
	}
#endif // JPH_DEBUG_RENDERER

	// See Shape
	public override void SaveBinaryState(StreamOut inStream)
	{
		base.SaveBinaryState(inStream);

		inStream.Write(mCenterOfMass);
		inStream.Write(mTopRadius);
		inStream.Write(mBottomRadius);
		inStream.Write(mTopCenter);
		inStream.Write(mBottomCenter);
		inStream.Write(mConvexRadius);
		inStream.Write(mSinAlpha);
		inStream.Write(mTanAlpha);
	}

	// See Shape::GetStats
	public override Stats GetStats()
	{
		return new Stats((size_t)Unsafe.SizeOf<TaperedCapsuleShape>(), 0);
	}

	// See Shape::GetVolume
	public override float GetVolume()
	{
		return GetLocalBounds().GetVolume(); // Volume is approximate!
	}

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
		ref ShapeFunctions f = ref ShapeFunctions.sGet(EShapeSubType.TaperedCapsule);
		f.mConstruct = () => new TaperedCapsuleShape();
		f.mColor = Color.sGreen;
	}

	// See: Shape::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn inStream)
	{
		base.RestoreBinaryState(inStream);

		inStream.Read(ref mCenterOfMass);
		inStream.Read(ref mTopRadius);
		inStream.Read(ref mBottomRadius);
		inStream.Read(ref mTopCenter);
		inStream.Read(ref mBottomCenter);
		inStream.Read(ref mConvexRadius);
		inStream.Read(ref mSinAlpha);
		inStream.Read(ref mTanAlpha);
	}

	// Class for GetSupportFunction
	private class TaperedCapsule : Support
	{
		// Port: the C++ constructor, run by GetSupportFunction on the object its SupportBuffer holds (the placement new)
		public TaperedCapsule Init(Vec3Arg inTopCenter, Vec3Arg inBottomCenter, float inTopRadius, float inBottomRadius, float inConvexRadius)
		{
			mTopCenter = inTopCenter;
			mBottomCenter = inBottomCenter;
			mTopRadius = inTopRadius;
			mBottomRadius = inBottomRadius;
			mConvexRadius = inConvexRadius;

			// static_assert(sizeof(TaperedCapsule) <= sizeof(SupportBuffer), "Buffer size too small");
			// JPH.Assert(IsAligned(this, alignof(TaperedCapsule)));
			return this;
		}

		public override Vec3 GetSupport(Vec3Arg inDirection)
		{
			// Check zero vector
			float len = inDirection.Length();
			if (len == 0.0f)
				return mTopCenter + new Vec3(0, mTopRadius, 0); // Return top

			// Check if the support of the top sphere or bottom sphere is bigger
			Vec3 support_top = mTopCenter + (mTopRadius / len) * inDirection;
			Vec3 support_bottom = mBottomCenter + (mBottomRadius / len) * inDirection;
			// Port: branch free select (the C++ compiler emits a compare and bsl); GreaterThan is false for NaN like the scalar >
			Vector128<float> top_bigger = Vector128.GreaterThan(Vector128.Create(support_top.Dot(inDirection)), Vector128.Create(support_bottom.Dot(inDirection)));
			return Vector128.ConditionalSelect(top_bigger, support_top.mValue, support_bottom.mValue);
		}

		public override float GetConvexRadius()
		{
			return mConvexRadius;
		}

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
		float avg_radius = 0.5f * (mTopRadius + mBottomRadius);
		return new AABox(new Vec3(-avg_radius, mBottomCenter - mBottomRadius, -avg_radius), new Vec3(avg_radius, mTopCenter + mTopRadius, avg_radius));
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
