// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Class that constructs a TaperedCylinderShape
/// </summary>
public sealed class TaperedCylinderShapeSettings : ConvexShapeSettings
{
	// Default constructor for deserialization
	public TaperedCylinderShapeSettings() { }

	/// <summary>
	/// Create a tapered cylinder centered around the origin with bottom at (0, -inHalfHeightOfTaperedCylinder, 0) with radius inBottomRadius and top at (0, inHalfHeightOfTaperedCylinder, 0) with radius inTopRadius
	/// </summary>
	public TaperedCylinderShapeSettings(float inHalfHeightOfTaperedCylinder, float inTopRadius, float inBottomRadius, float inConvexRadius = cDefaultConvexRadius, PhysicsMaterial inMaterial = null) : base(inMaterial)
	{
		mHalfHeight = inHalfHeightOfTaperedCylinder;
		mTopRadius = inTopRadius;
		mBottomRadius = inBottomRadius;
		mConvexRadius = inConvexRadius;
	}

	/// <summary>
	/// Create a shape according to the settings specified by this object.
	/// Note that this will return a CylinderShape if top and bottom radii are equal.
	/// </summary>
	public override Result<Shape> Create()
	{
		if (mCachedResult.IsEmpty())
		{
			Shape shape;
			if (mTopRadius == mBottomRadius)
			{
				// Convert to regular cylinder
				var settings = new CylinderShapeSettings(mHalfHeight, mTopRadius, mConvexRadius, mMaterial);
				shape = new CylinderShape(settings, mCachedResult);
			}
			else
			{
				// Normal tapered cylinder shape
				shape = new TaperedCylinderShape(this, ref mCachedResult);
			}
		}
		return mCachedResult;
	}

	[Serialize(0)]
	public float mHalfHeight = 0.0f;
	[Serialize(1)]
	public float mTopRadius = 0.0f;
	[Serialize(2)]
	public float mBottomRadius = 0.0f;
	[Serialize(3)]
	public float mConvexRadius = 0.0f;
}

/// <summary>
/// A cylinder with different top and bottom radii
/// </summary>
public sealed class TaperedCylinderShape : ConvexShape
{
	/// <summary>
	/// Constructor
	/// </summary>
	public TaperedCylinderShape() : base(EShapeSubType.TaperedCylinder) { }

	public TaperedCylinderShape(TaperedCylinderShapeSettings inSettings, ref Result<Shape> outResult) : base(EShapeSubType.TaperedCylinder, inSettings, outResult)
	{
		mTopRadius = inSettings.mTopRadius;
		mBottomRadius = inSettings.mBottomRadius;
		mConvexRadius = (((inSettings.mBottomRadius < inSettings.mTopRadius) ? inSettings.mBottomRadius : inSettings.mTopRadius) < inSettings.mConvexRadius ? ((inSettings.mBottomRadius < inSettings.mTopRadius) ? inSettings.mBottomRadius : inSettings.mTopRadius) : inSettings.mConvexRadius);

		if (mTopRadius < 0.0f)
		{
			outResult.SetError("Invalid top radius");
			return;
		}

		if (mBottomRadius < 0.0f)
		{
			outResult.SetError("Invalid bottom radius");
			return;
		}

		if (mConvexRadius < 0.0f)
		{
			outResult.SetError("Invalid convex radius");
			return;
		}

		if (inSettings.mHalfHeight <= 0.0f)
		{
			outResult.SetError("Invalid height");
			return;
		}

		// Calculate the center of mass (using wxMaxima).
		// Radius of cross section for tapered cylinder from 0 to h:
		// r(x):=br+x*(tr-br)/h;
		// Area:
		// area(x):=%pi*r(x)^2;
		// Total volume of cylinder:
		// volume(h):=integrate(area(x),x,0,h);
		// Center of mass:
		// com(br,tr,h):=integrate(x*area(x),x,0,h)/volume(h);
		// Results:
		// ratsimp(com(br,tr,h),br,bt);
		// Non-tapered cylinder should have com = 0.5:
		// ratsimp(com(r,r,h));
		// Cone with tip at origin and height h should have com = 3/4 h
		// ratsimp(com(0,r,h));
		float h = 2.0f * inSettings.mHalfHeight;
		float tr = mTopRadius;
		float tr2 = Square(tr);
		float br = mBottomRadius;
		float br2 = Square(br);
		float com = h * (3 * tr2 + 2 * br * tr + br2) / (4.0f * (tr2 + br * tr + br2));
		mTop = h - com;
		mBottom = -com;

		outResult.Set(this);
	}

	/// <summary>
	/// Get top radius of the tapered cylinder
	/// </summary>
	public float GetTopRadius() { return mTopRadius; }

	/// <summary>
	/// Get bottom radius of the tapered cylinder
	/// </summary>
	public float GetBottomRadius() { return mBottomRadius; }

	/// <summary>
	/// Get convex radius of the tapered cylinder
	/// </summary>
	public float GetConvexRadius() { return mConvexRadius; }

	/// <summary>
	/// Get half height of the tapered cylinder
	/// </summary>
	public float GetHalfHeight() { return 0.5f * (mTop - mBottom); }

	// See Shape::GetCenterOfMass
	public override Vec3 GetCenterOfMass() { return new Vec3(0, -0.5f * (mTop + mBottom), 0); }

	// See Shape::GetLocalBounds
	public override AABox GetLocalBounds()
	{
		float max_radius = (mTopRadius < mBottomRadius ? mBottomRadius : mTopRadius);
		return new AABox(new Vec3(-max_radius, mBottom, -max_radius), new Vec3(max_radius, mTop, max_radius));
	}

	// See Shape::GetInnerRadius
	public override float GetInnerRadius() { return (mBottomRadius < mTopRadius ? mBottomRadius : mTopRadius); }

	// See Shape::GetMassProperties
	public override MassProperties GetMassProperties()
	{
		MassProperties p = new MassProperties();

		// Calculate mass
		float density = GetDensity();
		p.mMass = GetVolume() * density;

		// Calculate inertia of a tapered cylinder (using wxMaxima)
		// Radius:
		// r(x):=br+(x-b)*(tr-br)/(t-b);
		// Where t=top, b=bottom, tr=top radius, br=bottom radius
		// Area of the cross section of the cylinder at x:
		// area(x):=%pi*r(x)^2;
		// Inertia x slice at x (using inertia of a solid disc, see https://en.wikipedia.org/wiki/List_of_moments_of_inertia, note needs to be multiplied by density):
		// dix(x):=area(x)*r(x)^2/4;
		// Inertia y slice at y (note needs to be multiplied by density)
		// diy(x):=area(x)*r(x)^2/2;
		// Volume:
		// volume(b,t):=integrate(area(x),x,b,t);
		// The constant density (note that we have this through GetDensity() so we'll use that instead):
		// density(b,t):=m/volume(b,t);
		// Inertia tensor element xx, note that we use the parallel axis theorem to move the inertia: Ixx' = Ixx + m translation^2, also note we multiply by density here:
		// Ixx(br,tr,b,t):=integrate(dix(x)+area(x)*x^2,x,b,t)*density(b,t);
		// Inertia tensor element yy:
		// Iyy(br,tr,b,t):=integrate(diy(x),x,b,t)*density(b,t);
		// Note that we can simplify Ixx by using:
		// Ixx_delta(br,tr,b,t):=Ixx(br,tr,b,t)-Iyy(br,tr,b,t)/2;
		// For a cylinder this formula matches what is listed on the wiki:
		// factor(Ixx(r,r,-h/2,h/2));
		// factor(Iyy(r,r,-h/2,h/2));
		// For a cone with tip at origin too:
		// factor(Ixx(0,r,0,h));
		// factor(Iyy(0,r,0,h));
		// Now for the tapered cylinder:
		// rat(Ixx(br,tr,b,t),br,bt);
		// rat(Iyy(br,tr,b,t),br,bt);
		// rat(Ixx_delta(br,tr,b,t),br,bt);
		float t = mTop;
		float t2 = Square(t);
		float t3 = t * t2;

		float b = mBottom;
		float b2 = Square(b);
		float b3 = b * b2;

		float br = mBottomRadius;
		float br2 = Square(br);
		float br3 = br * br2;
		float br4 = Square(br2);

		float tr = mTopRadius;
		float tr2 = Square(tr);
		float tr3 = tr * tr2;
		float tr4 = Square(tr2);

		float inertia_y = (JPH_PI / 10.0f) * density * (t - b) * (br4 + tr * br3 + tr2 * br2 + tr3 * br + tr4);
		float inertia_x_delta = (JPH_PI / 30.0f) * density * ((t3 + 2 * b * t2 + 3 * b2 * t - 6 * b3) * br2 + (3 * t3 + b * t2 - b2 * t - 3 * b3) * tr * br + (6 * t3 - 3 * b * t2 - 2 * b2 * t - b3) * tr2);
		float inertia_x = inertia_x_delta + inertia_y / 2;
		float inertia_z = inertia_x;
		p.mInertia = Mat44.sScale(new Vec3(inertia_x, inertia_y, inertia_z));
		return p;
	}

	// See Shape::GetSurfaceNormal
	public override Vec3 GetSurfaceNormal(in SubShapeID inSubShapeID, Vec3Arg inLocalSurfacePosition)
	{
		JPH.Assert(inSubShapeID.IsEmpty(), "Invalid subshape ID");

		float cEpsilon = 1.0e-5f;

		if (inLocalSurfacePosition.GetY() > mTop - cEpsilon)
			return new Vec3(0, 1, 0);
		else if (inLocalSurfacePosition.GetY() < mBottom + cEpsilon)
			return new Vec3(0, -1, 0);
		else
			return sCalculateSideNormal(sCalculateSideNormalXZ(inLocalSurfacePosition), mTop, mBottom, mTopRadius, mBottomRadius);
	}

	// See Shape::GetSupportingFace
	// PORT-TODO(type): SupportingFace is not in the brief's type list; the Array<T> mapping (Add) is assumed
	public override void GetSupportingFace(in SubShapeID inSubShapeID, Vec3Arg inDirection, Vec3Arg inScale, Mat44Arg inCenterOfMassTransform, ref SupportingFace outVertices)
	{
		JPH.Assert(inSubShapeID.IsEmpty(), "Invalid subshape ID");
		JPH.Assert(IsValidScale(inScale));

		// Get scaled tapered cylinder
		float top, bottom, top_radius, bottom_radius, convex_radius;
		GetScaled(inScale, out top, out bottom, out top_radius, out bottom_radius, out convex_radius);

		// Get the normal of the side of the cylinder
		Vec3 normal_xz = sCalculateSideNormalXZ(-inDirection);
		Vec3 normal = sCalculateSideNormal(normal_xz, top, bottom, top_radius, bottom_radius);

		float cMinRadius = 1.0e-3f;

		// Check if the normal is closer to the side than to the top or bottom
		if (MathF.Abs(normal.Dot(inDirection)) > MathF.Abs(inDirection.GetY()))
		{
			// Return the side of the cylinder
			outVertices.Add(inCenterOfMassTransform * (normal_xz * top_radius + new Vec3(0, top, 0)));
			outVertices.Add(inCenterOfMassTransform * (normal_xz * bottom_radius + new Vec3(0, bottom, 0)));
		}
		else
		{
			// When the inDirection is more than 5 degrees from vertical, align the vertices so that 1 of the vertices
			// points towards inDirection in the XZ plane. This ensures that we always have a vertex towards max penetration depth.
			Mat44 transform = inCenterOfMassTransform;
			Vec4 base_x = new Vec4(inDirection.GetX(), 0, inDirection.GetZ(), 0);
			float xz_sq = base_x.LengthSq();
			float y_sq = Square(inDirection.GetY());
			if (xz_sq > 0.00765427f * y_sq)
			{
				base_x /= Sqrt(xz_sq);
				Vec4 base_z = base_x.Swizzle(SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W) * new Vec4(-1, 0, 1, 0);
				transform = transform * new Mat44(base_x, new Vec4(0, 1, 0, 0), base_z, new Vec4(0, 0, 0, 1));
			}

			if (inDirection.GetY() < 0.0f)
			{
				// Top of the cylinder
				if (top_radius > cMinRadius)
				{
					Vec3 top_3d = new Vec3(0, top, 0);
					foreach (Vec3 v in cTaperedCylinderFace)
						outVertices.Add(transform * (top_radius * v + top_3d));
				}
			}
			else
			{
				// Bottom of the cylinder
				if (bottom_radius > cMinRadius)
				{
					Vec3 bottom_3d = new Vec3(0, bottom, 0);
					for (int v = cTaperedCylinderFace.Length - 1; v >= 0; --v)
						outVertices.Add(transform * (bottom_radius * cTaperedCylinderFace[v] + bottom_3d));
				}
			}
		}
	}

	// See ConvexShape::GetSupportFunction
	public override Support GetSupportFunction(ESupportMode inMode, ref SupportBuffer inBuffer, Vec3Arg inScale)
	{
		JPH.Assert(IsValidScale(inScale));

		// Get scaled tapered cylinder
		float top, bottom, top_radius, bottom_radius, convex_radius;
		GetScaled(inScale, out top, out bottom, out top_radius, out bottom_radius, out convex_radius);

		switch (inMode)
		{
		case ESupportMode.IncludeConvexRadius:
		case ESupportMode.Default:
			// PORT-TODO(memory): placement new constructs the support object in inBuffer
			return new TaperedCylinder(top, bottom, top_radius, bottom_radius, 0.0f);

		case ESupportMode.ExcludeConvexRadius:
			// PORT-TODO(memory): placement new constructs the support object in inBuffer
			return new TaperedCylinder(top - convex_radius, bottom + convex_radius, top_radius - convex_radius, bottom_radius - convex_radius, convex_radius);
		}

		JPH.Assert(false);
		return null;
	}

	// See: Shape::CollidePoint
	// PORT-TODO(other): the source default is a default-constructed ShapeFilter, which a C# default parameter cannot express; null is used here
	public override void CollidePoint(Vec3Arg inPoint, in SubShapeIDCreator inSubShapeIDCreator, ref CollidePointCollector ioCollector, ShapeFilter inShapeFilter = null)
	{
		// Test shape filter
		if (!inShapeFilter.ShouldCollide(this, inSubShapeIDCreator.GetID()))
			return;

		// Check if the point is in the tapered cylinder
		if (inPoint.GetY() >= mBottom && inPoint.GetY() <= mTop // Within height
			&& Square(inPoint.GetX()) + Square(inPoint.GetZ()) <= Square(mBottomRadius + (inPoint.GetY() - mBottom) * (mTopRadius - mBottomRadius) / (mTop - mBottom))) // Within the radius
			// PORT-TODO(other): braced initialisation of CollidePointResult; the constructor form assumes a matching constructor
			ioCollector.AddHit(new CollidePointResult(TransformedShape.sGetBodyID(ioCollector.GetContext()), inSubShapeIDCreator.GetID()));
	}

	// See: Shape::CollideSoftBodyVertices
	public override void CollideSoftBodyVertices(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale, in CollideSoftBodyVertexIterator inVertices, uint inNumVertices, int inCollidingShapeIndex)
	{
		JPH.Assert(IsValidScale(inScale));

		Mat44 inverse_transform = inCenterOfMassTransform.InversedRotationTranslation();

		// Get scaled tapered cylinder
		float top, bottom, top_radius, bottom_radius, convex_radius;
		GetScaled(inScale, out top, out bottom, out top_radius, out bottom_radius, out convex_radius);
		Vec3 top_3d = new Vec3(0, top, 0);
		Vec3 bottom_3d = new Vec3(0, bottom, 0);

		for (CollideSoftBodyVertexIterator v = inVertices, sbv_end = inVertices + inNumVertices; v != sbv_end; ++v)
			if (v.GetInvMass() > 0.0f)
			{
				Vec3 local_pos = inverse_transform * v.GetPosition();

				// Calculate penetration into side surface
				Vec3 normal_xz = sCalculateSideNormalXZ(local_pos);
				Vec3 side_normal = sCalculateSideNormal(normal_xz, top, bottom, top_radius, bottom_radius);
				Vec3 side_support_top = normal_xz * top_radius + top_3d;
				float side_penetration = (side_support_top - local_pos).Dot(side_normal);

				// Calculate penetration into top and bottom plane
				float top_penetration = top - local_pos.GetY();
				float bottom_penetration = local_pos.GetY() - bottom;
				float min_top_bottom_penetration = (bottom_penetration < top_penetration ? bottom_penetration : top_penetration);

				Vec3 point, normal;
				if (side_penetration < 0.0f || min_top_bottom_penetration < 0.0f)
				{
					// We're outside the cylinder
					// Calculate the closest point on the line segment from bottom to top support point:
					// closest_point = bottom + fraction * (top - bottom) / |top - bottom|^2
					Vec3 side_support_bottom = normal_xz * bottom_radius + bottom_3d;
					Vec3 bottom_to_top = side_support_top - side_support_bottom;
					float fraction = (local_pos - side_support_bottom).Dot(bottom_to_top);

					// Calculate the distance to the axis of the cylinder
					float distance_to_axis = normal_xz.Dot(local_pos);
					bool inside_top_radius = distance_to_axis <= top_radius;
					bool inside_bottom_radius = distance_to_axis <= bottom_radius;

					/*
						Regions of tapered cylinder (side view):

							_  B |       |
							 --_ |   A   |
								 t-------+
						   C    /         \
							   /  tapered  \
						_     /  cylinder   \
						 --_ /               \
							b-----------------+
						 D  |        E        |
							|                 |

						t = side_support_top, b = side_support_bottom
						Lines between B and C and C and D are at a 90 degree angle to the line between t and b
					*/
					if (fraction >= bottom_to_top.LengthSq() // Region B: Above the line segment
						&& !inside_top_radius) // Outside the top radius
					{
						// Top support point is closest
						point = side_support_top;
						normal = (local_pos - point).NormalizedOr(Vec3.sAxisY());
					}
					else if (fraction < 0.0f // Region D: Below the line segment
						&& !inside_bottom_radius) // Outside the bottom radius
					{
						// Bottom support point is closest
						point = side_support_bottom;
						normal = (local_pos - point).NormalizedOr(Vec3.sAxisY());
					}
					else if (top_penetration < 0.0f // Region A: Above the top plane
						&& inside_top_radius) // Inside the top radius
					{
						// Top plane is closest
						point = top_3d;
						normal = new Vec3(0, 1, 0);
					}
					else if (bottom_penetration < 0.0f // Region E: Below the bottom plane
						&& inside_bottom_radius) // Inside the bottom radius
					{
						// Bottom plane is closest
						point = bottom_3d;
						normal = new Vec3(0, -1, 0);
					}
					else // Region C
					{
						// Side surface is closest
						point = side_support_top;
						normal = side_normal;
					}
				}
				else if (side_penetration < min_top_bottom_penetration)
				{
					// Side surface is closest
					point = side_support_top;
					normal = side_normal;
				}
				else if (top_penetration < bottom_penetration)
				{
					// Top plane is closest
					point = top_3d;
					normal = new Vec3(0, 1, 0);
				}
				else
				{
					// Bottom plane is closest
					point = bottom_3d;
					normal = new Vec3(0, -1, 0);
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
		// static_assert(sizeof(TCSGetTrianglesContext) <= sizeof(GetTrianglesContext), "GetTrianglesContext too small");
		// PORT-TODO(other): alignof has no C# counterpart; the alignment check is not expressed
		// JPH.Assert(IsAligned(&ioContext, alignof(TCSGetTrianglesContext)));

		// Make sure the scale is not inside out
		Vec3 scale = ScaleHelpers.IsInsideOut(inScale) ? inScale.FlipSign(-1, 1, 1) : inScale;

		// Mark top and bottom processed if their radius is too small
		// PORT-TODO(memory): placement new over ioContext; the context is written through a reinterpreted reference
		ioContext.mData = new TCSGetTrianglesContext(Mat44.sRotationTranslation(inRotation, inPositionCOM) * Mat44.sScale(scale));
		ref TCSGetTrianglesContext context = ref Unsafe.Unbox<TCSGetTrianglesContext>(ioContext.mData);
		float cMinRadius = 1.0e-3f;
		if (mTopRadius < cMinRadius)
			context.mProcessed |= 0b001;
		if (mBottomRadius < cMinRadius)
			context.mProcessed |= 0b010;
	}

	// See Shape::GetTrianglesNext
	public override int GetTrianglesNext(ref GetTrianglesContext ioContext, int inMaxTrianglesRequested, Span<Float3> outTriangleVertices, Span<PhysicsMaterial> outMaterials = default)
	{
		int cNumVertices = (int)cTaperedCylinderFace.Length;

		// static_assert(cGetTrianglesMinTrianglesRequested >= 2 * cNumVertices);
		JPH.Assert(inMaxTrianglesRequested >= cGetTrianglesMinTrianglesRequested);

		// PORT-TODO(cast): C-style reinterpret of ioContext as TCSGetTrianglesContext
		ref TCSGetTrianglesContext context = ref Unsafe.Unbox<TCSGetTrianglesContext>(ioContext.mData);

		int total_num_triangles = 0;
		int outIndex = 0;

		// Top cap
		Vec3 top_3d = new Vec3(0, mTop, 0);
		if ((context.mProcessed & 0b001) == 0)
		{
			Vec3 v0 = context.mTransform * (top_3d + mTopRadius * cTaperedCylinderFace[0]);
			Vec3 v1 = context.mTransform * (top_3d + mTopRadius * cTaperedCylinderFace[1]);

			for (int v = 2; v < cNumVertices; ++v)
			{
				Vec3 v2 = context.mTransform * (top_3d + mTopRadius * cTaperedCylinderFace[v]);

				v0.StoreFloat3(outTriangleVertices[outIndex++]);
				v1.StoreFloat3(outTriangleVertices[outIndex++]);
				v2.StoreFloat3(outTriangleVertices[outIndex++]);

				v1 = v2;
			}

			total_num_triangles = cNumVertices - 2;
			context.mProcessed |= 0b001;
		}

		// Bottom cap
		Vec3 bottom_3d = new Vec3(0, mBottom, 0);
		if ((context.mProcessed & 0b010) == 0
			&& total_num_triangles + cNumVertices - 2 < inMaxTrianglesRequested)
		{
			Vec3 v0 = context.mTransform * (bottom_3d + mBottomRadius * cTaperedCylinderFace[0]);
			Vec3 v1 = context.mTransform * (bottom_3d + mBottomRadius * cTaperedCylinderFace[1]);

			for (int v = 2; v < cNumVertices; ++v)
			{
				Vec3 v2 = context.mTransform * (bottom_3d + mBottomRadius * cTaperedCylinderFace[v]);

				v0.StoreFloat3(outTriangleVertices[outIndex++]);
				v2.StoreFloat3(outTriangleVertices[outIndex++]);
				v1.StoreFloat3(outTriangleVertices[outIndex++]);

				v1 = v2;
			}

			total_num_triangles += cNumVertices - 2;
			context.mProcessed |= 0b010;
		}

		// Side
		if ((context.mProcessed & 0b100) == 0
			&& total_num_triangles + 2 * cNumVertices < inMaxTrianglesRequested)
		{
			Vec3 v0t = context.mTransform * (top_3d + mTopRadius * cTaperedCylinderFace[cNumVertices - 1]);
			Vec3 v0b = context.mTransform * (bottom_3d + mBottomRadius * cTaperedCylinderFace[cNumVertices - 1]);

			for (int v = 0; v < cNumVertices; ++v)
			{
				Vec3 v1t = context.mTransform * (top_3d + mTopRadius * cTaperedCylinderFace[v]);
				v0t.StoreFloat3(outTriangleVertices[outIndex++]);
				v0b.StoreFloat3(outTriangleVertices[outIndex++]);
				v1t.StoreFloat3(outTriangleVertices[outIndex++]);

				Vec3 v1b = context.mTransform * (bottom_3d + mBottomRadius * cTaperedCylinderFace[v]);
				v1t.StoreFloat3(outTriangleVertices[outIndex++]);
				v0b.StoreFloat3(outTriangleVertices[outIndex++]);
				v1b.StoreFloat3(outTriangleVertices[outIndex++]);

				v0t = v1t;
				v0b = v1b;
			}

			total_num_triangles += 2 * cNumVertices;
			context.mProcessed |= 0b100;
		}

		// Store materials
		if (!outMaterials.IsEmpty)
		{
			PhysicsMaterial material = GetMaterial();
			for (int m = 0; m < total_num_triangles; ++m)
				outMaterials[m] = material;
		}

		return total_num_triangles;
	}

#if JPH_DEBUG_RENDERER
	// See Shape::Draw
	public override void Draw(DebugRenderer inRenderer, RMat44Arg inCenterOfMassTransform, Vec3Arg inScale, ColorArg inColor, bool inUseMaterialColors, bool inDrawWireframe)
	{
		// Preserve flip along y axis but make sure we're not inside out
		Vec3 scale = ScaleHelpers.IsInsideOut(inScale) ? inScale.FlipSign(-1, 1, 1) : inScale;
		RMat44 world_transform = inCenterOfMassTransform * Mat44.sScale(scale);

		DebugRenderer.EDrawMode draw_mode = inDrawWireframe ? DebugRenderer.EDrawMode.Wireframe : DebugRenderer.EDrawMode.Solid;
		inRenderer.DrawTaperedCylinder(world_transform, mTop, mBottom, mTopRadius, mBottomRadius, inUseMaterialColors ? GetMaterial().GetDebugColor() : inColor, DebugRenderer.ECastShadow.On, draw_mode);
	}
#endif // JPH_DEBUG_RENDERER

	// See Shape
	public override void SaveBinaryState(StreamOut inStream)
	{
		base.SaveBinaryState(inStream);

		inStream.Write(mTop);
		inStream.Write(mBottom);
		inStream.Write(mTopRadius);
		inStream.Write(mBottomRadius);
		inStream.Write(mConvexRadius);
	}

	// See Shape::GetStats
	// PORT-TODO(other): sizeof of a class object has no C# counterpart; Unsafe.SizeOf gives the size of the reference
	public override Stats GetStats() { return new Stats(Unsafe.SizeOf<TaperedCylinderShape>(), 0); }

	// See Shape::GetVolume
	public override float GetVolume()
	{
		// Volume of a tapered cylinder is: integrate(%pi*(b+x*(t-b)/h)^2,x,0,h) where t is the top radius, b is the bottom radius and h is the height
		return (JPH_PI / 3.0f) * (mTop - mBottom) * (Square(mTopRadius) + mTopRadius * mBottomRadius + Square(mBottomRadius));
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
		ref ShapeFunctions f = ref ShapeFunctions.sGet(EShapeSubType.TaperedCylinder);
		f.mConstruct = () => new TaperedCylinderShape();
		f.mColor = Color.sGreen;
	}

	// See: Shape::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn inStream)
	{
		base.RestoreBinaryState(inStream);

		inStream.Read(mTop);
		inStream.Read(mBottom);
		inStream.Read(mTopRadius);
		inStream.Read(mBottomRadius);
		inStream.Read(mConvexRadius);
	}

	// Class for GetSupportFunction
	private sealed class TaperedCylinder : Support
	{
		public TaperedCylinder(float inTop, float inBottom, float inTopRadius, float inBottomRadius, float inConvexRadius)
		{
			mTop = inTop;
			mBottom = inBottom;
			mTopRadius = inTopRadius;
			mBottomRadius = inBottomRadius;
			mConvexRadius = inConvexRadius;
			// static_assert(sizeof(TaperedCylinder) <= sizeof(SupportBuffer), "Buffer size too small");
			// PORT-TODO(other): alignof has no C# counterpart; the alignment check is not expressed
			// JPH.Assert(IsAligned(this, alignof(TaperedCylinder)));
		}

		public override Vec3 GetSupport(Vec3Arg inDirection)
		{
			float x = inDirection.GetX(), y = inDirection.GetY(), z = inDirection.GetZ();
			float o = Sqrt(Square(x) + Square(z));
			if (o > 0.0f)
			{
				Vec3 top_support = new Vec3((mTopRadius * x) / o, mTop, (mTopRadius * z) / o);
				Vec3 bottom_support = new Vec3((mBottomRadius * x) / o, mBottom, (mBottomRadius * z) / o);
				return inDirection.Dot(top_support) > inDirection.Dot(bottom_support) ? top_support : bottom_support;
			}
			else
			{
				if (y > 0.0f)
					return new Vec3(0, mTop, 0);
				else
					return new Vec3(0, mBottom, 0);
			}
		}

		public override float GetConvexRadius()
		{
			return mConvexRadius;
		}

		private float mTop;
		private float mBottom;
		private float mTopRadius;
		private float mBottomRadius;
		private float mConvexRadius;
	}

	// Class for GetTrianglesTart
	private struct TCSGetTrianglesContext
	{
		public TCSGetTrianglesContext(Mat44Arg inTransform) { mTransform = inTransform; }

		public Mat44 mTransform;
		public uint mProcessed = 0; // Which elements we processed, bit 0 = top, bit 1 = bottom, bit 2 = side
	}

	// Scale the cylinder
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private void GetScaled(Vec3Arg inScale, out float outTop, out float outBottom, out float outTopRadius, out float outBottomRadius, out float outConvexRadius)
	{
		Vec3 abs_scale = inScale.Abs();
		float scale_xz = abs_scale.GetX();
		float scale_y = inScale.GetY();

		outTop = scale_y * mTop;
		outBottom = scale_y * mBottom;
		outTopRadius = scale_xz * mTopRadius;
		outBottomRadius = scale_xz * mBottomRadius;
		outConvexRadius = (scale_xz < abs_scale.GetY() ? scale_xz : abs_scale.GetY()) * mConvexRadius;

		// Negative Y-scale flips the top and bottom
		if (outBottom > outTop)
		{
			(outTop, outBottom) = (outBottom, outTop);
			(outTopRadius, outBottomRadius) = (outBottomRadius, outTopRadius);
		}
	}

	private float mTop = 0.0f;
	private float mBottom = 0.0f;
	private float mTopRadius = 0.0f;
	private float mBottomRadius = 0.0f;
	private float mConvexRadius = 0.0f;

	// Approximation of a face of the tapered cylinder
	private static readonly Vec3[] cTaperedCylinderFace =
	{
		new Vec3(0.0f, 0.0f, 1.0f),
		new Vec3(0.707106769f, 0.0f, 0.707106769f),
		new Vec3(1.0f, 0.0f, 0.0f),
		new Vec3(0.707106769f, 0.0f, -0.707106769f),
		new Vec3(0.0f, 0.0f, -1.0f),
		new Vec3(-0.707106769f, 0.0f, -0.707106769f),
		new Vec3(-1.0f, 0.0f, 0.0f),
		new Vec3(-0.707106769f, 0.0f, 0.707106769f)
	};

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private static Vec3 sCalculateSideNormalXZ(Vec3Arg inSurfacePosition)
	{
		return (new Vec3(1, 0, 1) * inSurfacePosition).NormalizedOr(Vec3.sAxisX());
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private static Vec3 sCalculateSideNormal(Vec3Arg inNormalXZ, float inTop, float inBottom, float inTopRadius, float inBottomRadius)
	{
		float tan_alpha = (inBottomRadius - inTopRadius) / (inTop - inBottom);
		return new Vec3(inNormalXZ.GetX(), tan_alpha, inNormalXZ.GetZ()).Normalized();
	}
}
