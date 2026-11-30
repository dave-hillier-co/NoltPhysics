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
	public TaperedCylinderShapeSettings(float halfHeightOfTaperedCylinder, float topRadius, float bottomRadius, float convexRadius = cDefaultConvexRadius, PhysicsMaterial material = null) : base(material)
	{
		mHalfHeight = halfHeightOfTaperedCylinder;
		mTopRadius = topRadius;
		mBottomRadius = bottomRadius;
		mConvexRadius = convexRadius;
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
				shape = new CylinderShape(settings, ref mCachedResult);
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

	public TaperedCylinderShape(TaperedCylinderShapeSettings settings, ref Result<Shape> result) : base(EShapeSubType.TaperedCylinder, settings, out result)
	{
		_topRadius = settings.mTopRadius;
		_bottomRadius = settings.mBottomRadius;
		_convexRadius = (((settings.mBottomRadius < settings.mTopRadius) ? settings.mBottomRadius : settings.mTopRadius) < settings.mConvexRadius ? ((settings.mBottomRadius < settings.mTopRadius) ? settings.mBottomRadius : settings.mTopRadius) : settings.mConvexRadius);

		if (_topRadius < 0.0f)
		{
			result.SetError("Invalid top radius");
			return;
		}

		if (_bottomRadius < 0.0f)
		{
			result.SetError("Invalid bottom radius");
			return;
		}

		if (_convexRadius < 0.0f)
		{
			result.SetError("Invalid convex radius");
			return;
		}

		if (settings.mHalfHeight <= 0.0f)
		{
			result.SetError("Invalid height");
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
		float h = 2.0f * settings.mHalfHeight;
		float tr = _topRadius;
		float tr2 = Square(tr);
		float br = _bottomRadius;
		float br2 = Square(br);
		float com = h * (3 * tr2 + 2 * br * tr + br2) / (4.0f * (tr2 + br * tr + br2));
		_top = h - com;
		_bottom = -com;

		result.Set(this);
	}

	/// <summary>
	/// Get top radius of the tapered cylinder
	/// </summary>
	public float GetTopRadius() => _topRadius;

	/// <summary>
	/// Get bottom radius of the tapered cylinder
	/// </summary>
	public float GetBottomRadius() => _bottomRadius;

	/// <summary>
	/// Get convex radius of the tapered cylinder
	/// </summary>
	public float GetConvexRadius() => _convexRadius;

	/// <summary>
	/// Get half height of the tapered cylinder
	/// </summary>
	public float GetHalfHeight() => 0.5f * (_top - _bottom);

	// See Shape::GetCenterOfMass
	public override Vec3 GetCenterOfMass() => new Vec3(0, -0.5f * (_top + _bottom), 0);

	// See Shape::GetLocalBounds
	public override AABox GetLocalBounds()
	{
		float maxRadius = (_topRadius < _bottomRadius ? _bottomRadius : _topRadius);
		return new AABox(new Vec3(-maxRadius, _bottom, -maxRadius), new Vec3(maxRadius, _top, maxRadius));
	}

	// See Shape::GetInnerRadius
	public override float GetInnerRadius() => (_bottomRadius < _topRadius ? _bottomRadius : _topRadius);

	// See Shape::GetMassProperties
	public override MassProperties GetMassProperties()
	{
		MassProperties p = new();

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
		float t = _top;
		float t2 = Square(t);
		float t3 = t * t2;

		float b = _bottom;
		float b2 = Square(b);
		float b3 = b * b2;

		float br = _bottomRadius;
		float br2 = Square(br);
		float br3 = br * br2;
		float br4 = Square(br2);

		float tr = _topRadius;
		float tr2 = Square(tr);
		float tr3 = tr * tr2;
		float tr4 = Square(tr2);

		float inertiaY = (JPH_PI / 10.0f) * density * (t - b) * (br4 + tr * br3 + tr2 * br2 + tr3 * br + tr4);
		float inertiaXDelta = (JPH_PI / 30.0f) * density * ((t3 + 2 * b * t2 + 3 * b2 * t - 6 * b3) * br2 + (3 * t3 + b * t2 - b2 * t - 3 * b3) * tr * br + (6 * t3 - 3 * b * t2 - 2 * b2 * t - b3) * tr2);
		float inertiaX = inertiaXDelta + inertiaY / 2;
		float inertiaZ = inertiaX;
		p.mInertia = Mat44.sScale(new Vec3(inertiaX, inertiaY, inertiaZ));
		return p;
	}

	// See Shape::GetSurfaceNormal
	public override Vec3 GetSurfaceNormal(in SubShapeID subShapeID, Vec3Arg localSurfacePosition)
	{
		JPH.Assert(subShapeID.IsEmpty(), "Invalid subshape ID");

		float epsilon = 1.0e-5f;

		if (localSurfacePosition.GetY() > _top - epsilon)
			return new Vec3(0, 1, 0);
		else if (localSurfacePosition.GetY() < _bottom + epsilon)
			return new Vec3(0, -1, 0);
		else
			return sCalculateSideNormal(sCalculateSideNormalXZ(localSurfacePosition), _top, _bottom, _topRadius, _bottomRadius);
	}

	// See Shape::GetSupportingFace
	public override void GetSupportingFace(in SubShapeID subShapeID, Vec3Arg direction, Vec3Arg scale, Mat44Arg centerOfMassTransform, ref StaticArray<Vec3, Storage_32<Vec3>> vertices)
	{
		JPH.Assert(subShapeID.IsEmpty(), "Invalid subshape ID");
		JPH.Assert(IsValidScale(scale));

		// Get scaled tapered cylinder
		float top, bottom, topRadius, bottomRadius, convexRadius;
		GetScaled(scale, out top, out bottom, out topRadius, out bottomRadius, out convexRadius);

		// Get the normal of the side of the cylinder
		Vec3 normalXz = sCalculateSideNormalXZ(-direction);
		Vec3 normal = sCalculateSideNormal(normalXz, top, bottom, topRadius, bottomRadius);

		float minRadius = 1.0e-3f;

		// Check if the normal is closer to the side than to the top or bottom
		if (MathF.Abs(normal.Dot(direction)) > MathF.Abs(direction.GetY()))
		{
			// Return the side of the cylinder
			vertices.Add(centerOfMassTransform * (normalXz * topRadius + new Vec3(0, top, 0)));
			vertices.Add(centerOfMassTransform * (normalXz * bottomRadius + new Vec3(0, bottom, 0)));
		}
		else
		{
			// When the inDirection is more than 5 degrees from vertical, align the vertices so that 1 of the vertices
			// points towards inDirection in the XZ plane. This ensures that we always have a vertex towards max penetration depth.
			Mat44 transform = centerOfMassTransform;
			Vec4 baseX = new(direction.GetX(), 0, direction.GetZ(), 0);
			float xzSq = baseX.LengthSq();
			float ySq = Square(direction.GetY());
			if (xzSq > 0.00765427f * ySq)
			{
				baseX /= Sqrt(xzSq);
				Vec4 baseZ = baseX.Swizzle(SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X, SWIZZLE_W) * new Vec4(-1, 0, 1, 0);
				transform *= new Mat44(baseX, new Vec4(0, 1, 0, 0), baseZ, new Vec4(0, 0, 0, 1));
			}

			if (direction.GetY() < 0.0f)
			{
				// Top of the cylinder
				if (topRadius > minRadius)
				{
					Vec3 top3d = new(0, top, 0);
					foreach (Vec3 v in cTaperedCylinderFace)
						vertices.Add(transform * (topRadius * v + top3d));
				}
			}
			else
			{
				// Bottom of the cylinder
				if (bottomRadius > minRadius)
				{
					Vec3 bottom3d = new(0, bottom, 0);
					for (int v = cTaperedCylinderFace.Length - 1; v >= 0; --v)
						vertices.Add(transform * (bottomRadius * cTaperedCylinderFace[v] + bottom3d));
				}
			}
		}
	}

	// See ConvexShape::GetSupportFunction
	public override Support GetSupportFunction(ESupportMode mode, ref SupportBuffer buffer, Vec3Arg scale)
	{
		JPH.Assert(IsValidScale(scale));

		// Get scaled tapered cylinder
		float top, bottom, topRadius, bottomRadius, convexRadius;
		GetScaled(scale, out top, out bottom, out topRadius, out bottomRadius, out convexRadius);

		switch (mode)
		{
		case ESupportMode.IncludeConvexRadius:
		case ESupportMode.Default:
			return buffer.Construct<TaperedCylinder>().Init(top, bottom, topRadius, bottomRadius, 0.0f);

		case ESupportMode.ExcludeConvexRadius:
			return buffer.Construct<TaperedCylinder>().Init(top - convexRadius, bottom + convexRadius, topRadius - convexRadius, bottomRadius - convexRadius, convexRadius);
		}

		JPH.Assert(false);
		return null;
	}

	// See: Shape::CollidePoint
	public override void CollidePoint(Vec3Arg point, in SubShapeIDCreator subShapeIDCreator, CollidePointCollector collector, ShapeFilter shapeFilter = null)
	{
		// Test shape filter (a null filter stands for the default ShapeFilter, whose ShouldCollide always returns true)
		if (shapeFilter != null && !shapeFilter.ShouldCollide(this, subShapeIDCreator.GetID()))
			return;

		// Check if the point is in the tapered cylinder
		if (point.GetY() >= _bottom && point.GetY() <= _top // Within height
			&& Square(point.GetX()) + Square(point.GetZ()) <= Square(_bottomRadius + (point.GetY() - _bottom) * (_topRadius - _bottomRadius) / (_top - _bottom))) // Within the radius
			collector.AddHit(new CollidePointResult { mBodyID = TransformedShape.sGetBodyID(collector.GetContext()), mSubShapeID2 = subShapeIDCreator.GetID() });
	}

	// See: Shape::CollideSoftBodyVertices
	public override void CollideSoftBodyVertices(Mat44Arg centerOfMassTransform, Vec3Arg scale, in CollideSoftBodyVertexIterator vertices, uint numVertices, int collidingShapeIndex)
	{
		JPH.Assert(IsValidScale(scale));

		Mat44 inverseTransform = centerOfMassTransform.InversedRotationTranslation();

		// Get scaled tapered cylinder
		float top, bottom, topRadius, bottomRadius, convexRadius;
		GetScaled(scale, out top, out bottom, out topRadius, out bottomRadius, out convexRadius);
		Vec3 top3d = new(0, top, 0);
		Vec3 bottom3d = new(0, bottom, 0);

		for (CollideSoftBodyVertexIterator v = vertices, sbvEnd = vertices + (int)numVertices; v != sbvEnd; ++v)
			if (v.GetInvMass() > 0.0f)
			{
				Vec3 localPos = inverseTransform * v.GetPosition();

				// Calculate penetration into side surface
				Vec3 normalXz = sCalculateSideNormalXZ(localPos);
				Vec3 sideNormal = sCalculateSideNormal(normalXz, top, bottom, topRadius, bottomRadius);
				Vec3 sideSupportTop = normalXz * topRadius + top3d;
				float sidePenetration = (sideSupportTop - localPos).Dot(sideNormal);

				// Calculate penetration into top and bottom plane
				float topPenetration = top - localPos.GetY();
				float bottomPenetration = localPos.GetY() - bottom;
				float minTopBottomPenetration = (bottomPenetration < topPenetration ? bottomPenetration : topPenetration);

				Vec3 point, normal;
				if (sidePenetration < 0.0f || minTopBottomPenetration < 0.0f)
				{
					// We're outside the cylinder
					// Calculate the closest point on the line segment from bottom to top support point:
					// closest_point = bottom + fraction * (top - bottom) / |top - bottom|^2
					Vec3 sideSupportBottom = normalXz * bottomRadius + bottom3d;
					Vec3 bottomToTop = sideSupportTop - sideSupportBottom;
					float fraction = (localPos - sideSupportBottom).Dot(bottomToTop);

					// Calculate the distance to the axis of the cylinder
					float distanceToAxis = normalXz.Dot(localPos);
					bool insideTopRadius = distanceToAxis <= topRadius;
					bool insideBottomRadius = distanceToAxis <= bottomRadius;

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
					if (fraction >= bottomToTop.LengthSq() // Region B: Above the line segment
						&& !insideTopRadius) // Outside the top radius
					{
						// Top support point is closest
						point = sideSupportTop;
						normal = (localPos - point).NormalizedOr(Vec3.sAxisY());
					}
					else if (fraction < 0.0f // Region D: Below the line segment
						&& !insideBottomRadius) // Outside the bottom radius
					{
						// Bottom support point is closest
						point = sideSupportBottom;
						normal = (localPos - point).NormalizedOr(Vec3.sAxisY());
					}
					else if (topPenetration < 0.0f // Region A: Above the top plane
						&& insideTopRadius) // Inside the top radius
					{
						// Top plane is closest
						point = top3d;
						normal = new Vec3(0, 1, 0);
					}
					else if (bottomPenetration < 0.0f // Region E: Below the bottom plane
						&& insideBottomRadius) // Inside the bottom radius
					{
						// Bottom plane is closest
						point = bottom3d;
						normal = new Vec3(0, -1, 0);
					}
					else // Region C
					{
						// Side surface is closest
						point = sideSupportTop;
						normal = sideNormal;
					}
				}
				else if (sidePenetration < minTopBottomPenetration)
				{
					// Side surface is closest
					point = sideSupportTop;
					normal = sideNormal;
				}
				else if (topPenetration < bottomPenetration)
				{
					// Top plane is closest
					point = top3d;
					normal = new Vec3(0, 1, 0);
				}
				else
				{
					// Bottom plane is closest
					point = bottom3d;
					normal = new Vec3(0, -1, 0);
				}

				// Calculate penetration
				Plane plane = Plane.sFromPointAndNormal(point, normal);
				float penetration = -plane.SignedDistance(localPos);
				if (v.UpdatePenetration(penetration))
					v.SetCollision(plane.GetTransformed(centerOfMassTransform), collidingShapeIndex);
			}
	}

	// See Shape::GetTrianglesStart
	public override void GetTrianglesStart(ref GetTrianglesContext ioContext, in AABox box, Vec3Arg positionCOM, QuatArg rotation, Vec3Arg inScale)
	{
		// static_assert(sizeof(TCSGetTrianglesContext) <= sizeof(GetTrianglesContext), "GetTrianglesContext too small");
		// JPH.Assert(IsAligned(&ioContext, alignof(TCSGetTrianglesContext)));

		// Make sure the scale is not inside out
		Vec3 scale = ScaleHelpers.IsInsideOut(inScale) ? inScale.FlipSign(-1, 1, 1) : inScale;

		// Mark top and bottom processed if their radius is too small
		ioContext.mData = new TCSGetTrianglesContext(Mat44.sRotationTranslation(rotation, positionCOM) * Mat44.sScale(scale));
		ref TCSGetTrianglesContext context = ref Unsafe.Unbox<TCSGetTrianglesContext>(ioContext.mData);
		float minRadius = 1.0e-3f;
		if (_topRadius < minRadius)
			context.mProcessed |= 0b001;
		if (_bottomRadius < minRadius)
			context.mProcessed |= 0b010;
	}

	// See Shape::GetTrianglesNext
	public override int GetTrianglesNext(ref GetTrianglesContext ioContext, int maxTrianglesRequested, Span<Float3> triangleVertices, Span<PhysicsMaterial> materials = default)
	{
		int numVertices = (int)cTaperedCylinderFace.Length;

		// static_assert(cGetTrianglesMinTrianglesRequested >= 2 * cNumVertices);
		JPH.Assert(maxTrianglesRequested >= cGetTrianglesMinTrianglesRequested);

		ref TCSGetTrianglesContext context = ref Unsafe.Unbox<TCSGetTrianglesContext>(ioContext.mData);

		int totalNumTriangles = 0;
		int outIndex = 0;

		// Top cap
		Vec3 top3d = new(0, _top, 0);
		if ((context.mProcessed & 0b001) == 0)
		{
			Vec3 v0 = context.mTransform * (top3d + _topRadius * cTaperedCylinderFace[0]);
			Vec3 v1 = context.mTransform * (top3d + _topRadius * cTaperedCylinderFace[1]);

			for (int v = 2; v < numVertices; ++v)
			{
				Vec3 v2 = context.mTransform * (top3d + _topRadius * cTaperedCylinderFace[v]);

				v0.StoreFloat3(out triangleVertices[outIndex++]);
				v1.StoreFloat3(out triangleVertices[outIndex++]);
				v2.StoreFloat3(out triangleVertices[outIndex++]);

				v1 = v2;
			}

			totalNumTriangles = numVertices - 2;
			context.mProcessed |= 0b001;
		}

		// Bottom cap
		Vec3 bottom3d = new(0, _bottom, 0);
		if ((context.mProcessed & 0b010) == 0
			&& totalNumTriangles + numVertices - 2 < maxTrianglesRequested)
		{
			Vec3 v0 = context.mTransform * (bottom3d + _bottomRadius * cTaperedCylinderFace[0]);
			Vec3 v1 = context.mTransform * (bottom3d + _bottomRadius * cTaperedCylinderFace[1]);

			for (int v = 2; v < numVertices; ++v)
			{
				Vec3 v2 = context.mTransform * (bottom3d + _bottomRadius * cTaperedCylinderFace[v]);

				v0.StoreFloat3(out triangleVertices[outIndex++]);
				v2.StoreFloat3(out triangleVertices[outIndex++]);
				v1.StoreFloat3(out triangleVertices[outIndex++]);

				v1 = v2;
			}

			totalNumTriangles += numVertices - 2;
			context.mProcessed |= 0b010;
		}

		// Side
		if ((context.mProcessed & 0b100) == 0
			&& totalNumTriangles + 2 * numVertices < maxTrianglesRequested)
		{
			Vec3 v0t = context.mTransform * (top3d + _topRadius * cTaperedCylinderFace[numVertices - 1]);
			Vec3 v0b = context.mTransform * (bottom3d + _bottomRadius * cTaperedCylinderFace[numVertices - 1]);

			for (int v = 0; v < numVertices; ++v)
			{
				Vec3 v1t = context.mTransform * (top3d + _topRadius * cTaperedCylinderFace[v]);
				v0t.StoreFloat3(out triangleVertices[outIndex++]);
				v0b.StoreFloat3(out triangleVertices[outIndex++]);
				v1t.StoreFloat3(out triangleVertices[outIndex++]);

				Vec3 v1b = context.mTransform * (bottom3d + _bottomRadius * cTaperedCylinderFace[v]);
				v1t.StoreFloat3(out triangleVertices[outIndex++]);
				v0b.StoreFloat3(out triangleVertices[outIndex++]);
				v1b.StoreFloat3(out triangleVertices[outIndex++]);

				v0t = v1t;
				v0b = v1b;
			}

			totalNumTriangles += 2 * numVertices;
			context.mProcessed |= 0b100;
		}

		// Store materials
		if (!materials.IsEmpty)
		{
			PhysicsMaterial material = GetMaterial();
			for (int m = 0; m < totalNumTriangles; ++m)
				materials[m] = material;
		}

		return totalNumTriangles;
	}

#if JPH_DEBUG_RENDERER
	// See Shape::Draw
	public override void Draw(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3Arg inScale, ColorArg color, bool useMaterialColors, bool drawWireframe)
	{
		// Preserve flip along y axis but make sure we're not inside out
		Vec3 scale = ScaleHelpers.IsInsideOut(inScale) ? inScale.FlipSign(-1, 1, 1) : inScale;
		RMat44 worldTransform = centerOfMassTransform * Mat44.sScale(scale);

		DebugRenderer.EDrawMode drawMode = drawWireframe ? DebugRenderer.EDrawMode.Wireframe : DebugRenderer.EDrawMode.Solid;
		renderer.DrawTaperedCylinder(worldTransform, _top, _bottom, _topRadius, _bottomRadius, useMaterialColors ? GetMaterial().GetDebugColor() : color, DebugRenderer.ECastShadow.On, drawMode);
	}
#endif // JPH_DEBUG_RENDERER

	// See Shape
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(_top);
		stream.Write(_bottom);
		stream.Write(_topRadius);
		stream.Write(_bottomRadius);
		stream.Write(_convexRadius);
	}

	// See Shape::GetStats
	public override Stats GetStats() => new Stats((nuint)Unsafe.SizeOf<TaperedCylinderShape>(), 0);

	// See Shape::GetVolume
	public override float GetVolume() =>
		// Volume of a tapered cylinder is: integrate(%pi*(b+x*(t-b)/h)^2,x,0,h) where t is the top radius, b is the bottom radius and h is the height
		(JPH_PI / 3.0f) * (_top - _bottom) * (Square(_topRadius) + _topRadius * _bottomRadius + Square(_bottomRadius));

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
		ref ShapeFunctions f = ref ShapeFunctions.sGet(EShapeSubType.TaperedCylinder);
		f.mConstruct = () => new TaperedCylinderShape();
		f.mColor = Color.sGreen;
	}

	// See: Shape::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref _top);
		stream.Read(ref _bottom);
		stream.Read(ref _topRadius);
		stream.Read(ref _bottomRadius);
		stream.Read(ref _convexRadius);
	}

	// Class for GetSupportFunction
	private sealed class TaperedCylinder : Support
	{
		// Port: the C++ constructor, run by GetSupportFunction on the object its SupportBuffer holds (the placement new)
		public TaperedCylinder Init(float top, float bottom, float topRadius, float bottomRadius, float convexRadius)
		{
			_top = top;
			_bottom = bottom;
			_topRadius = topRadius;
			_bottomRadius = bottomRadius;
			_convexRadius = convexRadius;
			// static_assert(sizeof(TaperedCylinder) <= sizeof(SupportBuffer), "Buffer size too small");
			// JPH.Assert(IsAligned(this, alignof(TaperedCylinder)));
			return this;
		}

		public override Vec3 GetSupport(Vec3Arg direction)
		{
			float x = direction.GetX(), y = direction.GetY(), z = direction.GetZ();
			float o = Sqrt(Square(x) + Square(z));
			if (o > 0.0f)
			{
				Vec3 topSupport = new((_topRadius * x) / o, _top, (_topRadius * z) / o);
				Vec3 bottomSupport = new((_bottomRadius * x) / o, _bottom, (_bottomRadius * z) / o);
				return direction.Dot(topSupport) > direction.Dot(bottomSupport) ? topSupport : bottomSupport;
			}
			else
			{
				if (y > 0.0f)
					return new Vec3(0, _top, 0);
				else
					return new Vec3(0, _bottom, 0);
			}
		}

		public override float GetConvexRadius() => _convexRadius;

		private float _top;
		private float _bottom;
		private float _topRadius;
		private float _bottomRadius;
		private float _convexRadius;
	}

	// Class for GetTrianglesTart
	private struct TCSGetTrianglesContext
	{
		public TCSGetTrianglesContext(Mat44Arg transform) { mTransform = transform; }

		public Mat44 mTransform;
		public uint mProcessed = 0; // Which elements we processed, bit 0 = top, bit 1 = bottom, bit 2 = side
	}

	// Scale the cylinder
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private void GetScaled(Vec3Arg scale, out float top, out float bottom, out float topRadius, out float bottomRadius, out float convexRadius)
	{
		Vec3 absScale = scale.Abs();
		float scaleXz = absScale.GetX();
		float scaleY = scale.GetY();

		top = scaleY * _top;
		bottom = scaleY * _bottom;
		topRadius = scaleXz * _topRadius;
		bottomRadius = scaleXz * _bottomRadius;
		convexRadius = (scaleXz < absScale.GetY() ? scaleXz : absScale.GetY()) * _convexRadius;

		// Negative Y-scale flips the top and bottom
		if (bottom > top)
		{
			(top, bottom) = (bottom, top);
			(topRadius, bottomRadius) = (bottomRadius, topRadius);
		}
	}

	private float _top = 0.0f;
	private float _bottom = 0.0f;
	private float _topRadius = 0.0f;
	private float _bottomRadius = 0.0f;
	private float _convexRadius = 0.0f;

	// Approximation of a face of the tapered cylinder
	private static readonly Vec3[] cTaperedCylinderFace =
	{
		new(0.0f, 0.0f, 1.0f),
		new(0.707106769f, 0.0f, 0.707106769f),
		new(1.0f, 0.0f, 0.0f),
		new(0.707106769f, 0.0f, -0.707106769f),
		new(0.0f, 0.0f, -1.0f),
		new(-0.707106769f, 0.0f, -0.707106769f),
		new(-1.0f, 0.0f, 0.0f),
		new(-0.707106769f, 0.0f, 0.707106769f)
	};

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private static Vec3 sCalculateSideNormalXZ(Vec3Arg surfacePosition) => (new Vec3(1, 0, 1) * surfacePosition).NormalizedOr(Vec3.sAxisX());

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private static Vec3 sCalculateSideNormal(Vec3Arg normalXZ, float top, float bottom, float topRadius, float bottomRadius)
	{
		float tanAlpha = (bottomRadius - topRadius) / (top - bottom);
		return new Vec3(normalXZ.GetX(), tanAlpha, normalXZ.GetZ()).Normalized();
	}
}
