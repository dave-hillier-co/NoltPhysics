// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class CollideShapeTests
{
	// Compares CollideShapeResult for two spheres with given positions and radii
	private static void sCompareCollideShapeResultSphere(Vec3Arg position1, float radius1, Vec3Arg position2, float radius2, in CollideShapeResult result)
	{
		// Test if spheres overlap
		Vec3 delta = position2 - position1;
		float len = delta.Length();
		CHECK(len > 0.0f);
		CHECK(len <= radius1 + radius2);

		// Calculate points on surface + vector that will push 2 out of collision
		Vec3 expectedPoint1 = position1 + delta * (radius1 / len);
		Vec3 expectedPoint2 = position2 - delta * (radius2 / len);
		Vec3 expectedPenetrationAxis = delta / len;

		// Get actual results
		Vec3 penetrationAxis = result.mPenetrationAxis.Normalized();

		// Compare
		CHECK_APPROX_EQUAL(expectedPoint1, result.mContactPointOn1);
		CHECK_APPROX_EQUAL(expectedPoint2, result.mContactPointOn2);
		CHECK_APPROX_EQUAL(expectedPenetrationAxis, penetrationAxis);
	}

	// Locations of test sphere
	private static readonly RVec3 TestCollideShapeSphere_cPosition1A = new(10.0f, 11.0f, 12.0f);
	private static readonly RVec3 TestCollideShapeSphere_cPosition1B = new(10.0f, 21.0f, 12.0f);
	private const float TestCollideShapeSphere_cRadius1 = 2.0f;

	// Locations of sphere in the physics system
	private static readonly RVec3 TestCollideShapeSphere_cPosition2A = new(13.0f, 11.0f, 12.0f);
	private static readonly RVec3 TestCollideShapeSphere_cPosition2B = new(13.0f, 22.0f, 12.0f);
	private const float TestCollideShapeSphere_cRadius2 = 1.5f;

	// Collector that fails the test
	private class TestCollideShapeSphere_FailCollideShapeCollector : CollideShapeCollector
	{
		public override void AddHit(in CollideShapeResult result) => FAIL("Callback should not be called");
	}

	// Collector that tests that collision happens at position A
	private class TestCollideShapeSphere_PositionACollideShapeCollector : CollideShapeCollector
	{
		public TestCollideShapeSphere_PositionACollideShapeCollector(Body body2)
		{
			_body2 = body2;
		}

		public override void AddHit(in CollideShapeResult result)
		{
			CHECK(_body2.GetID() == GetContext().mBodyID);
			sCompareCollideShapeResultSphere((Vec3)TestCollideShapeSphere_cPosition1A, TestCollideShapeSphere_cRadius1, (Vec3)TestCollideShapeSphere_cPosition2A, TestCollideShapeSphere_cRadius2, result);
			mWasHit = true;
		}

		public bool mWasHit = false;

		private readonly Body _body2;
	}

	// Callback that tests that collision happens at position B
	private class TestCollideShapeSphere_PositionBCollideShapeCollector : CollideShapeCollector
	{
		public TestCollideShapeSphere_PositionBCollideShapeCollector(Body body2)
		{
			_body2 = body2;
		}

		public override void Reset()
		{
			base.Reset();

			mWasHit = false;
		}

		public override void AddHit(in CollideShapeResult result)
		{
			CHECK(_body2.GetID() == GetContext().mBodyID);
			sCompareCollideShapeResultSphere((Vec3)TestCollideShapeSphere_cPosition1B, TestCollideShapeSphere_cRadius1, (Vec3)TestCollideShapeSphere_cPosition2B, TestCollideShapeSphere_cRadius2, result);
			mWasHit = true;
		}

		public bool mWasHit = false;

		private readonly Body _body2;
	}

	// Test CollideShape function for spheres
	[Fact]
	public void TestCollideShapeSphere()
	{
		// Create sphere to test with (shape 1)
		Shape shape1 = new SphereShape(TestCollideShapeSphere_cRadius1);
		Mat44 shape1Com = Mat44.sTranslation(shape1.GetCenterOfMass());
		RMat44 shape1Transform = RMat44.sTranslation(TestCollideShapeSphere_cPosition1A) * Mat44.sRotationX(0.1f * JPH_PI) * shape1Com;

		// Create sphere to collide against (shape 2)
		PhysicsTestContext c = new();
		Body body2 = c.CreateSphere(TestCollideShapeSphere_cPosition2A, TestCollideShapeSphere_cRadius2, EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING);

		// Filters
		SpecifiedBroadPhaseLayerFilter broadphaseMovingFilter = new(BroadPhaseLayers.MOVING);
		SpecifiedBroadPhaseLayerFilter broadphaseNonMovingFilter = new(BroadPhaseLayers.NON_MOVING);
		SpecifiedObjectLayerFilter objectMovingFilter = new(Layers.MOVING);
		SpecifiedObjectLayerFilter objectNonMovingFilter = new(Layers.NON_MOVING);

		TestCollideShapeSphere_FailCollideShapeCollector failCollector = new();

		// Set settings
		CollideShapeSettings settings = new();
		settings.mActiveEdgeMode = EActiveEdgeMode.CollideWithAll;
		settings.mBackFaceMode = EBackFaceMode.CollideWithBackFaces;

		// Test against wrong layer
		c.GetSystem().GetNarrowPhaseQuery().CollideShape(shape1, Vec3.sOne(), shape1Transform, settings, RVec3.sZero(), failCollector, broadphaseMovingFilter, objectMovingFilter);

		TestCollideShapeSphere_PositionACollideShapeCollector positionACollector = new(body2);

		// Test collision against correct layer
		CHECK(!positionACollector.mWasHit);
		c.GetSystem().GetNarrowPhaseQuery().CollideShape(shape1, Vec3.sOne(), shape1Transform, settings, RVec3.sZero(), positionACollector, broadphaseNonMovingFilter, objectNonMovingFilter);
		CHECK(positionACollector.mWasHit);

		// Now move body to position B
		c.GetSystem().GetBodyInterface().SetPositionAndRotation(body2.GetID(), TestCollideShapeSphere_cPosition2B, Quat.sRotation(Vec3.sAxisY(), 0.2f * JPH_PI), EActivation.DontActivate);

		// Test that original position doesn't collide anymore
		c.GetSystem().GetNarrowPhaseQuery().CollideShape(shape1, Vec3.sOne(), shape1Transform, settings, RVec3.sZero(), failCollector, broadphaseNonMovingFilter, objectNonMovingFilter);

		// Move test shape to position B
		shape1Transform = RMat44.sTranslation(TestCollideShapeSphere_cPosition1B) * Mat44.sRotationZ(0.3f * JPH_PI) * shape1Com;

		// Test against wrong layer
		c.GetSystem().GetNarrowPhaseQuery().CollideShape(shape1, Vec3.sOne(), shape1Transform, settings, RVec3.sZero(), failCollector, broadphaseMovingFilter, objectMovingFilter);

		TestCollideShapeSphere_PositionBCollideShapeCollector positionBCollector = new(body2);

		// Test collision
		CHECK(!positionBCollector.mWasHit);
		c.GetSystem().GetNarrowPhaseQuery().CollideShape(shape1, Vec3.sOne(), shape1Transform, settings, RVec3.sZero(), positionBCollector, broadphaseNonMovingFilter, objectNonMovingFilter);
		CHECK(positionBCollector.mWasHit);

		// Update the physics system (optimizes the broadphase)
		c.Simulate(c.GetDeltaTime());

		// Test against wrong layer
		c.GetSystem().GetNarrowPhaseQuery().CollideShape(shape1, Vec3.sOne(), shape1Transform, settings, RVec3.sZero(), failCollector, broadphaseMovingFilter, objectMovingFilter);

		// Test collision again
		positionBCollector.Reset();
		CHECK(!positionBCollector.mWasHit);
		c.GetSystem().GetNarrowPhaseQuery().CollideShape(shape1, Vec3.sOne(), shape1Transform, settings, RVec3.sZero(), positionBCollector, broadphaseNonMovingFilter, objectNonMovingFilter);
		CHECK(positionBCollector.mWasHit);
	}

	// Test CollideShape function for a (scaled) sphere vs box
	[Fact]
	public void TestCollideShapeSphereVsBox()
	{
		PhysicsTestContext c = new();

		// Create box to collide against (shape 2)
		// The box is scaled up by a factor 10 in the X axis and then rotated so that the X axis is up
		BoxShapeSettings box = new(Vec3.sOne());
		ScaledShapeSettings scaledBox = new(box, new Vec3(10, 1, 1));
		Body body2 = c.CreateBody(scaledBox, new RVec3(0, 1, 0), Quat.sRotation(Vec3.sAxisZ(), 0.5f * JPH_PI), EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, EActivation.DontActivate);

		// Set settings
		CollideShapeSettings settings = new();
		settings.mActiveEdgeMode = EActiveEdgeMode.CollideWithAll;
		settings.mBackFaceMode = EBackFaceMode.CollideWithBackFaces;

		{
			// Create sphere
			Shape normalSphere = new SphereShape(1.0f);

			// Collect hit with normal sphere
			AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new();
			c.GetSystem().GetNarrowPhaseQuery().CollideShape(normalSphere, Vec3.sOne(), RMat44.sTranslation(new RVec3(0, 11, 0)), settings, RVec3.sZero(), collector);
			CHECK(collector.mHits.Count == 1);
			ref readonly CollideShapeResult result = ref CollectionsMarshal.AsSpan(collector.mHits)[0];
			CHECK(result.mBodyID2 == body2.GetID());
			CHECK_APPROX_EQUAL(result.mContactPointOn1, new Vec3(0, 10, 0), 1.0e-4f);
			CHECK_APPROX_EQUAL(result.mContactPointOn2, new Vec3(0, 11, 0), 1.0e-4f);
			Vec3 penAxis = result.mPenetrationAxis.Normalized();
			CHECK_APPROX_EQUAL(penAxis, new Vec3(0, -1, 0), 1.0e-4f);
			CHECK_APPROX_EQUAL(result.mPenetrationDepth, 1.0f, 1.0e-5f);
		}

		{
			// This repeats the same test as above but uses scaling at all levels
			Shape scaledSphere = new ScaledShape(new SphereShape(0.1f), Vec3.sReplicate(5.0f));

			// Collect hit with scaled sphere
			AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new();
			c.GetSystem().GetNarrowPhaseQuery().CollideShape(scaledSphere, Vec3.sReplicate(2.0f), RMat44.sTranslation(new RVec3(0, 11, 0)), settings, RVec3.sZero(), collector);
			CHECK(collector.mHits.Count == 1);
			ref readonly CollideShapeResult result = ref CollectionsMarshal.AsSpan(collector.mHits)[0];
			CHECK(result.mBodyID2 == body2.GetID());
			CHECK_APPROX_EQUAL(result.mContactPointOn1, new Vec3(0, 10, 0), 1.0e-4f);
			CHECK_APPROX_EQUAL(result.mContactPointOn2, new Vec3(0, 11, 0), 1.0e-4f);
			Vec3 penAxis = result.mPenetrationAxis.Normalized();
			CHECK_APPROX_EQUAL(penAxis, new Vec3(0, -1, 0), 1.0e-4f);
			CHECK_APPROX_EQUAL(result.mPenetrationDepth, 1.0f, 1.0e-5f);
		}
	}

	// Test colliding a very long capsule vs a box that is intersecting with the line segment inside the capsule
	// This particular config reported the wrong penetration due to accuracy problems before
	[Fact]
	public void TestCollideShapeLongCapsuleVsEmbeddedBox()
	{
		// Create box
		Vec3 boxMin = new(-1.0f, -2.0f, 0.5f);
		Vec3 boxMax = new(2.0f, -0.5f, 3.0f);
		RotatedTranslatedShapeSettings boxSettings = new(0.5f * (boxMin + boxMax), Quat.sIdentity(), new BoxShapeSettings(0.5f * (boxMax - boxMin)));
		Shape boxShape = boxSettings.Create().Get();
		Mat44 boxTransform = new(new Vec4(0.516170502f, -0.803887904f, -0.295520246f, 0.0f), new Vec4(0.815010250f, 0.354940295f, 0.458012700f, 0.0f), new Vec4(-0.263298869f, -0.477264702f, 0.838386655f, 0.0f), new Vec4(-10.2214508f, -18.6808319f, 40.7468987f, 1.0f));

		// Create capsule
		float capsuleHalfHeight = 75.0f;
		float capsuleRadius = 1.5f;
		RotatedTranslatedShapeSettings capsuleSettings = new(new Vec3(0, 0, 75), new Quat(0.499999970f, -0.499999970f, -0.499999970f, 0.499999970f), new CapsuleShapeSettings(capsuleHalfHeight, capsuleRadius));
		Shape capsuleShape = capsuleSettings.Create().Get();
		Mat44 capsuleTransform = Mat44.sTranslation(new Vec3(-9.68538570f, -18.0328083f, 41.3212280f));

		// Collision settings
		CollideShapeSettings settings = new();
		settings.mActiveEdgeMode = EActiveEdgeMode.CollideWithAll;
		settings.mBackFaceMode = EBackFaceMode.CollideWithBackFaces;
		settings.mCollectFacesMode = ECollectFacesMode.NoFaces;

		// Collide the two shapes
		AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new();
		CollisionDispatch.sCollideShapeVsShape(capsuleShape, boxShape, Vec3.sOne(), Vec3.sOne(), capsuleTransform, boxTransform, new SubShapeIDCreator(), new SubShapeIDCreator(), settings, collector);

		// Check that there was a hit
		CHECK(collector.mHits.Count == 1);
		ref readonly CollideShapeResult result = ref CollectionsMarshal.AsSpan(collector.mHits)[0];

		// Now move the box 1% further than the returned penetration depth and check that it is no longer in collision
		Vec3 distanceToMoveBox = result.mPenetrationAxis.Normalized() * result.mPenetrationDepth;
		collector.Reset();
		CHECK(!collector.HadHit());
		CollisionDispatch.sCollideShapeVsShape(capsuleShape, boxShape, Vec3.sOne(), Vec3.sOne(), capsuleTransform, Mat44.sTranslation(1.01f * distanceToMoveBox) * boxTransform, new SubShapeIDCreator(), new SubShapeIDCreator(), settings, collector);
		CHECK(!collector.HadHit());

		// Now check that moving 1% less than the penetration distance makes the shapes still overlap
		CollisionDispatch.sCollideShapeVsShape(capsuleShape, boxShape, Vec3.sOne(), Vec3.sOne(), capsuleTransform, Mat44.sTranslation(0.99f * distanceToMoveBox) * boxTransform, new SubShapeIDCreator(), new SubShapeIDCreator(), settings, collector);
		CHECK(collector.mHits.Count == 1);
	}

	// Another test case found in practice of a very large oriented box (convex hull) vs a small triangle outside the hull. This should not report a collision
	[Fact]
	public void TestCollideShapeSmallTriangleVsLargeBox()
	{
		// Triangle vertices
		Vec3 v0 = new(-81.5637589f, -126.987244f, -146.771729f);
		Vec3 v1 = new(-81.8749924f, -127.270691f, -146.544403f);
		Vec3 v2 = new(-81.6972275f, -127.383545f, -146.773254f);

		// Oriented box vertices
		List<Vec3> oboxPoints = [
			new Vec3(125.932892f, -374.712250f, 364.192169f),
			new Vec3(319.492218f, -73.2614441f, 475.009613f),
			new Vec3(-122.277550f, -152.200287f, 192.441437f),
			new Vec3(71.2817841f, 149.250519f, 303.258881f),
			new Vec3(-77.8921967f, -359.410797f, 678.579712f),
			new Vec3(115.667137f, -57.9600067f, 789.397095f),
			new Vec3(-326.102631f, -136.898834f, 506.828949f),
			new Vec3(-132.543304f, 164.551971f, 617.646362f)
		];
		ConvexHullShapeSettings hullSettings = new(oboxPoints, 0.0f);
		ConvexShape convexHull = (ConvexShape)hullSettings.Create().Get();

		// Create triangle support function
		TriangleConvexSupport triangle = new(v0, v1, v2);

		// Create the convex hull support function
		ConvexShape.SupportBuffer buffer = new();
		ConvexShape.Support support = convexHull.GetSupportFunction(ConvexShape.ESupportMode.IncludeConvexRadius, ref buffer, Vec3.sOne());

		// Triangle is close enough to make GJK report indeterminate
		Vec3 penetrationAxis = Vec3.sAxisX();
		Vec3 point1 = new(), point2 = new();
		EPAPenetrationDepth penDepth = new();
		EPAPenetrationDepth.EStatus status = penDepth.GetPenetrationDepthStepGJK(ref support, support.GetConvexRadius(), ref triangle, 0.0f, cDefaultCollisionTolerance, ref penetrationAxis, out point1, out point2);
		CHECK(status == EPAPenetrationDepth.EStatus.Indeterminate);

		// But there should not be an actual collision
		CHECK(!penDepth.GetPenetrationDepthStepEPA(ref support, ref triangle, cDefaultPenetrationTolerance, out penetrationAxis, out point1, out point2));
	}

	// A test case of a triangle that's nearly parallel to a capsule and penetrating it. This one was causing numerical issues.
	[Fact]
	public void TestCollideParallelTriangleVsCapsule()
	{
		Vec3 v1 = new(-0.479988575f, -1.36185002f, 0.269966960f);
		Vec3 v2 = new(-0.104996204f, 0.388152480f, 0.269967079f);
		Vec3 v3 = new(-0.104996204f, -1.36185002f, 0.269966960f);
		TriangleShape triangle = new(v1, v2, v3);

		float capsuleRadius = 0.37f;
		float capsuleHalfHeight = 0.5f;
		CapsuleShape capsule = new(capsuleHalfHeight, capsuleRadius);

		CollideShapeSettings settings = new();
		AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new();
		CollisionDispatch.sCollideShapeVsShape(triangle, capsule, Vec3.sOne(), Vec3.sOne(), Mat44.sIdentity(), Mat44.sIdentity(), new SubShapeIDCreator(), new SubShapeIDCreator(), settings, collector);

		// The capsule's center is closest to the triangle's edge v2 v3
		Vec3 capsuleCenterToTriangleV2V3 = v3;
		capsuleCenterToTriangleV2V3.SetY(0); // The penetration axis will be in x, z only because the triangle is parallel to the capsule axis
		float capsuleCenterToTriangleV2V3Len = capsuleCenterToTriangleV2V3.Length();
		Vec3 expectedPenetrationAxis = -capsuleCenterToTriangleV2V3 / capsuleCenterToTriangleV2V3Len;
		float expectedPenetrationDepth = capsuleRadius - capsuleCenterToTriangleV2V3Len;

		CHECK(collector.mHits.Count == 1);
		ref readonly CollideShapeResult hit = ref CollectionsMarshal.AsSpan(collector.mHits)[0];
		Vec3 actualPenetrationAxis = hit.mPenetrationAxis.Normalized();
		float actualPenetrationDepth = hit.mPenetrationDepth;

		CHECK_APPROX_EQUAL(actualPenetrationAxis, expectedPenetrationAxis);
		CHECK_APPROX_EQUAL(actualPenetrationDepth, expectedPenetrationDepth);
	}

	// A test case of a triangle that's nearly parallel to a capsule and penetrating it. This one was causing numerical issues.
	[Fact]
	public void TestCollideParallelTriangleVsCapsule2()
	{
		Vec3 v1 = new(-0.0904417038f, -4.72410202f, 0.307858467f);
		Vec3 v2 = new(-0.0904417038f, 5.27589798f, 0.307857513f);
		Vec3 v3 = new(9.90955830f, 5.27589798f, 0.307864189f);
		TriangleShape triangle = new(v1, v2, v3);

		float capsuleRadius = 0.42f;
		float capsuleHalfHeight = 0.675f;
		CapsuleShape capsule = new(capsuleHalfHeight, capsuleRadius);

		CollideShapeSettings settings = new();
		AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new();
		CollisionDispatch.sCollideShapeVsShape(triangle, capsule, Vec3.sOne(), Vec3.sOne(), Mat44.sIdentity(), Mat44.sIdentity(), new SubShapeIDCreator(), new SubShapeIDCreator(), settings, collector);

		// The capsule intersects with the triangle and the closest point is in the interior of the triangle
		Vec3 expectedPenetrationAxis = new(0, 0, -1); // Triangle is in the XY plane so the normal is Z
		float expectedPenetrationDepth = capsuleRadius - v1.GetZ();

		CHECK(collector.mHits.Count == 1);
		ref readonly CollideShapeResult hit = ref CollectionsMarshal.AsSpan(collector.mHits)[0];
		Vec3 actualPenetrationAxis = hit.mPenetrationAxis.Normalized();
		float actualPenetrationDepth = hit.mPenetrationDepth;

		CHECK_APPROX_EQUAL(actualPenetrationAxis, expectedPenetrationAxis);
		CHECK_APPROX_EQUAL(actualPenetrationDepth, expectedPenetrationDepth);
	}

	// A test case of a triangle that's nearly parallel to a capsule and almost penetrating it. This one was causing numerical issues.
	[Fact]
	public void TestCollideParallelTriangleVsCapsule3()
	{
		Vec3 v1 = new(-0.474807739f, 17.2921791f, 0.212532043f);
		Vec3 v2 = new(-0.474807739f, -2.70782185f, 0.212535858f);
		Vec3 v3 = new(-0.857490540f, -2.70782185f, -0.711341858f);
		TriangleShape triangle = new(v1, v2, v3);

		float capsuleRadius = 0.5f;
		float capsuleHalfHeight = 0.649999976f;
		CapsuleShape capsule = new(capsuleHalfHeight, capsuleRadius);

		CollideShapeSettings settings = new();
		settings.mMaxSeparationDistance = 0.120000005f;
		ClosestHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new();
		CollisionDispatch.sCollideShapeVsShape(capsule, triangle, Vec3.sOne(), Vec3.sOne(), Mat44.sIdentity(), Mat44.sIdentity(), new SubShapeIDCreator(), new SubShapeIDCreator(), settings, collector);

		CHECK(collector.HadHit());
		Vec3 expectedNormal = (v2 - v1).Cross(v3 - v1).Normalized();
		Vec3 actualNormal = -collector.mHit.mPenetrationAxis.Normalized();
		CHECK_APPROX_EQUAL(actualNormal, expectedNormal, 1.0e-6f);
		float expectedPenetrationDepth = capsule.GetRadius() + v1.Dot(expectedNormal);
		CHECK_APPROX_EQUAL(collector.mHit.mPenetrationDepth, expectedPenetrationDepth, 1.0e-6f);
	}

	// A test case of a triangle that's nearly parallel to a cylinder and is just penetrating it. This one was causing numerical issues. See issue #1008.
	[Fact]
	public void TestCollideParallelTriangleVsCylinder()
	{
		CylinderShape cylinder = new(0.85f, 0.25f, 0.02f);

		Mat44 cylinderTransform = Mat44.sTranslation(new Vec3(-42.8155518f, -4.32299995f, 12.1734285f));

		CollideShapeSettings settings = new();
		settings.mMaxSeparationDistance = 0.001f;
		ClosestHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new();
		CollideConvexVsTriangles c = new(cylinder, Vec3.sOne(), Vec3.sOne(), cylinderTransform, Mat44.sIdentity(), new SubShapeID(), settings, collector);

		Vec3 v0 = new(-42.7954292f, -0.647318780f, 12.4227943f);
		Vec3 v1 = new(-29.9111290f, -0.647318780f, 12.4227943f);
		Vec3 v2 = new(-42.7954292f, -4.86970234f, 12.4227943f);
		c.Collide(v0, v1, v2, 0, new SubShapeID());

		// Check there was a hit
		CHECK(collector.HadHit());
		CHECK(collector.mHit.mPenetrationDepth < 1.0e-4f);
		CHECK(collector.mHit.mPenetrationAxis.Normalized().IsClose(Vec3.sAxisZ()));
	}

	// Test case of a degenerate triangle (a line) overlapping with a box
	[Fact]
	public void TestCollideBoxVsLineTriangle()
	{
		BoxShape box = new(Vec3.sReplicate(1.0f));
		Mat44 boxTransform = Mat44.sTranslation(new Vec3(2.5f, 0, 0));
		CollideShapeSettings settings = new();
		ClosestHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new();
		CollideConvexVsTriangles c = new(box, Vec3.sOne(), Vec3.sOne(), boxTransform, Mat44.sIdentity(), new SubShapeID(), settings, collector);

		// A triangle that forms a line
		c.Collide(new Vec3(0, 0, 0), new Vec3(1, 0, 0), new Vec3(2, 0, 0), 0, new SubShapeID());

		// Check there was a hit
		CHECK(collector.HadHit());
		CHECK_APPROX_EQUAL(collector.mHit.mPenetrationDepth, 0.5f);
		CHECK_APPROX_EQUAL(collector.mHit.mContactPointOn1, new Vec3(1.5f, 0, 0));
		CHECK_APPROX_EQUAL(collector.mHit.mContactPointOn1, new Vec3(1.5f, 0, 0));
		CHECK(collector.mHit.mPenetrationAxis.Normalized().IsClose(-Vec3.sAxisX()));
	}

	// Test case of a degenerate triangle (a point) overlapping with a box
	[Fact]
	public void TestCollideBoxVsPointTriangle()
	{
		BoxShape box = new(Vec3.sReplicate(1.0f));
		Mat44 boxTransform = Mat44.sTranslation(new Vec3(2.5f, 0, 0));
		CollideShapeSettings settings = new();
		ClosestHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new();
		CollideConvexVsTriangles c = new(box, Vec3.sOne(), Vec3.sOne(), boxTransform, Mat44.sIdentity(), new SubShapeID(), settings, collector);

		// A triangle that forms a point
		c.Collide(new Vec3(3, 0, 0), new Vec3(3, 0, 0), new Vec3(3, 0, 0), 0, new SubShapeID());

		// Check there was a hit
		CHECK(collector.HadHit());
		CHECK_APPROX_EQUAL(collector.mHit.mPenetrationDepth, 0.5f);
		CHECK_APPROX_EQUAL(collector.mHit.mContactPointOn1, new Vec3(3.5f, 0, 0));
		CHECK_APPROX_EQUAL(collector.mHit.mContactPointOn1, new Vec3(3.5f, 0, 0));
		CHECK(collector.mHit.mPenetrationAxis.Normalized().IsClose(Vec3.sAxisX()));
	}

	// Test case of a degenerate triangle (a line) overlapping with a sphere
	[Fact]
	public void TestCollideSphereVsLineTriangle()
	{
		SphereShape sphere = new(1.0f);
		Mat44 sphereTransform = Mat44.sTranslation(new Vec3(2.5f, 0, 0));
		CollideShapeSettings settings = new();
		ClosestHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new();
		CollideSphereVsTriangles c = new(sphere, Vec3.sOne(), Vec3.sOne(), sphereTransform, Mat44.sIdentity(), new SubShapeID(), settings, collector);

		// A triangle that forms a line
		c.Collide(new Vec3(0, 0, 0), new Vec3(1, 0, 0), new Vec3(2, 0, 0), 0, new SubShapeID());

		// Check there was a hit
		CHECK(collector.HadHit());
		CHECK_APPROX_EQUAL(collector.mHit.mPenetrationDepth, 0.5f);
		CHECK_APPROX_EQUAL(collector.mHit.mContactPointOn1, new Vec3(1.5f, 0, 0));
		CHECK_APPROX_EQUAL(collector.mHit.mContactPointOn1, new Vec3(1.5f, 0, 0));
		CHECK(collector.mHit.mPenetrationAxis.Normalized().IsClose(-Vec3.sAxisX()));
	}

	// Test case of a degenerate triangle (a point) overlapping with a sphere
	[Fact]
	public void TestCollideSphereVsPointTriangle()
	{
		SphereShape sphere = new(1.0f);
		Mat44 sphereTransform = Mat44.sTranslation(new Vec3(2.5f, 0, 0));
		CollideShapeSettings settings = new();
		ClosestHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new();
		CollideSphereVsTriangles c = new(sphere, Vec3.sOne(), Vec3.sOne(), sphereTransform, Mat44.sIdentity(), new SubShapeID(), settings, collector);

		// A triangle that forms a point
		c.Collide(new Vec3(3, 0, 0), new Vec3(3, 0, 0), new Vec3(3, 0, 0), 0, new SubShapeID());

		// Check there was a hit
		CHECK(collector.HadHit());
		CHECK_APPROX_EQUAL(collector.mHit.mPenetrationDepth, 0.5f);
		CHECK_APPROX_EQUAL(collector.mHit.mContactPointOn1, new Vec3(3.5f, 0, 0));
		CHECK_APPROX_EQUAL(collector.mHit.mContactPointOn1, new Vec3(3.5f, 0, 0));
		CHECK(collector.mHit.mPenetrationAxis.Normalized().IsClose(Vec3.sAxisX()));
	}

	// A test case of a box and a convex hull that are nearly touching and that should return a contact with correct normal because the collision settings specify a max separation distance. This was producing the wrong normal.
	[Fact]
	public void BoxVsConvexHullNoConvexRadius()
	{
		const float SeparationDistance = 0.001f;
		const float BoxSeparationFromHull = 0.5f * SeparationDistance;
		const float HullHeight = 0.25f;

		// Box with no convex radius
		BoxShapeSettings boxSettings = new(new Vec3(0.25f, 0.75f, 0.375f), 0.0f);
		Shape boxShape = boxSettings.Create().Get();

		// Convex hull (also a box) with no convex radius
		Vec3[] hullPoints =
		{
			new(-2.5f, -HullHeight, -1.5f),
			new(-2.5f, HullHeight, -1.5f),
			new(2.5f, -HullHeight, -1.5f),
			new(-2.5f, -HullHeight, 1.5f),
			new(-2.5f, HullHeight, 1.5f),
			new(2.5f, HullHeight, -1.5f),
			new(2.5f, -HullHeight, 1.5f),
			new(2.5f, HullHeight, 1.5f)
		};
		ConvexHullShapeSettings hullSettings = new(hullPoints, 0.0f);
		Shape hullShape = hullSettings.Create().Get();

		float angle = 0.0f;
		for (int i = 0; i < 481; ++i)
		{
			// Slowly rotate both box and convex hull
			angle += DegreesToRadians(45.0f) / 60.0f;
			Mat44 hullTransform = Mat44.sRotationY(angle);
			Mat44 boxLocalTranslation = Mat44.sTranslation(new Vec3(0.1f, 1.0f + BoxSeparationFromHull, -0.5f));
			Mat44 boxLocalRotation = Mat44.sRotationY(DegreesToRadians(-45.0f));
			Mat44 boxLocalTransform = boxLocalTranslation * boxLocalRotation;
			Mat44 boxTransform = hullTransform * boxLocalTransform;

			CollideShapeSettings settings = new();
			settings.mMaxSeparationDistance = SeparationDistance;
			ClosestHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new();
			CollisionDispatch.sCollideShapeVsShape(boxShape, hullShape, Vec3.sOne(), Vec3.sOne(), boxTransform, hullTransform, new SubShapeIDCreator(), new SubShapeIDCreator(), settings, collector);

			// Check that there was a hit and that the contact normal is correct
			CHECK(collector.HadHit());
			ref readonly CollideShapeResult hit = ref collector.mHit;
			CHECK_APPROX_EQUAL(hit.mContactPointOn1.GetY(), HullHeight + BoxSeparationFromHull, 1.0e-3f);
			CHECK_APPROX_EQUAL(hit.mContactPointOn2.GetY(), HullHeight);
			CHECK_APPROX_EQUAL(hit.mPenetrationAxis.NormalizedOr(Vec3.sZero()), -Vec3.sAxisY(), 1.0e-3f);
		}

		CHECK(angle >= 2.0f * JPH_PI);
	}

	// This test checks extreme values of the max separation distance and how it affects ConvexShape::sCollideConvexVsConvex
	// See: https://github.com/jrouwe/JoltPhysics/discussions/1379
	[Fact]
	public void TestBoxVsSphereLargeSeparationDistance()
	{
		float radius = 1.0f;
		float halfExtent = 10.0f;
		Shape sphereShape = new SphereShape(radius);
		Shape boxShape = new BoxShape(Vec3.sReplicate(halfExtent));
		float[] distances = { 0.0f, 0.5f, 1.0f, 5.0f, 10.0f, 50.0f, 100.0f, 500.0f, 1000.0f, 5000.0f, 10000.0f };
		foreach (float x in distances)
			foreach (float maxSeparation in distances)
			{
				CollideShapeSettings collideSettings = new();
				collideSettings.mMaxSeparationDistance = maxSeparation;
				ClosestHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new();
				CollisionDispatch.sCollideShapeVsShape(boxShape, sphereShape, Vec3.sOne(), Vec3.sOne(), Mat44.sIdentity(), Mat44.sTranslation(new Vec3(x, 0, 0)), new SubShapeIDCreator(), new SubShapeIDCreator(), collideSettings, collector);

				float expectedPenetration = halfExtent - (x - radius);
				if (collector.HadHit())
					CHECK_APPROX_EQUAL(expectedPenetration, collector.mHit.mPenetrationDepth, 1.0e-3f);
				else
					CHECK(expectedPenetration < -maxSeparation);
			}
	}

	// This test case checks extreme values of the max separation distance and how it affects CollideConvexVsTriangles::Collide
	// See: https://github.com/jrouwe/JoltPhysics/discussions/1379
	[Fact]
	public void TestTriangleVsBoxLargeSeparationDistance()
	{
		float triangleX = -0.1f;
		float halfExtent = 10.0f;
		Shape triangleShape = new TriangleShape(new Vec3(triangleX, -10, 10), new Vec3(triangleX, -10, -10), new Vec3(triangleX, 10, 0));
		Shape boxShape = new BoxShape(Vec3.sReplicate(halfExtent));
		float[] distances = { 0.0f, 0.5f, 1.0f, 5.0f, 10.0f, 50.0f, 100.0f, 500.0f, 1000.0f, 5000.0f, 10000.0f };
		// C++ declares the collector inside the loop but its mHit is left uninitialized, so the no-hit branch reads the previous iteration's stack contents. Reuse one collector to keep that.
		ClosestHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new();
		foreach (float x in distances)
			foreach (float maxSeparation in distances)
			{
				CollideShapeSettings collideSettings = new();
				collideSettings.mMaxSeparationDistance = maxSeparation;
				collector.Reset();
				CollisionDispatch.sCollideShapeVsShape(triangleShape, boxShape, Vec3.sOne(), Vec3.sOne(), Mat44.sIdentity(), Mat44.sTranslation(new Vec3(x, 0, 0)), new SubShapeIDCreator(), new SubShapeIDCreator(), collideSettings, collector);

				float expectedPenetration = triangleX - (x - halfExtent);
				if (collector.HadHit())
					CHECK_APPROX_EQUAL(expectedPenetration, collector.mHit.mPenetrationDepth, 1.0e-3f);
				else
				{
					CHECK(expectedPenetration < -maxSeparation);
					CHECK_APPROX_EQUAL(collector.mHit.mPenetrationAxis.NormalizedOr(Vec3.sZero()), Vec3.sAxisX(), 1.0e-5f);
				}
			}
	}

	[Fact]
	public void TestCollideTriangleVsTriangle()
	{
		float penetration = 0.01f;

		// A triangle centered around the origin in the XZ plane
		Shape t1 = new TriangleShape(new Vec3(-1, 0, 1), new Vec3(1, 0, 1), new Vec3(0, 0, -1));

		// A triangle in the XY plane with its tip just pointing in the origin
		Shape t2 = new TriangleShape(new Vec3(-1, 1, 0), new Vec3(1, 1, 0), new Vec3(0, -penetration, 0));

		CollideShapeSettings collideSettings = new();
		ClosestHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new();
		CollisionDispatch.sCollideShapeVsShape(t1, t2, Vec3.sOne(), Vec3.sOne(), Mat44.sIdentity(), Mat44.sIdentity(), new SubShapeIDCreator(), new SubShapeIDCreator(), collideSettings, collector);

		CHECK(collector.HadHit());
		CHECK_APPROX_EQUAL(collector.mHit.mContactPointOn1, Vec3.sZero());
		CHECK_APPROX_EQUAL(collector.mHit.mContactPointOn2, new Vec3(0, -penetration, 0));
		CHECK_APPROX_EQUAL(collector.mHit.mPenetrationDepth, penetration);
		CHECK_APPROX_EQUAL(collector.mHit.mPenetrationAxis.Normalized(), new Vec3(0, 1, 0));
	}
}
