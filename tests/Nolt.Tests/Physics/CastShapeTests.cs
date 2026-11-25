// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class CastShapeTests
{
	/// <summary>
	/// Helper function that tests a sphere against a triangle
	/// </summary>
	private static void sTestCastSphereVertexOrEdge(Shape inSphere, Vec3Arg inPosition, Vec3Arg inDirection, Shape inTriangle)
	{
		ShapeCast shape_cast = new ShapeCast(inSphere, Vec3.sOne(), Mat44.sTranslation(inPosition - inDirection), inDirection);
		ShapeCastSettings cast_settings = new ShapeCastSettings();
		cast_settings.mBackFaceModeTriangles = EBackFaceMode.CollideWithBackFaces;
		cast_settings.mBackFaceModeConvex = EBackFaceMode.CollideWithBackFaces;
		AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> collector = new AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>();
		CollisionDispatch.sCastShapeVsShapeLocalSpace(shape_cast, cast_settings, inTriangle, Vec3.sOne(), new ShapeFilter(), Mat44.sIdentity(), new SubShapeIDCreator(), new SubShapeIDCreator(), collector);
		CHECK(collector.mHits.Count == 1);
		ref ShapeCastResult result = ref CollectionsMarshal.AsSpan(collector.mHits)[^1];
		CHECK_APPROX_EQUAL(result.mFraction, 1.0f - 0.2f / inDirection.Length(), 1.0e-4f);
		CHECK_APPROX_EQUAL(result.mPenetrationAxis.Normalized(), inDirection.Normalized(), 1.0e-3f);
		CHECK_APPROX_EQUAL(result.mPenetrationDepth, 0.0f, 1.0e-3f);
		CHECK_APPROX_EQUAL(result.mContactPointOn1, inPosition, 1.0e-3f);
		CHECK_APPROX_EQUAL(result.mContactPointOn2, inPosition, 1.0e-3f);
	}

	/// <summary>
	/// Helper function that tests a sphere against a triangle centered on the origin with normal Z
	/// </summary>
	private static void sTestCastSphereTriangle(Shape inTriangle)
	{
		// Create sphere
		Shape sphere = new SphereShapeSettings(0.2f).Create().Get();

		{
			// Hit front face
			ShapeCast shape_cast = new ShapeCast(sphere, Vec3.sOne(), Mat44.sTranslation(new Vec3(0, 0, 15)), new Vec3(0, 0, -30));
			ShapeCastSettings cast_settings = new ShapeCastSettings();
			cast_settings.mBackFaceModeTriangles = EBackFaceMode.IgnoreBackFaces;
			cast_settings.mBackFaceModeConvex = EBackFaceMode.IgnoreBackFaces;
			cast_settings.mReturnDeepestPoint = false;
			AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> collector = new AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>();
			CollisionDispatch.sCastShapeVsShapeLocalSpace(shape_cast, cast_settings, inTriangle, Vec3.sOne(), new ShapeFilter(), Mat44.sIdentity(), new SubShapeIDCreator(), new SubShapeIDCreator(), collector);
			CHECK(collector.mHits.Count == 1);
			ref ShapeCastResult result = ref CollectionsMarshal.AsSpan(collector.mHits)[^1];
			CHECK_APPROX_EQUAL(result.mFraction, (15.0f - 0.2f) / 30.0f, 1.0e-4f);
			CHECK_APPROX_EQUAL(result.mPenetrationAxis.Normalized(), new Vec3(0, 0, -1), 1.0e-3f);
			CHECK(result.mPenetrationDepth == 0.0f);
			CHECK_APPROX_EQUAL(result.mContactPointOn1, Vec3.sZero(), 1.0e-3f);
			CHECK_APPROX_EQUAL(result.mContactPointOn2, Vec3.sZero(), 1.0e-3f);
			CHECK(!result.mIsBackFaceHit);
		}

		{
			// Hit back face -> ignored
			ShapeCast shape_cast = new ShapeCast(sphere, Vec3.sOne(), Mat44.sTranslation(new Vec3(0, 0, -15)), new Vec3(0, 0, 30));
			ShapeCastSettings cast_settings = new ShapeCastSettings();
			cast_settings.mBackFaceModeTriangles = EBackFaceMode.IgnoreBackFaces;
			cast_settings.mBackFaceModeConvex = EBackFaceMode.IgnoreBackFaces;
			cast_settings.mReturnDeepestPoint = false;
			AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> collector = new AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>();
			CollisionDispatch.sCastShapeVsShapeLocalSpace(shape_cast, cast_settings, inTriangle, Vec3.sOne(), new ShapeFilter(), Mat44.sIdentity(), new SubShapeIDCreator(), new SubShapeIDCreator(), collector);
			CHECK(collector.mHits.Count == 0);

			// Hit back face -> collision
			cast_settings.mBackFaceModeTriangles = EBackFaceMode.CollideWithBackFaces;
			cast_settings.mBackFaceModeConvex = EBackFaceMode.CollideWithBackFaces;
			CollisionDispatch.sCastShapeVsShapeLocalSpace(shape_cast, cast_settings, inTriangle, Vec3.sOne(), new ShapeFilter(), Mat44.sIdentity(), new SubShapeIDCreator(), new SubShapeIDCreator(), collector);
			CHECK(collector.mHits.Count == 1);
			ref ShapeCastResult result = ref CollectionsMarshal.AsSpan(collector.mHits)[^1];
			CHECK_APPROX_EQUAL(result.mFraction, (15.0f - 0.2f) / 30.0f, 1.0e-4f);
			CHECK_APPROX_EQUAL(result.mPenetrationAxis.Normalized(), new Vec3(0, 0, 1), 1.0e-3f);
			CHECK(result.mPenetrationDepth == 0.0f);
			CHECK_APPROX_EQUAL(result.mContactPointOn1, Vec3.sZero(), 1.0e-3f);
			CHECK_APPROX_EQUAL(result.mContactPointOn2, Vec3.sZero(), 1.0e-3f);
			CHECK(result.mIsBackFaceHit);
		}

		{
			// Hit back face while starting in collision -> ignored
			ShapeCast shape_cast = new ShapeCast(sphere, Vec3.sOne(), Mat44.sTranslation(new Vec3(0, 0, -0.1f)), new Vec3(0, 0, 15));
			ShapeCastSettings cast_settings = new ShapeCastSettings();
			cast_settings.mBackFaceModeTriangles = EBackFaceMode.IgnoreBackFaces;
			cast_settings.mBackFaceModeConvex = EBackFaceMode.IgnoreBackFaces;
			cast_settings.mReturnDeepestPoint = true;
			AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> collector = new AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>();
			CollisionDispatch.sCastShapeVsShapeLocalSpace(shape_cast, cast_settings, inTriangle, Vec3.sOne(), new ShapeFilter(), Mat44.sIdentity(), new SubShapeIDCreator(), new SubShapeIDCreator(), collector);
			CHECK(collector.mHits.Count == 0);

			// Hit back face while starting in collision -> collision
			cast_settings.mBackFaceModeTriangles = EBackFaceMode.CollideWithBackFaces;
			cast_settings.mBackFaceModeConvex = EBackFaceMode.CollideWithBackFaces;
			CollisionDispatch.sCastShapeVsShapeLocalSpace(shape_cast, cast_settings, inTriangle, Vec3.sOne(), new ShapeFilter(), Mat44.sIdentity(), new SubShapeIDCreator(), new SubShapeIDCreator(), collector);
			CHECK(collector.mHits.Count == 1);
			ref ShapeCastResult result = ref CollectionsMarshal.AsSpan(collector.mHits)[^1];
			CHECK_APPROX_EQUAL(result.mFraction, 0.0f);
			CHECK_APPROX_EQUAL(result.mPenetrationAxis.Normalized(), new Vec3(0, 0, 1), 1.0e-3f);
			CHECK_APPROX_EQUAL(result.mPenetrationDepth, 0.1f, 1.0e-3f);
			CHECK_APPROX_EQUAL(result.mContactPointOn1, new Vec3(0, 0, 0.1f), 1.0e-3f);
			CHECK_APPROX_EQUAL(result.mContactPointOn2, Vec3.sZero(), 1.0e-3f);
			CHECK(result.mIsBackFaceHit);
		}

		// Hit vertex 1, 2 and 3
		sTestCastSphereVertexOrEdge(sphere, new Vec3(50, 25, 0), new Vec3(-10, -10, 0), inTriangle);
		sTestCastSphereVertexOrEdge(sphere, new Vec3(-50, 25, 0), new Vec3(10, -10, 0), inTriangle);
		sTestCastSphereVertexOrEdge(sphere, new Vec3(0, -25, 0), new Vec3(0, 10, 0), inTriangle);

		// Hit edge 1, 2 and 3
		sTestCastSphereVertexOrEdge(sphere, new Vec3(0, 25, 0), new Vec3(0, -10, 0), inTriangle); // Edge: Vec3(50, 25, 0), Vec3(-50, 25, 0)
		sTestCastSphereVertexOrEdge(sphere, new Vec3(-25, 0, 0), new Vec3(10, 10, 0), inTriangle); // Edge: Vec3(-50, 25, 0), Vec3(0,-25, 0)
		sTestCastSphereVertexOrEdge(sphere, new Vec3(25, 0, 0), new Vec3(-10, 10, 0), inTriangle); // Edge: Float3(0,-25, 0), Float3(50, 25, 0)
	}

	[Fact]
	public void TestCastSphereTriangle()
	{
		// Create triangle
		Shape triangle = new TriangleShapeSettings(new Vec3(50, 25, 0), new Vec3(-50, 25, 0), new Vec3(0, -25, 0)).Create().Get();
		sTestCastSphereTriangle(triangle);

		// Create a triangle mesh shape
		Shape triangle_mesh = new MeshShapeSettings([new Triangle(new Float3(50, 25, 0), new Float3(-50, 25, 0), new Float3(0, -25, 0))]).Create().Get();
		sTestCastSphereTriangle(triangle_mesh);
	}

	// Test CastShape for a (scaled) sphere vs box
	[Fact]
	public void TestCastShapeSphereVsBox()
	{
		PhysicsTestContext c = new PhysicsTestContext();

		// Create box to collide against (shape 2)
		// The box is scaled up by a factor 10 in the X axis and then rotated so that the X axis is up
		BoxShapeSettings box = new BoxShapeSettings(Vec3.sOne());
		ScaledShapeSettings scaled_box = new ScaledShapeSettings(box, new Vec3(10, 1, 1));
		Body body2 = c.CreateBody(scaled_box, new RVec3(0, 1, 0), Quat.sRotation(Vec3.sAxisZ(), 0.5f * JPH_PI), EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, EActivation.DontActivate);

		// Set settings
		ShapeCastSettings settings = new ShapeCastSettings();
		settings.mReturnDeepestPoint = true;
		settings.mBackFaceModeTriangles = EBackFaceMode.CollideWithBackFaces;
		settings.mBackFaceModeConvex = EBackFaceMode.CollideWithBackFaces;

		{
			// Create shape cast
			Shape normal_sphere = new SphereShape(1.0f);
			RShapeCast shape_cast = new RShapeCast(normal_sphere, Vec3.sOne(), RMat44.sTranslation(new RVec3(0, 11, 0)), new Vec3(0, 1, 0));

			// Shape is intersecting at the start
			AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> collector = new AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>();
			c.GetSystem().GetNarrowPhaseQuery().CastShape(shape_cast, settings, RVec3.sZero(), collector);
			CHECK(collector.mHits.Count == 1);
			ref ShapeCastResult result = ref CollectionsMarshal.AsSpan(collector.mHits)[0];
			CHECK(result.mBodyID2 == body2.GetID());
			CHECK_APPROX_EQUAL(result.mFraction, 0.0f);
			CHECK_APPROX_EQUAL(result.mPenetrationAxis.Normalized(), new Vec3(0, -1, 0), 1.0e-3f);
			CHECK_APPROX_EQUAL(result.mPenetrationDepth, 1.0f, 1.0e-5f);
			CHECK_APPROX_EQUAL(result.mContactPointOn1, new Vec3(0, 10, 0), 1.0e-3f);
			CHECK_APPROX_EQUAL(result.mContactPointOn2, new Vec3(0, 11, 0), 1.0e-3f);
			CHECK(!result.mIsBackFaceHit);
		}

		{
			// This repeats the same test as above but uses scaling at all levels and validate that the penetration depth is still correct
			Shape scaled_sphere = new ScaledShape(new SphereShape(0.1f), Vec3.sReplicate(5.0f));
			RShapeCast shape_cast = new RShapeCast(scaled_sphere, Vec3.sReplicate(2.0f), RMat44.sTranslation(new RVec3(0, 11, 0)), new Vec3(0, 1, 0));

			// Shape is intersecting at the start
			AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> collector = new AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>();
			c.GetSystem().GetNarrowPhaseQuery().CastShape(shape_cast, settings, RVec3.sZero(), collector);
			CHECK(collector.mHits.Count == 1);
			ref ShapeCastResult result = ref CollectionsMarshal.AsSpan(collector.mHits)[0];
			CHECK(result.mBodyID2 == body2.GetID());
			CHECK_APPROX_EQUAL(result.mFraction, 0.0f);
			CHECK_APPROX_EQUAL(result.mPenetrationAxis.Normalized(), new Vec3(0, -1, 0), 1.0e-3f);
			CHECK_APPROX_EQUAL(result.mPenetrationDepth, 1.0f, 1.0e-5f);
			CHECK_APPROX_EQUAL(result.mContactPointOn1, new Vec3(0, 10, 0), 1.0e-3f);
			CHECK_APPROX_EQUAL(result.mContactPointOn2, new Vec3(0, 11, 0), 1.0e-3f);
			CHECK(!result.mIsBackFaceHit);
		}
	}

	// Tests casting a cylinder that is touching a capsule. The expectation is that it finds an intersection at fraction 0 and with very little penetration.
	[Fact]
	public void TestCastShapeCylinderVsCapsule()
	{
		PhysicsTestContext c = new PhysicsTestContext();
		CapsuleShapeSettings capsule_shape_settings = new CapsuleShapeSettings(2.03114343f, 7.19732189f);
		c.CreateBody(capsule_shape_settings, RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, EActivation.DontActivate);

		ShapeCastSettings settings = new ShapeCastSettings();
		settings.mUseShrunkenShapeAndConvexRadius = true;

		Shape cylinder_shape = new CylinderShape(0.3f, 0.4975f);
		RShapeCast shape_cast = new RShapeCast(cylinder_shape, Vec3.sOne(), RMat44.sTranslation(new RVec3(-0.951660156f, -2.09155273f, -7.63574218f)), new Vec3(0.00244140625f, -0.0068359375f, 0.0029296875f));

		AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> collector = new AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>();
		c.GetSystem().GetNarrowPhaseQuery().CastShape(shape_cast, settings, RVec3.sZero(), collector);
		CHECK(collector.mHits.Count == 1);
		ref ShapeCastResult result = ref CollectionsMarshal.AsSpan(collector.mHits)[0];
		CHECK(result.mFraction == 0.0f);
		CHECK(result.mPenetrationDepth < 1.0e-4f);
	}

	// Test CastShape ordering according to penetration depth
	[Fact]
	public void TestCastShapePenetrationDepthOrdering()
	{
		PhysicsTestContext c = new PhysicsTestContext();

		// Create box to collide against (shape 2)
		BoxShapeSettings box = new BoxShapeSettings(new Vec3(0.1f, 2.0f, 2.0f));

		// Create 10 boxes that are 0.2 thick in the X axis and 4 in Y and Z, put them all next to each other on the X axis starting from X = 0 going to X = 2
		List<Body> bodies = new List<Body>();
		for (int i = 0; i < 10; ++i)
			bodies.Add(c.CreateBody(box, new RVec3(0.1f + 0.2f * i, 0, 0), Quat.sIdentity(), EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, EActivation.DontActivate));

		// Set settings
		ShapeCastSettings settings = new ShapeCastSettings();
		settings.mReturnDeepestPoint = true;
		settings.mBackFaceModeTriangles = EBackFaceMode.CollideWithBackFaces;
		settings.mBackFaceModeConvex = EBackFaceMode.CollideWithBackFaces;
		settings.mCollisionTolerance = 1.0e-5f; // Increased precision
		settings.mPenetrationTolerance = 1.0e-5f;

		{
			// Create shape cast in X from -5 to 5
			Shape sphere = new SphereShape(1.0f);
			RShapeCast shape_cast = new RShapeCast(sphere, Vec3.sOne(), RMat44.sTranslation(new RVec3(-5, 0, 0)), new Vec3(10, 0, 0));

			// We should hit the first body
			ClosestHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> collector = new ClosestHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>();
			c.GetSystem().GetNarrowPhaseQuery().CastShape(shape_cast, settings, RVec3.sZero(), collector);
			CHECK(collector.HadHit());
			CHECK(collector.mHit.mBodyID2 == bodies[0].GetID());
			CHECK_APPROX_EQUAL(collector.mHit.mFraction, 4.0f / 10.0f);
			CHECK(collector.mHit.mPenetrationAxis.Normalized().Dot(new Vec3(1, 0, 0)) > Cos(DegreesToRadians(1.0f)));
			CHECK_APPROX_EQUAL(collector.mHit.mPenetrationDepth, 0.0f);
			CHECK_APPROX_EQUAL(collector.mHit.mContactPointOn1, new Vec3(0, 0, 0), 2.0e-3f);
			CHECK_APPROX_EQUAL(collector.mHit.mContactPointOn2, new Vec3(0, 0, 0), 2.0e-3f);
			CHECK(!collector.mHit.mIsBackFaceHit);
		}

		{
			// Create shape cast in X from 5 to -5
			Shape sphere = new SphereShape(1.0f);
			RShapeCast shape_cast = new RShapeCast(sphere, Vec3.sOne(), RMat44.sTranslation(new RVec3(5, 0, 0)), new Vec3(-10, 0, 0));

			// We should hit the last body
			ClosestHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> collector = new ClosestHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>();
			c.GetSystem().GetNarrowPhaseQuery().CastShape(shape_cast, settings, RVec3.sZero(), collector);
			CHECK(collector.HadHit());
			CHECK(collector.mHit.mBodyID2 == bodies[^1].GetID());
			CHECK_APPROX_EQUAL(collector.mHit.mFraction, 2.0f / 10.0f, 1.0e-4f);
			CHECK(collector.mHit.mPenetrationAxis.Normalized().Dot(new Vec3(-1, 0, 0)) > Cos(DegreesToRadians(1.0f)));
			CHECK_APPROX_EQUAL(collector.mHit.mPenetrationDepth, 0.0f);
			CHECK_APPROX_EQUAL(collector.mHit.mContactPointOn1, new Vec3(2, 0, 0), 4.0e-4f);
			CHECK_APPROX_EQUAL(collector.mHit.mContactPointOn2, new Vec3(2, 0, 0), 4.0e-4f);
			CHECK(!collector.mHit.mIsBackFaceHit);
		}

		{
			// Create shape cast in X from 1.05 to 11, this should intersect with all bodies and have deepest penetration in bodies[5]
			Shape sphere = new SphereShape(1.0f);
			RShapeCast shape_cast = new RShapeCast(sphere, Vec3.sOne(), RMat44.sTranslation(new RVec3((Real)1.05, 0, 0)), new Vec3(10, 0, 0));

			// We should hit bodies[5]
			AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> collector = new AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>();
			c.GetSystem().GetNarrowPhaseQuery().CastShape(shape_cast, settings, RVec3.sZero(), collector);
			collector.Sort();
			CHECK(collector.mHits.Count == 10);
			ref ShapeCastResult result = ref CollectionsMarshal.AsSpan(collector.mHits)[0];
			CHECK(result.mBodyID2 == bodies[5].GetID());
			CHECK_APPROX_EQUAL(result.mFraction, 0.0f);
			CHECK(result.mPenetrationAxis.Normalized().Dot(new Vec3(1, 0, 0)) > Cos(DegreesToRadians(1.0f)));
			CHECK_APPROX_EQUAL(result.mPenetrationDepth, 1.05f);
			CHECK_APPROX_EQUAL(result.mContactPointOn1, new Vec3(2.05f, 0, 0), 2.0e-5f); // Box starts at 1.0, center of sphere adds 0.05, radius of sphere is 1
			CHECK_APPROX_EQUAL(result.mContactPointOn2, new Vec3(1.0f, 0, 0), 2.0e-5f); // Box starts at 1.0
			CHECK(!result.mIsBackFaceHit);
		}
	}

	// Test casting a capsule against a mesh that is intersecting at fraction 0 and test that it returns the deepest penetration
	private class TestDeepestPenetrationAtFraction0_MyCollector : CastShapeCollector
	{
		public override void AddHit(in ShapeCastResult inResult)
		{
			++mNumHits;
			ForceEarlyOut();
		}

		public int mNumHits = 0;
	}

	[Fact]
	public void TestDeepestPenetrationAtFraction0()
	{
		// Create an n x n grid of triangles
		const int n = 10;
		const float s = 0.1f;
		TriangleList triangles = new TriangleList();
		for (int z = 0; z < n; ++z)
			for (int x = 0; x < n; ++x)
			{
				float fx = s * x - s * n / 2, fz = s * z - s * n / 2;
				triangles.Add(new Triangle(new Vec3(fx, 0, fz), new Vec3(fx, 0, fz + s), new Vec3(fx + s, 0, fz + s)));
				triangles.Add(new Triangle(new Vec3(fx, 0, fz), new Vec3(fx + s, 0, fz + s), new Vec3(fx + s, 0, fz)));
			}
		MeshShapeSettings mesh_settings = new MeshShapeSettings(triangles);

		// Create a compound shape with two copies of the mesh
		StaticCompoundShapeSettings compound_settings = new StaticCompoundShapeSettings();
		compound_settings.AddShape(Vec3.sZero(), Quat.sIdentity(), mesh_settings);
		compound_settings.AddShape(new Vec3(0, -0.01f, 0), Quat.sIdentity(), mesh_settings); // This will not result in the deepest penetration

		// Add it to the scene
		PhysicsTestContext c = new PhysicsTestContext();
		c.CreateBody(compound_settings, RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, EActivation.DontActivate);

		// Add the same compound a little bit lower (this will not result in the deepest penetration)
		c.CreateBody(compound_settings, new RVec3(0, (Real)(-0.1), 0), Quat.sIdentity(), EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, EActivation.DontActivate);

		// We want the deepest hit
		ShapeCastSettings cast_settings = new ShapeCastSettings();
		cast_settings.mReturnDeepestPoint = true;

		// Create capsule to test
		const float capsule_half_height = 2.0f;
		const float capsule_radius = 1.0f;
		Shape cast_shape = new CapsuleShape(capsule_half_height, capsule_radius);

		// Cast the shape starting inside the mesh with a long distance so that internally in the mesh shape the RayAABox4 test will return a low negative fraction.
		// This used to be confused with the penetration depth and would cause an early out and return the wrong result.
		const float capsule_offset = 0.1f;
		RShapeCast shape_cast = new RShapeCast(cast_shape, Vec3.sOne(), RMat44.sTranslation(new RVec3(0, capsule_half_height + capsule_offset, 0)), new Vec3(0, -100, 0));

		// Cast first using the closest hit collector
		ClosestHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> collector = new ClosestHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>();
		c.GetSystem().GetNarrowPhaseQuery().CastShape(shape_cast, cast_settings, RVec3.sZero(), collector);

		// Check that it indeed found a hit at fraction 0 with the deepest penetration of all triangles
		CHECK(collector.HadHit());
		CHECK(collector.mHit.mFraction == 0.0f);
		CHECK_APPROX_EQUAL(collector.mHit.mPenetrationDepth, capsule_radius - capsule_offset, 1.0e-4f);
		CHECK_APPROX_EQUAL(collector.mHit.mPenetrationAxis.Normalized(), new Vec3(0, -1, 0));
		CHECK_APPROX_EQUAL(collector.mHit.mContactPointOn2, Vec3.sZero());

		// Cast again while triggering a force early out after the first hit
		TestDeepestPenetrationAtFraction0_MyCollector collector2 = new TestDeepestPenetrationAtFraction0_MyCollector();
		c.GetSystem().GetNarrowPhaseQuery().CastShape(shape_cast, cast_settings, RVec3.sZero(), collector2);

		// Ensure that we indeed stopped after the first hit
		CHECK(collector2.mNumHits == 1);
	}

	// Test a problem case where a sphere cast would incorrectly hit a degenerate triangle (see: https://github.com/jrouwe/JoltPhysics/issues/886)
	[Fact]
	public void TestCastSphereVsDegenerateTriangle()
	{
		AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> collector = new AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>();
		SphereShape sphere = new SphereShape(0.2f);
		ShapeCast cast = new ShapeCast(sphere, Vec3.sOne(), Mat44.sTranslation(new Vec3(14.8314590f, 8.19055080f, -4.30825043f)), new Vec3(-0.0988006592f, 5.96046448e-08f, 0.000732421875f));
		ShapeCastSettings settings = new ShapeCastSettings();
		CastSphereVsTriangles caster = new CastSphereVsTriangles(cast, settings, Vec3.sOne(), Mat44.sIdentity(), new SubShapeIDCreator(), collector);
		caster.Cast(new Vec3(14.5536213f, 10.5973721f, -0.00600051880f), new Vec3(14.5536213f, 10.5969315f, -3.18638134f), new Vec3(14.5536213f, 10.5969315f, -5.18637228f), 0b111, new SubShapeID());
		CHECK(!collector.HadHit());
	}

	// Test casting a box against a degenerate triangle (a line)
	[Fact]
	public void TestCastBoxVsLineTriangle()
	{
		AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> collector = new AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>();
		BoxShape box = new BoxShape(Vec3.sReplicate(1.0f));
		ShapeCast cast = new ShapeCast(box, Vec3.sOne(), Mat44.sTranslation(new Vec3(-2, 0, 0)), new Vec3(2, 0, 0));
		ShapeCastSettings settings = new ShapeCastSettings();
		CastConvexVsTriangles caster = new CastConvexVsTriangles(cast, settings, Vec3.sOne(), Mat44.sIdentity(), new SubShapeIDCreator(), collector);
		caster.Cast(new Vec3(0, 0, 0), new Vec3(1, 0, 0), new Vec3(2, 0, 0), 0, new SubShapeID());
		CHECK(collector.HadHit());
		ref ShapeCastResult hit = ref CollectionsMarshal.AsSpan(collector.mHits)[0];
		CHECK_APPROX_EQUAL(hit.mFraction, 0.5f);
		CHECK_APPROX_EQUAL(hit.mContactPointOn1, new Vec3(0, 0, 0));
		CHECK_APPROX_EQUAL(hit.mContactPointOn2, new Vec3(0, 0, 0));
		CHECK_APPROX_EQUAL(hit.mPenetrationDepth, 0);
		CHECK_APPROX_EQUAL(hit.mPenetrationAxis.Normalized(), Vec3.sAxisX());
		CHECK(!hit.mIsBackFaceHit);
	}

	// Test casting a box against a degenerate triangle (a point)
	[Fact]
	public void TestCastBoxVsPointTriangle()
	{
		AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> collector = new AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>();
		BoxShape box = new BoxShape(Vec3.sReplicate(1.0f));
		ShapeCast cast = new ShapeCast(box, Vec3.sOne(), Mat44.sTranslation(new Vec3(3, 0, 0)), new Vec3(-2, 0, 0));
		ShapeCastSettings settings = new ShapeCastSettings();
		CastConvexVsTriangles caster = new CastConvexVsTriangles(cast, settings, Vec3.sOne(), Mat44.sIdentity(), new SubShapeIDCreator(), collector);
		caster.Cast(new Vec3(1, 0, 0), new Vec3(1, 0, 0), new Vec3(1, 0, 0), 0, new SubShapeID());
		CHECK(collector.HadHit());
		ref ShapeCastResult hit = ref CollectionsMarshal.AsSpan(collector.mHits)[0];
		CHECK_APPROX_EQUAL(hit.mFraction, 0.5f);
		CHECK_APPROX_EQUAL(hit.mContactPointOn1, new Vec3(1, 0, 0));
		CHECK_APPROX_EQUAL(hit.mContactPointOn2, new Vec3(1, 0, 0));
		CHECK_APPROX_EQUAL(hit.mPenetrationDepth, 0);
		CHECK_APPROX_EQUAL(hit.mPenetrationAxis.Normalized(), -Vec3.sAxisX());
		CHECK(!hit.mIsBackFaceHit);
	}

	// Test casting a box with zero movement against a degenerate triangle (a point)
	[Fact]
	public void TestDegenerateCastBoxVsPointTriangle()
	{
		AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> collector = new AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>();
		BoxShape box = new BoxShape(Vec3.sReplicate(1.0f));
		ShapeCast cast = new ShapeCast(box, Vec3.sOne(), Mat44.sTranslation(new Vec3(1.5f, 0, 0)), Vec3.sZero());
		ShapeCastSettings settings = new ShapeCastSettings();
		settings.mReturnDeepestPoint = true;
		CastConvexVsTriangles caster = new CastConvexVsTriangles(cast, settings, Vec3.sOne(), Mat44.sIdentity(), new SubShapeIDCreator(), collector);
		caster.Cast(new Vec3(1, 0, 0), new Vec3(1, 0, 0), new Vec3(1, 0, 0), 0, new SubShapeID());
		CHECK(collector.HadHit());
		ref ShapeCastResult hit = ref CollectionsMarshal.AsSpan(collector.mHits)[0];
		CHECK(hit.mFraction == 0.0f);
		CHECK_APPROX_EQUAL(hit.mContactPointOn1, new Vec3(0.5f, 0, 0));
		CHECK_APPROX_EQUAL(hit.mContactPointOn2, new Vec3(1, 0, 0));
		CHECK_APPROX_EQUAL(hit.mPenetrationDepth, 0.5f);
		CHECK_APPROX_EQUAL(hit.mPenetrationAxis.Normalized(), -Vec3.sAxisX());
		CHECK(!hit.mIsBackFaceHit);
	}

	// Test casting a sphere against a degenerate triangle (a line)
	[Fact]
	public void TestCastSphereVsLineTriangle()
	{
		AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> collector = new AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>();
		SphereShape sphere = new SphereShape(1.0f);
		ShapeCast cast = new ShapeCast(sphere, Vec3.sOne(), Mat44.sTranslation(new Vec3(-2, 0, 0)), new Vec3(2, 0, 0));
		ShapeCastSettings settings = new ShapeCastSettings();
		CastSphereVsTriangles caster = new CastSphereVsTriangles(cast, settings, Vec3.sOne(), Mat44.sIdentity(), new SubShapeIDCreator(), collector);
		caster.Cast(new Vec3(0, 0, 0), new Vec3(1, 0, 0), new Vec3(2, 0, 0), 0, new SubShapeID());
		CHECK(collector.HadHit());
		ref ShapeCastResult hit = ref CollectionsMarshal.AsSpan(collector.mHits)[0];
		CHECK_APPROX_EQUAL(hit.mFraction, 0.5f);
		CHECK_APPROX_EQUAL(hit.mContactPointOn1, new Vec3(0, 0, 0));
		CHECK_APPROX_EQUAL(hit.mContactPointOn2, new Vec3(0, 0, 0));
		CHECK_APPROX_EQUAL(hit.mPenetrationDepth, 0);
		CHECK_APPROX_EQUAL(hit.mPenetrationAxis.Normalized(), Vec3.sAxisX());
		CHECK(!hit.mIsBackFaceHit);
	}

	// Test casting a sphere against a degenerate triangle (a point)
	[Fact]
	public void TestCastSphereVsPointTriangle()
	{
		AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> collector = new AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>();
		SphereShape sphere = new SphereShape(1.0f);
		ShapeCast cast = new ShapeCast(sphere, Vec3.sOne(), Mat44.sTranslation(new Vec3(3, 0, 0)), new Vec3(-2, 0, 0));
		ShapeCastSettings settings = new ShapeCastSettings();
		CastSphereVsTriangles caster = new CastSphereVsTriangles(cast, settings, Vec3.sOne(), Mat44.sIdentity(), new SubShapeIDCreator(), collector);
		caster.Cast(new Vec3(1, 0, 0), new Vec3(1, 0, 0), new Vec3(1, 0, 0), 0, new SubShapeID());
		CHECK(collector.HadHit());
		ref ShapeCastResult hit = ref CollectionsMarshal.AsSpan(collector.mHits)[0];
		CHECK_APPROX_EQUAL(hit.mFraction, 0.5f);
		CHECK_APPROX_EQUAL(hit.mContactPointOn1, new Vec3(1, 0, 0));
		CHECK_APPROX_EQUAL(hit.mContactPointOn2, new Vec3(1, 0, 0));
		CHECK_APPROX_EQUAL(hit.mPenetrationDepth, 0);
		CHECK_APPROX_EQUAL(hit.mPenetrationAxis.Normalized(), -Vec3.sAxisX());
		CHECK(!hit.mIsBackFaceHit);
	}

	// Test casting a sphere with zero movement against a degenerate triangle (a point)
	[Fact]
	public void TestDegenerateCastSphereVsPointTriangle()
	{
		AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> collector = new AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>();
		SphereShape sphere = new SphereShape(1.0f);
		ShapeCast cast = new ShapeCast(sphere, Vec3.sOne(), Mat44.sTranslation(new Vec3(1.5f, 0, 0)), Vec3.sZero());
		ShapeCastSettings settings = new ShapeCastSettings();
		CastSphereVsTriangles caster = new CastSphereVsTriangles(cast, settings, Vec3.sOne(), Mat44.sIdentity(), new SubShapeIDCreator(), collector);
		caster.Cast(new Vec3(1, 0, 0), new Vec3(1, 0, 0), new Vec3(1, 0, 0), 0, new SubShapeID());
		CHECK(collector.HadHit());
		ref ShapeCastResult hit = ref CollectionsMarshal.AsSpan(collector.mHits)[0];
		CHECK(hit.mFraction == 0.0f);
		CHECK_APPROX_EQUAL(hit.mContactPointOn1, new Vec3(0.5f, 0, 0));
		CHECK_APPROX_EQUAL(hit.mContactPointOn2, new Vec3(1, 0, 0));
		CHECK_APPROX_EQUAL(hit.mPenetrationDepth, 0.5f);
		CHECK_APPROX_EQUAL(hit.mPenetrationAxis.Normalized(), -Vec3.sAxisX());
		CHECK(!hit.mIsBackFaceHit);
	}

	// Override ClosestHitPerBodyCollisionCollector so that we can count the number of calls to AddHit
	private class TestClosestHitPerBodyCollisionCollector_MyClosestHitPerBodyCollisionCollector : ClosestHitPerBodyCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>
	{
		public override void AddHit(in ShapeCastResult inResult)
		{
			base.AddHit(inResult);

			++mNumCalls;
		}

		public int mNumCalls = 0;
	}

	// Test ClosestHitPerBodyCollisionCollector
	[Fact]
	public void TestClosestHitPerBodyCollisionCollector()
	{
		PhysicsTestContext c = new PhysicsTestContext();

		// Create a 1 by 1 by 1 box consisting of 10 slabs
		StaticCompoundShapeSettings compound_settings = new StaticCompoundShapeSettings();
		for (int i = 0; i < 10; ++i)
			compound_settings.AddShape(new Vec3(0.1f * i - 0.45f, 0, 0), Quat.sIdentity(), new BoxShape(new Vec3(0.05f, 0.5f, 0.5f)));

		// Create 2 instances
		Body body1 = c.CreateBody(compound_settings, RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, EActivation.DontActivate);
		Body body2 = c.CreateBody(compound_settings, new RVec3((Real)1.0, 0, 0), Quat.sIdentity(), EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, EActivation.DontActivate);

		ShapeCastSettings cast_settings = new ShapeCastSettings();

		SphereShape sphere = new SphereShape(0.1f);

		{
			RShapeCast shape_cast = new RShapeCast(sphere, Vec3.sOne(), RMat44.sTranslation(new RVec3(-1, 0, 0)), new Vec3(3, 0, 0));

			// Check that the all hit collector finds 20 hits (2 x 10 slabs)
			AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> all_collector = new AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>();
			c.GetSystem().GetNarrowPhaseQuery().CastShape(shape_cast, cast_settings, RVec3.sZero(), all_collector);
			all_collector.Sort();
			CHECK(all_collector.mHits.Count == 20);
			for (int i = 0; i < 10; ++i)
			{
				CHECK(all_collector.mHits[i].mBodyID2 == body1.GetID());
				CHECK_APPROX_EQUAL(all_collector.mHits[i].mContactPointOn1, new Vec3(-0.5f + 0.1f * i, 0, 0));
			}
			for (int i = 0; i < 10; ++i)
			{
				CHECK(all_collector.mHits[10 + i].mBodyID2 == body2.GetID());
				CHECK_APPROX_EQUAL(all_collector.mHits[10 + i].mContactPointOn1, new Vec3(0.5f + 0.1f * i, 0, 0));
			}

			// Check that the closest hit per body collector only finds 2
			TestClosestHitPerBodyCollisionCollector_MyClosestHitPerBodyCollisionCollector closest_collector = new TestClosestHitPerBodyCollisionCollector_MyClosestHitPerBodyCollisionCollector();
			c.GetSystem().GetNarrowPhaseQuery().CastShape(shape_cast, cast_settings, RVec3.sZero(), closest_collector);
			CHECK(closest_collector.mNumCalls == 2); // Spatial ordering by the broad phase and compound shape and the early out value should have resulted in only 2 calls to AddHit
			closest_collector.Sort();
			CHECK(closest_collector.mHits.Count == 2);
			CHECK(closest_collector.mHits[0].mBodyID2 == body1.GetID());
			CHECK_APPROX_EQUAL(closest_collector.mHits[0].mContactPointOn1, new Vec3(-0.5f, 0, 0));
			CHECK(closest_collector.mHits[1].mBodyID2 == body2.GetID());
			CHECK_APPROX_EQUAL(closest_collector.mHits[1].mContactPointOn1, new Vec3(0.5f, 0, 0));
		}

		{
			// Cast in reverse direction
			RShapeCast shape_cast = new RShapeCast(sphere, Vec3.sOne(), RMat44.sTranslation(new RVec3(2, 0, 0)), new Vec3(-3, 0, 0));

			// Check that the all hit collector finds 20 hits (2 x 10 slabs)
			AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> all_collector = new AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>();
			c.GetSystem().GetNarrowPhaseQuery().CastShape(shape_cast, cast_settings, RVec3.sZero(), all_collector);
			all_collector.Sort();
			CHECK(all_collector.mHits.Count == 20);
			for (int i = 0; i < 10; ++i)
			{
				CHECK(all_collector.mHits[i].mBodyID2 == body2.GetID());
				CHECK_APPROX_EQUAL(all_collector.mHits[i].mContactPointOn1, new Vec3(1.5f - 0.1f * i, 0, 0));
			}
			for (int i = 0; i < 10; ++i)
			{
				CHECK(all_collector.mHits[10 + i].mBodyID2 == body1.GetID());
				CHECK_APPROX_EQUAL(all_collector.mHits[10 + i].mContactPointOn1, new Vec3(0.5f - 0.1f * i, 0, 0));
			}

			// Check that the closest hit per body collector only finds 2
			TestClosestHitPerBodyCollisionCollector_MyClosestHitPerBodyCollisionCollector closest_collector = new TestClosestHitPerBodyCollisionCollector_MyClosestHitPerBodyCollisionCollector();
			c.GetSystem().GetNarrowPhaseQuery().CastShape(shape_cast, cast_settings, RVec3.sZero(), closest_collector);
			CHECK(closest_collector.mNumCalls == 2); // Spatial ordering by the broad phase and compound shape and the early out value should have resulted in only 2 calls to AddHit
			closest_collector.Sort();
			CHECK(closest_collector.mHits.Count == 2);
			CHECK(closest_collector.mHits[0].mBodyID2 == body2.GetID());
			CHECK_APPROX_EQUAL(closest_collector.mHits[0].mContactPointOn1, new Vec3(1.5f, 0, 0));
			CHECK(closest_collector.mHits[1].mBodyID2 == body1.GetID());
			CHECK_APPROX_EQUAL(closest_collector.mHits[1].mContactPointOn1, new Vec3(0.5f, 0, 0));
		}
	}

	// Test 2D shape cast against a box
	[Fact]
	public void TestCast2DBoxVsBox()
	{
		Shape box_shape;
		{
			float size = 5.0f;
			float thickness = 1.0f;
			List<Vec3> points = [
				new Vec3(-size, -size, thickness),
				new Vec3(size, -size, thickness),
				new Vec3(size, size, thickness),
				new Vec3(-size, size, thickness),
				new Vec3(-size, -size, -thickness),
				new Vec3(size, -size, -thickness),
				new Vec3(size, size, -thickness),
				new Vec3(-size, size, -thickness),
			];
			ConvexHullShapeSettings box_shape_settings = new ConvexHullShapeSettings(points);
			box_shape_settings.mMaxConvexRadius = 0.0f;
			box_shape = box_shape_settings.Create().Get();
		}

		Shape cast_shape;
		{
			float size = 1.0f;
			List<Vec3> points = [
				new Vec3(-size, -size, 0),
				new Vec3(size, -size, 0),
				new Vec3(size, size, 0),
				new Vec3(-size, size, 0),
			];
			ConvexHullShapeSettings cast_shape_settings = new ConvexHullShapeSettings(points);
			cast_shape_settings.mMaxConvexRadius = 0.0f;
			cast_shape = cast_shape_settings.Create().Get();
		}

		// The 2d box cast touches the surface of the box at the start and moves into it
		ShapeCastSettings settings = new ShapeCastSettings();
		settings.mReturnDeepestPoint = true;
		ShapeCast shape_cast = new ShapeCast(cast_shape, Vec3.sOne(), Mat44.sTranslation(new Vec3(0, 0, 1)), new Vec3(0, 0, -10));
		ClosestHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> cast_shape_collector = new ClosestHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>();
		CollisionDispatch.sCastShapeVsShapeLocalSpace(shape_cast, settings, box_shape, Vec3.sOne(), new ShapeFilter(), Mat44.sIdentity(), new SubShapeIDCreator(), new SubShapeIDCreator(), cast_shape_collector);

		CHECK(cast_shape_collector.HadHit());
		CHECK(cast_shape_collector.mHit.mFraction == 0.0f);
		CHECK_APPROX_EQUAL(cast_shape_collector.mHit.mPenetrationAxis.Normalized(), new Vec3(0, 0, -1));
		CHECK_APPROX_EQUAL(cast_shape_collector.mHit.mPenetrationDepth, 0.0f);
		CHECK_APPROX_EQUAL(cast_shape_collector.mHit.mContactPointOn1, new Vec3(0, 0, 1), 1.0e-4f);
		CHECK_APPROX_EQUAL(cast_shape_collector.mHit.mContactPointOn2, new Vec3(0, 0, 1), 1.0e-4f);
	}

	// Test CastShape with extra convex radius
	[Fact]
	public void TestCastShapeExtraConvexRadius()
	{
		// Set settings
		ShapeCastSettings settings = new ShapeCastSettings();
		settings.mExtraConvexRadius = 0.5f; // Add 0.5 extra radius
		settings.mReturnDeepestPoint = true;
		settings.mBackFaceModeTriangles = EBackFaceMode.CollideWithBackFaces;
		settings.mBackFaceModeConvex = EBackFaceMode.CollideWithBackFaces;

		// Create a scaled sphere: effective radius=0.5
		Shape scaled_sphere = new ScaledShape(new SphereShape(0.1f), Vec3.sReplicate(5.0f));

		// Scale the sphere during the cast: effective radius=2
		// We want to hit an object at y=11, we start it at y=14 so it should hit after moving by 0.5
		// Cast length is set low enough so that when the bounding box of the swept object is not enlarged by 0.5, it will hit the target object
		RShapeCast shape_cast = new RShapeCast(scaled_sphere, Vec3.sReplicate(4.0f), RMat44.sTranslation(new RVec3(0, 14, 0)), new Vec3(0, -0.8f, 0));

		{
			PhysicsTestContext c = new PhysicsTestContext();

			// Create box to collide against, effective top of box is at y=11
			BoxShapeSettings box = new BoxShapeSettings(Vec3.sOne());
			ScaledShapeSettings scaled_box = new ScaledShapeSettings(box, new Vec3(10, 1, 1));
			Body body2 = c.CreateBody(scaled_box, new RVec3(0, 1, 0), Quat.sRotation(Vec3.sAxisZ(), 0.5f * JPH_PI), EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, EActivation.DontActivate);

			// Shape is intersecting at the start
			AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> collector = new AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>();
			c.GetSystem().GetNarrowPhaseQuery().CastShape(shape_cast, settings, RVec3.sZero(), collector);
			CHECK(collector.mHits.Count == 1);
			ref ShapeCastResult result = ref CollectionsMarshal.AsSpan(collector.mHits)[0];
			CHECK(result.mBodyID2 == body2.GetID());
			CHECK_APPROX_EQUAL(result.mFraction, 0.5f / 0.8f);
			CHECK_APPROX_EQUAL(result.mPenetrationAxis.Normalized(), new Vec3(0, -1, 0));
			CHECK(result.mPenetrationDepth == 0);
			CHECK_APPROX_EQUAL(result.mContactPointOn1, new Vec3(0, 11, 0));
			CHECK_APPROX_EQUAL(result.mContactPointOn2, new Vec3(0, 11, 0));
			CHECK(!result.mIsBackFaceHit);
		}

		{
			PhysicsTestContext c = new PhysicsTestContext();

			// Create triangle to collide against, triangle is at y=11
			TriangleShapeSettings triangle = new TriangleShapeSettings(new Vec3(50, 10, 0), new Vec3(-50, 10, 0), new Vec3(0, 10, 50));
			Body body2 = c.CreateBody(triangle, new RVec3(0, 1, 0), Quat.sIdentity(), EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, EActivation.DontActivate);

			// Shape is intersecting at the start
			AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> collector = new AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>();
			c.GetSystem().GetNarrowPhaseQuery().CastShape(shape_cast, settings, RVec3.sZero(), collector);
			CHECK(collector.mHits.Count == 1);
			ref ShapeCastResult result = ref CollectionsMarshal.AsSpan(collector.mHits)[0];
			CHECK(result.mBodyID2 == body2.GetID());
			CHECK_APPROX_EQUAL(result.mFraction, 0.5f / 0.8f);
			CHECK_APPROX_EQUAL(result.mPenetrationAxis.Normalized(), new Vec3(0, -1, 0));
			CHECK(result.mPenetrationDepth == 0);
			CHECK_APPROX_EQUAL(result.mContactPointOn1, new Vec3(0, 11, 0));
			CHECK_APPROX_EQUAL(result.mContactPointOn2, new Vec3(0, 11, 0));
			CHECK(!result.mIsBackFaceHit);
		}
	}

	// Test CastShape between two boxes that are initially intersecting and off center
	[Fact]
	public void TestCastShapeInitiallyIntersecting()
	{
		PhysicsTestContext c = new PhysicsTestContext();
		c.CreateBox(RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, new Vec3(1.5f, 0.5f, 1.5f), EActivation.DontActivate);

		Shape box_shape = new BoxShape(new Vec3(0.5f, 0.5f, 0.5f));
		RShapeCast shape_cast = new RShapeCast(box_shape, Vec3.sReplicate(1.0f), RMat44.sRotationTranslation(Quat.sIdentity(), new RVec3((Real)0.01, (Real)0.95, 0)), new Vec3(0, -0.5f, 0));

		ShapeCastSettings settings = new ShapeCastSettings();
		ClosestHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> collector = new ClosestHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>();
		c.GetSystem().GetNarrowPhaseQuery().CastShape(shape_cast, settings, RVec3.sZero(), collector);

		CHECK(collector.HadHit());
		CHECK(collector.mHit.mFraction == 0.0f);
		CHECK(!collector.mHit.mIsBackFaceHit);
	}
}
