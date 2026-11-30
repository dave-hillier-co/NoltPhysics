// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class ActiveEdgesTest
{
	private const float CapsuleProbeOffset = 0.1f; // How much to offset the probe from y = 0 in order to avoid hitting a back instead of a front face
	private const float CapsuleRadius = 0.1f;

	// Create a capsule as our probe
	private static Shape CreateProbeCapsule()
	{
		// Ensure capsule is long enough so that when active edges mode is on, we will always get a horizontal penetration axis rather than a vertical one
		CapsuleShapeSettings capsule = new(1.0f, CapsuleRadius);
		return capsule.Create().Get();
	}

	// Create a flat mesh shape consisting of 7 x 7 quads, we know that only the outer edges of this shape are active
	private static ShapeSettings CreateMeshShape()
	{
		TriangleList triangles = new();
		for (int z = 0; z < 7; ++z)
			for (int x = 0; x < 7; ++x)
			{
				float fx = (float)x - 3.5f, fz = (float)z - 3.5f;
				triangles.Add(new Triangle(new Vec3(fx, 0, fz), new Vec3(fx, 0, fz + 1), new Vec3(fx + 1, 0, fz + 1)));
				triangles.Add(new Triangle(new Vec3(fx, 0, fz), new Vec3(fx + 1, 0, fz + 1), new Vec3(fx + 1, 0, fz)));
			}

		return new MeshShapeSettings(triangles);
	}

	// Create a flat height field shape that has the same properties as the mesh shape
	private static ShapeSettings CreateHeightFieldShape()
	{
		Span<float> samples = stackalloc float[8*8];
		samples.Clear();
		return new HeightFieldShapeSettings(samples, new Vec3(-3.5f, 0, -3.5f), Vec3.One(), 8);
	}

	// This struct indicates what we hope to find as hit
	private struct ExpectedHit
	{
		public Vec3		mPosition;
		public Vec3		mPenetrationAxis;
	}

	// Compare expected hits with returned hits
	// C++ template <class ResultType> is instantiated with CollideShapeResult and ShapeCastResult, which are unrelated structs in C#, so one overload per instantiation
	private static void CheckMatch(List<CollideShapeResult> inResult, List<ExpectedHit> expectedHits, float accuracySq)
	{
		CHECK(inResult.Count == expectedHits.Count);

		foreach (ExpectedHit hit in expectedHits)
		{
			bool found = false;
			foreach (CollideShapeResult result in inResult)
				if (result.mContactPointOn2.IsClose(hit.mPosition, accuracySq)
					&& result.mPenetrationAxis.Normalized().IsClose(hit.mPenetrationAxis, accuracySq))
				{
					found = true;
					break;
				}
			CHECK(found);
		}
	}

	private static void CheckMatch(List<ShapeCastResult> inResult, List<ExpectedHit> expectedHits, float accuracySq)
	{
		CHECK(inResult.Count == expectedHits.Count);

		foreach (ExpectedHit hit in expectedHits)
		{
			bool found = false;
			foreach (ShapeCastResult result in inResult)
				if (result.mContactPointOn2.IsClose(hit.mPosition, accuracySq)
					&& result.mPenetrationAxis.Normalized().IsClose(hit.mPenetrationAxis, accuracySq))
				{
					found = true;
					break;
				}
			CHECK(found);
		}
	}

	// Collide our probe against the test shape and validate the hit results
	private static void TestCollideShape(Shape probeShape, Shape testShape, Vec3Arg testShapeScale, in CollideShapeSettings settings, Vec3Arg probeShapePos, List<ExpectedHit> expectedHits)
	{
		AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new();
		CollisionDispatch.CollideShapeVsShape(probeShape, testShape, Vec3.One(), testShapeScale, Mat44.Translation(probeShapePos), Mat44.Identity(), new SubShapeIDCreator(), new SubShapeIDCreator(), settings, collector);

		CheckMatch(collector.mHits, expectedHits, 1.0e-8f);
	}

	// Collide a probe shape against our test shape in various locations to verify active edge behavior
	private static void TestCollideShape(ShapeSettings testShape, Vec3Arg testShapeScale, bool activeEdgesOnly)
	{
		CollideShapeSettings settings = new();
		settings.mActiveEdgeMode = activeEdgesOnly ? EActiveEdgeMode.CollideOnlyWithActive : EActiveEdgeMode.CollideWithAll;

		Shape test_shape = testShape.Create().Get();
		Shape capsule = CreateProbeCapsule();

		// Test hitting all active edges
		TestCollideShape(capsule, test_shape, testShapeScale, settings, new Vec3(-3.5f, CapsuleProbeOffset, 0), [new ExpectedHit { mPosition = new Vec3(-3.5f, 0, 0), mPenetrationAxis = new Vec3(1, 0, 0) }]);
		TestCollideShape(capsule, test_shape, testShapeScale, settings, new Vec3(3.5f, CapsuleProbeOffset, 0), [new ExpectedHit { mPosition = new Vec3(3.5f, 0, 0), mPenetrationAxis = new Vec3(-1, 0, 0) }]);
		TestCollideShape(capsule, test_shape, testShapeScale, settings, new Vec3(0, CapsuleProbeOffset, -3.5f), [new ExpectedHit { mPosition = new Vec3(0, 0, -3.5f), mPenetrationAxis = new Vec3(0, 0, 1) }]);
		TestCollideShape(capsule, test_shape, testShapeScale, settings, new Vec3(0, CapsuleProbeOffset, 3.5f), [new ExpectedHit { mPosition = new Vec3(0, 0, 3.5f), mPenetrationAxis = new Vec3(0, 0, -1) }]);

		// Test hitting internal edges, this should return two hits
		TestCollideShape(capsule, test_shape, testShapeScale, settings, new Vec3(-2.5f, CapsuleProbeOffset, 0), [new ExpectedHit { mPosition = new Vec3(-2.5f, 0, 0), mPenetrationAxis = activeEdgesOnly ? new Vec3(0, -1, 0) : new Vec3(-1, 0, 0) }, new ExpectedHit { mPosition = new Vec3(-2.5f, 0, 0), mPenetrationAxis = activeEdgesOnly ? new Vec3(0, -1, 0) : new Vec3(1, 0, 0) }]);
		TestCollideShape(capsule, test_shape, testShapeScale, settings, new Vec3(0, CapsuleProbeOffset, -2.5f), [new ExpectedHit { mPosition = new Vec3(0, 0, -2.5f), mPenetrationAxis = activeEdgesOnly ? new Vec3(0, -1, 0) : new Vec3(0, 0, -1) }, new ExpectedHit { mPosition = new Vec3(0, 0, -2.5f), mPenetrationAxis = activeEdgesOnly ? new Vec3(0, -1, 0) : new Vec3(0, 0, -1) }]);

		// Test hitting an interior diagonal, this should return two hits
		TestCollideShape(capsule, test_shape, testShapeScale, settings, new Vec3(-3.0f, CapsuleProbeOffset, 0), [new ExpectedHit { mPosition = new Vec3(-3.0f, 0, 0), mPenetrationAxis = activeEdgesOnly ? new Vec3(0, -1, 0) : (testShapeScale * new Vec3(1, 0, -1)).Normalized() }, new ExpectedHit { mPosition = new Vec3(-3.0f, 0, 0), mPenetrationAxis = activeEdgesOnly ? new Vec3(0, -1, 0) : (testShapeScale * new Vec3(-1, 0, 1)).Normalized() }]);
	}

	[Fact]
	public void CollideShapeMesh()
	{
		ShapeSettings shape = CreateMeshShape();

		TestCollideShape(shape, Vec3.One(), false);

		TestCollideShape(shape, Vec3.One(), true);

		TestCollideShape(shape, new Vec3(-1, 1, 1), false);

		TestCollideShape(shape, new Vec3(-1, 1, 1), true);
	}

	[Fact]
	public void CollideShapeHeightField()
	{
		ShapeSettings shape = CreateHeightFieldShape();

		TestCollideShape(shape, Vec3.One(), false);

		TestCollideShape(shape, Vec3.One(), true);

		TestCollideShape(shape, new Vec3(-1, 1, 1), false);

		TestCollideShape(shape, new Vec3(-1, 1, 1), true);
	}

	// Cast our probe against the test shape and validate the hit results
	private static void TestCastShape(Shape probeShape, Shape testShape, Vec3Arg testShapeScale, in ShapeCastSettings settings, Vec3Arg probeShapePos, Vec3Arg probeShapeDirection, List<ExpectedHit> expectedHits)
	{
		AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> collector = new();
		ShapeCast shapeCast = new(probeShape, Vec3.One(), Mat44.Translation(probeShapePos), probeShapeDirection);
		CollisionDispatch.CastShapeVsShapeLocalSpace(shapeCast, settings, testShape, testShapeScale, new ShapeFilter(), Mat44.Identity(), new SubShapeIDCreator(), new SubShapeIDCreator(), collector);

		CheckMatch(collector.mHits, expectedHits, 1.0e-6f);
	}

	// Cast a probe shape against our test shape in various locations to verify active edge behavior
	private static void TestCastShape(ShapeSettings testShape, Vec3Arg testShapeScale, bool activeEdgesOnly)
	{
		ShapeCastSettings settings = new();
		settings.mActiveEdgeMode = activeEdgesOnly ? EActiveEdgeMode.CollideOnlyWithActive : EActiveEdgeMode.CollideWithAll;
		settings.mReturnDeepestPoint = true;

		Shape test_shape = testShape.Create().Get();
		Shape capsule = CreateProbeCapsule();

		// Test hitting all active edges
		TestCastShape(capsule, test_shape, testShapeScale, settings, new Vec3(-4, CapsuleProbeOffset, 0), new Vec3(0.5f, 0, 0), [new ExpectedHit { mPosition = new Vec3(-3.5f, 0, 0), mPenetrationAxis = new Vec3(1, 0, 0) }]);
		TestCastShape(capsule, test_shape, testShapeScale, settings, new Vec3(4, CapsuleProbeOffset, 0), new Vec3(-0.5f, 0, 0), [new ExpectedHit { mPosition = new Vec3(3.5f, 0, 0), mPenetrationAxis = new Vec3(-1, 0, 0) }]);
		TestCastShape(capsule, test_shape, testShapeScale, settings, new Vec3(0, CapsuleProbeOffset, -4), new Vec3(0, 0, 0.5f), [new ExpectedHit { mPosition = new Vec3(0, 0, -3.5f), mPenetrationAxis = new Vec3(0, 0, 1) }]);
		TestCastShape(capsule, test_shape, testShapeScale, settings, new Vec3(0, CapsuleProbeOffset, 4), new Vec3(0, 0, -0.5f), [new ExpectedHit { mPosition = new Vec3(0, 0, 3.5f), mPenetrationAxis = new Vec3(0, 0, -1) }]);

		// Test hitting internal edges, this should return two hits
		TestCastShape(capsule, test_shape, testShapeScale, settings, new Vec3(-2.5f - 1.1f * CapsuleRadius, CapsuleProbeOffset, 0), new Vec3(0.2f * CapsuleRadius, 0, 0), [new ExpectedHit { mPosition = new Vec3(-2.5f, 0, 0), mPenetrationAxis = activeEdgesOnly ? new Vec3(0, -1, 0) : new Vec3(-1, 0, 0) }, new ExpectedHit { mPosition = new Vec3(-2.5f, 0, 0), mPenetrationAxis = activeEdgesOnly ? new Vec3(0, -1, 0) : new Vec3(1, 0, 0) }]);
		TestCastShape(capsule, test_shape, testShapeScale, settings, new Vec3(0, CapsuleProbeOffset, -2.5f - 1.1f * CapsuleRadius), new Vec3(0, 0, 0.2f * CapsuleRadius), [new ExpectedHit { mPosition = new Vec3(0, 0, -2.5f), mPenetrationAxis = activeEdgesOnly ? new Vec3(0, -1, 0) : new Vec3(0, 0, -1) }, new ExpectedHit { mPosition = new Vec3(0, 0, -2.5f), mPenetrationAxis = activeEdgesOnly ? new Vec3(0, -1, 0) : new Vec3(0, 0, -1) }]);
	}

	[Fact]
	public void CastShapeMesh()
	{
		ShapeSettings shape = CreateMeshShape();

		TestCastShape(shape, Vec3.One(), false);

		TestCastShape(shape, Vec3.One(), true);

		TestCastShape(shape, new Vec3(-1, 1, 1), false);

		TestCastShape(shape, new Vec3(-1, 1, 1), true);
	}

	[Fact]
	public void CastShapeHeightField()
	{
		ShapeSettings shape = CreateHeightFieldShape();

		TestCastShape(shape, Vec3.One(), false);

		TestCastShape(shape, Vec3.One(), true);

		TestCastShape(shape, new Vec3(-1, 1, 1), false);

		TestCastShape(shape, new Vec3(-1, 1, 1), true);
	}

	// Tests a discrete cube sliding over a mesh / heightfield shape
	private static void DiscreteCubeSlide(ShapeSettings shape, bool checkActiveEdges)
	{
		PhysicsTestContext c = new();

		float penetrationSlop =c.GetSystem().GetPhysicsSettings().mPenetrationSlop;

		// Set simulation settings
		PhysicsSettings settings = new();
		settings.mCheckActiveEdges = checkActiveEdges;
		c.GetSystem().SetPhysicsSettings(settings);

		// Create frictionless floor
		Body floor = c.CreateBody(shape, RVec3.Zero(), Quat.Identity(), EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, EActivation.DontActivate);
		floor.SetFriction(0.0f);

		// Create box sliding over the floor
		RVec3 initialPosition = new(-3, 0.1f - penetrationSlop, 0);
		Vec3 initialVelocity = new(3, 0, 0);
		Body box = c.CreateBox(initialPosition, Quat.Identity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, Vec3.Replicate(0.1f));
		box.SetLinearVelocity(initialVelocity);
		box.SetFriction(0.0f);
		box.GetMotionProperties().SetLinearDamping(0.0f);

		const float SimulationTime = 2.0f;
		c.Simulate(SimulationTime);

		RVec3 expectedPosition = initialPosition + SimulationTime * initialVelocity;
		if (checkActiveEdges)
		{
			// Box should have slided frictionless over the plane without encountering any collisions
			CHECK_APPROX_EQUAL(box.GetPosition(), expectedPosition, 1.0e-3f);
			CHECK_APPROX_EQUAL(box.GetLinearVelocity(), initialVelocity, 2.0e-3f);
		}
		else
		{
			// Box should have bumped into an internal edge and not reached its target
			CHECK(box.GetPosition().GetX() < expectedPosition.GetX() - 1.0f);
		}
	}

	[Fact]
	public void DiscreteCubeSlideMesh()
	{
		ShapeSettings shape = CreateMeshShape();

		DiscreteCubeSlide(shape, false);

		DiscreteCubeSlide(shape, true);

		ShapeSettings scaledShape = new ScaledShapeSettings(shape, new Vec3(-1, 1, 1));

		DiscreteCubeSlide(scaledShape, false);

		DiscreteCubeSlide(scaledShape, true);
	}

	[Fact]
	public void DiscreteCubeSlideHeightField()
	{
		ShapeSettings shape = CreateHeightFieldShape();

		DiscreteCubeSlide(shape, false);

		DiscreteCubeSlide(shape, true);

		ShapeSettings scaledShape = new ScaledShapeSettings(shape, new Vec3(-1, 1, 1));

		DiscreteCubeSlide(scaledShape, false);

		DiscreteCubeSlide(scaledShape, true);
	}

	// Tests a linear cast cube sliding over a mesh / heightfield shape
	private static void LinearCastCubeSlide(ShapeSettings shape, bool checkActiveEdges)
	{
		PhysicsTestContext c = new();

		float penetrationSlop = c.GetSystem().GetPhysicsSettings().mPenetrationSlop;

		// Set simulation settings
		PhysicsSettings settings = new();
		settings.mCheckActiveEdges = checkActiveEdges;
		c.GetSystem().SetPhysicsSettings(settings);

		// Create frictionless floor
		Body floor = c.CreateBody(shape, RVec3.Zero(), Quat.Identity(), EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, EActivation.DontActivate);
		floor.SetFriction(0.0f);

		// Create box starting a little bit above the floor and ending 0.5 * cPenetrationSlop below the floor so that if no internal edges are hit the motion should not be stopped
		// Note that we need the vertical velocity or else back face culling will ignore the face
		RVec3 initialPosition = new(-3, 0.1f + penetrationSlop, 0);
		Vec3 initialVelocity = new(6 * 60, -1.5f * penetrationSlop * 60, 0);
		Body box = c.CreateBox(initialPosition, Quat.Identity(), EMotionType.Dynamic, EMotionQuality.LinearCast, Layers.MOVING, Vec3.Replicate(0.1f));
		box.SetLinearVelocity(initialVelocity);
		box.SetFriction(0.0f);
		box.GetMotionProperties().SetLinearDamping(0.0f);

		// To avoid extra vertical velocity being picked up in 1 step, zero gravity
		c.ZeroGravity();

		c.SimulateSingleStep();

		RVec3 expectedPosition = initialPosition + initialVelocity / 60.0f;
		if (checkActiveEdges)
		{
			// Box should stepped in one frame over the plane without encountering any linear cast collisions
			CHECK_APPROX_EQUAL(box.GetPosition(), expectedPosition, 1.0e-4f);
			CHECK_APPROX_EQUAL(box.GetLinearVelocity(), initialVelocity, 1.0e-4f);
		}
		else
		{
			// Box should have bumped into an internal edge and not reached its target
			CHECK(box.GetPosition().GetX() < expectedPosition.GetX() - 1.0f);
		}
	}

	[Fact]
	public void LinearCastCubeSlideMesh()
	{
		ShapeSettings shape = CreateMeshShape();

		LinearCastCubeSlide(shape, false);

		LinearCastCubeSlide(shape, true);

		ShapeSettings scaledShape = new ScaledShapeSettings(shape, new Vec3(-1, 1, 1));

		LinearCastCubeSlide(scaledShape, false);

		LinearCastCubeSlide(scaledShape, true);
	}

	[Fact]
	public void LinearCastCubeSlideHeightField()
	{
		ShapeSettings shape = CreateHeightFieldShape();

		LinearCastCubeSlide(shape, false);

		LinearCastCubeSlide(shape, true);

		ShapeSettings scaledShape = new ScaledShapeSettings(shape, new Vec3(-1, 1, 1));

		LinearCastCubeSlide(scaledShape, false);

		LinearCastCubeSlide(scaledShape, true);
	}

	[Fact]
	public void TestNonManifoldMesh()
	{
		// Test 3 triangles in a plane that all share the same edge
		// Normally the shared edge would not be active, but since the mesh is non-manifold we expect all of them to be active
		TriangleList triangles = new();
		triangles.Add(new Triangle(new Float3(0, 0, -1), new Float3(0, 0, 1), new Float3(1, 0, 0), 0));
		triangles.Add(new Triangle(new Float3(0, 0, 1), new Float3(0, 0, -1), new Float3(-1, 0, 0), 0));
		triangles.Add(new Triangle(new Float3(0, 0, 1), new Float3(0, 0, -1), new Float3(-0.5f, 0, 0), 0));

		ShapeRefC shape = new MeshShapeSettings(triangles).Create().Get();

		ShapeRefC sphere = new SphereShape(0.1f);

		CollideShapeSettings settings = new();
		settings.mActiveEdgeMode = EActiveEdgeMode.CollideOnlyWithActive;

		// Collide a sphere on both sides of the active edge so that a 45 degree normal will be found then the edge is active.
		// An inactive edge will return a normal that is perpendicular to the plane.
		{
			AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new();
			CollisionDispatch.CollideShapeVsShape(sphere, shape, Vec3.One(), Vec3.One(), Mat44.Translation(new Vec3(0.05f, 0.05f, 0)), Mat44.Identity(), new SubShapeIDCreator(), new SubShapeIDCreator(), settings, collector);
			CHECK(collector.mHits.Count == 3);

			// We expect one interior hit because the sphere is above the triangle and 2 active edge hits that provide a normal pointing towards the sphere
			int numInterior = 0, numOnSharedEdge = 0;
			foreach (CollideShapeResult r in collector.mHits)
				if (r.mContactPointOn2.IsClose(new Vec3(0.05f, 0.0f, 0.0f)))
				{
					CHECK_APPROX_EQUAL(r.mPenetrationAxis.Normalized(), new Vec3(0, -1, 0));
					++numInterior;
				}
				else if (r.mContactPointOn2.IsNearZero())
				{
					CHECK_APPROX_EQUAL(r.mPenetrationAxis.Normalized(), new Vec3(-1, -1, 0).Normalized(), 1.0e-5f);
					++numOnSharedEdge;
				}
			CHECK(numInterior == 1);
			CHECK(numOnSharedEdge == 2);
		}

		{
			AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new();
			CollisionDispatch.CollideShapeVsShape(sphere, shape, Vec3.One(), Vec3.One(), Mat44.Translation(new Vec3(-0.05f, 0.05f, 0)), Mat44.Identity(), new SubShapeIDCreator(), new SubShapeIDCreator(), settings, collector);
			CHECK(collector.mHits.Count == 3);

			// We expect 2 interior hits because the sphere is above the triangle and 1 active edge hit that provide a normal pointing towards the sphere
			int numInterior = 0, numOnSharedEdge = 0;
			foreach (CollideShapeResult r in collector.mHits)
				if (r.mContactPointOn2.IsClose(new Vec3(-0.05f, 0.0f, 0.0f)))
				{
					CHECK_APPROX_EQUAL(r.mPenetrationAxis.Normalized(), new Vec3(0, -1, 0));
					++numInterior;
				}
				else if (r.mContactPointOn2.IsNearZero())
				{
					CHECK_APPROX_EQUAL(r.mPenetrationAxis.Normalized(), new Vec3(1, -1, 0).Normalized(), 1.0e-5f);
					++numOnSharedEdge;
				}
			CHECK(numInterior == 2);
			CHECK(numOnSharedEdge == 1);
		}
	}
}
