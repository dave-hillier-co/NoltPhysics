// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class ActiveEdgesTest
{
	private const float cCapsuleProbeOffset = 0.1f; // How much to offset the probe from y = 0 in order to avoid hitting a back instead of a front face
	private const float cCapsuleRadius = 0.1f;

	// Create a capsule as our probe
	private static Shape sCreateProbeCapsule()
	{
		// Ensure capsule is long enough so that when active edges mode is on, we will always get a horizontal penetration axis rather than a vertical one
		CapsuleShapeSettings capsule = new CapsuleShapeSettings(1.0f, cCapsuleRadius);
		return capsule.Create().Get();
	}

	// Create a flat mesh shape consisting of 7 x 7 quads, we know that only the outer edges of this shape are active
	private static ShapeSettings sCreateMeshShape()
	{
		TriangleList triangles = new TriangleList();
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
	private static ShapeSettings sCreateHeightFieldShape()
	{
		Span<float> samples = stackalloc float[8*8];
		samples.Clear();
		return new HeightFieldShapeSettings(samples, new Vec3(-3.5f, 0, -3.5f), Vec3.sOne(), 8);
	}

	// This struct indicates what we hope to find as hit
	private struct ExpectedHit
	{
		public Vec3		mPosition;
		public Vec3		mPenetrationAxis;
	}

	// Compare expected hits with returned hits
	// C++ template <class ResultType> is instantiated with CollideShapeResult and ShapeCastResult, which are unrelated structs in C#, so one overload per instantiation
	private static void sCheckMatch(List<CollideShapeResult> inResult, List<ExpectedHit> inExpectedHits, float inAccuracySq)
	{
		CHECK(inResult.Count == inExpectedHits.Count);

		foreach (ExpectedHit hit in inExpectedHits)
		{
			bool found = false;
			foreach (CollideShapeResult result in inResult)
				if (result.mContactPointOn2.IsClose(hit.mPosition, inAccuracySq)
					&& result.mPenetrationAxis.Normalized().IsClose(hit.mPenetrationAxis, inAccuracySq))
				{
					found = true;
					break;
				}
			CHECK(found);
		}
	}

	private static void sCheckMatch(List<ShapeCastResult> inResult, List<ExpectedHit> inExpectedHits, float inAccuracySq)
	{
		CHECK(inResult.Count == inExpectedHits.Count);

		foreach (ExpectedHit hit in inExpectedHits)
		{
			bool found = false;
			foreach (ShapeCastResult result in inResult)
				if (result.mContactPointOn2.IsClose(hit.mPosition, inAccuracySq)
					&& result.mPenetrationAxis.Normalized().IsClose(hit.mPenetrationAxis, inAccuracySq))
				{
					found = true;
					break;
				}
			CHECK(found);
		}
	}

	// Collide our probe against the test shape and validate the hit results
	private static void sTestCollideShape(Shape inProbeShape, Shape inTestShape, Vec3Arg inTestShapeScale, in CollideShapeSettings inSettings, Vec3Arg inProbeShapePos, List<ExpectedHit> inExpectedHits)
	{
		AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>();
		CollisionDispatch.sCollideShapeVsShape(inProbeShape, inTestShape, Vec3.sOne(), inTestShapeScale, Mat44.sTranslation(inProbeShapePos), Mat44.sIdentity(), new SubShapeIDCreator(), new SubShapeIDCreator(), inSettings, collector);

		sCheckMatch(collector.mHits, inExpectedHits, 1.0e-8f);
	}

	// Collide a probe shape against our test shape in various locations to verify active edge behavior
	private static void sTestCollideShape(ShapeSettings inTestShape, Vec3Arg inTestShapeScale, bool inActiveEdgesOnly)
	{
		CollideShapeSettings settings = new CollideShapeSettings();
		settings.mActiveEdgeMode = inActiveEdgesOnly ? EActiveEdgeMode.CollideOnlyWithActive : EActiveEdgeMode.CollideWithAll;

		Shape test_shape = inTestShape.Create().Get();
		Shape capsule = sCreateProbeCapsule();

		// Test hitting all active edges
		sTestCollideShape(capsule, test_shape, inTestShapeScale, settings, new Vec3(-3.5f, cCapsuleProbeOffset, 0), [new ExpectedHit { mPosition = new Vec3(-3.5f, 0, 0), mPenetrationAxis = new Vec3(1, 0, 0) }]);
		sTestCollideShape(capsule, test_shape, inTestShapeScale, settings, new Vec3(3.5f, cCapsuleProbeOffset, 0), [new ExpectedHit { mPosition = new Vec3(3.5f, 0, 0), mPenetrationAxis = new Vec3(-1, 0, 0) }]);
		sTestCollideShape(capsule, test_shape, inTestShapeScale, settings, new Vec3(0, cCapsuleProbeOffset, -3.5f), [new ExpectedHit { mPosition = new Vec3(0, 0, -3.5f), mPenetrationAxis = new Vec3(0, 0, 1) }]);
		sTestCollideShape(capsule, test_shape, inTestShapeScale, settings, new Vec3(0, cCapsuleProbeOffset, 3.5f), [new ExpectedHit { mPosition = new Vec3(0, 0, 3.5f), mPenetrationAxis = new Vec3(0, 0, -1) }]);

		// Test hitting internal edges, this should return two hits
		sTestCollideShape(capsule, test_shape, inTestShapeScale, settings, new Vec3(-2.5f, cCapsuleProbeOffset, 0), [new ExpectedHit { mPosition = new Vec3(-2.5f, 0, 0), mPenetrationAxis = inActiveEdgesOnly ? new Vec3(0, -1, 0) : new Vec3(-1, 0, 0) }, new ExpectedHit { mPosition = new Vec3(-2.5f, 0, 0), mPenetrationAxis = inActiveEdgesOnly ? new Vec3(0, -1, 0) : new Vec3(1, 0, 0) }]);
		sTestCollideShape(capsule, test_shape, inTestShapeScale, settings, new Vec3(0, cCapsuleProbeOffset, -2.5f), [new ExpectedHit { mPosition = new Vec3(0, 0, -2.5f), mPenetrationAxis = inActiveEdgesOnly ? new Vec3(0, -1, 0) : new Vec3(0, 0, -1) }, new ExpectedHit { mPosition = new Vec3(0, 0, -2.5f), mPenetrationAxis = inActiveEdgesOnly ? new Vec3(0, -1, 0) : new Vec3(0, 0, -1) }]);

		// Test hitting an interior diagonal, this should return two hits
		sTestCollideShape(capsule, test_shape, inTestShapeScale, settings, new Vec3(-3.0f, cCapsuleProbeOffset, 0), [new ExpectedHit { mPosition = new Vec3(-3.0f, 0, 0), mPenetrationAxis = inActiveEdgesOnly ? new Vec3(0, -1, 0) : (inTestShapeScale * new Vec3(1, 0, -1)).Normalized() }, new ExpectedHit { mPosition = new Vec3(-3.0f, 0, 0), mPenetrationAxis = inActiveEdgesOnly ? new Vec3(0, -1, 0) : (inTestShapeScale * new Vec3(-1, 0, 1)).Normalized() }]);
	}

	[Fact]
	public void CollideShapeMesh()
	{
		ShapeSettings shape = sCreateMeshShape();

		sTestCollideShape(shape, Vec3.sOne(), false);

		sTestCollideShape(shape, Vec3.sOne(), true);

		sTestCollideShape(shape, new Vec3(-1, 1, 1), false);

		sTestCollideShape(shape, new Vec3(-1, 1, 1), true);
	}

	[Fact]
	public void CollideShapeHeightField()
	{
		ShapeSettings shape = sCreateHeightFieldShape();

		sTestCollideShape(shape, Vec3.sOne(), false);

		sTestCollideShape(shape, Vec3.sOne(), true);

		sTestCollideShape(shape, new Vec3(-1, 1, 1), false);

		sTestCollideShape(shape, new Vec3(-1, 1, 1), true);
	}

	// Cast our probe against the test shape and validate the hit results
	private static void sTestCastShape(Shape inProbeShape, Shape inTestShape, Vec3Arg inTestShapeScale, in ShapeCastSettings inSettings, Vec3Arg inProbeShapePos, Vec3Arg inProbeShapeDirection, List<ExpectedHit> inExpectedHits)
	{
		AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> collector = new AllHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>();
		ShapeCast shape_cast = new ShapeCast(inProbeShape, Vec3.sOne(), Mat44.sTranslation(inProbeShapePos), inProbeShapeDirection);
		CollisionDispatch.sCastShapeVsShapeLocalSpace(shape_cast, inSettings, inTestShape, inTestShapeScale, new ShapeFilter(), Mat44.sIdentity(), new SubShapeIDCreator(), new SubShapeIDCreator(), collector);

		sCheckMatch(collector.mHits, inExpectedHits, 1.0e-6f);
	}

	// Cast a probe shape against our test shape in various locations to verify active edge behavior
	private static void sTestCastShape(ShapeSettings inTestShape, Vec3Arg inTestShapeScale, bool inActiveEdgesOnly)
	{
		ShapeCastSettings settings = new ShapeCastSettings();
		settings.mActiveEdgeMode = inActiveEdgesOnly ? EActiveEdgeMode.CollideOnlyWithActive : EActiveEdgeMode.CollideWithAll;
		settings.mReturnDeepestPoint = true;

		Shape test_shape = inTestShape.Create().Get();
		Shape capsule = sCreateProbeCapsule();

		// Test hitting all active edges
		sTestCastShape(capsule, test_shape, inTestShapeScale, settings, new Vec3(-4, cCapsuleProbeOffset, 0), new Vec3(0.5f, 0, 0), [new ExpectedHit { mPosition = new Vec3(-3.5f, 0, 0), mPenetrationAxis = new Vec3(1, 0, 0) }]);
		sTestCastShape(capsule, test_shape, inTestShapeScale, settings, new Vec3(4, cCapsuleProbeOffset, 0), new Vec3(-0.5f, 0, 0), [new ExpectedHit { mPosition = new Vec3(3.5f, 0, 0), mPenetrationAxis = new Vec3(-1, 0, 0) }]);
		sTestCastShape(capsule, test_shape, inTestShapeScale, settings, new Vec3(0, cCapsuleProbeOffset, -4), new Vec3(0, 0, 0.5f), [new ExpectedHit { mPosition = new Vec3(0, 0, -3.5f), mPenetrationAxis = new Vec3(0, 0, 1) }]);
		sTestCastShape(capsule, test_shape, inTestShapeScale, settings, new Vec3(0, cCapsuleProbeOffset, 4), new Vec3(0, 0, -0.5f), [new ExpectedHit { mPosition = new Vec3(0, 0, 3.5f), mPenetrationAxis = new Vec3(0, 0, -1) }]);

		// Test hitting internal edges, this should return two hits
		sTestCastShape(capsule, test_shape, inTestShapeScale, settings, new Vec3(-2.5f - 1.1f * cCapsuleRadius, cCapsuleProbeOffset, 0), new Vec3(0.2f * cCapsuleRadius, 0, 0), [new ExpectedHit { mPosition = new Vec3(-2.5f, 0, 0), mPenetrationAxis = inActiveEdgesOnly ? new Vec3(0, -1, 0) : new Vec3(-1, 0, 0) }, new ExpectedHit { mPosition = new Vec3(-2.5f, 0, 0), mPenetrationAxis = inActiveEdgesOnly ? new Vec3(0, -1, 0) : new Vec3(1, 0, 0) }]);
		sTestCastShape(capsule, test_shape, inTestShapeScale, settings, new Vec3(0, cCapsuleProbeOffset, -2.5f - 1.1f * cCapsuleRadius), new Vec3(0, 0, 0.2f * cCapsuleRadius), [new ExpectedHit { mPosition = new Vec3(0, 0, -2.5f), mPenetrationAxis = inActiveEdgesOnly ? new Vec3(0, -1, 0) : new Vec3(0, 0, -1) }, new ExpectedHit { mPosition = new Vec3(0, 0, -2.5f), mPenetrationAxis = inActiveEdgesOnly ? new Vec3(0, -1, 0) : new Vec3(0, 0, -1) }]);
	}

	[Fact]
	public void CastShapeMesh()
	{
		ShapeSettings shape = sCreateMeshShape();

		sTestCastShape(shape, Vec3.sOne(), false);

		sTestCastShape(shape, Vec3.sOne(), true);

		sTestCastShape(shape, new Vec3(-1, 1, 1), false);

		sTestCastShape(shape, new Vec3(-1, 1, 1), true);
	}

	[Fact]
	public void CastShapeHeightField()
	{
		ShapeSettings shape = sCreateHeightFieldShape();

		sTestCastShape(shape, Vec3.sOne(), false);

		sTestCastShape(shape, Vec3.sOne(), true);

		sTestCastShape(shape, new Vec3(-1, 1, 1), false);

		sTestCastShape(shape, new Vec3(-1, 1, 1), true);
	}

	// Tests a discrete cube sliding over a mesh / heightfield shape
	private static void sDiscreteCubeSlide(ShapeSettings inShape, bool inCheckActiveEdges)
	{
		PhysicsTestContext c = new PhysicsTestContext();

		float cPenetrationSlop =c.GetSystem().GetPhysicsSettings().mPenetrationSlop;

		// Set simulation settings
		PhysicsSettings settings = new PhysicsSettings();
		settings.mCheckActiveEdges = inCheckActiveEdges;
		c.GetSystem().SetPhysicsSettings(settings);

		// Create frictionless floor
		Body floor = c.CreateBody(inShape, RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, EActivation.DontActivate);
		floor.SetFriction(0.0f);

		// Create box sliding over the floor
		RVec3 initial_position = new RVec3(-3, 0.1f - cPenetrationSlop, 0);
		Vec3 initial_velocity = new Vec3(3, 0, 0);
		Body box = c.CreateBox(initial_position, Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, Vec3.sReplicate(0.1f));
		box.SetLinearVelocity(initial_velocity);
		box.SetFriction(0.0f);
		box.GetMotionProperties().SetLinearDamping(0.0f);

		const float cSimulationTime = 2.0f;
		c.Simulate(cSimulationTime);

		RVec3 expected_position = initial_position + cSimulationTime * initial_velocity;
		if (inCheckActiveEdges)
		{
			// Box should have slided frictionless over the plane without encountering any collisions
			CHECK_APPROX_EQUAL(box.GetPosition(), expected_position, 1.0e-3f);
			CHECK_APPROX_EQUAL(box.GetLinearVelocity(), initial_velocity, 2.0e-3f);
		}
		else
		{
			// Box should have bumped into an internal edge and not reached its target
			CHECK(box.GetPosition().GetX() < expected_position.GetX() - 1.0f);
		}
	}

	[Fact]
	public void DiscreteCubeSlideMesh()
	{
		ShapeSettings shape = sCreateMeshShape();

		sDiscreteCubeSlide(shape, false);

		sDiscreteCubeSlide(shape, true);

		ShapeSettings scaled_shape = new ScaledShapeSettings(shape, new Vec3(-1, 1, 1));

		sDiscreteCubeSlide(scaled_shape, false);

		sDiscreteCubeSlide(scaled_shape, true);
	}

	[Fact]
	public void DiscreteCubeSlideHeightField()
	{
		ShapeSettings shape = sCreateHeightFieldShape();

		sDiscreteCubeSlide(shape, false);

		sDiscreteCubeSlide(shape, true);

		ShapeSettings scaled_shape = new ScaledShapeSettings(shape, new Vec3(-1, 1, 1));

		sDiscreteCubeSlide(scaled_shape, false);

		sDiscreteCubeSlide(scaled_shape, true);
	}

	// Tests a linear cast cube sliding over a mesh / heightfield shape
	private static void sLinearCastCubeSlide(ShapeSettings inShape, bool inCheckActiveEdges)
	{
		PhysicsTestContext c = new PhysicsTestContext();

		float cPenetrationSlop = c.GetSystem().GetPhysicsSettings().mPenetrationSlop;

		// Set simulation settings
		PhysicsSettings settings = new PhysicsSettings();
		settings.mCheckActiveEdges = inCheckActiveEdges;
		c.GetSystem().SetPhysicsSettings(settings);

		// Create frictionless floor
		Body floor = c.CreateBody(inShape, RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, EActivation.DontActivate);
		floor.SetFriction(0.0f);

		// Create box starting a little bit above the floor and ending 0.5 * cPenetrationSlop below the floor so that if no internal edges are hit the motion should not be stopped
		// Note that we need the vertical velocity or else back face culling will ignore the face
		RVec3 initial_position = new RVec3(-3, 0.1f + cPenetrationSlop, 0);
		Vec3 initial_velocity = new Vec3(6 * 60, -1.5f * cPenetrationSlop * 60, 0);
		Body box = c.CreateBox(initial_position, Quat.sIdentity(), EMotionType.Dynamic, EMotionQuality.LinearCast, Layers.MOVING, Vec3.sReplicate(0.1f));
		box.SetLinearVelocity(initial_velocity);
		box.SetFriction(0.0f);
		box.GetMotionProperties().SetLinearDamping(0.0f);

		// To avoid extra vertical velocity being picked up in 1 step, zero gravity
		c.ZeroGravity();

		c.SimulateSingleStep();

		RVec3 expected_position = initial_position + initial_velocity / 60.0f;
		if (inCheckActiveEdges)
		{
			// Box should stepped in one frame over the plane without encountering any linear cast collisions
			CHECK_APPROX_EQUAL(box.GetPosition(), expected_position, 1.0e-4f);
			CHECK_APPROX_EQUAL(box.GetLinearVelocity(), initial_velocity, 1.0e-4f);
		}
		else
		{
			// Box should have bumped into an internal edge and not reached its target
			CHECK(box.GetPosition().GetX() < expected_position.GetX() - 1.0f);
		}
	}

	[Fact]
	public void LinearCastCubeSlideMesh()
	{
		ShapeSettings shape = sCreateMeshShape();

		sLinearCastCubeSlide(shape, false);

		sLinearCastCubeSlide(shape, true);

		ShapeSettings scaled_shape = new ScaledShapeSettings(shape, new Vec3(-1, 1, 1));

		sLinearCastCubeSlide(scaled_shape, false);

		sLinearCastCubeSlide(scaled_shape, true);
	}

	[Fact]
	public void LinearCastCubeSlideHeightField()
	{
		ShapeSettings shape = sCreateHeightFieldShape();

		sLinearCastCubeSlide(shape, false);

		sLinearCastCubeSlide(shape, true);

		ShapeSettings scaled_shape = new ScaledShapeSettings(shape, new Vec3(-1, 1, 1));

		sLinearCastCubeSlide(scaled_shape, false);

		sLinearCastCubeSlide(scaled_shape, true);
	}

	[Fact]
	public void TestNonManifoldMesh()
	{
		// Test 3 triangles in a plane that all share the same edge
		// Normally the shared edge would not be active, but since the mesh is non-manifold we expect all of them to be active
		TriangleList triangles = new TriangleList();
		triangles.Add(new Triangle(new Float3(0, 0, -1), new Float3(0, 0, 1), new Float3(1, 0, 0), 0));
		triangles.Add(new Triangle(new Float3(0, 0, 1), new Float3(0, 0, -1), new Float3(-1, 0, 0), 0));
		triangles.Add(new Triangle(new Float3(0, 0, 1), new Float3(0, 0, -1), new Float3(-0.5f, 0, 0), 0));

		ShapeRefC shape = new MeshShapeSettings(triangles).Create().Get();

		ShapeRefC sphere = new SphereShape(0.1f);

		CollideShapeSettings settings = new CollideShapeSettings();
		settings.mActiveEdgeMode = EActiveEdgeMode.CollideOnlyWithActive;

		// Collide a sphere on both sides of the active edge so that a 45 degree normal will be found then the edge is active.
		// An inactive edge will return a normal that is perpendicular to the plane.
		{
			AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>();
			CollisionDispatch.sCollideShapeVsShape(sphere, shape, Vec3.sOne(), Vec3.sOne(), Mat44.sTranslation(new Vec3(0.05f, 0.05f, 0)), Mat44.sIdentity(), new SubShapeIDCreator(), new SubShapeIDCreator(), settings, collector);
			CHECK(collector.mHits.Count == 3);

			// We expect one interior hit because the sphere is above the triangle and 2 active edge hits that provide a normal pointing towards the sphere
			int num_interior = 0, num_on_shared_edge = 0;
			foreach (CollideShapeResult r in collector.mHits)
				if (r.mContactPointOn2.IsClose(new Vec3(0.05f, 0.0f, 0.0f)))
				{
					CHECK_APPROX_EQUAL(r.mPenetrationAxis.Normalized(), new Vec3(0, -1, 0));
					++num_interior;
				}
				else if (r.mContactPointOn2.IsNearZero())
				{
					CHECK_APPROX_EQUAL(r.mPenetrationAxis.Normalized(), new Vec3(-1, -1, 0).Normalized(), 1.0e-5f);
					++num_on_shared_edge;
				}
			CHECK(num_interior == 1);
			CHECK(num_on_shared_edge == 2);
		}

		{
			AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>();
			CollisionDispatch.sCollideShapeVsShape(sphere, shape, Vec3.sOne(), Vec3.sOne(), Mat44.sTranslation(new Vec3(-0.05f, 0.05f, 0)), Mat44.sIdentity(), new SubShapeIDCreator(), new SubShapeIDCreator(), settings, collector);
			CHECK(collector.mHits.Count == 3);

			// We expect 2 interior hits because the sphere is above the triangle and 1 active edge hit that provide a normal pointing towards the sphere
			int num_interior = 0, num_on_shared_edge = 0;
			foreach (CollideShapeResult r in collector.mHits)
				if (r.mContactPointOn2.IsClose(new Vec3(-0.05f, 0.0f, 0.0f)))
				{
					CHECK_APPROX_EQUAL(r.mPenetrationAxis.Normalized(), new Vec3(0, -1, 0));
					++num_interior;
				}
				else if (r.mContactPointOn2.IsNearZero())
				{
					CHECK_APPROX_EQUAL(r.mPenetrationAxis.Normalized(), new Vec3(1, -1, 0).Normalized(), 1.0e-5f);
					++num_on_shared_edge;
				}
			CHECK(num_interior == 2);
			CHECK(num_on_shared_edge == 1);
		}
	}
}
