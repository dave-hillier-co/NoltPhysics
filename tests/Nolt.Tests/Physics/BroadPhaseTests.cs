// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class BroadPhaseTests
{
	[Fact]
	public void QueriesWithoutFiltersAcceptEverything()
	{
		// The source's filter arguments default to a filter object that accepts everything ({ }), so they may be omitted
		BPLayerInterfaceImpl broadPhaseLayerInterface = new();
		BodyManager bodyManager = new();
		bodyManager.Init(1, 0, broadPhaseLayerInterface);
		BroadPhaseQuadTree broadphase = new();
		broadphase.Init(bodyManager, broadPhaseLayerInterface);
		Body body = bodyManager.AllocateBody(new BodyCreationSettings(new BoxShape(Vec3.One()), RVec3.Zero(), Quat.Identity(), MotionType.Static, Layers.NON_MOVING));
		bodyManager.AddBody(body);
		BodyID id = body.ID;
		object? addState = broadphase.AddBodiesPrepare(new Span<BodyID>(ref id));
		broadphase.AddBodiesFinalize(new Span<BodyID>(ref id), addState);

		AllHitCollisionCollector<BroadPhaseCastResult, CollisionCollectorTraitsCastRay> rayCollector = new();
		broadphase.CastRay(new RayCast(new Vec3(0, 2, 0), new Vec3(0, -2, 0)), rayCollector);
		CHECK(rayCollector.Hits.Count == 1);

		AllHitCollisionCollector<BodyID, CollisionCollectorTraitsCollideShape> pointCollector = new();
		broadphase.CollidePoint(Vec3.Zero(), pointCollector);
		CHECK(pointCollector.Hits.Count == 1);

		// Shape queries likewise
		AllHitCollisionCollector<RayCastResult, CollisionCollectorTraitsCastRay> shapeRayCollector = new();
		new BoxShape(Vec3.One()).CastRay(new RayCast(new Vec3(0, 2, 0), new Vec3(0, -2, 0)), new RayCastSettings(), new SubShapeIDCreator(), shapeRayCollector);
		CHECK(shapeRayCollector.Hits.Count == 1);
	}

	[Fact]
	public void TestBroadPhaseOptimize()
	{
		BPLayerInterfaceImpl broadPhaseLayerInterface = new();

		// Create body manager
		BodyManager bodyManager = new();
		bodyManager.Init(1, 0, broadPhaseLayerInterface);

		// Create quad tree
		BroadPhaseQuadTree broadphase = new();
		broadphase.Init(bodyManager, broadPhaseLayerInterface);

		// Create a box
		BodyCreationSettings settings = new(new BoxShape(Vec3.One()), RVec3.Zero(), Quat.Identity(), MotionType.Static, Layers.NON_MOVING);
		Body body = bodyManager.AllocateBody(settings);
		bodyManager.AddBody(body);

		// Add it to the broadphase
		BodyID id = body.ID;
		object? addState = broadphase.AddBodiesPrepare(new Span<BodyID>(ref id));
		broadphase.AddBodiesFinalize(new Span<BodyID>(ref id), addState);

		// Test that we hit the box at its current location and not where we're going to move it to
		AllHitCollisionCollector<BroadPhaseCastResult, CollisionCollectorTraitsCastRay> collector = new();
		broadphase.CastRay(new RayCast(new Vec3(0, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.Hits.Count == 1);
		CHECK(collector.Hits[0].BodyID == id);
		CHECK_APPROX_EQUAL(collector.Hits[0].Fraction, 0.5f);
		collector.Reset();
		broadphase.CastRay(new RayCast(new Vec3(2, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.Hits.Count == 0);
		broadphase.CastRay(new RayCast(new Vec3(4, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.Hits.Count == 0);

		// Move the body
		body.SetPositionAndRotationInternal(new RVec3(2, 0, 0), Quat.Identity());
		broadphase.NotifyBodiesAABBChanged(new Span<BodyID>(ref id), true);

		// Test that we hit the box at its previous and current location
		broadphase.CastRay(new RayCast(new Vec3(0, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.Hits.Count == 1);
		CHECK(collector.Hits[0].BodyID == id);
		CHECK_APPROX_EQUAL(collector.Hits[0].Fraction, 0.5f);
		collector.Reset();
		broadphase.CastRay(new RayCast(new Vec3(2, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.Hits.Count == 1);
		CHECK(collector.Hits[0].BodyID == id);
		CHECK_APPROX_EQUAL(collector.Hits[0].Fraction, 0.5f);
		collector.Reset();
		broadphase.CastRay(new RayCast(new Vec3(4, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.Hits.Count == 0);

		// Optimize the broadphase
		broadphase.Optimize();

		// Test that we hit the box only at the new location
		broadphase.CastRay(new RayCast(new Vec3(0, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.Hits.Count == 0);
		broadphase.CastRay(new RayCast(new Vec3(2, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.Hits.Count == 1);
		CHECK(collector.Hits[0].BodyID == id);
		CHECK_APPROX_EQUAL(collector.Hits[0].Fraction, 0.5f);
		collector.Reset();
		broadphase.CastRay(new RayCast(new Vec3(4, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.Hits.Count == 0);

		// Move the body again (so that for the next optimize we'll have to discard a tree)
		body.SetPositionAndRotationInternal(new RVec3(4, 0, 0), Quat.Identity());
		broadphase.NotifyBodiesAABBChanged(new Span<BodyID>(ref id), true);

		// Test that we hit the box at its previous and current location
		broadphase.CastRay(new RayCast(new Vec3(0, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.Hits.Count == 0);
		broadphase.CastRay(new RayCast(new Vec3(2, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.Hits.Count == 1);
		CHECK(collector.Hits[0].BodyID == id);
		CHECK_APPROX_EQUAL(collector.Hits[0].Fraction, 0.5f);
		collector.Reset();
		broadphase.CastRay(new RayCast(new Vec3(4, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.Hits.Count == 1);
		CHECK(collector.Hits[0].BodyID == id);
		CHECK_APPROX_EQUAL(collector.Hits[0].Fraction, 0.5f);
		collector.Reset();

		// Optimize the broadphase (this will internally have to discard a tree)
		broadphase.Optimize();

		// Test that we hit the box only at the new location
		broadphase.CastRay(new RayCast(new Vec3(0, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.Hits.Count == 0);
		broadphase.CastRay(new RayCast(new Vec3(2, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.Hits.Count == 0);
		broadphase.CastRay(new RayCast(new Vec3(4, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.Hits.Count == 1);
		CHECK(collector.Hits[0].BodyID == id);
		CHECK_APPROX_EQUAL(collector.Hits[0].Fraction, 0.5f);
		collector.Reset();
	}
}
