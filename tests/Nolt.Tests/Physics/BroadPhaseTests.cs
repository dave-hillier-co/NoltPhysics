// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class BroadPhaseTests
{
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
		BodyCreationSettings settings = new(new BoxShape(Vec3.sOne()), RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING);
		Body body = bodyManager.AllocateBody(settings);
		bodyManager.AddBody(body);

		// Add it to the broadphase
		BodyID id = body.GetID();
		object? addState = broadphase.AddBodiesPrepare(new Span<BodyID>(ref id));
		broadphase.AddBodiesFinalize(new Span<BodyID>(ref id), addState);

		// Test that we hit the box at its current location and not where we're going to move it to
		AllHitCollisionCollector<BroadPhaseCastResult, CollisionCollectorTraitsCastRay> collector = new();
		broadphase.CastRay(new RayCast(new Vec3(0, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.mHits.Count == 1);
		CHECK(collector.mHits[0].mBodyID == id);
		CHECK_APPROX_EQUAL(collector.mHits[0].mFraction, 0.5f);
		collector.Reset();
		broadphase.CastRay(new RayCast(new Vec3(2, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.mHits.Count == 0);
		broadphase.CastRay(new RayCast(new Vec3(4, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.mHits.Count == 0);

		// Move the body
		body.SetPositionAndRotationInternal(new RVec3(2, 0, 0), Quat.sIdentity());
		broadphase.NotifyBodiesAABBChanged(new Span<BodyID>(ref id), true);

		// Test that we hit the box at its previous and current location
		broadphase.CastRay(new RayCast(new Vec3(0, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.mHits.Count == 1);
		CHECK(collector.mHits[0].mBodyID == id);
		CHECK_APPROX_EQUAL(collector.mHits[0].mFraction, 0.5f);
		collector.Reset();
		broadphase.CastRay(new RayCast(new Vec3(2, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.mHits.Count == 1);
		CHECK(collector.mHits[0].mBodyID == id);
		CHECK_APPROX_EQUAL(collector.mHits[0].mFraction, 0.5f);
		collector.Reset();
		broadphase.CastRay(new RayCast(new Vec3(4, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.mHits.Count == 0);

		// Optimize the broadphase
		broadphase.Optimize();

		// Test that we hit the box only at the new location
		broadphase.CastRay(new RayCast(new Vec3(0, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.mHits.Count == 0);
		broadphase.CastRay(new RayCast(new Vec3(2, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.mHits.Count == 1);
		CHECK(collector.mHits[0].mBodyID == id);
		CHECK_APPROX_EQUAL(collector.mHits[0].mFraction, 0.5f);
		collector.Reset();
		broadphase.CastRay(new RayCast(new Vec3(4, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.mHits.Count == 0);

		// Move the body again (so that for the next optimize we'll have to discard a tree)
		body.SetPositionAndRotationInternal(new RVec3(4, 0, 0), Quat.sIdentity());
		broadphase.NotifyBodiesAABBChanged(new Span<BodyID>(ref id), true);

		// Test that we hit the box at its previous and current location
		broadphase.CastRay(new RayCast(new Vec3(0, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.mHits.Count == 0);
		broadphase.CastRay(new RayCast(new Vec3(2, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.mHits.Count == 1);
		CHECK(collector.mHits[0].mBodyID == id);
		CHECK_APPROX_EQUAL(collector.mHits[0].mFraction, 0.5f);
		collector.Reset();
		broadphase.CastRay(new RayCast(new Vec3(4, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.mHits.Count == 1);
		CHECK(collector.mHits[0].mBodyID == id);
		CHECK_APPROX_EQUAL(collector.mHits[0].mFraction, 0.5f);
		collector.Reset();

		// Optimize the broadphase (this will internally have to discard a tree)
		broadphase.Optimize();

		// Test that we hit the box only at the new location
		broadphase.CastRay(new RayCast(new Vec3(0, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.mHits.Count == 0);
		broadphase.CastRay(new RayCast(new Vec3(2, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.mHits.Count == 0);
		broadphase.CastRay(new RayCast(new Vec3(4, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.mHits.Count == 1);
		CHECK(collector.mHits[0].mBodyID == id);
		CHECK_APPROX_EQUAL(collector.mHits[0].mFraction, 0.5f);
		collector.Reset();
	}
}
