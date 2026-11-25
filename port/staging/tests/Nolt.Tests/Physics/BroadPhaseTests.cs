// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class BroadPhaseTests
{
	[Fact]
	public void TestBroadPhaseOptimize()
	{
		BPLayerInterfaceImpl broad_phase_layer_interface = new BPLayerInterfaceImpl();

		// Create body manager
		BodyManager body_manager = new BodyManager();
		body_manager.Init(1, 0, broad_phase_layer_interface);

		// Create quad tree
		BroadPhaseQuadTree broadphase = new BroadPhaseQuadTree();
		broadphase.Init(body_manager, broad_phase_layer_interface);

		// Create a box
		BodyCreationSettings settings = new BodyCreationSettings(new BoxShape(Vec3.sOne()), RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING);
		Body body = body_manager.AllocateBody(settings);
		body_manager.AddBody(body);

		// Add it to the broadphase
		BodyID id = body.GetID();
		// PORT-TODO(type): BroadPhase::AddState is void *, which has no type map entry
		void* add_state = broadphase.AddBodiesPrepare(ref id, 1);
		// PORT-TODO(type): pointer to a struct kind with a count has no type map entry
		broadphase.AddBodiesFinalize(ref id, 1, add_state);

		// Test that we hit the box at its current location and not where we're going to move it to
		AllHitCollisionCollector<RayCastBodyCollector> collector = new AllHitCollisionCollector<RayCastBodyCollector>();
		// PORT-TODO(other): brace-initialised RayCast has no rule; written as a constructor call
		broadphase.CastRay(new RayCast(new Vec3(0, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.mHits.size() == 1);
		CHECK(collector.mHits[0].mBodyID == id);
		CHECK_APPROX_EQUAL(collector.mHits[0].mFraction, 0.5f);
		collector.Reset();
		// PORT-TODO(other): brace-initialised RayCast has no rule; written as a constructor call
		broadphase.CastRay(new RayCast(new Vec3(2, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.mHits.empty());
		// PORT-TODO(other): brace-initialised RayCast has no rule; written as a constructor call
		broadphase.CastRay(new RayCast(new Vec3(4, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.mHits.empty());

		// Move the body
		body.SetPositionAndRotationInternal(new RVec3(2, 0, 0), Quat.sIdentity());
		// PORT-TODO(type): pointer to a struct kind with a count has no type map entry
		broadphase.NotifyBodiesAABBChanged(ref id, 1, true);

		// Test that we hit the box at its previous and current location
		// PORT-TODO(other): brace-initialised RayCast has no rule; written as a constructor call
		broadphase.CastRay(new RayCast(new Vec3(0, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.mHits.size() == 1);
		CHECK(collector.mHits[0].mBodyID == id);
		CHECK_APPROX_EQUAL(collector.mHits[0].mFraction, 0.5f);
		collector.Reset();
		// PORT-TODO(other): brace-initialised RayCast has no rule; written as a constructor call
		broadphase.CastRay(new RayCast(new Vec3(2, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.mHits.size() == 1);
		CHECK(collector.mHits[0].mBodyID == id);
		CHECK_APPROX_EQUAL(collector.mHits[0].mFraction, 0.5f);
		collector.Reset();
		// PORT-TODO(other): brace-initialised RayCast has no rule; written as a constructor call
		broadphase.CastRay(new RayCast(new Vec3(4, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.mHits.empty());

		// Optimize the broadphase
		broadphase.Optimize();

		// Test that we hit the box only at the new location
		// PORT-TODO(other): brace-initialised RayCast has no rule; written as a constructor call
		broadphase.CastRay(new RayCast(new Vec3(0, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.mHits.empty());
		// PORT-TODO(other): brace-initialised RayCast has no rule; written as a constructor call
		broadphase.CastRay(new RayCast(new Vec3(2, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.mHits.size() == 1);
		CHECK(collector.mHits[0].mBodyID == id);
		CHECK_APPROX_EQUAL(collector.mHits[0].mFraction, 0.5f);
		collector.Reset();
		// PORT-TODO(other): brace-initialised RayCast has no rule; written as a constructor call
		broadphase.CastRay(new RayCast(new Vec3(4, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.mHits.empty());

		// Move the body again (so that for the next optimize we'll have to discard a tree)
		body.SetPositionAndRotationInternal(new RVec3(4, 0, 0), Quat.sIdentity());
		// PORT-TODO(type): pointer to a struct kind with a count has no type map entry
		broadphase.NotifyBodiesAABBChanged(ref id, 1, true);

		// Test that we hit the box at its previous and current location
		// PORT-TODO(other): brace-initialised RayCast has no rule; written as a constructor call
		broadphase.CastRay(new RayCast(new Vec3(0, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.mHits.empty());
		// PORT-TODO(other): brace-initialised RayCast has no rule; written as a constructor call
		broadphase.CastRay(new RayCast(new Vec3(2, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.mHits.size() == 1);
		CHECK(collector.mHits[0].mBodyID == id);
		CHECK_APPROX_EQUAL(collector.mHits[0].mFraction, 0.5f);
		collector.Reset();
		// PORT-TODO(other): brace-initialised RayCast has no rule; written as a constructor call
		broadphase.CastRay(new RayCast(new Vec3(4, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.mHits.size() == 1);
		CHECK(collector.mHits[0].mBodyID == id);
		CHECK_APPROX_EQUAL(collector.mHits[0].mFraction, 0.5f);
		collector.Reset();

		// Optimize the broadphase (this will internally have to discard a tree)
		broadphase.Optimize();

		// Test that we hit the box only at the new location
		// PORT-TODO(other): brace-initialised RayCast has no rule; written as a constructor call
		broadphase.CastRay(new RayCast(new Vec3(0, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.mHits.empty());
		// PORT-TODO(other): brace-initialised RayCast has no rule; written as a constructor call
		broadphase.CastRay(new RayCast(new Vec3(2, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.mHits.empty());
		// PORT-TODO(other): brace-initialised RayCast has no rule; written as a constructor call
		broadphase.CastRay(new RayCast(new Vec3(4, 2, 0), new Vec3(0, -2, 0)), collector, new BroadPhaseLayerFilter(), new ObjectLayerFilter());
		CHECK(collector.mHits.size() == 1);
		CHECK(collector.mHits[0].mBodyID == id);
		CHECK_APPROX_EQUAL(collector.mHits[0].mFraction, 0.5f);
		collector.Reset();
	}
}
