// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class BroadPhaseCastRayTest : BroadPhaseTest
{
	// Description of the test
	public override string GetDescription()
	{
		return "Simple test that casts a ray through the broadphase.";
	}

	// Initialize the test
	public override void Initialize()
	{
		base.Initialize();

		int num_bodies = (int)mBodyManager.GetMaxBodies();

		// Create random boxes
		CreateBalancedDistribution(mBodyManager, num_bodies);

		// Add all bodies to the broadphase
		Span<Body> body_vector = CollectionsMarshal.AsSpan(mBodyManager.Bodies);
		BodyID[] bodies_to_add = new BodyID[num_bodies];
		for (int i = 0; i < num_bodies; ++i)
			bodies_to_add[i] = new BodyID();
		for (int b = 0; b < num_bodies; ++b)
			bodies_to_add[b] = body_vector[b].ID;
		object add_state = mBroadPhase.AddBodiesPrepare(bodies_to_add);
		mBroadPhase.AddBodiesFinalize(bodies_to_add, add_state);

		// Optimize the broadphase
		mBroadPhase.Optimize();
	}

	// Update the test, called before the physics update
	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		// Create ray
		var random = new Mt19937();
		Vec3 from = 1000.0f * Vec3.Random(random);
		RayCast ray = new RayCast(from, -2.0f * from);

		// Raycast before update
		AllHitCollisionCollector<BroadPhaseCastResult, CollisionCollectorTraitsCastRay> collector = new AllHitCollisionCollector<BroadPhaseCastResult, CollisionCollectorTraitsCastRay>();
		mBroadPhase.CastRay(ray, collector);
		int num_hits = (int)collector.Hits.Count;
		Span<BroadPhaseCastResult> results = CollectionsMarshal.AsSpan(collector.Hits);

		// Draw results
		for (int i = 0; i < num_hits; ++i)
			DrawMarkerSP(mDebugRenderer, ray.GetPointOnRay(results[i].Fraction), Color.Green, 10.0f);
		DrawLineSP(mDebugRenderer, ray.Origin, ray.Origin + ray.Direction, Color.Red);
	}
}
