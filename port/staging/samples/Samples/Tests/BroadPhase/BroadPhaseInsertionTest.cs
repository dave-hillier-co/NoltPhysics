// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

internal class BroadPhaseInsertionTest : BroadPhaseTest
{
	// Description of the test
	public override string GetDescription()
	{
		return "Test that adds/removes objects to/from the broadphase and casts a ray through the boxes to see if the collision results are correct.";
	}

	// Initialize the test
	public override void Initialize()
	{
		base.Initialize();

		CreateBalancedDistribution(mBodyManager, mBodyManager.GetMaxBodies());
	}

	// Update the test, called before the physics update
	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		// Check if we need to change direction
		if (mDirection == 1 && mCurrentBody >= mBodyManager.GetMaxBodies())
			mDirection = -1;
		if (mDirection == -1 && mCurrentBody == 0)
			mDirection = 1;

		int num_this_step = (int)(mBodyManager.GetMaxBodies() / 10);

		if (mDirection < 0)
			mCurrentBody -= (size_t)num_this_step;

		Span<Body> body_vector = CollectionsMarshal.AsSpan(mBodyManager.GetBodies());

		// Randomly move bodies around
		if (mCurrentBody > 0)
		{
			const int cNumBodiesToMove = 100;
			BodyID[] bodies_to_move = new BodyID[cNumBodiesToMove];
			for (int i = 0; i < cNumBodiesToMove; ++i)
				bodies_to_move[i] = new BodyID();
			var body_selector = new UniformIntDistribution<int>(0, (int)mCurrentBody - 1);
			var translation_selector = new UniformRealDistribution<float>(1.0f, 5.0f);
			for (int i = 0; i < cNumBodiesToMove; ++i)
			{
				Body body = body_vector[body_selector.Invoke(mRandomGenerator)];
				JPH.Assert(body.IsInBroadPhase());
				body.SetPositionAndRotationInternal(body.GetPosition() + translation_selector.Invoke(mRandomGenerator) * Vec3.sRandom(mRandomGenerator), Quat.sIdentity());
				bodies_to_move[i] = body.GetID();
			}
			mBroadPhase.NotifyBodiesAABBChanged(bodies_to_move);
		}

		// Create batch of bodies
		BodyID[] bodies_to_add_or_remove = new BodyID[num_this_step];
		for (int i = 0; i < num_this_step; ++i)
			bodies_to_add_or_remove[i] = new BodyID();
		for (int b = 0; b < num_this_step; ++b)
			bodies_to_add_or_remove[b] = body_vector[(int)(mCurrentBody + (size_t)b)].GetID();

		// Add/remove them
		if (mDirection == 1)
		{
			// Prepare and abort
			object add_state = mBroadPhase.AddBodiesPrepare(bodies_to_add_or_remove);
			mBroadPhase.AddBodiesAbort(bodies_to_add_or_remove, add_state);

			// Prepare and add
			add_state = mBroadPhase.AddBodiesPrepare(bodies_to_add_or_remove);
			mBroadPhase.AddBodiesFinalize(bodies_to_add_or_remove, add_state);
		}
		else
			mBroadPhase.RemoveBodies(bodies_to_add_or_remove);

		// Delete temp array

		// Create ray
		var random = new Mt19937();
		Vec3 from = 1000.0f * Vec3.sRandom(random);
		RayCast ray = new RayCast(from, -2.0f * from);

		// Raycast before update
		AllHitCollisionCollector<BroadPhaseCastResult, CollisionCollectorTraitsCastRay> hits_before = new AllHitCollisionCollector<BroadPhaseCastResult, CollisionCollectorTraitsCastRay>();
		mBroadPhase.CastRay(ray, hits_before);
		int num_before = (int)hits_before.mHits.Count;
		Span<BroadPhaseCastResult> results_before = CollectionsMarshal.AsSpan(hits_before.mHits);
		Trace(string.Create(CultureInfo.InvariantCulture, $"Before update: {num_before} results found"));

		// Draw results
		DrawLineSP(mDebugRenderer, ray.mOrigin, ray.mOrigin + ray.mDirection, Color.sRed);
		for (int i = 0; i < num_before; ++i)
			DrawMarkerSP(mDebugRenderer, ray.GetPointOnRay(results_before[i].mFraction), Color.sGreen, 10.0f);

		// Update the broadphase
		mBroadPhase.Optimize();

		// Raycast after update
		AllHitCollisionCollector<BroadPhaseCastResult, CollisionCollectorTraitsCastRay> hits_after = new AllHitCollisionCollector<BroadPhaseCastResult, CollisionCollectorTraitsCastRay>();
		mBroadPhase.CastRay(ray, hits_after);
		int num_after = (int)hits_after.mHits.Count;
		Span<BroadPhaseCastResult> results_after = CollectionsMarshal.AsSpan(hits_after.mHits);
		Trace(string.Create(CultureInfo.InvariantCulture, $"After update: {num_after} results found"));

		// Before update we may have some false hits, check that there are less hits after update than before
		if (num_after > num_before)
			FatalError("BroadPhaseInsertionTest: After has more hits than before");
		for (int ra_index = 0; ra_index < num_after; ++ra_index)
		{
			bool found = false;
			for (int rb_index = 0; rb_index < num_before; ++rb_index)
				if (results_after[ra_index].mBodyID == results_before[rb_index].mBodyID)
				{
					found = true;
					break;
				}
			if (!found)
				FatalError("BroadPhaseInsertionTest: Result after not found in result before");
		}

		// Validate with brute force approach
		foreach (Body b in mBodyManager.GetBodies())
		{
			bool found = false;
			for (int r_index = 0; r_index < num_after; ++r_index)
				if (results_after[r_index].mBodyID == b.GetID())
				{
					found = true;
					break;
				}

			if (b.IsInBroadPhase()
				&& RayAABoxHits(ray.mOrigin, ray.mDirection, b.GetWorldSpaceBounds().mMin, b.GetWorldSpaceBounds().mMax))
			{
				if (!found)
					FatalError("BroadPhaseInsertionTest: Is intersecting but was not found");
			}
			else
			{
				if (found)
					FatalError("BroadPhaseInsertionTest: Is not intersecting but was found");
			}
		}

		if (mDirection > 0)
			mCurrentBody += (size_t)num_this_step;
	}

	private Mt19937 mRandomGenerator = new Mt19937();
	private size_t mCurrentBody = 0;
	private int mDirection = 1;
}
