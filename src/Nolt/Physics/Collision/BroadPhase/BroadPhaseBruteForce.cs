// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// Test BroadPhase implementation that does not do anything to speed up the operations. Can be used as a reference implementation.
public sealed class BroadPhaseBruteForce : BroadPhase
{
	// Implementing interface of BroadPhase (see BroadPhase for documentation)
	public override void AddBodiesFinalize(Span<BodyID> ioBodies, object? addState)
	{
		using var @lock = mMutex.WriteScope();

		BodyVector bodies = mBodyManager.GetBodies();

		// Allocate space
		uint32 idx = (uint32)mBodyIDs.Count;
		mBodyIDs.Resize((int)(idx + (uint32)ioBodies.Length));

		// Add bodies
		for (int b = 0, b_end = ioBodies.Length; b < b_end; ++b)
		{
			Body body = bodies[(int)ioBodies[b].GetIndex()];

			// Validate that body ID is consistent with array index
			JPH.Assert(body.GetID() == ioBodies[b]);
			JPH.Assert(!body.IsInBroadPhase());

			// Add it to the list
			mBodyIDs[(int)idx] = body.GetID();
			++idx;

			// Indicate body is in the broadphase
			body.SetInBroadPhaseInternal(true);
		}

		// Resort
		QuickSort(CollectionsMarshal.AsSpan(mBodyIDs), 0, mBodyIDs.Count, (BodyID lhs, BodyID rhs) => lhs < rhs);
	}

	public override void RemoveBodies(Span<BodyID> ioBodies)
	{
		using var @lock = mMutex.WriteScope();

		BodyVector bodies = mBodyManager.GetBodies();

		JPH.Assert((int)mBodyIDs.Count >= ioBodies.Length);

		// Remove bodies
		for (int b = 0, b_end = ioBodies.Length; b < b_end; ++b)
		{
			Body body = bodies[(int)ioBodies[b].GetIndex()];

			// Validate that body ID is consistent with array index
			JPH.Assert(body.GetID() == ioBodies[b]);
			JPH.Assert(body.IsInBroadPhase());

			// Find body id
			int it = PortAlgorithms.LowerBound(CollectionsMarshal.AsSpan(mBodyIDs), body.GetID(), (BodyID element, BodyID value) => element < value);
			JPH.Assert(it != mBodyIDs.Count);

			// Remove element
			mBodyIDs.RemoveAt(it);

			// Indicate body is no longer in the broadphase
			body.SetInBroadPhaseInternal(false);
		}
	}

	public override void NotifyBodiesAABBChanged(Span<BodyID> bodies, bool takeLock)
	{
		// Do nothing, we directly reference the body
	}

	public override void NotifyBodiesLayerChanged(Span<BodyID> bodies)
	{
		// Do nothing, we directly reference the body
	}

	public override void CastRay(in RayCast ray, RayCastBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter)
	{
		using var @lock = mMutex.ReadScope();

		// Load ray
		Vec3 origin = ray.mOrigin;
		RayInvDirection inv_direction = new(ray.mDirection);

		// For all bodies
		float early_out_fraction = collector.GetEarlyOutFraction();
		foreach (BodyID b in mBodyIDs)
		{
			Body body = mBodyManager.GetBody(b);

			// Test layer
			if (objectLayerFilter.ShouldCollide(body.GetObjectLayer()))
			{
				// Test intersection with ray
				ref readonly AABox bounds = ref body.GetWorldSpaceBounds();
				float fraction = RayAABox(origin, inv_direction, bounds.mMin, bounds.mMax);
				if (fraction < early_out_fraction)
				{
					// Store hit
					BroadPhaseCastResult result = new() { mBodyID = b, mFraction = fraction };
					collector.AddHit(result);
					if (collector.ShouldEarlyOut())
						break;
					early_out_fraction = collector.GetEarlyOutFraction();
				}
			}
		}
	}

	public override void CollideAABox(in AABox box, CollideShapeBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter)
	{
		using var @lock = mMutex.ReadScope();

		// For all bodies
		foreach (BodyID b in mBodyIDs)
		{
			Body body = mBodyManager.GetBody(b);

			// Test layer
			if (objectLayerFilter.ShouldCollide(body.GetObjectLayer()))
			{
				// Test intersection with box
				ref readonly AABox bounds = ref body.GetWorldSpaceBounds();
				if (bounds.Overlaps(box))
				{
					// Store hit
					collector.AddHit(b);
					if (collector.ShouldEarlyOut())
						break;
				}
			}
		}
	}

	public override void CollideSphere(Vec3Arg center, float radius, CollideShapeBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter)
	{
		using var @lock = mMutex.ReadScope();

		float radius_sq = Square(radius);

		// For all bodies
		foreach (BodyID b in mBodyIDs)
		{
			Body body = mBodyManager.GetBody(b);

			// Test layer
			if (objectLayerFilter.ShouldCollide(body.GetObjectLayer()))
			{
				// Test intersection with box
				ref readonly AABox bounds = ref body.GetWorldSpaceBounds();
				if (bounds.GetSqDistanceTo(center) <= radius_sq)
				{
					// Store hit
					collector.AddHit(b);
					if (collector.ShouldEarlyOut())
						break;
				}
			}
		}
	}

	public override void CollidePoint(Vec3Arg point, CollideShapeBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter)
	{
		using var @lock = mMutex.ReadScope();

		// For all bodies
		foreach (BodyID b in mBodyIDs)
		{
			Body body = mBodyManager.GetBody(b);

			// Test layer
			if (objectLayerFilter.ShouldCollide(body.GetObjectLayer()))
			{
				// Test intersection with box
				ref readonly AABox bounds = ref body.GetWorldSpaceBounds();
				if (bounds.Contains(point))
				{
					// Store hit
					collector.AddHit(b);
					if (collector.ShouldEarlyOut())
						break;
				}
			}
		}
	}

	public override void CollideOrientedBox(in OrientedBox box, CollideShapeBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter)
	{
		using var @lock = mMutex.ReadScope();

		// For all bodies
		foreach (BodyID b in mBodyIDs)
		{
			Body body = mBodyManager.GetBody(b);

			// Test layer
			if (objectLayerFilter.ShouldCollide(body.GetObjectLayer()))
			{
				// Test intersection with box
				ref readonly AABox bounds = ref body.GetWorldSpaceBounds();
				if (box.Overlaps(bounds))
				{
					// Store hit
					collector.AddHit(b);
					if (collector.ShouldEarlyOut())
						break;
				}
			}
		}
	}

	public override void CastAABoxNoLock(in AABoxCast box, CastShapeBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter)
	{
		using var @lock = mMutex.ReadScope();

		// Load box
		Vec3 origin = box.mBox.GetCenter();
		Vec3 extent = box.mBox.GetExtent();
		RayInvDirection inv_direction = new(box.mDirection);

		// For all bodies
		float early_out_fraction = collector.GetPositiveEarlyOutFraction();
		foreach (BodyID b in mBodyIDs)
		{
			Body body = mBodyManager.GetBody(b);

			// Test layer
			if (objectLayerFilter.ShouldCollide(body.GetObjectLayer()))
			{
				// Test intersection with ray
				ref readonly AABox bounds = ref body.GetWorldSpaceBounds();
				float fraction = RayAABox(origin, inv_direction, bounds.mMin - extent, bounds.mMax + extent);
				if (fraction < early_out_fraction)
				{
					// Store hit
					BroadPhaseCastResult result = new() { mBodyID = b, mFraction = fraction };
					collector.AddHit(result);
					if (collector.ShouldEarlyOut())
						break;
					early_out_fraction = collector.GetPositiveEarlyOutFraction();
				}
			}
		}
	}

	public override void CastAABox(in AABoxCast box, CastShapeBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter) => CastAABoxNoLock(box, collector, broadPhaseLayerFilter, objectLayerFilter);

	public override void FindCollidingPairs(Span<BodyID> activeBodies, float speculativeContactDistance, ObjectVsBroadPhaseLayerFilter objectVsBroadPhaseLayerFilter, ObjectLayerPairFilter objectLayerPairFilter, ref BodyPairCollector pairCollector)
	{
		using var @lock = mMutex.ReadScope();

		// Loop through all active bodies
		size_t num_bodies = (size_t)mBodyIDs.Count;
		for (int b1 = 0; b1 < activeBodies.Length; ++b1)
		{
			BodyID b1_id = activeBodies[b1];
			Body body1 = mBodyManager.GetBody(b1_id);
			ObjectLayer layer1 = body1.GetObjectLayer();

			// Expand the bounding box by the speculative contact distance
			AABox bounds1 = body1.GetWorldSpaceBounds();
			bounds1.ExpandBy(Vec3.sReplicate(speculativeContactDistance));

			// For all other bodies
			for (size_t b2 = 0; b2 < num_bodies; ++b2)
			{
				// Check if bodies can collide
				BodyID b2_id = mBodyIDs[(int)b2];
				Body body2 = mBodyManager.GetBody(b2_id);
				if (!Body.sFindCollidingPairsCanCollide(body1, body2))
					continue;

				// Check if layers can collide
				ObjectLayer layer2 = body2.GetObjectLayer();
				if (!objectLayerPairFilter.ShouldCollide(layer1, layer2))
					continue;

				// Check if bounds overlap
				ref readonly AABox bounds2 = ref body2.GetWorldSpaceBounds();
				if (!bounds1.Overlaps(bounds2))
					continue;

				// Store overlapping pair
				pairCollector.AddHit(new BodyPair(b1_id, b2_id));
			}
		}
	}

	public override AABox GetBounds()
	{
		using var @lock = mMutex.ReadScope();

		AABox bounds = new();
		foreach (BodyID b in mBodyIDs)
			bounds.Encapsulate(mBodyManager.GetBody(b).GetWorldSpaceBounds());
		return bounds;
	}

	private readonly List<BodyID> mBodyIDs = new();
	private readonly SharedMutex mMutex = new();
}
