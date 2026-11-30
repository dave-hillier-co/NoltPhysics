// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Collections.Generic;
using Tracking = Nolt.QuadTree.Tracking;

namespace Nolt;

/// <summary>
/// Fast SIMD based quad tree BroadPhase that is multithreading aware and tries to do a minimal amount of locking.
/// </summary>
public sealed class BroadPhaseQuadTree : BroadPhase, IDisposable
{
	/// <summary>
	/// Destructor
	/// </summary>
	public void Dispose()
	{
		// delete [] mLayers
		if (mLayers != null)
			for (int l = 0; l < mLayers.Length; ++l)
				mLayers[l].Dispose();
	}

	// Implementing interface of BroadPhase (see BroadPhase for documentation)
	public override void Init(BodyManager bodyManager, BroadPhaseLayerInterface layerInterface)
	{
		base.Init(bodyManager, layerInterface);

		// Store input parameters
		mBroadPhaseLayerInterface = layerInterface;
		mNumLayers = layerInterface.GetNumBroadPhaseLayers();
		JPH.Assert(mNumLayers < (uint8)cBroadPhaseLayerInvalid);

#if JPH_ENABLE_ASSERTS
		// Store lock context
		mLockContext = bodyManager;
#endif // JPH_ENABLE_ASSERTS

		// Store max bodies
		mMaxBodies = bodyManager.GetMaxBodies();

		// Initialize tracking data
		mTracking.Resize((int)mMaxBodies, new QuadTree.Tracking());

		// Init allocator
		// Estimate the amount of nodes we're going to need
		uint32 num_leaves = (uint32)(mMaxBodies + 1) / 2; // Assume 50% fill
		uint32 num_leaves_plus_internal_nodes = num_leaves + (num_leaves + 2) / 3; // = Sum(num_leaves * 4^-i) with i = [0, Inf].
		mAllocator.Init(2 * num_leaves_plus_internal_nodes, 256); // We use double the amount of nodes while rebuilding the tree during Update()

		// Init sub trees
		mLayers = new QuadTree[mNumLayers];
		for (uint l = 0; l < mNumLayers; ++l)
		{
			mLayers[l] = new QuadTree();
			mLayers[l].Init(mAllocator);

		}
	}

	public override void FrameSync()
	{
		// Take a unique lock on the old query lock so that we know no one is using the old nodes anymore.
		// Note that nothing should be locked at this point to avoid risking a lock inversion deadlock.
		// Note that in other places where we lock this mutex we don't use SharedLock to detect lock inversions. As long as
		// nothing else is locked this is safe. This is why BroadPhaseQuery should be the highest priority lock.
		using var root_lock = new UniqueLock<SharedMutex>(mQueryLocks[Volatile.Read(ref mQueryLockIdx) ^ 1]
#if JPH_ENABLE_ASSERTS
			, mLockContext, EPhysicsLockTypes.BroadPhaseQuery
#endif
		);

		for (uint8 l = 0; l < mNumLayers; ++l)
			mLayers[l].DiscardOldTree();
	}

	public override void Optimize()
	{
		// Free the previous tree so we can create a new optimized tree
		FrameSync();

		LockModifications();

		for (uint l = 0; l < mNumLayers; ++l)
		{
			QuadTree tree = mLayers[l];
			if (tree.HasBodies() || tree.IsDirty())
			{
				QuadTree.UpdateState update_state = new();
				tree.UpdatePrepare(mBodyManager.GetBodies(), mTracking, out update_state, true);
				tree.UpdateFinalize(mBodyManager.GetBodies(), mTracking, update_state);
			}
		}

		UnlockModifications();

		// Free the tree from before we created a new optimized tree
		FrameSync();

		mNextLayerToUpdate = 0;
	}

	public override void LockModifications() =>
		// From this point on we prevent modifications to the tree
#if JPH_ENABLE_ASSERTS
		PhysicsLock.sLock(mUpdateMutex, mLockContext, EPhysicsLockTypes.BroadPhaseUpdate);
#else
		PhysicsLock.sLock(mUpdateMutex);
#endif


	public override UpdateState UpdatePrepare()
	{
		// LockModifications should have been called
		JPH.Assert(mUpdateMutex.IsWriteLockHeld);

		// Create update state
		UpdateState update_state = new();
		// The C++ reinterprets the UpdateState storage as an UpdateStateImpl; here the impl is kept in a local and boxed into the first slot of UpdateState.mData
		UpdateStateImpl update_state_impl = new();

		// Loop until we've seen all layers
		for (uint iteration = 0; iteration < mNumLayers; ++iteration)
		{
			// Get the layer
			QuadTree tree = mLayers[mNextLayerToUpdate];
			mNextLayerToUpdate = (mNextLayerToUpdate + 1) % mNumLayers;

			// If it is dirty we update this one
			if (tree.HasBodies() && tree.IsDirty() && tree.CanBeUpdated())
			{
				update_state_impl.mTree = tree;
				tree.UpdatePrepare(mBodyManager.GetBodies(), mTracking, out update_state_impl.mUpdateState, false);
				update_state.mData[0] = update_state_impl;
				return update_state;
			}
		}

		// Nothing to update
		update_state_impl.mTree = null;
		update_state.mData[0] = update_state_impl;
		return update_state;
	}

	public override void UpdateFinalize(in UpdateState updateState)
	{
		// LockModifications should have been called
		JPH.Assert(mUpdateMutex.IsWriteLockHeld);

		// Test if a tree was updated
		UpdateStateImpl update_state_impl = (UpdateStateImpl)updateState.mData[0]!;
		if (update_state_impl.mTree == null)
			return;

		update_state_impl.mTree.UpdateFinalize(mBodyManager.GetBodies(), mTracking, update_state_impl.mUpdateState);

		// Make all queries from now on use the new lock
		Volatile.Write(ref mQueryLockIdx, Volatile.Read(ref mQueryLockIdx) ^ 1);
	}

	public override void UnlockModifications() =>
		// From this point on we allow modifications to the tree again
#if JPH_ENABLE_ASSERTS
		PhysicsLock.sUnlock(mUpdateMutex, mLockContext, EPhysicsLockTypes.BroadPhaseUpdate);
#else
		PhysicsLock.sUnlock(mUpdateMutex);
#endif


	public override object? AddBodiesPrepare(Span<BodyID> ioBodies)
	{
		if (ioBodies.Length <= 0)
			return null;

		BodyVector bodies = mBodyManager.GetBodies();
		JPH.Assert(mMaxBodies == mBodyManager.GetMaxBodies());

		LayerState[] state = new LayerState[mNumLayers];

		// Sort bodies on layer
		BodyVector bodies_ptr = bodies; // C pointer or else sort is incredibly slow in debug mode
		QuickSort(ioBodies, 0, ioBodies.Length, new BodyBroadPhaseLayer_Less(bodies_ptr));

		int b_start = 0, b_end = ioBodies.Length;
		while (b_start < b_end)
		{
			// Get broadphase layer
			uint8 broadphase_layer = (uint8)bodies[(int)ioBodies[b_start].GetIndex()].GetBroadPhaseLayer();
			JPH.Assert(broadphase_layer < mNumLayers);

			// Find first body with different layer
			int b_mid = b_start + PortAlgorithms.UpperBound(ioBodies.Slice(b_start, b_end - b_start), broadphase_layer, new BodyBroadPhaseLayer_UpperLess(bodies_ptr));

			// Keep track of state for this layer
			ref LayerState layer_state = ref state[broadphase_layer];
			layer_state.mBodyStart = b_start;
			layer_state.mBodyEnd = b_mid;

			// Insert all bodies of the same layer
			mLayers[broadphase_layer].AddBodiesPrepare(bodies, mTracking, ioBodies.Slice(b_start, (int)(b_mid - b_start)), out layer_state.mAddState);

			// Keep track in which tree we placed the object
			for (int b = b_start; b < b_mid; ++b)
			{
				uint32 index = ioBodies[b].GetIndex();
				JPH.Assert(bodies[(int)index].GetID() == ioBodies[b], "Provided BodyID doesn't match BodyID in body manager");
				JPH.Assert(!bodies[(int)index].IsInBroadPhase());
				ref Tracking t = ref CollectionsMarshal.AsSpan(mTracking)[(int)index];
				JPH.Assert(t.mBroadPhaseLayer == (uint8)cBroadPhaseLayerInvalid);
				t.mBroadPhaseLayer = broadphase_layer;
				JPH.Assert(t.mObjectLayer == cObjectLayerInvalid);
				t.mObjectLayer = bodies[(int)index].GetObjectLayer();
			}

			// Repeat
			b_start = b_mid;
		}

		return state;
	}

	public override void AddBodiesFinalize(Span<BodyID> ioBodies, object? addState)
	{
		if (ioBodies.Length <= 0)
		{
			JPH.Assert(addState == null);
			return;
		}

		// This cannot run concurrently with UpdatePrepare()/UpdateFinalize()
		using var @lock = new SharedLock<SharedMutex>(mUpdateMutex
#if JPH_ENABLE_ASSERTS
			, mLockContext, EPhysicsLockTypes.BroadPhaseUpdate
#endif
		);

		BodyVector bodies = mBodyManager.GetBodies();
		JPH.Assert(mMaxBodies == mBodyManager.GetMaxBodies());

		LayerState[] state = (LayerState[])addState;

		for (uint8 broadphase_layer = 0; broadphase_layer < mNumLayers; broadphase_layer++)
		{
			ref readonly LayerState l = ref state[broadphase_layer];
			if (l.mBodyStart != null)
			{
				// Insert all bodies of the same layer
				mLayers[broadphase_layer].AddBodiesFinalize(mTracking, (int)(l.mBodyEnd - l.mBodyStart.Value), l.mAddState);

				// Mark added to broadphase
				for (int b = l.mBodyStart.Value; b < l.mBodyEnd; ++b)
				{
					uint32 index = ioBodies[b].GetIndex();
					JPH.Assert(bodies[(int)index].GetID() == ioBodies[b], "Provided BodyID doesn't match BodyID in body manager");
					JPH.Assert(mTracking[(int)index].mBroadPhaseLayer == broadphase_layer);
					JPH.Assert(mTracking[(int)index].mObjectLayer == bodies[(int)index].GetObjectLayer());
					JPH.Assert(!bodies[(int)index].IsInBroadPhase());
					bodies[(int)index].SetInBroadPhaseInternal(true);
				}
			}
		}
	}

	public override void AddBodiesAbort(Span<BodyID> ioBodies, object? addState)
	{
		if (ioBodies.Length <= 0)
		{
			JPH.Assert(addState == null);
			return;
		}

#if JPH_ENABLE_ASSERTS
		BodyVector bodies = mBodyManager.GetBodies();
#endif
		JPH.Assert(mMaxBodies == mBodyManager.GetMaxBodies());

		LayerState[] state = (LayerState[])addState;

		for (uint8 broadphase_layer = 0; broadphase_layer < mNumLayers; broadphase_layer++)
		{
			ref readonly LayerState l = ref state[broadphase_layer];
			if (l.mBodyStart != null)
			{
				// Insert all bodies of the same layer
				mLayers[broadphase_layer].AddBodiesAbort(mTracking, l.mAddState);

				// Reset bookkeeping
				for (int b = l.mBodyStart.Value; b < l.mBodyEnd; ++b)
				{
					uint32 index = ioBodies[b].GetIndex();
#if JPH_ENABLE_ASSERTS
					JPH.Assert(bodies[(int)index].GetID() == ioBodies[b], "Provided BodyID doesn't match BodyID in body manager");
#endif
#if JPH_ENABLE_ASSERTS
					JPH.Assert(!bodies[(int)index].IsInBroadPhase());
#endif
					ref Tracking t = ref CollectionsMarshal.AsSpan(mTracking)[(int)index];
					JPH.Assert(t.mBroadPhaseLayer == broadphase_layer);
					t.mBroadPhaseLayer = (uint8)cBroadPhaseLayerInvalid;
					t.mObjectLayer = cObjectLayerInvalid;
				}
			}
		}
	}

	public override void RemoveBodies(Span<BodyID> ioBodies)
	{
		if (ioBodies.Length <= 0)
			return;

		// This cannot run concurrently with UpdatePrepare()/UpdateFinalize()
		using var @lock = new SharedLock<SharedMutex>(mUpdateMutex
#if JPH_ENABLE_ASSERTS
			, mLockContext, EPhysicsLockTypes.BroadPhaseUpdate
#endif
		);

		BodyVector bodies = mBodyManager.GetBodies();
		JPH.Assert(mMaxBodies == mBodyManager.GetMaxBodies());

		// Sort bodies on layer
		List<Tracking> tracking = mTracking; // C pointer or else sort is incredibly slow in debug mode
		QuickSort(ioBodies, 0, ioBodies.Length, new TrackingBroadPhaseLayer_Less(tracking));

		int b_start = 0, b_end = ioBodies.Length;
		while (b_start < b_end)
		{
			// Get broad phase layer
			uint8 broadphase_layer = mTracking[(int)ioBodies[b_start].GetIndex()].mBroadPhaseLayer;
			JPH.Assert(broadphase_layer != (uint8)cBroadPhaseLayerInvalid);

			// Find first body with different layer
			int b_mid = b_start + PortAlgorithms.UpperBound(ioBodies.Slice(b_start, b_end - b_start), broadphase_layer, new TrackingBroadPhaseLayer_UpperLess(tracking));

			// Remove all bodies of the same layer
			mLayers[broadphase_layer].RemoveBodies(bodies, mTracking, ioBodies.Slice(b_start, (int)(b_mid - b_start)));

			for (int b = b_start; b < b_mid; ++b)
			{
				// Reset bookkeeping
				uint32 index = ioBodies[b].GetIndex();
				ref Tracking t = ref CollectionsMarshal.AsSpan(tracking)[(int)index];
				t.mBroadPhaseLayer = (uint8)cBroadPhaseLayerInvalid;
				t.mObjectLayer = cObjectLayerInvalid;

				// Mark removed from broadphase
				JPH.Assert(bodies[(int)index].IsInBroadPhase());
				bodies[(int)index].SetInBroadPhaseInternal(false);
			}

			// Repeat
			b_start = b_mid;
		}
	}

	public override void NotifyBodiesAABBChanged(Span<BodyID> ioBodies, bool takeLock)
	{
		if (ioBodies.Length <= 0)
			return;

		// This cannot run concurrently with UpdatePrepare()/UpdateFinalize()
		if (takeLock)
#if JPH_ENABLE_ASSERTS
			PhysicsLock.sLockShared(mUpdateMutex, mLockContext, EPhysicsLockTypes.BroadPhaseUpdate);
#else
			PhysicsLock.sLockShared(mUpdateMutex);
#endif
		else
			JPH.Assert(mUpdateMutex.IsWriteLockHeld);

		BodyVector bodies = mBodyManager.GetBodies();
		JPH.Assert(mMaxBodies == mBodyManager.GetMaxBodies());

		// Sort bodies on layer
		List<Tracking> tracking = mTracking; // C pointer or else sort is incredibly slow in debug mode
		QuickSort(ioBodies, 0, ioBodies.Length, new TrackingBroadPhaseLayer_Less(tracking));

		int b_start = 0, b_end = ioBodies.Length;
		while (b_start < b_end)
		{
			// Get broadphase layer
			uint8 broadphase_layer = tracking[(int)ioBodies[b_start].GetIndex()].mBroadPhaseLayer;
			JPH.Assert(broadphase_layer != (uint8)cBroadPhaseLayerInvalid);

			// Find first body with different layer
			int b_mid = b_start + PortAlgorithms.UpperBound(ioBodies.Slice(b_start, b_end - b_start), broadphase_layer, new TrackingBroadPhaseLayer_UpperLess(tracking));

			// Notify all bodies of the same layer changed
			mLayers[broadphase_layer].NotifyBodiesAABBChanged(bodies, mTracking, ioBodies.Slice(b_start, (int)(b_mid - b_start)));

			// Repeat
			b_start = b_mid;
		}

		if (takeLock)
#if JPH_ENABLE_ASSERTS
			PhysicsLock.sUnlockShared(mUpdateMutex, mLockContext, EPhysicsLockTypes.BroadPhaseUpdate);
#else
			PhysicsLock.sUnlockShared(mUpdateMutex);
#endif
	}

	public override void NotifyBodiesLayerChanged(Span<BodyID> ioBodies)
	{
		int inNumber = ioBodies.Length;
		if (inNumber <= 0)
			return;

		// First sort the bodies that actually changed layer to beginning of the array
		BodyVector bodies = mBodyManager.GetBodies();
		JPH.Assert(mMaxBodies == mBodyManager.GetMaxBodies());
		for (int body_id = inNumber - 1; body_id >= 0; --body_id)
		{
			uint32 index = ioBodies[body_id].GetIndex();
			JPH.Assert(bodies[(int)index].GetID() == ioBodies[body_id], "Provided BodyID doesn't match BodyID in body manager");
			Body body = bodies[(int)index];
			uint8 broadphase_layer = (uint8)body.GetBroadPhaseLayer();
			JPH.Assert(broadphase_layer < mNumLayers);
			if (mTracking[(int)index].mBroadPhaseLayer == broadphase_layer)
			{
				// Update tracking information
				CollectionsMarshal.AsSpan(mTracking)[(int)index].mObjectLayer = body.GetObjectLayer();

				// Move the body to the end, layer didn't change
				(ioBodies[body_id], ioBodies[inNumber - 1]) = (ioBodies[inNumber - 1], ioBodies[body_id]);
				--inNumber;
			}
		}

		if (inNumber > 0)
		{
			// Changing layer requires us to remove from one tree and add to another, so this is equivalent to removing all bodies first and then adding them again
			RemoveBodies(ioBodies.Slice(0, inNumber));
			object? add_state = AddBodiesPrepare(ioBodies.Slice(0, inNumber));
			AddBodiesFinalize(ioBodies.Slice(0, inNumber), add_state);
		}
	}

	public override void CastRay(in RayCast ray, RayCastBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter)
	{
		JPH.Assert(mMaxBodies == mBodyManager.GetMaxBodies());

		// Prevent this from running in parallel with node deletion in FrameSync(), see notes there
		using var @lock = mQueryLocks[Volatile.Read(ref mQueryLockIdx)].ReadScope();

		// Loop over all layers and test the ones that could hit
		for (uint8 l = 0; l < mNumLayers; ++l)
		{
			QuadTree tree = mLayers[l];
			if (tree.HasBodies() && broadPhaseLayerFilter.ShouldCollide(new BroadPhaseLayer(l)))
			{
				tree.CastRay(ray, collector, objectLayerFilter, mTracking);
				if (collector.ShouldEarlyOut())
					break;
			}
		}
	}

	public override void CollideAABox(in AABox box, CollideShapeBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter)
	{
		JPH.Assert(mMaxBodies == mBodyManager.GetMaxBodies());

		// Prevent this from running in parallel with node deletion in FrameSync(), see notes there
		using var @lock = mQueryLocks[Volatile.Read(ref mQueryLockIdx)].ReadScope();

		// Loop over all layers and test the ones that could hit
		for (uint8 l = 0; l < mNumLayers; ++l)
		{
			QuadTree tree = mLayers[l];
			if (tree.HasBodies() && broadPhaseLayerFilter.ShouldCollide(new BroadPhaseLayer(l)))
			{
				tree.CollideAABox(box, collector, objectLayerFilter, mTracking);
				if (collector.ShouldEarlyOut())
					break;
			}
		}
	}

	public override void CollideSphere(Vec3Arg center, float radius, CollideShapeBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter)
	{
		JPH.Assert(mMaxBodies == mBodyManager.GetMaxBodies());

		// Prevent this from running in parallel with node deletion in FrameSync(), see notes there
		using var @lock = mQueryLocks[Volatile.Read(ref mQueryLockIdx)].ReadScope();

		// Loop over all layers and test the ones that could hit
		for (uint8 l = 0; l < mNumLayers; ++l)
		{
			QuadTree tree = mLayers[l];
			if (tree.HasBodies() && broadPhaseLayerFilter.ShouldCollide(new BroadPhaseLayer(l)))
			{
				tree.CollideSphere(center, radius, collector, objectLayerFilter, mTracking);
				if (collector.ShouldEarlyOut())
					break;
			}
		}
	}

	public override void CollidePoint(Vec3Arg point, CollideShapeBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter)
	{
		JPH.Assert(mMaxBodies == mBodyManager.GetMaxBodies());

		// Prevent this from running in parallel with node deletion in FrameSync(), see notes there
		using var @lock = mQueryLocks[Volatile.Read(ref mQueryLockIdx)].ReadScope();

		// Loop over all layers and test the ones that could hit
		for (uint8 l = 0; l < mNumLayers; ++l)
		{
			QuadTree tree = mLayers[l];
			if (tree.HasBodies() && broadPhaseLayerFilter.ShouldCollide(new BroadPhaseLayer(l)))
			{
				tree.CollidePoint(point, collector, objectLayerFilter, mTracking);
				if (collector.ShouldEarlyOut())
					break;
			}
		}
	}

	public override void CollideOrientedBox(in OrientedBox box, CollideShapeBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter)
	{
		JPH.Assert(mMaxBodies == mBodyManager.GetMaxBodies());

		// Prevent this from running in parallel with node deletion in FrameSync(), see notes there
		using var @lock = mQueryLocks[Volatile.Read(ref mQueryLockIdx)].ReadScope();

		// Loop over all layers and test the ones that could hit
		for (uint8 l = 0; l < mNumLayers; ++l)
		{
			QuadTree tree = mLayers[l];
			if (tree.HasBodies() && broadPhaseLayerFilter.ShouldCollide(new BroadPhaseLayer(l)))
			{
				tree.CollideOrientedBox(box, collector, objectLayerFilter, mTracking);
				if (collector.ShouldEarlyOut())
					break;
			}
		}
	}

	public override void CastAABoxNoLock(in AABoxCast box, CastShapeBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter)
	{
		JPH.Assert(mMaxBodies == mBodyManager.GetMaxBodies());

		// Loop over all layers and test the ones that could hit
		for (uint8 l = 0; l < mNumLayers; ++l)
		{
			QuadTree tree = mLayers[l];
			if (tree.HasBodies() && broadPhaseLayerFilter.ShouldCollide(new BroadPhaseLayer(l)))
			{
				tree.CastAABox(box, collector, objectLayerFilter, mTracking);
				if (collector.ShouldEarlyOut())
					break;
			}
		}
	}

	public override void CastAABox(in AABoxCast box, CastShapeBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter)
	{
		// Prevent this from running in parallel with node deletion in FrameSync(), see notes there
		using var @lock = mQueryLocks[Volatile.Read(ref mQueryLockIdx)].ReadScope();

		CastAABoxNoLock(box, collector, broadPhaseLayerFilter, objectLayerFilter);
	}

	public override void FindCollidingPairs(Span<BodyID> activeBodies, float speculativeContactDistance, ObjectVsBroadPhaseLayerFilter objectVsBroadPhaseLayerFilter, ObjectLayerPairFilter objectLayerPairFilter, ref BodyPairCollector pairCollector)
	{
		BodyVector bodies = mBodyManager.GetBodies();
		JPH.Assert(mMaxBodies == mBodyManager.GetMaxBodies());

		// Note that we don't take any locks at this point. We know that the tree is not going to be swapped or deleted while finding collision pairs due to the way the jobs are scheduled in the PhysicsSystem::Update.

		// Sort bodies on layer
		List<Tracking> tracking = mTracking; // C pointer or else sort is incredibly slow in debug mode
		QuickSort(activeBodies, 0, activeBodies.Length, new TrackingObjectLayer_Less(tracking));

		int b_start = 0, b_end = activeBodies.Length;
		while (b_start < b_end)
		{
			// Get broadphase layer
			ObjectLayer object_layer = tracking[(int)activeBodies[b_start].GetIndex()].mObjectLayer;
			JPH.Assert(object_layer != cObjectLayerInvalid);

			// Find first body with different layer
			int b_mid = b_start + PortAlgorithms.UpperBound(activeBodies.Slice(b_start, b_end - b_start), object_layer, new TrackingObjectLayer_UpperLess(tracking));

			// Loop over all layers and test the ones that could hit
			for (uint8 l = 0; l < mNumLayers; ++l)
			{
				QuadTree tree = mLayers[l];
				if (tree.HasBodies() && objectVsBroadPhaseLayerFilter.ShouldCollide(object_layer, new BroadPhaseLayer(l)))
				{
					tree.FindCollidingPairs(bodies, activeBodies.Slice(b_start, (int)(b_mid - b_start)), speculativeContactDistance, pairCollector, objectLayerPairFilter);
				}
			}

			// Repeat
			b_start = b_mid;
		}
	}

	public override AABox GetBounds()
	{
		// Prevent this from running in parallel with node deletion in FrameSync(), see notes there
		using var @lock = mQueryLocks[Volatile.Read(ref mQueryLockIdx)].ReadScope();

		AABox bounds = new();
		for (uint8 l = 0; l < mNumLayers; ++l)
			bounds.Encapsulate(mLayers[l].GetBounds());
		return bounds;
	}

	/// <summary>
	/// Helper struct for AddBodies handle
	/// </summary>
	private struct LayerState
	{
		// BodyID * into the caller's ioBodies span, stored as an offset; a span cannot be stored in a struct field
		public int? mBodyStart = null;

		// BodyID * into the caller's ioBodies span, stored as an offset
		public int mBodyEnd;

		public QuadTree.AddState mAddState;

		public LayerState() { }
	}

	// using Tracking = QuadTree::Tracking;
	// using TrackingVector = QuadTree::TrackingVector;

#if JPH_ENABLE_ASSERTS
	/// <summary>
	/// Context used to lock a physics lock
	/// </summary>
	private PhysicsLockContext mLockContext = null;
#endif // JPH_ENABLE_ASSERTS

	/// <summary>
	/// Max amount of bodies we support
	/// </summary>
	private size_t mMaxBodies = 0;

	/// <summary>
	/// Array that for each BodyID keeps track of where it is located in which tree
	/// </summary>
	private readonly List<Tracking> mTracking = new();

	/// <summary>
	/// Node allocator for all trees
	/// </summary>
	private readonly FixedSizeFreeList<QuadTree.Node> mAllocator = new();

	/// <summary>
	/// Information about broad phase layers
	/// </summary>
	private BroadPhaseLayerInterface mBroadPhaseLayerInterface = null;

	/// <summary>
	/// One tree per object layer
	/// </summary>
	private QuadTree[] mLayers;
	private uint mNumLayers;

	/// <summary>
	/// UpdateState implementation for this tree used during UpdatePrepare/Finalize()
	/// </summary>
	private struct UpdateStateImpl
	{
		public QuadTree mTree;
		public QuadTree.UpdateState mUpdateState;
	}

	// static_assert(sizeof(UpdateStateImpl) <= sizeof(UpdateState));
	// static_assert(alignof(UpdateStateImpl) <= alignof(UpdateState));

	/// <summary>
	/// Mutex that prevents object modification during UpdatePrepare/Finalize()
	/// </summary>
	private readonly SharedMutex mUpdateMutex = new();

	/// <summary>
	/// We double buffer all trees so that we can query while building the next one and we destroy the old tree the next physics update.
	/// This structure ensures that we wait for queries that are still using the old tree.
	/// </summary>
	private readonly SharedMutex[] mQueryLocks = [new SharedMutex(), new SharedMutex()];

	/// <summary>
	/// This index indicates which lock is currently active, it alternates between 0 and 1
	/// </summary>
	private uint32 mQueryLockIdx = 0;

	/// <summary>
	/// This is the next tree to update in UpdatePrepare()
	/// </summary>
	private uint32 mNextLayerToUpdate = 0;

	// The sort lambdas of this class, as structs so that QuickSort is compiled for each (see ILess)
	// The source's std::upper_bound lambdas: is the layer before the body's layer
	private readonly struct BodyBroadPhaseLayer_UpperLess : ILess<uint8, BodyID>
	{
		private readonly BodyVector mBodies;
		public BodyBroadPhaseLayer_UpperLess(BodyVector bodies) { mBodies = bodies; }

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public bool Invoke(uint8 layer, BodyID bodyID) => layer < (uint8)mBodies[(int)bodyID.GetIndex()].GetBroadPhaseLayer();
	}

	private readonly struct TrackingBroadPhaseLayer_UpperLess : ILess<uint8, BodyID>
	{
		private readonly List<Tracking> mTracking;
		public TrackingBroadPhaseLayer_UpperLess(List<Tracking> tracking) { mTracking = tracking; }

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public bool Invoke(uint8 layer, BodyID bodyID) => layer < mTracking[(int)bodyID.GetIndex()].mBroadPhaseLayer;
	}

	private readonly struct TrackingObjectLayer_UpperLess : ILess<ObjectLayer, BodyID>
	{
		private readonly List<Tracking> mTracking;
		public TrackingObjectLayer_UpperLess(List<Tracking> tracking) { mTracking = tracking; }

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public bool Invoke(ObjectLayer layer, BodyID bodyID) => layer < mTracking[(int)bodyID.GetIndex()].mObjectLayer;
	}

	private readonly struct BodyBroadPhaseLayer_Less : ILess<BodyID>
	{
		private readonly BodyVector mBodies;
		public BodyBroadPhaseLayer_Less(BodyVector bodies) { mBodies = bodies; }

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public bool Invoke(BodyID lhs, BodyID rhs) => mBodies[(int)lhs.GetIndex()].GetBroadPhaseLayer() < mBodies[(int)rhs.GetIndex()].GetBroadPhaseLayer();
	}

	private readonly struct TrackingBroadPhaseLayer_Less : ILess<BodyID>
	{
		private readonly List<Tracking> mTracking;
		public TrackingBroadPhaseLayer_Less(List<Tracking> tracking) { mTracking = tracking; }

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public bool Invoke(BodyID lhs, BodyID rhs) => mTracking[(int)lhs.GetIndex()].mBroadPhaseLayer < mTracking[(int)rhs.GetIndex()].mBroadPhaseLayer;
	}

	private readonly struct TrackingObjectLayer_Less : ILess<BodyID>
	{
		private readonly List<Tracking> mTracking;
		public TrackingObjectLayer_Less(List<Tracking> tracking) { mTracking = tracking; }

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public bool Invoke(BodyID lhs, BodyID rhs) => mTracking[(int)lhs.GetIndex()].mObjectLayer < mTracking[(int)rhs.GetIndex()].mObjectLayer;
	}
}
