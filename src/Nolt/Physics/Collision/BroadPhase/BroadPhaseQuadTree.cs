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
	public override void Init(BodyManager inBodyManager, BroadPhaseLayerInterface inLayerInterface)
	{
		base.Init(inBodyManager, inLayerInterface);

		// Store input parameters
		mBroadPhaseLayerInterface = inLayerInterface;
		mNumLayers = inLayerInterface.GetNumBroadPhaseLayers();
		JPH.Assert(mNumLayers < (uint8)cBroadPhaseLayerInvalid);

#if JPH_ENABLE_ASSERTS
		// Store lock context
		mLockContext = inBodyManager;
#endif // JPH_ENABLE_ASSERTS

		// Store max bodies
		mMaxBodies = inBodyManager.GetMaxBodies();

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

#if JPH_PROFILE_ENABLED
			// Set the name of the layer
			mLayers[l].SetName(inLayerInterface.GetBroadPhaseLayerName(new BroadPhaseLayer((uint8)l)));
#endif // JPH_EXTERNAL_PROFILE || JPH_PROFILE_ENABLED
		}
	}

	public override void FrameSync()
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("FrameSync");
#endif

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
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("Optimize");
#endif

		// Free the previous tree so we can create a new optimized tree
		FrameSync();

		LockModifications();

		for (uint l = 0; l < mNumLayers; ++l)
		{
			QuadTree tree = mLayers[l];
			if (tree.HasBodies() || tree.IsDirty())
			{
				QuadTree.UpdateState update_state = new QuadTree.UpdateState();
				tree.UpdatePrepare(mBodyManager.GetBodies(), mTracking, out update_state, true);
				tree.UpdateFinalize(mBodyManager.GetBodies(), mTracking, update_state);
			}
		}

		UnlockModifications();

		// Free the tree from before we created a new optimized tree
		FrameSync();

		mNextLayerToUpdate = 0;
	}

	public override void LockModifications()
	{
		// From this point on we prevent modifications to the tree
#if JPH_ENABLE_ASSERTS
		PhysicsLock.sLock(mUpdateMutex, mLockContext, EPhysicsLockTypes.BroadPhaseUpdate);
#else
		PhysicsLock.sLock(mUpdateMutex);
#endif
	}

	public override UpdateState UpdatePrepare()
	{
		// LockModifications should have been called
		JPH.Assert(mUpdateMutex.IsWriteLockHeld);

		// Create update state
		UpdateState update_state = new UpdateState();
		// The C++ reinterprets the UpdateState storage as an UpdateStateImpl; here the impl is kept in a local and boxed into the first slot of UpdateState.mData
		UpdateStateImpl update_state_impl = new UpdateStateImpl();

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

	public override void UpdateFinalize(in UpdateState inUpdateState)
	{
		// LockModifications should have been called
		JPH.Assert(mUpdateMutex.IsWriteLockHeld);

		// Test if a tree was updated
		UpdateStateImpl update_state_impl = (UpdateStateImpl)inUpdateState.mData[0]!;
		if (update_state_impl.mTree == null)
			return;

		update_state_impl.mTree.UpdateFinalize(mBodyManager.GetBodies(), mTracking, update_state_impl.mUpdateState);

		// Make all queries from now on use the new lock
		Volatile.Write(ref mQueryLockIdx, Volatile.Read(ref mQueryLockIdx) ^ 1);
	}

	public override void UnlockModifications()
	{
		// From this point on we allow modifications to the tree again
#if JPH_ENABLE_ASSERTS
		PhysicsLock.sUnlock(mUpdateMutex, mLockContext, EPhysicsLockTypes.BroadPhaseUpdate);
#else
		PhysicsLock.sUnlock(mUpdateMutex);
#endif
	}

	public override object? AddBodiesPrepare(Span<BodyID> ioBodies)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("AddBodiesPrepare");
#endif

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
			int b_mid = b_start + PortAlgorithms.UpperBound<BodyID, uint8>(ioBodies.Slice(b_start, b_end - b_start), broadphase_layer, (uint8 inLayer, BodyID inBodyID) => { return inLayer < (uint8)bodies_ptr[(int)inBodyID.GetIndex()].GetBroadPhaseLayer(); });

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

	public override void AddBodiesFinalize(Span<BodyID> ioBodies, object? inAddState)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("AddBodiesFinalize");
#endif

		if (ioBodies.Length <= 0)
		{
			JPH.Assert(inAddState == null);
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

		LayerState[] state = (LayerState[])inAddState;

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

	public override void AddBodiesAbort(Span<BodyID> ioBodies, object? inAddState)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("AddBodiesAbort");
#endif

		if (ioBodies.Length <= 0)
		{
			JPH.Assert(inAddState == null);
			return;
		}

#if JPH_ENABLE_ASSERTS
		BodyVector bodies = mBodyManager.GetBodies();
#endif
		JPH.Assert(mMaxBodies == mBodyManager.GetMaxBodies());

		LayerState[] state = (LayerState[])inAddState;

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
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("RemoveBodies");
#endif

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
			int b_mid = b_start + PortAlgorithms.UpperBound<BodyID, uint8>(ioBodies.Slice(b_start, b_end - b_start), broadphase_layer, (uint8 inLayer, BodyID inBodyID) => { return inLayer < tracking[(int)inBodyID.GetIndex()].mBroadPhaseLayer; });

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

	public override void NotifyBodiesAABBChanged(Span<BodyID> ioBodies, bool inTakeLock)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("NotifyBodiesAABBChanged");
#endif

		if (ioBodies.Length <= 0)
			return;

		// This cannot run concurrently with UpdatePrepare()/UpdateFinalize()
		if (inTakeLock)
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
			int b_mid = b_start + PortAlgorithms.UpperBound<BodyID, uint8>(ioBodies.Slice(b_start, b_end - b_start), broadphase_layer, (uint8 inLayer, BodyID inBodyID) => { return inLayer < tracking[(int)inBodyID.GetIndex()].mBroadPhaseLayer; });

			// Notify all bodies of the same layer changed
			mLayers[broadphase_layer].NotifyBodiesAABBChanged(bodies, mTracking, ioBodies.Slice(b_start, (int)(b_mid - b_start)));

			// Repeat
			b_start = b_mid;
		}

		if (inTakeLock)
#if JPH_ENABLE_ASSERTS
			PhysicsLock.sUnlockShared(mUpdateMutex, mLockContext, EPhysicsLockTypes.BroadPhaseUpdate);
#else
			PhysicsLock.sUnlockShared(mUpdateMutex);
#endif
	}

	public override void NotifyBodiesLayerChanged(Span<BodyID> ioBodies)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("NotifyBodiesLayerChanged");
#endif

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

	public override void CastRay(in RayCast inRay, RayCastBodyCollector ioCollector, BroadPhaseLayerFilter inBroadPhaseLayerFilter, ObjectLayerFilter inObjectLayerFilter)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("CastRay");
#endif

		JPH.Assert(mMaxBodies == mBodyManager.GetMaxBodies());

		// Prevent this from running in parallel with node deletion in FrameSync(), see notes there
		using var @lock = mQueryLocks[Volatile.Read(ref mQueryLockIdx)].ReadScope();

		// Loop over all layers and test the ones that could hit
		for (uint8 l = 0; l < mNumLayers; ++l)
		{
			QuadTree tree = mLayers[l];
			if (tree.HasBodies() && inBroadPhaseLayerFilter.ShouldCollide(new BroadPhaseLayer(l)))
			{
#if JPH_PROFILE_ENABLED
				using var profile2 = new ProfileMeasurement(tree.GetName());
#endif
				tree.CastRay(inRay, ioCollector, inObjectLayerFilter, mTracking);
				if (ioCollector.ShouldEarlyOut())
					break;
			}
		}
	}

	public override void CollideAABox(in AABox inBox, CollideShapeBodyCollector ioCollector, BroadPhaseLayerFilter inBroadPhaseLayerFilter, ObjectLayerFilter inObjectLayerFilter)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("CollideAABox");
#endif

		JPH.Assert(mMaxBodies == mBodyManager.GetMaxBodies());

		// Prevent this from running in parallel with node deletion in FrameSync(), see notes there
		using var @lock = mQueryLocks[Volatile.Read(ref mQueryLockIdx)].ReadScope();

		// Loop over all layers and test the ones that could hit
		for (uint8 l = 0; l < mNumLayers; ++l)
		{
			QuadTree tree = mLayers[l];
			if (tree.HasBodies() && inBroadPhaseLayerFilter.ShouldCollide(new BroadPhaseLayer(l)))
			{
#if JPH_PROFILE_ENABLED
				using var profile2 = new ProfileMeasurement(tree.GetName());
#endif
				tree.CollideAABox(inBox, ioCollector, inObjectLayerFilter, mTracking);
				if (ioCollector.ShouldEarlyOut())
					break;
			}
		}
	}

	public override void CollideSphere(Vec3Arg inCenter, float inRadius, CollideShapeBodyCollector ioCollector, BroadPhaseLayerFilter inBroadPhaseLayerFilter, ObjectLayerFilter inObjectLayerFilter)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("CollideSphere");
#endif

		JPH.Assert(mMaxBodies == mBodyManager.GetMaxBodies());

		// Prevent this from running in parallel with node deletion in FrameSync(), see notes there
		using var @lock = mQueryLocks[Volatile.Read(ref mQueryLockIdx)].ReadScope();

		// Loop over all layers and test the ones that could hit
		for (uint8 l = 0; l < mNumLayers; ++l)
		{
			QuadTree tree = mLayers[l];
			if (tree.HasBodies() && inBroadPhaseLayerFilter.ShouldCollide(new BroadPhaseLayer(l)))
			{
#if JPH_PROFILE_ENABLED
				using var profile2 = new ProfileMeasurement(tree.GetName());
#endif
				tree.CollideSphere(inCenter, inRadius, ioCollector, inObjectLayerFilter, mTracking);
				if (ioCollector.ShouldEarlyOut())
					break;
			}
		}
	}

	public override void CollidePoint(Vec3Arg inPoint, CollideShapeBodyCollector ioCollector, BroadPhaseLayerFilter inBroadPhaseLayerFilter, ObjectLayerFilter inObjectLayerFilter)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("CollidePoint");
#endif

		JPH.Assert(mMaxBodies == mBodyManager.GetMaxBodies());

		// Prevent this from running in parallel with node deletion in FrameSync(), see notes there
		using var @lock = mQueryLocks[Volatile.Read(ref mQueryLockIdx)].ReadScope();

		// Loop over all layers and test the ones that could hit
		for (uint8 l = 0; l < mNumLayers; ++l)
		{
			QuadTree tree = mLayers[l];
			if (tree.HasBodies() && inBroadPhaseLayerFilter.ShouldCollide(new BroadPhaseLayer(l)))
			{
#if JPH_PROFILE_ENABLED
				using var profile2 = new ProfileMeasurement(tree.GetName());
#endif
				tree.CollidePoint(inPoint, ioCollector, inObjectLayerFilter, mTracking);
				if (ioCollector.ShouldEarlyOut())
					break;
			}
		}
	}

	public override void CollideOrientedBox(in OrientedBox inBox, CollideShapeBodyCollector ioCollector, BroadPhaseLayerFilter inBroadPhaseLayerFilter, ObjectLayerFilter inObjectLayerFilter)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("CollideOrientedBox");
#endif

		JPH.Assert(mMaxBodies == mBodyManager.GetMaxBodies());

		// Prevent this from running in parallel with node deletion in FrameSync(), see notes there
		using var @lock = mQueryLocks[Volatile.Read(ref mQueryLockIdx)].ReadScope();

		// Loop over all layers and test the ones that could hit
		for (uint8 l = 0; l < mNumLayers; ++l)
		{
			QuadTree tree = mLayers[l];
			if (tree.HasBodies() && inBroadPhaseLayerFilter.ShouldCollide(new BroadPhaseLayer(l)))
			{
#if JPH_PROFILE_ENABLED
				using var profile2 = new ProfileMeasurement(tree.GetName());
#endif
				tree.CollideOrientedBox(inBox, ioCollector, inObjectLayerFilter, mTracking);
				if (ioCollector.ShouldEarlyOut())
					break;
			}
		}
	}

	public override void CastAABoxNoLock(in AABoxCast inBox, CastShapeBodyCollector ioCollector, BroadPhaseLayerFilter inBroadPhaseLayerFilter, ObjectLayerFilter inObjectLayerFilter)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("CastAABoxNoLock");
#endif

		JPH.Assert(mMaxBodies == mBodyManager.GetMaxBodies());

		// Loop over all layers and test the ones that could hit
		for (uint8 l = 0; l < mNumLayers; ++l)
		{
			QuadTree tree = mLayers[l];
			if (tree.HasBodies() && inBroadPhaseLayerFilter.ShouldCollide(new BroadPhaseLayer(l)))
			{
#if JPH_PROFILE_ENABLED
				using var profile2 = new ProfileMeasurement(tree.GetName());
#endif
				tree.CastAABox(inBox, ioCollector, inObjectLayerFilter, mTracking);
				if (ioCollector.ShouldEarlyOut())
					break;
			}
		}
	}

	public override void CastAABox(in AABoxCast inBox, CastShapeBodyCollector ioCollector, BroadPhaseLayerFilter inBroadPhaseLayerFilter, ObjectLayerFilter inObjectLayerFilter)
	{
		// Prevent this from running in parallel with node deletion in FrameSync(), see notes there
		using var @lock = mQueryLocks[Volatile.Read(ref mQueryLockIdx)].ReadScope();

		CastAABoxNoLock(inBox, ioCollector, inBroadPhaseLayerFilter, inObjectLayerFilter);
	}

	public override void FindCollidingPairs(Span<BodyID> ioActiveBodies, float inSpeculativeContactDistance, ObjectVsBroadPhaseLayerFilter inObjectVsBroadPhaseLayerFilter, ObjectLayerPairFilter inObjectLayerPairFilter, ref BodyPairCollector ioPairCollector)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("FindCollidingPairs");
#endif

		BodyVector bodies = mBodyManager.GetBodies();
		JPH.Assert(mMaxBodies == mBodyManager.GetMaxBodies());

		// Note that we don't take any locks at this point. We know that the tree is not going to be swapped or deleted while finding collision pairs due to the way the jobs are scheduled in the PhysicsSystem::Update.

		// Sort bodies on layer
		List<Tracking> tracking = mTracking; // C pointer or else sort is incredibly slow in debug mode
		QuickSort(ioActiveBodies, 0, ioActiveBodies.Length, new TrackingObjectLayer_Less(tracking));

		int b_start = 0, b_end = ioActiveBodies.Length;
		while (b_start < b_end)
		{
			// Get broadphase layer
			ObjectLayer object_layer = tracking[(int)ioActiveBodies[b_start].GetIndex()].mObjectLayer;
			JPH.Assert(object_layer != cObjectLayerInvalid);

			// Find first body with different layer
			int b_mid = b_start + PortAlgorithms.UpperBound<BodyID, ObjectLayer>(ioActiveBodies.Slice(b_start, b_end - b_start), object_layer, (ObjectLayer inLayer, BodyID inBodyID) => { return inLayer < tracking[(int)inBodyID.GetIndex()].mObjectLayer; });

			// Loop over all layers and test the ones that could hit
			for (uint8 l = 0; l < mNumLayers; ++l)
			{
				QuadTree tree = mLayers[l];
				if (tree.HasBodies() && inObjectVsBroadPhaseLayerFilter.ShouldCollide(object_layer, new BroadPhaseLayer(l)))
				{
#if JPH_PROFILE_ENABLED
					using var profile2 = new ProfileMeasurement(tree.GetName());
#endif
					tree.FindCollidingPairs(bodies, ioActiveBodies.Slice(b_start, (int)(b_mid - b_start)), inSpeculativeContactDistance, ioPairCollector, inObjectLayerPairFilter);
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

		AABox bounds = new AABox();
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
	private List<Tracking> mTracking = new List<Tracking>();

	/// <summary>
	/// Node allocator for all trees
	/// </summary>
	private FixedSizeFreeList<QuadTree.Node> mAllocator = new FixedSizeFreeList<QuadTree.Node>();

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
	private SharedMutex mUpdateMutex = new SharedMutex();

	/// <summary>
	/// We double buffer all trees so that we can query while building the next one and we destroy the old tree the next physics update.
	/// This structure ensures that we wait for queries that are still using the old tree.
	/// </summary>
	private SharedMutex[] mQueryLocks = [new SharedMutex(), new SharedMutex()];

	/// <summary>
	/// This index indicates which lock is currently active, it alternates between 0 and 1
	/// </summary>
	private uint32 mQueryLockIdx = 0;

	/// <summary>
	/// This is the next tree to update in UpdatePrepare()
	/// </summary>
	private uint32 mNextLayerToUpdate = 0;

	// The sort lambdas of this class, as structs so that QuickSort is compiled for each (see ILess)
	private readonly struct BodyBroadPhaseLayer_Less : ILess<BodyID>
	{
		private readonly BodyVector mBodies;
		public BodyBroadPhaseLayer_Less(BodyVector inBodies) { mBodies = inBodies; }

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public bool Invoke(BodyID inLHS, BodyID inRHS) { return mBodies[(int)inLHS.GetIndex()].GetBroadPhaseLayer() < mBodies[(int)inRHS.GetIndex()].GetBroadPhaseLayer(); }
	}

	private readonly struct TrackingBroadPhaseLayer_Less : ILess<BodyID>
	{
		private readonly List<Tracking> mTracking;
		public TrackingBroadPhaseLayer_Less(List<Tracking> inTracking) { mTracking = inTracking; }

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public bool Invoke(BodyID inLHS, BodyID inRHS) { return mTracking[(int)inLHS.GetIndex()].mBroadPhaseLayer < mTracking[(int)inRHS.GetIndex()].mBroadPhaseLayer; }
	}

	private readonly struct TrackingObjectLayer_Less : ILess<BodyID>
	{
		private readonly List<Tracking> mTracking;
		public TrackingObjectLayer_Less(List<Tracking> inTracking) { mTracking = inTracking; }

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public bool Invoke(BodyID inLHS, BodyID inRHS) { return mTracking[(int)inLHS.GetIndex()].mObjectLayer < mTracking[(int)inRHS.GetIndex()].mObjectLayer; }
	}
}
