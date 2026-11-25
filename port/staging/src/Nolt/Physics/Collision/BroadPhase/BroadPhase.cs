// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Shorthand function to ifdef out code if broadphase stats tracking is off

// class BodyManager;
// struct BodyPair;

// using BodyPairCollector = CollisionCollector<BodyPair, CollisionCollectorTraitsCollideShape>;

/// <summary>
/// Used to do coarse collision detection operations to quickly prune out bodies that will not collide.
/// </summary>
public abstract class BroadPhase : BroadPhaseQuery
{
	/// <summary>
	/// Initialize the broadphase.
	/// @param inBodyManager The body manager singleton
	/// @param inLayerInterface Interface that maps object layers to broadphase layers.
	/// Note that the broadphase takes a pointer to the data inside inObjectToBroadPhaseLayer so this object should remain static.
	/// </summary>
	public virtual void Init(BodyManager inBodyManager, BroadPhaseLayerInterface inLayerInterface)
	{
		mBodyManager = inBodyManager;
	}

	/// <summary>
	/// Should be called after many objects have been inserted to make the broadphase more efficient, usually done on startup only
	/// </summary>
	public virtual void Optimize() { /* Optionally overridden by implementation */ }

	/// <summary>
	/// Must be called just before updating the broadphase when none of the body mutexes are locked
	/// </summary>
	public virtual void FrameSync() { /* Optionally overridden by implementation */ }

	/// <summary>
	/// Must be called before UpdatePrepare to prevent modifications from being made to the tree
	/// </summary>
	public virtual void LockModifications() { /* Optionally overridden by implementation */ }

	/// <summary>
	/// Context used during broadphase update
	/// </summary>
	public struct UpdateState
	{
		// PORT-TODO(type): void *mData[4] is an inline array of four untyped pointers; a C# array field is a reference and is shared on copy
		public object[] mData;
	}

	/// <summary>
	/// Update the broadphase, needs to be called frequently to update the internal state when bodies have been modified.
	/// The UpdatePrepare() function can run in a background thread without influencing the broadphase
	/// </summary>
	public virtual UpdateState UpdatePrepare() { return new UpdateState(); }

	/// <summary>
	/// Finalizing the update will quickly apply the changes
	/// </summary>
	public virtual void UpdateFinalize(in UpdateState inUpdateState) { /* Optionally overridden by implementation */ }

	/// <summary>
	/// Must be called after UpdateFinalize to allow modifications to the broadphase
	/// </summary>
	public virtual void UnlockModifications() { /* Optionally overridden by implementation */ }

	/// <summary>
	/// Handle used during adding bodies to the broadphase
	/// </summary>
	// using AddState = void *;

	/// <summary>
	/// Prepare adding inNumber bodies at ioBodies to the broadphase, returns a handle that should be used in AddBodiesFinalize/Abort.
	/// This can be done on a background thread without influencing the broadphase.
	/// ioBodies may be shuffled around by this function and should be kept that way until AddBodiesFinalize/Abort is called.
	/// </summary>
	public virtual object? AddBodiesPrepare(Span<BodyID> ioBodies) { return null; } // By default the broadphase doesn't support this

	/// <summary>
	/// Finalize adding bodies to the broadphase, supply the return value of AddBodiesPrepare in inAddState.
	/// Please ensure that the ioBodies array passed to AddBodiesPrepare is unmodified and passed again to this function.
	/// </summary>
	public abstract void AddBodiesFinalize(Span<BodyID> ioBodies, object? inAddState);

	/// <summary>
	/// Abort adding bodies to the broadphase, supply the return value of AddBodiesPrepare in inAddState.
	/// This can be done on a background thread without influencing the broadphase.
	/// Please ensure that the ioBodies array passed to AddBodiesPrepare is unmodified and passed again to this function.
	/// </summary>
	public virtual void AddBodiesAbort(Span<BodyID> ioBodies, object? inAddState) { /* By default nothing needs to be done */ }

	/// <summary>
	/// Remove inNumber bodies in ioBodies from the broadphase.
	/// ioBodies may be shuffled around by this function.
	/// </summary>
	public abstract void RemoveBodies(Span<BodyID> ioBodies);

	/// <summary>
	/// Call whenever the aabb of a body changes (can change order of ioBodies array)
	/// inTakeLock should be false if we're between LockModifications/UnlockModifications, in which case care needs to be taken to not call this between UpdatePrepare/UpdateFinalize
	/// </summary>
	public abstract void NotifyBodiesAABBChanged(Span<BodyID> ioBodies, bool inTakeLock = true);

	/// <summary>
	/// Call whenever the layer (and optionally the aabb as well) of a body changes (can change order of ioBodies array)
	/// </summary>
	public abstract void NotifyBodiesLayerChanged(Span<BodyID> ioBodies);

	/// <summary>
	/// Find all colliding pairs between dynamic bodies
	/// Note that this function is very specifically tailored for the PhysicsSystem::Update function, hence it is not part of the BroadPhaseQuery interface.
	/// One of the assumptions it can make is that no locking is needed during the query as it will only be called during a very particular part of the update.
	/// @param ioActiveBodies is a list of bodies for which we need to find colliding pairs (this function can change the order of the ioActiveBodies array). This can be a subset of the set of active bodies in the system.
	/// @param inNumActiveBodies is the size of the ioActiveBodies array.
	/// @param inSpeculativeContactDistance Distance at which speculative contact points will be created.
	/// @param inObjectVsBroadPhaseLayerFilter is the filter that determines if an object can collide with a broadphase layer.
	/// @param inObjectLayerPairFilter is the filter that determines if two objects can collide.
	/// @param ioPairCollector receives callbacks for every body pair found.
	/// </summary>
	public abstract void FindCollidingPairs(Span<BodyID> ioActiveBodies, float inSpeculativeContactDistance, ObjectVsBroadPhaseLayerFilter inObjectVsBroadPhaseLayerFilter, ObjectLayerPairFilter inObjectLayerPairFilter, ref BodyPairCollector ioPairCollector);

	/// <summary>
	/// Same as BroadPhaseQuery::CastAABox but can be implemented in a way to take no broad phase locks.
	/// </summary>
	public abstract void CastAABoxNoLock(in AABoxCast inBox, ref CastShapeBodyCollector ioCollector, BroadPhaseLayerFilter inBroadPhaseLayerFilter, ObjectLayerFilter inObjectLayerFilter);


	/// <summary>
	/// Link to the body manager that manages the bodies in this broadphase
	/// </summary>
	protected BodyManager? mBodyManager = null;
}
