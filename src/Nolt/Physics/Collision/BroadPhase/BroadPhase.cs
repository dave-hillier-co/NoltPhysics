// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Shorthand function to ifdef out code if broadphase stats tracking is off

// class BodyManager;
// struct BodyPair;

/// <summary>
/// Used to do coarse collision detection operations to quickly prune out bodies that will not collide.
/// </summary>
public abstract class BroadPhase : BroadPhaseQuery
{
	/// <summary>
	/// Initialize the broadphase.
	/// </summary>
	/// <param name="bodyManager">The body manager singleton</param>
	/// <param name="layerInterface">Interface that maps object layers to broadphase layers.
	/// Note that the broadphase takes a pointer to the data inside layerInterface so this object should remain static.</param>
	public virtual void Init(BodyManager bodyManager, BroadPhaseLayerInterface layerInterface) => BodyManager = bodyManager;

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
		[InlineArray(4)]
		public struct UpdateState_Data
		{
			private object? _element0;
		}

		public UpdateState_Data Data;
	}

	/// <summary>
	/// Update the broadphase, needs to be called frequently to update the internal state when bodies have been modified.
	/// The UpdatePrepare() function can run in a background thread without influencing the broadphase
	/// </summary>
	public virtual UpdateState UpdatePrepare() => new UpdateState();

	/// <summary>
	/// Finalizing the update will quickly apply the changes
	/// </summary>
	public virtual void UpdateFinalize(in UpdateState updateState) { /* Optionally overridden by implementation */ }

	/// <summary>
	/// Must be called after UpdateFinalize to allow modifications to the broadphase
	/// </summary>
	public virtual void UnlockModifications() { /* Optionally overridden by implementation */ }

	/// <summary>
	/// Handle used during adding bodies to the broadphase
	/// </summary>

	/// <summary>
	/// Prepare adding inNumber bodies at bodies to the broadphase, returns a handle that should be used in AddBodiesFinalize/Abort.
	/// This can be done on a background thread without influencing the broadphase.
	/// bodies may be shuffled around by this function and should be kept that way until AddBodiesFinalize/Abort is called.
	/// </summary>
	public virtual object? AddBodiesPrepare(Span<BodyID> bodies) => null;  // By default the broadphase doesn't support this

	/// <summary>
	/// Finalize adding bodies to the broadphase, supply the return value of AddBodiesPrepare in addState.
	/// Please ensure that the bodies array passed to AddBodiesPrepare is unmodified and passed again to this function.
	/// </summary>
	public abstract void AddBodiesFinalize(Span<BodyID> bodies, object? addState);

	/// <summary>
	/// Abort adding bodies to the broadphase, supply the return value of AddBodiesPrepare in addState.
	/// This can be done on a background thread without influencing the broadphase.
	/// Please ensure that the bodies array passed to AddBodiesPrepare is unmodified and passed again to this function.
	/// </summary>
	public virtual void AddBodiesAbort(Span<BodyID> bodies, object? addState) { /* By default nothing needs to be done */ }

	/// <summary>
	/// Remove inNumber bodies in bodies from the broadphase.
	/// bodies may be shuffled around by this function.
	/// </summary>
	public abstract void RemoveBodies(Span<BodyID> bodies);

	/// <summary>
	/// Call whenever the aabb of a body changes (can change order of bodies array)
	/// takeLock should be false if we're between LockModifications/UnlockModifications, in which case care needs to be taken to not call this between UpdatePrepare/UpdateFinalize
	/// </summary>
	public abstract void NotifyBodiesAABBChanged(Span<BodyID> bodies, bool takeLock = true);

	/// <summary>
	/// Call whenever the layer (and optionally the aabb as well) of a body changes (can change order of bodies array)
	/// </summary>
	public abstract void NotifyBodiesLayerChanged(Span<BodyID> bodies);

	/// <summary>
	/// Find all colliding pairs between dynamic bodies
	/// Note that this function is very specifically tailored for the PhysicsSystem.Update function, hence it is not part of the BroadPhaseQuery interface.
	/// One of the assumptions it can make is that no locking is needed during the query as it will only be called during a very particular part of the update.
	/// </summary>
	/// <param name="activeBodies">is a list of bodies for which we need to find colliding pairs (this function can change the order of the activeBodies array). This can be a subset of the set of active bodies in the system.</param>
	/// @param inNumActiveBodies is the size of the activeBodies array.
	/// <param name="speculativeContactDistance">Distance at which speculative contact points will be created.</param>
	/// <param name="objectVsBroadPhaseLayerFilter">is the filter that determines if an object can collide with a broadphase layer.</param>
	/// <param name="objectLayerPairFilter">is the filter that determines if two objects can collide.</param>
	/// <param name="pairCollector">receives callbacks for every body pair found.</param>
	public abstract void FindCollidingPairs(Span<BodyID> activeBodies, float speculativeContactDistance, ObjectVsBroadPhaseLayerFilter objectVsBroadPhaseLayerFilter, ObjectLayerPairFilter objectLayerPairFilter, ref BodyPairCollector pairCollector);

	/// <summary>
	/// Same as BroadPhaseQuery.CastAABox but can be implemented in a way to take no broad phase locks.
	/// </summary>
	public abstract void CastAABoxNoLock(in AABoxCast box, CastShapeBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter);


	/// <summary>
	/// Link to the body manager that manages the bodies in this broadphase
	/// </summary>
	protected BodyManager? BodyManager = null;
}
