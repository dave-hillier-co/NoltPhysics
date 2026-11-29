// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// class JobSystem;
// class StateRecorder;
// class TempAllocator;
// class PhysicsStepListener;
// class SoftBodyContactListener;
// class SimShapeFilter;

/// <summary>
/// The main class for the physics system. It contains all rigid bodies and simulates them.
///
/// The main simulation is performed by the Update() call on multiple threads (if the JobSystem is configured to use them). Please refer to the general architecture overview in the Docs folder for more information.
/// </summary>
public class PhysicsSystem : IDisposable
{
	// Colors used for the jobs of the update (file-local statics of the source .cpp)
	private static readonly Color cColorUpdateBroadPhaseFinalize = Color.sGetDistinctColor(1);
	private static readonly Color cColorUpdateBroadPhasePrepare = Color.sGetDistinctColor(2);
	private static readonly Color cColorFindCollisions = Color.sGetDistinctColor(3);
	private static readonly Color cColorApplyGravity = Color.sGetDistinctColor(4);
	private static readonly Color cColorSetupVelocityConstraints = Color.sGetDistinctColor(5);
	private static readonly Color cColorBuildIslandsFromConstraints = Color.sGetDistinctColor(6);
	private static readonly Color cColorDetermineActiveConstraints = Color.sGetDistinctColor(7);
	private static readonly Color cColorFinalizeIslands = Color.sGetDistinctColor(8);
	private static readonly Color cColorContactRemovedCallbacks = Color.sGetDistinctColor(9);
	private static readonly Color cColorBodySetIslandIndex = Color.sGetDistinctColor(10);
	private static readonly Color cColorStartNextStep = Color.sGetDistinctColor(11);
	private static readonly Color cColorSolveVelocityConstraints = Color.sGetDistinctColor(12);
	private static readonly Color cColorPreIntegrateVelocity = Color.sGetDistinctColor(13);
	private static readonly Color cColorIntegrateVelocity = Color.sGetDistinctColor(14);
	private static readonly Color cColorPostIntegrateVelocity = Color.sGetDistinctColor(15);
	private static readonly Color cColorResolveCCDContacts = Color.sGetDistinctColor(16);
	private static readonly Color cColorSolvePositionConstraints = Color.sGetDistinctColor(17);
	private static readonly Color cColorFindCCDContacts = Color.sGetDistinctColor(18);
	private static readonly Color cColorStepListeners = Color.sGetDistinctColor(19);
	private static readonly Color cColorSoftBodyPrepare = Color.sGetDistinctColor(20);
	private static readonly Color cColorSoftBodyCollide = Color.sGetDistinctColor(21);
	private static readonly Color cColorSoftBodySimulate = Color.sGetDistinctColor(22);
	private static readonly Color cColorSoftBodyFinalize = Color.sGetDistinctColor(23);

	// #define BROAD_PHASE BroadPhaseBruteForce
	// #define BROAD_PHASE BroadPhaseQuadTree (expanded inline at its use)

	/// <summary>
	/// Constructor / Destructor
	/// </summary>
	public PhysicsSystem()
	{
		mContactManager = new ContactConstraintManager(mPhysicsSettings);
#if JPH_ENABLE_ASSERTS
		mConstraintManager = new ConstraintManager(mBodyManager);
#else
		mConstraintManager = new ConstraintManager();
#endif
		mBodyLockInterfaceNoLock = new BodyLockInterfaceNoLock(mBodyManager);
		mBodyLockInterfaceLocking = new BodyLockInterfaceLocking(mBodyManager);
	}

	public void Dispose()
	{
		// Remove broadphase
		// delete mBroadPhase;
		(mBroadPhase as IDisposable)?.Dispose();
	}

	/// <summary>
	/// The maximum value that can be passed to Init for inMaxBodies.
	/// </summary>
	public const uint cMaxBodiesLimit = BodyID.cMaxBodyIndex + 1;

	/// <summary>
	/// The maximum value that can be passed to Init for inMaxBodyPairs.
	/// Note you should really use a lower value, using this value will cost a lot of memory!
	/// On a 32 bit platform, you'll run out of memory way before you reach this limit.
	/// </summary>
	public static readonly uint cMaxBodyPairsLimit = ContactConstraintManager.cMaxBodyPairsLimit;

	/// <summary>
	/// The maximum value that can be passed to Init for inMaxContactConstraints.
	/// Note you should really use a lower value, using this value will cost a lot of memory!
	/// On a 32 bit platform, you'll run out of memory way before you reach this limit.
	/// </summary>
	public static readonly uint cMaxContactConstraintsLimit = ContactConstraintManager.cMaxContactConstraintsLimit;

	/// <summary>
	/// Initialize the system.
	/// @param inMaxBodies Maximum number of bodies to support.
	/// @param inNumBodyMutexes Number of body mutexes to use. Should be a power of 2 in the range [1, 64], use 0 to auto detect.
	/// @param inMaxBodyPairs Maximum amount of body pairs to process (anything else will fall through the world), this number should generally be much higher than the max amount of contact points as there will be lots of bodies close that are not actually touching.
	/// @param inMaxContactConstraints Maximum amount of contact constraints to process (anything else will fall through the world).
	/// @param inBroadPhaseLayerInterface Information on the mapping of object layers to broad phase layers. Since this is a virtual interface, the instance needs to stay alive during the lifetime of the PhysicsSystem.
	/// @param inObjectVsBroadPhaseLayerFilter Filter callback function that is used to determine if an object layer collides with a broad phase layer. Since this is a virtual interface, the instance needs to stay alive during the lifetime of the PhysicsSystem.
	/// @param inObjectLayerPairFilter Filter callback function that is used to determine if two object layers collide. Since this is a virtual interface, the instance needs to stay alive during the lifetime of the PhysicsSystem.
	/// </summary>
	public void Init(uint inMaxBodies, uint inNumBodyMutexes, uint inMaxBodyPairs, uint inMaxContactConstraints, BroadPhaseLayerInterface inBroadPhaseLayerInterface, ObjectVsBroadPhaseLayerFilter inObjectVsBroadPhaseLayerFilter, ObjectLayerPairFilter inObjectLayerPairFilter)
	{
		// Clamp max bodies
		uint max_bodies = (cMaxBodiesLimit < inMaxBodies ? cMaxBodiesLimit : inMaxBodies);
		JPH.Assert(max_bodies == inMaxBodies, "Cannot support this many bodies!");

		mObjectVsBroadPhaseLayerFilter = inObjectVsBroadPhaseLayerFilter;
		mObjectLayerPairFilter = inObjectLayerPairFilter;

		// Initialize body manager
		mBodyManager.Init(max_bodies, inNumBodyMutexes, inBroadPhaseLayerInterface);

		// Create broadphase
		mBroadPhase = new BroadPhaseQuadTree();
		mBroadPhase.Init(mBodyManager, inBroadPhaseLayerInterface);

		// Init contact constraint manager
		mContactManager.Init(inMaxBodyPairs, inMaxContactConstraints);

		// Init islands builder
		mIslandBuilder.Init(max_bodies);

		// Initialize body interface
		mBodyInterfaceLocking.Init(mBodyLockInterfaceLocking, mBodyManager, mBroadPhase);
		mBodyInterfaceNoLock.Init(mBodyLockInterfaceNoLock, mBodyManager, mBroadPhase);

		// Initialize narrow phase query
		mNarrowPhaseQueryLocking.Init(mBodyLockInterfaceLocking, mBroadPhase);
		mNarrowPhaseQueryNoLock.Init(mBodyLockInterfaceNoLock, mBroadPhase);
	}

	/// <summary>
	/// Listener that is notified whenever a body is activated/deactivated
	/// </summary>
	public void SetBodyActivationListener(BodyActivationListener? inListener) { mBodyManager.SetBodyActivationListener(inListener); }
	public BodyActivationListener? GetBodyActivationListener() { return mBodyManager.GetBodyActivationListener(); }

	/// <summary>
	/// Listener that is notified whenever a contact point between two bodies is added/updated/removed.
	/// You can't change contact listener during PhysicsSystem::Update but it can be changed at any other time.
	/// </summary>
	public void SetContactListener(ContactListener? inListener) { mContactManager.SetContactListener(inListener); }
	public ContactListener? GetContactListener() { return mContactManager.GetContactListener(); }

	/// <summary>
	/// Listener that is notified whenever a contact point between a soft body and another body
	/// </summary>
	public void SetSoftBodyContactListener(SoftBodyContactListener? inListener) { mSoftBodyContactListener = inListener; }
	public SoftBodyContactListener? GetSoftBodyContactListener() { return mSoftBodyContactListener; }

	/// <summary>
	/// Set the function that combines the friction of two bodies and returns it
	/// Default method is the geometric mean: sqrt(friction1 * friction2).
	/// </summary>
	public unsafe void SetCombineFriction(delegate*<Body, in SubShapeID, Body, in SubShapeID, float> inCombineFriction) { mContactManager.SetCombineFriction(inCombineFriction); }
	public unsafe delegate*<Body, in SubShapeID, Body, in SubShapeID, float> GetCombineFriction() { return mContactManager.GetCombineFriction(); }

	/// <summary>
	/// Set the function that combines the restitution of two bodies and returns it
	/// Default method is max(restitution1, restitution1)
	/// </summary>
	public unsafe void SetCombineRestitution(delegate*<Body, in SubShapeID, Body, in SubShapeID, float> inCombineRestitution) { mContactManager.SetCombineRestitution(inCombineRestitution); }
	public unsafe delegate*<Body, in SubShapeID, Body, in SubShapeID, float> GetCombineRestitution() { return mContactManager.GetCombineRestitution(); }

	/// <summary>
	/// Set/get the shape filter that will be used during simulation. This can be used to exclude shapes within a body from colliding with each other.
	/// E.g. if you have a high detail and a low detail collision model, you can attach them to the same body in a StaticCompoundShape and use the ShapeFilter
	/// to exclude the high detail collision model when simulating and exclude the low detail collision model when casting rays. Note that in this case
	/// you would need to pass the inverse of inShapeFilter to the CastRay function. Pass a nullptr to disable the shape filter.
	/// The PhysicsSystem does not own the ShapeFilter, make sure it stays alive during the lifetime of the PhysicsSystem.
	/// </summary>
	public void SetSimShapeFilter(SimShapeFilter? inShapeFilter) { mSimShapeFilter = inShapeFilter; }
	public SimShapeFilter? GetSimShapeFilter() { return mSimShapeFilter; }

	/// <summary>
	/// Advanced use only: This function is similar to CollisionDispatch::sCollideShapeVsShape but only used to collide bodies during simulation.
	/// inBody1 The first body to collide.
	/// inBody2 The second body to collide.
	/// inCenterOfMassTransform1 The center of mass transform of the first body (note this will not be the actual world space position of the body, it will be made relative to some position so we can drop down to single precision).
	/// inCenterOfMassTransform2 The center of mass transform of the second body.
	/// ioCollideShapeSettings Settings that control the collision detection. Note that the implementation can freely overwrite the shape settings if needed, the caller provides a temporary that will not be used after the function returns.
	/// ioCollector The collector that will receive the contact points.
	/// inShapeFilter The shape filter that can be used to exclude shapes from colliding with each other.
	/// </summary>
	// using SimCollideBodyVsBody = std::function<void(const Body &inBody1, const Body &inBody2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, CollideShapeSettings &ioCollideShapeSettings, CollideShapeCollector &ioCollector, const ShapeFilter &inShapeFilter)>;
	public delegate void SimCollideBodyVsBody(Body inBody1, Body inBody2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, ref CollideShapeSettings ioCollideShapeSettings, CollideShapeCollector ioCollector, ShapeFilter inShapeFilter);

	/// <summary>
	/// Advanced use only: Set the function that will be used to collide two bodies during simulation.
	/// This function is expected to eventually call CollideShapeCollector::AddHit all contact points between the shapes of body 1 and 2 in their given transforms.
	/// </summary>
	public void SetSimCollideBodyVsBody(SimCollideBodyVsBody inBodyVsBody)
	{
		mSimCollideBodyVsBody = inBodyVsBody;
		mSimCollideBodyVsBodyIsDefault = inBodyVsBody == sDefaultSimCollideBodyVsBody; // Port: see ProcessBodyPair
	}
	public SimCollideBodyVsBody GetSimCollideBodyVsBody() { return mSimCollideBodyVsBody; }

	/// <summary>
	/// Advanced use only: Default function that is used to collide two bodies during simulation.
	/// </summary>
	public static void sDefaultSimCollideBodyVsBody(Body inBody1, Body inBody2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, ref CollideShapeSettings ioCollideShapeSettings, CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
		SubShapeIDCreator part1 = new SubShapeIDCreator(), part2 = new SubShapeIDCreator();

		if (inBody1.GetEnhancedInternalEdgeRemovalWithBody(inBody2))
		{
			// Collide with enhanced internal edge removal
			ioCollideShapeSettings.mActiveEdgeMode = EActiveEdgeMode.CollideWithAll;
			InternalEdgeRemovingCollector.sCollideShapeVsShape(inBody1.GetShape(), inBody2.GetShape(), Vec3.sOne(), Vec3.sOne(), inCenterOfMassTransform1, inCenterOfMassTransform2, part1, part2, ioCollideShapeSettings, ref ioCollector, inShapeFilter
			);
		}
		else
		{
			// Regular collide
			CollisionDispatch.sCollideShapeVsShape(inBody1.GetShape(), inBody2.GetShape(), Vec3.sOne(), Vec3.sOne(), inCenterOfMassTransform1, inCenterOfMassTransform2, part1, part2, ioCollideShapeSettings, ioCollector, inShapeFilter);
		}
	}

	/// <summary>
	/// Control the main constants of the physics simulation
	/// </summary>
	public void SetPhysicsSettings(in PhysicsSettings inSettings) { mPhysicsSettings = inSettings; mContactManager.SetPhysicsSettings(inSettings); }
	public ref readonly PhysicsSettings GetPhysicsSettings() { return ref mPhysicsSettings; }

	/// <summary>
	/// Access to the body interface. This interface allows to to create / remove bodies and to change their properties.
	/// </summary>
	// public const BodyInterface GetBodyInterface() { return mBodyInterfaceLocking; }
	public BodyInterface GetBodyInterface() { return mBodyInterfaceLocking; }

	/// <summary>
	/// Version that does not lock the bodies, use with great care!
	/// </summary>
	// public const BodyInterface GetBodyInterfaceNoLock() { return mBodyInterfaceNoLock; }
	public BodyInterface GetBodyInterfaceNoLock() { return mBodyInterfaceNoLock; }

	/// <summary>
	/// Access to the broadphase interface that allows coarse collision queries
	/// </summary>
	public BroadPhaseQuery GetBroadPhaseQuery() { return mBroadPhase; }

	/// <summary>
	/// Interface that allows fine collision queries against first the broad phase and then the narrow phase.
	/// </summary>
	public NarrowPhaseQuery GetNarrowPhaseQuery() { return mNarrowPhaseQueryLocking; }

	/// <summary>
	/// Version that does not lock the bodies, use with great care!
	/// </summary>
	public NarrowPhaseQuery GetNarrowPhaseQueryNoLock() { return mNarrowPhaseQueryNoLock; }

	/// <summary>
	/// Add constraint to the world
	/// </summary>
	public void AddConstraint(Constraint inConstraint) { mConstraintManager.Add(new Span<Constraint>(ref inConstraint)); }

	/// <summary>
	/// Remove constraint from the world
	/// </summary>
	public void RemoveConstraint(Constraint inConstraint) { mConstraintManager.Remove(new Span<Constraint>(ref inConstraint)); }

	/// <summary>
	/// Batch add constraints.
	/// </summary>
	public void AddConstraints(Span<Constraint> inConstraints) { mConstraintManager.Add(inConstraints); }

	/// <summary>
	/// Batch remove constraints.
	/// </summary>
	public void RemoveConstraints(Span<Constraint> inConstraints) { mConstraintManager.Remove(inConstraints); }

	/// <summary>
	/// Get a list of all constraints
	/// </summary>
	public Constraints GetConstraints() { return mConstraintManager.GetConstraints(); }

	/// <summary>
	/// Optimize the broadphase, needed only if you've added many bodies prior to calling Update() for the first time.
	/// Don't call this every frame as PhysicsSystem::Update spreads out the same work over multiple frames.
	/// If you add many bodies through BodyInterface::AddBodiesPrepare/AddBodiesFinalize and if the bodies in a batch are
	/// in a roughly unoccupied space (e.g. a new level section) then a call to OptimizeBroadPhase is also not needed
	/// as batch adding creates an efficient bounding volume hierarchy.
	/// Don't call this function while bodies are being modified from another thread or use the locking BodyInterface to modify bodies.
	/// </summary>
	public void OptimizeBroadPhase()
	{
		mBroadPhase.Optimize();
	}

	/// <summary>
	/// Adds a new step listener
	/// </summary>
	public void AddStepListener(PhysicsStepListener inListener)
	{
		using var @lock = mStepListenersMutex.EnterScope();

		JPH.Assert(mStepListeners.IndexOf(inListener) == -1);
		mStepListeners.Add(inListener);
	}

	/// <summary>
	/// Removes a step listener
	/// </summary>
	public void RemoveStepListener(PhysicsStepListener inListener)
	{
		using var @lock = mStepListenersMutex.EnterScope();

		// using StepListeners = Array<PhysicsStepListener *>; iterator is an index
		int i = mStepListeners.IndexOf(inListener);
		JPH.Assert(i != -1);
		mStepListeners[i] = mStepListeners[^1];
		mStepListeners.RemoveAt(mStepListeners.Count - 1);
	}

	/// <summary>
	/// Simulate the system.
	/// The world steps for a total of inDeltaTime seconds. This is divided in inCollisionSteps iterations.
	/// Each iteration consists of collision detection followed by an integration step.
	/// This function internally spawns jobs using inJobSystem and waits for them to complete, so no jobs will be running when this function returns.
	/// The temp allocator is used, for example, to store the list of bodies that are in contact, how they form islands together
	/// and data to solve the contacts between bodies. At the end of the Update call, all allocated memory will have been freed.
	/// </summary>
	public unsafe EPhysicsUpdateError Update(float inDeltaTime, int inCollisionSteps, TempAllocator inTempAllocator, JobSystem inJobSystem)
	{
		JPH.Assert(inCollisionSteps > 0);
		JPH.Assert(inDeltaTime >= 0.0f);

		// Sync point for the broadphase. This will allow it to do clean up operations without having any mutexes locked yet.
		mBroadPhase.FrameSync();

		// If there are no active bodies (and no step listener to wake them up) or there's no time delta
		uint32 num_active_rigid_bodies = mBodyManager.GetNumActiveBodies(EBodyType.RigidBody);
		uint32 num_active_soft_bodies = mBodyManager.GetNumActiveBodies(EBodyType.SoftBody);
		if ((num_active_rigid_bodies == 0 && num_active_soft_bodies == 0 && mStepListeners.Count == 0) || inDeltaTime <= 0.0f)
		{
			mBodyManager.LockAllBodies();

			// Update broadphase
			mBroadPhase.LockModifications();
			BroadPhase.UpdateState update_state = mBroadPhase.UpdatePrepare();
			mBroadPhase.UpdateFinalize(update_state);
			mBroadPhase.UnlockModifications();

			// If time has passed, call contact removal callbacks from contacts that existed in the previous update
			if (inDeltaTime > 0.0f)
				mContactManager.FinalizeContactCacheAndCallContactPointRemovedCallbacks(0, 0);

			mBodyManager.UnlockAllBodies();
			return EPhysicsUpdateError.None;
		}


		// Calculate ratio between current and previous frame delta time to scale initial constraint forces.
		// Note that scaling of the impulses works perfectly for a system in equilibrium. When a body is falling on another body, it will receive
		// a large impulse to stop the body. In the next step, a much smaller impulse needs to be applied to counter gravity.
		// This means that warm starting will initially give the body on top a much higher impulse that it needs.
		// If you scale that impulse up because the delta time ratio >> 1 then the body will get such a large velocity that the solver
		// cannot correct it anymore. We therefore clamp the ratio to ensure that the solver can still correct the excess velocity.
		// Note that this will make a stack in equilibrium less stable when there are large delta time differences between steps.
		// See: https://github.com/jrouwe/JoltPhysics/discussions/2129#discussioncomment-18525044
		float step_delta_time = inDeltaTime / inCollisionSteps;
		float warm_start_impulse_ratio = mPreviousStepDeltaTime > 0.0f ? (4.0f < step_delta_time / mPreviousStepDeltaTime ? 4.0f : step_delta_time / mPreviousStepDeltaTime) : 0.0f;
		mPreviousStepDeltaTime = step_delta_time;

		// Create the context used for passing information between jobs
		PhysicsUpdateContext context = new PhysicsUpdateContext(inTempAllocator, mUpdateSteps);
		context.mPhysicsSystem = this;
		context.mJobSystem = inJobSystem;
		context.mBarrier = inJobSystem.CreateBarrier();
		context.mBodyManager = mBodyManager;
		context.mIslandBuilder = mIslandBuilder;
		context.mStepDeltaTime = step_delta_time;
		context.mWarmStartImpulseRatio = warm_start_impulse_ratio;
		context.mSteps.Resize(inCollisionSteps);

		// Allocate space for body pairs
		JPH.Assert(context.mBodyPairs == null);
		context.mBodyPairs = System.Buffers.ArrayPool<BodyPair>.Shared.Rent((int)mPhysicsSettings.mMaxInFlightBodyPairs);

		// Lock all bodies for write so that we can freely touch them
		mStepListenersMutex.Enter();
		mBodyManager.LockAllBodies();
		mBroadPhase.LockModifications();

		// Lock all constraints, this needs to happen before we query the number of constraints below
		mConstraintManager.LockAllConstraints();

		// Get max number of concurrent jobs
		int max_concurrency = context.GetMaxConcurrency();

		// Calculate how many step listener jobs we spawn
		int num_step_listener_jobs = mStepListeners.Count == 0 ? 0 : (1 < (max_concurrency < (int)mStepListeners.Count / mPhysicsSettings.mStepListenersBatchSize / mPhysicsSettings.mStepListenerBatchesPerJob ? max_concurrency : (int)mStepListeners.Count / mPhysicsSettings.mStepListenersBatchSize / mPhysicsSettings.mStepListenerBatchesPerJob) ? (max_concurrency < (int)mStepListeners.Count / mPhysicsSettings.mStepListenersBatchSize / mPhysicsSettings.mStepListenerBatchesPerJob ? max_concurrency : (int)mStepListeners.Count / mPhysicsSettings.mStepListenersBatchSize / mPhysicsSettings.mStepListenerBatchesPerJob) : 1);

		// Number of gravity jobs depends on the amount of active bodies.
		// Launch max 1 job per batch of active bodies
		// Leave 1 thread for update broadphase prepare and 1 for determine active constraints
		int num_apply_gravity_jobs = (1 < (max_concurrency - 2 < ((int)num_active_rigid_bodies + cApplyGravityBatchSize - 1) / cApplyGravityBatchSize ? max_concurrency - 2 : ((int)num_active_rigid_bodies + cApplyGravityBatchSize - 1) / cApplyGravityBatchSize) ? (max_concurrency - 2 < ((int)num_active_rigid_bodies + cApplyGravityBatchSize - 1) / cApplyGravityBatchSize ? max_concurrency - 2 : ((int)num_active_rigid_bodies + cApplyGravityBatchSize - 1) / cApplyGravityBatchSize) : 1);

		// Number of determine active constraints jobs to run depends on number of constraints.
		// Leave 1 thread for update broadphase prepare and 1 for apply gravity
		int num_determine_active_constraints_jobs = (1 < (max_concurrency - 2 < ((int)mConstraintManager.GetNumConstraints() + cDetermineActiveConstraintsBatchSize - 1) / cDetermineActiveConstraintsBatchSize ? max_concurrency - 2 : ((int)mConstraintManager.GetNumConstraints() + cDetermineActiveConstraintsBatchSize - 1) / cDetermineActiveConstraintsBatchSize) ? (max_concurrency - 2 < ((int)mConstraintManager.GetNumConstraints() + cDetermineActiveConstraintsBatchSize - 1) / cDetermineActiveConstraintsBatchSize ? max_concurrency - 2 : ((int)mConstraintManager.GetNumConstraints() + cDetermineActiveConstraintsBatchSize - 1) / cDetermineActiveConstraintsBatchSize) : 1);

		// Number of setup velocity constraints jobs to run depends on number of constraints.
		int num_setup_velocity_constraints_jobs = (1 < (max_concurrency < ((int)mConstraintManager.GetNumConstraints() + cSetupVelocityConstraintsBatchSize - 1) / cSetupVelocityConstraintsBatchSize ? max_concurrency : ((int)mConstraintManager.GetNumConstraints() + cSetupVelocityConstraintsBatchSize - 1) / cSetupVelocityConstraintsBatchSize) ? (max_concurrency < ((int)mConstraintManager.GetNumConstraints() + cSetupVelocityConstraintsBatchSize - 1) / cSetupVelocityConstraintsBatchSize ? max_concurrency : ((int)mConstraintManager.GetNumConstraints() + cSetupVelocityConstraintsBatchSize - 1) / cSetupVelocityConstraintsBatchSize) : 1);

		// Number of find collisions jobs to run depends on number of active bodies.
		// Note that when we have more than 1 thread, we always spawn at least 2 find collisions jobs so that the first job can wait for build islands from constraints
		// (which may activate additional bodies that need to be processed) while the second job can start processing collision work.
		int num_find_collisions_jobs = ((max_concurrency == 1 ? 1 : 2) < (max_concurrency < ((int)num_active_rigid_bodies + cActiveBodiesBatchSize - 1) / cActiveBodiesBatchSize ? max_concurrency : ((int)num_active_rigid_bodies + cActiveBodiesBatchSize - 1) / cActiveBodiesBatchSize) ? (max_concurrency < ((int)num_active_rigid_bodies + cActiveBodiesBatchSize - 1) / cActiveBodiesBatchSize ? max_concurrency : ((int)num_active_rigid_bodies + cActiveBodiesBatchSize - 1) / cActiveBodiesBatchSize) : (max_concurrency == 1 ? 1 : 2));

		// Number of integrate velocity jobs depends on number of active bodies.
		int num_integrate_velocity_jobs = (1 < (max_concurrency < ((int)num_active_rigid_bodies + cIntegrateVelocityBatchSize - 1) / cIntegrateVelocityBatchSize ? max_concurrency : ((int)num_active_rigid_bodies + cIntegrateVelocityBatchSize - 1) / cIntegrateVelocityBatchSize) ? (max_concurrency < ((int)num_active_rigid_bodies + cIntegrateVelocityBatchSize - 1) / cIntegrateVelocityBatchSize ? max_concurrency : ((int)num_active_rigid_bodies + cIntegrateVelocityBatchSize - 1) / cIntegrateVelocityBatchSize) : 1);

		{
			// Iterate over collision steps
			for (int step_idx = 0; step_idx < inCollisionSteps; ++step_idx)
			{
				bool is_first_step = step_idx == 0;
				bool is_last_step = step_idx == inCollisionSteps - 1;

				// The source lambdas capture step by reference. A ref local cannot be captured, so every lambda below binds step again from step_index (mSteps is not resized after this point)
				int step_index = step_idx;
				ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[step_idx];
				step.mContext = context;
				step.mIsFirst = is_first_step;
				step.mIsLast = is_last_step;

				// Create job to do broadphase finalization
				// This job must finish before integrating velocities. Until then the positions will not be updated neither will bodies be added / removed.
				step.mUpdateBroadphaseFinalize = inJobSystem.CreateJob("UpdateBroadPhaseFinalize", cColorUpdateBroadPhaseFinalize, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[step_index];
						// Validate that all find collision jobs have stopped
						JPH.Assert(Volatile.Read(ref step.mActiveFindCollisionJobs) == 0);

						// Finalize the broadphase update
						context.mPhysicsSystem.mBroadPhase.UpdateFinalize(step.mBroadPhaseUpdateState);

						// Signal that it is done
						step.mPreIntegrateVelocity.RemoveDependency();
					}, (uint)(num_find_collisions_jobs + 2)); // depends on: find collisions, broadphase prepare update, finish building jobs

				// The immediate jobs below are only immediate for the first step, the all finished job will kick them for the next step
				int previous_step_dependency_count = is_first_step ? 0 : 1;

				// Start job immediately: Start the prepare broadphase
				// Must be done under body lock protection since the order is body locks then broadphase mutex
				// If this is turned around the RemoveBody call will hang since it locks in that order
				step.mBroadPhasePrepare = inJobSystem.CreateJob("UpdateBroadPhasePrepare", cColorUpdateBroadPhasePrepare, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[step_index];
						// Prepare the broadphase update
						step.mBroadPhaseUpdateState = context.mPhysicsSystem.mBroadPhase.UpdatePrepare();

						// Now the finalize can run (if other dependencies are met too)
						step.mUpdateBroadphaseFinalize.RemoveDependency();
					}, (uint)previous_step_dependency_count);

				// This job will find all collisions
				step.mBodyPairQueues.resize(max_concurrency);
				step.mMaxBodyPairsPerQueue = (uint)(mPhysicsSettings.mMaxInFlightBodyPairs / max_concurrency);
				Volatile.Write(ref step.mActiveFindCollisionJobs, ~(uint32)0 >> (4 * 8 - num_find_collisions_jobs));
				step.mFindCollisions.resize(num_find_collisions_jobs);
				for (int i = 0; i < num_find_collisions_jobs; ++i)
				{
					// Build islands from constraints may activate additional bodies, so the first job will wait for this to finish in order to not miss any active bodies
					int num_dep_build_islands_from_constraints = i == 0 ? 1 : 0;
					int i_value = i; // The source lambda captures i by value
					step.mFindCollisions[i] = inJobSystem.CreateJob("FindCollisions", cColorFindCollisions, () =>
						{
							ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[step_index];
							step.mContext.mPhysicsSystem.JobFindCollisions(ref step, i_value);
						}, (uint)(num_apply_gravity_jobs + num_determine_active_constraints_jobs + 1 + num_dep_build_islands_from_constraints)); // depends on: apply gravity, determine active constraints, finish building jobs, build islands from constraints
				}

				if (is_first_step)
				{
				#if JPH_ENABLE_ASSERTS
					// Don't allow write operations to the active bodies list
					mBodyManager.SetActiveBodiesLocked(true);
				#endif

					// Store the number of active bodies at the start of the step
					step.mNumActiveBodiesAtStepStart = mBodyManager.GetNumActiveBodies(EBodyType.RigidBody);

					// Allocate memory for storing the active constraints
					JPH.Assert(context.mActiveConstraints == null);
					context.mActiveConstraints = System.Buffers.ArrayPool<Constraint>.Shared.Rent((int)mConstraintManager.GetNumConstraints());

					// Prepare contact buffer
					mContactManager.PrepareConstraintBuffer(context);

					// Setup island builder
					mIslandBuilder.PrepareContactConstraints(mContactManager.GetMaxConstraints(), context.mTempAllocator);
				}

				// This job applies gravity to all active bodies
				step.mApplyGravity.resize(num_apply_gravity_jobs);
				inJobSystem.CreateJobs("ApplyGravity", cColorApplyGravity, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[step_index];
						context.mPhysicsSystem.JobApplyGravity(context, ref step);

						JobHandle.sRemoveDependencies(ref step.mFindCollisions);
					},
					step.mApplyGravity.AsSpan(),
					(uint)(num_step_listener_jobs > 0 ? num_step_listener_jobs : previous_step_dependency_count)); // depends on: step listeners (or previous step if no step listeners)

				// This job will setup velocity constraints for non-collision constraints
				step.mSetupVelocityConstraints.resize(num_setup_velocity_constraints_jobs);
				inJobSystem.CreateJobs("SetupVelocityConstraints", cColorSetupVelocityConstraints, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[step_index];
						context.mPhysicsSystem.JobSetupVelocityConstraints(context.mStepDeltaTime, ref step);

						JobHandle.sRemoveDependencies(ref step.mSolveVelocityConstraints);
					},
					step.mSetupVelocityConstraints.AsSpan(),
					(uint)(num_determine_active_constraints_jobs + 1)); // depends on: determine active constraints, finish building jobs

				// This job will build islands from constraints
				step.mBuildIslandsFromConstraints = inJobSystem.CreateJob("BuildIslandsFromConstraints", cColorBuildIslandsFromConstraints, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[step_index];
						context.mPhysicsSystem.JobBuildIslandsFromConstraints(context, ref step);

						step.mFindCollisions[0].RemoveDependency(); // The first collisions job cannot start running until we've finished building islands and activated all bodies
						step.mFinalizeIslands.RemoveDependency();
					}, (uint)(num_determine_active_constraints_jobs + 1)); // depends on: determine active constraints, finish building jobs

				// This job determines active constraints
				step.mDetermineActiveConstraints.resize(num_determine_active_constraints_jobs);
				inJobSystem.CreateJobs("DetermineActiveConstraints", cColorDetermineActiveConstraints, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[step_index];
						context.mPhysicsSystem.JobDetermineActiveConstraints(ref step);

						step.mBuildIslandsFromConstraints.RemoveDependency();

						// Kick these jobs last as they will use up all CPU cores leaving no space for the previous job, we prefer setup velocity constraints to finish first so we kick it first
						JobHandle.sRemoveDependencies(ref step.mSetupVelocityConstraints);
						JobHandle.sRemoveDependencies(ref step.mFindCollisions);
					},
					step.mDetermineActiveConstraints.AsSpan(),
					(uint)(num_step_listener_jobs > 0 ? num_step_listener_jobs : previous_step_dependency_count)); // depends on: step listeners (or previous step if no step listeners)

				// This job calls the step listeners
				step.mStepListeners.resize(num_step_listener_jobs);
				inJobSystem.CreateJobs("StepListeners", cColorStepListeners, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[step_index];
						// Call the step listeners
						context.mPhysicsSystem.JobStepListeners(ref step);

						// Kick apply gravity and determine active constraint jobs
						JobHandle.sRemoveDependencies(ref step.mApplyGravity);
						JobHandle.sRemoveDependencies(ref step.mDetermineActiveConstraints);
					},
					step.mStepListeners.AsSpan(),
					(uint)previous_step_dependency_count);

				// Unblock the previous step
				if (!is_first_step)
					context.mSteps[step_idx - 1].mStartNextStep.RemoveDependency();

				// This job will finalize the simulation islands
				step.mFinalizeIslands = inJobSystem.CreateJob("FinalizeIslands", cColorFinalizeIslands, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[step_index];
						// Validate that all find collision jobs have stopped
						JPH.Assert(Volatile.Read(ref step.mActiveFindCollisionJobs) == 0);

						context.mPhysicsSystem.JobFinalizeIslands(context);

						JobHandle.sRemoveDependencies(ref step.mSolveVelocityConstraints);
						step.mBodySetIslandIndex.RemoveDependency();
					}, (uint)(num_find_collisions_jobs + 2)); // depends on: find collisions, build islands from constraints, finish building jobs

				// Unblock previous job
				// Note: technically we could release find collisions here but we don't want to because that could make them run before 'setup velocity constraints' which means that job won't have a thread left
				step.mBuildIslandsFromConstraints.RemoveDependency();

				// This job will call the contact removed callbacks
				step.mContactRemovedCallbacks = inJobSystem.CreateJob("ContactRemovedCallbacks", cColorContactRemovedCallbacks, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[step_index];
						context.mPhysicsSystem.JobContactRemovedCallbacks(step);

						if (step.mStartNextStep != null && step.mStartNextStep.IsValid())
							step.mStartNextStep.RemoveDependency();
					}, 1); // depends on the find ccd contacts

				// This job will set the island index on each body (only used for debug drawing purposes)
				// It will also delete any bodies that have been destroyed in the last frame
				step.mBodySetIslandIndex = inJobSystem.CreateJob("BodySetIslandIndex", cColorBodySetIslandIndex, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[step_index];
						context.mPhysicsSystem.JobBodySetIslandIndex();

						JobHandle.sRemoveDependencies(ref step.mSolvePositionConstraints);
					}, 2); // depends on: finalize islands, finish building jobs

				// Job to start the next collision step
				if (!is_last_step)
				{
					int next_step_index = step_idx + 1; // The lambda below binds next_step again from this index, as it cannot capture a ref local
					step.mStartNextStep = inJobSystem.CreateJob("StartNextStep", cColorStartNextStep, () =>
						{
							ref PhysicsUpdateContext.Step next_step = ref CollectionsMarshal.AsSpan(context.mSteps)[next_step_index];
						#if DEBUG
							// Validate that the cached bounds are correct
							mBodyManager.ValidateActiveBodyBounds();
						#endif // JPH_DEBUG


							// Store the number of active bodies at the start of the step
							next_step.mNumActiveBodiesAtStepStart = mBodyManager.GetNumActiveBodies(EBodyType.RigidBody);

							// Clear the large island splitter
							TempAllocator temp_allocator = next_step.mContext.mTempAllocator;
							mLargeIslandSplitter.Reset(temp_allocator);

							// Clear the island builder
							mIslandBuilder.ResetIslands(temp_allocator);

							// Setup island builder
							mIslandBuilder.PrepareContactConstraints(mContactManager.GetMaxConstraints(), temp_allocator);

							// Restart the contact manager
							mContactManager.RecycleConstraintBuffer();

							// Kick the jobs of the next step (in the same order as the first step)
							next_step.mBroadPhasePrepare.RemoveDependency();
							if (next_step.mStepListeners.Count == 0)
							{
								// Kick the gravity and active constraints jobs immediately
								JobHandle.sRemoveDependencies(ref next_step.mApplyGravity);
								JobHandle.sRemoveDependencies(ref next_step.mDetermineActiveConstraints);
							}
							else
							{
								// Kick the step listeners job first
								JobHandle.sRemoveDependencies(ref next_step.mStepListeners);
							}
						}, 3); // depends on: update soft bodies, contact removed callbacks, finish building the previous step
				}

				// This job will solve the velocity constraints
				step.mSolveVelocityConstraints.resize(max_concurrency);
				inJobSystem.CreateJobs("SolveVelocityConstraints", cColorSolveVelocityConstraints, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[step_index];
						context.mPhysicsSystem.JobSolveVelocityConstraints(context, ref step);

						step.mPreIntegrateVelocity.RemoveDependency();
					},
					step.mSolveVelocityConstraints.AsSpan(),
					(uint)(num_setup_velocity_constraints_jobs + 2)); // depends on: finalize islands, setup velocity constraints, finish building jobs.

				// We prefer setup velocity constraints to finish first so we kick it first
				JobHandle.sRemoveDependencies(ref step.mSetupVelocityConstraints);
				JobHandle.sRemoveDependencies(ref step.mFindCollisions);

				// Finalize islands is a dependency on find collisions so it can go last
				step.mFinalizeIslands.RemoveDependency();

				// This job will prepare the position update of all active bodies
				step.mPreIntegrateVelocity = inJobSystem.CreateJob("PreIntegrateVelocity", cColorPreIntegrateVelocity, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[step_index];
						context.mPhysicsSystem.JobPreIntegrateVelocity(context, ref step);

						JobHandle.sRemoveDependencies(ref step.mIntegrateVelocity);
					}, (uint)(2 + max_concurrency)); // depends on: broadphase update finalize, solve velocity constraints, finish building jobs.

				// Unblock previous jobs
				step.mUpdateBroadphaseFinalize.RemoveDependency();
				JobHandle.sRemoveDependencies(ref step.mSolveVelocityConstraints);

				// This job will update the positions of all active bodies
				step.mIntegrateVelocity.resize(num_integrate_velocity_jobs);
				inJobSystem.CreateJobs("IntegrateVelocity", cColorIntegrateVelocity, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[step_index];
						context.mPhysicsSystem.JobIntegrateVelocity(context, ref step);

						step.mPostIntegrateVelocity.RemoveDependency();
					},
					step.mIntegrateVelocity.AsSpan(),
					2); // depends on: pre integrate velocity, finish building jobs.

				// Unblock previous job
				step.mPreIntegrateVelocity.RemoveDependency();

				// This job will finish the position update of all active bodies
				step.mPostIntegrateVelocity = inJobSystem.CreateJob("PostIntegrateVelocity", cColorPostIntegrateVelocity, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[step_index];
						context.mPhysicsSystem.JobPostIntegrateVelocity(context, ref step);

						step.mResolveCCDContacts.RemoveDependency();
					}, (uint)(num_integrate_velocity_jobs + 1)); // depends on: integrate velocity, finish building jobs

				// Unblock previous jobs
				JobHandle.sRemoveDependencies(ref step.mIntegrateVelocity);

				// This job will update the positions and velocities for all bodies that need continuous collision detection
				step.mResolveCCDContacts = inJobSystem.CreateJob("ResolveCCDContacts", cColorResolveCCDContacts, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[step_index];
						context.mPhysicsSystem.JobResolveCCDContacts(context, ref step);

						JobHandle.sRemoveDependencies(ref step.mSolvePositionConstraints);
					}, 2); // depends on: integrate velocities, detect ccd contacts (added dynamically), finish building jobs.

				// Unblock previous job
				step.mPostIntegrateVelocity.RemoveDependency();

				// Fixes up drift in positions and updates the broadphase with new body positions
				step.mSolvePositionConstraints.resize(max_concurrency);
				inJobSystem.CreateJobs("SolvePositionConstraints", cColorSolvePositionConstraints, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[step_index];
						context.mPhysicsSystem.JobSolvePositionConstraints(context, ref step);

						// Kick the next step
						if (step.mSoftBodyPrepare != null && step.mSoftBodyPrepare.IsValid())
							step.mSoftBodyPrepare.RemoveDependency();
					},
					step.mSolvePositionConstraints.AsSpan(),
					3); // depends on: resolve ccd contacts, body set island index, finish building jobs.

				// Unblock previous jobs.
				step.mResolveCCDContacts.RemoveDependency();
				step.mBodySetIslandIndex.RemoveDependency();

				// The soft body prepare job will create other jobs if needed
				step.mSoftBodyPrepare = inJobSystem.CreateJob("SoftBodyPrepare", cColorSoftBodyPrepare, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[step_index];
						context.mPhysicsSystem.JobSoftBodyPrepare(context, ref step);
					}, (uint)max_concurrency); // depends on: solve position constraints.

				// Unblock previous jobs
				JobHandle.sRemoveDependencies(ref step.mSolvePositionConstraints);
			}
		}

		// Build the list of jobs to wait for
		JobSystem.Barrier barrier = context.mBarrier;
		{
			// Port: the source's StaticArray<JobHandle, cMaxPhysicsJobs> leaves its storage uninitialised. JobHandle is a class, so the 16 KB local would be zeroed on every
			// call for the GC; a pool-backed list holds the few handles that are used and returns the array cleared, see LocalList
			using var handles = new LocalList<JobHandle>();
			foreach (ref readonly PhysicsUpdateContext.Step step in CollectionsMarshal.AsSpan(context.mSteps))
			{
				if (step.mBroadPhasePrepare != null && step.mBroadPhasePrepare.IsValid())
					handles.Add(step.mBroadPhasePrepare);
				foreach (JobHandle h in step.mStepListeners)
					handles.Add(h);
				foreach (JobHandle h in step.mDetermineActiveConstraints)
					handles.Add(h);
				foreach (JobHandle h in step.mApplyGravity)
					handles.Add(h);
				foreach (JobHandle h in step.mFindCollisions)
					handles.Add(h);
				if (step.mUpdateBroadphaseFinalize != null && step.mUpdateBroadphaseFinalize.IsValid())
					handles.Add(step.mUpdateBroadphaseFinalize);
				foreach (JobHandle h in step.mSetupVelocityConstraints)
					handles.Add(h);
				handles.Add(step.mBuildIslandsFromConstraints);
				handles.Add(step.mFinalizeIslands);
				handles.Add(step.mBodySetIslandIndex);
				foreach (JobHandle h in step.mSolveVelocityConstraints)
					handles.Add(h);
				handles.Add(step.mPreIntegrateVelocity);
				foreach (JobHandle h in step.mIntegrateVelocity)
					handles.Add(h);
				handles.Add(step.mPostIntegrateVelocity);
				handles.Add(step.mResolveCCDContacts);
				foreach (JobHandle h in step.mSolvePositionConstraints)
					handles.Add(h);
				handles.Add(step.mContactRemovedCallbacks);
				if (step.mSoftBodyPrepare != null && step.mSoftBodyPrepare.IsValid())
					handles.Add(step.mSoftBodyPrepare);
				if (step.mStartNextStep != null && step.mStartNextStep.IsValid())
					handles.Add(step.mStartNextStep);
			}
			barrier.AddJobs(handles.AsSpan());
		}

		// Wait until all jobs finish
		// Note we don't just wait for the last job. If we would and another job
		// would be scheduled in between there is the possibility of a deadlock.
		// The other job could try to e.g. add/remove a body which would try to
		// lock a body mutex while this thread has already locked the mutex
		inJobSystem.WaitForJobs(barrier);

		// We're done with the barrier for this update
		inJobSystem.DestroyBarrier(barrier);

#if DEBUG
		// Validate that the cached bounds are correct
		mBodyManager.ValidateActiveBodyBounds();
#endif // JPH_DEBUG


		// Clear the large island splitter
		mLargeIslandSplitter.Reset(inTempAllocator);

		// Clear the island builder
		mIslandBuilder.ResetIslands(inTempAllocator);

		// Clear the contact manager
		mContactManager.FinishConstraintBuffer();

		// Free active constraints
		System.Buffers.ArrayPool<Constraint>.Shared.Return(context.mActiveConstraints);
		context.mActiveConstraints = null;

		// Free body pairs
		System.Buffers.ArrayPool<BodyPair>.Shared.Return(context.mBodyPairs);
		context.mBodyPairs = null;

		// Port: release the steps (and the references they hold) where the source frees the context's step array
		context.mSteps.Clear();

		// Unlock the broadphase
		mBroadPhase.UnlockModifications();

		// Unlock all constraints
		mConstraintManager.UnlockAllConstraints();

#if JPH_ENABLE_ASSERTS
		// Allow write operations to the active bodies list
		mBodyManager.SetActiveBodiesLocked(false);
#endif

		// Unlock all bodies
		mBodyManager.UnlockAllBodies();

		// Unlock step listeners
		mStepListenersMutex.Exit();

		// Return any errors
		EPhysicsUpdateError errors = (EPhysicsUpdateError)Volatile.Read(ref context.mErrors);
		JPH.Assert(errors == EPhysicsUpdateError.None, "An error occurred during the physics update, see EPhysicsUpdateError for more information");
		return errors;
	}

	/// <summary>
	/// Saving state for replay
	/// </summary>
	public void SaveState(StateRecorder inStream, EStateRecorderState inState = EStateRecorderState.All, StateRecorderFilter? inFilter = null)
	{
		inStream.Write(inState);

		if (((uint8)inState & (uint8)EStateRecorderState.Global) != 0)
		{
			inStream.Write(mPreviousStepDeltaTime);
			inStream.Write(mGravity);
		}

		if (((uint8)inState & (uint8)EStateRecorderState.Bodies) != 0)
			mBodyManager.SaveState(inStream, inFilter);

		if (((uint8)inState & (uint8)EStateRecorderState.Contacts) != 0)
			mContactManager.SaveState(inStream, inFilter);

		if (((uint8)inState & (uint8)EStateRecorderState.Constraints) != 0)
			mConstraintManager.SaveState(inStream, inFilter);
	}

	/// <summary>
	/// Restoring state for replay. Returns false if failed.
	/// </summary>
	public bool RestoreState(StateRecorder inStream, StateRecorderFilter? inFilter = null)
	{
		EStateRecorderState state = EStateRecorderState.All; // Set this value for validation. If a partial state is saved, validation will not work anyway.
		inStream.Read(ref state);

		if (((uint8)state & (uint8)EStateRecorderState.Global) != 0)
		{
			inStream.Read(ref mPreviousStepDeltaTime);
			inStream.Read(ref mGravity);
		}

		if (((uint8)state & (uint8)EStateRecorderState.Bodies) != 0)
		{
			if (!mBodyManager.RestoreState(inStream))
				return false;

			// Update bounding boxes for all bodies in the broadphase
			if (inStream.IsLastPart())
			{
				List<BodyID> bodies = new List<BodyID>();
				foreach (Body? b in mBodyManager.GetBodies())
					if (BodyManager.sIsValidBodyPointer(b) && b.IsInBroadPhase())
						bodies.Add(b.GetID());
				if (bodies.Count != 0)
					mBroadPhase.NotifyBodiesAABBChanged(CollectionsMarshal.AsSpan(bodies));
			}
		}

		if (((uint8)state & (uint8)EStateRecorderState.Contacts) != 0)
		{
			if (!mContactManager.RestoreState(inStream, inFilter))
				return false;
		}

		if (((uint8)state & (uint8)EStateRecorderState.Constraints) != 0)
		{
			if (!mConstraintManager.RestoreState(inStream))
				return false;
		}

		return true;
	}

	/// <summary>
	/// Saving state of a single body.
	/// </summary>
	public void SaveBodyState(Body inBody, StateRecorder inStream)
	{
		mBodyManager.SaveBodyState(inBody, inStream);
	}

	/// <summary>
	/// Restoring state of a single body.
	/// </summary>
	public void RestoreBodyState(Body ioBody, StateRecorder inStream)
	{
		mBodyManager.RestoreBodyState(ioBody, inStream);

		BodyID id = ioBody.GetID();
		mBroadPhase.NotifyBodiesAABBChanged(new Span<BodyID>(ref id));
	}

#if JPH_DEBUG_RENDERER
	// Drawing properties
	/// <summary>
	/// Draw debug info for objects that perform continuous collision detection through the linear cast motion quality
	/// </summary>
	public static bool sDrawMotionQualityLinearCast = false;

	/// <summary>
	/// Draw the state of the bodies (debugging purposes)
	/// </summary>
	public void DrawBodies(in BodyManager.DrawSettings inSettings, DebugRenderer inRenderer, BodyDrawFilter? inBodyFilter = null) { mBodyManager.Draw(inSettings, mPhysicsSettings, inRenderer, inBodyFilter); }

	/// <summary>
	/// Draw the constraints only (debugging purposes)
	/// </summary>
	public void DrawConstraints(DebugRenderer inRenderer) { mConstraintManager.DrawConstraints(inRenderer); }

	/// <summary>
	/// Draw the constraint limits only (debugging purposes)
	/// </summary>
	public void DrawConstraintLimits(DebugRenderer inRenderer) { mConstraintManager.DrawConstraintLimits(inRenderer); }

	/// <summary>
	/// Draw the constraint reference frames only (debugging purposes)
	/// </summary>
	public void DrawConstraintReferenceFrame(DebugRenderer inRenderer) { mConstraintManager.DrawConstraintReferenceFrame(inRenderer); }
#endif // JPH_DEBUG_RENDERER

	/// <summary>
	/// Set gravity value
	/// </summary>
	public void SetGravity(Vec3Arg inGravity) { mGravity = inGravity; }
	public Vec3 GetGravity() { return mGravity; }

	/// <summary>
	/// Returns a locking interface that won't actually lock the body. Use with great care!
	/// </summary>
	public BodyLockInterfaceNoLock GetBodyLockInterfaceNoLock() { return mBodyLockInterfaceNoLock; }

	/// <summary>
	/// Returns a locking interface that locks the body so other threads cannot modify it.
	/// </summary>
	public BodyLockInterfaceLocking GetBodyLockInterface() { return mBodyLockInterfaceLocking; }

	/// <summary>
	/// Return the BroadPhaseLayerInterface that this class has been initialized with
	/// </summary>
	public BroadPhaseLayerInterface GetBroadPhaseLayerInterface() { return mBodyManager.GetBroadPhaseLayerInterface(); }

	/// <summary>
	/// Broadphase layer filter that decides if two objects can collide, this was passed to the Init function.
	/// </summary>
	public ObjectVsBroadPhaseLayerFilter GetObjectVsBroadPhaseLayerFilter() { return mObjectVsBroadPhaseLayerFilter; }

	/// <summary>
	/// Object layer filter that decides if two objects can collide, this was passed to the Init function.
	/// </summary>
	public ObjectLayerPairFilter GetObjectLayerPairFilter() { return mObjectLayerPairFilter; }

	/// <summary>
	/// Get an broadphase layer filter that uses the default pair filter and a specified object layer to determine if broadphase layers collide
	/// </summary>
	public DefaultBroadPhaseLayerFilter GetDefaultBroadPhaseLayerFilter(ObjectLayer inLayer) { return new DefaultBroadPhaseLayerFilter(mObjectVsBroadPhaseLayerFilter, inLayer); }

	/// <summary>
	/// Get an object layer filter that uses the default pair filter and a specified layer to determine if layers collide
	/// </summary>
	public DefaultObjectLayerFilter GetDefaultLayerFilter(ObjectLayer inLayer) { return new DefaultObjectLayerFilter(mObjectLayerPairFilter, inLayer); }

	/// <summary>
	/// Gets the current amount of bodies that are in the body manager
	/// </summary>
	public uint GetNumBodies() { return mBodyManager.GetNumBodies(); }

	/// <summary>
	/// Gets the current amount of active bodies that are in the body manager
	/// </summary>
	public uint32 GetNumActiveBodies(EBodyType inType) { return mBodyManager.GetNumActiveBodies(inType); }

	/// <summary>
	/// Get the maximum amount of bodies that this physics system supports
	/// </summary>
	public uint GetMaxBodies() { return mBodyManager.GetMaxBodies(); }

	/// <summary>
	/// Helper struct that counts the number of bodies of each type
	/// </summary>
	// using BodyStats = BodyManager::BodyStats;

	/// <summary>
	/// Get stats about the bodies in the body manager (slow, iterates through all bodies)
	/// </summary>
	public BodyManager.BodyStats GetBodyStats() { return mBodyManager.GetBodyStats(); }

	/// <summary>
	/// Get copy of the list of all bodies under protection of a lock.
	/// @param outBodyIDs On return, this will contain the list of BodyIDs
	/// </summary>
	public void GetBodies(ref BodyIDVector outBodyIDs) { mBodyManager.GetBodyIDs(ref outBodyIDs); }

	/// <summary>
	/// Get copy of the list of active bodies under protection of a lock.
	/// @param inType The type of bodies to get
	/// @param outBodyIDs On return, this will contain the list of BodyIDs
	/// </summary>
	public void GetActiveBodies(EBodyType inType, ref BodyIDVector outBodyIDs) { mBodyManager.GetActiveBodies(inType, ref outBodyIDs); }

	/// <summary>
	/// Get the list of active bodies, use GetNumActiveBodies() to find out how long the list is.
	/// Note: Not thread safe. The active bodies list can change at any moment when other threads are doing work. Use GetActiveBodies() if you need a thread safe version.
	/// </summary>
	public BodyID[] GetActiveBodiesUnsafe(EBodyType inType) { return mBodyManager.GetActiveBodiesUnsafe(inType); }

	/// <summary>
	/// Check if 2 bodies were in contact during the last simulation step. Since contacts are only detected between active bodies, so at least one of the bodies must be active in order for this function to work.
	/// It queries the state at the time of the last PhysicsSystem::Update and will return true if the bodies were in contact, even if one of the bodies was moved / removed afterwards.
	/// This function can be called from any thread when the PhysicsSystem::Update is not running. During PhysicsSystem::Update this function is only valid during contact callbacks:
	/// - During the ContactListener::OnContactAdded callback this function can be used to determine if a different contact pair between the bodies was active in the previous simulation step (function returns true) or if this is the first step that the bodies are touching (function returns false).
	/// - During the ContactListener::OnContactRemoved callback this function can be used to determine if this is the last contact pair between the bodies (function returns false) or if there are other contacts still present (function returns true).
	/// </summary>
	public bool WereBodiesInContact(in BodyID inBody1ID, in BodyID inBody2ID) { return mContactManager.WereBodiesInContact(inBody1ID, inBody2ID); }

	/// <summary>
	/// Get the bounding box of all bodies in the physics system.
	/// Deprecated: Use GetBroadPhaseQuery().GetBounds() instead.
	/// </summary>
	public AABox GetBounds() { return mBroadPhase.GetBounds(); }



	// using CCDBody = PhysicsUpdateContext::Step::CCDBody;

	// Not in the source: the source holds a pointer to a Step. A Step is a struct kind that lives in PhysicsUpdateContext.mSteps and cannot be held by a lambda or a class, so those hold the context and this index and bind the Step again with CollectionsMarshal.AsSpan(context.mSteps)[index]
	private static int sGetStepIndex(PhysicsUpdateContext inContext, ref PhysicsUpdateContext.Step inStep)
	{
		int index = (int)(Unsafe.ByteOffset(ref MemoryMarshal.GetReference(CollectionsMarshal.AsSpan(inContext.mSteps)), ref inStep) / Unsafe.SizeOf<PhysicsUpdateContext.Step>());
		JPH.Assert(index >= 0 && index < inContext.mSteps.Count);
		return index;
	}

	// Various job entry points
	private void JobStepListeners(ref PhysicsUpdateContext.Step ioStep)
	{
#if JPH_ENABLE_ASSERTS
		// Read positions (broadphase updates concurrently so we can't write), read/write velocities
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.ReadWrite, BodyAccess.EAccess.Read);

		// Can activate bodies only (we cache the amount of active bodies at the beginning of the step in mNumActiveBodiesAtStepStart so we cannot deactivate here)
		using var grant_active = new BodyManager.GrantActiveBodiesAccess(true, false);
#endif

		PhysicsStepListenerContext context = new PhysicsStepListenerContext();
		context.mDeltaTime = ioStep.mContext.mStepDeltaTime;
		context.mIsFirstStep = ioStep.mIsFirst;
		context.mIsLastStep = ioStep.mIsLast;
		context.mPhysicsSystem = this;

		uint32 batch_size = (uint32)mPhysicsSettings.mStepListenersBatchSize;
		for (;;)
		{
			// Get the start of a new batch
			uint32 batch = Interlocked.Add(ref ioStep.mStepListenerReadIdx, batch_size) - batch_size;
			if (batch >= (uint32)mStepListeners.Count)
				break;

			// Call the listeners
			for (uint32 i = batch, i_end = (batch + batch_size < (uint32)mStepListeners.Count ? batch + batch_size : (uint32)mStepListeners.Count); i < i_end; ++i)
				mStepListeners[(int)i].OnStep(context);
		}
	}

	private void JobDetermineActiveConstraints(ref PhysicsUpdateContext.Step ioStep)
	{
#if JPH_ENABLE_ASSERTS
		// No body access
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.None, BodyAccess.EAccess.None);
#endif

		uint32 num_constraints = mConstraintManager.GetNumConstraints();
		uint32 num_active_constraints;
		Constraint[] active_constraints = System.Buffers.ArrayPool<Constraint>.Shared.Rent(cDetermineActiveConstraintsBatchSize);
		try
		{
			for (;;)
			{
				// Atomically fetch a batch of constraints
				uint32 constraint_idx = Interlocked.Add(ref ioStep.mDetermineActiveConstraintReadIdx, cDetermineActiveConstraintsBatchSize) - cDetermineActiveConstraintsBatchSize;
				if (constraint_idx >= num_constraints)
					break;

				// Calculate the end of the batch
				uint32 constraint_idx_end = (constraint_idx + cDetermineActiveConstraintsBatchSize < num_constraints ? constraint_idx + cDetermineActiveConstraintsBatchSize : num_constraints);

				// Store the active constraints at the start of the step (bodies get activated during the step which in turn may activate constraints leading to an inconsistent shapshot)
				mConstraintManager.GetActiveConstraints(constraint_idx, constraint_idx_end, active_constraints, out num_active_constraints);

				// Copy the block of active constraints to the global list of active constraints
				if (num_active_constraints > 0)
				{
					uint32 active_constraint_idx = Interlocked.Add(ref ioStep.mNumActiveConstraints, num_active_constraints) - num_active_constraints;
					new Span<Constraint>(active_constraints, 0, (int)num_active_constraints).CopyTo(new Span<Constraint>(ioStep.mContext.mActiveConstraints, (int)active_constraint_idx, (int)num_active_constraints));
				}
			}
		}
		finally
		{
			System.Buffers.ArrayPool<Constraint>.Shared.Return(active_constraints);
		}
	}

	private unsafe void JobApplyGravity(PhysicsUpdateContext ioContext, ref PhysicsUpdateContext.Step ioStep)
	{
#if JPH_ENABLE_ASSERTS
		// We update velocities and need the rotation to do so
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.ReadWrite, BodyAccess.EAccess.Read);
#endif

		// Get list of active bodies that we had at the start of the physics update.
		// Any body that is activated as part of the simulation step does not receive gravity this frame.
		// Note that bodies may be activated during this job but not deactivated, this means that only elements
		// will be added to the array. Since the array is made to not reallocate, this is a safe operation.
		BodyID[] active_bodies = mBodyManager.GetActiveBodiesUnsafe(EBodyType.RigidBody);
		uint32 num_active_bodies_at_step_start = ioStep.mNumActiveBodiesAtStepStart;

		// Fetch delta time once outside the loop
		float delta_time = ioContext.mStepDeltaTime;

		// Update velocities from forces
		for (;;)
		{
			// Atomically fetch a batch of bodies
			uint32 active_body_idx = Interlocked.Add(ref ioStep.mApplyGravityReadIdx, cApplyGravityBatchSize) - cApplyGravityBatchSize;
			if (active_body_idx >= num_active_bodies_at_step_start)
				break;

			// Calculate the end of the batch
			uint32 active_body_idx_end = (active_body_idx + cApplyGravityBatchSize < num_active_bodies_at_step_start ? active_body_idx + cApplyGravityBatchSize : num_active_bodies_at_step_start);

			// Process the batch
			while (active_body_idx < active_body_idx_end)
			{
				Body body = mBodyManager.GetBody(active_bodies[active_body_idx]);
				if (body.IsDynamic())
				{
					MotionProperties mp = body.GetMotionProperties();
					Quat rotation = body.GetRotation();

					if (body.GetApplyGyroscopicForce())
						mp.ApplyGyroscopicForceInternal(rotation, delta_time);

					mp.ApplyForceTorqueAndDragInternal(rotation, mGravity, delta_time);
				}
				active_body_idx++;
			}
		}
	}

	private void JobSetupVelocityConstraints(float inDeltaTime, ref PhysicsUpdateContext.Step ioStep)
	{
#if JPH_ENABLE_ASSERTS
		// We only read positions
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.None, BodyAccess.EAccess.Read);
#endif

		uint32 num_constraints = Volatile.Read(ref ioStep.mNumActiveConstraints);

		for (;;)
		{
			// Atomically fetch a batch of constraints
			uint32 constraint_idx = Interlocked.Add(ref ioStep.mSetupVelocityConstraintsReadIdx, cSetupVelocityConstraintsBatchSize) - cSetupVelocityConstraintsBatchSize;
			if (constraint_idx >= num_constraints)
				break;

			ConstraintManager.sSetupVelocityConstraints(new Span<Constraint>(ioStep.mContext.mActiveConstraints, (int)constraint_idx, (int)((num_constraints - constraint_idx) < (uint32)cSetupVelocityConstraintsBatchSize ? (num_constraints - constraint_idx) : (uint32)cSetupVelocityConstraintsBatchSize)), inDeltaTime);
		}
	}

	private void JobBuildIslandsFromConstraints(PhysicsUpdateContext ioContext, ref PhysicsUpdateContext.Step ioStep)
	{
#if JPH_ENABLE_ASSERTS
		// We read constraints and positions
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.Read, BodyAccess.EAccess.Read);

		// Can only activate bodies
		using var grant_active = new BodyManager.GrantActiveBodiesAccess(true, false);
#endif

		// Prepare the island builder
		mIslandBuilder.PrepareNonContactConstraints(Volatile.Read(ref ioStep.mNumActiveConstraints), ioContext.mTempAllocator);

		// Build the islands
		ConstraintManager.sBuildIslands(new Span<Constraint>(ioStep.mContext.mActiveConstraints, 0, (int)(uint32)Volatile.Read(ref ioStep.mNumActiveConstraints)), ref mIslandBuilder, mBodyManager);
	}


	private static void sFinalizeContactAllocator(ref PhysicsUpdateContext.Step ioStep, ContactConstraintManager.ContactAllocator inAllocator)
	{
		// Atomically accumulate the number of found manifolds and body pairs
		Interlocked.Add(ref ioStep.mNumBodyPairs, inAllocator.mNumBodyPairs);
		Interlocked.Add(ref ioStep.mNumManifolds, inAllocator.mNumManifolds);

		// Combine update errors
		Interlocked.Or(ref ioStep.mContext.mErrors, (uint32)inAllocator.mErrors);
	}

	// Callback when a new body pair is found
	private unsafe class JobFindCollisions_MyBodyPairCallback : BodyPairCollector
	{
		// Constructor
		// The source holds the Step by pointer. A struct kind cannot be referenced from a class field, so the context and the index of the step in its mSteps are held and the step is bound again where it is used
		public JobFindCollisions_MyBodyPairCallback(PhysicsUpdateContext inContext, int inStepIndex, ContactConstraintManager.ContactAllocator ioContactAllocator, int inJobIndex)
		{
			mContext = inContext;
			mStepIndex = inStepIndex;
			mContactAllocator = ioContactAllocator;
			mJobIndex = inJobIndex;
			// Port: the source reads these through mStep and mStep->mContext on every hit, where the port would follow list, array and context references each time. They do not change while the job runs (the body pairs array is allocated before the jobs start)
			mSteps = inContext.mSteps;
			mPhysicsSystem = inContext.mPhysicsSystem;
			mBodyPairs = inContext.mBodyPairs!;
			mMaxBodyPairsPerQueue = CollectionsMarshal.AsSpan(inContext.mSteps)[inStepIndex].mMaxBodyPairsPerQueue;
		}

		// Callback function when a body pair is found
		public override void AddHit(in BodyPair inPair)
		{
			ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(mSteps)[mStepIndex];

			// Check if we have space in our write queue
			ref PhysicsUpdateContext.BodyPairQueue queue = ref step.mBodyPairQueues.AsSpan()[mJobIndex];
			uint32 max_body_pairs_per_queue = mMaxBodyPairsPerQueue;
			uint32 write_idx = Volatile.Read(ref queue.mWriteIdx);
			uint32 body_pairs_in_queue = write_idx - Volatile.Read(ref queue.mReadIdx);
			if (body_pairs_in_queue >= max_body_pairs_per_queue)
			{
				// Buffer full, process the pair now
				mPhysicsSystem.ProcessBodyPair(mContactAllocator, inPair, mPairState);
			}
			else
			{
				// Store the pair in our own queue
				mBodyPairs[mJobIndex * max_body_pairs_per_queue + write_idx % max_body_pairs_per_queue] = inPair;
				Interlocked.Add(ref queue.mWriteIdx, 1);
			}
		}

		private PhysicsUpdateContext mContext;
		private List<PhysicsUpdateContext.Step> mSteps;
		private PhysicsSystem mPhysicsSystem;
		private BodyPair[] mBodyPairs;
		private uint32 mMaxBodyPairsPerQueue;
		private int mStepIndex;
		private ContactConstraintManager.ContactAllocator mContactAllocator;
		private int mJobIndex;
		// Perf: reusable per body pair objects of this job, see ProcessBodyPair_State
		private readonly ProcessBodyPair_State mPairState = new ProcessBodyPair_State();
	}

	// Disable TSAN for this function. It detects a benign race condition on mBodyPairs.
	// mBodyPairs is a ring buffer per job: the owning job writes a pair and then does mWriteIdx++, other jobs check mWriteIdx before reading a pair.
	// A reader copies a pair out of the buffer and only then claims it through a compare exchange on mReadIdx. If another job claimed the pair first,
	// the owning job can already have reused that slot (the buffer wrapped around) while the reader was copying, so the copy can be torn.
	// In that case the compare exchange fails and the copy is discarded, so the race is harmless.
	private unsafe void JobFindCollisions(ref PhysicsUpdateContext.Step ioStep, int inJobIndex)
	{
#if JPH_ENABLE_ASSERTS
		// We read positions and read velocities (for elastic collisions)
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.Read, BodyAccess.EAccess.Read);

		// Can only activate bodies
		using var grant_active = new BodyManager.GrantActiveBodiesAccess(true, false);
#endif

		// Allocation context for allocating new contact points
		ContactConstraintManager.ContactAllocator contact_allocator = mContactManager.GetContactAllocator();
		BodyPairCollector? add_pair = null;
		// Perf: reusable per body pair objects of this job, see ProcessBodyPair_State
		ProcessBodyPair_State pair_state = new ProcessBodyPair_State();

		// Determine initial queue to read pairs from if no broadphase work can be done
		// (always start looking at results from the next job)
		int read_queue_idx = (inJobIndex + 1) % ioStep.mBodyPairQueues.Count;

		// Allocate space to temporarily store a batch of active bodies
		Span<BodyID> active_bodies = stackalloc BodyID[cActiveBodiesBatchSize];

		for (;;)
		{
			// Check if there are active bodies to be processed
			uint32 active_bodies_read_idx = Volatile.Read(ref ioStep.mActiveBodyReadIdx);
			uint32 num_active_bodies = mBodyManager.GetNumActiveBodies(EBodyType.RigidBody);
			if (active_bodies_read_idx < num_active_bodies)
			{
				// Take a batch of active bodies
				uint32 active_bodies_read_idx_end = (active_bodies_read_idx + cActiveBodiesBatchSize < num_active_bodies ? active_bodies_read_idx + cActiveBodiesBatchSize : num_active_bodies);
				if (PortAtomic.CompareExchange(ref ioStep.mActiveBodyReadIdx, ref active_bodies_read_idx, active_bodies_read_idx_end))
				{
					// Port: the source constructs this callback on the stack for every batch; its arguments do not change within the job, so one object serves all batches of this job
					add_pair ??= new JobFindCollisions_MyBodyPairCallback(ioStep.mContext, sGetStepIndex(ioStep.mContext, ref ioStep), contact_allocator, inJobIndex);

					// Copy active bodies to temporary array, broadphase will reorder them
					uint32 batch_size = active_bodies_read_idx_end - active_bodies_read_idx;
					new ReadOnlySpan<BodyID>(mBodyManager.GetActiveBodiesUnsafe(EBodyType.RigidBody), (int)active_bodies_read_idx, (int)batch_size).CopyTo(active_bodies);

					// Find pairs in the broadphase
					mBroadPhase.FindCollidingPairs(active_bodies.Slice(0, (int)batch_size), mPhysicsSettings.mSpeculativeContactDistance, mObjectVsBroadPhaseLayerFilter, mObjectLayerPairFilter, ref add_pair);

					// Check if we have enough pairs in the buffer to start a new job
					ref readonly PhysicsUpdateContext.BodyPairQueue queue = ref ioStep.mBodyPairQueues.AsSpan()[inJobIndex];
					uint32 body_pairs_in_queue = Volatile.Read(ref Unsafe.AsRef(in queue.mWriteIdx)) - Volatile.Read(ref Unsafe.AsRef(in queue.mReadIdx));
					if (body_pairs_in_queue >= cNarrowPhaseBatchSize)
						TrySpawnJobFindCollisions(ref ioStep);
				}
			}
			else
			{
				// Lockless loop to get the next body pair from the pairs buffer
				PhysicsUpdateContext context = ioStep.mContext;
				int first_read_queue_idx = read_queue_idx;
				for (;;)
				{
					ref PhysicsUpdateContext.BodyPairQueue queue = ref ioStep.mBodyPairQueues.AsSpan()[read_queue_idx];

					// Get the next pair to process
					uint32 pair_idx = Volatile.Read(ref queue.mReadIdx);

					// If the pair hasn't been written yet
					if (pair_idx >= Volatile.Read(ref queue.mWriteIdx))
					{
						// Go to the next queue
						read_queue_idx = (read_queue_idx + 1) % ioStep.mBodyPairQueues.Count;

						// If we're back at the first queue, we've looked at all of them and found nothing
						if (read_queue_idx == first_read_queue_idx)
						{
							// Collect information from the contact allocator and accumulate it in the step.
							sFinalizeContactAllocator(ref ioStep, contact_allocator);

							// Mark this job as inactive
							Interlocked.And(ref ioStep.mActiveFindCollisionJobs, ~(uint32)(1 << inJobIndex));

							// Trigger the next jobs
							ioStep.mUpdateBroadphaseFinalize.RemoveDependency();
							ioStep.mFinalizeIslands.RemoveDependency();
							return;
						}

						// Try again reading from the next queue
						continue;
					}

					// Copy the body pair out of the buffer
					BodyPair bp = context.mBodyPairs[read_queue_idx * ioStep.mMaxBodyPairsPerQueue + pair_idx % ioStep.mMaxBodyPairsPerQueue];

					// Mark this pair as taken
					if (PortAtomic.CompareExchange(ref queue.mReadIdx, ref pair_idx, pair_idx + 1))
					{
						// Process the actual body pair
						ProcessBodyPair(contact_allocator, bp, pair_state);
						break;
					}
				}
			}
		}
	}

	private unsafe void JobFinalizeIslands(PhysicsUpdateContext ioContext)
	{
#if JPH_ENABLE_ASSERTS
		// We only touch island data
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.None, BodyAccess.EAccess.None);
#endif

		// Finish collecting the islands, at this point the active body list doesn't change so it's safe to access
		mIslandBuilder.Finalize(new ReadOnlySpan<BodyID>(mBodyManager.GetActiveBodiesUnsafe(EBodyType.RigidBody), 0, (int)mBodyManager.GetNumActiveBodies(EBodyType.RigidBody)), mContactManager.GetNumConstraints(), ioContext.mTempAllocator);

		// Prepare the large island splitter
		if (mPhysicsSettings.mUseLargeIslandSplitter)
			mLargeIslandSplitter.Prepare(mIslandBuilder, mBodyManager.GetNumActiveBodies(EBodyType.RigidBody), ioContext.mTempAllocator);
	}

	private unsafe void JobBodySetIslandIndex()
	{
#if JPH_ENABLE_ASSERTS
		// We only touch island data
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.None, BodyAccess.EAccess.None);
#endif

		// Loop through the result and tag all bodies with an island index
		for (uint32 island_idx = 0, n = mIslandBuilder.GetNumIslands(); island_idx < n; ++island_idx)
		{
			BodyID* body_start, body_end;
			mIslandBuilder.GetBodiesInIsland(island_idx, out body_start, out body_end);
			for (BodyID* body = body_start; body < body_end; ++body)
				mBodyManager.GetBody(*body).GetMotionProperties().SetIslandIndexInternal(island_idx);
		}
	}

	// ConstraintManager::sWarmStartVelocityConstraints / ContactConstraintManager::WarmStartVelocityConstraints is instantiated in the cpp file

	private unsafe void JobSolveVelocityConstraints(PhysicsUpdateContext ioContext, ref PhysicsUpdateContext.Step ioStep)
	{
#if JPH_ENABLE_ASSERTS
		// We update velocities and need to read positions to do so
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.ReadWrite, BodyAccess.EAccess.Read);
#endif

		float delta_time = ioContext.mStepDeltaTime;
		Constraint[] active_constraints = ioContext.mActiveConstraints;

		// Only the first step to correct for the delta time difference in the previous update
		float warm_start_impulse_ratio = mPhysicsSettings.mConstraintWarmStart ? (ioStep.mIsFirst ? ioContext.mWarmStartImpulseRatio : 1.0f) : 0.0f;

		bool check_islands = true, check_split_islands = mPhysicsSettings.mUseLargeIslandSplitter;
		for (;;)
		{
			// First try to get work from large islands
			if (check_split_islands)
			{
				bool first_iteration;
				uint split_island_index;
				uint32* constraints_begin, constraints_end, contacts_begin, contacts_end;
				switch (mLargeIslandSplitter.FetchNextBatch(out split_island_index, out constraints_begin, out constraints_end, out contacts_begin, out contacts_end, out first_iteration))
				{
				case LargeIslandSplitter.EStatus.BatchRetrieved:
					{
						// The callees of the island builder and the contact manager take the begin/end pair as a span
						Span<uint32> constraints = new Span<uint32>(constraints_begin, (int)(constraints_end - constraints_begin));
						Span<uint32> contacts = new Span<uint32>(contacts_begin, (int)(contacts_end - contacts_begin));

						if (first_iteration)
						{
							// Iteration 0 is used to warm start the batch (we added 1 to the number of iterations in LargeIslandSplitter::SplitIsland)
							DummyCalculateSolverSteps dummy = new DummyCalculateSolverSteps();
							ConstraintManager.sWarmStartVelocityConstraints(active_constraints, constraints, warm_start_impulse_ratio, ref dummy);
							mContactManager.WarmStartVelocityConstraints(contacts, warm_start_impulse_ratio, ref dummy);
						}
						else
						{
							// Solve velocity constraints
							ConstraintManager.sSolveVelocityConstraints(active_constraints, constraints, delta_time);
							mContactManager.SolveVelocityConstraints(contacts);
						}

						// Mark the batch as processed
						bool last_iteration, final_batch;
						mLargeIslandSplitter.MarkBatchProcessed(split_island_index, constraints_begin, constraints_end, contacts_begin, contacts_end, out last_iteration, out final_batch);

						// Save back the lambdas in the contact cache for the warm start of the next physics update
						if (last_iteration)
							mContactManager.StoreAppliedImpulses(contacts);


						// We processed work, loop again
						continue;
					}

				case LargeIslandSplitter.EStatus.WaitingForBatch:
					break;

				case LargeIslandSplitter.EStatus.AllBatchesDone:
					check_split_islands = false;
					break;
				}
			}

			// If that didn't succeed try to process an island
			if (check_islands)
			{
				// Next island
				uint32 island_idx = Interlocked.Add(ref ioStep.mSolveVelocityConstraintsNextIsland, 1) - 1;
				if (island_idx >= mIslandBuilder.GetNumIslands())
				{
					// We processed all islands, stop checking islands
					check_islands = false;
					continue;
				}

				// Get iterators for this island
				uint32* constraints_begin, constraints_end, contacts_begin, contacts_end;
				bool has_constraints = mIslandBuilder.GetConstraintsInIsland(island_idx, out constraints_begin, out constraints_end);
				bool has_contacts = mIslandBuilder.GetContactsInIsland(island_idx, out contacts_begin, out contacts_end);

				// If we don't have any contacts or constraints, we know that none of the following islands have any contacts or constraints
				// (because they're sorted by most constraints first). This means we're done.
				if (!has_contacts && !has_constraints)
				{
				#if JPH_ENABLE_ASSERTS
					// Validate our assumption that the next islands don't have any constraints or contacts
					for (; island_idx < mIslandBuilder.GetNumIslands(); ++island_idx)
					{
						JPH.Assert(!mIslandBuilder.GetConstraintsInIsland(island_idx, out constraints_begin, out constraints_end));
						JPH.Assert(!mIslandBuilder.GetContactsInIsland(island_idx, out contacts_begin, out contacts_end));
					}
				#endif // JPH_ENABLE_ASSERTS

					check_islands = false;
					continue;
				}


				// The callees of the island builder and the contact manager take the begin/end pair as a span
				Span<uint32> constraints = new Span<uint32>(constraints_begin, (int)(constraints_end - constraints_begin));
				Span<uint32> contacts = new Span<uint32>(contacts_begin, (int)(contacts_end - contacts_begin));

				// Convert indices to offsets so that we lose one indirection in the solver. We couldn't do this earlier as we need constraint indices to build islands.
				mContactManager.ConstraintIdxToConstraintOffset(contacts);

				// Sort constraints to give a deterministic simulation
				ConstraintManager.sSortConstraints(active_constraints, constraints);

				// Sort contacts to give a deterministic simulation
				mContactManager.SortContacts(contacts);

				// Split up large islands
				CalculateSolverSteps steps_calculator = new CalculateSolverSteps(mPhysicsSettings);
				if (!mPhysicsSettings.mUseLargeIslandSplitter
					|| !mLargeIslandSplitter.SplitIsland(island_idx, mIslandBuilder, mBodyManager, mContactManager, active_constraints, ref steps_calculator))
				{

					// We didn't create a split, just run the solver now for this entire island. Begin by warm starting.
					ConstraintManager.sWarmStartVelocityConstraints(active_constraints, constraints, warm_start_impulse_ratio, ref steps_calculator);
					mContactManager.WarmStartVelocityConstraints(contacts, warm_start_impulse_ratio, ref steps_calculator);
					steps_calculator.Finalize();

					// Store the number of position steps for later
					mIslandBuilder.SetNumPositionSteps(island_idx, steps_calculator.GetNumPositionSteps());

					// Solve velocity constraints
					for (uint velocity_step = 0; velocity_step < steps_calculator.GetNumVelocitySteps(); ++velocity_step)
					{
						bool applied_impulse = ConstraintManager.sSolveVelocityConstraints(active_constraints, constraints, delta_time);
						applied_impulse |= mContactManager.SolveVelocityConstraints(contacts);
						if (!applied_impulse)
							break;
					}

					// Save back the lambdas in the contact cache for the warm start of the next physics update
					mContactManager.StoreAppliedImpulses(contacts);
				}

			}
			else if (check_split_islands)
			{
				// If there are split islands, but we didn't do any work, give up a time slice
				Thread.Yield();
			}
			else
			{
				// No more work
				break;
			}
		}
	}

	private unsafe void JobPreIntegrateVelocity(PhysicsUpdateContext ioContext, ref PhysicsUpdateContext.Step ioStep)
	{
		// Reserve enough space for all bodies that may need a cast
		TempAllocator temp_allocator = ioContext.mTempAllocator;
		JPH.Assert(ioStep.mCCDBodies == null);
		ioStep.mCCDBodiesCapacity = mBodyManager.GetNumActiveCCDBodies();
		// Port: the source takes this from the temp allocator. A pinned array lives on the pinned object heap and every allocation of one
		// drives garbage collections, so the array of the previous step is kept and reused when it is large enough (contents are uninitialised in the source too)
		PhysicsUpdateContext.Step.CCDBody[]? ccd_bodies = Interlocked.Exchange(ref mCCDBodiesCache, null);
		if (ccd_bodies == null || ccd_bodies.Length < (int)ioStep.mCCDBodiesCapacity)
			ccd_bodies = GC.AllocateUninitializedArray<PhysicsUpdateContext.Step.CCDBody>((int)ioStep.mCCDBodiesCapacity, pinned: true);
		ioStep.mCCDBodies = ccd_bodies;

		// Initialize the mapping table between active body and CCD body
		JPH.Assert(ioStep.mActiveBodyToCCDBody == null);
		ioStep.mNumActiveBodyToCCDBody = mBodyManager.GetNumActiveBodies(EBodyType.RigidBody);
		ioStep.mActiveBodyToCCDBody = System.Buffers.ArrayPool<int>.Shared.Rent((int)ioStep.mNumActiveBodyToCCDBody);

		// Prepare the split island builder for solving the position constraints
		mLargeIslandSplitter.PrepareForSolvePositions();
	}

	private unsafe void JobIntegrateVelocity(PhysicsUpdateContext ioContext, ref PhysicsUpdateContext.Step ioStep)
	{
#if JPH_ENABLE_ASSERTS
		// We update positions and need velocity to do so, we also clamp velocities so need to write to them
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.ReadWrite, BodyAccess.EAccess.ReadWrite);
#endif

		float delta_time = ioContext.mStepDeltaTime;
		BodyID[] active_bodies = mBodyManager.GetActiveBodiesUnsafe(EBodyType.RigidBody);
		uint32 num_active_bodies = mBodyManager.GetNumActiveBodies(EBodyType.RigidBody);

		for (;;)
		{
			// Atomically fetch a batch of bodies
			uint32 active_body_idx = Interlocked.Add(ref ioStep.mIntegrateVelocityReadIdx, cIntegrateVelocityBatchSize) - cIntegrateVelocityBatchSize;
			if (active_body_idx >= num_active_bodies)
				break;

			// Calculate the end of the batch
			uint32 active_body_idx_end = (active_body_idx + cIntegrateVelocityBatchSize < num_active_bodies ? active_body_idx + cIntegrateVelocityBatchSize : num_active_bodies);

			// Process the batch
			while (active_body_idx < active_body_idx_end)
			{
				// Update the positions using an Symplectic Euler step (which integrates using the updated velocity v1' rather
				// than the original velocity v1):
				// x1' = x1 + h * v1'
				// At this point the active bodies list does not change, so it is safe to access the array.
				BodyID body_id = active_bodies[active_body_idx];
				Body body = mBodyManager.GetBody(body_id);
				MotionProperties mp = body.GetMotionProperties();

				// Clamp velocities (not for kinematic bodies)
				if (body.IsDynamic())
				{
					mp.ClampLinearVelocity();
					mp.ClampAngularVelocity();
				}

				// Update the rotation of the body according to the angular velocity
				// For motion type discrete we need to do this anyway, for motion type linear cast we have multiple choices
				// 1. Rotate the body first and then sweep
				// 2. First sweep and then rotate the body at the end
				// 3. Pick some in between rotation (e.g. half way), then sweep and finally rotate the remainder
				// (1) has some clear advantages as when a long thin body hits a surface away from the center of mass, this will result in a large angular velocity and a limited reduction in linear velocity.
				// When simulation the rotation first before doing the translation, the body will be able to rotate away from the contact point allowing the center of mass to approach the surface. When using
				// approach (2) in this case what will happen is that we will immediately detect the same collision again (the body has not rotated and the body was already colliding at the end of the previous
				// time step) resulting in a lot of stolen time and the body appearing to be frozen in an unnatural pose (like it is glued at an angle to the surface). (2) obviously has some negative side effects
				// too as simulating the rotation first may cause it to tunnel through a small object that the linear cast might have otherwise detected. In any case a linear cast is not good for detecting
				// tunneling due to angular rotation, so we don't care about that too much (you'd need a full cast to take angular effects into account).
				body.AddRotationStep(body.GetAngularVelocity() * delta_time);

				// Get delta position
				Vec3 delta_pos = body.GetLinearVelocity() * delta_time;

				// If the position should be updated (or if it is delayed because of CCD)
				bool update_position = true;

				switch (mp.GetMotionQuality())
				{
				case EMotionQuality.Discrete:
					// No additional collision checking to be done
					break;

				case EMotionQuality.LinearCast:
					if (body.IsDynamic() // Kinematic bodies cannot be stopped
						&& !body.IsSensor()) // We don't support CCD sensors
					{
						// Determine inner radius (the smallest sphere that fits into the shape)
						float inner_radius = body.GetShape().GetInnerRadius();
						JPH.Assert(inner_radius > 0.0f, "The shape has no inner radius, this makes the shape unsuitable for the linear cast motion quality as we cannot move it without risking tunneling.");

						// Measure translation in this step and check if it above the threshold to perform a linear cast
						float linear_cast_threshold_sq = Square(mPhysicsSettings.mLinearCastThreshold * inner_radius);
						if (delta_pos.LengthSq() > linear_cast_threshold_sq)
						{
							// This body needs a cast
							uint32 ccd_body_idx = Interlocked.Add(ref ioStep.mNumCCDBodies, 1) - 1;
							JPH.Assert(active_body_idx < ioStep.mNumActiveBodyToCCDBody);
							ioStep.mActiveBodyToCCDBody[active_body_idx] = (int)ccd_body_idx;
							ioStep.mCCDBodies[ccd_body_idx] = new PhysicsUpdateContext.Step.CCDBody(body_id, delta_pos, linear_cast_threshold_sq, (mPhysicsSettings.mLinearCastMaxPenetration * inner_radius < mPhysicsSettings.mPenetrationSlop ? mPhysicsSettings.mLinearCastMaxPenetration * inner_radius : mPhysicsSettings.mPenetrationSlop));

							update_position = false;
						}
					}
					break;
				}

				if (update_position)
				{
					// Move the body now
					body.AddPositionStep(delta_pos);

					// We did not create a CCD body
					ioStep.mActiveBodyToCCDBody[active_body_idx] = -1;
				}

				active_body_idx++;
			}
		}
	}

	private void JobPostIntegrateVelocity(PhysicsUpdateContext ioContext, ref PhysicsUpdateContext.Step ioStep)
	{
		// Validate that our reservations were correct
		JPH.Assert(Volatile.Read(ref ioStep.mNumCCDBodies) <= mBodyManager.GetNumActiveCCDBodies());

		if (Volatile.Read(ref ioStep.mNumCCDBodies) == 0)
		{
			// No continuous collision detection jobs -> kick the next job ourselves
			ioStep.mContactRemovedCallbacks.RemoveDependency();
		}
		else
		{
			// Run the continuous collision detection jobs
			int num_continuous_collision_jobs = (ioContext.GetMaxConcurrency() < (int)(Volatile.Read(ref ioStep.mNumCCDBodies) + cNumCCDBodiesPerJob - 1) / cNumCCDBodiesPerJob ? ioContext.GetMaxConcurrency() : (int)(Volatile.Read(ref ioStep.mNumCCDBodies) + cNumCCDBodiesPerJob - 1) / cNumCCDBodiesPerJob);
			ioStep.mResolveCCDContacts.AddDependency(num_continuous_collision_jobs);
			ioStep.mContactRemovedCallbacks.AddDependency(num_continuous_collision_jobs - 1); // Already had 1 dependency
			// ioStep is a ref parameter and cannot be captured by the lambda below, so the lambda binds it again from its index in the context
			int step_index = sGetStepIndex(ioContext, ref ioStep);
			for (int i = 0; i < num_continuous_collision_jobs; ++i)
			{
				JobHandle job = ioContext.mJobSystem.CreateJob("FindCCDContacts", cColorFindCCDContacts, () =>
				{
					ref PhysicsUpdateContext.Step ioStep = ref CollectionsMarshal.AsSpan(ioContext.mSteps)[step_index];
					ioContext.mPhysicsSystem.JobFindCCDContacts(ioContext, ref ioStep);

					ioStep.mResolveCCDContacts.RemoveDependency();
					ioStep.mContactRemovedCallbacks.RemoveDependency();
				});
				ioContext.mBarrier.AddJob(job);
			}
		}
	}

	// Helper function to calculate the motion of a body during this CCD step
	private static Vec3 sCalculateBodyMotion(Body inBody, float inDeltaTime)
	{
		// If the body is linear casting, the body has not yet moved so we need to calculate its motion
		if (inBody.IsDynamic() && inBody.GetMotionProperties().GetMotionQuality() == EMotionQuality.LinearCast)
			return inDeltaTime * inBody.GetLinearVelocity();

		// Body has already moved, so we don't need to correct for anything
		return Vec3.sZero();
	}

	// Helper function that finds the CCD body corresponding to a body (if it exists)
	private static unsafe PhysicsUpdateContext.Step.CCDBody* sGetCCDBody(Body inBody, ref PhysicsUpdateContext.Step inStep)
	{
		// Only rigid bodies can have a CCD body
		if (!inBody.IsRigidBody())
			return null;

		// If the body has no motion properties it cannot have a CCD body
		MotionProperties? motion_properties = inBody.GetMotionPropertiesUnchecked();
		if (motion_properties == null)
			return null;

		// If it is not active it cannot have a CCD body
		uint32 active_index = motion_properties.GetIndexInActiveBodiesInternal();
		if (active_index == Body.cInactiveIndex)
			return null;

		// If it was activated after the CCD bodies were collected (a sleeping body hit by a CCD body, activated in batches in JobResolveCCDContacts) it cannot have a CCD body
		if (active_index >= inStep.mNumActiveBodyToCCDBody)
			return null;

		// Check if the active body has a corresponding CCD body
		int ccd_index = inStep.mActiveBodyToCCDBody[active_index];
		if (ccd_index < 0)
			return null;

		PhysicsUpdateContext.Step.CCDBody* ccd_body = (PhysicsUpdateContext.Step.CCDBody*)Unsafe.AsPointer(ref inStep.mCCDBodies[ccd_index]);
		JPH.Assert(ccd_body->mBodyID1 == inBody.GetID(), "We found the wrong CCD body!");
		return ccd_body;
	}

	// Create a collector that will find the maximum distance allowed to travel while not penetrating more than 'max penetration'
	private unsafe class JobFindCCDContacts_CCDNarrowPhaseCollector : CastShapeCollector
	{
		public JobFindCCDContacts_CCDNarrowPhaseCollector(BodyManager inBodyManager, ContactConstraintManager inContactConstraintManager, SoftBodyContactListener? inSoftBodyContactListener, PhysicsUpdateContext.Step.CCDBody* inCCDBody, ShapeCastResult* inResult, float inDeltaTime)
		{
			mBodyManager = inBodyManager;
			mContactConstraintManager = inContactConstraintManager;
			mSoftBodyContactListener = inSoftBodyContactListener;
			mCCDBody = inCCDBody;
			mResult = inResult;
			mDeltaTime = inDeltaTime;
		}

		// Perf: the source constructs the collector on the stack per CCD body; here it is a class, so the job keeps one and puts it into the state the constructor gives for the next body
		public void Reinitialize(PhysicsUpdateContext.Step.CCDBody* inCCDBody)
		{
			Reset();
			mValidateBodyPair = true;
			mRejectAll = false;
			mCCDBody = inCCDBody;
		}

		public override void AddHit(in ShapeCastResult inResult)
		{
			// Check if this is a possible earlier hit than the one before
			float fraction = inResult.mFraction;
			if (fraction < mCCDBody->mFractionPlusSlop)
			{
				// Normalize normal
				Vec3 normal = inResult.mPenetrationAxis.Normalized();

				// Calculate how much we can add to the fraction to penetrate the collision point by mMaxPenetration.
				// Note that the normal is pointing towards body 2!
				// Let the extra distance that we can travel along delta_pos be 'dist': mMaxPenetration / dist = cos(angle between normal and delta_pos) = normal . delta_pos / |delta_pos|
				// <=> dist = mMaxPenetration * |delta_pos| / normal . delta_pos
				// Converting to a faction: delta_fraction = dist / |delta_pos| = mLinearCastTreshold / normal . delta_pos
				float denominator = normal.Dot(mCCDBody->mDeltaPosition);
				if (denominator > mCCDBody->mMaxPenetration) // Avoid dividing by zero, if extra hit fraction > 1 there's also no point in continuing
				{
					float fraction_plus_slop = fraction + mCCDBody->mMaxPenetration / denominator;

					// When two bodies are hit at exactly the same fraction, we take the one with the lowest body ID.
					// The order in which the broad phase returns bodies depends on how its tree was built, so without this the result
					// would depend on the order in which bodies were added to the physics system (e.g. after restoring a saved state).
					if (fraction_plus_slop < mCCDBody->mFractionPlusSlop
						|| (fraction_plus_slop == mCCDBody->mFractionPlusSlop && !mCCDBody->mBodyID2.IsInvalid() && inResult.mBodyID2 < mCCDBody->mBodyID2))
					{
						Body body2 = mBodyManager.GetBody(inResult.mBodyID2);

						// Check if we've already accepted all hits from this body
						if (mValidateBodyPair)
						{
							// Validate the contact result
							Body body1 = mBodyManager.GetBody(mCCDBody->mBodyID1);
							if (body2.IsRigidBody())
							{
								ValidateResult validate_result = mContactConstraintManager.ValidateContactPoint(body1, body2, body1.GetCenterOfMassPosition(), inResult); // Note that the center of mass of body 1 is the start of the sweep and is used as base offset below
								switch (validate_result)
								{
								case ValidateResult.AcceptContact:
									// Just continue
									break;

								case ValidateResult.AcceptAllContactsForThisBodyPair:
									// Accept this and all following contacts from this body
									mValidateBodyPair = false;
									break;

								case ValidateResult.RejectContact:
									return;

								case ValidateResult.RejectAllContactsForThisBodyPair:
									// Reject this and all following contacts from this body
									mRejectAll = true;
									ForceEarlyOut();
									return;
								}
							}
							else
							{
								SoftBodyContactSettings sb_settings = new SoftBodyContactSettings();
								sb_settings.mIsSensor = false;
								if ((mSoftBodyContactListener == null
									|| mSoftBodyContactListener.OnSoftBodyContactValidate(body2, body1, ref sb_settings) == SoftBodyValidateResult.AcceptContact) // Note reversal, soft body needs to be first parameter
									&& !sb_settings.mIsSensor) // If the contact listener turned this into a sensor, we want to ignore it
								{
									// Convert the soft body contact settings (note bodies are swapped)
									mCCDBody->mContactSettings.mInvMassScale1 = sb_settings.mInvMassScale2;
									mCCDBody->mContactSettings.mInvMassScale2 = sb_settings.mInvMassScale1;
									mCCDBody->mContactSettings.mInvInertiaScale1 = sb_settings.mInvInertiaScale2;

									// Accept this and all following contacts from this body
									mValidateBodyPair = false;
								}
								else
								{
									// Reject this and all following contacts from this body
									mRejectAll = true;
									ForceEarlyOut();
									return;
								}
							}
						}

						// This is the earliest hit so far, store it
						mCCDBody->mContactNormal = normal;
						mCCDBody->mBodyID2 = inResult.mBodyID2;
						mCCDBody->mSubShapeID2 = inResult.mSubShapeID2;
						mCCDBody->mFraction = fraction;
						mCCDBody->mFractionPlusSlop = fraction_plus_slop;
						*mResult = inResult;

						// Result was assuming body 2 is not moving, but it is, so we need to correct for it
						Vec3 movement2 = fraction * sCalculateBodyMotion(body2, mDeltaTime);
						if (!movement2.IsNearZero())
						{
							mResult->mContactPointOn1 += movement2;
							mResult->mContactPointOn2 += movement2;
							foreach (ref Vec3 v in mResult->mShape1Face.AsSpan())
								v += movement2;
							foreach (ref Vec3 v in mResult->mShape2Face.AsSpan())
								v += movement2;
						}

						// Update early out fraction
						UpdateEarlyOutFraction(fraction_plus_slop);
					}
				}
			}
		}

		/// <summary>
		/// If we still have to call the ValidateContactPoint for this body pair
		/// </summary>
		public bool mValidateBodyPair = true;

		/// <summary>
		/// Reject all further contacts between this body pair
		/// </summary>
		public bool mRejectAll = false;

		private BodyManager mBodyManager;
		private ContactConstraintManager mContactConstraintManager;
		private SoftBodyContactListener? mSoftBodyContactListener;
		private PhysicsUpdateContext.Step.CCDBody* mCCDBody;
		private ShapeCastResult* mResult;
		private float mDeltaTime;
	}

	// This collector wraps the narrowphase collector and collects the closest hit
	private unsafe class JobFindCCDContacts_CCDBroadPhaseCollector : CastShapeBodyCollector
	{
		// The source holds the Step by pointer. A struct kind cannot be referenced from a class field, so the context and the index of the step in its mSteps are held and the step is bound again where it is used
		// Perf: the job keeps one collector and calls this for each body instead of constructing a new one (the source's is a stack object); it puts the collector into the state the constructor gives
		public void Reinitialize(PhysicsUpdateContext.Step.CCDBody* inCCDBody, Body inBody1, in RShapeCast inShapeCast)
		{
			Reset();
			mCCDBody = inCCDBody;
			mBody1 = inBody1;
			mBody1Extent = inShapeCast.mShapeWorldBounds.GetExtent();
			mShapeCast = inShapeCast;
		}

		public JobFindCCDContacts_CCDBroadPhaseCollector(PhysicsUpdateContext.Step.CCDBody* inCCDBody, Body inBody1, in RShapeCast inShapeCast, ShapeCastSettings* inShapeCastSettings, SimShapeFilterWrapper inShapeFilter, JobFindCCDContacts_CCDNarrowPhaseCollector ioCollector, BodyManager inBodyManager, PhysicsUpdateContext inContext, int inStepIndex, float inDeltaTime)
		{
			mCCDBody = inCCDBody;
			mBody1 = inBody1;
			mBody1Extent = inShapeCast.mShapeWorldBounds.GetExtent();
			mShapeCast = inShapeCast;
			mShapeCastSettings = inShapeCastSettings;
			mShapeFilter = inShapeFilter;
			mCollector = ioCollector;
			mBodyManager = inBodyManager;
			mContext = inContext;
			mStepIndex = inStepIndex;
			mDeltaTime = inDeltaTime;
		}

		public override void AddHit(in BroadPhaseCastResult inResult)
		{
			JPH.Assert(inResult.mFraction <= GetEarlyOutFraction(), "This hit should not have been passed on to the collector");

			// Test if we're colliding with ourselves
			if (mBody1.GetID() == inResult.mBodyID)
				return;

			// Avoid treating duplicates, if both bodies are doing CCD then only consider collision if body ID < other body ID
			Body body2 = mBodyManager.GetBody(inResult.mBodyID);
			ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(mContext.mSteps)[mStepIndex];
			PhysicsUpdateContext.Step.CCDBody* ccd_body2 = sGetCCDBody(body2, ref step);
			if (ccd_body2 != null && mCCDBody->mBodyID1 > ccd_body2->mBodyID1)
				return;

			// Test group filter
			if (!mBody1.GetCollisionGroup().CanCollide(body2.GetCollisionGroup()))
				return;

			// TODO: For now we ignore sensors
			if (body2.IsSensor())
				return;

			// Get relative movement of these two bodies
			Vec3 direction = mShapeCast.mDirection - sCalculateBodyMotion(body2, mDeltaTime);

			// Test if the remaining movement is less than our movement threshold
			if (direction.LengthSq() < mCCDBody->mLinearCastThresholdSq)
				return;

			// Get the bounds of 2, widen it by the extent of 1 and test a ray to see if it hits earlier than the current early out fraction
			AABox bounds = body2.GetWorldSpaceBounds();
			bounds.mMin -= mBody1Extent;
			bounds.mMax += mBody1Extent;
			float hit_fraction = RayAABox(mShapeCast.mShapeWorldBounds.GetCenter(), new RayInvDirection(direction), bounds.mMin, bounds.mMax);
			if (hit_fraction > GetPositiveEarlyOutFraction()) // If early out fraction <= 0, we have the possibility of finding a deeper hit so we need to clamp the early out fraction
				return;

			// Reset collector (this is a new body pair)
			mCollector.ResetEarlyOutFraction(GetEarlyOutFraction());
			mCollector.mValidateBodyPair = true;
			mCollector.mRejectAll = false;

			// Set body ID on shape filter
			mShapeFilter.SetBody2(body2);

			// Provide direction as hint for the active edges algorithm
			mShapeCastSettings->mActiveEdgeMovementDirection = direction;

			// Do narrow phase collision check
			RShapeCast relative_cast = new RShapeCast(mShapeCast.mShape, mShapeCast.mScale, mShapeCast.mCenterOfMassStart, direction, mShapeCast.mShapeWorldBounds);
			body2.GetTransformedShape().CastShape(relative_cast, *mShapeCastSettings, mShapeCast.mCenterOfMassStart.GetTranslation(), mCollector, mShapeFilter.GetFilter());

			// Update early out fraction based on narrow phase collector
			if (!mCollector.mRejectAll)
				UpdateEarlyOutFraction(mCollector.GetEarlyOutFraction());
		}

		public PhysicsUpdateContext.Step.CCDBody* mCCDBody;
		public Body mBody1;
		public Vec3 mBody1Extent;
		public RShapeCast mShapeCast;
		public ShapeCastSettings* mShapeCastSettings;
		public SimShapeFilterWrapper mShapeFilter;
		public JobFindCCDContacts_CCDNarrowPhaseCollector mCollector;
		public BodyManager mBodyManager;
		public PhysicsUpdateContext mContext;
		public int mStepIndex;
		public float mDeltaTime;
	}

	private unsafe void JobFindCCDContacts(PhysicsUpdateContext ioContext, ref PhysicsUpdateContext.Step ioStep)
	{
#if JPH_ENABLE_ASSERTS
		// We only read positions, but the validate callback may read body positions and velocities
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.Read, BodyAccess.EAccess.Read);
#endif

		// Allocation context for allocating new contact points
		ContactConstraintManager.ContactAllocator contact_allocator = mContactManager.GetContactAllocator();

		// Settings
		ShapeCastSettings settings = new ShapeCastSettings();
		settings.mUseShrunkenShapeAndConvexRadius = true;
		settings.mBackFaceModeTriangles = EBackFaceMode.IgnoreBackFaces;
		settings.mBackFaceModeConvex = EBackFaceMode.IgnoreBackFaces;
		settings.mReturnDeepestPoint = true;
		settings.mCollectFacesMode = ECollectFacesMode.CollectFaces;
		settings.mActiveEdgeMode = mPhysicsSettings.mCheckActiveEdges ? EActiveEdgeMode.CollideOnlyWithActive : EActiveEdgeMode.CollideWithAll;

		// Perf: the collectors, the shape filter and the cast result are objects of the job, reused for every body (the source has them on the stack of the loop body)
		ShapeCastResult cast_shape_result = new ShapeCastResult();
		JobFindCCDContacts_CCDNarrowPhaseCollector? np_collector = null;
		SimShapeFilterWrapper? shape_filter = null;
		JobFindCCDContacts_CCDBroadPhaseCollector? bp_collector = null;
		int step_index = sGetStepIndex(ioContext, ref ioStep);

		for (;;)
		{
			// Fetch the next body to cast
			uint32 idx = Interlocked.Add(ref ioStep.mNextCCDBody, 1) - 1;
			if (idx >= Volatile.Read(ref ioStep.mNumCCDBodies))
				break;
			PhysicsUpdateContext.Step.CCDBody* ccd_body = (PhysicsUpdateContext.Step.CCDBody*)Unsafe.AsPointer(ref ioStep.mCCDBodies[idx]);
			Body body = mBodyManager.GetBody(ccd_body->mBodyID1);

			// Filter out layers
			DefaultBroadPhaseLayerFilter broadphase_layer_filter = GetDefaultBroadPhaseLayerFilter(body.GetObjectLayer());
			DefaultObjectLayerFilter object_layer_filter = GetDefaultLayerFilter(body.GetObjectLayer());

		#if JPH_DEBUG_RENDERER
			// Draw start and end shape of cast
			if (sDrawMotionQualityLinearCast)
			{
				RMat44 com = body.GetCenterOfMassTransform();
				body.GetShape().Draw(DebugRenderer.sInstance, com, Vec3.sOne(), Color.sGreen, false, true);
				DebugRenderer.sInstance.DrawArrow(com.GetTranslation(), com.GetTranslation() + ccd_body->mDeltaPosition, Color.sGreen, 0.1f);
				body.GetShape().Draw(DebugRenderer.sInstance, com.PostTranslated(ccd_body->mDeltaPosition), Vec3.sOne(), Color.sRed, false, true);
			}
		#endif // JPH_DEBUG_RENDERER

			// Narrowphase collector
			if (np_collector == null)
				np_collector = new JobFindCCDContacts_CCDNarrowPhaseCollector(mBodyManager, mContactManager, mSoftBodyContactListener, ccd_body, &cast_shape_result, ioContext.mStepDeltaTime);
			else
				np_collector.Reinitialize(ccd_body);

			// Create shape filter
			if (shape_filter == null)
				shape_filter = new SimShapeFilterWrapper(mSimShapeFilter, body);
			else
				shape_filter.Reinitialize(mSimShapeFilter, body);


			// Check if we collide with any other body. Note that we use the non-locking interface as we know the broadphase cannot be modified at this point.
			RShapeCast shape_cast = new RShapeCast(body.GetShape(), Vec3.sOne(), body.GetCenterOfMassTransform(), ccd_body->mDeltaPosition);
			if (bp_collector == null)
				bp_collector = new JobFindCCDContacts_CCDBroadPhaseCollector(ccd_body, body, shape_cast, &settings, shape_filter, np_collector, mBodyManager, ioContext, step_index, ioContext.mStepDeltaTime);
			else
				bp_collector.Reinitialize(ccd_body, body, shape_cast);
			mBroadPhase.CastAABoxNoLock(new AABoxCast { mBox = shape_cast.mShapeWorldBounds, mDirection = shape_cast.mDirection }, bp_collector, broadphase_layer_filter, object_layer_filter);


			// Check if there was a hit
			if (ccd_body->mFractionPlusSlop < 1.0f)
			{
				Body body2 = mBodyManager.GetBody(ccd_body->mBodyID2);

				// Determine contact manifold
				ContactManifold manifold = new ContactManifold();
				manifold.mBaseOffset = shape_cast.mCenterOfMassStart.GetTranslation();
				ManifoldBetweenTwoFaces(cast_shape_result.mContactPointOn1, cast_shape_result.mContactPointOn2, cast_shape_result.mPenetrationAxis, mPhysicsSettings.mManifoldTolerance, cast_shape_result.mShape1Face, cast_shape_result.mShape2Face, ref manifold.mRelativeContactPointsOn1, ref manifold.mRelativeContactPointsOn2
#if JPH_DEBUG_RENDERER
					, manifold.mBaseOffset
#endif
					);
				manifold.mSubShapeID1 = cast_shape_result.mSubShapeID1;
				manifold.mSubShapeID2 = cast_shape_result.mSubShapeID2;
				manifold.mPenetrationDepth = cast_shape_result.mPenetrationDepth;
				manifold.mWorldSpaceNormal = ccd_body->mContactNormal;

				// Call contact point callbacks
				if (body2.IsRigidBody())
					mContactManager.OnCCDContactAdded(contact_allocator, body, body2, manifold, ref ccd_body->mContactSettings);
				else
				{
					// We already have mass and inertia scale from the OnSoftBodyContactValidate callback, but we need to fill in the rest of the contact settings
					ccd_body->mContactSettings.mCombinedFriction = 0.0f; // Soft bodies CCD contacts don't apply friction
					ccd_body->mContactSettings.mCombinedRestitution = mContactManager.GetCombineRestitution()(body, new SubShapeID(), body2, new SubShapeID()); // Soft bodies don't pass sub shape IDs because the restitution is uniform across the entire body
					ccd_body->mContactSettings.mIsSensor = false; // We've filtered out sensors already
				}

				if (ccd_body->mContactSettings.mIsSensor)
				{
					// If this is a sensor, we don't want to solve the contact
					ccd_body->mFractionPlusSlop = 1.0f;
					ccd_body->mBodyID2 = new BodyID();
				}
				else
				{
					// Calculate the average position from the manifold (this will result in the same impulse applied as when we apply impulses to all contact points)
					if (manifold.mRelativeContactPointsOn2.size() > 1)
					{
						Vec3 average_contact_point = Vec3.sZero();
						foreach (Vec3 v in manifold.mRelativeContactPointsOn2.AsSpan())
							average_contact_point += v;
						average_contact_point /= (float)manifold.mRelativeContactPointsOn2.size();
						ccd_body->mContactPointOn2 = manifold.mBaseOffset + average_contact_point;
					}
					else
						ccd_body->mContactPointOn2 = manifold.mBaseOffset + cast_shape_result.mContactPointOn2;
				}
			}
		}

		// Collect information from the contact allocator and accumulate it in the step.
		sFinalizeContactAllocator(ref ioStep, contact_allocator);
	}

	// Function-local static of JobResolveCCDContacts (using DispatchFunc = void (*)(Body &, float, Mat44Arg, Vec3Arg, Body &, Vec3Arg, Vec3Arg, float, Vec3Arg, const ContactSettings &);)
	private delegate void JobResolveCCDContacts_DispatchFunc(Body ioBody1, float inInvM1, Mat44Arg inInvI1, Vec3Arg inR1PlusU, Body ioBody2, Vec3Arg inR2, Vec3Arg inContactNormal, float inNormalVelocityBias, Vec3Arg inFrictionDirection, in ContactSettings inContactSettings);

	private static readonly JobResolveCCDContacts_DispatchFunc[] JobResolveCCDContacts_table = [
		(Body ioBody1, float inInvM1, Mat44Arg inInvI1, Vec3Arg inR1PlusU, Body ioBody2, Vec3Arg inR2, Vec3Arg inContactNormal, float inNormalVelocityBias, Vec3Arg inFrictionDirection, in ContactSettings inContactSettings) => sSolveCCDContact(ioBody1, inInvM1, inInvI1, inR1PlusU, ioBody2, inR2, inContactNormal, inNormalVelocityBias, inFrictionDirection, inContactSettings, EMotionType.Static),
		(Body ioBody1, float inInvM1, Mat44Arg inInvI1, Vec3Arg inR1PlusU, Body ioBody2, Vec3Arg inR2, Vec3Arg inContactNormal, float inNormalVelocityBias, Vec3Arg inFrictionDirection, in ContactSettings inContactSettings) => sSolveCCDContact(ioBody1, inInvM1, inInvI1, inR1PlusU, ioBody2, inR2, inContactNormal, inNormalVelocityBias, inFrictionDirection, inContactSettings, EMotionType.Kinematic),
		(Body ioBody1, float inInvM1, Mat44Arg inInvI1, Vec3Arg inR1PlusU, Body ioBody2, Vec3Arg inR2, Vec3Arg inContactNormal, float inNormalVelocityBias, Vec3Arg inFrictionDirection, in ContactSettings inContactSettings) => sSolveCCDContact(ioBody1, inInvM1, inInvI1, inR1PlusU, ioBody2, inR2, inContactNormal, inNormalVelocityBias, inFrictionDirection, inContactSettings, EMotionType.Dynamic)
	];

	private const int JobResolveCCDContacts_cBodiesBatch = 64;

	private unsafe void JobResolveCCDContacts(PhysicsUpdateContext ioContext, ref PhysicsUpdateContext.Step ioStep)
	{
#if JPH_ENABLE_ASSERTS
		// Read/write body access
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.ReadWrite, BodyAccess.EAccess.ReadWrite);

		// We activate bodies that we collide with
		using var grant_active = new BodyManager.GrantActiveBodiesAccess(true, false);
#endif

		TempAllocator temp_allocator = ioContext.mTempAllocator;

		// Check if there's anything to do
		uint num_ccd_bodies = Volatile.Read(ref ioStep.mNumCCDBodies);
		if (num_ccd_bodies > 0)
		{
			// Sort on fraction so that we process earliest collisions first
			// This is needed to make the simulation deterministic and also to be able to stop contact processing
			// between body pairs if an earlier hit was found involving the body by another CCD body
			// (if it's body ID < this CCD body's body ID - see filtering logic in CCDBroadPhaseCollector)
			nint* sorted_ccd_bodies = (nint*)temp_allocator.Allocate(num_ccd_bodies * (uint)sizeof(nint));
			try
			{
				{
					// We don't want to copy the entire struct (it's quite big), so we create a pointer array first
					PhysicsUpdateContext.Step.CCDBody* src_ccd_bodies = (PhysicsUpdateContext.Step.CCDBody*)Unsafe.AsPointer(ref ioStep.mCCDBodies[0]);
					nint* dst_ccd_bodies = sorted_ccd_bodies;
					nint* dst_ccd_bodies_end = dst_ccd_bodies + num_ccd_bodies;
					while (dst_ccd_bodies < dst_ccd_bodies_end)
						*(dst_ccd_bodies++) = (nint)(src_ccd_bodies++);

					// Which we then sort
					QuickSort(new Span<nint>(sorted_ccd_bodies, (int)num_ccd_bodies), 0, (int)num_ccd_bodies, new CCDBodies_Less());
				}

				// We can collide with bodies that are not active, we track them here so we can activate them in one go at the end.
				// This is also needed because we can't modify the active body array while we iterate it.
				Span<BodyID> bodies_to_activate = stackalloc BodyID[JobResolveCCDContacts_cBodiesBatch];
				int num_bodies_to_activate = 0;

				for (uint i = 0; i < num_ccd_bodies; ++i)
				{
					PhysicsUpdateContext.Step.CCDBody* ccd_body = (PhysicsUpdateContext.Step.CCDBody*)sorted_ccd_bodies[i];
					Body body1 = mBodyManager.GetBody(ccd_body->mBodyID1);
					MotionProperties body_mp = body1.GetMotionProperties();

					// If there was a hit
					if (!ccd_body->mBodyID2.IsInvalid())
					{
						Body body2 = mBodyManager.GetBody(ccd_body->mBodyID2);

						// Determine if the other body has a CCD body
						PhysicsUpdateContext.Step.CCDBody* ccd_body2 = sGetCCDBody(body2, ref ioStep);
						if (ccd_body2 != null)
						{
							JPH.Assert(ccd_body2->mBodyID2 != ccd_body->mBodyID1, "If we collided with another body, that other body should have ignored collisions with us!");

							// Check if the other body found a hit that is further away
							if (ccd_body2->mFraction > ccd_body->mFraction)
							{
								// Reset the colliding body of the other CCD body. The other body will shorten its distance traveled and will not do any collision response (we'll do that).
								// This means that at this point we have triggered a contact point add/persist for our further hit by accident for the other body.
								// We accept this as calling the contact point callbacks here would require persisting the manifolds up to this point and doing the callbacks single threaded.
								ccd_body2->mBodyID2 = new BodyID();
								ccd_body2->mFractionPlusSlop = ccd_body->mFraction;
							}
						}

						// If the other body moved less than us before hitting something, we're not colliding with it so we again have triggered contact point add/persist callbacks by accident.
						// We'll just move to the collision position anyway (as that's the last position we know is good), but we won't do any collision response.
						if (ccd_body2 == null || ccd_body2->mFraction >= ccd_body->mFraction)
						{
							ref readonly ContactSettings contact_settings = ref ccd_body->mContactSettings;

							// Calculate contact point velocity for body 1
							Vec3 r1_plus_u = (Vec3)(ccd_body->mContactPointOn2 - (body1.GetCenterOfMassPosition() + ccd_body->mFraction * ccd_body->mDeltaPosition));
							Vec3 v1 = body1.GetPointVelocityCOM(r1_plus_u);

							// Calculate inverse mass for body 1
							float inv_m1 = contact_settings.mInvMassScale1 * body_mp.GetInverseMass();
							Mat44 inv_i1 = contact_settings.mInvInertiaScale1 * body1.GetInverseInertia();

							if (body2.IsRigidBody())
							{
								// Calculate contact point velocity for body 2
								Vec3 r2 = (Vec3)(ccd_body->mContactPointOn2 - body2.GetCenterOfMassPosition());
								Vec3 v2 = body2.GetPointVelocityCOM(r2);

								// Calculate relative contact velocity
								Vec3 relative_velocity = v2 - v1;
								float normal_velocity = relative_velocity.Dot(ccd_body->mContactNormal);

								// Calculate velocity bias due to restitution
								float normal_velocity_bias;
								if (contact_settings.mCombinedRestitution > 0.0f && normal_velocity < -mPhysicsSettings.mMinVelocityForRestitution)
									normal_velocity_bias = contact_settings.mCombinedRestitution * normal_velocity;
								else
									normal_velocity_bias = 0.0f;

								// Calculate direction in which the friction operates
								Vec3 friction_direction = relative_velocity - normal_velocity * ccd_body->mContactNormal;

								// Dispatch to the correct form
								// using DispatchFunc = void (*)(Body &, float, Mat44Arg, Vec3Arg, Body &, Vec3Arg, Vec3Arg, float, Vec3Arg, const ContactSettings &);
								// static const DispatchFunc table[3] = { sSolveCCDContact<EMotionType::Static>, sSolveCCDContact<EMotionType::Kinematic>, sSolveCCDContact<EMotionType::Dynamic> }; (see JobResolveCCDContacts_table)
								JobResolveCCDContacts_table[(int)body2.GetMotionType()](body1, inv_m1, inv_i1, r1_plus_u, body2, r2, ccd_body->mContactNormal, normal_velocity_bias, friction_direction, contact_settings);
							}
							else
							{
								SoftBodyMotionProperties soft_mp = (SoftBodyMotionProperties)body2.GetMotionProperties();
								SoftBodyShape soft_shape = (SoftBodyShape)body2.GetShape();

								// Convert the sub shape ID of the soft body to a face
								uint32 face_idx = soft_shape.GetFaceIndex(ccd_body->mSubShapeID2);
								ref readonly SoftBodySharedSettings.Face face = ref soft_mp.GetFace(face_idx);

								// Get vertices of the face
								ref SoftBodyVertex vtx0 = ref soft_mp.GetVertex(face.mVertex[0]);
								ref SoftBodyVertex vtx1 = ref soft_mp.GetVertex(face.mVertex[1]);
								ref SoftBodyVertex vtx2 = ref soft_mp.GetVertex(face.mVertex[2]);

								// Inverse mass of the face
								float vtx0_mass = vtx0.mInvMass > 0.0f ? 1.0f / vtx0.mInvMass : 1.0e10f;
								float vtx1_mass = vtx1.mInvMass > 0.0f ? 1.0f / vtx1.mInvMass : 1.0e10f;
								float vtx2_mass = vtx2.mInvMass > 0.0f ? 1.0f / vtx2.mInvMass : 1.0e10f;
								float inv_m2 = 1.0f / (vtx0_mass + vtx1_mass + vtx2_mass);

								// Calculate barycentric coordinates of the contact point on the soft body's face
								float u, v, w;
								RMat44 inv_body2_transform = body2.GetInverseCenterOfMassTransform();
								Vec3 local_contact = (Vec3)(inv_body2_transform * ccd_body->mContactPointOn2);
								ClosestPoint.GetBaryCentricCoordinates(vtx0.mPosition - local_contact, vtx1.mPosition - local_contact, vtx2.mPosition - local_contact, out u, out v, out w);

								// Calculate contact point velocity for the face
								Vec3 v2 = inv_body2_transform.Multiply3x3Transposed(u * vtx0.mVelocity + v * vtx1.mVelocity + w * vtx2.mVelocity);
								float normal_velocity = (v2 - v1).Dot(ccd_body->mContactNormal);

								// Calculate velocity bias due to restitution
								float normal_velocity_bias;
								if (contact_settings.mCombinedRestitution > 0.0f && normal_velocity < -mPhysicsSettings.mMinVelocityForRestitution)
									normal_velocity_bias = contact_settings.mCombinedRestitution * normal_velocity;
								else
									normal_velocity_bias = 0.0f;

								// Calculate resulting velocity change (the math here is similar to AxisConstraintPart but without an inertia term for body 2 as we treat it as a point mass)
								Vec3 r1_plus_u_x_n = r1_plus_u.Cross(ccd_body->mContactNormal);
								Vec3 invi1_r1_plus_u_x_n = inv_i1.Multiply3x3(r1_plus_u_x_n);
								float jv = r1_plus_u_x_n.Dot(body_mp.GetAngularVelocity()) - normal_velocity - normal_velocity_bias;
								float inv_effective_mass = inv_m1 + inv_m2 + invi1_r1_plus_u_x_n.Dot(r1_plus_u_x_n);
								float lambda = jv / inv_effective_mass;
								body_mp.SubLinearVelocityStep((lambda * inv_m1) * ccd_body->mContactNormal);
								body_mp.ClampLinearVelocity();
								body_mp.SubAngularVelocityStep(lambda * invi1_r1_plus_u_x_n);
								body_mp.ClampAngularVelocity();
								Vec3 delta_v2 = inv_body2_transform.Multiply3x3(lambda * ccd_body->mContactNormal);
								vtx0.mVelocity += delta_v2 * vtx0.mInvMass;
								vtx1.mVelocity += delta_v2 * vtx1.mInvMass;
								vtx2.mVelocity += delta_v2 * vtx2.mInvMass;

								// If there's a contact listener, we need to flag this vertex as having had collision and force a contact callback.
								// Note that during the soft body update that follows this, it is likely that a new collision will be found and that this will be overwritten.
								if (mSoftBodyContactListener != null)
								{
									BodyID body_id = ccd_body->mBodyID1;
									Vec3 local_normal = inv_body2_transform.Multiply3x3(ccd_body->mContactNormal);
									Plane contact_plane = Plane.sFromPointAndNormal(local_contact, local_normal);
									vtx0.MarkCCDContact(body_id, contact_plane);
									vtx1.MarkCCDContact(body_id, contact_plane);
									vtx2.MarkCCDContact(body_id, contact_plane);
									soft_mp.RequestContactCallback();
								}
							}

							// Activate the 2nd body if it is not already active
							if (body2.IsDynamic() && !body2.IsActive())
							{
								bodies_to_activate[num_bodies_to_activate++] = ccd_body->mBodyID2;
								if (num_bodies_to_activate == JobResolveCCDContacts_cBodiesBatch)
								{
									// Batch is full, activate now
									mBodyManager.ActivateBodies(bodies_to_activate.Slice(0, num_bodies_to_activate));
									num_bodies_to_activate = 0;
								}
							}

						#if JPH_DEBUG_RENDERER
							if (sDrawMotionQualityLinearCast)
							{
								// Draw the collision location
								RMat44 collision_transform = body1.GetCenterOfMassTransform().PostTranslated(ccd_body->mFraction * ccd_body->mDeltaPosition);
								body1.GetShape().Draw(DebugRenderer.sInstance, collision_transform, Vec3.sOne(), Color.sYellow, false, true);

								// Draw the collision location + slop
								RMat44 collision_transform_plus_slop = body1.GetCenterOfMassTransform().PostTranslated(ccd_body->mFractionPlusSlop * ccd_body->mDeltaPosition);
								body1.GetShape().Draw(DebugRenderer.sInstance, collision_transform_plus_slop, Vec3.sOne(), Color.sOrange, false, true);

								// Draw contact normal
								DebugRenderer.sInstance.DrawArrow(ccd_body->mContactPointOn2, ccd_body->mContactPointOn2 - ccd_body->mContactNormal, Color.sYellow, 0.1f);

								// Draw post contact velocity
								DebugRenderer.sInstance.DrawArrow(collision_transform.GetTranslation(), collision_transform.GetTranslation() + body1.GetLinearVelocity(), Color.sOrange, 0.1f);
								DebugRenderer.sInstance.DrawArrow(collision_transform.GetTranslation(), collision_transform.GetTranslation() + body1.GetAngularVelocity(), Color.sPurple, 0.1f);
							}
						#endif // JPH_DEBUG_RENDERER
						}
					}

					// Update body position
					body1.AddPositionStep(ccd_body->mDeltaPosition * ccd_body->mFractionPlusSlop);
				}

				// Activate the requested bodies
				if (num_bodies_to_activate > 0)
					mBodyManager.ActivateBodies(bodies_to_activate.Slice(0, num_bodies_to_activate));
			}
			finally
			{
				temp_allocator.Free(sorted_ccd_bodies, num_ccd_bodies * (uint)sizeof(nint));
			}
		}

		// Ensure we free the CCD bodies array now, will not call the destructor!
		System.Buffers.ArrayPool<int>.Shared.Return(ioStep.mActiveBodyToCCDBody);
		ioStep.mActiveBodyToCCDBody = null;
		ioStep.mNumActiveBodyToCCDBody = 0;
		// temp_allocator.Free(ioStep.mCCDBodies, ioStep.mCCDBodiesCapacity * (uint)sizeof(PhysicsUpdateContext.Step.CCDBody)); (mCCDBodies is a pinned managed array, kept for the next step)
		Volatile.Write(ref mCCDBodiesCache, ioStep.mCCDBodies);
		ioStep.mCCDBodies = null;
		ioStep.mCCDBodiesCapacity = 0;
	}

	private void JobContactRemovedCallbacks(in PhysicsUpdateContext.Step ioStep)
	{
#if JPH_ENABLE_ASSERTS
		// We don't touch any bodies
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.None, BodyAccess.EAccess.None);
#endif

		// Reset the Body::EFlags::InvalidateContactCache flag for all bodies
		mBodyManager.ValidateContactCacheForAllBodies();

		// Finalize the contact cache (this swaps the read and write versions of the contact cache)
		// Trigger all contact removed callbacks by looking at last step contact points that have not been flagged as reused
		mContactManager.FinalizeContactCacheAndCallContactPointRemovedCallbacks(Volatile.Read(ref Unsafe.AsRef(in ioStep.mNumBodyPairs)), Volatile.Read(ref Unsafe.AsRef(in ioStep.mNumManifolds)));
	}

	private unsafe void JobSolvePositionConstraints(PhysicsUpdateContext ioContext, ref PhysicsUpdateContext.Step ioStep)
	{
#if JPH_ENABLE_ASSERTS
		// We fix up position errors
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.None, BodyAccess.EAccess.ReadWrite);

		// Can only deactivate bodies
		using var grant_active = new BodyManager.GrantActiveBodiesAccess(false, true);
#endif

		float delta_time = ioContext.mStepDeltaTime;
		float baumgarte = mPhysicsSettings.mBaumgarte;
		Constraint[] active_constraints = ioContext.mActiveConstraints;

		// Keep a buffer of bodies that need to go to sleep in order to not constantly lock the active bodies mutex and create contention between all solving threads
		BodyID* bodies_to_sleep_buffer = stackalloc BodyID[BodiesToSleep.cBodiesToSleepSize];
		BodiesToSleep bodies_to_sleep = new BodiesToSleep(mBodyManager, bodies_to_sleep_buffer);

		try
		{
			bool check_islands = true, check_split_islands = mPhysicsSettings.mUseLargeIslandSplitter;
			for (;;)
			{
				// First try to get work from large islands
				if (check_split_islands)
				{
					bool first_iteration;
					uint split_island_index;
					uint32* constraints_begin, constraints_end, contacts_begin, contacts_end;
					switch (mLargeIslandSplitter.FetchNextBatch(out split_island_index, out constraints_begin, out constraints_end, out contacts_begin, out contacts_end, out first_iteration))
					{
					case LargeIslandSplitter.EStatus.BatchRetrieved:
						{
							// The callees of the island builder and the contact manager take the begin/end pair as a span
							Span<uint32> constraints = new Span<uint32>(constraints_begin, (int)(constraints_end - constraints_begin));
							Span<uint32> contacts = new Span<uint32>(contacts_begin, (int)(contacts_end - contacts_begin));

							// Solve the batch
							ConstraintManager.sSolvePositionConstraints(active_constraints, constraints, delta_time, baumgarte);
							mContactManager.SolvePositionConstraints(contacts);

							// Mark the batch as processed
							bool last_iteration, final_batch;
							mLargeIslandSplitter.MarkBatchProcessed(split_island_index, constraints_begin, constraints_end, contacts_begin, contacts_end, out last_iteration, out final_batch);

							// The final batch will update all bounds and check sleeping
							if (final_batch)
								CheckSleepAndUpdateBounds(mLargeIslandSplitter.GetIslandIndex(split_island_index), ioContext, ioStep, ref bodies_to_sleep);


							// We processed work, loop again
							continue;
						}

					case LargeIslandSplitter.EStatus.WaitingForBatch:
						break;

					case LargeIslandSplitter.EStatus.AllBatchesDone:
						check_split_islands = false;
						break;
					}
				}

				// If that didn't succeed try to process an island
				if (check_islands)
				{
					// Next island
					uint32 island_idx = Interlocked.Add(ref ioStep.mSolvePositionConstraintsNextIsland, 1) - 1;
					if (island_idx >= mIslandBuilder.GetNumIslands())
					{
						// We processed all islands, stop checking islands
						check_islands = false;
						continue;
					}

					// Get iterators for this island
					uint32* constraints_begin, constraints_end, contacts_begin, contacts_end;
					mIslandBuilder.GetConstraintsInIsland(island_idx, out constraints_begin, out constraints_end);
					mIslandBuilder.GetContactsInIsland(island_idx, out contacts_begin, out contacts_end);

					// If this island is a large island, it will be picked up as a batch and we don't need to do anything here
					uint num_items = (uint)(constraints_end - constraints_begin) + (uint)(contacts_end - contacts_begin);
					if (mPhysicsSettings.mUseLargeIslandSplitter
						&& num_items >= LargeIslandSplitter.cLargeIslandTreshold)
						continue;


					// Check if this island needs solving
					if (num_items > 0)
					{
						// Iterate
						// The callees of the island builder and the contact manager take the begin/end pair as a span
						Span<uint32> constraints = new Span<uint32>(constraints_begin, (int)(constraints_end - constraints_begin));
						Span<uint32> contacts = new Span<uint32>(contacts_begin, (int)(contacts_end - contacts_begin));

						uint num_position_steps = mIslandBuilder.GetNumPositionSteps(island_idx);
						for (uint position_step = 0; position_step < num_position_steps; ++position_step)
						{
							bool applied_impulse = ConstraintManager.sSolvePositionConstraints(active_constraints, constraints, delta_time, baumgarte);
							applied_impulse |= mContactManager.SolvePositionConstraints(contacts);
							if (!applied_impulse)
								break;
						}
					}


					// After solving we will update all bounds and check sleeping
					CheckSleepAndUpdateBounds(island_idx, ioContext, ioStep, ref bodies_to_sleep);

				}
				else if (check_split_islands)
				{
					// If there are split islands, but we didn't do any work, give up a time slice
					Thread.Yield();
				}
				else
				{
					// No more work
					break;
				}
			}
		}
		finally
		{
			// Destructor of bodies_to_sleep
			bodies_to_sleep.Dispose();
		}
	}

	private void JobSoftBodyPrepare(PhysicsUpdateContext ioContext, ref PhysicsUpdateContext.Step ioStep)
	{
		{
		#if JPH_ENABLE_ASSERTS
			// Reading soft body positions
			using var grant = new BodyAccess.Grant(BodyAccess.EAccess.None, BodyAccess.EAccess.Read);
		#endif

			// Get the active soft bodies
			BodyIDVector active_bodies = new BodyIDVector();
			mBodyManager.GetActiveBodies(EBodyType.SoftBody, ref active_bodies);

			// Quit if there are no active soft bodies
			if (active_bodies.Count == 0)
			{
				// Kick the next step
				if (ioStep.mStartNextStep != null && ioStep.mStartNextStep.IsValid())
					ioStep.mStartNextStep.RemoveDependency();
				return;
			}

			// Sort to get a deterministic update order
			QuickSort(CollectionsMarshal.AsSpan(active_bodies), 0, active_bodies.Count, new BodyID_Less());

			// Allocate soft body contexts
			ioContext.mNumSoftBodies = (uint)active_bodies.Count;
			ioContext.mSoftBodyUpdateContexts = System.Buffers.ArrayPool<SoftBodyUpdateContext>.Shared.Rent((int)ioContext.mNumSoftBodies);

			// Initialize soft body contexts
			for (int sb_ctx = 0, sb_ctx_end = (int)ioContext.mNumSoftBodies; sb_ctx < sb_ctx_end; ++sb_ctx)
			{
				ioContext.mSoftBodyUpdateContexts[sb_ctx] = new SoftBodyUpdateContext();
				Body body = mBodyManager.GetBody(active_bodies[sb_ctx]);
				SoftBodyMotionProperties mp = (SoftBodyMotionProperties)body.GetMotionProperties();
				mp.InitializeUpdateContext(ioContext.mStepDeltaTime, body, this, ioContext.mSoftBodyUpdateContexts[sb_ctx]);
			}
		}

		// We're ready to collide the first soft body
		Volatile.Write(ref ioContext.mSoftBodyToCollide, 0);

		// Determine number of jobs to spawn
		int num_soft_body_jobs = ioContext.GetMaxConcurrency();

		// ioStep is a ref parameter and cannot be captured by the lambdas below, so each lambda binds it again from its index in the context
		int step_index = sGetStepIndex(ioContext, ref ioStep);

		// Create finalize job
		ioStep.mSoftBodyFinalize = ioContext.mJobSystem.CreateJob("SoftBodyFinalize", cColorSoftBodyFinalize, () =>
		{
			ref PhysicsUpdateContext.Step ioStep = ref CollectionsMarshal.AsSpan(ioContext.mSteps)[step_index];
			ioContext.mPhysicsSystem.JobSoftBodyFinalize(ioContext);

			// Kick the next step
			if (ioStep.mStartNextStep != null && ioStep.mStartNextStep.IsValid())
				ioStep.mStartNextStep.RemoveDependency();
		}, (uint)num_soft_body_jobs); // depends on: soft body simulate
		ioContext.mBarrier.AddJob(ioStep.mSoftBodyFinalize);

		// Create simulate jobs
		ioStep.mSoftBodySimulate.resize(num_soft_body_jobs);
		for (int i = 0; i < num_soft_body_jobs; ++i)
		{
			int i_value = i; // The source lambda captures i by value
			ioStep.mSoftBodySimulate[i] = ioContext.mJobSystem.CreateJob("SoftBodySimulate", cColorSoftBodySimulate, () =>
				{
					ref PhysicsUpdateContext.Step ioStep = ref CollectionsMarshal.AsSpan(ioContext.mSteps)[step_index];
					ioStep.mContext.mPhysicsSystem.JobSoftBodySimulate(ioStep.mContext, (uint)i_value);

					ioStep.mSoftBodyFinalize.RemoveDependency();
				}, (uint)num_soft_body_jobs); // depends on: soft body collide
		}
		ioContext.mBarrier.AddJobs(ioStep.mSoftBodySimulate.AsSpan());

		// Create collision jobs
		ioStep.mSoftBodyCollide.resize(num_soft_body_jobs);
		for (int i = 0; i < num_soft_body_jobs; ++i)
			ioStep.mSoftBodyCollide[i] = ioContext.mJobSystem.CreateJob("SoftBodyCollide", cColorSoftBodyCollide, () =>
				{
					ref PhysicsUpdateContext.Step ioStep = ref CollectionsMarshal.AsSpan(ioContext.mSteps)[step_index];
					ioContext.mPhysicsSystem.JobSoftBodyCollide(ioContext);

					foreach (JobHandle h in ioStep.mSoftBodySimulate)
						h.RemoveDependency();
				}); // depends on: nothing
		ioContext.mBarrier.AddJobs(ioStep.mSoftBodyCollide.AsSpan());
	}

	private void JobSoftBodyCollide(PhysicsUpdateContext ioContext)
	{
#if JPH_ENABLE_ASSERTS
		// Reading rigid body positions and velocities
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.Read, BodyAccess.EAccess.Read);
#endif

		for (;;)
		{
			// Fetch the next soft body
			uint sb_idx = Interlocked.Add(ref ioContext.mSoftBodyToCollide, 1) - 1;
			if (sb_idx >= ioContext.mNumSoftBodies)
				break;

			// Do a broadphase check
			SoftBodyUpdateContext sb_ctx = ioContext.mSoftBodyUpdateContexts[sb_idx];
			sb_ctx.mMotionProperties.DetermineCollidingShapes(sb_ctx, this, GetBodyLockInterfaceNoLock());
		}
	}

	private void JobSoftBodySimulate(PhysicsUpdateContext ioContext, uint inThreadIndex)
	{
#if JPH_ENABLE_ASSERTS
		// Updating velocities of soft bodies, allow the contact listener to read the soft body state
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.ReadWrite, BodyAccess.EAccess.Read);
#endif

		// Calculate at which body we start to distribute the workload across the threads
		uint num_soft_bodies = ioContext.mNumSoftBodies;
		uint start_idx = inThreadIndex * num_soft_bodies / (uint)ioContext.GetMaxConcurrency();

		// Keep running partial updates until everything has been updated
		uint status;
		do
		{
			// Reset status
			status = 0;

			// Update all soft bodies
			for (uint i = 0; i < num_soft_bodies; ++i)
			{
				// Fetch the soft body context
				SoftBodyUpdateContext sb_ctx = ioContext.mSoftBodyUpdateContexts[(start_idx + i) % num_soft_bodies];

				// To avoid trashing the cache too much, we prefer to stick to one soft body until we cannot progress it any further
				uint sb_status;
				do
				{
					sb_status = (uint)sb_ctx.mMotionProperties.ParallelUpdate(sb_ctx, mPhysicsSettings);
					status |= sb_status;
				} while (sb_status == (uint)SoftBodyMotionProperties.EStatus.DidWork);
			}

			// If we didn't perform any work, yield the thread so that something else can run
			if ((status & (uint)SoftBodyMotionProperties.EStatus.DidWork) == 0)
			{
				Thread.Yield();
			}
		}
		while (status != (uint)SoftBodyMotionProperties.EStatus.Done);
	}

	private const int JobSoftBodyFinalize_cBodiesBatch = 64;

	private void JobSoftBodyFinalize(PhysicsUpdateContext ioContext)
	{
#if JPH_ENABLE_ASSERTS
		// Updating rigid body velocities and soft body positions / velocities
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.ReadWrite, BodyAccess.EAccess.ReadWrite);

		// Can activate and deactivate bodies
		using var grant_active = new BodyManager.GrantActiveBodiesAccess(true, true);
#endif

		Span<BodyID> bodies_to_update_bounds = stackalloc BodyID[JobSoftBodyFinalize_cBodiesBatch];
		int num_bodies_to_update_bounds = 0;
		Span<BodyID> bodies_to_put_to_sleep = stackalloc BodyID[JobSoftBodyFinalize_cBodiesBatch];
		int num_bodies_to_put_to_sleep = 0;

		for (int sb_ctx_idx = 0, sb_ctx_end = (int)ioContext.mNumSoftBodies; sb_ctx_idx < sb_ctx_end; ++sb_ctx_idx)
		{
			SoftBodyUpdateContext sb_ctx = ioContext.mSoftBodyUpdateContexts[sb_ctx_idx];

			// Apply the rigid body velocity deltas
			sb_ctx.mMotionProperties.UpdateRigidBodyVelocities(sb_ctx, GetBodyInterfaceNoLock());

			// Update the position
			sb_ctx.mBody.SetPositionAndRotationInternal(sb_ctx.mBody.GetPosition() + sb_ctx.mDeltaPosition, sb_ctx.mBody.GetRotation(), false);

			BodyID id = sb_ctx.mBody.GetID();
			bodies_to_update_bounds[num_bodies_to_update_bounds++] = id;
			if (num_bodies_to_update_bounds == JobSoftBodyFinalize_cBodiesBatch)
			{
				// Buffer full, flush now
				mBroadPhase.NotifyBodiesAABBChanged(bodies_to_update_bounds.Slice(0, num_bodies_to_update_bounds), false);
				num_bodies_to_update_bounds = 0;
			}

			if (sb_ctx.mCanSleep == ECanSleep.CanSleep)
			{
				// This body should go to sleep
				bodies_to_put_to_sleep[num_bodies_to_put_to_sleep++] = id;
				if (num_bodies_to_put_to_sleep == JobSoftBodyFinalize_cBodiesBatch)
				{
					mBodyManager.DeactivateBodies(bodies_to_put_to_sleep.Slice(0, num_bodies_to_put_to_sleep));
					num_bodies_to_put_to_sleep = 0;
				}
			}
		}

		// Notify change bounds on requested bodies
		if (num_bodies_to_update_bounds > 0)
			mBroadPhase.NotifyBodiesAABBChanged(bodies_to_update_bounds.Slice(0, num_bodies_to_update_bounds), false);

		// Notify bodies to go to sleep
		if (num_bodies_to_put_to_sleep > 0)
			mBodyManager.DeactivateBodies(bodies_to_put_to_sleep.Slice(0, num_bodies_to_put_to_sleep));

		// Free soft body contexts
		System.Buffers.ArrayPool<SoftBodyUpdateContext>.Shared.Return(ioContext.mSoftBodyUpdateContexts);
	}

	/// <summary>
	/// Tries to spawn a new FindCollisions job if max concurrency hasn't been reached yet
	/// </summary>
	private void TrySpawnJobFindCollisions(ref PhysicsUpdateContext.Step ioStep)
	{
		// Get how many jobs we can spawn and check if we can spawn more
		uint max_jobs = (uint)ioStep.mBodyPairQueues.Count;
		if (CountBits(Volatile.Read(ref ioStep.mActiveFindCollisionJobs)) >= max_jobs)
			return;

		// Count how many body pairs we have waiting
		uint32 num_body_pairs = 0;
		foreach (ref readonly PhysicsUpdateContext.BodyPairQueue queue in ioStep.mBodyPairQueues.AsSpan())
			num_body_pairs += Volatile.Read(ref Unsafe.AsRef(in queue.mWriteIdx)) - Volatile.Read(ref Unsafe.AsRef(in queue.mReadIdx));

		// Count how many active bodies we have waiting
		uint32 num_active_bodies = mBodyManager.GetNumActiveBodies(EBodyType.RigidBody) - Volatile.Read(ref ioStep.mActiveBodyReadIdx);

		// Calculate how many jobs we would like
		uint desired_num_jobs = (max_jobs < (num_body_pairs + cNarrowPhaseBatchSize - 1) / cNarrowPhaseBatchSize + (num_active_bodies + cActiveBodiesBatchSize - 1) / cActiveBodiesBatchSize ? max_jobs : (num_body_pairs + cNarrowPhaseBatchSize - 1) / cNarrowPhaseBatchSize + (num_active_bodies + cActiveBodiesBatchSize - 1) / cActiveBodiesBatchSize);

		for (;;)
		{
			// Get the bit mask of active jobs and see if we can spawn more
			uint32 current_active_jobs = Volatile.Read(ref ioStep.mActiveFindCollisionJobs);
			uint job_index = CountTrailingZeros(~current_active_jobs);
			if (job_index >= desired_num_jobs)
				break;

			// Try to claim the job index
			uint32 job_mask = (uint32)1 << (int)job_index;
			uint32 prev_value = Interlocked.Or(ref ioStep.mActiveFindCollisionJobs, job_mask);
			if ((prev_value & job_mask) == 0)
			{
				// Add dependencies from the find collisions job to the next jobs
				ioStep.mUpdateBroadphaseFinalize.AddDependency();
				ioStep.mFinalizeIslands.AddDependency();

				// Start the job
				// ioStep is a ref parameter and cannot be captured by the lambda below, so the lambda binds it again from its index in the context
				PhysicsUpdateContext step_context = ioStep.mContext;
				int step_index = sGetStepIndex(step_context, ref ioStep);
				JobHandle job = ioStep.mContext.mJobSystem.CreateJob("FindCollisions", cColorFindCollisions, () =>
					{
						ref PhysicsUpdateContext.Step ioStep = ref CollectionsMarshal.AsSpan(step_context.mSteps)[step_index];
						ioStep.mContext.mPhysicsSystem.JobFindCollisions(ref ioStep, (int)job_index);
					});

				// Add the job to the job barrier so the main updating thread can execute the job too
				ioStep.mContext.mBarrier.AddJob(job);

				// Spawn only 1 extra job at a time
				return;
			}
		}
	}


	// using ContactAllocator = ContactConstraintManager::ContactAllocator;

	// A temporary structure that allows us to keep track of the all manifolds between this body pair
	// using Manifolds = StaticArray<MyManifold, 32>;
	private struct ProcessBodyPair_MyManifold
	{
		// Members of ContactManifold
		/// <summary>
		/// Swaps shape 1 and 2
		/// </summary>
		public readonly ContactManifold SwapShapes()
		{
			return new ContactManifold { mBaseOffset = mBaseOffset, mWorldSpaceNormal = -mWorldSpaceNormal, mPenetrationDepth = mPenetrationDepth, mSubShapeID1 = mSubShapeID2, mSubShapeID2 = mSubShapeID1, mRelativeContactPointsOn1 = mRelativeContactPointsOn2, mRelativeContactPointsOn2 = mRelativeContactPointsOn1 };
		}

		/// <summary>
		/// Access to the world space contact positions
		/// </summary>
		public readonly RVec3 GetWorldSpaceContactPointOn1(uint inIndex) { return mBaseOffset + mRelativeContactPointsOn1[inIndex]; }

		/// <summary>
		/// Access to the world space contact positions
		/// </summary>
		public readonly RVec3 GetWorldSpaceContactPointOn2(uint inIndex) { return mBaseOffset + mRelativeContactPointsOn2[inIndex]; }

		/// <summary>
		/// Offset to which all the contact points are relative
		/// </summary>
		public RVec3 mBaseOffset;

		/// <summary>
		/// Normal for this manifold, direction along which to move body 2 out of collision along the shortest path
		/// </summary>
		public Vec3 mWorldSpaceNormal;

		/// <summary>
		/// Penetration depth (move shape 2 by this distance to resolve the collision). If this value is negative, this is a speculative contact point and may not actually result in a velocity change as during solving the bodies may not actually collide.
		/// </summary>
		public float mPenetrationDepth;

		/// <summary>
		/// Sub shapes that formed this manifold (note that when multiple manifolds are combined because they're coplanar, we lose some information here because we only keep track of one sub shape pair that we encounter, see description at Body::SetUseManifoldReduction)
		/// </summary>
		public SubShapeID mSubShapeID1;

		public SubShapeID mSubShapeID2;

		/// <summary>
		/// Contact points on the surface of shape 1 relative to mBaseOffset.
		/// </summary>
		public ContactPoints mRelativeContactPointsOn1;

		/// <summary>
		/// Contact points on the surface of shape 2 relative to mBaseOffset. If there's no penetration, this will be the same as mRelativeContactPointsOn1. If there is penetration they will be different.
		/// </summary>
		public ContactPoints mRelativeContactPointsOn2;

		public static implicit operator ContactManifold(in ProcessBodyPair_MyManifold inValue)
		{
			return new ContactManifold { mBaseOffset = inValue.mBaseOffset, mWorldSpaceNormal = inValue.mWorldSpaceNormal, mPenetrationDepth = inValue.mPenetrationDepth, mSubShapeID1 = inValue.mSubShapeID1, mSubShapeID2 = inValue.mSubShapeID2, mRelativeContactPointsOn1 = inValue.mRelativeContactPointsOn1, mRelativeContactPointsOn2 = inValue.mRelativeContactPointsOn2 };
		}

		// Members of MyManifold
		public Vec3 mFirstWorldSpaceNormal;
	}

	// Create collector
	private class ProcessBodyPair_ReductionCollideShapeCollector : CollideShapeCollector
	{
		public ProcessBodyPair_ReductionCollideShapeCollector(PhysicsSystem inSystem, Body inBody1, Body inBody2)
		{
			mSystem = inSystem;
			mBody1 = inBody1;
			mBody2 = inBody2;
		}

		// Perf: the C++ collector is a stack object; here it must be a class (it derives from the abstract CollideShapeCollector and is
		// passed by base reference), and at 67 KB a new one per body pair dominated the allocation rate. ProcessBodyPair_State holds one
		// per job and reuses it, see ProcessBodyPair_State.AcquireCollector.
		[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
		public void Reinitialize(PhysicsSystem inSystem, Body inBody1, Body inBody2)
		{
			ResetEarlyOutFraction();
			// Port: the context is never set on this collector (the body vs body collide functions copy it into their own collectors), so it is still the default from construction and is not rewritten (a struct with a reference, copied with a barrier)
			// Perf: a reference store into a heap object is a write barrier call, so mSystem, which keeps its reference, is not stored again
			if (!ReferenceEquals(mSystem, inSystem))
				mSystem = inSystem;
			mBody1 = inBody1;
			mBody2 = inBody2;
			mValidateBodyPair = true;
			// Perf: MyManifold is unmanaged, so only the size is reset; manifolds beyond the size are never read
			mManifolds.InitUninitialized();
		}

		// Perf: drops the references so a collector kept by the state keeps nothing alive
		public void ClearReferences()
		{
			// Perf: mSystem is not cleared, the state belongs to a job of that system; the context is never set, see Reinitialize
			mBody1 = null!;
			mBody2 = null!;
		}

		public override void AddHit(in CollideShapeResult inResult)
		{
			// The first body should be the one with the highest motion type
			JPH.Assert(mBody1.GetMotionType() >= mBody2.GetMotionType());
			JPH.Assert(!ShouldEarlyOut());

			// Test if we want to accept this hit
			if (mValidateBodyPair)
			{
				switch (mSystem.mContactManager.ValidateContactPoint(mBody1, mBody2, mBody1.GetCenterOfMassPosition(), inResult))
				{
				case ValidateResult.AcceptContact:
					// We're just accepting this one, nothing to do
					break;

				case ValidateResult.AcceptAllContactsForThisBodyPair:
					// Accept and stop calling the validate callback
					mValidateBodyPair = false;
					break;

				case ValidateResult.RejectContact:
					// Skip this contact
					return;

				case ValidateResult.RejectAllContactsForThisBodyPair:
					// Skip this and early out
					ForceEarlyOut();
					return;
				}
			}

			// Calculate normal
			Vec3 world_space_normal = inResult.mPenetrationAxis.Normalized();

			// Check if we can add it to an existing manifold
			int manifold;
			float contact_normal_cos_max_delta_rot = mSystem.mPhysicsSettings.mContactNormalCosMaxDeltaRotation;
			for (manifold = 0; manifold != (int)mManifolds.size(); ++manifold)
				if (world_space_normal.Dot(mManifolds[manifold].mFirstWorldSpaceNormal) >= contact_normal_cos_max_delta_rot)
				{
					// Update average normal
					mManifolds[manifold].mWorldSpaceNormal += world_space_normal;
					mManifolds[manifold].mPenetrationDepth = (mManifolds[manifold].mPenetrationDepth < inResult.mPenetrationDepth ? inResult.mPenetrationDepth : mManifolds[manifold].mPenetrationDepth);
					break;
				}
			if (manifold == (int)mManifolds.size())
			{
				// Check if array is full
				if (mManifolds.size() == mManifolds.capacity())
				{
					// Full, find manifold with least amount of penetration
					manifold = 0;
					for (int m = 0 + 1; m < (int)mManifolds.size(); ++m)
						if (mManifolds[m].mPenetrationDepth < mManifolds[manifold].mPenetrationDepth)
							manifold = m;

					// If this contacts penetration is smaller than the smallest manifold, we skip this contact
					if (inResult.mPenetrationDepth < mManifolds[manifold].mPenetrationDepth)
						return;

					// Replace the manifold
					// Perf: every field of the aggregate is assigned in place; the contact point arrays are set to size 0 without clearing
					// their (unmanaged) storage, as the C++ { } does. A temporary would be zeroed and copied (2 KB each way).
					sInitManifold(ref mManifolds[manifold], mBody1.GetCenterOfMassPosition(), world_space_normal, inResult.mPenetrationDepth, inResult.mSubShapeID1, inResult.mSubShapeID2);
				}
				else
				{
					// Not full, create new manifold
					// Perf: constructed in place in the new slot, see sInitManifold
					sInitManifold(ref mManifolds.emplace_back_uninitialized(), mBody1.GetCenterOfMassPosition(), world_space_normal, inResult.mPenetrationDepth, inResult.mSubShapeID1, inResult.mSubShapeID2);
					manifold = (int)mManifolds.size() - 1;
				}
			}

			// Determine contact points
			ref readonly PhysicsSettings settings = ref mSystem.mPhysicsSettings;
			ManifoldBetweenTwoFaces(inResult.mContactPointOn1, inResult.mContactPointOn2, inResult.mPenetrationAxis, settings.mSpeculativeContactDistance + settings.mManifoldTolerance, inResult.mShape1Face, inResult.mShape2Face, ref mManifolds[manifold].mRelativeContactPointsOn1, ref mManifolds[manifold].mRelativeContactPointsOn2
#if JPH_DEBUG_RENDERER
				, mBody1.GetCenterOfMassPosition()
#endif
				);

			// Prune if we have more than 32 points (this means we could run out of space in the next iteration)
			if (mManifolds[manifold].mRelativeContactPointsOn1.size() > 32)
				PruneContactPoints(mManifolds[manifold].mFirstWorldSpaceNormal, ref mManifolds[manifold].mRelativeContactPointsOn1, ref mManifolds[manifold].mRelativeContactPointsOn2
#if JPH_DEBUG_RENDERER
					, mManifolds[manifold].mBaseOffset
#endif
					);
		}

		// Perf: assigns every field of { { inBaseOffset, inNormal, inPenetrationDepth, inSubShapeID1, inSubShapeID2, { }, { } }, inNormal }
		// in place. MyManifold is unmanaged and every field is written, only the contact point storage above size 0 stays uninitialised.
		private static void sInitManifold(ref ProcessBodyPair_MyManifold outManifold, RVec3 inBaseOffset, Vec3 inNormal, float inPenetrationDepth, SubShapeID inSubShapeID1, SubShapeID inSubShapeID2)
		{
			outManifold.mBaseOffset = inBaseOffset;
			outManifold.mWorldSpaceNormal = inNormal;
			outManifold.mPenetrationDepth = inPenetrationDepth;
			outManifold.mSubShapeID1 = inSubShapeID1;
			outManifold.mSubShapeID2 = inSubShapeID2;
			outManifold.mRelativeContactPointsOn1.InitUninitialized();
			outManifold.mRelativeContactPointsOn2.InitUninitialized();
			outManifold.mFirstWorldSpaceNormal = inNormal;
		}

		public PhysicsSystem mSystem;
		public Body mBody1;
		public Body mBody2;
		public bool mValidateBodyPair = true;
		// Perf: no initializer. The memory of a new object is zero, which is the empty state (size 0) the C++ default constructor gives;
		// `= new StaticArray<..., Storage_32<...>>()` would build a 67 KB temporary and copy it into the field.
		public StaticArray<ProcessBodyPair_MyManifold, Storage_32<ProcessBodyPair_MyManifold>> mManifolds;
	}

	// Create collector
	private class ProcessBodyPair_NonReductionCollideShapeCollector : CollideShapeCollector
	{
		public unsafe ProcessBodyPair_NonReductionCollideShapeCollector(PhysicsSystem inSystem, ContactConstraintManager.ContactAllocator ioContactAllocator, Body inBody1, Body inBody2, void* inPairHandle)
		{
			mSystem = inSystem;
			mContactAllocator = ioContactAllocator;
			mBody1 = inBody1;
			mBody2 = inBody2;
			mBodyPairHandle = inPairHandle;
		}

		// Perf: locals are not zeroed on entry; the manifold is written before it is read, see below, and every other local is written before it is read
		[System.Runtime.CompilerServices.SkipLocalsInit]
		public override unsafe void AddHit(in CollideShapeResult inResult)
		{
			// The first body should be the one with the highest motion type
			JPH.Assert(mBody1.GetMotionType() >= mBody2.GetMotionType());
			JPH.Assert(!ShouldEarlyOut());

			// Test if we want to accept this hit
			if (mValidateBodyPair)
			{
				switch (mSystem.mContactManager.ValidateContactPoint(mBody1, mBody2, mBody1.GetCenterOfMassPosition(), inResult))
				{
				case ValidateResult.AcceptContact:
					// We're just accepting this one, nothing to do
					break;

				case ValidateResult.AcceptAllContactsForThisBodyPair:
					// Accept and stop calling the validate callback
					mValidateBodyPair = false;
					break;

				case ValidateResult.RejectContact:
					// Skip this contact
					return;

				case ValidateResult.RejectAllContactsForThisBodyPair:
					// Skip this and early out
					ForceEarlyOut();
					return;
				}
			}

			// Determine contact points
			// Perf: the C++ `ContactManifold manifold;` is uninitialised (its arrays empty) and every other field is written below before it is read;
			// ContactManifold is unmanaged, so it is not zeroed (2 KB) here either
			ContactManifold manifold;
			System.Runtime.CompilerServices.Unsafe.SkipInit(out manifold);
			manifold.mRelativeContactPointsOn1.InitUninitialized();
			manifold.mRelativeContactPointsOn2.InitUninitialized();
			manifold.mBaseOffset = mBody1.GetCenterOfMassPosition();
			ref readonly PhysicsSettings settings = ref mSystem.mPhysicsSettings;
			ManifoldBetweenTwoFaces(inResult.mContactPointOn1, inResult.mContactPointOn2, inResult.mPenetrationAxis, settings.mSpeculativeContactDistance + settings.mManifoldTolerance, inResult.mShape1Face, inResult.mShape2Face, ref manifold.mRelativeContactPointsOn1, ref manifold.mRelativeContactPointsOn2
#if JPH_DEBUG_RENDERER
				, manifold.mBaseOffset
#endif
				);

			// Calculate normal
			manifold.mWorldSpaceNormal = inResult.mPenetrationAxis.Normalized();

			// Store penetration depth
			manifold.mPenetrationDepth = inResult.mPenetrationDepth;

			// Prune if we have more than 4 points
			if (manifold.mRelativeContactPointsOn1.size() > 4)
				PruneContactPoints(manifold.mWorldSpaceNormal, ref manifold.mRelativeContactPointsOn1, ref manifold.mRelativeContactPointsOn2
#if JPH_DEBUG_RENDERER
					, manifold.mBaseOffset
#endif
					);

			// Set other properties
			manifold.mSubShapeID1 = inResult.mSubShapeID1;
			manifold.mSubShapeID2 = inResult.mSubShapeID2;

			// Actually add the contact points to the manager
			mSystem.mContactManager.AddContactConstraint(mContactAllocator, ref mLinkAndActivateBodies, mBodyPairHandle, mBody1, mBody2, manifold);
		}

		public PhysicsSystem mSystem;
		public ContactConstraintManager.ContactAllocator mContactAllocator;
		public Body mBody1;
		public Body mBody2;
		public unsafe void* mBodyPairHandle;
		public bool mValidateBodyPair = true;
		public bool mLinkAndActivateBodies = true;
	}

	/// <summary>
	/// Perf: the reusable objects ProcessBodyPair needs for one pair. The C++ has them on the stack; here they are classes, so each job keeps
	/// one of each in its body pair callback (or job local) and passes the state in, which avoids a thread static lookup per body pair.
	/// Acquire takes the object out of its slot while it is in use (a nested call allocates a fresh one) and puts it into the state
	/// the constructor gives; Release returns it, dropping its references.
	/// </summary>
	private sealed class ProcessBodyPair_State
	{
		// Perf: the slots keep their object for good and a flag says whether it is in use. Taking the object out of the slot and putting it back is
		// a reference store into a heap object, a write barrier call each time; a flag is a plain byte store. The helpers are inlined into
		// ProcessBodyPair, which the source's stack objects cost nothing in.
		[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
		public ProcessBodyPair_ReductionCollideShapeCollector AcquireCollector(PhysicsSystem inSystem, Body inBody1, Body inBody2)
		{
			ProcessBodyPair_ReductionCollideShapeCollector? collector = mCollector;
			if (collector == null)
			{
				// First use: the object stays in the slot, in use
				collector = new ProcessBodyPair_ReductionCollideShapeCollector(inSystem, inBody1, inBody2);
				mCollector = collector;
				mCollectorInUse = true;
				return collector;
			}
			if (mCollectorInUse)
				return new ProcessBodyPair_ReductionCollideShapeCollector(inSystem, inBody1, inBody2); // nested call
			mCollectorInUse = true;
			collector.Reinitialize(inSystem, inBody1, inBody2);
			return collector;
		}

		[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
		public void Release(ProcessBodyPair_ReductionCollideShapeCollector inCollector)
		{
			inCollector.ClearReferences();
			// A collector from a nested call is not the one in the slot and is dropped
			if (ReferenceEquals(inCollector, mCollector))
				mCollectorInUse = false;
		}

		[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
		public SimShapeFilterWrapper AcquireShapeFilter(SimShapeFilter? inFilter, Body inBody1)
		{
			SimShapeFilterWrapper? wrapper = mShapeFilter;
			if (wrapper == null)
			{
				wrapper = new SimShapeFilterWrapper(inFilter, inBody1);
				mShapeFilter = wrapper;
				mShapeFilterInUse = true;
				return wrapper;
			}
			if (mShapeFilterInUse)
				return new SimShapeFilterWrapper(inFilter, inBody1); // nested call
			mShapeFilterInUse = true;
			wrapper.Reinitialize(inFilter, inBody1);
			return wrapper;
		}

		[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
		public void Release(SimShapeFilterWrapper inWrapper)
		{
			inWrapper.ClearReferences();
			if (ReferenceEquals(inWrapper, mShapeFilter))
				mShapeFilterInUse = false;
		}

		private ProcessBodyPair_ReductionCollideShapeCollector? mCollector;
		private SimShapeFilterWrapper? mShapeFilter;
		private bool mCollectorInUse;
		private bool mShapeFilterInUse;
	}

	/// <summary>
	/// Process narrow phase for a single body pair
	/// </summary>
	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
	private unsafe void ProcessBodyPair(ContactConstraintManager.ContactAllocator ioContactAllocator, in BodyPair inBodyPair, ProcessBodyPair_State ioState)
	{
		// Fetch body pair
		Body body1 = mBodyManager.GetBody(inBodyPair.mBodyA);
		Body body2 = mBodyManager.GetBody(inBodyPair.mBodyB);
		JPH.Assert(body1.IsActive());

		// Validates that a body that is sleeping has zero velocity.
#if JPH_ENABLE_ASSERTS
		body2.ValidateMotion();
#endif

		// Check for soft bodies
		if (body2.IsSoftBody())
		{
			// If the 2nd body is a soft body and not active, we activate it now
			if (!body2.IsActive())
				mBodyManager.ActivateBodies(new ReadOnlySpan<BodyID>(in inBodyPair.mBodyB));

			// Soft body processing is done later in the pipeline
			return;
		}

		// Ensure that body1 has the higher motion type (i.e. dynamic trumps kinematic), this ensures that we do the collision detection in the space of a moving body,
		// which avoids accuracy problems when testing a very large static object against a small dynamic object
		// Ensure that body1 id < body2 id when motion types are the same.
		if (body1.GetMotionType() < body2.GetMotionType()
			|| (body1.GetMotionType() == body2.GetMotionType() && inBodyPair.mBodyB < inBodyPair.mBodyA))
			(body1, body2) = (body2, body1);

		// Check if the contact points from the previous frame are reusable and if so copy them
		bool pair_handled = false;
		if (mPhysicsSettings.mUseBodyPairContactCache && !(body1.IsCollisionCacheInvalid() || body2.IsCollisionCacheInvalid()))
			mContactManager.GetContactsFromCache(ioContactAllocator, body1, body2, out pair_handled);

		// If the cache hasn't handled this body pair do actual collision detection
		if (!pair_handled)
		{

			// Create entry in the cache for this body pair
			// Needs to happen irrespective if we found a collision or not (we want to remember that no collision was found too)
			void* body_pair_handle = mContactManager.AddBodyPair(ioContactAllocator, body1, body2);
			if (body_pair_handle == null)
				return; // Out of cache space

			// Create the query settings
			CollideShapeSettings settings = new CollideShapeSettings();
			settings.mCollectFacesMode = ECollectFacesMode.CollectFaces;
			settings.mActiveEdgeMode = mPhysicsSettings.mCheckActiveEdges ? EActiveEdgeMode.CollideOnlyWithActive : EActiveEdgeMode.CollideWithAll;
			settings.mMaxSeparationDistance = body1.IsSensor() || body2.IsSensor() ? 0.0f : mPhysicsSettings.mSpeculativeContactDistance;
			settings.mActiveEdgeMovementDirection = body1.GetLinearVelocity() - body2.GetLinearVelocity();
			settings.mInternalEdgeRemovalVertexToleranceSq = mPhysicsSettings.mInternalEdgeRemovalVertexToleranceSq;

			// Create shape filter
			// Perf: reused per-thread instance instead of a new wrapper and default filter per body pair, see sAcquire
			SimShapeFilterWrapper shape_filter = ioState.AcquireShapeFilter(mSimShapeFilter, body1);
			shape_filter.SetBody2(body2);

			// Get transforms relative to body1
			RVec3 offset = body1.GetCenterOfMassPosition();
			Mat44 transform1 = Mat44.sRotation(body1.GetRotation());
			Mat44 transform2 = body2.GetCenterOfMassTransform().PostTranslated(-offset).ToMat44();

			if (mPhysicsSettings.mUseManifoldReduction				// Check global flag
				&& body1.GetUseManifoldReductionWithBody(body2))	// Check body flag
			{
				// Version WITH contact manifold reduction

				// Perf: reused per-thread instance instead of a new 67 KB object per body pair, see sAcquire
				ProcessBodyPair_ReductionCollideShapeCollector collector = ioState.AcquireCollector(this, body1, body2);

				// Perform collision detection between the two shapes
				// Perf: the C++ std::function holds the default function and the call is cheap; a C# delegate to a static method goes through a thunk, so call the default directly
				if (mSimCollideBodyVsBodyIsDefault)
					sDefaultSimCollideBodyVsBody(body1, body2, transform1, transform2, ref settings, collector, shape_filter.GetFilter());
				else
					mSimCollideBodyVsBody(body1, body2, transform1, transform2, ref settings, collector, shape_filter.GetFilter());

				// Add the contacts
				bool link_and_activate_bodies = true;
				// The source modifies the manifolds through a reference to their base type ContactManifold. The base members are repeated in the derived struct, which is modified in place and converted when passed on
				foreach (ref ProcessBodyPair_MyManifold manifold in collector.mManifolds.AsSpan())
				{
					// Normalize the normal (is a sum of all normals from merged manifolds)
					manifold.mWorldSpaceNormal = manifold.mWorldSpaceNormal.Normalized();

					// If we still have too many points, prune them now
					if (manifold.mRelativeContactPointsOn1.size() > 4)
						PruneContactPoints(manifold.mWorldSpaceNormal, ref manifold.mRelativeContactPointsOn1, ref manifold.mRelativeContactPointsOn2
#if JPH_DEBUG_RENDERER
							, manifold.mBaseOffset
#endif
							);

					// Actually add the contact points to the manager
					// Perf: the C++ passes the MyManifold as a reference to its ContactManifold base. MyManifold starts with exactly the
					// fields of ContactManifold in the same order (both unmanaged, sequential layout), so it is viewed as one in place
					// instead of being converted into a 2 KB temporary.
					JPH.Assert(System.Runtime.CompilerServices.Unsafe.ByteOffset(ref System.Runtime.CompilerServices.Unsafe.As<ProcessBodyPair_MyManifold, byte>(ref manifold), ref System.Runtime.CompilerServices.Unsafe.As<ContactPoints, byte>(ref manifold.mRelativeContactPointsOn2))
						== System.Runtime.CompilerServices.Unsafe.ByteOffset(ref System.Runtime.CompilerServices.Unsafe.As<ProcessBodyPair_MyManifold, byte>(ref manifold), ref System.Runtime.CompilerServices.Unsafe.As<ContactPoints, byte>(ref System.Runtime.CompilerServices.Unsafe.As<ProcessBodyPair_MyManifold, ContactManifold>(ref manifold).mRelativeContactPointsOn2)));
					mContactManager.AddContactConstraint(ioContactAllocator, ref link_and_activate_bodies, body_pair_handle, body1, body2, System.Runtime.CompilerServices.Unsafe.As<ProcessBodyPair_MyManifold, ContactManifold>(ref manifold));
				}

				// Perf: end of the C++ collector's scope, see sAcquire
				ioState.Release(collector);
			}
			else
			{
				// Version WITHOUT contact manifold reduction

				ProcessBodyPair_NonReductionCollideShapeCollector collector = new ProcessBodyPair_NonReductionCollideShapeCollector(this, ioContactAllocator, body1, body2, body_pair_handle);

				// Perform collision detection between the two shapes
				// Perf: the C++ std::function holds the default function and the call is cheap; a C# delegate to a static method goes through a thunk, so call the default directly
				if (mSimCollideBodyVsBodyIsDefault)
					sDefaultSimCollideBodyVsBody(body1, body2, transform1, transform2, ref settings, collector, shape_filter.GetFilter());
				else
					mSimCollideBodyVsBody(body1, body2, transform1, transform2, ref settings, collector, shape_filter.GetFilter());
			}

			// Perf: end of the C++ shape filter's scope, see sAcquire
			ioState.Release(shape_filter);
		}
	}

	/// <summary>
	/// This helper batches up bodies that need to put to sleep to avoid contention on the activation mutex
	/// </summary>
	private unsafe ref struct BodiesToSleep
	{
		public const int cBodiesToSleepSize = 512;
		public const int cMaxBodiesToPutInBuffer = 128;

		public BodiesToSleep(BodyManager inBodyManager, BodyID* inBodiesToSleepBuffer)
		{
			mBodyManager = inBodyManager;
			mBodiesToSleepBuffer = inBodiesToSleepBuffer;
			mBodiesToSleepCur = inBodiesToSleepBuffer;
		}

		public void Dispose()
		{
			// Flush the bodies to sleep buffer
			int num_bodies_in_buffer = (int)(mBodiesToSleepCur - mBodiesToSleepBuffer);
			if (num_bodies_in_buffer > 0)
				mBodyManager.DeactivateBodies(new ReadOnlySpan<BodyID>(mBodiesToSleepBuffer, num_bodies_in_buffer));
		}

		public void PutToSleep(BodyID* inBegin, BodyID* inEnd)
		{
			int num_bodies_to_sleep = (int)(inEnd - inBegin);
			if (num_bodies_to_sleep > cMaxBodiesToPutInBuffer)
			{
				// Too many bodies, deactivate immediately
				mBodyManager.DeactivateBodies(new ReadOnlySpan<BodyID>(inBegin, num_bodies_to_sleep));
			}
			else
			{
				// Check if there's enough space in the bodies to sleep buffer
				int num_bodies_in_buffer = (int)(mBodiesToSleepCur - mBodiesToSleepBuffer);
				if (num_bodies_in_buffer + num_bodies_to_sleep > cBodiesToSleepSize)
				{
					// Flush the bodies to sleep buffer
					mBodyManager.DeactivateBodies(new ReadOnlySpan<BodyID>(mBodiesToSleepBuffer, num_bodies_in_buffer));
					mBodiesToSleepCur = mBodiesToSleepBuffer;
				}

				// Copy the bodies in the buffer
				new ReadOnlySpan<BodyID>(inBegin, num_bodies_to_sleep).CopyTo(new Span<BodyID>(mBodiesToSleepCur, num_bodies_to_sleep));
				mBodiesToSleepCur += num_bodies_to_sleep;
			}
		}

		private BodyManager mBodyManager;
		private BodyID* mBodiesToSleepBuffer;
		private BodyID* mBodiesToSleepCur;
	}

	/// <summary>
	/// Called at the end of JobSolveVelocityConstraints to check if bodies need to go to sleep and to update their bounding box in the broadphase
	/// </summary>
	private unsafe void CheckSleepAndUpdateBounds(uint32 inIslandIndex, PhysicsUpdateContext ioContext, in PhysicsUpdateContext.Step ioStep, ref BodiesToSleep ioBodiesToSleep)
	{
		// Get the bodies that belong to this island
		BodyID* bodies_begin, bodies_end;
		mIslandBuilder.GetBodiesInIsland(inIslandIndex, out bodies_begin, out bodies_end);

		// Only check sleeping in the last step
		// Also resets force and torque used during the apply gravity phase
		if (ioStep.mIsLast)
		{
			// static_assert(int(ECanSleep::CannotSleep) == 0 && int(ECanSleep::CanSleep) == 1, "Loop below makes this assumption");
			int all_can_sleep = mPhysicsSettings.mAllowSleeping ? (int)ECanSleep.CanSleep : (int)ECanSleep.CannotSleep;

			float time_before_sleep = mPhysicsSettings.mTimeBeforeSleep;
			float max_movement = mPhysicsSettings.mPointVelocitySleepThreshold * time_before_sleep;

			for (BodyID* body_id = bodies_begin; body_id < bodies_end; ++body_id)
			{
				Body body = mBodyManager.GetBody(*body_id);

				// Update bounding box
				body.CalculateWorldSpaceBoundsInternal();

				// Update sleeping
				all_can_sleep &= (int)body.UpdateSleepStateInternal(ioContext.mStepDeltaTime, max_movement, time_before_sleep);

				// Reset force and torque
				MotionProperties mp = body.GetMotionProperties();
				mp.ResetForce();
				mp.ResetTorque();
			}

			// If all bodies indicate they can sleep we can deactivate them
			if (all_can_sleep == (int)ECanSleep.CanSleep)
				ioBodiesToSleep.PutToSleep(bodies_begin, bodies_end);
		}
		else
		{
			// Update bounding box only for all other steps
			for (BodyID* body_id = bodies_begin; body_id < bodies_end; ++body_id)
			{
				Body body = mBodyManager.GetBody(*body_id);
				body.CalculateWorldSpaceBoundsInternal();
			}
		}

		// Notify broadphase of changed objects
		// Note: Shuffles the BodyID's around!!!
		mBroadPhase.NotifyBodiesAABBChanged(new Span<BodyID>(bodies_begin, (int)(bodies_end - bodies_begin)), false);
	}

	/// <summary>
	/// Helper function that solves the velocity of a CCD contact
	/// </summary>
	private static void sSolveCCDContact(Body ioBody1, float inInvM1, Mat44Arg inInvI1, Vec3Arg inR1PlusU, Body ioBody2, Vec3Arg inR2, Vec3Arg inContactNormal, float inNormalVelocityBias, Vec3Arg inFrictionDirection, in ContactSettings inContactSettings, EMotionType Type2)
	{
		MotionProperties body_mp = ioBody1.GetMotionProperties();

		// Get inverse mass of body 2
		float inv_m2;
		Mat44 inv_i2;
		if (Type2 == EMotionType.Dynamic)
		{
			inv_m2 = inContactSettings.mInvMassScale2 * ioBody2.GetMotionPropertiesUnchecked().GetInverseMassUnchecked();
			inv_i2 = inContactSettings.mInvInertiaScale2 * ioBody2.GetInverseInertia();
		}
		else
		{
			inv_m2 = 0.0f;
			inv_i2 = Mat44.sZero();
		}

		// Get velocities
		Vec3 linear_velocity1 = body_mp.GetLinearVelocity();
		Vec3 angular_velocity1 = body_mp.GetAngularVelocity();
		Vec3 linear_velocity2, angular_velocity2;
		if (Type2 != EMotionType.Static)
		{
			MotionProperties body2_mp = ioBody2.GetMotionPropertiesUnchecked();
			linear_velocity2 = body2_mp.GetLinearVelocity();
			angular_velocity2 = body2_mp.GetAngularVelocity();
		}
		else
		{
			linear_velocity2 = Vec3.sZero();
			angular_velocity2 = Vec3.sZero();
		}

		// Solve contact constraint
		// ContactConstraintPart<EMotionType::Dynamic, EMotionType::Dynamic>: the non-type template arguments are passed as the trailing parameters Type1 and Type2 of each method that takes them
		ContactConstraintPart contact_constraint = new ContactConstraintPart();
		contact_constraint.SetTotalLambda(0.0f);
		contact_constraint.CalculateConstraintProperties(inInvM1, inInvI1, inR1PlusU, inv_m2, inv_i2, inR2, inContactNormal, EMotionType.Dynamic, EMotionType.Dynamic, inNormalVelocityBias);
		contact_constraint.SolveVelocityConstraint(ref linear_velocity1, ref angular_velocity1, ref linear_velocity2, ref angular_velocity2, inInvM1, inv_m2, inContactNormal, -FLT_MAX, FLT_MAX, EMotionType.Dynamic, EMotionType.Dynamic);

		// Apply friction
		if (inContactSettings.mCombinedFriction > 0.0f)
		{
			// Calculate friction direction by removing normal velocity from the relative velocity
			float friction_direction_len_sq = inFrictionDirection.LengthSq();
			if (friction_direction_len_sq > 1.0e-12f)
			{
				// Normalize friction direction
				Vec3 friction_direction = inFrictionDirection / Sqrt(friction_direction_len_sq);

				// Calculate max friction impulse
				float max_lambda_f = inContactSettings.mCombinedFriction * contact_constraint.GetTotalLambda();

				// ContactConstraintPart<EMotionType::Dynamic, EMotionType::Dynamic>: see above
				ContactConstraintPart friction = new ContactConstraintPart();
				friction.SetTotalLambda(0.0f);
				friction.CalculateConstraintProperties(inInvM1, inInvI1, inR1PlusU, inv_m2, inv_i2, inR2, friction_direction, EMotionType.Dynamic, EMotionType.Dynamic, 0.0f);
				friction.SolveVelocityConstraint(ref linear_velocity1, ref angular_velocity1, ref linear_velocity2, ref angular_velocity2, inInvM1, inv_m2, friction_direction, -max_lambda_f, max_lambda_f, EMotionType.Dynamic, EMotionType.Dynamic);
			}
		}

		// Write back velocities
		body_mp.SetLinearVelocityClamped(linear_velocity1);
		body_mp.SetAngularVelocityClamped(angular_velocity1);
		if (Type2 != EMotionType.Static)
		{
			MotionProperties body2_mp = ioBody2.GetMotionProperties();
			body2_mp.SetLinearVelocityClamped(linear_velocity2);
			body2_mp.SetAngularVelocityClamped(angular_velocity2);
		}
	}

	/// <summary>
	/// Number of constraints to process at once in JobDetermineActiveConstraints
	/// </summary>
	private const int cDetermineActiveConstraintsBatchSize = 64;

	/// <summary>
	/// Number of constraints to process at once in JobSetupVelocityConstraints, we want a low number of threads working on this so we take fairly large batches
	/// </summary>
	private const int cSetupVelocityConstraintsBatchSize = 256;

	/// <summary>
	/// Number of bodies to process at once in JobApplyGravity
	/// </summary>
	private const int cApplyGravityBatchSize = 64;

	/// <summary>
	/// Number of active bodies to test for collisions per batch
	/// </summary>
	private const int cActiveBodiesBatchSize = 16;

	/// <summary>
	/// Number of active bodies to integrate velocities for
	/// </summary>
	private const int cIntegrateVelocityBatchSize = 64;

	/// <summary>
	/// Number of contacts that need to be queued before another narrow phase job is started
	/// </summary>
	private const int cNarrowPhaseBatchSize = 16;

	/// <summary>
	/// Number of continuous collision shape casts that need to be queued before another job is started
	/// </summary>
	private const int cNumCCDBodiesPerJob = 4;

	/// <summary>
	/// Broadphase layer filter that decides if two objects can collide
	/// </summary>
	private ObjectVsBroadPhaseLayerFilter? mObjectVsBroadPhaseLayerFilter = null;

	/// <summary>
	/// Object layer filter that decides if two objects can collide
	/// </summary>
	private ObjectLayerPairFilter? mObjectLayerPairFilter = null;

	/// <summary>
	/// The body manager keeps track which bodies are in the simulation
	/// </summary>
	private BodyManager mBodyManager = new BodyManager();

	/// <summary>
	/// Body locking interfaces
	/// </summary>
	private BodyLockInterfaceNoLock mBodyLockInterfaceNoLock;
	private BodyLockInterfaceLocking mBodyLockInterfaceLocking;

	/// <summary>
	/// Body interfaces
	/// </summary>
	private BodyInterface mBodyInterfaceNoLock = new BodyInterface();
	private BodyInterface mBodyInterfaceLocking = new BodyInterface();

	/// <summary>
	/// Narrow phase query interface
	/// </summary>
	private NarrowPhaseQuery mNarrowPhaseQueryNoLock = new NarrowPhaseQuery();
	private NarrowPhaseQuery mNarrowPhaseQueryLocking = new NarrowPhaseQuery();

	/// <summary>
	/// The broadphase does quick collision detection between body pairs
	/// </summary>
	private BroadPhase? mBroadPhase = null;

	/// <summary>
	/// The soft body contact listener
	/// </summary>
	private SoftBodyContactListener? mSoftBodyContactListener = null;

	/// <summary>
	/// The shape filter that is used to filter out sub shapes during simulation
	/// </summary>
	private SimShapeFilter? mSimShapeFilter = null;

	/// <summary>
	/// The collision function that is used to collide two shapes during simulation
	/// </summary>
	private SimCollideBodyVsBody mSimCollideBodyVsBody = sDefaultSimCollideBodyVsBody;
	private bool mSimCollideBodyVsBodyIsDefault = true;

	/// <summary>
	/// Simulation settings
	/// </summary>
	private PhysicsSettings mPhysicsSettings = new PhysicsSettings();

	/// <summary>
	/// The contact manager resolves all contacts during a simulation step
	/// </summary>
	private ContactConstraintManager mContactManager;

	/// <summary>
	/// All non-contact constraints
	/// </summary>
	private ConstraintManager mConstraintManager;

	/// <summary>
	/// Keeps track of connected bodies and builds islands for multithreaded velocity/position update
	/// </summary>
	private IslandBuilder mIslandBuilder = new IslandBuilder();

	/// <summary>
	/// Will split large islands into smaller groups of bodies that can be processed in parallel
	/// </summary>
	private LargeIslandSplitter mLargeIslandSplitter = new LargeIslandSplitter();

	/// <summary>Port: pinned CCD body array of a finished step, reused by the next step (see JobPreIntegrateVelocity)</summary>
	private PhysicsUpdateContext.Step.CCDBody[]? mCCDBodiesCache;

	/// <summary>
	/// Mutex protecting mStepListeners
	/// </summary>
	private Lock mStepListenersMutex = new Lock();

	/// <summary>
	/// List of physics step listeners
	/// </summary>
	// using StepListeners = Array<PhysicsStepListener *>;
	private List<PhysicsStepListener> mStepListeners = new List<PhysicsStepListener>();

	/// <summary>
	/// This is the global gravity vector
	/// </summary>
	private Vec3 mGravity = new Vec3(0, -9.81f, 0);

	/// <summary>
	/// Previous frame's delta time of one sub step to allow scaling previous frame's constraint impulses
	/// </summary>
	private float mPreviousStepDeltaTime = 0.0f;

	// Port: the steps of the update in progress, reused across updates (see PhysicsUpdateContext); only Update uses it
	private readonly List<PhysicsUpdateContext.Step> mUpdateSteps = new List<PhysicsUpdateContext.Step>();

	// The lambda that sorts CCD bodies on fraction, as a struct so that QuickSort is compiled for it (see ILess)
	private readonly unsafe struct CCDBodies_Less : ILess<nint>
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public bool Invoke(nint inBody1, nint inBody2)
		{
			if (((PhysicsUpdateContext.Step.CCDBody*)inBody1)->mFractionPlusSlop != ((PhysicsUpdateContext.Step.CCDBody*)inBody2)->mFractionPlusSlop)
				return ((PhysicsUpdateContext.Step.CCDBody*)inBody1)->mFractionPlusSlop < ((PhysicsUpdateContext.Step.CCDBody*)inBody2)->mFractionPlusSlop;

			return ((PhysicsUpdateContext.Step.CCDBody*)inBody1)->mBodyID1 < ((PhysicsUpdateContext.Step.CCDBody*)inBody2)->mBodyID1;
		}
	}

	// operator < of BodyID as a comparer (see ILess)
	private readonly struct BodyID_Less : ILess<BodyID>
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public bool Invoke(BodyID inLHS, BodyID inRHS) => inLHS < inRHS;
	}
}
