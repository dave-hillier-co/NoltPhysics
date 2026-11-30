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

	public void Dispose() =>
		// Remove broadphase
		// delete mBroadPhase;
		(mBroadPhase as IDisposable)?.Dispose();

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
	public void Init(uint maxBodies, uint numBodyMutexes, uint maxBodyPairs, uint maxContactConstraints, BroadPhaseLayerInterface broadPhaseLayerInterface, ObjectVsBroadPhaseLayerFilter objectVsBroadPhaseLayerFilter, ObjectLayerPairFilter objectLayerPairFilter)
	{
		// Clamp max bodies
		uint max_bodies = (cMaxBodiesLimit < maxBodies ? cMaxBodiesLimit : maxBodies);
		JPH.Assert(max_bodies == maxBodies, "Cannot support this many bodies!");

		mObjectVsBroadPhaseLayerFilter = objectVsBroadPhaseLayerFilter;
		mObjectLayerPairFilter = objectLayerPairFilter;

		// Initialize body manager
		mBodyManager.Init(max_bodies, numBodyMutexes, broadPhaseLayerInterface);

		// Create broadphase
		mBroadPhase = new BroadPhaseQuadTree();
		mBroadPhase.Init(mBodyManager, broadPhaseLayerInterface);

		// Init contact constraint manager
		mContactManager.Init(maxBodyPairs, maxContactConstraints);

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
	public void SetBodyActivationListener(BodyActivationListener? listener) => mBodyManager.SetBodyActivationListener(listener);
	public BodyActivationListener? GetBodyActivationListener() => mBodyManager.GetBodyActivationListener();

	/// <summary>
	/// Listener that is notified whenever a contact point between two bodies is added/updated/removed.
	/// You can't change contact listener during PhysicsSystem::Update but it can be changed at any other time.
	/// </summary>
	public void SetContactListener(ContactListener? listener) => mContactManager.SetContactListener(listener);
	public ContactListener? GetContactListener() => mContactManager.GetContactListener();

	/// <summary>
	/// Listener that is notified whenever a contact point between a soft body and another body
	/// </summary>
	public void SetSoftBodyContactListener(SoftBodyContactListener? listener) => mSoftBodyContactListener = listener;
	public SoftBodyContactListener? GetSoftBodyContactListener() => mSoftBodyContactListener;

	/// <summary>
	/// Set the function that combines the friction of two bodies and returns it
	/// Default method is the geometric mean: sqrt(friction1 * friction2).
	/// </summary>
	public unsafe void SetCombineFriction(delegate*<Body, in SubShapeID, Body, in SubShapeID, float> combineFriction) => mContactManager.SetCombineFriction(combineFriction);
	public unsafe delegate*<Body, in SubShapeID, Body, in SubShapeID, float> GetCombineFriction() => mContactManager.GetCombineFriction();

	/// <summary>
	/// Set the function that combines the restitution of two bodies and returns it
	/// Default method is max(restitution1, restitution1)
	/// </summary>
	public unsafe void SetCombineRestitution(delegate*<Body, in SubShapeID, Body, in SubShapeID, float> combineRestitution) => mContactManager.SetCombineRestitution(combineRestitution);
	public unsafe delegate*<Body, in SubShapeID, Body, in SubShapeID, float> GetCombineRestitution() => mContactManager.GetCombineRestitution();

	/// <summary>
	/// Set/get the shape filter that will be used during simulation. This can be used to exclude shapes within a body from colliding with each other.
	/// E.g. if you have a high detail and a low detail collision model, you can attach them to the same body in a StaticCompoundShape and use the ShapeFilter
	/// to exclude the high detail collision model when simulating and exclude the low detail collision model when casting rays. Note that in this case
	/// you would need to pass the inverse of inShapeFilter to the CastRay function. Pass a nullptr to disable the shape filter.
	/// The PhysicsSystem does not own the ShapeFilter, make sure it stays alive during the lifetime of the PhysicsSystem.
	/// </summary>
	public void SetSimShapeFilter(SimShapeFilter? shapeFilter) => mSimShapeFilter = shapeFilter;
	public SimShapeFilter? GetSimShapeFilter() => mSimShapeFilter;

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
	public delegate void SimCollideBodyVsBody(Body body1, Body body2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, ref CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter);

	/// <summary>
	/// Advanced use only: Set the function that will be used to collide two bodies during simulation.
	/// This function is expected to eventually call CollideShapeCollector::AddHit all contact points between the shapes of body 1 and 2 in their given transforms.
	/// </summary>
	public void SetSimCollideBodyVsBody(SimCollideBodyVsBody bodyVsBody)
	{
		mSimCollideBodyVsBody = bodyVsBody;
		mSimCollideBodyVsBodyIsDefault = bodyVsBody == sDefaultSimCollideBodyVsBody; // Port: see ProcessBodyPair
	}
	public SimCollideBodyVsBody GetSimCollideBodyVsBody() => mSimCollideBodyVsBody;

	/// <summary>
	/// Advanced use only: Default function that is used to collide two bodies during simulation.
	/// </summary>
	public static void sDefaultSimCollideBodyVsBody(Body body1, Body body2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, ref CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
	{
		SubShapeIDCreator part1 = new(), part2 = new();

		if (body1.GetEnhancedInternalEdgeRemovalWithBody(body2))
		{
			// Collide with enhanced internal edge removal
			collideShapeSettings.mActiveEdgeMode = EActiveEdgeMode.CollideWithAll;
			InternalEdgeRemovingCollector.sCollideShapeVsShape(body1.GetShape(), body2.GetShape(), Vec3.sOne(), Vec3.sOne(), centerOfMassTransform1, centerOfMassTransform2, part1, part2, collideShapeSettings, ref collector, shapeFilter
			);
		}
		else
		{
			// Regular collide
			CollisionDispatch.sCollideShapeVsShape(body1.GetShape(), body2.GetShape(), Vec3.sOne(), Vec3.sOne(), centerOfMassTransform1, centerOfMassTransform2, part1, part2, collideShapeSettings, collector, shapeFilter);
		}
	}

	/// <summary>
	/// Control the main constants of the physics simulation
	/// </summary>
	public void SetPhysicsSettings(in PhysicsSettings settings) { mPhysicsSettings = settings; mContactManager.SetPhysicsSettings(settings); }
	public ref readonly PhysicsSettings GetPhysicsSettings() => ref mPhysicsSettings;

	/// <summary>
	/// Access to the body interface. This interface allows to to create / remove bodies and to change their properties.
	/// </summary>
	// public const BodyInterface GetBodyInterface() { return mBodyInterfaceLocking; }
	public BodyInterface GetBodyInterface() => mBodyInterfaceLocking;

	/// <summary>
	/// Version that does not lock the bodies, use with great care!
	/// </summary>
	// public const BodyInterface GetBodyInterfaceNoLock() { return mBodyInterfaceNoLock; }
	public BodyInterface GetBodyInterfaceNoLock() => mBodyInterfaceNoLock;

	/// <summary>
	/// Access to the broadphase interface that allows coarse collision queries
	/// </summary>
	public BroadPhaseQuery GetBroadPhaseQuery() => mBroadPhase;

	/// <summary>
	/// Interface that allows fine collision queries against first the broad phase and then the narrow phase.
	/// </summary>
	public NarrowPhaseQuery GetNarrowPhaseQuery() => mNarrowPhaseQueryLocking;

	/// <summary>
	/// Version that does not lock the bodies, use with great care!
	/// </summary>
	public NarrowPhaseQuery GetNarrowPhaseQueryNoLock() => mNarrowPhaseQueryNoLock;

	/// <summary>
	/// Add constraint to the world
	/// </summary>
	public void AddConstraint(Constraint constraint) => mConstraintManager.Add(new Span<Constraint>(ref constraint));

	/// <summary>
	/// Remove constraint from the world
	/// </summary>
	public void RemoveConstraint(Constraint constraint) => mConstraintManager.Remove(new Span<Constraint>(ref constraint));

	/// <summary>
	/// Batch add constraints.
	/// </summary>
	public void AddConstraints(Span<Constraint> constraints) => mConstraintManager.Add(constraints);

	/// <summary>
	/// Batch remove constraints.
	/// </summary>
	public void RemoveConstraints(Span<Constraint> constraints) => mConstraintManager.Remove(constraints);

	/// <summary>
	/// Get a list of all constraints
	/// </summary>
	public Constraints GetConstraints() => mConstraintManager.GetConstraints();

	/// <summary>
	/// Optimize the broadphase, needed only if you've added many bodies prior to calling Update() for the first time.
	/// Don't call this every frame as PhysicsSystem::Update spreads out the same work over multiple frames.
	/// If you add many bodies through BodyInterface::AddBodiesPrepare/AddBodiesFinalize and if the bodies in a batch are
	/// in a roughly unoccupied space (e.g. a new level section) then a call to OptimizeBroadPhase is also not needed
	/// as batch adding creates an efficient bounding volume hierarchy.
	/// Don't call this function while bodies are being modified from another thread or use the locking BodyInterface to modify bodies.
	/// </summary>
	public void OptimizeBroadPhase() => mBroadPhase.Optimize();

	/// <summary>
	/// Adds a new step listener
	/// </summary>
	public void AddStepListener(PhysicsStepListener listener)
	{
		using var @lock = mStepListenersMutex.EnterScope();

		JPH.Assert(mStepListeners.IndexOf(listener) == -1);
		mStepListeners.Add(listener);
	}

	/// <summary>
	/// Removes a step listener
	/// </summary>
	public void RemoveStepListener(PhysicsStepListener listener)
	{
		using var @lock = mStepListenersMutex.EnterScope();

		// using StepListeners = Array<PhysicsStepListener *>; iterator is an index
		int i = mStepListeners.IndexOf(listener);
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
	public unsafe EPhysicsUpdateError Update(float deltaTime, int collisionSteps, TempAllocator tempAllocator, JobSystem jobSystem)
	{
		JPH.Assert(collisionSteps > 0);
		JPH.Assert(deltaTime >= 0.0f);

		// Sync point for the broadphase. This will allow it to do clean up operations without having any mutexes locked yet.
		mBroadPhase.FrameSync();

		// If there are no active bodies (and no step listener to wake them up) or there's no time delta
		uint32 numActiveRigidBodies = mBodyManager.GetNumActiveBodies(EBodyType.RigidBody);
		uint32 numActiveSoftBodies = mBodyManager.GetNumActiveBodies(EBodyType.SoftBody);
		if ((numActiveRigidBodies == 0 && numActiveSoftBodies == 0 && mStepListeners.Count == 0) || deltaTime <= 0.0f)
		{
			mBodyManager.LockAllBodies();

			// Update broadphase
			mBroadPhase.LockModifications();
			BroadPhase.UpdateState updateState = mBroadPhase.UpdatePrepare();
			mBroadPhase.UpdateFinalize(updateState);
			mBroadPhase.UnlockModifications();

			// If time has passed, call contact removal callbacks from contacts that existed in the previous update
			if (deltaTime > 0.0f)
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
		float stepDeltaTime = deltaTime / collisionSteps;
		float warmStartImpulseRatio = mPreviousStepDeltaTime > 0.0f ? (4.0f < stepDeltaTime / mPreviousStepDeltaTime ? 4.0f : stepDeltaTime / mPreviousStepDeltaTime) : 0.0f;
		mPreviousStepDeltaTime = stepDeltaTime;

		// Create the context used for passing information between jobs
		PhysicsUpdateContext context = new(tempAllocator, mUpdateSteps);
		context.mPhysicsSystem = this;
		context.mJobSystem = jobSystem;
		context.mBarrier = jobSystem.CreateBarrier();
		context.mBodyManager = mBodyManager;
		context.mIslandBuilder = mIslandBuilder;
		context.mStepDeltaTime = stepDeltaTime;
		context.mWarmStartImpulseRatio = warmStartImpulseRatio;
		context.mSteps.Resize(collisionSteps);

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
		int maxConcurrency = context.GetMaxConcurrency();

		// Calculate how many step listener jobs we spawn
		int numStepListenerJobs = mStepListeners.Count == 0 ? 0 : (1 < (maxConcurrency < (int)mStepListeners.Count / mPhysicsSettings.mStepListenersBatchSize / mPhysicsSettings.mStepListenerBatchesPerJob ? maxConcurrency : (int)mStepListeners.Count / mPhysicsSettings.mStepListenersBatchSize / mPhysicsSettings.mStepListenerBatchesPerJob) ? (maxConcurrency < (int)mStepListeners.Count / mPhysicsSettings.mStepListenersBatchSize / mPhysicsSettings.mStepListenerBatchesPerJob ? maxConcurrency : (int)mStepListeners.Count / mPhysicsSettings.mStepListenersBatchSize / mPhysicsSettings.mStepListenerBatchesPerJob) : 1);

		// Number of gravity jobs depends on the amount of active bodies.
		// Launch max 1 job per batch of active bodies
		// Leave 1 thread for update broadphase prepare and 1 for determine active constraints
		int numApplyGravityJobs = (1 < (maxConcurrency - 2 < ((int)numActiveRigidBodies + cApplyGravityBatchSize - 1) / cApplyGravityBatchSize ? maxConcurrency - 2 : ((int)numActiveRigidBodies + cApplyGravityBatchSize - 1) / cApplyGravityBatchSize) ? (maxConcurrency - 2 < ((int)numActiveRigidBodies + cApplyGravityBatchSize - 1) / cApplyGravityBatchSize ? maxConcurrency - 2 : ((int)numActiveRigidBodies + cApplyGravityBatchSize - 1) / cApplyGravityBatchSize) : 1);

		// Number of determine active constraints jobs to run depends on number of constraints.
		// Leave 1 thread for update broadphase prepare and 1 for apply gravity
		int numDetermineActiveConstraintsJobs = (1 < (maxConcurrency - 2 < ((int)mConstraintManager.GetNumConstraints() + cDetermineActiveConstraintsBatchSize - 1) / cDetermineActiveConstraintsBatchSize ? maxConcurrency - 2 : ((int)mConstraintManager.GetNumConstraints() + cDetermineActiveConstraintsBatchSize - 1) / cDetermineActiveConstraintsBatchSize) ? (maxConcurrency - 2 < ((int)mConstraintManager.GetNumConstraints() + cDetermineActiveConstraintsBatchSize - 1) / cDetermineActiveConstraintsBatchSize ? maxConcurrency - 2 : ((int)mConstraintManager.GetNumConstraints() + cDetermineActiveConstraintsBatchSize - 1) / cDetermineActiveConstraintsBatchSize) : 1);

		// Number of setup velocity constraints jobs to run depends on number of constraints.
		int numSetupVelocityConstraintsJobs = (1 < (maxConcurrency < ((int)mConstraintManager.GetNumConstraints() + cSetupVelocityConstraintsBatchSize - 1) / cSetupVelocityConstraintsBatchSize ? maxConcurrency : ((int)mConstraintManager.GetNumConstraints() + cSetupVelocityConstraintsBatchSize - 1) / cSetupVelocityConstraintsBatchSize) ? (maxConcurrency < ((int)mConstraintManager.GetNumConstraints() + cSetupVelocityConstraintsBatchSize - 1) / cSetupVelocityConstraintsBatchSize ? maxConcurrency : ((int)mConstraintManager.GetNumConstraints() + cSetupVelocityConstraintsBatchSize - 1) / cSetupVelocityConstraintsBatchSize) : 1);

		// Number of find collisions jobs to run depends on number of active bodies.
		// Note that when we have more than 1 thread, we always spawn at least 2 find collisions jobs so that the first job can wait for build islands from constraints
		// (which may activate additional bodies that need to be processed) while the second job can start processing collision work.
		int numFindCollisionsJobs = ((maxConcurrency == 1 ? 1 : 2) < (maxConcurrency < ((int)numActiveRigidBodies + cActiveBodiesBatchSize - 1) / cActiveBodiesBatchSize ? maxConcurrency : ((int)numActiveRigidBodies + cActiveBodiesBatchSize - 1) / cActiveBodiesBatchSize) ? (maxConcurrency < ((int)numActiveRigidBodies + cActiveBodiesBatchSize - 1) / cActiveBodiesBatchSize ? maxConcurrency : ((int)numActiveRigidBodies + cActiveBodiesBatchSize - 1) / cActiveBodiesBatchSize) : (maxConcurrency == 1 ? 1 : 2));

		// Number of integrate velocity jobs depends on number of active bodies.
		int numIntegrateVelocityJobs = (1 < (maxConcurrency < ((int)numActiveRigidBodies + cIntegrateVelocityBatchSize - 1) / cIntegrateVelocityBatchSize ? maxConcurrency : ((int)numActiveRigidBodies + cIntegrateVelocityBatchSize - 1) / cIntegrateVelocityBatchSize) ? (maxConcurrency < ((int)numActiveRigidBodies + cIntegrateVelocityBatchSize - 1) / cIntegrateVelocityBatchSize ? maxConcurrency : ((int)numActiveRigidBodies + cIntegrateVelocityBatchSize - 1) / cIntegrateVelocityBatchSize) : 1);

		{
			// Iterate over collision steps
			for (int stepIdx = 0; stepIdx < collisionSteps; ++stepIdx)
			{
				bool isFirstStep = stepIdx == 0;
				bool isLastStep = stepIdx == collisionSteps - 1;

				// The source lambdas capture step by reference. A ref local cannot be captured, so every lambda below binds step again from step_index (mSteps is not resized after this point)
				int stepIndex = stepIdx;
				ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[stepIdx];
				step.mContext = context;
				step.mIsFirst = isFirstStep;
				step.mIsLast = isLastStep;

				// Create job to do broadphase finalization
				// This job must finish before integrating velocities. Until then the positions will not be updated neither will bodies be added / removed.
				step.mUpdateBroadphaseFinalize = jobSystem.CreateJob("UpdateBroadPhaseFinalize", cColorUpdateBroadPhaseFinalize, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[stepIndex];
						// Validate that all find collision jobs have stopped
						JPH.Assert(Volatile.Read(ref step.mActiveFindCollisionJobs) == 0);

						// Finalize the broadphase update
						context.mPhysicsSystem.mBroadPhase.UpdateFinalize(step.mBroadPhaseUpdateState);

						// Signal that it is done
						step.mPreIntegrateVelocity.RemoveDependency();
					}, (uint)(numFindCollisionsJobs + 2)); // depends on: find collisions, broadphase prepare update, finish building jobs

				// The immediate jobs below are only immediate for the first step, the all finished job will kick them for the next step
				int previousStepDependencyCount = isFirstStep ? 0 : 1;

				// Start job immediately: Start the prepare broadphase
				// Must be done under body lock protection since the order is body locks then broadphase mutex
				// If this is turned around the RemoveBody call will hang since it locks in that order
				step.mBroadPhasePrepare = jobSystem.CreateJob("UpdateBroadPhasePrepare", cColorUpdateBroadPhasePrepare, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[stepIndex];
						// Prepare the broadphase update
						step.mBroadPhaseUpdateState = context.mPhysicsSystem.mBroadPhase.UpdatePrepare();

						// Now the finalize can run (if other dependencies are met too)
						step.mUpdateBroadphaseFinalize.RemoveDependency();
					}, (uint)previousStepDependencyCount);

				// This job will find all collisions
				step.mBodyPairQueues.resize(maxConcurrency);
				step.mMaxBodyPairsPerQueue = (uint)(mPhysicsSettings.mMaxInFlightBodyPairs / maxConcurrency);
				Volatile.Write(ref step.mActiveFindCollisionJobs, ~(uint32)0 >> (4 * 8 - numFindCollisionsJobs));
				step.mFindCollisions.resize(numFindCollisionsJobs);
				for (int i = 0; i < numFindCollisionsJobs; ++i)
				{
					// Build islands from constraints may activate additional bodies, so the first job will wait for this to finish in order to not miss any active bodies
					int numDepBuildIslandsFromConstraints = i == 0 ? 1 : 0;
					int iValue = i; // The source lambda captures i by value
					step.mFindCollisions[i] = jobSystem.CreateJob("FindCollisions", cColorFindCollisions, () =>
						{
							ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[stepIndex];
							step.mContext.mPhysicsSystem.JobFindCollisions(ref step, iValue);
						}, (uint)(numApplyGravityJobs + numDetermineActiveConstraintsJobs + 1 + numDepBuildIslandsFromConstraints)); // depends on: apply gravity, determine active constraints, finish building jobs, build islands from constraints
				}

				if (isFirstStep)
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
				step.mApplyGravity.resize(numApplyGravityJobs);
				jobSystem.CreateJobs("ApplyGravity", cColorApplyGravity, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[stepIndex];
						context.mPhysicsSystem.JobApplyGravity(context, ref step);

						JobHandle.sRemoveDependencies(ref step.mFindCollisions);
					},
					step.mApplyGravity.AsSpan(),
					(uint)(numStepListenerJobs > 0 ? numStepListenerJobs : previousStepDependencyCount)); // depends on: step listeners (or previous step if no step listeners)

				// This job will setup velocity constraints for non-collision constraints
				step.mSetupVelocityConstraints.resize(numSetupVelocityConstraintsJobs);
				jobSystem.CreateJobs("SetupVelocityConstraints", cColorSetupVelocityConstraints, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[stepIndex];
						context.mPhysicsSystem.JobSetupVelocityConstraints(context.mStepDeltaTime, ref step);

						JobHandle.sRemoveDependencies(ref step.mSolveVelocityConstraints);
					},
					step.mSetupVelocityConstraints.AsSpan(),
					(uint)(numDetermineActiveConstraintsJobs + 1)); // depends on: determine active constraints, finish building jobs

				// This job will build islands from constraints
				step.mBuildIslandsFromConstraints = jobSystem.CreateJob("BuildIslandsFromConstraints", cColorBuildIslandsFromConstraints, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[stepIndex];
						context.mPhysicsSystem.JobBuildIslandsFromConstraints(context, ref step);

						step.mFindCollisions[0].RemoveDependency(); // The first collisions job cannot start running until we've finished building islands and activated all bodies
						step.mFinalizeIslands.RemoveDependency();
					}, (uint)(numDetermineActiveConstraintsJobs + 1)); // depends on: determine active constraints, finish building jobs

				// This job determines active constraints
				step.mDetermineActiveConstraints.resize(numDetermineActiveConstraintsJobs);
				jobSystem.CreateJobs("DetermineActiveConstraints", cColorDetermineActiveConstraints, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[stepIndex];
						context.mPhysicsSystem.JobDetermineActiveConstraints(ref step);

						step.mBuildIslandsFromConstraints.RemoveDependency();

						// Kick these jobs last as they will use up all CPU cores leaving no space for the previous job, we prefer setup velocity constraints to finish first so we kick it first
						JobHandle.sRemoveDependencies(ref step.mSetupVelocityConstraints);
						JobHandle.sRemoveDependencies(ref step.mFindCollisions);
					},
					step.mDetermineActiveConstraints.AsSpan(),
					(uint)(numStepListenerJobs > 0 ? numStepListenerJobs : previousStepDependencyCount)); // depends on: step listeners (or previous step if no step listeners)

				// This job calls the step listeners
				step.mStepListeners.resize(numStepListenerJobs);
				jobSystem.CreateJobs("StepListeners", cColorStepListeners, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[stepIndex];
						// Call the step listeners
						context.mPhysicsSystem.JobStepListeners(ref step);

						// Kick apply gravity and determine active constraint jobs
						JobHandle.sRemoveDependencies(ref step.mApplyGravity);
						JobHandle.sRemoveDependencies(ref step.mDetermineActiveConstraints);
					},
					step.mStepListeners.AsSpan(),
					(uint)previousStepDependencyCount);

				// Unblock the previous step
				if (!isFirstStep)
					context.mSteps[stepIdx - 1].mStartNextStep.RemoveDependency();

				// This job will finalize the simulation islands
				step.mFinalizeIslands = jobSystem.CreateJob("FinalizeIslands", cColorFinalizeIslands, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[stepIndex];
						// Validate that all find collision jobs have stopped
						JPH.Assert(Volatile.Read(ref step.mActiveFindCollisionJobs) == 0);

						context.mPhysicsSystem.JobFinalizeIslands(context);

						JobHandle.sRemoveDependencies(ref step.mSolveVelocityConstraints);
						step.mBodySetIslandIndex.RemoveDependency();
					}, (uint)(numFindCollisionsJobs + 2)); // depends on: find collisions, build islands from constraints, finish building jobs

				// Unblock previous job
				// Note: technically we could release find collisions here but we don't want to because that could make them run before 'setup velocity constraints' which means that job won't have a thread left
				step.mBuildIslandsFromConstraints.RemoveDependency();

				// This job will call the contact removed callbacks
				step.mContactRemovedCallbacks = jobSystem.CreateJob("ContactRemovedCallbacks", cColorContactRemovedCallbacks, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[stepIndex];
						context.mPhysicsSystem.JobContactRemovedCallbacks(step);

						if (step.mStartNextStep != null && step.mStartNextStep.IsValid())
							step.mStartNextStep.RemoveDependency();
					}, 1); // depends on the find ccd contacts

				// This job will set the island index on each body (only used for debug drawing purposes)
				// It will also delete any bodies that have been destroyed in the last frame
				step.mBodySetIslandIndex = jobSystem.CreateJob("BodySetIslandIndex", cColorBodySetIslandIndex, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[stepIndex];
						context.mPhysicsSystem.JobBodySetIslandIndex();

						JobHandle.sRemoveDependencies(ref step.mSolvePositionConstraints);
					}, 2); // depends on: finalize islands, finish building jobs

				// Job to start the next collision step
				if (!isLastStep)
				{
					int nextStepIndex = stepIdx + 1; // The lambda below binds next_step again from this index, as it cannot capture a ref local
					step.mStartNextStep = jobSystem.CreateJob("StartNextStep", cColorStartNextStep, () =>
						{
							ref PhysicsUpdateContext.Step nextStep = ref CollectionsMarshal.AsSpan(context.mSteps)[nextStepIndex];
						#if DEBUG
							// Validate that the cached bounds are correct
							mBodyManager.ValidateActiveBodyBounds();
						#endif // JPH_DEBUG


							// Store the number of active bodies at the start of the step
							nextStep.mNumActiveBodiesAtStepStart = mBodyManager.GetNumActiveBodies(EBodyType.RigidBody);

							// Clear the large island splitter
							TempAllocator temp_allocator = nextStep.mContext.mTempAllocator;
							mLargeIslandSplitter.Reset(temp_allocator);

							// Clear the island builder
							mIslandBuilder.ResetIslands(temp_allocator);

							// Setup island builder
							mIslandBuilder.PrepareContactConstraints(mContactManager.GetMaxConstraints(), temp_allocator);

							// Restart the contact manager
							mContactManager.RecycleConstraintBuffer();

							// Kick the jobs of the next step (in the same order as the first step)
							nextStep.mBroadPhasePrepare.RemoveDependency();
							if (nextStep.mStepListeners.Count == 0)
							{
								// Kick the gravity and active constraints jobs immediately
								JobHandle.sRemoveDependencies(ref nextStep.mApplyGravity);
								JobHandle.sRemoveDependencies(ref nextStep.mDetermineActiveConstraints);
							}
							else
							{
								// Kick the step listeners job first
								JobHandle.sRemoveDependencies(ref nextStep.mStepListeners);
							}
						}, 3); // depends on: update soft bodies, contact removed callbacks, finish building the previous step
				}

				// This job will solve the velocity constraints
				step.mSolveVelocityConstraints.resize(maxConcurrency);
				jobSystem.CreateJobs("SolveVelocityConstraints", cColorSolveVelocityConstraints, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[stepIndex];
						context.mPhysicsSystem.JobSolveVelocityConstraints(context, ref step);

						step.mPreIntegrateVelocity.RemoveDependency();
					},
					step.mSolveVelocityConstraints.AsSpan(),
					(uint)(numSetupVelocityConstraintsJobs + 2)); // depends on: finalize islands, setup velocity constraints, finish building jobs.

				// We prefer setup velocity constraints to finish first so we kick it first
				JobHandle.sRemoveDependencies(ref step.mSetupVelocityConstraints);
				JobHandle.sRemoveDependencies(ref step.mFindCollisions);

				// Finalize islands is a dependency on find collisions so it can go last
				step.mFinalizeIslands.RemoveDependency();

				// This job will prepare the position update of all active bodies
				step.mPreIntegrateVelocity = jobSystem.CreateJob("PreIntegrateVelocity", cColorPreIntegrateVelocity, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[stepIndex];
						context.mPhysicsSystem.JobPreIntegrateVelocity(context, ref step);

						JobHandle.sRemoveDependencies(ref step.mIntegrateVelocity);
					}, (uint)(2 + maxConcurrency)); // depends on: broadphase update finalize, solve velocity constraints, finish building jobs.

				// Unblock previous jobs
				step.mUpdateBroadphaseFinalize.RemoveDependency();
				JobHandle.sRemoveDependencies(ref step.mSolveVelocityConstraints);

				// This job will update the positions of all active bodies
				step.mIntegrateVelocity.resize(numIntegrateVelocityJobs);
				jobSystem.CreateJobs("IntegrateVelocity", cColorIntegrateVelocity, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[stepIndex];
						context.mPhysicsSystem.JobIntegrateVelocity(context, ref step);

						step.mPostIntegrateVelocity.RemoveDependency();
					},
					step.mIntegrateVelocity.AsSpan(),
					2); // depends on: pre integrate velocity, finish building jobs.

				// Unblock previous job
				step.mPreIntegrateVelocity.RemoveDependency();

				// This job will finish the position update of all active bodies
				step.mPostIntegrateVelocity = jobSystem.CreateJob("PostIntegrateVelocity", cColorPostIntegrateVelocity, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[stepIndex];
						context.mPhysicsSystem.JobPostIntegrateVelocity(context, ref step);

						step.mResolveCCDContacts.RemoveDependency();
					}, (uint)(numIntegrateVelocityJobs + 1)); // depends on: integrate velocity, finish building jobs

				// Unblock previous jobs
				JobHandle.sRemoveDependencies(ref step.mIntegrateVelocity);

				// This job will update the positions and velocities for all bodies that need continuous collision detection
				step.mResolveCCDContacts = jobSystem.CreateJob("ResolveCCDContacts", cColorResolveCCDContacts, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[stepIndex];
						context.mPhysicsSystem.JobResolveCCDContacts(context, ref step);

						JobHandle.sRemoveDependencies(ref step.mSolvePositionConstraints);
					}, 2); // depends on: integrate velocities, detect ccd contacts (added dynamically), finish building jobs.

				// Unblock previous job
				step.mPostIntegrateVelocity.RemoveDependency();

				// Fixes up drift in positions and updates the broadphase with new body positions
				step.mSolvePositionConstraints.resize(maxConcurrency);
				jobSystem.CreateJobs("SolvePositionConstraints", cColorSolvePositionConstraints, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[stepIndex];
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
				step.mSoftBodyPrepare = jobSystem.CreateJob("SoftBodyPrepare", cColorSoftBodyPrepare, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.mSteps)[stepIndex];
						context.mPhysicsSystem.JobSoftBodyPrepare(context, ref step);
					}, (uint)maxConcurrency); // depends on: solve position constraints.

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
		jobSystem.WaitForJobs(barrier);

		// We're done with the barrier for this update
		jobSystem.DestroyBarrier(barrier);

#if DEBUG
		// Validate that the cached bounds are correct
		mBodyManager.ValidateActiveBodyBounds();
#endif // JPH_DEBUG


		// Clear the large island splitter
		mLargeIslandSplitter.Reset(tempAllocator);

		// Clear the island builder
		mIslandBuilder.ResetIslands(tempAllocator);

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
	public void SaveState(StateRecorder stream, EStateRecorderState state = EStateRecorderState.All, StateRecorderFilter? filter = null)
	{
		stream.Write(state);

		if (((uint8)state & (uint8)EStateRecorderState.Global) != 0)
		{
			stream.Write(mPreviousStepDeltaTime);
			stream.Write(mGravity);
		}

		if (((uint8)state & (uint8)EStateRecorderState.Bodies) != 0)
			mBodyManager.SaveState(stream, filter);

		if (((uint8)state & (uint8)EStateRecorderState.Contacts) != 0)
			mContactManager.SaveState(stream, filter);

		if (((uint8)state & (uint8)EStateRecorderState.Constraints) != 0)
			mConstraintManager.SaveState(stream, filter);
	}

	/// <summary>
	/// Restoring state for replay. Returns false if failed.
	/// </summary>
	public bool RestoreState(StateRecorder stream, StateRecorderFilter? filter = null)
	{
		EStateRecorderState state = EStateRecorderState.All; // Set this value for validation. If a partial state is saved, validation will not work anyway.
		stream.Read(ref state);

		if (((uint8)state & (uint8)EStateRecorderState.Global) != 0)
		{
			stream.Read(ref mPreviousStepDeltaTime);
			stream.Read(ref mGravity);
		}

		if (((uint8)state & (uint8)EStateRecorderState.Bodies) != 0)
		{
			if (!mBodyManager.RestoreState(stream))
				return false;

			// Update bounding boxes for all bodies in the broadphase
			if (stream.IsLastPart())
			{
				List<BodyID> bodies = new();
				foreach (Body? b in mBodyManager.GetBodies())
					if (BodyManager.sIsValidBodyPointer(b) && b.IsInBroadPhase())
						bodies.Add(b.GetID());
				if (bodies.Count != 0)
					mBroadPhase.NotifyBodiesAABBChanged(CollectionsMarshal.AsSpan(bodies));
			}
		}

		if (((uint8)state & (uint8)EStateRecorderState.Contacts) != 0)
		{
			if (!mContactManager.RestoreState(stream, filter))
				return false;
		}

		if (((uint8)state & (uint8)EStateRecorderState.Constraints) != 0)
		{
			if (!mConstraintManager.RestoreState(stream))
				return false;
		}

		return true;
	}

	/// <summary>
	/// Saving state of a single body.
	/// </summary>
	public void SaveBodyState(Body body, StateRecorder stream) => mBodyManager.SaveBodyState(body, stream);

	/// <summary>
	/// Restoring state of a single body.
	/// </summary>
	public void RestoreBodyState(Body body, StateRecorder stream)
	{
		mBodyManager.RestoreBodyState(body, stream);

		BodyID id = body.GetID();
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
	public void DrawBodies(in BodyManager.DrawSettings settings, DebugRenderer renderer, BodyDrawFilter? bodyFilter = null) { mBodyManager.Draw(settings, mPhysicsSettings, renderer, bodyFilter); }

	/// <summary>
	/// Draw the constraints only (debugging purposes)
	/// </summary>
	public void DrawConstraints(DebugRenderer renderer) { mConstraintManager.DrawConstraints(renderer); }

	/// <summary>
	/// Draw the constraint limits only (debugging purposes)
	/// </summary>
	public void DrawConstraintLimits(DebugRenderer renderer) { mConstraintManager.DrawConstraintLimits(renderer); }

	/// <summary>
	/// Draw the constraint reference frames only (debugging purposes)
	/// </summary>
	public void DrawConstraintReferenceFrame(DebugRenderer renderer) { mConstraintManager.DrawConstraintReferenceFrame(renderer); }
#endif // JPH_DEBUG_RENDERER

	/// <summary>
	/// Set gravity value
	/// </summary>
	public void SetGravity(Vec3Arg gravity) => mGravity = gravity;
	public Vec3 GetGravity() => mGravity;

	/// <summary>
	/// Returns a locking interface that won't actually lock the body. Use with great care!
	/// </summary>
	public BodyLockInterfaceNoLock GetBodyLockInterfaceNoLock() => mBodyLockInterfaceNoLock;

	/// <summary>
	/// Returns a locking interface that locks the body so other threads cannot modify it.
	/// </summary>
	public BodyLockInterfaceLocking GetBodyLockInterface() => mBodyLockInterfaceLocking;

	/// <summary>
	/// Return the BroadPhaseLayerInterface that this class has been initialized with
	/// </summary>
	public BroadPhaseLayerInterface GetBroadPhaseLayerInterface() => mBodyManager.GetBroadPhaseLayerInterface();

	/// <summary>
	/// Broadphase layer filter that decides if two objects can collide, this was passed to the Init function.
	/// </summary>
	public ObjectVsBroadPhaseLayerFilter GetObjectVsBroadPhaseLayerFilter() => mObjectVsBroadPhaseLayerFilter;

	/// <summary>
	/// Object layer filter that decides if two objects can collide, this was passed to the Init function.
	/// </summary>
	public ObjectLayerPairFilter GetObjectLayerPairFilter() => mObjectLayerPairFilter;

	/// <summary>
	/// Get an broadphase layer filter that uses the default pair filter and a specified object layer to determine if broadphase layers collide
	/// </summary>
	public DefaultBroadPhaseLayerFilter GetDefaultBroadPhaseLayerFilter(ObjectLayer layer) => new DefaultBroadPhaseLayerFilter(mObjectVsBroadPhaseLayerFilter, layer);

	/// <summary>
	/// Get an object layer filter that uses the default pair filter and a specified layer to determine if layers collide
	/// </summary>
	public DefaultObjectLayerFilter GetDefaultLayerFilter(ObjectLayer layer) => new DefaultObjectLayerFilter(mObjectLayerPairFilter, layer);

	/// <summary>
	/// Gets the current amount of bodies that are in the body manager
	/// </summary>
	public uint GetNumBodies() => mBodyManager.GetNumBodies();

	/// <summary>
	/// Gets the current amount of active bodies that are in the body manager
	/// </summary>
	public uint32 GetNumActiveBodies(EBodyType type) => mBodyManager.GetNumActiveBodies(type);

	/// <summary>
	/// Get the maximum amount of bodies that this physics system supports
	/// </summary>
	public uint GetMaxBodies() => mBodyManager.GetMaxBodies();

	/// <summary>
	/// Helper struct that counts the number of bodies of each type
	/// </summary>
	// using BodyStats = BodyManager::BodyStats;

	/// <summary>
	/// Get stats about the bodies in the body manager (slow, iterates through all bodies)
	/// </summary>
	public BodyManager.BodyStats GetBodyStats() => mBodyManager.GetBodyStats();

	/// <summary>
	/// Get copy of the list of all bodies under protection of a lock.
	/// @param outBodyIDs On return, this will contain the list of BodyIDs
	/// </summary>
	public void GetBodies(ref BodyIDVector bodyIDs) => mBodyManager.GetBodyIDs(ref bodyIDs);

	/// <summary>
	/// Get copy of the list of active bodies under protection of a lock.
	/// @param inType The type of bodies to get
	/// @param outBodyIDs On return, this will contain the list of BodyIDs
	/// </summary>
	public void GetActiveBodies(EBodyType type, ref BodyIDVector bodyIDs) => mBodyManager.GetActiveBodies(type, ref bodyIDs);

	/// <summary>
	/// Get the list of active bodies, use GetNumActiveBodies() to find out how long the list is.
	/// Note: Not thread safe. The active bodies list can change at any moment when other threads are doing work. Use GetActiveBodies() if you need a thread safe version.
	/// </summary>
	public BodyID[] GetActiveBodiesUnsafe(EBodyType type) => mBodyManager.GetActiveBodiesUnsafe(type);

	/// <summary>
	/// Check if 2 bodies were in contact during the last simulation step. Since contacts are only detected between active bodies, so at least one of the bodies must be active in order for this function to work.
	/// It queries the state at the time of the last PhysicsSystem::Update and will return true if the bodies were in contact, even if one of the bodies was moved / removed afterwards.
	/// This function can be called from any thread when the PhysicsSystem::Update is not running. During PhysicsSystem::Update this function is only valid during contact callbacks:
	/// - During the ContactListener::OnContactAdded callback this function can be used to determine if a different contact pair between the bodies was active in the previous simulation step (function returns true) or if this is the first step that the bodies are touching (function returns false).
	/// - During the ContactListener::OnContactRemoved callback this function can be used to determine if this is the last contact pair between the bodies (function returns false) or if there are other contacts still present (function returns true).
	/// </summary>
	public bool WereBodiesInContact(in BodyID body1ID, in BodyID body2ID) => mContactManager.WereBodiesInContact(body1ID, body2ID);

	/// <summary>
	/// Get the bounding box of all bodies in the physics system.
	/// Deprecated: Use GetBroadPhaseQuery().GetBounds() instead.
	/// </summary>
	public AABox GetBounds() => mBroadPhase.GetBounds();



	// using CCDBody = PhysicsUpdateContext::Step::CCDBody;

	// Not in the source: the source holds a pointer to a Step. A Step is a struct kind that lives in PhysicsUpdateContext.mSteps and cannot be held by a lambda or a class, so those hold the context and this index and bind the Step again with CollectionsMarshal.AsSpan(context.mSteps)[index]
	private static int sGetStepIndex(PhysicsUpdateContext context, ref PhysicsUpdateContext.Step step)
	{
		int index = (int)(Unsafe.ByteOffset(ref MemoryMarshal.GetReference(CollectionsMarshal.AsSpan(context.mSteps)), ref step) / Unsafe.SizeOf<PhysicsUpdateContext.Step>());
		JPH.Assert(index >= 0 && index < context.mSteps.Count);
		return index;
	}

	// Various job entry points
	private void JobStepListeners(ref PhysicsUpdateContext.Step step)
	{
#if JPH_ENABLE_ASSERTS
		// Read positions (broadphase updates concurrently so we can't write), read/write velocities
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.ReadWrite, BodyAccess.EAccess.Read);

		// Can activate bodies only (we cache the amount of active bodies at the beginning of the step in mNumActiveBodiesAtStepStart so we cannot deactivate here)
		using var grantActive = new BodyManager.GrantActiveBodiesAccess(true, false);
#endif

		PhysicsStepListenerContext context = new();
		context.mDeltaTime = step.mContext.mStepDeltaTime;
		context.mIsFirstStep = step.mIsFirst;
		context.mIsLastStep = step.mIsLast;
		context.mPhysicsSystem = this;

		uint32 batchSize = (uint32)mPhysicsSettings.mStepListenersBatchSize;
		for (;;)
		{
			// Get the start of a new batch
			uint32 batch = Interlocked.Add(ref step.mStepListenerReadIdx, batchSize) - batchSize;
			if (batch >= (uint32)mStepListeners.Count)
				break;

			// Call the listeners
			for (uint32 i = batch, iEnd = (batch + batchSize < (uint32)mStepListeners.Count ? batch + batchSize : (uint32)mStepListeners.Count); i < iEnd; ++i)
				mStepListeners[(int)i].OnStep(context);
		}
	}

	private void JobDetermineActiveConstraints(ref PhysicsUpdateContext.Step step)
	{
#if JPH_ENABLE_ASSERTS
		// No body access
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.None, BodyAccess.EAccess.None);
#endif

		uint32 numConstraints = mConstraintManager.GetNumConstraints();
		uint32 numActiveConstraints;
		Constraint[] activeConstraints = System.Buffers.ArrayPool<Constraint>.Shared.Rent(cDetermineActiveConstraintsBatchSize);
		try
		{
			for (;;)
			{
				// Atomically fetch a batch of constraints
				uint32 constraintIdx = Interlocked.Add(ref step.mDetermineActiveConstraintReadIdx, cDetermineActiveConstraintsBatchSize) - cDetermineActiveConstraintsBatchSize;
				if (constraintIdx >= numConstraints)
					break;

				// Calculate the end of the batch
				uint32 constraintIdxEnd = (constraintIdx + cDetermineActiveConstraintsBatchSize < numConstraints ? constraintIdx + cDetermineActiveConstraintsBatchSize : numConstraints);

				// Store the active constraints at the start of the step (bodies get activated during the step which in turn may activate constraints leading to an inconsistent shapshot)
				mConstraintManager.GetActiveConstraints(constraintIdx, constraintIdxEnd, activeConstraints, out numActiveConstraints);

				// Copy the block of active constraints to the global list of active constraints
				if (numActiveConstraints > 0)
				{
					uint32 activeConstraintIdx = Interlocked.Add(ref step.mNumActiveConstraints, numActiveConstraints) - numActiveConstraints;
					new Span<Constraint>(activeConstraints, 0, (int)numActiveConstraints).CopyTo(new Span<Constraint>(step.mContext.mActiveConstraints, (int)activeConstraintIdx, (int)numActiveConstraints));
				}
			}
		}
		finally
		{
			System.Buffers.ArrayPool<Constraint>.Shared.Return(activeConstraints);
		}
	}

	private unsafe void JobApplyGravity(PhysicsUpdateContext context, ref PhysicsUpdateContext.Step step)
	{
#if JPH_ENABLE_ASSERTS
		// We update velocities and need the rotation to do so
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.ReadWrite, BodyAccess.EAccess.Read);
#endif

		// Get list of active bodies that we had at the start of the physics update.
		// Any body that is activated as part of the simulation step does not receive gravity this frame.
		// Note that bodies may be activated during this job but not deactivated, this means that only elements
		// will be added to the array. Since the array is made to not reallocate, this is a safe operation.
		BodyID[] activeBodies = mBodyManager.GetActiveBodiesUnsafe(EBodyType.RigidBody);
		uint32 numActiveBodiesAtStepStart = step.mNumActiveBodiesAtStepStart;

		// Fetch delta time once outside the loop
		float deltaTime = context.mStepDeltaTime;

		// Update velocities from forces
		for (;;)
		{
			// Atomically fetch a batch of bodies
			uint32 activeBodyIdx = Interlocked.Add(ref step.mApplyGravityReadIdx, cApplyGravityBatchSize) - cApplyGravityBatchSize;
			if (activeBodyIdx >= numActiveBodiesAtStepStart)
				break;

			// Calculate the end of the batch
			uint32 activeBodyIdxEnd = (activeBodyIdx + cApplyGravityBatchSize < numActiveBodiesAtStepStart ? activeBodyIdx + cApplyGravityBatchSize : numActiveBodiesAtStepStart);

			// Process the batch
			while (activeBodyIdx < activeBodyIdxEnd)
			{
				Body body = mBodyManager.GetBody(activeBodies[activeBodyIdx]);
				if (body.IsDynamic())
				{
					MotionProperties mp = body.GetMotionProperties();
					Quat rotation = body.GetRotation();

					if (body.GetApplyGyroscopicForce())
						mp.ApplyGyroscopicForceInternal(rotation, deltaTime);

					mp.ApplyForceTorqueAndDragInternal(rotation, mGravity, deltaTime);
				}
				activeBodyIdx++;
			}
		}
	}

	private void JobSetupVelocityConstraints(float deltaTime, ref PhysicsUpdateContext.Step step)
	{
#if JPH_ENABLE_ASSERTS
		// We only read positions
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.None, BodyAccess.EAccess.Read);
#endif

		uint32 numConstraints = Volatile.Read(ref step.mNumActiveConstraints);

		for (;;)
		{
			// Atomically fetch a batch of constraints
			uint32 constraintIdx = Interlocked.Add(ref step.mSetupVelocityConstraintsReadIdx, cSetupVelocityConstraintsBatchSize) - cSetupVelocityConstraintsBatchSize;
			if (constraintIdx >= numConstraints)
				break;

			ConstraintManager.sSetupVelocityConstraints(new Span<Constraint>(step.mContext.mActiveConstraints, (int)constraintIdx, (int)((numConstraints - constraintIdx) < (uint32)cSetupVelocityConstraintsBatchSize ? (numConstraints - constraintIdx) : (uint32)cSetupVelocityConstraintsBatchSize)), deltaTime);
		}
	}

	private void JobBuildIslandsFromConstraints(PhysicsUpdateContext context, ref PhysicsUpdateContext.Step step)
	{
#if JPH_ENABLE_ASSERTS
		// We read constraints and positions
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.Read, BodyAccess.EAccess.Read);

		// Can only activate bodies
		using var grantActive = new BodyManager.GrantActiveBodiesAccess(true, false);
#endif

		// Prepare the island builder
		mIslandBuilder.PrepareNonContactConstraints(Volatile.Read(ref step.mNumActiveConstraints), context.mTempAllocator);

		// Build the islands
		ConstraintManager.sBuildIslands(new Span<Constraint>(step.mContext.mActiveConstraints, 0, (int)(uint32)Volatile.Read(ref step.mNumActiveConstraints)), ref mIslandBuilder, mBodyManager);
	}


	private static void sFinalizeContactAllocator(ref PhysicsUpdateContext.Step step, ContactConstraintManager.ContactAllocator allocator)
	{
		// Atomically accumulate the number of found manifolds and body pairs
		Interlocked.Add(ref step.mNumBodyPairs, allocator.mNumBodyPairs);
		Interlocked.Add(ref step.mNumManifolds, allocator.mNumManifolds);

		// Combine update errors
		Interlocked.Or(ref step.mContext.mErrors, (uint32)allocator.mErrors);
	}

	// Callback when a new body pair is found
	private unsafe class JobFindCollisions_MyBodyPairCallback : BodyPairCollector
	{
		// Constructor
		// The source holds the Step by pointer. A struct kind cannot be referenced from a class field, so the context and the index of the step in its mSteps are held and the step is bound again where it is used
		public JobFindCollisions_MyBodyPairCallback(PhysicsUpdateContext context, int stepIndex, ContactConstraintManager.ContactAllocator contactAllocator, int jobIndex)
		{
			mContext = context;
			mStepIndex = stepIndex;
			mContactAllocator = contactAllocator;
			mJobIndex = jobIndex;
			// Port: the source reads these through mStep and mStep->mContext on every hit, where the port would follow list, array and context references each time. They do not change while the job runs (the body pairs array is allocated before the jobs start)
			mSteps = context.mSteps;
			mPhysicsSystem = context.mPhysicsSystem;
			mBodyPairs = context.mBodyPairs!;
			mMaxBodyPairsPerQueue = CollectionsMarshal.AsSpan(context.mSteps)[stepIndex].mMaxBodyPairsPerQueue;
		}

		// Callback function when a body pair is found
		public override void AddHit(in BodyPair pair)
		{
			ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(mSteps)[mStepIndex];

			// Check if we have space in our write queue
			ref PhysicsUpdateContext.BodyPairQueue queue = ref step.mBodyPairQueues.AsSpan()[mJobIndex];
			uint32 maxBodyPairsPerQueue = mMaxBodyPairsPerQueue;
			uint32 writeIdx = Volatile.Read(ref queue.mWriteIdx);
			uint32 bodyPairsInQueue = writeIdx - Volatile.Read(ref queue.mReadIdx);
			if (bodyPairsInQueue >= maxBodyPairsPerQueue)
			{
				// Buffer full, process the pair now
				mPhysicsSystem.ProcessBodyPair(mContactAllocator, pair, mPairState);
			}
			else
			{
				// Store the pair in our own queue
				mBodyPairs[mJobIndex * maxBodyPairsPerQueue + writeIdx % maxBodyPairsPerQueue] = pair;
				Interlocked.Add(ref queue.mWriteIdx, 1);
			}
		}

		private readonly PhysicsUpdateContext mContext;
		private readonly List<PhysicsUpdateContext.Step> mSteps;
		private readonly PhysicsSystem mPhysicsSystem;
		private readonly BodyPair[] mBodyPairs;
		private readonly uint32 mMaxBodyPairsPerQueue;
		private readonly int mStepIndex;
		private readonly ContactConstraintManager.ContactAllocator mContactAllocator;
		private readonly int mJobIndex;
		// Perf: reusable per body pair objects of this job, see ProcessBodyPair_State
		private readonly ProcessBodyPair_State mPairState = new();
	}

	// Disable TSAN for this function. It detects a benign race condition on mBodyPairs.
	// mBodyPairs is a ring buffer per job: the owning job writes a pair and then does mWriteIdx++, other jobs check mWriteIdx before reading a pair.
	// A reader copies a pair out of the buffer and only then claims it through a compare exchange on mReadIdx. If another job claimed the pair first,
	// the owning job can already have reused that slot (the buffer wrapped around) while the reader was copying, so the copy can be torn.
	// In that case the compare exchange fails and the copy is discarded, so the race is harmless.
	private unsafe void JobFindCollisions(ref PhysicsUpdateContext.Step step, int jobIndex)
	{
#if JPH_ENABLE_ASSERTS
		// We read positions and read velocities (for elastic collisions)
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.Read, BodyAccess.EAccess.Read);

		// Can only activate bodies
		using var grantActive = new BodyManager.GrantActiveBodiesAccess(true, false);
#endif

		// Allocation context for allocating new contact points
		ContactConstraintManager.ContactAllocator contactAllocator = mContactManager.GetContactAllocator();
		BodyPairCollector? addPair = null;
		// Perf: reusable per body pair objects of this job, see ProcessBodyPair_State
		ProcessBodyPair_State pairState = new();

		// Determine initial queue to read pairs from if no broadphase work can be done
		// (always start looking at results from the next job)
		int readQueueIdx = (jobIndex + 1) % step.mBodyPairQueues.Count;

		// Allocate space to temporarily store a batch of active bodies
		Span<BodyID> activeBodies = stackalloc BodyID[cActiveBodiesBatchSize];

		for (;;)
		{
			// Check if there are active bodies to be processed
			uint32 activeBodiesReadIdx = Volatile.Read(ref step.mActiveBodyReadIdx);
			uint32 numActiveBodies = mBodyManager.GetNumActiveBodies(EBodyType.RigidBody);
			if (activeBodiesReadIdx < numActiveBodies)
			{
				// Take a batch of active bodies
				uint32 activeBodiesReadIdxEnd = (activeBodiesReadIdx + cActiveBodiesBatchSize < numActiveBodies ? activeBodiesReadIdx + cActiveBodiesBatchSize : numActiveBodies);
				if (PortAtomic.CompareExchange(ref step.mActiveBodyReadIdx, ref activeBodiesReadIdx, activeBodiesReadIdxEnd))
				{
					// Port: the source constructs this callback on the stack for every batch; its arguments do not change within the job, so one object serves all batches of this job
					addPair ??= new JobFindCollisions_MyBodyPairCallback(step.mContext, sGetStepIndex(step.mContext, ref step), contactAllocator, jobIndex);

					// Copy active bodies to temporary array, broadphase will reorder them
					uint32 batchSize = activeBodiesReadIdxEnd - activeBodiesReadIdx;
					new ReadOnlySpan<BodyID>(mBodyManager.GetActiveBodiesUnsafe(EBodyType.RigidBody), (int)activeBodiesReadIdx, (int)batchSize).CopyTo(activeBodies);

					// Find pairs in the broadphase
					mBroadPhase.FindCollidingPairs(activeBodies.Slice(0, (int)batchSize), mPhysicsSettings.mSpeculativeContactDistance, mObjectVsBroadPhaseLayerFilter, mObjectLayerPairFilter, ref addPair);

					// Check if we have enough pairs in the buffer to start a new job
					ref readonly PhysicsUpdateContext.BodyPairQueue queue = ref step.mBodyPairQueues.AsSpan()[jobIndex];
					uint32 bodyPairsInQueue = Volatile.Read(ref Unsafe.AsRef(in queue.mWriteIdx)) - Volatile.Read(ref Unsafe.AsRef(in queue.mReadIdx));
					if (bodyPairsInQueue >= cNarrowPhaseBatchSize)
						TrySpawnJobFindCollisions(ref step);
				}
			}
			else
			{
				// Lockless loop to get the next body pair from the pairs buffer
				PhysicsUpdateContext context = step.mContext;
				int firstReadQueueIdx = readQueueIdx;
				for (;;)
				{
					ref PhysicsUpdateContext.BodyPairQueue queue = ref step.mBodyPairQueues.AsSpan()[readQueueIdx];

					// Get the next pair to process
					uint32 pairIdx = Volatile.Read(ref queue.mReadIdx);

					// If the pair hasn't been written yet
					if (pairIdx >= Volatile.Read(ref queue.mWriteIdx))
					{
						// Go to the next queue
						readQueueIdx = (readQueueIdx + 1) % step.mBodyPairQueues.Count;

						// If we're back at the first queue, we've looked at all of them and found nothing
						if (readQueueIdx == firstReadQueueIdx)
						{
							// Collect information from the contact allocator and accumulate it in the step.
							sFinalizeContactAllocator(ref step, contactAllocator);

							// Mark this job as inactive
							Interlocked.And(ref step.mActiveFindCollisionJobs, ~(uint32)(1 << jobIndex));

							// Trigger the next jobs
							step.mUpdateBroadphaseFinalize.RemoveDependency();
							step.mFinalizeIslands.RemoveDependency();
							return;
						}

						// Try again reading from the next queue
						continue;
					}

					// Copy the body pair out of the buffer
					BodyPair bp = context.mBodyPairs[readQueueIdx * step.mMaxBodyPairsPerQueue + pairIdx % step.mMaxBodyPairsPerQueue];

					// Mark this pair as taken
					if (PortAtomic.CompareExchange(ref queue.mReadIdx, ref pairIdx, pairIdx + 1))
					{
						// Process the actual body pair
						ProcessBodyPair(contactAllocator, bp, pairState);
						break;
					}
				}
			}
		}
	}

	private unsafe void JobFinalizeIslands(PhysicsUpdateContext context)
	{
#if JPH_ENABLE_ASSERTS
		// We only touch island data
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.None, BodyAccess.EAccess.None);
#endif

		// Finish collecting the islands, at this point the active body list doesn't change so it's safe to access
		mIslandBuilder.Finalize(new ReadOnlySpan<BodyID>(mBodyManager.GetActiveBodiesUnsafe(EBodyType.RigidBody), 0, (int)mBodyManager.GetNumActiveBodies(EBodyType.RigidBody)), mContactManager.GetNumConstraints(), context.mTempAllocator);

		// Prepare the large island splitter
		if (mPhysicsSettings.mUseLargeIslandSplitter)
			mLargeIslandSplitter.Prepare(mIslandBuilder, mBodyManager.GetNumActiveBodies(EBodyType.RigidBody), context.mTempAllocator);
	}

	private unsafe void JobBodySetIslandIndex()
	{
#if JPH_ENABLE_ASSERTS
		// We only touch island data
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.None, BodyAccess.EAccess.None);
#endif

		// Loop through the result and tag all bodies with an island index
		for (uint32 islandIdx = 0, n = mIslandBuilder.GetNumIslands(); islandIdx < n; ++islandIdx)
		{
			BodyID* bodyStart, bodyEnd;
			mIslandBuilder.GetBodiesInIsland(islandIdx, out bodyStart, out bodyEnd);
			for (BodyID* body = bodyStart; body < bodyEnd; ++body)
				mBodyManager.GetBody(*body).GetMotionProperties().SetIslandIndexInternal(islandIdx);
		}
	}

	// ConstraintManager::sWarmStartVelocityConstraints / ContactConstraintManager::WarmStartVelocityConstraints is instantiated in the cpp file

	private unsafe void JobSolveVelocityConstraints(PhysicsUpdateContext context, ref PhysicsUpdateContext.Step step)
	{
#if JPH_ENABLE_ASSERTS
		// We update velocities and need to read positions to do so
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.ReadWrite, BodyAccess.EAccess.Read);
#endif

		float deltaTime = context.mStepDeltaTime;
		Constraint[] activeConstraints = context.mActiveConstraints;

		// Only the first step to correct for the delta time difference in the previous update
		float warmStartImpulseRatio = mPhysicsSettings.mConstraintWarmStart ? (step.mIsFirst ? context.mWarmStartImpulseRatio : 1.0f) : 0.0f;

		bool checkIslands = true, checkSplitIslands = mPhysicsSettings.mUseLargeIslandSplitter;
		for (;;)
		{
			// First try to get work from large islands
			if (checkSplitIslands)
			{
				bool firstIteration;
				uint splitIslandIndex;
				uint32* constraintsBegin, constraintsEnd, contactsBegin, contactsEnd;
				switch (mLargeIslandSplitter.FetchNextBatch(out splitIslandIndex, out constraintsBegin, out constraintsEnd, out contactsBegin, out contactsEnd, out firstIteration))
				{
				case LargeIslandSplitter.EStatus.BatchRetrieved:
					{
						// The callees of the island builder and the contact manager take the begin/end pair as a span
						Span<uint32> constraints = new(constraintsBegin, (int)(constraintsEnd - constraintsBegin));
						Span<uint32> contacts = new(contactsBegin, (int)(contactsEnd - contactsBegin));

						if (firstIteration)
						{
							// Iteration 0 is used to warm start the batch (we added 1 to the number of iterations in LargeIslandSplitter::SplitIsland)
							DummyCalculateSolverSteps dummy = new();
							ConstraintManager.sWarmStartVelocityConstraints(activeConstraints, constraints, warmStartImpulseRatio, ref dummy);
							mContactManager.WarmStartVelocityConstraints(contacts, warmStartImpulseRatio, ref dummy);
						}
						else
						{
							// Solve velocity constraints
							ConstraintManager.sSolveVelocityConstraints(activeConstraints, constraints, deltaTime);
							mContactManager.SolveVelocityConstraints(contacts);
						}

						// Mark the batch as processed
						bool lastIteration, finalBatch;
						mLargeIslandSplitter.MarkBatchProcessed(splitIslandIndex, constraintsBegin, constraintsEnd, contactsBegin, contactsEnd, out lastIteration, out finalBatch);

						// Save back the lambdas in the contact cache for the warm start of the next physics update
						if (lastIteration)
							mContactManager.StoreAppliedImpulses(contacts);


						// We processed work, loop again
						continue;
					}

				case LargeIslandSplitter.EStatus.WaitingForBatch:
					break;

				case LargeIslandSplitter.EStatus.AllBatchesDone:
					checkSplitIslands = false;
					break;
				}
			}

			// If that didn't succeed try to process an island
			if (checkIslands)
			{
				// Next island
				uint32 islandIdx = Interlocked.Add(ref step.mSolveVelocityConstraintsNextIsland, 1) - 1;
				if (islandIdx >= mIslandBuilder.GetNumIslands())
				{
					// We processed all islands, stop checking islands
					checkIslands = false;
					continue;
				}

				// Get iterators for this island
				uint32* constraintsBegin, constraintsEnd, contactsBegin, contactsEnd;
				bool hasConstraints = mIslandBuilder.GetConstraintsInIsland(islandIdx, out constraintsBegin, out constraintsEnd);
				bool hasContacts = mIslandBuilder.GetContactsInIsland(islandIdx, out contactsBegin, out contactsEnd);

				// If we don't have any contacts or constraints, we know that none of the following islands have any contacts or constraints
				// (because they're sorted by most constraints first). This means we're done.
				if (!hasContacts && !hasConstraints)
				{
				#if JPH_ENABLE_ASSERTS
					// Validate our assumption that the next islands don't have any constraints or contacts
					for (; islandIdx < mIslandBuilder.GetNumIslands(); ++islandIdx)
					{
						JPH.Assert(!mIslandBuilder.GetConstraintsInIsland(islandIdx, out constraintsBegin, out constraintsEnd));
						JPH.Assert(!mIslandBuilder.GetContactsInIsland(islandIdx, out contactsBegin, out contactsEnd));
					}
				#endif // JPH_ENABLE_ASSERTS

					checkIslands = false;
					continue;
				}


				// The callees of the island builder and the contact manager take the begin/end pair as a span
				Span<uint32> constraints = new(constraintsBegin, (int)(constraintsEnd - constraintsBegin));
				Span<uint32> contacts = new(contactsBegin, (int)(contactsEnd - contactsBegin));

				// Convert indices to offsets so that we lose one indirection in the solver. We couldn't do this earlier as we need constraint indices to build islands.
				mContactManager.ConstraintIdxToConstraintOffset(contacts);

				// Sort constraints to give a deterministic simulation
				ConstraintManager.sSortConstraints(activeConstraints, constraints);

				// Sort contacts to give a deterministic simulation
				mContactManager.SortContacts(contacts);

				// Split up large islands
				CalculateSolverSteps stepsCalculator = new(mPhysicsSettings);
				if (!mPhysicsSettings.mUseLargeIslandSplitter
					|| !mLargeIslandSplitter.SplitIsland(islandIdx, mIslandBuilder, mBodyManager, mContactManager, activeConstraints, ref stepsCalculator))
				{

					// We didn't create a split, just run the solver now for this entire island. Begin by warm starting.
					ConstraintManager.sWarmStartVelocityConstraints(activeConstraints, constraints, warmStartImpulseRatio, ref stepsCalculator);
					mContactManager.WarmStartVelocityConstraints(contacts, warmStartImpulseRatio, ref stepsCalculator);
					stepsCalculator.Finalize();

					// Store the number of position steps for later
					mIslandBuilder.SetNumPositionSteps(islandIdx, stepsCalculator.GetNumPositionSteps());

					// Solve velocity constraints
					for (uint velocityStep = 0; velocityStep < stepsCalculator.GetNumVelocitySteps(); ++velocityStep)
					{
						bool appliedImpulse = ConstraintManager.sSolveVelocityConstraints(activeConstraints, constraints, deltaTime);
						appliedImpulse |= mContactManager.SolveVelocityConstraints(contacts);
						if (!appliedImpulse)
							break;
					}

					// Save back the lambdas in the contact cache for the warm start of the next physics update
					mContactManager.StoreAppliedImpulses(contacts);
				}

			}
			else if (checkSplitIslands)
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

	private unsafe void JobPreIntegrateVelocity(PhysicsUpdateContext context, ref PhysicsUpdateContext.Step step)
	{
		// Reserve enough space for all bodies that may need a cast
		TempAllocator tempAllocator = context.mTempAllocator;
		JPH.Assert(step.mCCDBodies == null);
		step.mCCDBodiesCapacity = mBodyManager.GetNumActiveCCDBodies();
		// Port: the source takes this from the temp allocator. A pinned array lives on the pinned object heap and every allocation of one
		// drives garbage collections, so the array of the previous step is kept and reused when it is large enough (contents are uninitialised in the source too)
		PhysicsUpdateContext.Step.CCDBody[]? ccdBodies = Interlocked.Exchange(ref mCCDBodiesCache, null);
		if (ccdBodies == null || ccdBodies.Length < (int)step.mCCDBodiesCapacity)
			ccdBodies = GC.AllocateUninitializedArray<PhysicsUpdateContext.Step.CCDBody>((int)step.mCCDBodiesCapacity, pinned: true);
		step.mCCDBodies = ccdBodies;

		// Initialize the mapping table between active body and CCD body
		JPH.Assert(step.mActiveBodyToCCDBody == null);
		step.mNumActiveBodyToCCDBody = mBodyManager.GetNumActiveBodies(EBodyType.RigidBody);
		step.mActiveBodyToCCDBody = System.Buffers.ArrayPool<int>.Shared.Rent((int)step.mNumActiveBodyToCCDBody);

		// Prepare the split island builder for solving the position constraints
		mLargeIslandSplitter.PrepareForSolvePositions();
	}

	private unsafe void JobIntegrateVelocity(PhysicsUpdateContext context, ref PhysicsUpdateContext.Step step)
	{
#if JPH_ENABLE_ASSERTS
		// We update positions and need velocity to do so, we also clamp velocities so need to write to them
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.ReadWrite, BodyAccess.EAccess.ReadWrite);
#endif

		float deltaTime = context.mStepDeltaTime;
		BodyID[] activeBodies = mBodyManager.GetActiveBodiesUnsafe(EBodyType.RigidBody);
		uint32 numActiveBodies = mBodyManager.GetNumActiveBodies(EBodyType.RigidBody);

		for (;;)
		{
			// Atomically fetch a batch of bodies
			uint32 activeBodyIdx = Interlocked.Add(ref step.mIntegrateVelocityReadIdx, cIntegrateVelocityBatchSize) - cIntegrateVelocityBatchSize;
			if (activeBodyIdx >= numActiveBodies)
				break;

			// Calculate the end of the batch
			uint32 activeBodyIdxEnd = (activeBodyIdx + cIntegrateVelocityBatchSize < numActiveBodies ? activeBodyIdx + cIntegrateVelocityBatchSize : numActiveBodies);

			// Process the batch
			while (activeBodyIdx < activeBodyIdxEnd)
			{
				// Update the positions using an Symplectic Euler step (which integrates using the updated velocity v1' rather
				// than the original velocity v1):
				// x1' = x1 + h * v1'
				// At this point the active bodies list does not change, so it is safe to access the array.
				BodyID bodyId = activeBodies[activeBodyIdx];
				Body body = mBodyManager.GetBody(bodyId);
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
				body.AddRotationStep(body.GetAngularVelocity() * deltaTime);

				// Get delta position
				Vec3 deltaPos = body.GetLinearVelocity() * deltaTime;

				// If the position should be updated (or if it is delayed because of CCD)
				bool updatePosition = true;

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
						float innerRadius = body.GetShape().GetInnerRadius();
						JPH.Assert(innerRadius > 0.0f, "The shape has no inner radius, this makes the shape unsuitable for the linear cast motion quality as we cannot move it without risking tunneling.");

						// Measure translation in this step and check if it above the threshold to perform a linear cast
						float linearCastThresholdSq = Square(mPhysicsSettings.mLinearCastThreshold * innerRadius);
						if (deltaPos.LengthSq() > linearCastThresholdSq)
						{
							// This body needs a cast
							uint32 ccdBodyIdx = Interlocked.Add(ref step.mNumCCDBodies, 1) - 1;
							JPH.Assert(activeBodyIdx < step.mNumActiveBodyToCCDBody);
							step.mActiveBodyToCCDBody[activeBodyIdx] = (int)ccdBodyIdx;
							step.mCCDBodies[ccdBodyIdx] = new PhysicsUpdateContext.Step.CCDBody(bodyId, deltaPos, linearCastThresholdSq, (mPhysicsSettings.mLinearCastMaxPenetration * innerRadius < mPhysicsSettings.mPenetrationSlop ? mPhysicsSettings.mLinearCastMaxPenetration * innerRadius : mPhysicsSettings.mPenetrationSlop));

							updatePosition = false;
						}
					}
					break;
				}

				if (updatePosition)
				{
					// Move the body now
					body.AddPositionStep(deltaPos);

					// We did not create a CCD body
					step.mActiveBodyToCCDBody[activeBodyIdx] = -1;
				}

				activeBodyIdx++;
			}
		}
	}

	private void JobPostIntegrateVelocity(PhysicsUpdateContext context, ref PhysicsUpdateContext.Step step)
	{
		// Validate that our reservations were correct
		JPH.Assert(Volatile.Read(ref step.mNumCCDBodies) <= mBodyManager.GetNumActiveCCDBodies());

		if (Volatile.Read(ref step.mNumCCDBodies) == 0)
		{
			// No continuous collision detection jobs -> kick the next job ourselves
			step.mContactRemovedCallbacks.RemoveDependency();
		}
		else
		{
			// Run the continuous collision detection jobs
			int numContinuousCollisionJobs = (context.GetMaxConcurrency() < (int)(Volatile.Read(ref step.mNumCCDBodies) + cNumCCDBodiesPerJob - 1) / cNumCCDBodiesPerJob ? context.GetMaxConcurrency() : (int)(Volatile.Read(ref step.mNumCCDBodies) + cNumCCDBodiesPerJob - 1) / cNumCCDBodiesPerJob);
			step.mResolveCCDContacts.AddDependency(numContinuousCollisionJobs);
			step.mContactRemovedCallbacks.AddDependency(numContinuousCollisionJobs - 1); // Already had 1 dependency
			// ioStep is a ref parameter and cannot be captured by the lambda below, so the lambda binds it again from its index in the context
			int stepIndex = sGetStepIndex(context, ref step);
			for (int i = 0; i < numContinuousCollisionJobs; ++i)
			{
				JobHandle job = context.mJobSystem.CreateJob("FindCCDContacts", cColorFindCCDContacts, () =>
				{
					ref PhysicsUpdateContext.Step ioStep = ref CollectionsMarshal.AsSpan(context.mSteps)[stepIndex];
					context.mPhysicsSystem.JobFindCCDContacts(context, ref ioStep);

					ioStep.mResolveCCDContacts.RemoveDependency();
					ioStep.mContactRemovedCallbacks.RemoveDependency();
				});
				context.mBarrier.AddJob(job);
			}
		}
	}

	// Helper function to calculate the motion of a body during this CCD step
	private static Vec3 sCalculateBodyMotion(Body body, float deltaTime)
	{
		// If the body is linear casting, the body has not yet moved so we need to calculate its motion
		if (body.IsDynamic() && body.GetMotionProperties().GetMotionQuality() == EMotionQuality.LinearCast)
			return deltaTime * body.GetLinearVelocity();

		// Body has already moved, so we don't need to correct for anything
		return Vec3.sZero();
	}

	// Helper function that finds the CCD body corresponding to a body (if it exists)
	private static unsafe PhysicsUpdateContext.Step.CCDBody* sGetCCDBody(Body body, ref PhysicsUpdateContext.Step step)
	{
		// Only rigid bodies can have a CCD body
		if (!body.IsRigidBody())
			return null;

		// If the body has no motion properties it cannot have a CCD body
		MotionProperties? motionProperties = body.GetMotionPropertiesUnchecked();
		if (motionProperties == null)
			return null;

		// If it is not active it cannot have a CCD body
		uint32 activeIndex = motionProperties.GetIndexInActiveBodiesInternal();
		if (activeIndex == Body.cInactiveIndex)
			return null;

		// If it was activated after the CCD bodies were collected (a sleeping body hit by a CCD body, activated in batches in JobResolveCCDContacts) it cannot have a CCD body
		if (activeIndex >= step.mNumActiveBodyToCCDBody)
			return null;

		// Check if the active body has a corresponding CCD body
		int ccdIndex = step.mActiveBodyToCCDBody[activeIndex];
		if (ccdIndex < 0)
			return null;

		PhysicsUpdateContext.Step.CCDBody* ccdBody = (PhysicsUpdateContext.Step.CCDBody*)Unsafe.AsPointer(ref step.mCCDBodies[ccdIndex]);
		JPH.Assert(ccdBody->mBodyID1 == body.GetID(), "We found the wrong CCD body!");
		return ccdBody;
	}

	// Create a collector that will find the maximum distance allowed to travel while not penetrating more than 'max penetration'
	private unsafe class JobFindCCDContacts_CCDNarrowPhaseCollector : CastShapeCollector
	{
		public JobFindCCDContacts_CCDNarrowPhaseCollector(BodyManager bodyManager, ContactConstraintManager contactConstraintManager, SoftBodyContactListener? softBodyContactListener, PhysicsUpdateContext.Step.CCDBody* ccdBody, ShapeCastResult* result, float deltaTime)
		{
			mBodyManager = bodyManager;
			mContactConstraintManager = contactConstraintManager;
			mSoftBodyContactListener = softBodyContactListener;
			mCCDBody = ccdBody;
			mResult = result;
			mDeltaTime = deltaTime;
		}

		// Perf: the source constructs the collector on the stack per CCD body; here it is a class, so the job keeps one and puts it into the state the constructor gives for the next body
		public void Reinitialize(PhysicsUpdateContext.Step.CCDBody* ccdBody)
		{
			Reset();
			mValidateBodyPair = true;
			mRejectAll = false;
			mCCDBody = ccdBody;
		}

		public override void AddHit(in ShapeCastResult result)
		{
			// Check if this is a possible earlier hit than the one before
			float fraction = result.mFraction;
			if (fraction < mCCDBody->mFractionPlusSlop)
			{
				// Normalize normal
				Vec3 normal = result.mPenetrationAxis.Normalized();

				// Calculate how much we can add to the fraction to penetrate the collision point by mMaxPenetration.
				// Note that the normal is pointing towards body 2!
				// Let the extra distance that we can travel along delta_pos be 'dist': mMaxPenetration / dist = cos(angle between normal and delta_pos) = normal . delta_pos / |delta_pos|
				// <=> dist = mMaxPenetration * |delta_pos| / normal . delta_pos
				// Converting to a faction: delta_fraction = dist / |delta_pos| = mLinearCastTreshold / normal . delta_pos
				float denominator = normal.Dot(mCCDBody->mDeltaPosition);
				if (denominator > mCCDBody->mMaxPenetration) // Avoid dividing by zero, if extra hit fraction > 1 there's also no point in continuing
				{
					float fractionPlusSlop = fraction + mCCDBody->mMaxPenetration / denominator;

					// When two bodies are hit at exactly the same fraction, we take the one with the lowest body ID.
					// The order in which the broad phase returns bodies depends on how its tree was built, so without this the result
					// would depend on the order in which bodies were added to the physics system (e.g. after restoring a saved state).
					if (fractionPlusSlop < mCCDBody->mFractionPlusSlop
						|| (fractionPlusSlop == mCCDBody->mFractionPlusSlop && !mCCDBody->mBodyID2.IsInvalid() && result.mBodyID2 < mCCDBody->mBodyID2))
					{
						Body body2 = mBodyManager.GetBody(result.mBodyID2);

						// Check if we've already accepted all hits from this body
						if (mValidateBodyPair)
						{
							// Validate the contact result
							Body body1 = mBodyManager.GetBody(mCCDBody->mBodyID1);
							if (body2.IsRigidBody())
							{
								ValidateResult validateResult = mContactConstraintManager.ValidateContactPoint(body1, body2, body1.GetCenterOfMassPosition(), result); // Note that the center of mass of body 1 is the start of the sweep and is used as base offset below
								switch (validateResult)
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
								SoftBodyContactSettings sbSettings = new();
								sbSettings.mIsSensor = false;
								if ((mSoftBodyContactListener == null
									|| mSoftBodyContactListener.OnSoftBodyContactValidate(body2, body1, ref sbSettings) == SoftBodyValidateResult.AcceptContact) // Note reversal, soft body needs to be first parameter
									&& !sbSettings.mIsSensor) // If the contact listener turned this into a sensor, we want to ignore it
								{
									// Convert the soft body contact settings (note bodies are swapped)
									mCCDBody->mContactSettings.mInvMassScale1 = sbSettings.mInvMassScale2;
									mCCDBody->mContactSettings.mInvMassScale2 = sbSettings.mInvMassScale1;
									mCCDBody->mContactSettings.mInvInertiaScale1 = sbSettings.mInvInertiaScale2;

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
						mCCDBody->mBodyID2 = result.mBodyID2;
						mCCDBody->mSubShapeID2 = result.mSubShapeID2;
						mCCDBody->mFraction = fraction;
						mCCDBody->mFractionPlusSlop = fractionPlusSlop;
						*mResult = result;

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
						UpdateEarlyOutFraction(fractionPlusSlop);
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

		private readonly BodyManager mBodyManager;
		private readonly ContactConstraintManager mContactConstraintManager;
		private readonly SoftBodyContactListener? mSoftBodyContactListener;
		private PhysicsUpdateContext.Step.CCDBody* mCCDBody;
		private readonly ShapeCastResult* mResult;
		private readonly float mDeltaTime;
	}

	// This collector wraps the narrowphase collector and collects the closest hit
	private unsafe class JobFindCCDContacts_CCDBroadPhaseCollector : CastShapeBodyCollector
	{
		// The source holds the Step by pointer. A struct kind cannot be referenced from a class field, so the context and the index of the step in its mSteps are held and the step is bound again where it is used
		// Perf: the job keeps one collector and calls this for each body instead of constructing a new one (the source's is a stack object); it puts the collector into the state the constructor gives
		public void Reinitialize(PhysicsUpdateContext.Step.CCDBody* ccdBody, Body body1, in RShapeCast shapeCast)
		{
			Reset();
			mCCDBody = ccdBody;
			mBody1 = body1;
			mBody1Extent = shapeCast.mShapeWorldBounds.GetExtent();
			mShapeCast = shapeCast;
		}

		public JobFindCCDContacts_CCDBroadPhaseCollector(PhysicsUpdateContext.Step.CCDBody* ccdBody, Body body1, in RShapeCast shapeCast, ShapeCastSettings* shapeCastSettings, SimShapeFilterWrapper shapeFilter, JobFindCCDContacts_CCDNarrowPhaseCollector collector, BodyManager bodyManager, PhysicsUpdateContext context, int stepIndex, float deltaTime)
		{
			mCCDBody = ccdBody;
			mBody1 = body1;
			mBody1Extent = shapeCast.mShapeWorldBounds.GetExtent();
			mShapeCast = shapeCast;
			mShapeCastSettings = shapeCastSettings;
			mShapeFilter = shapeFilter;
			mCollector = collector;
			mBodyManager = bodyManager;
			mContext = context;
			mStepIndex = stepIndex;
			mDeltaTime = deltaTime;
		}

		public override void AddHit(in BroadPhaseCastResult result)
		{
			JPH.Assert(result.mFraction <= GetEarlyOutFraction(), "This hit should not have been passed on to the collector");

			// Test if we're colliding with ourselves
			if (mBody1.GetID() == result.mBodyID)
				return;

			// Avoid treating duplicates, if both bodies are doing CCD then only consider collision if body ID < other body ID
			Body body2 = mBodyManager.GetBody(result.mBodyID);
			ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(mContext.mSteps)[mStepIndex];
			PhysicsUpdateContext.Step.CCDBody* ccdBody2 = sGetCCDBody(body2, ref step);
			if (ccdBody2 != null && mCCDBody->mBodyID1 > ccdBody2->mBodyID1)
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
			float hitFraction = RayAABox(mShapeCast.mShapeWorldBounds.GetCenter(), new RayInvDirection(direction), bounds.mMin, bounds.mMax);
			if (hitFraction > GetPositiveEarlyOutFraction()) // If early out fraction <= 0, we have the possibility of finding a deeper hit so we need to clamp the early out fraction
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
			RShapeCast relativeCast = new(mShapeCast.mShape, mShapeCast.mScale, mShapeCast.mCenterOfMassStart, direction, mShapeCast.mShapeWorldBounds);
			body2.GetTransformedShape().CastShape(relativeCast, *mShapeCastSettings, mShapeCast.mCenterOfMassStart.GetTranslation(), mCollector, mShapeFilter.GetFilter());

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

	private unsafe void JobFindCCDContacts(PhysicsUpdateContext context, ref PhysicsUpdateContext.Step step)
	{
#if JPH_ENABLE_ASSERTS
		// We only read positions, but the validate callback may read body positions and velocities
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.Read, BodyAccess.EAccess.Read);
#endif

		// Allocation context for allocating new contact points
		ContactConstraintManager.ContactAllocator contactAllocator = mContactManager.GetContactAllocator();

		// Settings
		ShapeCastSettings settings = new();
		settings.mUseShrunkenShapeAndConvexRadius = true;
		settings.mBackFaceModeTriangles = EBackFaceMode.IgnoreBackFaces;
		settings.mBackFaceModeConvex = EBackFaceMode.IgnoreBackFaces;
		settings.mReturnDeepestPoint = true;
		settings.mCollectFacesMode = ECollectFacesMode.CollectFaces;
		settings.mActiveEdgeMode = mPhysicsSettings.mCheckActiveEdges ? EActiveEdgeMode.CollideOnlyWithActive : EActiveEdgeMode.CollideWithAll;

		// Perf: the collectors, the shape filter and the cast result are objects of the job, reused for every body (the source has them on the stack of the loop body)
		ShapeCastResult castShapeResult = new();
		JobFindCCDContacts_CCDNarrowPhaseCollector? npCollector = null;
		SimShapeFilterWrapper? shapeFilter = null;
		JobFindCCDContacts_CCDBroadPhaseCollector? bpCollector = null;
		int stepIndex = sGetStepIndex(context, ref step);

		for (;;)
		{
			// Fetch the next body to cast
			uint32 idx = Interlocked.Add(ref step.mNextCCDBody, 1) - 1;
			if (idx >= Volatile.Read(ref step.mNumCCDBodies))
				break;
			PhysicsUpdateContext.Step.CCDBody* ccdBody = (PhysicsUpdateContext.Step.CCDBody*)Unsafe.AsPointer(ref step.mCCDBodies[idx]);
			Body body = mBodyManager.GetBody(ccdBody->mBodyID1);

			// Filter out layers
			DefaultBroadPhaseLayerFilter broadphaseLayerFilter = GetDefaultBroadPhaseLayerFilter(body.GetObjectLayer());
			DefaultObjectLayerFilter objectLayerFilter = GetDefaultLayerFilter(body.GetObjectLayer());

		#if JPH_DEBUG_RENDERER
			// Draw start and end shape of cast
			if (sDrawMotionQualityLinearCast)
			{
				RMat44 com = body.GetCenterOfMassTransform();
				body.GetShape().Draw(DebugRenderer.sInstance, com, Vec3.sOne(), Color.sGreen, false, true);
				DebugRenderer.sInstance.DrawArrow(com.GetTranslation(), com.GetTranslation() + ccdBody->mDeltaPosition, Color.sGreen, 0.1f);
				body.GetShape().Draw(DebugRenderer.sInstance, com.PostTranslated(ccdBody->mDeltaPosition), Vec3.sOne(), Color.sRed, false, true);
			}
		#endif // JPH_DEBUG_RENDERER

			// Narrowphase collector
			if (npCollector == null)
				npCollector = new JobFindCCDContacts_CCDNarrowPhaseCollector(mBodyManager, mContactManager, mSoftBodyContactListener, ccdBody, &castShapeResult, context.mStepDeltaTime);
			else
				npCollector.Reinitialize(ccdBody);

			// Create shape filter
			if (shapeFilter == null)
				shapeFilter = new SimShapeFilterWrapper(mSimShapeFilter, body);
			else
				shapeFilter.Reinitialize(mSimShapeFilter, body);


			// Check if we collide with any other body. Note that we use the non-locking interface as we know the broadphase cannot be modified at this point.
			RShapeCast shapeCast = new(body.GetShape(), Vec3.sOne(), body.GetCenterOfMassTransform(), ccdBody->mDeltaPosition);
			if (bpCollector == null)
				bpCollector = new JobFindCCDContacts_CCDBroadPhaseCollector(ccdBody, body, shapeCast, &settings, shapeFilter, npCollector, mBodyManager, context, stepIndex, context.mStepDeltaTime);
			else
				bpCollector.Reinitialize(ccdBody, body, shapeCast);
			mBroadPhase.CastAABoxNoLock(new AABoxCast { mBox = shapeCast.mShapeWorldBounds, mDirection = shapeCast.mDirection }, bpCollector, broadphaseLayerFilter, objectLayerFilter);


			// Check if there was a hit
			if (ccdBody->mFractionPlusSlop < 1.0f)
			{
				Body body2 = mBodyManager.GetBody(ccdBody->mBodyID2);

				// Determine contact manifold
				ContactManifold manifold = new();
				manifold.mBaseOffset = shapeCast.mCenterOfMassStart.GetTranslation();
				ManifoldBetweenTwoFaces(castShapeResult.mContactPointOn1, castShapeResult.mContactPointOn2, castShapeResult.mPenetrationAxis, mPhysicsSettings.mManifoldTolerance, castShapeResult.mShape1Face, castShapeResult.mShape2Face, ref manifold.mRelativeContactPointsOn1, ref manifold.mRelativeContactPointsOn2
#if JPH_DEBUG_RENDERER
					, manifold.mBaseOffset
#endif
					);
				manifold.mSubShapeID1 = castShapeResult.mSubShapeID1;
				manifold.mSubShapeID2 = castShapeResult.mSubShapeID2;
				manifold.mPenetrationDepth = castShapeResult.mPenetrationDepth;
				manifold.mWorldSpaceNormal = ccdBody->mContactNormal;

				// Call contact point callbacks
				if (body2.IsRigidBody())
					mContactManager.OnCCDContactAdded(contactAllocator, body, body2, manifold, ref ccdBody->mContactSettings);
				else
				{
					// We already have mass and inertia scale from the OnSoftBodyContactValidate callback, but we need to fill in the rest of the contact settings
					ccdBody->mContactSettings.mCombinedFriction = 0.0f; // Soft bodies CCD contacts don't apply friction
					ccdBody->mContactSettings.mCombinedRestitution = mContactManager.GetCombineRestitution()(body, new SubShapeID(), body2, new SubShapeID()); // Soft bodies don't pass sub shape IDs because the restitution is uniform across the entire body
					ccdBody->mContactSettings.mIsSensor = false; // We've filtered out sensors already
				}

				if (ccdBody->mContactSettings.mIsSensor)
				{
					// If this is a sensor, we don't want to solve the contact
					ccdBody->mFractionPlusSlop = 1.0f;
					ccdBody->mBodyID2 = new BodyID();
				}
				else
				{
					// Calculate the average position from the manifold (this will result in the same impulse applied as when we apply impulses to all contact points)
					if (manifold.mRelativeContactPointsOn2.size() > 1)
					{
						Vec3 averageContactPoint = Vec3.sZero();
						foreach (Vec3 v in manifold.mRelativeContactPointsOn2.AsSpan())
							averageContactPoint += v;
						averageContactPoint /= (float)manifold.mRelativeContactPointsOn2.size();
						ccdBody->mContactPointOn2 = manifold.mBaseOffset + averageContactPoint;
					}
					else
						ccdBody->mContactPointOn2 = manifold.mBaseOffset + castShapeResult.mContactPointOn2;
				}
			}
		}

		// Collect information from the contact allocator and accumulate it in the step.
		sFinalizeContactAllocator(ref step, contactAllocator);
	}

	// Function-local static of JobResolveCCDContacts (using DispatchFunc = void (*)(Body &, float, Mat44Arg, Vec3Arg, Body &, Vec3Arg, Vec3Arg, float, Vec3Arg, const ContactSettings &);)
	private delegate void JobResolveCCDContacts_DispatchFunc(Body body1, float invM1, Mat44Arg invI1, Vec3Arg r1PlusU, Body body2, Vec3Arg r2, Vec3Arg contactNormal, float normalVelocityBias, Vec3Arg frictionDirection, in ContactSettings contactSettings);

	private static readonly JobResolveCCDContacts_DispatchFunc[] JobResolveCCDContacts_table = [
		(Body body1, float invM1, Mat44Arg invI1, Vec3Arg r1PlusU, Body body2, Vec3Arg r2, Vec3Arg contactNormal, float normalVelocityBias, Vec3Arg frictionDirection, in ContactSettings contactSettings) => sSolveCCDContact(body1, invM1, invI1, r1PlusU, body2, r2, contactNormal, normalVelocityBias, frictionDirection, contactSettings, EMotionType.Static),
		(Body body1, float invM1, Mat44Arg invI1, Vec3Arg r1PlusU, Body body2, Vec3Arg r2, Vec3Arg contactNormal, float normalVelocityBias, Vec3Arg frictionDirection, in ContactSettings contactSettings) => sSolveCCDContact(body1, invM1, invI1, r1PlusU, body2, r2, contactNormal, normalVelocityBias, frictionDirection, contactSettings, EMotionType.Kinematic),
		(Body body1, float invM1, Mat44Arg invI1, Vec3Arg r1PlusU, Body body2, Vec3Arg r2, Vec3Arg contactNormal, float normalVelocityBias, Vec3Arg frictionDirection, in ContactSettings contactSettings) => sSolveCCDContact(body1, invM1, invI1, r1PlusU, body2, r2, contactNormal, normalVelocityBias, frictionDirection, contactSettings, EMotionType.Dynamic)
	];

	private const int JobResolveCCDContacts_cBodiesBatch = 64;

	private unsafe void JobResolveCCDContacts(PhysicsUpdateContext context, ref PhysicsUpdateContext.Step step)
	{
#if JPH_ENABLE_ASSERTS
		// Read/write body access
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.ReadWrite, BodyAccess.EAccess.ReadWrite);

		// We activate bodies that we collide with
		using var grantActive = new BodyManager.GrantActiveBodiesAccess(true, false);
#endif

		TempAllocator tempAllocator = context.mTempAllocator;

		// Check if there's anything to do
		uint numCcdBodies = Volatile.Read(ref step.mNumCCDBodies);
		if (numCcdBodies > 0)
		{
			// Sort on fraction so that we process earliest collisions first
			// This is needed to make the simulation deterministic and also to be able to stop contact processing
			// between body pairs if an earlier hit was found involving the body by another CCD body
			// (if it's body ID < this CCD body's body ID - see filtering logic in CCDBroadPhaseCollector)
			nint* sortedCcdBodies = (nint*)tempAllocator.Allocate(numCcdBodies * (uint)sizeof(nint));
			try
			{
				{
					// We don't want to copy the entire struct (it's quite big), so we create a pointer array first
					PhysicsUpdateContext.Step.CCDBody* srcCcdBodies = (PhysicsUpdateContext.Step.CCDBody*)Unsafe.AsPointer(ref step.mCCDBodies[0]);
					nint* dstCcdBodies = sortedCcdBodies;
					nint* dstCcdBodiesEnd = dstCcdBodies + numCcdBodies;
					while (dstCcdBodies < dstCcdBodiesEnd)
						*(dstCcdBodies++) = (nint)(srcCcdBodies++);

					// Which we then sort
					QuickSort(new Span<nint>(sortedCcdBodies, (int)numCcdBodies), 0, (int)numCcdBodies, new CCDBodies_Less());
				}

				// We can collide with bodies that are not active, we track them here so we can activate them in one go at the end.
				// This is also needed because we can't modify the active body array while we iterate it.
				Span<BodyID> bodiesToActivate = stackalloc BodyID[JobResolveCCDContacts_cBodiesBatch];
				int numBodiesToActivate = 0;

				for (uint i = 0; i < numCcdBodies; ++i)
				{
					PhysicsUpdateContext.Step.CCDBody* ccdBody = (PhysicsUpdateContext.Step.CCDBody*)sortedCcdBodies[i];
					Body body1 = mBodyManager.GetBody(ccdBody->mBodyID1);
					MotionProperties bodyMp = body1.GetMotionProperties();

					// If there was a hit
					if (!ccdBody->mBodyID2.IsInvalid())
					{
						Body body2 = mBodyManager.GetBody(ccdBody->mBodyID2);

						// Determine if the other body has a CCD body
						PhysicsUpdateContext.Step.CCDBody* ccdBody2 = sGetCCDBody(body2, ref step);
						if (ccdBody2 != null)
						{
							JPH.Assert(ccdBody2->mBodyID2 != ccdBody->mBodyID1, "If we collided with another body, that other body should have ignored collisions with us!");

							// Check if the other body found a hit that is further away
							if (ccdBody2->mFraction > ccdBody->mFraction)
							{
								// Reset the colliding body of the other CCD body. The other body will shorten its distance traveled and will not do any collision response (we'll do that).
								// This means that at this point we have triggered a contact point add/persist for our further hit by accident for the other body.
								// We accept this as calling the contact point callbacks here would require persisting the manifolds up to this point and doing the callbacks single threaded.
								ccdBody2->mBodyID2 = new BodyID();
								ccdBody2->mFractionPlusSlop = ccdBody->mFraction;
							}
						}

						// If the other body moved less than us before hitting something, we're not colliding with it so we again have triggered contact point add/persist callbacks by accident.
						// We'll just move to the collision position anyway (as that's the last position we know is good), but we won't do any collision response.
						if (ccdBody2 == null || ccdBody2->mFraction >= ccdBody->mFraction)
						{
							ref readonly ContactSettings contactSettings = ref ccdBody->mContactSettings;

							// Calculate contact point velocity for body 1
							Vec3 r1PlusU = (Vec3)(ccdBody->mContactPointOn2 - (body1.GetCenterOfMassPosition() + ccdBody->mFraction * ccdBody->mDeltaPosition));
							Vec3 v1 = body1.GetPointVelocityCOM(r1PlusU);

							// Calculate inverse mass for body 1
							float invM1 = contactSettings.mInvMassScale1 * bodyMp.GetInverseMass();
							Mat44 invI1 = contactSettings.mInvInertiaScale1 * body1.GetInverseInertia();

							if (body2.IsRigidBody())
							{
								// Calculate contact point velocity for body 2
								Vec3 r2 = (Vec3)(ccdBody->mContactPointOn2 - body2.GetCenterOfMassPosition());
								Vec3 v2 = body2.GetPointVelocityCOM(r2);

								// Calculate relative contact velocity
								Vec3 relativeVelocity = v2 - v1;
								float normalVelocity = relativeVelocity.Dot(ccdBody->mContactNormal);

								// Calculate velocity bias due to restitution
								float normalVelocityBias;
								if (contactSettings.mCombinedRestitution > 0.0f && normalVelocity < -mPhysicsSettings.mMinVelocityForRestitution)
									normalVelocityBias = contactSettings.mCombinedRestitution * normalVelocity;
								else
									normalVelocityBias = 0.0f;

								// Calculate direction in which the friction operates
								Vec3 frictionDirection = relativeVelocity - normalVelocity * ccdBody->mContactNormal;

								// Dispatch to the correct form
								// using DispatchFunc = void (*)(Body &, float, Mat44Arg, Vec3Arg, Body &, Vec3Arg, Vec3Arg, float, Vec3Arg, const ContactSettings &);
								// static const DispatchFunc table[3] = { sSolveCCDContact<EMotionType::Static>, sSolveCCDContact<EMotionType::Kinematic>, sSolveCCDContact<EMotionType::Dynamic> }; (see JobResolveCCDContacts_table)
								JobResolveCCDContacts_table[(int)body2.GetMotionType()](body1, invM1, invI1, r1PlusU, body2, r2, ccdBody->mContactNormal, normalVelocityBias, frictionDirection, contactSettings);
							}
							else
							{
								SoftBodyMotionProperties softMp = (SoftBodyMotionProperties)body2.GetMotionProperties();
								SoftBodyShape softShape = (SoftBodyShape)body2.GetShape();

								// Convert the sub shape ID of the soft body to a face
								uint32 faceIdx = softShape.GetFaceIndex(ccdBody->mSubShapeID2);
								ref readonly SoftBodySharedSettings.Face face = ref softMp.GetFace(faceIdx);

								// Get vertices of the face
								ref SoftBodyVertex vtx0 = ref softMp.GetVertex(face.mVertex[0]);
								ref SoftBodyVertex vtx1 = ref softMp.GetVertex(face.mVertex[1]);
								ref SoftBodyVertex vtx2 = ref softMp.GetVertex(face.mVertex[2]);

								// Inverse mass of the face
								float vtx0Mass = vtx0.mInvMass > 0.0f ? 1.0f / vtx0.mInvMass : 1.0e10f;
								float vtx1Mass = vtx1.mInvMass > 0.0f ? 1.0f / vtx1.mInvMass : 1.0e10f;
								float vtx2Mass = vtx2.mInvMass > 0.0f ? 1.0f / vtx2.mInvMass : 1.0e10f;
								float invM2 = 1.0f / (vtx0Mass + vtx1Mass + vtx2Mass);

								// Calculate barycentric coordinates of the contact point on the soft body's face
								float u, v, w;
								RMat44 invBody2Transform = body2.GetInverseCenterOfMassTransform();
								Vec3 localContact = (Vec3)(invBody2Transform * ccdBody->mContactPointOn2);
								ClosestPoint.GetBaryCentricCoordinates(vtx0.mPosition - localContact, vtx1.mPosition - localContact, vtx2.mPosition - localContact, out u, out v, out w);

								// Calculate contact point velocity for the face
								Vec3 v2 = invBody2Transform.Multiply3x3Transposed(u * vtx0.mVelocity + v * vtx1.mVelocity + w * vtx2.mVelocity);
								float normalVelocity = (v2 - v1).Dot(ccdBody->mContactNormal);

								// Calculate velocity bias due to restitution
								float normalVelocityBias;
								if (contactSettings.mCombinedRestitution > 0.0f && normalVelocity < -mPhysicsSettings.mMinVelocityForRestitution)
									normalVelocityBias = contactSettings.mCombinedRestitution * normalVelocity;
								else
									normalVelocityBias = 0.0f;

								// Calculate resulting velocity change (the math here is similar to AxisConstraintPart but without an inertia term for body 2 as we treat it as a point mass)
								Vec3 r1PlusUXN = r1PlusU.Cross(ccdBody->mContactNormal);
								Vec3 invi1R1PlusUXN = invI1.Multiply3x3(r1PlusUXN);
								float jv = r1PlusUXN.Dot(bodyMp.GetAngularVelocity()) - normalVelocity - normalVelocityBias;
								float invEffectiveMass = invM1 + invM2 + invi1R1PlusUXN.Dot(r1PlusUXN);
								float lambda = jv / invEffectiveMass;
								bodyMp.SubLinearVelocityStep((lambda * invM1) * ccdBody->mContactNormal);
								bodyMp.ClampLinearVelocity();
								bodyMp.SubAngularVelocityStep(lambda * invi1R1PlusUXN);
								bodyMp.ClampAngularVelocity();
								Vec3 deltaV2 = invBody2Transform.Multiply3x3(lambda * ccdBody->mContactNormal);
								vtx0.mVelocity += deltaV2 * vtx0.mInvMass;
								vtx1.mVelocity += deltaV2 * vtx1.mInvMass;
								vtx2.mVelocity += deltaV2 * vtx2.mInvMass;

								// If there's a contact listener, we need to flag this vertex as having had collision and force a contact callback.
								// Note that during the soft body update that follows this, it is likely that a new collision will be found and that this will be overwritten.
								if (mSoftBodyContactListener != null)
								{
									BodyID bodyId = ccdBody->mBodyID1;
									Vec3 localNormal = invBody2Transform.Multiply3x3(ccdBody->mContactNormal);
									Plane contactPlane = Plane.sFromPointAndNormal(localContact, localNormal);
									vtx0.MarkCCDContact(bodyId, contactPlane);
									vtx1.MarkCCDContact(bodyId, contactPlane);
									vtx2.MarkCCDContact(bodyId, contactPlane);
									softMp.RequestContactCallback();
								}
							}

							// Activate the 2nd body if it is not already active
							if (body2.IsDynamic() && !body2.IsActive())
							{
								bodiesToActivate[numBodiesToActivate++] = ccdBody->mBodyID2;
								if (numBodiesToActivate == JobResolveCCDContacts_cBodiesBatch)
								{
									// Batch is full, activate now
									mBodyManager.ActivateBodies(bodiesToActivate.Slice(0, numBodiesToActivate));
									numBodiesToActivate = 0;
								}
							}

						#if JPH_DEBUG_RENDERER
							if (sDrawMotionQualityLinearCast)
							{
								// Draw the collision location
								RMat44 collisionTransform = body1.GetCenterOfMassTransform().PostTranslated(ccdBody->mFraction * ccdBody->mDeltaPosition);
								body1.GetShape().Draw(DebugRenderer.sInstance, collisionTransform, Vec3.sOne(), Color.sYellow, false, true);

								// Draw the collision location + slop
								RMat44 collisionTransformPlusSlop = body1.GetCenterOfMassTransform().PostTranslated(ccdBody->mFractionPlusSlop * ccdBody->mDeltaPosition);
								body1.GetShape().Draw(DebugRenderer.sInstance, collisionTransformPlusSlop, Vec3.sOne(), Color.sOrange, false, true);

								// Draw contact normal
								DebugRenderer.sInstance.DrawArrow(ccdBody->mContactPointOn2, ccdBody->mContactPointOn2 - ccdBody->mContactNormal, Color.sYellow, 0.1f);

								// Draw post contact velocity
								DebugRenderer.sInstance.DrawArrow(collisionTransform.GetTranslation(), collisionTransform.GetTranslation() + body1.GetLinearVelocity(), Color.sOrange, 0.1f);
								DebugRenderer.sInstance.DrawArrow(collisionTransform.GetTranslation(), collisionTransform.GetTranslation() + body1.GetAngularVelocity(), Color.sPurple, 0.1f);
							}
						#endif // JPH_DEBUG_RENDERER
						}
					}

					// Update body position
					body1.AddPositionStep(ccdBody->mDeltaPosition * ccdBody->mFractionPlusSlop);
				}

				// Activate the requested bodies
				if (numBodiesToActivate > 0)
					mBodyManager.ActivateBodies(bodiesToActivate.Slice(0, numBodiesToActivate));
			}
			finally
			{
				tempAllocator.Free(sortedCcdBodies, numCcdBodies * (uint)sizeof(nint));
			}
		}

		// Ensure we free the CCD bodies array now, will not call the destructor!
		System.Buffers.ArrayPool<int>.Shared.Return(step.mActiveBodyToCCDBody);
		step.mActiveBodyToCCDBody = null;
		step.mNumActiveBodyToCCDBody = 0;
		// temp_allocator.Free(ioStep.mCCDBodies, ioStep.mCCDBodiesCapacity * (uint)sizeof(PhysicsUpdateContext.Step.CCDBody)); (mCCDBodies is a pinned managed array, kept for the next step)
		Volatile.Write(ref mCCDBodiesCache, step.mCCDBodies);
		step.mCCDBodies = null;
		step.mCCDBodiesCapacity = 0;
	}

	private void JobContactRemovedCallbacks(in PhysicsUpdateContext.Step step)
	{
#if JPH_ENABLE_ASSERTS
		// We don't touch any bodies
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.None, BodyAccess.EAccess.None);
#endif

		// Reset the Body::EFlags::InvalidateContactCache flag for all bodies
		mBodyManager.ValidateContactCacheForAllBodies();

		// Finalize the contact cache (this swaps the read and write versions of the contact cache)
		// Trigger all contact removed callbacks by looking at last step contact points that have not been flagged as reused
		mContactManager.FinalizeContactCacheAndCallContactPointRemovedCallbacks(Volatile.Read(ref Unsafe.AsRef(in step.mNumBodyPairs)), Volatile.Read(ref Unsafe.AsRef(in step.mNumManifolds)));
	}

	private unsafe void JobSolvePositionConstraints(PhysicsUpdateContext context, ref PhysicsUpdateContext.Step step)
	{
#if JPH_ENABLE_ASSERTS
		// We fix up position errors
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.None, BodyAccess.EAccess.ReadWrite);

		// Can only deactivate bodies
		using var grantActive = new BodyManager.GrantActiveBodiesAccess(false, true);
#endif

		float deltaTime = context.mStepDeltaTime;
		float baumgarte = mPhysicsSettings.mBaumgarte;
		Constraint[] activeConstraints = context.mActiveConstraints;

		// Keep a buffer of bodies that need to go to sleep in order to not constantly lock the active bodies mutex and create contention between all solving threads
		BodyID* bodiesToSleepBuffer = stackalloc BodyID[BodiesToSleep.cBodiesToSleepSize];
		BodiesToSleep bodiesToSleep = new(mBodyManager, bodiesToSleepBuffer);

		try
		{
			bool checkIslands = true, checkSplitIslands = mPhysicsSettings.mUseLargeIslandSplitter;
			for (;;)
			{
				// First try to get work from large islands
				if (checkSplitIslands)
				{
					bool firstIteration;
					uint splitIslandIndex;
					uint32* constraintsBegin, constraintsEnd, contactsBegin, contactsEnd;
					switch (mLargeIslandSplitter.FetchNextBatch(out splitIslandIndex, out constraintsBegin, out constraintsEnd, out contactsBegin, out contactsEnd, out firstIteration))
					{
					case LargeIslandSplitter.EStatus.BatchRetrieved:
						{
							// The callees of the island builder and the contact manager take the begin/end pair as a span
							Span<uint32> constraints = new(constraintsBegin, (int)(constraintsEnd - constraintsBegin));
							Span<uint32> contacts = new(contactsBegin, (int)(contactsEnd - contactsBegin));

							// Solve the batch
							ConstraintManager.sSolvePositionConstraints(activeConstraints, constraints, deltaTime, baumgarte);
							mContactManager.SolvePositionConstraints(contacts);

							// Mark the batch as processed
							bool lastIteration, finalBatch;
							mLargeIslandSplitter.MarkBatchProcessed(splitIslandIndex, constraintsBegin, constraintsEnd, contactsBegin, contactsEnd, out lastIteration, out finalBatch);

							// The final batch will update all bounds and check sleeping
							if (finalBatch)
								CheckSleepAndUpdateBounds(mLargeIslandSplitter.GetIslandIndex(splitIslandIndex), context, step, ref bodiesToSleep);


							// We processed work, loop again
							continue;
						}

					case LargeIslandSplitter.EStatus.WaitingForBatch:
						break;

					case LargeIslandSplitter.EStatus.AllBatchesDone:
						checkSplitIslands = false;
						break;
					}
				}

				// If that didn't succeed try to process an island
				if (checkIslands)
				{
					// Next island
					uint32 islandIdx = Interlocked.Add(ref step.mSolvePositionConstraintsNextIsland, 1) - 1;
					if (islandIdx >= mIslandBuilder.GetNumIslands())
					{
						// We processed all islands, stop checking islands
						checkIslands = false;
						continue;
					}

					// Get iterators for this island
					uint32* constraintsBegin, constraintsEnd, contactsBegin, contactsEnd;
					mIslandBuilder.GetConstraintsInIsland(islandIdx, out constraintsBegin, out constraintsEnd);
					mIslandBuilder.GetContactsInIsland(islandIdx, out contactsBegin, out contactsEnd);

					// If this island is a large island, it will be picked up as a batch and we don't need to do anything here
					uint numItems = (uint)(constraintsEnd - constraintsBegin) + (uint)(contactsEnd - contactsBegin);
					if (mPhysicsSettings.mUseLargeIslandSplitter
						&& numItems >= LargeIslandSplitter.cLargeIslandTreshold)
						continue;


					// Check if this island needs solving
					if (numItems > 0)
					{
						// Iterate
						// The callees of the island builder and the contact manager take the begin/end pair as a span
						Span<uint32> constraints = new(constraintsBegin, (int)(constraintsEnd - constraintsBegin));
						Span<uint32> contacts = new(contactsBegin, (int)(contactsEnd - contactsBegin));

						uint numPositionSteps = mIslandBuilder.GetNumPositionSteps(islandIdx);
						for (uint positionStep = 0; positionStep < numPositionSteps; ++positionStep)
						{
							bool appliedImpulse = ConstraintManager.sSolvePositionConstraints(activeConstraints, constraints, deltaTime, baumgarte);
							appliedImpulse |= mContactManager.SolvePositionConstraints(contacts);
							if (!appliedImpulse)
								break;
						}
					}


					// After solving we will update all bounds and check sleeping
					CheckSleepAndUpdateBounds(islandIdx, context, step, ref bodiesToSleep);

				}
				else if (checkSplitIslands)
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
			bodiesToSleep.Dispose();
		}
	}

	private void JobSoftBodyPrepare(PhysicsUpdateContext context, ref PhysicsUpdateContext.Step step)
	{
		{
		#if JPH_ENABLE_ASSERTS
			// Reading soft body positions
			using var grant = new BodyAccess.Grant(BodyAccess.EAccess.None, BodyAccess.EAccess.Read);
		#endif

			// Get the active soft bodies
			BodyIDVector activeBodies = new();
			mBodyManager.GetActiveBodies(EBodyType.SoftBody, ref activeBodies);

			// Quit if there are no active soft bodies
			if (activeBodies.Count == 0)
			{
				// Kick the next step
				if (step.mStartNextStep != null && step.mStartNextStep.IsValid())
					step.mStartNextStep.RemoveDependency();
				return;
			}

			// Sort to get a deterministic update order
			QuickSort(CollectionsMarshal.AsSpan(activeBodies), 0, activeBodies.Count, new BodyID_Less());

			// Allocate soft body contexts
			context.mNumSoftBodies = (uint)activeBodies.Count;
			context.mSoftBodyUpdateContexts = System.Buffers.ArrayPool<SoftBodyUpdateContext>.Shared.Rent((int)context.mNumSoftBodies);

			// Initialize soft body contexts
			for (int sbCtx = 0, sbCtxEnd = (int)context.mNumSoftBodies; sbCtx < sbCtxEnd; ++sbCtx)
			{
				context.mSoftBodyUpdateContexts[sbCtx] = new SoftBodyUpdateContext();
				Body body = mBodyManager.GetBody(activeBodies[sbCtx]);
				SoftBodyMotionProperties mp = (SoftBodyMotionProperties)body.GetMotionProperties();
				mp.InitializeUpdateContext(context.mStepDeltaTime, body, this, context.mSoftBodyUpdateContexts[sbCtx]);
			}
		}

		// We're ready to collide the first soft body
		Volatile.Write(ref context.mSoftBodyToCollide, 0);

		// Determine number of jobs to spawn
		int numSoftBodyJobs = context.GetMaxConcurrency();

		// ioStep is a ref parameter and cannot be captured by the lambdas below, so each lambda binds it again from its index in the context
		int stepIndex = sGetStepIndex(context, ref step);

		// Create finalize job
		step.mSoftBodyFinalize = context.mJobSystem.CreateJob("SoftBodyFinalize", cColorSoftBodyFinalize, () =>
		{
			ref PhysicsUpdateContext.Step ioStep = ref CollectionsMarshal.AsSpan(context.mSteps)[stepIndex];
			context.mPhysicsSystem.JobSoftBodyFinalize(context);

			// Kick the next step
			if (ioStep.mStartNextStep != null && ioStep.mStartNextStep.IsValid())
				ioStep.mStartNextStep.RemoveDependency();
		}, (uint)numSoftBodyJobs); // depends on: soft body simulate
		context.mBarrier.AddJob(step.mSoftBodyFinalize);

		// Create simulate jobs
		step.mSoftBodySimulate.resize(numSoftBodyJobs);
		for (int i = 0; i < numSoftBodyJobs; ++i)
		{
			int iValue = i; // The source lambda captures i by value
			step.mSoftBodySimulate[i] = context.mJobSystem.CreateJob("SoftBodySimulate", cColorSoftBodySimulate, () =>
				{
					ref PhysicsUpdateContext.Step ioStep = ref CollectionsMarshal.AsSpan(context.mSteps)[stepIndex];
					ioStep.mContext.mPhysicsSystem.JobSoftBodySimulate(ioStep.mContext, (uint)iValue);

					ioStep.mSoftBodyFinalize.RemoveDependency();
				}, (uint)numSoftBodyJobs); // depends on: soft body collide
		}
		context.mBarrier.AddJobs(step.mSoftBodySimulate.AsSpan());

		// Create collision jobs
		step.mSoftBodyCollide.resize(numSoftBodyJobs);
		for (int i = 0; i < numSoftBodyJobs; ++i)
			step.mSoftBodyCollide[i] = context.mJobSystem.CreateJob("SoftBodyCollide", cColorSoftBodyCollide, () =>
				{
					ref PhysicsUpdateContext.Step ioStep = ref CollectionsMarshal.AsSpan(context.mSteps)[stepIndex];
					context.mPhysicsSystem.JobSoftBodyCollide(context);

					foreach (JobHandle h in ioStep.mSoftBodySimulate)
						h.RemoveDependency();
				}); // depends on: nothing
		context.mBarrier.AddJobs(step.mSoftBodyCollide.AsSpan());
	}

	private void JobSoftBodyCollide(PhysicsUpdateContext context)
	{
#if JPH_ENABLE_ASSERTS
		// Reading rigid body positions and velocities
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.Read, BodyAccess.EAccess.Read);
#endif

		for (;;)
		{
			// Fetch the next soft body
			uint sbIdx = Interlocked.Add(ref context.mSoftBodyToCollide, 1) - 1;
			if (sbIdx >= context.mNumSoftBodies)
				break;

			// Do a broadphase check
			SoftBodyUpdateContext sbCtx = context.mSoftBodyUpdateContexts[sbIdx];
			sbCtx.mMotionProperties.DetermineCollidingShapes(sbCtx, this, GetBodyLockInterfaceNoLock());
		}
	}

	private void JobSoftBodySimulate(PhysicsUpdateContext context, uint threadIndex)
	{
#if JPH_ENABLE_ASSERTS
		// Updating velocities of soft bodies, allow the contact listener to read the soft body state
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.ReadWrite, BodyAccess.EAccess.Read);
#endif

		// Calculate at which body we start to distribute the workload across the threads
		uint numSoftBodies = context.mNumSoftBodies;
		uint startIdx = threadIndex * numSoftBodies / (uint)context.GetMaxConcurrency();

		// Keep running partial updates until everything has been updated
		uint status;
		do
		{
			// Reset status
			status = 0;

			// Update all soft bodies
			for (uint i = 0; i < numSoftBodies; ++i)
			{
				// Fetch the soft body context
				SoftBodyUpdateContext sbCtx = context.mSoftBodyUpdateContexts[(startIdx + i) % numSoftBodies];

				// To avoid trashing the cache too much, we prefer to stick to one soft body until we cannot progress it any further
				uint sbStatus;
				do
				{
					sbStatus = (uint)sbCtx.mMotionProperties.ParallelUpdate(sbCtx, mPhysicsSettings);
					status |= sbStatus;
				} while (sbStatus == (uint)SoftBodyMotionProperties.EStatus.DidWork);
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

	private void JobSoftBodyFinalize(PhysicsUpdateContext context)
	{
#if JPH_ENABLE_ASSERTS
		// Updating rigid body velocities and soft body positions / velocities
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.ReadWrite, BodyAccess.EAccess.ReadWrite);

		// Can activate and deactivate bodies
		using var grantActive = new BodyManager.GrantActiveBodiesAccess(true, true);
#endif

		Span<BodyID> bodiesToUpdateBounds = stackalloc BodyID[JobSoftBodyFinalize_cBodiesBatch];
		int numBodiesToUpdateBounds = 0;
		Span<BodyID> bodiesToPutToSleep = stackalloc BodyID[JobSoftBodyFinalize_cBodiesBatch];
		int numBodiesToPutToSleep = 0;

		for (int sbCtxIdx = 0, sbCtxEnd = (int)context.mNumSoftBodies; sbCtxIdx < sbCtxEnd; ++sbCtxIdx)
		{
			SoftBodyUpdateContext sbCtx = context.mSoftBodyUpdateContexts[sbCtxIdx];

			// Apply the rigid body velocity deltas
			sbCtx.mMotionProperties.UpdateRigidBodyVelocities(sbCtx, GetBodyInterfaceNoLock());

			// Update the position
			sbCtx.mBody.SetPositionAndRotationInternal(sbCtx.mBody.GetPosition() + sbCtx.mDeltaPosition, sbCtx.mBody.GetRotation(), false);

			BodyID id = sbCtx.mBody.GetID();
			bodiesToUpdateBounds[numBodiesToUpdateBounds++] = id;
			if (numBodiesToUpdateBounds == JobSoftBodyFinalize_cBodiesBatch)
			{
				// Buffer full, flush now
				mBroadPhase.NotifyBodiesAABBChanged(bodiesToUpdateBounds.Slice(0, numBodiesToUpdateBounds), false);
				numBodiesToUpdateBounds = 0;
			}

			if (sbCtx.mCanSleep == ECanSleep.CanSleep)
			{
				// This body should go to sleep
				bodiesToPutToSleep[numBodiesToPutToSleep++] = id;
				if (numBodiesToPutToSleep == JobSoftBodyFinalize_cBodiesBatch)
				{
					mBodyManager.DeactivateBodies(bodiesToPutToSleep.Slice(0, numBodiesToPutToSleep));
					numBodiesToPutToSleep = 0;
				}
			}
		}

		// Notify change bounds on requested bodies
		if (numBodiesToUpdateBounds > 0)
			mBroadPhase.NotifyBodiesAABBChanged(bodiesToUpdateBounds.Slice(0, numBodiesToUpdateBounds), false);

		// Notify bodies to go to sleep
		if (numBodiesToPutToSleep > 0)
			mBodyManager.DeactivateBodies(bodiesToPutToSleep.Slice(0, numBodiesToPutToSleep));

		// Free soft body contexts
		System.Buffers.ArrayPool<SoftBodyUpdateContext>.Shared.Return(context.mSoftBodyUpdateContexts);
	}

	/// <summary>
	/// Tries to spawn a new FindCollisions job if max concurrency hasn't been reached yet
	/// </summary>
	private void TrySpawnJobFindCollisions(ref PhysicsUpdateContext.Step step)
	{
		// Get how many jobs we can spawn and check if we can spawn more
		uint maxJobs = (uint)step.mBodyPairQueues.Count;
		if (CountBits(Volatile.Read(ref step.mActiveFindCollisionJobs)) >= maxJobs)
			return;

		// Count how many body pairs we have waiting
		uint32 numBodyPairs = 0;
		foreach (ref readonly PhysicsUpdateContext.BodyPairQueue queue in step.mBodyPairQueues.AsSpan())
			numBodyPairs += Volatile.Read(ref Unsafe.AsRef(in queue.mWriteIdx)) - Volatile.Read(ref Unsafe.AsRef(in queue.mReadIdx));

		// Count how many active bodies we have waiting
		uint32 numActiveBodies = mBodyManager.GetNumActiveBodies(EBodyType.RigidBody) - Volatile.Read(ref step.mActiveBodyReadIdx);

		// Calculate how many jobs we would like
		uint desiredNumJobs = (maxJobs < (numBodyPairs + cNarrowPhaseBatchSize - 1) / cNarrowPhaseBatchSize + (numActiveBodies + cActiveBodiesBatchSize - 1) / cActiveBodiesBatchSize ? maxJobs : (numBodyPairs + cNarrowPhaseBatchSize - 1) / cNarrowPhaseBatchSize + (numActiveBodies + cActiveBodiesBatchSize - 1) / cActiveBodiesBatchSize);

		for (;;)
		{
			// Get the bit mask of active jobs and see if we can spawn more
			uint32 currentActiveJobs = Volatile.Read(ref step.mActiveFindCollisionJobs);
			uint jobIndex = CountTrailingZeros(~currentActiveJobs);
			if (jobIndex >= desiredNumJobs)
				break;

			// Try to claim the job index
			uint32 jobMask = (uint32)1 << (int)jobIndex;
			uint32 prevValue = Interlocked.Or(ref step.mActiveFindCollisionJobs, jobMask);
			if ((prevValue & jobMask) == 0)
			{
				// Add dependencies from the find collisions job to the next jobs
				step.mUpdateBroadphaseFinalize.AddDependency();
				step.mFinalizeIslands.AddDependency();

				// Start the job
				// ioStep is a ref parameter and cannot be captured by the lambda below, so the lambda binds it again from its index in the context
				PhysicsUpdateContext stepContext = step.mContext;
				int stepIndex = sGetStepIndex(stepContext, ref step);
				JobHandle job = step.mContext.mJobSystem.CreateJob("FindCollisions", cColorFindCollisions, () =>
					{
						ref PhysicsUpdateContext.Step ioStep = ref CollectionsMarshal.AsSpan(stepContext.mSteps)[stepIndex];
						ioStep.mContext.mPhysicsSystem.JobFindCollisions(ref ioStep, (int)jobIndex);
					});

				// Add the job to the job barrier so the main updating thread can execute the job too
				step.mContext.mBarrier.AddJob(job);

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
		public readonly ContactManifold SwapShapes() => new ContactManifold { mBaseOffset = mBaseOffset, mWorldSpaceNormal = -mWorldSpaceNormal, mPenetrationDepth = mPenetrationDepth, mSubShapeID1 = mSubShapeID2, mSubShapeID2 = mSubShapeID1, mRelativeContactPointsOn1 = mRelativeContactPointsOn2, mRelativeContactPointsOn2 = mRelativeContactPointsOn1 };

		/// <summary>
		/// Access to the world space contact positions
		/// </summary>
		public readonly RVec3 GetWorldSpaceContactPointOn1(uint index) => mBaseOffset + mRelativeContactPointsOn1[index];

		/// <summary>
		/// Access to the world space contact positions
		/// </summary>
		public readonly RVec3 GetWorldSpaceContactPointOn2(uint index) => mBaseOffset + mRelativeContactPointsOn2[index];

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

		public static implicit operator ContactManifold(in ProcessBodyPair_MyManifold value) => new ContactManifold { mBaseOffset = value.mBaseOffset, mWorldSpaceNormal = value.mWorldSpaceNormal, mPenetrationDepth = value.mPenetrationDepth, mSubShapeID1 = value.mSubShapeID1, mSubShapeID2 = value.mSubShapeID2, mRelativeContactPointsOn1 = value.mRelativeContactPointsOn1, mRelativeContactPointsOn2 = value.mRelativeContactPointsOn2 };

		// Members of MyManifold
		public Vec3 mFirstWorldSpaceNormal;
	}

	// Create collector
	private class ProcessBodyPair_ReductionCollideShapeCollector : CollideShapeCollector
	{
		public ProcessBodyPair_ReductionCollideShapeCollector(PhysicsSystem system, Body body1, Body body2)
		{
			mSystem = system;
			mBody1 = body1;
			mBody2 = body2;
		}

		// Perf: the C++ collector is a stack object; here it must be a class (it derives from the abstract CollideShapeCollector and is
		// passed by base reference), and at 67 KB a new one per body pair dominated the allocation rate. ProcessBodyPair_State holds one
		// per job and reuses it, see ProcessBodyPair_State.AcquireCollector.
		[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
		public void Reinitialize(PhysicsSystem system, Body body1, Body body2)
		{
			ResetEarlyOutFraction();
			// Port: the context is never set on this collector (the body vs body collide functions copy it into their own collectors), so it is still the default from construction and is not rewritten (a struct with a reference, copied with a barrier)
			// Perf: a reference store into a heap object is a write barrier call, so mSystem, which keeps its reference, is not stored again
			if (!ReferenceEquals(mSystem, system))
				mSystem = system;
			mBody1 = body1;
			mBody2 = body2;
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

		public override void AddHit(in CollideShapeResult result)
		{
			// The first body should be the one with the highest motion type
			JPH.Assert(mBody1.GetMotionType() >= mBody2.GetMotionType());
			JPH.Assert(!ShouldEarlyOut());

			// Test if we want to accept this hit
			if (mValidateBodyPair)
			{
				switch (mSystem.mContactManager.ValidateContactPoint(mBody1, mBody2, mBody1.GetCenterOfMassPosition(), result))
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
			Vec3 worldSpaceNormal = result.mPenetrationAxis.Normalized();

			// Check if we can add it to an existing manifold
			int manifold;
			float contactNormalCosMaxDeltaRot = mSystem.mPhysicsSettings.mContactNormalCosMaxDeltaRotation;
			for (manifold = 0; manifold != (int)mManifolds.size(); ++manifold)
				if (worldSpaceNormal.Dot(mManifolds[manifold].mFirstWorldSpaceNormal) >= contactNormalCosMaxDeltaRot)
				{
					// Update average normal
					mManifolds[manifold].mWorldSpaceNormal += worldSpaceNormal;
					mManifolds[manifold].mPenetrationDepth = (mManifolds[manifold].mPenetrationDepth < result.mPenetrationDepth ? result.mPenetrationDepth : mManifolds[manifold].mPenetrationDepth);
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
					if (result.mPenetrationDepth < mManifolds[manifold].mPenetrationDepth)
						return;

					// Replace the manifold
					// Perf: every field of the aggregate is assigned in place; the contact point arrays are set to size 0 without clearing
					// their (unmanaged) storage, as the C++ { } does. A temporary would be zeroed and copied (2 KB each way).
					sInitManifold(ref mManifolds[manifold], mBody1.GetCenterOfMassPosition(), worldSpaceNormal, result.mPenetrationDepth, result.mSubShapeID1, result.mSubShapeID2);
				}
				else
				{
					// Not full, create new manifold
					// Perf: constructed in place in the new slot, see sInitManifold
					sInitManifold(ref mManifolds.emplace_back_uninitialized(), mBody1.GetCenterOfMassPosition(), worldSpaceNormal, result.mPenetrationDepth, result.mSubShapeID1, result.mSubShapeID2);
					manifold = (int)mManifolds.size() - 1;
				}
			}

			// Determine contact points
			ref readonly PhysicsSettings settings = ref mSystem.mPhysicsSettings;
			ManifoldBetweenTwoFaces(result.mContactPointOn1, result.mContactPointOn2, result.mPenetrationAxis, settings.mSpeculativeContactDistance + settings.mManifoldTolerance, result.mShape1Face, result.mShape2Face, ref mManifolds[manifold].mRelativeContactPointsOn1, ref mManifolds[manifold].mRelativeContactPointsOn2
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
		private static void sInitManifold(ref ProcessBodyPair_MyManifold manifold, RVec3 baseOffset, Vec3 normal, float penetrationDepth, SubShapeID subShapeID1, SubShapeID subShapeID2)
		{
			manifold.mBaseOffset = baseOffset;
			manifold.mWorldSpaceNormal = normal;
			manifold.mPenetrationDepth = penetrationDepth;
			manifold.mSubShapeID1 = subShapeID1;
			manifold.mSubShapeID2 = subShapeID2;
			manifold.mRelativeContactPointsOn1.InitUninitialized();
			manifold.mRelativeContactPointsOn2.InitUninitialized();
			manifold.mFirstWorldSpaceNormal = normal;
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
		public unsafe ProcessBodyPair_NonReductionCollideShapeCollector(PhysicsSystem system, ContactConstraintManager.ContactAllocator contactAllocator, Body body1, Body body2, void* pairHandle)
		{
			mSystem = system;
			mContactAllocator = contactAllocator;
			mBody1 = body1;
			mBody2 = body2;
			mBodyPairHandle = pairHandle;
		}

		// Perf: locals are not zeroed on entry; the manifold is written before it is read, see below, and every other local is written before it is read
		[System.Runtime.CompilerServices.SkipLocalsInit]
		public override unsafe void AddHit(in CollideShapeResult result)
		{
			// The first body should be the one with the highest motion type
			JPH.Assert(mBody1.GetMotionType() >= mBody2.GetMotionType());
			JPH.Assert(!ShouldEarlyOut());

			// Test if we want to accept this hit
			if (mValidateBodyPair)
			{
				switch (mSystem.mContactManager.ValidateContactPoint(mBody1, mBody2, mBody1.GetCenterOfMassPosition(), result))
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
			ManifoldBetweenTwoFaces(result.mContactPointOn1, result.mContactPointOn2, result.mPenetrationAxis, settings.mSpeculativeContactDistance + settings.mManifoldTolerance, result.mShape1Face, result.mShape2Face, ref manifold.mRelativeContactPointsOn1, ref manifold.mRelativeContactPointsOn2
#if JPH_DEBUG_RENDERER
				, manifold.mBaseOffset
#endif
				);

			// Calculate normal
			manifold.mWorldSpaceNormal = result.mPenetrationAxis.Normalized();

			// Store penetration depth
			manifold.mPenetrationDepth = result.mPenetrationDepth;

			// Prune if we have more than 4 points
			if (manifold.mRelativeContactPointsOn1.size() > 4)
				PruneContactPoints(manifold.mWorldSpaceNormal, ref manifold.mRelativeContactPointsOn1, ref manifold.mRelativeContactPointsOn2
#if JPH_DEBUG_RENDERER
					, manifold.mBaseOffset
#endif
					);

			// Set other properties
			manifold.mSubShapeID1 = result.mSubShapeID1;
			manifold.mSubShapeID2 = result.mSubShapeID2;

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
		public ProcessBodyPair_ReductionCollideShapeCollector AcquireCollector(PhysicsSystem system, Body body1, Body body2)
		{
			ProcessBodyPair_ReductionCollideShapeCollector? collector = mCollector;
			if (collector == null)
			{
				// First use: the object stays in the slot, in use
				collector = new ProcessBodyPair_ReductionCollideShapeCollector(system, body1, body2);
				mCollector = collector;
				mCollectorInUse = true;
				return collector;
			}
			if (mCollectorInUse)
				return new ProcessBodyPair_ReductionCollideShapeCollector(system, body1, body2); // nested call
			mCollectorInUse = true;
			collector.Reinitialize(system, body1, body2);
			return collector;
		}

		[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
		public void Release(ProcessBodyPair_ReductionCollideShapeCollector collector)
		{
			collector.ClearReferences();
			// A collector from a nested call is not the one in the slot and is dropped
			if (ReferenceEquals(collector, mCollector))
				mCollectorInUse = false;
		}

		[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
		public SimShapeFilterWrapper AcquireShapeFilter(SimShapeFilter? filter, Body body1)
		{
			SimShapeFilterWrapper? wrapper = mShapeFilter;
			if (wrapper == null)
			{
				wrapper = new SimShapeFilterWrapper(filter, body1);
				mShapeFilter = wrapper;
				mShapeFilterInUse = true;
				return wrapper;
			}
			if (mShapeFilterInUse)
				return new SimShapeFilterWrapper(filter, body1); // nested call
			mShapeFilterInUse = true;
			wrapper.Reinitialize(filter, body1);
			return wrapper;
		}

		[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
		public void Release(SimShapeFilterWrapper wrapper)
		{
			wrapper.ClearReferences();
			if (ReferenceEquals(wrapper, mShapeFilter))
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
	private unsafe void ProcessBodyPair(ContactConstraintManager.ContactAllocator contactAllocator, in BodyPair bodyPair, ProcessBodyPair_State state)
	{
		// Fetch body pair
		Body body1 = mBodyManager.GetBody(bodyPair.mBodyA);
		Body body2 = mBodyManager.GetBody(bodyPair.mBodyB);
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
				mBodyManager.ActivateBodies(new ReadOnlySpan<BodyID>(in bodyPair.mBodyB));

			// Soft body processing is done later in the pipeline
			return;
		}

		// Ensure that body1 has the higher motion type (i.e. dynamic trumps kinematic), this ensures that we do the collision detection in the space of a moving body,
		// which avoids accuracy problems when testing a very large static object against a small dynamic object
		// Ensure that body1 id < body2 id when motion types are the same.
		if (body1.GetMotionType() < body2.GetMotionType()
			|| (body1.GetMotionType() == body2.GetMotionType() && bodyPair.mBodyB < bodyPair.mBodyA))
			(body1, body2) = (body2, body1);

		// Check if the contact points from the previous frame are reusable and if so copy them
		bool pairHandled = false;
		if (mPhysicsSettings.mUseBodyPairContactCache && !(body1.IsCollisionCacheInvalid() || body2.IsCollisionCacheInvalid()))
			mContactManager.GetContactsFromCache(contactAllocator, body1, body2, out pairHandled);

		// If the cache hasn't handled this body pair do actual collision detection
		if (!pairHandled)
		{

			// Create entry in the cache for this body pair
			// Needs to happen irrespective if we found a collision or not (we want to remember that no collision was found too)
			void* bodyPairHandle = mContactManager.AddBodyPair(contactAllocator, body1, body2);
			if (bodyPairHandle == null)
				return; // Out of cache space

			// Create the query settings
			CollideShapeSettings settings = new();
			settings.mCollectFacesMode = ECollectFacesMode.CollectFaces;
			settings.mActiveEdgeMode = mPhysicsSettings.mCheckActiveEdges ? EActiveEdgeMode.CollideOnlyWithActive : EActiveEdgeMode.CollideWithAll;
			settings.mMaxSeparationDistance = body1.IsSensor() || body2.IsSensor() ? 0.0f : mPhysicsSettings.mSpeculativeContactDistance;
			settings.mActiveEdgeMovementDirection = body1.GetLinearVelocity() - body2.GetLinearVelocity();
			settings.mInternalEdgeRemovalVertexToleranceSq = mPhysicsSettings.mInternalEdgeRemovalVertexToleranceSq;

			// Create shape filter
			// Perf: reused per-thread instance instead of a new wrapper and default filter per body pair, see sAcquire
			SimShapeFilterWrapper shapeFilter = state.AcquireShapeFilter(mSimShapeFilter, body1);
			shapeFilter.SetBody2(body2);

			// Get transforms relative to body1
			RVec3 offset = body1.GetCenterOfMassPosition();
			Mat44 transform1 = Mat44.sRotation(body1.GetRotation());
			Mat44 transform2 = body2.GetCenterOfMassTransform().PostTranslated(-offset).ToMat44();

			if (mPhysicsSettings.mUseManifoldReduction				// Check global flag
				&& body1.GetUseManifoldReductionWithBody(body2))	// Check body flag
			{
				// Version WITH contact manifold reduction

				// Perf: reused per-thread instance instead of a new 67 KB object per body pair, see sAcquire
				ProcessBodyPair_ReductionCollideShapeCollector collector = state.AcquireCollector(this, body1, body2);

				// Perform collision detection between the two shapes
				// Perf: the C++ std::function holds the default function and the call is cheap; a C# delegate to a static method goes through a thunk, so call the default directly
				if (mSimCollideBodyVsBodyIsDefault)
					sDefaultSimCollideBodyVsBody(body1, body2, transform1, transform2, ref settings, collector, shapeFilter.GetFilter());
				else
					mSimCollideBodyVsBody(body1, body2, transform1, transform2, ref settings, collector, shapeFilter.GetFilter());

				// Add the contacts
				bool linkAndActivateBodies = true;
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
					mContactManager.AddContactConstraint(contactAllocator, ref linkAndActivateBodies, bodyPairHandle, body1, body2, System.Runtime.CompilerServices.Unsafe.As<ProcessBodyPair_MyManifold, ContactManifold>(ref manifold));
				}

				// Perf: end of the C++ collector's scope, see sAcquire
				state.Release(collector);
			}
			else
			{
				// Version WITHOUT contact manifold reduction

				ProcessBodyPair_NonReductionCollideShapeCollector collector = new(this, contactAllocator, body1, body2, bodyPairHandle);

				// Perform collision detection between the two shapes
				// Perf: the C++ std::function holds the default function and the call is cheap; a C# delegate to a static method goes through a thunk, so call the default directly
				if (mSimCollideBodyVsBodyIsDefault)
					sDefaultSimCollideBodyVsBody(body1, body2, transform1, transform2, ref settings, collector, shapeFilter.GetFilter());
				else
					mSimCollideBodyVsBody(body1, body2, transform1, transform2, ref settings, collector, shapeFilter.GetFilter());
			}

			// Perf: end of the C++ shape filter's scope, see sAcquire
			state.Release(shapeFilter);
		}
	}

	/// <summary>
	/// This helper batches up bodies that need to put to sleep to avoid contention on the activation mutex
	/// </summary>
	private unsafe ref struct BodiesToSleep
	{
		public const int cBodiesToSleepSize = 512;
		public const int cMaxBodiesToPutInBuffer = 128;

		public BodiesToSleep(BodyManager bodyManager, BodyID* bodiesToSleepBuffer)
		{
			mBodyManager = bodyManager;
			mBodiesToSleepBuffer = bodiesToSleepBuffer;
			mBodiesToSleepCur = bodiesToSleepBuffer;
		}

		public readonly void Dispose()
		{
			// Flush the bodies to sleep buffer
			int numBodiesInBuffer = (int)(mBodiesToSleepCur - mBodiesToSleepBuffer);
			if (numBodiesInBuffer > 0)
				mBodyManager.DeactivateBodies(new ReadOnlySpan<BodyID>(mBodiesToSleepBuffer, numBodiesInBuffer));
		}

		public void PutToSleep(BodyID* begin, BodyID* end)
		{
			int numBodiesToSleep = (int)(end - begin);
			if (numBodiesToSleep > cMaxBodiesToPutInBuffer)
			{
				// Too many bodies, deactivate immediately
				mBodyManager.DeactivateBodies(new ReadOnlySpan<BodyID>(begin, numBodiesToSleep));
			}
			else
			{
				// Check if there's enough space in the bodies to sleep buffer
				int numBodiesInBuffer = (int)(mBodiesToSleepCur - mBodiesToSleepBuffer);
				if (numBodiesInBuffer + numBodiesToSleep > cBodiesToSleepSize)
				{
					// Flush the bodies to sleep buffer
					mBodyManager.DeactivateBodies(new ReadOnlySpan<BodyID>(mBodiesToSleepBuffer, numBodiesInBuffer));
					mBodiesToSleepCur = mBodiesToSleepBuffer;
				}

				// Copy the bodies in the buffer
				new ReadOnlySpan<BodyID>(begin, numBodiesToSleep).CopyTo(new Span<BodyID>(mBodiesToSleepCur, numBodiesToSleep));
				mBodiesToSleepCur += numBodiesToSleep;
			}
		}

		private readonly BodyManager mBodyManager;
		private readonly BodyID* mBodiesToSleepBuffer;
		private BodyID* mBodiesToSleepCur;
	}

	/// <summary>
	/// Called at the end of JobSolveVelocityConstraints to check if bodies need to go to sleep and to update their bounding box in the broadphase
	/// </summary>
	private unsafe void CheckSleepAndUpdateBounds(uint32 islandIndex, PhysicsUpdateContext context, in PhysicsUpdateContext.Step step, ref BodiesToSleep bodiesToSleep)
	{
		// Get the bodies that belong to this island
		BodyID* bodiesBegin, bodiesEnd;
		mIslandBuilder.GetBodiesInIsland(islandIndex, out bodiesBegin, out bodiesEnd);

		// Only check sleeping in the last step
		// Also resets force and torque used during the apply gravity phase
		if (step.mIsLast)
		{
			// static_assert(int(ECanSleep::CannotSleep) == 0 && int(ECanSleep::CanSleep) == 1, "Loop below makes this assumption");
			int allCanSleep = mPhysicsSettings.mAllowSleeping ? (int)ECanSleep.CanSleep : (int)ECanSleep.CannotSleep;

			float timeBeforeSleep = mPhysicsSettings.mTimeBeforeSleep;
			float maxMovement = mPhysicsSettings.mPointVelocitySleepThreshold * timeBeforeSleep;

			for (BodyID* bodyId = bodiesBegin; bodyId < bodiesEnd; ++bodyId)
			{
				Body body = mBodyManager.GetBody(*bodyId);

				// Update bounding box
				body.CalculateWorldSpaceBoundsInternal();

				// Update sleeping
				allCanSleep &= (int)body.UpdateSleepStateInternal(context.mStepDeltaTime, maxMovement, timeBeforeSleep);

				// Reset force and torque
				MotionProperties mp = body.GetMotionProperties();
				mp.ResetForce();
				mp.ResetTorque();
			}

			// If all bodies indicate they can sleep we can deactivate them
			if (allCanSleep == (int)ECanSleep.CanSleep)
				bodiesToSleep.PutToSleep(bodiesBegin, bodiesEnd);
		}
		else
		{
			// Update bounding box only for all other steps
			for (BodyID* bodyId = bodiesBegin; bodyId < bodiesEnd; ++bodyId)
			{
				Body body = mBodyManager.GetBody(*bodyId);
				body.CalculateWorldSpaceBoundsInternal();
			}
		}

		// Notify broadphase of changed objects
		// Note: Shuffles the BodyID's around!!!
		mBroadPhase.NotifyBodiesAABBChanged(new Span<BodyID>(bodiesBegin, (int)(bodiesEnd - bodiesBegin)), false);
	}

	/// <summary>
	/// Helper function that solves the velocity of a CCD contact
	/// </summary>
	private static void sSolveCCDContact(Body body1, float invM1, Mat44Arg invI1, Vec3Arg r1PlusU, Body body2, Vec3Arg r2, Vec3Arg contactNormal, float normalVelocityBias, Vec3Arg frictionDirection, in ContactSettings contactSettings, EMotionType Type2)
	{
		MotionProperties bodyMp = body1.GetMotionProperties();

		// Get inverse mass of body 2
		float invM2;
		Mat44 invI2;
		if (Type2 == EMotionType.Dynamic)
		{
			invM2 = contactSettings.mInvMassScale2 * body2.GetMotionPropertiesUnchecked().GetInverseMassUnchecked();
			invI2 = contactSettings.mInvInertiaScale2 * body2.GetInverseInertia();
		}
		else
		{
			invM2 = 0.0f;
			invI2 = Mat44.sZero();
		}

		// Get velocities
		Vec3 linearVelocity1 = bodyMp.GetLinearVelocity();
		Vec3 angularVelocity1 = bodyMp.GetAngularVelocity();
		Vec3 linearVelocity2, angularVelocity2;
		if (Type2 != EMotionType.Static)
		{
			MotionProperties body2Mp = body2.GetMotionPropertiesUnchecked();
			linearVelocity2 = body2Mp.GetLinearVelocity();
			angularVelocity2 = body2Mp.GetAngularVelocity();
		}
		else
		{
			linearVelocity2 = Vec3.sZero();
			angularVelocity2 = Vec3.sZero();
		}

		// Solve contact constraint
		// ContactConstraintPart<EMotionType::Dynamic, EMotionType::Dynamic>: the non-type template arguments are passed as the trailing parameters Type1 and Type2 of each method that takes them
		ContactConstraintPart contactConstraint = new();
		contactConstraint.SetTotalLambda(0.0f);
		contactConstraint.CalculateConstraintProperties(invM1, invI1, r1PlusU, invM2, invI2, r2, contactNormal, EMotionType.Dynamic, EMotionType.Dynamic, normalVelocityBias);
		contactConstraint.SolveVelocityConstraint(ref linearVelocity1, ref angularVelocity1, ref linearVelocity2, ref angularVelocity2, invM1, invM2, contactNormal, -FLT_MAX, FLT_MAX, EMotionType.Dynamic, EMotionType.Dynamic);

		// Apply friction
		if (contactSettings.mCombinedFriction > 0.0f)
		{
			// Calculate friction direction by removing normal velocity from the relative velocity
			float frictionDirectionLenSq = frictionDirection.LengthSq();
			if (frictionDirectionLenSq > 1.0e-12f)
			{
				// Normalize friction direction
				Vec3 friction_direction = frictionDirection / Sqrt(frictionDirectionLenSq);

				// Calculate max friction impulse
				float maxLambdaF = contactSettings.mCombinedFriction * contactConstraint.GetTotalLambda();

				// ContactConstraintPart<EMotionType::Dynamic, EMotionType::Dynamic>: see above
				ContactConstraintPart friction = new();
				friction.SetTotalLambda(0.0f);
				friction.CalculateConstraintProperties(invM1, invI1, r1PlusU, invM2, invI2, r2, friction_direction, EMotionType.Dynamic, EMotionType.Dynamic, 0.0f);
				friction.SolveVelocityConstraint(ref linearVelocity1, ref angularVelocity1, ref linearVelocity2, ref angularVelocity2, invM1, invM2, friction_direction, -maxLambdaF, maxLambdaF, EMotionType.Dynamic, EMotionType.Dynamic);
			}
		}

		// Write back velocities
		bodyMp.SetLinearVelocityClamped(linearVelocity1);
		bodyMp.SetAngularVelocityClamped(angularVelocity1);
		if (Type2 != EMotionType.Static)
		{
			MotionProperties body2Mp = body2.GetMotionProperties();
			body2Mp.SetLinearVelocityClamped(linearVelocity2);
			body2Mp.SetAngularVelocityClamped(angularVelocity2);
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
	private readonly BodyManager mBodyManager = new();

	/// <summary>
	/// Body locking interfaces
	/// </summary>
	private readonly BodyLockInterfaceNoLock mBodyLockInterfaceNoLock;
	private readonly BodyLockInterfaceLocking mBodyLockInterfaceLocking;

	/// <summary>
	/// Body interfaces
	/// </summary>
	private readonly BodyInterface mBodyInterfaceNoLock = new();
	private readonly BodyInterface mBodyInterfaceLocking = new();

	/// <summary>
	/// Narrow phase query interface
	/// </summary>
	private readonly NarrowPhaseQuery mNarrowPhaseQueryNoLock = new();
	private readonly NarrowPhaseQuery mNarrowPhaseQueryLocking = new();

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
	private PhysicsSettings mPhysicsSettings = new();

	/// <summary>
	/// The contact manager resolves all contacts during a simulation step
	/// </summary>
	private readonly ContactConstraintManager mContactManager;

	/// <summary>
	/// All non-contact constraints
	/// </summary>
	private readonly ConstraintManager mConstraintManager;

	/// <summary>
	/// Keeps track of connected bodies and builds islands for multithreaded velocity/position update
	/// </summary>
	private IslandBuilder mIslandBuilder = new();

	/// <summary>
	/// Will split large islands into smaller groups of bodies that can be processed in parallel
	/// </summary>
	private readonly LargeIslandSplitter mLargeIslandSplitter = new();

	/// <summary>Port: pinned CCD body array of a finished step, reused by the next step (see JobPreIntegrateVelocity)</summary>
	private PhysicsUpdateContext.Step.CCDBody[]? mCCDBodiesCache;

	/// <summary>
	/// Mutex protecting mStepListeners
	/// </summary>
	private readonly Lock mStepListenersMutex = new();

	/// <summary>
	/// List of physics step listeners
	/// </summary>
	// using StepListeners = Array<PhysicsStepListener *>;
	private readonly List<PhysicsStepListener> mStepListeners = new();

	/// <summary>
	/// This is the global gravity vector
	/// </summary>
	private Vec3 mGravity = new(0, -9.81f, 0);

	/// <summary>
	/// Previous frame's delta time of one sub step to allow scaling previous frame's constraint impulses
	/// </summary>
	private float mPreviousStepDeltaTime = 0.0f;

	// Port: the steps of the update in progress, reused across updates (see PhysicsUpdateContext); only Update uses it
	private readonly List<PhysicsUpdateContext.Step> mUpdateSteps = new();

	// The lambda that sorts CCD bodies on fraction, as a struct so that QuickSort is compiled for it (see ILess)
	private readonly unsafe struct CCDBodies_Less : ILess<nint>
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public bool Invoke(nint body1, nint body2)
		{
			if (((PhysicsUpdateContext.Step.CCDBody*)body1)->mFractionPlusSlop != ((PhysicsUpdateContext.Step.CCDBody*)body2)->mFractionPlusSlop)
				return ((PhysicsUpdateContext.Step.CCDBody*)body1)->mFractionPlusSlop < ((PhysicsUpdateContext.Step.CCDBody*)body2)->mFractionPlusSlop;

			return ((PhysicsUpdateContext.Step.CCDBody*)body1)->mBodyID1 < ((PhysicsUpdateContext.Step.CCDBody*)body2)->mBodyID1;
		}
	}

	// operator < of BodyID as a comparer (see ILess)
	private readonly struct BodyID_Less : ILess<BodyID>
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public bool Invoke(BodyID lhs, BodyID rhs) => lhs < rhs;
	}
}
