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
	private static readonly Color ColorUpdateBroadPhaseFinalize = Color.GetDistinctColor(1);
	private static readonly Color ColorUpdateBroadPhasePrepare = Color.GetDistinctColor(2);
	private static readonly Color ColorFindCollisions = Color.GetDistinctColor(3);
	private static readonly Color ColorApplyGravity = Color.GetDistinctColor(4);
	private static readonly Color ColorSetupVelocityConstraints = Color.GetDistinctColor(5);
	private static readonly Color ColorBuildIslandsFromConstraints = Color.GetDistinctColor(6);
	private static readonly Color ColorDetermineActiveConstraints = Color.GetDistinctColor(7);
	private static readonly Color ColorFinalizeIslands = Color.GetDistinctColor(8);
	private static readonly Color ColorContactRemovedCallbacks = Color.GetDistinctColor(9);
	private static readonly Color ColorBodySetIslandIndex = Color.GetDistinctColor(10);
	private static readonly Color ColorStartNextStep = Color.GetDistinctColor(11);
	private static readonly Color ColorSolveVelocityConstraints = Color.GetDistinctColor(12);
	private static readonly Color ColorPreIntegrateVelocity = Color.GetDistinctColor(13);
	private static readonly Color ColorIntegrateVelocity = Color.GetDistinctColor(14);
	private static readonly Color ColorPostIntegrateVelocity = Color.GetDistinctColor(15);
	private static readonly Color ColorResolveCCDContacts = Color.GetDistinctColor(16);
	private static readonly Color ColorSolvePositionConstraints = Color.GetDistinctColor(17);
	private static readonly Color ColorFindCCDContacts = Color.GetDistinctColor(18);
	private static readonly Color ColorStepListeners = Color.GetDistinctColor(19);
	private static readonly Color ColorSoftBodyPrepare = Color.GetDistinctColor(20);
	private static readonly Color ColorSoftBodyCollide = Color.GetDistinctColor(21);
	private static readonly Color ColorSoftBodySimulate = Color.GetDistinctColor(22);
	private static readonly Color ColorSoftBodyFinalize = Color.GetDistinctColor(23);

	// #define BROAD_PHASE BroadPhaseBruteForce
	// #define BROAD_PHASE BroadPhaseQuadTree (expanded inline at its use)

	/// <summary>
	/// Constructor / Destructor
	/// </summary>
	public PhysicsSystem()
	{
		_contactManager = new ContactConstraintManager(_physicsSettings);
#if JPH_ENABLE_ASSERTS
		_constraintManager = new ConstraintManager(_bodyManager);
#else
		_constraintManager = new ConstraintManager();
#endif
		_bodyLockInterfaceNoLock = new BodyLockInterfaceNoLock(_bodyManager);
		_bodyLockInterfaceLocking = new BodyLockInterfaceLocking(_bodyManager);
	}

	public void Dispose() =>
		// Remove broadphase
		// delete mBroadPhase;
		(_broadPhase as IDisposable)?.Dispose();

	/// <summary>
	/// The maximum value that can be passed to Init for maxBodies.
	/// </summary>
	public const uint MaxBodiesLimit = BodyID.MaxBodyIndex + 1;

	/// <summary>
	/// The maximum value that can be passed to Init for maxBodyPairs.
	/// Note you should really use a lower value, using this value will cost a lot of memory!
	/// On a 32 bit platform, you'll run out of memory way before you reach this limit.
	/// </summary>
	public static readonly uint MaxBodyPairsLimit = ContactConstraintManager.MaxBodyPairsLimit;

	/// <summary>
	/// The maximum value that can be passed to Init for maxContactConstraints.
	/// Note you should really use a lower value, using this value will cost a lot of memory!
	/// On a 32 bit platform, you'll run out of memory way before you reach this limit.
	/// </summary>
	public static readonly uint MaxContactConstraintsLimit = ContactConstraintManager.MaxContactConstraintsLimit;

	/// <summary>
	/// Initialize the system.
	/// </summary>
	/// <param name="maxBodies">Maximum number of bodies to support.</param>
	/// <param name="numBodyMutexes">Number of body mutexes to use. Should be a power of 2 in the range [1, 64], use 0 to auto detect.</param>
	/// <param name="maxBodyPairs">Maximum amount of body pairs to process (anything else will fall through the world), this number should generally be much higher than the max amount of contact points as there will be lots of bodies close that are not actually touching.</param>
	/// <param name="maxContactConstraints">Maximum amount of contact constraints to process (anything else will fall through the world).</param>
	/// <param name="broadPhaseLayerInterface">Information on the mapping of object layers to broad phase layers. Since this is a virtual interface, the instance needs to stay alive during the lifetime of the PhysicsSystem.</param>
	/// <param name="objectVsBroadPhaseLayerFilter">Filter callback function that is used to determine if an object layer collides with a broad phase layer. Since this is a virtual interface, the instance needs to stay alive during the lifetime of the PhysicsSystem.</param>
	/// <param name="objectLayerPairFilter">Filter callback function that is used to determine if two object layers collide. Since this is a virtual interface, the instance needs to stay alive during the lifetime of the PhysicsSystem.</param>
	public void Init(uint maxBodies, uint numBodyMutexes, uint maxBodyPairs, uint maxContactConstraints, BroadPhaseLayerInterface broadPhaseLayerInterface, ObjectVsBroadPhaseLayerFilter objectVsBroadPhaseLayerFilter, ObjectLayerPairFilter objectLayerPairFilter)
	{
		// Clamp max bodies
		uint max_bodies = (MaxBodiesLimit < maxBodies ? MaxBodiesLimit : maxBodies);
		JPH.Assert(max_bodies == maxBodies, "Cannot support this many bodies!");

		_objectVsBroadPhaseLayerFilter = objectVsBroadPhaseLayerFilter;
		_objectLayerPairFilter = objectLayerPairFilter;
		_defaultBroadPhaseLayerFilters = null;
		_defaultObjectLayerFilters = null;

		// Initialize body manager
		_bodyManager.Init(max_bodies, numBodyMutexes, broadPhaseLayerInterface);

		// Create broadphase
		_broadPhase = new BroadPhaseQuadTree();
		_broadPhase.Init(_bodyManager, broadPhaseLayerInterface);

		// Init contact constraint manager
		_contactManager.Init(maxBodyPairs, maxContactConstraints);

		// Init islands builder
		_islandBuilder.Init(max_bodies);

		// Initialize body interface
		_bodyInterfaceLocking.Init(_bodyLockInterfaceLocking, _bodyManager, _broadPhase);
		_bodyInterfaceNoLock.Init(_bodyLockInterfaceNoLock, _bodyManager, _broadPhase);

		// Initialize narrow phase query
		_narrowPhaseQueryLocking.Init(_bodyLockInterfaceLocking, _broadPhase);
		_narrowPhaseQueryNoLock.Init(_bodyLockInterfaceNoLock, _broadPhase);
	}

	/// <summary>
	/// Listener that is notified whenever a body is activated/deactivated
	/// </summary>
	public void SetBodyActivationListener(BodyActivationListener? listener) => _bodyManager.SetBodyActivationListener(listener);
	public BodyActivationListener? GetBodyActivationListener() => _bodyManager.GetBodyActivationListener();

	/// <summary>
	/// Listener that is notified whenever a contact point between two bodies is added/updated/removed.
	/// You can't change contact listener during PhysicsSystem.Update but it can be changed at any other time.
	/// </summary>
	public void SetContactListener(ContactListener? listener) => _contactManager.SetContactListener(listener);
	public ContactListener? GetContactListener() => _contactManager.GetContactListener();

	/// <summary>
	/// Listener that is notified whenever a contact point between a soft body and another body
	/// </summary>
	public void SetSoftBodyContactListener(SoftBodyContactListener? listener) => _softBodyContactListener = listener;
	public SoftBodyContactListener? GetSoftBodyContactListener() => _softBodyContactListener;

	/// <summary>
	/// Set the function that combines the friction of two bodies and returns it
	/// Default method is the geometric mean: sqrt(friction1 * friction2).
	/// </summary>
	public unsafe void SetCombineFriction(delegate*<Body, in SubShapeID, Body, in SubShapeID, float> combineFriction) => _contactManager.SetCombineFriction(combineFriction);
	public unsafe delegate*<Body, in SubShapeID, Body, in SubShapeID, float> GetCombineFriction() => _contactManager.CombineFriction;

	/// <summary>
	/// Set the function that combines the restitution of two bodies and returns it
	/// Default method is max(restitution1, restitution1)
	/// </summary>
	public unsafe void SetCombineRestitution(delegate*<Body, in SubShapeID, Body, in SubShapeID, float> combineRestitution) => _contactManager.SetCombineRestitution(combineRestitution);
	public unsafe delegate*<Body, in SubShapeID, Body, in SubShapeID, float> GetCombineRestitution() => _contactManager.CombineRestitution;

	/// <summary>
	/// Set/get the shape filter that will be used during simulation. This can be used to exclude shapes within a body from colliding with each other.
	/// E.g. if you have a high detail and a low detail collision model, you can attach them to the same body in a StaticCompoundShape and use the ShapeFilter
	/// to exclude the high detail collision model when simulating and exclude the low detail collision model when casting rays. Note that in this case
	/// you would need to pass the inverse of shapeFilter to the CastRay function. Pass a nullptr to disable the shape filter.
	/// The PhysicsSystem does not own the ShapeFilter, make sure it stays alive during the lifetime of the PhysicsSystem.
	/// </summary>
	public void SetSimShapeFilter(SimShapeFilter? shapeFilter) => _simShapeFilter = shapeFilter;
	public SimShapeFilter? GetSimShapeFilter() => _simShapeFilter;

	/// <summary>
	/// Advanced use only: This function is similar to CollisionDispatch.CollideShapeVsShape but only used to collide bodies during simulation.
	/// body1 The first body to collide.
	/// body2 The second body to collide.
	/// centerOfMassTransform1 The center of mass transform of the first body (note this will not be the actual world space position of the body, it will be made relative to some position so we can drop down to single precision).
	/// centerOfMassTransform2 The center of mass transform of the second body.
	/// collideShapeSettings Settings that control the collision detection. Note that the implementation can freely overwrite the shape settings if needed, the caller provides a temporary that will not be used after the function returns.
	/// collector The collector that will receive the contact points.
	/// shapeFilter The shape filter that can be used to exclude shapes from colliding with each other.
	/// </summary>
	public delegate void SimCollideBodyVsBody(Body body1, Body body2, Mat44 centerOfMassTransform1, Mat44 centerOfMassTransform2, ref CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter);

	/// <summary>
	/// Advanced use only: Set the function that will be used to collide two bodies during simulation.
	/// This function is expected to eventually call CollideShapeCollector.AddHit all contact points between the shapes of body 1 and 2 in their given transforms.
	/// </summary>
	public void SetSimCollideBodyVsBody(SimCollideBodyVsBody bodyVsBody)
	{
		_simCollideBodyVsBody = bodyVsBody;
		_simCollideBodyVsBodyIsDefault = bodyVsBody == DefaultSimCollideBodyVsBody; // Port: see ProcessBodyPair
	}
	public SimCollideBodyVsBody GetSimCollideBodyVsBody() => _simCollideBodyVsBody;

	/// <summary>
	/// Advanced use only: Default function that is used to collide two bodies during simulation.
	/// </summary>
	public static void DefaultSimCollideBodyVsBody(Body body1, Body body2, Mat44 centerOfMassTransform1, Mat44 centerOfMassTransform2, ref CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
	{
		SubShapeIDCreator part1 = new(), part2 = new();

		if (body1.GetEnhancedInternalEdgeRemovalWithBody(body2))
		{
			// Collide with enhanced internal edge removal
			collideShapeSettings.ActiveEdgeMode = ActiveEdgeMode.CollideWithAll;
			InternalEdgeRemovingCollector.CollideShapeVsShape(body1.GetShape(), body2.GetShape(), Vec3.One(), Vec3.One(), centerOfMassTransform1, centerOfMassTransform2, part1, part2, collideShapeSettings, ref collector, shapeFilter
			);
		}
		else
		{
			// Regular collide
			CollisionDispatch.CollideShapeVsShape(body1.GetShape(), body2.GetShape(), Vec3.One(), Vec3.One(), centerOfMassTransform1, centerOfMassTransform2, part1, part2, collideShapeSettings, collector, shapeFilter);
		}
	}

	/// <summary>
	/// Control the main constants of the physics simulation
	/// </summary>
	public void SetPhysicsSettings(in PhysicsSettings settings) { _physicsSettings = settings; _contactManager.SetPhysicsSettings(settings); }
	public ref readonly PhysicsSettings GetPhysicsSettings() => ref _physicsSettings;

	/// <summary>
	/// Access to the body interface. This interface allows to to create / remove bodies and to change their properties.
	/// </summary>
	// public const BodyInterface GetBodyInterface() { return mBodyInterfaceLocking; }
	public BodyInterface GetBodyInterface() => _bodyInterfaceLocking;

	/// <summary>
	/// Version that does not lock the bodies, use with great care!
	/// </summary>
	// public const BodyInterface GetBodyInterfaceNoLock() { return mBodyInterfaceNoLock; }
	public BodyInterface BodyInterfaceNoLock => _bodyInterfaceNoLock;

	/// <summary>
	/// Access to the broadphase interface that allows coarse collision queries
	/// </summary>
	public BroadPhaseQuery GetBroadPhaseQuery() => _broadPhase;

	/// <summary>
	/// Interface that allows fine collision queries against first the broad phase and then the narrow phase.
	/// </summary>
	public NarrowPhaseQuery GetNarrowPhaseQuery() => _narrowPhaseQueryLocking;

	/// <summary>
	/// Version that does not lock the bodies, use with great care!
	/// </summary>
	public NarrowPhaseQuery NarrowPhaseQueryNoLock => _narrowPhaseQueryNoLock;

	/// <summary>
	/// Add constraint to the world
	/// </summary>
	public void AddConstraint(Constraint constraint) => _constraintManager.Add(new Span<Constraint>(ref constraint));

	/// <summary>
	/// Remove constraint from the world
	/// </summary>
	public void RemoveConstraint(Constraint constraint) => _constraintManager.Remove(new Span<Constraint>(ref constraint));

	/// <summary>
	/// Batch add constraints.
	/// </summary>
	public void AddConstraints(Span<Constraint> constraints) => _constraintManager.Add(constraints);

	/// <summary>
	/// Batch remove constraints.
	/// </summary>
	public void RemoveConstraints(Span<Constraint> constraints) => _constraintManager.Remove(constraints);

	/// <summary>
	/// Get a list of all constraints
	/// </summary>
	public Constraints GetConstraints() => _constraintManager.GetConstraints();

	/// <summary>
	/// Optimize the broadphase, needed only if you've added many bodies prior to calling Update() for the first time.
	/// Don't call this every frame as PhysicsSystem::Update spreads out the same work over multiple frames.
	/// If you add many bodies through BodyInterface::AddBodiesPrepare/AddBodiesFinalize and if the bodies in a batch are
	/// in a roughly unoccupied space (e.g. a new level section) then a call to OptimizeBroadPhase is also not needed
	/// as batch adding creates an efficient bounding volume hierarchy.
	/// Don't call this function while bodies are being modified from another thread or use the locking BodyInterface to modify bodies.
	/// </summary>
	public void OptimizeBroadPhase() => _broadPhase.Optimize();

	/// <summary>
	/// Adds a new step listener
	/// </summary>
	public void AddStepListener(PhysicsStepListener listener)
	{
		using var @lock = _stepListenersMutex.EnterScope();

		JPH.Assert(_stepListeners.IndexOf(listener) == -1);
		_stepListeners.Add(listener);
	}

	/// <summary>
	/// Removes a step listener
	/// </summary>
	public void RemoveStepListener(PhysicsStepListener listener)
	{
		using var @lock = _stepListenersMutex.EnterScope();

		int i = _stepListeners.IndexOf(listener);
		JPH.Assert(i != -1);
		_stepListeners[i] = _stepListeners[^1];
		_stepListeners.RemoveAt(_stepListeners.Count - 1);
	}

	/// <summary>
	/// Simulate the system.
	/// The world steps for a total of deltaTime seconds. This is divided in collisionSteps iterations.
	/// Each iteration consists of collision detection followed by an integration step.
	/// This function internally spawns jobs using jobSystem and waits for them to complete, so no jobs will be running when this function returns.
	/// The temp allocator is used, for example, to store the list of bodies that are in contact, how they form islands together
	/// and data to solve the contacts between bodies. At the end of the Update call, all allocated memory will have been freed.
	/// </summary>
	public unsafe PhysicsUpdateError Update(float deltaTime, int collisionSteps, TempAllocator tempAllocator, JobSystem jobSystem)
	{
		JPH.Assert(collisionSteps > 0);
		JPH.Assert(deltaTime >= 0.0f);

		// Sync point for the broadphase. This will allow it to do clean up operations without having any mutexes locked yet.
		_broadPhase.FrameSync();

		// If there are no active bodies (and no step listener to wake them up) or there's no time delta
		uint numActiveRigidBodies = _bodyManager.GetNumActiveBodies(BodyType.RigidBody);
		uint numActiveSoftBodies = _bodyManager.GetNumActiveBodies(BodyType.SoftBody);
		if ((numActiveRigidBodies == 0 && numActiveSoftBodies == 0 && _stepListeners.Count == 0) || deltaTime <= 0.0f)
		{
			_bodyManager.LockAllBodies();

			// Update broadphase
			_broadPhase.LockModifications();
			BroadPhase.UpdateState updateState = _broadPhase.UpdatePrepare();
			_broadPhase.UpdateFinalize(updateState);
			_broadPhase.UnlockModifications();

			// If time has passed, call contact removal callbacks from contacts that existed in the previous update
			if (deltaTime > 0.0f)
				_contactManager.FinalizeContactCacheAndCallContactPointRemovedCallbacks(0, 0);

			_bodyManager.UnlockAllBodies();
			return PhysicsUpdateError.None;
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
		float warmStartImpulseRatio = _previousStepDeltaTime > 0.0f ? (4.0f < stepDeltaTime / _previousStepDeltaTime ? 4.0f : stepDeltaTime / _previousStepDeltaTime) : 0.0f;
		_previousStepDeltaTime = stepDeltaTime;

		// Create the context used for passing information between jobs
		PhysicsUpdateContext context = new(tempAllocator, _updateSteps);
		context.PhysicsSystem = this;
		context.JobSystem = jobSystem;
		context.Barrier = jobSystem.CreateBarrier();
		context.BodyManager = _bodyManager;
		context.IslandBuilder = _islandBuilder;
		context.StepDeltaTime = stepDeltaTime;
		context.WarmStartImpulseRatio = warmStartImpulseRatio;
		context.Steps.Resize(collisionSteps);

		// Allocate space for body pairs
		JPH.Assert(context.BodyPairs == null);
		context.BodyPairs = System.Buffers.ArrayPool<BodyPair>.Shared.Rent((int)_physicsSettings.MaxInFlightBodyPairs);

		// Lock all bodies for write so that we can freely touch them
		_stepListenersMutex.Enter();
		_bodyManager.LockAllBodies();
		_broadPhase.LockModifications();

		// Lock all constraints, this needs to happen before we query the number of constraints below
		_constraintManager.LockAllConstraints();

		// Get max number of concurrent jobs
		int maxConcurrency = context.GetMaxConcurrency();

		// Calculate how many step listener jobs we spawn
		int numStepListenerJobs = _stepListeners.Count == 0 ? 0 : (1 < (maxConcurrency < (int)_stepListeners.Count / _physicsSettings.StepListenersBatchSize / _physicsSettings.StepListenerBatchesPerJob ? maxConcurrency : (int)_stepListeners.Count / _physicsSettings.StepListenersBatchSize / _physicsSettings.StepListenerBatchesPerJob) ? (maxConcurrency < (int)_stepListeners.Count / _physicsSettings.StepListenersBatchSize / _physicsSettings.StepListenerBatchesPerJob ? maxConcurrency : (int)_stepListeners.Count / _physicsSettings.StepListenersBatchSize / _physicsSettings.StepListenerBatchesPerJob) : 1);

		// Number of gravity jobs depends on the amount of active bodies.
		// Launch max 1 job per batch of active bodies
		// Leave 1 thread for update broadphase prepare and 1 for determine active constraints
		int numApplyGravityJobs = (1 < (maxConcurrency - 2 < ((int)numActiveRigidBodies + ApplyGravityBatchSize - 1) / ApplyGravityBatchSize ? maxConcurrency - 2 : ((int)numActiveRigidBodies + ApplyGravityBatchSize - 1) / ApplyGravityBatchSize) ? (maxConcurrency - 2 < ((int)numActiveRigidBodies + ApplyGravityBatchSize - 1) / ApplyGravityBatchSize ? maxConcurrency - 2 : ((int)numActiveRigidBodies + ApplyGravityBatchSize - 1) / ApplyGravityBatchSize) : 1);

		// Number of determine active constraints jobs to run depends on number of constraints.
		// Leave 1 thread for update broadphase prepare and 1 for apply gravity
		int numDetermineActiveConstraintsJobs = (1 < (maxConcurrency - 2 < ((int)_constraintManager.NumConstraints + DetermineActiveConstraintsBatchSize - 1) / DetermineActiveConstraintsBatchSize ? maxConcurrency - 2 : ((int)_constraintManager.NumConstraints + DetermineActiveConstraintsBatchSize - 1) / DetermineActiveConstraintsBatchSize) ? (maxConcurrency - 2 < ((int)_constraintManager.NumConstraints + DetermineActiveConstraintsBatchSize - 1) / DetermineActiveConstraintsBatchSize ? maxConcurrency - 2 : ((int)_constraintManager.NumConstraints + DetermineActiveConstraintsBatchSize - 1) / DetermineActiveConstraintsBatchSize) : 1);

		// Number of setup velocity constraints jobs to run depends on number of constraints.
		int numSetupVelocityConstraintsJobs = (1 < (maxConcurrency < ((int)_constraintManager.NumConstraints + SetupVelocityConstraintsBatchSize - 1) / SetupVelocityConstraintsBatchSize ? maxConcurrency : ((int)_constraintManager.NumConstraints + SetupVelocityConstraintsBatchSize - 1) / SetupVelocityConstraintsBatchSize) ? (maxConcurrency < ((int)_constraintManager.NumConstraints + SetupVelocityConstraintsBatchSize - 1) / SetupVelocityConstraintsBatchSize ? maxConcurrency : ((int)_constraintManager.NumConstraints + SetupVelocityConstraintsBatchSize - 1) / SetupVelocityConstraintsBatchSize) : 1);

		// Number of find collisions jobs to run depends on number of active bodies.
		// Note that when we have more than 1 thread, we always spawn at least 2 find collisions jobs so that the first job can wait for build islands from constraints
		// (which may activate additional bodies that need to be processed) while the second job can start processing collision work.
		int numFindCollisionsJobs = ((maxConcurrency == 1 ? 1 : 2) < (maxConcurrency < ((int)numActiveRigidBodies + ActiveBodiesBatchSize - 1) / ActiveBodiesBatchSize ? maxConcurrency : ((int)numActiveRigidBodies + ActiveBodiesBatchSize - 1) / ActiveBodiesBatchSize) ? (maxConcurrency < ((int)numActiveRigidBodies + ActiveBodiesBatchSize - 1) / ActiveBodiesBatchSize ? maxConcurrency : ((int)numActiveRigidBodies + ActiveBodiesBatchSize - 1) / ActiveBodiesBatchSize) : (maxConcurrency == 1 ? 1 : 2));

		// Number of integrate velocity jobs depends on number of active bodies.
		int numIntegrateVelocityJobs = (1 < (maxConcurrency < ((int)numActiveRigidBodies + IntegrateVelocityBatchSize - 1) / IntegrateVelocityBatchSize ? maxConcurrency : ((int)numActiveRigidBodies + IntegrateVelocityBatchSize - 1) / IntegrateVelocityBatchSize) ? (maxConcurrency < ((int)numActiveRigidBodies + IntegrateVelocityBatchSize - 1) / IntegrateVelocityBatchSize ? maxConcurrency : ((int)numActiveRigidBodies + IntegrateVelocityBatchSize - 1) / IntegrateVelocityBatchSize) : 1);

		{
			// Iterate over collision steps
			for (int stepIdx = 0; stepIdx < collisionSteps; ++stepIdx)
			{
				bool isFirstStep = stepIdx == 0;
				bool isLastStep = stepIdx == collisionSteps - 1;

				// The source lambdas capture step by reference. A ref local cannot be captured, so every lambda below binds step again from stepIndex (Steps is not resized after this point)
				int stepIndex = stepIdx;
				ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.Steps)[stepIdx];
				step.Context = context;
				step.IsFirst = isFirstStep;
				step.IsLast = isLastStep;

				// Create job to do broadphase finalization
				// This job must finish before integrating velocities. Until then the positions will not be updated neither will bodies be added / removed.
				step.UpdateBroadphaseFinalize = jobSystem.CreateJob("UpdateBroadPhaseFinalize", ColorUpdateBroadPhaseFinalize, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.Steps)[stepIndex];
						// Validate that all find collision jobs have stopped
						JPH.Assert(Volatile.Read(ref step.ActiveFindCollisionJobs) == 0);

						// Finalize the broadphase update
						context.PhysicsSystem._broadPhase.UpdateFinalize(step.BroadPhaseUpdateState);

						// Signal that it is done
						step.PreIntegrateVelocity.RemoveDependency();
					}, (uint)(numFindCollisionsJobs + 2)); // depends on: find collisions, broadphase prepare update, finish building jobs

				// The immediate jobs below are only immediate for the first step, the all finished job will kick them for the next step
				int previousStepDependencyCount = isFirstStep ? 0 : 1;

				// Start job immediately: Start the prepare broadphase
				// Must be done under body lock protection since the order is body locks then broadphase mutex
				// If this is turned around the RemoveBody call will hang since it locks in that order
				step.BroadPhasePrepare = jobSystem.CreateJob("UpdateBroadPhasePrepare", ColorUpdateBroadPhasePrepare, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.Steps)[stepIndex];
						// Prepare the broadphase update
						step.BroadPhaseUpdateState = context.PhysicsSystem._broadPhase.UpdatePrepare();

						// Now the finalize can run (if other dependencies are met too)
						step.UpdateBroadphaseFinalize.RemoveDependency();
					}, (uint)previousStepDependencyCount);

				// This job will find all collisions
				step.BodyPairQueues.resize(maxConcurrency);
				step.MaxBodyPairsPerQueue = (uint)(_physicsSettings.MaxInFlightBodyPairs / maxConcurrency);
				Volatile.Write(ref step.ActiveFindCollisionJobs, ~(uint)0 >> (4 * 8 - numFindCollisionsJobs));
				step.FindCollisions.resize(numFindCollisionsJobs);
				for (int i = 0; i < numFindCollisionsJobs; ++i)
				{
					// Build islands from constraints may activate additional bodies, so the first job will wait for this to finish in order to not miss any active bodies
					int numDepBuildIslandsFromConstraints = i == 0 ? 1 : 0;
					int iValue = i; // The source lambda captures i by value
					step.FindCollisions[i] = jobSystem.CreateJob("FindCollisions", ColorFindCollisions, () =>
						{
							ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.Steps)[stepIndex];
							step.Context.PhysicsSystem.JobFindCollisions(ref step, iValue);
						}, (uint)(numApplyGravityJobs + numDetermineActiveConstraintsJobs + 1 + numDepBuildIslandsFromConstraints)); // depends on: apply gravity, determine active constraints, finish building jobs, build islands from constraints
				}

				if (isFirstStep)
				{
				#if JPH_ENABLE_ASSERTS
					// Don't allow write operations to the active bodies list
					_bodyManager.SetActiveBodiesLocked(true);
				#endif

					// Store the number of active bodies at the start of the step
					step.NumActiveBodiesAtStepStart = _bodyManager.GetNumActiveBodies(BodyType.RigidBody);

					// Allocate memory for storing the active constraints
					JPH.Assert(context.ActiveConstraints == null);
					context.ActiveConstraints = System.Buffers.ArrayPool<Constraint>.Shared.Rent((int)_constraintManager.NumConstraints);

					// Prepare contact buffer
					_contactManager.PrepareConstraintBuffer(context);

					// Setup island builder
					_islandBuilder.PrepareContactConstraints(_contactManager.MaxConstraints, context.TempAllocator);
				}

				// This job applies gravity to all active bodies
				step.ApplyGravity.resize(numApplyGravityJobs);
				jobSystem.CreateJobs("ApplyGravity", ColorApplyGravity, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.Steps)[stepIndex];
						context.PhysicsSystem.JobApplyGravity(context, ref step);

						JobHandle.RemoveDependencies(ref step.FindCollisions);
					},
					step.ApplyGravity.AsSpan(),
					(uint)(numStepListenerJobs > 0 ? numStepListenerJobs : previousStepDependencyCount)); // depends on: step listeners (or previous step if no step listeners)

				// This job will setup velocity constraints for non-collision constraints
				step.SetupVelocityConstraints.resize(numSetupVelocityConstraintsJobs);
				jobSystem.CreateJobs("SetupVelocityConstraints", ColorSetupVelocityConstraints, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.Steps)[stepIndex];
						context.PhysicsSystem.JobSetupVelocityConstraints(context.StepDeltaTime, ref step);

						JobHandle.RemoveDependencies(ref step.SolveVelocityConstraints);
					},
					step.SetupVelocityConstraints.AsSpan(),
					(uint)(numDetermineActiveConstraintsJobs + 1)); // depends on: determine active constraints, finish building jobs

				// This job will build islands from constraints
				step.BuildIslandsFromConstraints = jobSystem.CreateJob("BuildIslandsFromConstraints", ColorBuildIslandsFromConstraints, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.Steps)[stepIndex];
						context.PhysicsSystem.JobBuildIslandsFromConstraints(context, ref step);

						step.FindCollisions[0].RemoveDependency(); // The first collisions job cannot start running until we've finished building islands and activated all bodies
						step.FinalizeIslands.RemoveDependency();
					}, (uint)(numDetermineActiveConstraintsJobs + 1)); // depends on: determine active constraints, finish building jobs

				// This job determines active constraints
				step.DetermineActiveConstraints.resize(numDetermineActiveConstraintsJobs);
				jobSystem.CreateJobs("DetermineActiveConstraints", ColorDetermineActiveConstraints, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.Steps)[stepIndex];
						context.PhysicsSystem.JobDetermineActiveConstraints(ref step);

						step.BuildIslandsFromConstraints.RemoveDependency();

						// Kick these jobs last as they will use up all CPU cores leaving no space for the previous job, we prefer setup velocity constraints to finish first so we kick it first
						JobHandle.RemoveDependencies(ref step.SetupVelocityConstraints);
						JobHandle.RemoveDependencies(ref step.FindCollisions);
					},
					step.DetermineActiveConstraints.AsSpan(),
					(uint)(numStepListenerJobs > 0 ? numStepListenerJobs : previousStepDependencyCount)); // depends on: step listeners (or previous step if no step listeners)

				// This job calls the step listeners
				step.StepListeners.resize(numStepListenerJobs);
				jobSystem.CreateJobs("StepListeners", ColorStepListeners, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.Steps)[stepIndex];
						// Call the step listeners
						context.PhysicsSystem.JobStepListeners(ref step);

						// Kick apply gravity and determine active constraint jobs
						JobHandle.RemoveDependencies(ref step.ApplyGravity);
						JobHandle.RemoveDependencies(ref step.DetermineActiveConstraints);
					},
					step.StepListeners.AsSpan(),
					(uint)previousStepDependencyCount);

				// Unblock the previous step
				if (!isFirstStep)
					context.Steps[stepIdx - 1].StartNextStep.RemoveDependency();

				// This job will finalize the simulation islands
				step.FinalizeIslands = jobSystem.CreateJob("FinalizeIslands", ColorFinalizeIslands, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.Steps)[stepIndex];
						// Validate that all find collision jobs have stopped
						JPH.Assert(Volatile.Read(ref step.ActiveFindCollisionJobs) == 0);

						context.PhysicsSystem.JobFinalizeIslands(context);

						JobHandle.RemoveDependencies(ref step.SolveVelocityConstraints);
						step.BodySetIslandIndex.RemoveDependency();
					}, (uint)(numFindCollisionsJobs + 2)); // depends on: find collisions, build islands from constraints, finish building jobs

				// Unblock previous job
				// Note: technically we could release find collisions here but we don't want to because that could make them run before 'setup velocity constraints' which means that job won't have a thread left
				step.BuildIslandsFromConstraints.RemoveDependency();

				// This job will call the contact removed callbacks
				step.ContactRemovedCallbacks = jobSystem.CreateJob("ContactRemovedCallbacks", ColorContactRemovedCallbacks, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.Steps)[stepIndex];
						context.PhysicsSystem.JobContactRemovedCallbacks(step);

						if (step.StartNextStep != null && step.StartNextStep.IsValid)
							step.StartNextStep.RemoveDependency();
					}, 1); // depends on the find ccd contacts

				// This job will set the island index on each body (only used for debug drawing purposes)
				// It will also delete any bodies that have been destroyed in the last frame
				step.BodySetIslandIndex = jobSystem.CreateJob("BodySetIslandIndex", ColorBodySetIslandIndex, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.Steps)[stepIndex];
						context.PhysicsSystem.JobBodySetIslandIndex();

						JobHandle.RemoveDependencies(ref step.SolvePositionConstraints);
					}, 2); // depends on: finalize islands, finish building jobs

				// Job to start the next collision step
				if (!isLastStep)
				{
					int nextStepIndex = stepIdx + 1; // The lambda below binds nextStep again from this index, as it cannot capture a ref local
					step.StartNextStep = jobSystem.CreateJob("StartNextStep", ColorStartNextStep, () =>
						{
							ref PhysicsUpdateContext.Step nextStep = ref CollectionsMarshal.AsSpan(context.Steps)[nextStepIndex];
						#if DEBUG
							// Validate that the cached bounds are correct
							_bodyManager.ValidateActiveBodyBounds();
						#endif // JPH_DEBUG


							// Store the number of active bodies at the start of the step
							nextStep.NumActiveBodiesAtStepStart = _bodyManager.GetNumActiveBodies(BodyType.RigidBody);

							// Clear the large island splitter
							TempAllocator temp_allocator = nextStep.Context.TempAllocator;
							_largeIslandSplitter.Reset(temp_allocator);

							// Clear the island builder
							_islandBuilder.ResetIslands(temp_allocator);

							// Setup island builder
							_islandBuilder.PrepareContactConstraints(_contactManager.MaxConstraints, temp_allocator);

							// Restart the contact manager
							_contactManager.RecycleConstraintBuffer();

							// Kick the jobs of the next step (in the same order as the first step)
							nextStep.BroadPhasePrepare.RemoveDependency();
							if (nextStep.StepListeners.Count == 0)
							{
								// Kick the gravity and active constraints jobs immediately
								JobHandle.RemoveDependencies(ref nextStep.ApplyGravity);
								JobHandle.RemoveDependencies(ref nextStep.DetermineActiveConstraints);
							}
							else
							{
								// Kick the step listeners job first
								JobHandle.RemoveDependencies(ref nextStep.StepListeners);
							}
						}, 3); // depends on: update soft bodies, contact removed callbacks, finish building the previous step
				}

				// This job will solve the velocity constraints
				step.SolveVelocityConstraints.resize(maxConcurrency);
				jobSystem.CreateJobs("SolveVelocityConstraints", ColorSolveVelocityConstraints, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.Steps)[stepIndex];
						context.PhysicsSystem.JobSolveVelocityConstraints(context, ref step);

						step.PreIntegrateVelocity.RemoveDependency();
					},
					step.SolveVelocityConstraints.AsSpan(),
					(uint)(numSetupVelocityConstraintsJobs + 2)); // depends on: finalize islands, setup velocity constraints, finish building jobs.

				// We prefer setup velocity constraints to finish first so we kick it first
				JobHandle.RemoveDependencies(ref step.SetupVelocityConstraints);
				JobHandle.RemoveDependencies(ref step.FindCollisions);

				// Finalize islands is a dependency on find collisions so it can go last
				step.FinalizeIslands.RemoveDependency();

				// This job will prepare the position update of all active bodies
				step.PreIntegrateVelocity = jobSystem.CreateJob("PreIntegrateVelocity", ColorPreIntegrateVelocity, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.Steps)[stepIndex];
						context.PhysicsSystem.JobPreIntegrateVelocity(context, ref step);

						JobHandle.RemoveDependencies(ref step.IntegrateVelocity);
					}, (uint)(2 + maxConcurrency)); // depends on: broadphase update finalize, solve velocity constraints, finish building jobs.

				// Unblock previous jobs
				step.UpdateBroadphaseFinalize.RemoveDependency();
				JobHandle.RemoveDependencies(ref step.SolveVelocityConstraints);

				// This job will update the positions of all active bodies
				step.IntegrateVelocity.resize(numIntegrateVelocityJobs);
				jobSystem.CreateJobs("IntegrateVelocity", ColorIntegrateVelocity, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.Steps)[stepIndex];
						context.PhysicsSystem.JobIntegrateVelocity(context, ref step);

						step.PostIntegrateVelocity.RemoveDependency();
					},
					step.IntegrateVelocity.AsSpan(),
					2); // depends on: pre integrate velocity, finish building jobs.

				// Unblock previous job
				step.PreIntegrateVelocity.RemoveDependency();

				// This job will finish the position update of all active bodies
				step.PostIntegrateVelocity = jobSystem.CreateJob("PostIntegrateVelocity", ColorPostIntegrateVelocity, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.Steps)[stepIndex];
						context.PhysicsSystem.JobPostIntegrateVelocity(context, ref step);

						step.ResolveCCDContacts.RemoveDependency();
					}, (uint)(numIntegrateVelocityJobs + 1)); // depends on: integrate velocity, finish building jobs

				// Unblock previous jobs
				JobHandle.RemoveDependencies(ref step.IntegrateVelocity);

				// This job will update the positions and velocities for all bodies that need continuous collision detection
				step.ResolveCCDContacts = jobSystem.CreateJob("ResolveCCDContacts", ColorResolveCCDContacts, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.Steps)[stepIndex];
						context.PhysicsSystem.JobResolveCCDContacts(context, ref step);

						JobHandle.RemoveDependencies(ref step.SolvePositionConstraints);
					}, 2); // depends on: integrate velocities, detect ccd contacts (added dynamically), finish building jobs.

				// Unblock previous job
				step.PostIntegrateVelocity.RemoveDependency();

				// Fixes up drift in positions and updates the broadphase with new body positions
				step.SolvePositionConstraints.resize(maxConcurrency);
				jobSystem.CreateJobs("SolvePositionConstraints", ColorSolvePositionConstraints, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.Steps)[stepIndex];
						context.PhysicsSystem.JobSolvePositionConstraints(context, ref step);

						// Kick the next step
						if (step.SoftBodyPrepare != null && step.SoftBodyPrepare.IsValid)
							step.SoftBodyPrepare.RemoveDependency();
					},
					step.SolvePositionConstraints.AsSpan(),
					3); // depends on: resolve ccd contacts, body set island index, finish building jobs.

				// Unblock previous jobs.
				step.ResolveCCDContacts.RemoveDependency();
				step.BodySetIslandIndex.RemoveDependency();

				// The soft body prepare job will create other jobs if needed
				step.SoftBodyPrepare = jobSystem.CreateJob("SoftBodyPrepare", ColorSoftBodyPrepare, () =>
					{
						ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(context.Steps)[stepIndex];
						context.PhysicsSystem.JobSoftBodyPrepare(context, ref step);
					}, (uint)maxConcurrency); // depends on: solve position constraints.

				// Unblock previous jobs
				JobHandle.RemoveDependencies(ref step.SolvePositionConstraints);
			}
		}

		// Build the list of jobs to wait for
		JobSystem.Barrier barrier = context.Barrier;
		{
			// Port: the source's StaticArray<JobHandle, cMaxPhysicsJobs> leaves its storage uninitialised. JobHandle is a class, so the 16 KB local would be zeroed on every
			// call for the GC; a pool-backed list holds the few handles that are used and returns the array cleared, see LocalList
			using var handles = new LocalList<JobHandle>();
			foreach (ref readonly PhysicsUpdateContext.Step step in CollectionsMarshal.AsSpan(context.Steps))
			{
				if (step.BroadPhasePrepare != null && step.BroadPhasePrepare.IsValid)
					handles.Add(step.BroadPhasePrepare);
				foreach (JobHandle h in step.StepListeners)
					handles.Add(h);
				foreach (JobHandle h in step.DetermineActiveConstraints)
					handles.Add(h);
				foreach (JobHandle h in step.ApplyGravity)
					handles.Add(h);
				foreach (JobHandle h in step.FindCollisions)
					handles.Add(h);
				if (step.UpdateBroadphaseFinalize != null && step.UpdateBroadphaseFinalize.IsValid)
					handles.Add(step.UpdateBroadphaseFinalize);
				foreach (JobHandle h in step.SetupVelocityConstraints)
					handles.Add(h);
				handles.Add(step.BuildIslandsFromConstraints);
				handles.Add(step.FinalizeIslands);
				handles.Add(step.BodySetIslandIndex);
				foreach (JobHandle h in step.SolveVelocityConstraints)
					handles.Add(h);
				handles.Add(step.PreIntegrateVelocity);
				foreach (JobHandle h in step.IntegrateVelocity)
					handles.Add(h);
				handles.Add(step.PostIntegrateVelocity);
				handles.Add(step.ResolveCCDContacts);
				foreach (JobHandle h in step.SolvePositionConstraints)
					handles.Add(h);
				handles.Add(step.ContactRemovedCallbacks);
				if (step.SoftBodyPrepare != null && step.SoftBodyPrepare.IsValid)
					handles.Add(step.SoftBodyPrepare);
				if (step.StartNextStep != null && step.StartNextStep.IsValid)
					handles.Add(step.StartNextStep);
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
		_bodyManager.ValidateActiveBodyBounds();
#endif // JPH_DEBUG


		// Clear the large island splitter
		_largeIslandSplitter.Reset(tempAllocator);

		// Clear the island builder
		_islandBuilder.ResetIslands(tempAllocator);

		// Clear the contact manager
		_contactManager.FinishConstraintBuffer();

		// Free active constraints
		System.Buffers.ArrayPool<Constraint>.Shared.Return(context.ActiveConstraints);
		context.ActiveConstraints = null;

		// Free body pairs
		System.Buffers.ArrayPool<BodyPair>.Shared.Return(context.BodyPairs);
		context.BodyPairs = null;

		// Port: release the steps (and the references they hold) where the source frees the context's step array
		context.Steps.Clear();

		// Unlock the broadphase
		_broadPhase.UnlockModifications();

		// Unlock all constraints
		_constraintManager.UnlockAllConstraints();

#if JPH_ENABLE_ASSERTS
		// Allow write operations to the active bodies list
		_bodyManager.SetActiveBodiesLocked(false);
#endif

		// Unlock all bodies
		_bodyManager.UnlockAllBodies();

		// Unlock step listeners
		_stepListenersMutex.Exit();

		// Return any errors
		PhysicsUpdateError errors = (PhysicsUpdateError)Volatile.Read(ref context.Errors);
		JPH.Assert(errors == PhysicsUpdateError.None, "An error occurred during the physics update, see EPhysicsUpdateError for more information");
		return errors;
	}

	/// <summary>
	/// Saving state for replay
	/// </summary>
	public void SaveState(StateRecorder stream, StateRecorderState state = StateRecorderState.All, StateRecorderFilter? filter = null)
	{
		stream.Write(state);

		if (((byte)state & (byte)StateRecorderState.Global) != 0)
		{
			stream.Write(_previousStepDeltaTime);
			stream.Write(_gravity);
		}

		if (((byte)state & (byte)StateRecorderState.Bodies) != 0)
			_bodyManager.SaveState(stream, filter);

		if (((byte)state & (byte)StateRecorderState.Contacts) != 0)
			_contactManager.SaveState(stream, filter);

		if (((byte)state & (byte)StateRecorderState.Constraints) != 0)
			_constraintManager.SaveState(stream, filter);
	}

	/// <summary>
	/// Restoring state for replay. Returns false if failed.
	/// </summary>
	public bool RestoreState(StateRecorder stream, StateRecorderFilter? filter = null)
	{
		StateRecorderState state = StateRecorderState.All; // Set this value for validation. If a partial state is saved, validation will not work anyway.
		stream.Read(ref state);

		if (((byte)state & (byte)StateRecorderState.Global) != 0)
		{
			stream.Read(ref _previousStepDeltaTime);
			stream.Read(ref _gravity);
		}

		if (((byte)state & (byte)StateRecorderState.Bodies) != 0)
		{
			if (!_bodyManager.RestoreState(stream))
				return false;

			// Update bounding boxes for all bodies in the broadphase
			if (stream.IsLastPart)
			{
				List<BodyID> bodies = new();
				foreach (Body? b in _bodyManager.Bodies)
					if (BodyManager.IsValidBodyPointer(b) && b.IsInBroadPhase())
						bodies.Add(b.ID);
				if (bodies.Count != 0)
					_broadPhase.NotifyBodiesAABBChanged(CollectionsMarshal.AsSpan(bodies));
			}
		}

		if (((byte)state & (byte)StateRecorderState.Contacts) != 0)
		{
			if (!_contactManager.RestoreState(stream, filter))
				return false;
		}

		if (((byte)state & (byte)StateRecorderState.Constraints) != 0)
		{
			if (!_constraintManager.RestoreState(stream))
				return false;
		}

		return true;
	}

	/// <summary>
	/// Saving state of a single body.
	/// </summary>
	public void SaveBodyState(Body body, StateRecorder stream) => _bodyManager.SaveBodyState(body, stream);

	/// <summary>
	/// Restoring state of a single body.
	/// </summary>
	public void RestoreBodyState(Body body, StateRecorder stream)
	{
		_bodyManager.RestoreBodyState(body, stream);

		BodyID id = body.ID;
		_broadPhase.NotifyBodiesAABBChanged(new Span<BodyID>(ref id));
	}

#if JPH_DEBUG_RENDERER
	// Drawing properties
	/// <summary>
	/// Draw debug info for objects that perform continuous collision detection through the linear cast motion quality
	/// </summary>
	public static bool DrawMotionQualityLinearCast = false;

	/// <summary>
	/// Draw the state of the bodies (debugging purposes)
	/// </summary>
	public void DrawBodies(in BodyManager.DrawSettings settings, DebugRenderer renderer, BodyDrawFilter? bodyFilter = null) { _bodyManager.Draw(settings, _physicsSettings, renderer, bodyFilter); }

	/// <summary>
	/// Draw the constraints only (debugging purposes)
	/// </summary>
	public void DrawConstraints(DebugRenderer renderer) { _constraintManager.DrawConstraints(renderer); }

	/// <summary>
	/// Draw the constraint limits only (debugging purposes)
	/// </summary>
	public void DrawConstraintLimits(DebugRenderer renderer) { _constraintManager.DrawConstraintLimits(renderer); }

	/// <summary>
	/// Draw the constraint reference frames only (debugging purposes)
	/// </summary>
	public void DrawConstraintReferenceFrame(DebugRenderer renderer) { _constraintManager.DrawConstraintReferenceFrame(renderer); }
#endif // JPH_DEBUG_RENDERER

	/// <summary>
	/// Set gravity value
	/// </summary>
	public void SetGravity(Vec3 gravity) => _gravity = gravity;
	public Vec3 Gravity => _gravity;

	/// <summary>
	/// Returns a locking interface that won't actually lock the body. Use with great care!
	/// </summary>
	public BodyLockInterfaceNoLock GetBodyLockInterfaceNoLock() => _bodyLockInterfaceNoLock;

	/// <summary>
	/// Returns a locking interface that locks the body so other threads cannot modify it.
	/// </summary>
	public BodyLockInterfaceLocking BodyLockInterface => _bodyLockInterfaceLocking;

	/// <summary>
	/// Return the BroadPhaseLayerInterface that this class has been initialized with
	/// </summary>
	public BroadPhaseLayerInterface GetBroadPhaseLayerInterface() => _bodyManager.GetBroadPhaseLayerInterface();

	/// <summary>
	/// Broadphase layer filter that decides if two objects can collide, this was passed to the Init function.
	/// </summary>
	public ObjectVsBroadPhaseLayerFilter GetObjectVsBroadPhaseLayerFilter() => _objectVsBroadPhaseLayerFilter;

	/// <summary>
	/// Object layer filter that decides if two objects can collide, this was passed to the Init function.
	/// </summary>
	public ObjectLayerPairFilter GetObjectLayerPairFilter() => _objectLayerPairFilter;

	/// <summary>
	/// Get an broadphase layer filter that uses the default pair filter and a specified object layer to determine if broadphase layers collide
	/// </summary>
	/// Port: the source returns the filter by value; the filters are immutable, so one per layer is kept and returned again
	public DefaultBroadPhaseLayerFilter GetDefaultBroadPhaseLayerFilter(ObjectLayer layer) => DefaultFilterFor(ref _defaultBroadPhaseLayerFilters, layer, static (system, l) => new DefaultBroadPhaseLayerFilter(system._objectVsBroadPhaseLayerFilter, l));

	/// <summary>
	/// Get an object layer filter that uses the default pair filter and a specified layer to determine if layers collide
	/// </summary>
	/// Port: kept per layer, as GetDefaultBroadPhaseLayerFilter
	public DefaultObjectLayerFilter GetDefaultLayerFilter(ObjectLayer layer) => DefaultFilterFor(ref _defaultObjectLayerFilters, layer, static (system, l) => new DefaultObjectLayerFilter(system._objectLayerPairFilter, l));

	// Port: the cache of the default filters, indexed by layer. It grows to the highest layer asked for; threads that race to grow it build
	// equal filters, so whichever array is published last is as good as any. Init clears it, as it replaces the pair filters.
	private T DefaultFilterFor<T>(ref T?[]? cache, ObjectLayer layer, Func<PhysicsSystem, ObjectLayer, T> create) where T : class
	{
		T?[]? filters = Volatile.Read(ref cache);
		if (filters != null && layer < filters.Length && filters[layer] is T filter)
			return filter;
		T?[] grown = new T?[Math.Max(layer + 1, filters?.Length ?? 0)];
		filters?.CopyTo(grown, 0);
		T created = create(this, layer);
		grown[layer] = created;
		Volatile.Write(ref cache, grown);
		return created;
	}

	private DefaultBroadPhaseLayerFilter?[]? _defaultBroadPhaseLayerFilters;
	private DefaultObjectLayerFilter?[]? _defaultObjectLayerFilters;

	/// <summary>
	/// Gets the current amount of bodies that are in the body manager
	/// </summary>
	public uint GetNumBodies() => _bodyManager.GetNumBodies();

	/// <summary>
	/// Gets the current amount of active bodies that are in the body manager
	/// </summary>
	public uint GetNumActiveBodies(BodyType type) => _bodyManager.GetNumActiveBodies(type);

	/// <summary>
	/// Get the maximum amount of bodies that this physics system supports
	/// </summary>
	public uint GetMaxBodies() => _bodyManager.GetMaxBodies();

	/// <summary>
	/// Helper struct that counts the number of bodies of each type
	/// </summary>

	/// <summary>
	/// Get stats about the bodies in the body manager (slow, iterates through all bodies)
	/// </summary>
	public BodyManager.BodyStats GetBodyStats() => _bodyManager.GetBodyStats();

	/// <summary>
	/// Get copy of the list of all bodies under protection of a lock.
	/// </summary>
	/// <param name="bodyIDs">On return, this will contain the list of BodyIDs</param>
	public void GetBodies(ref BodyIDVector bodyIDs) => _bodyManager.GetBodyIDs(ref bodyIDs);

	/// <summary>
	/// Get copy of the list of active bodies under protection of a lock.
	/// </summary>
	/// <param name="type">The type of bodies to get</param>
	/// <param name="bodyIDs">On return, this will contain the list of BodyIDs</param>
	public void GetActiveBodies(BodyType type, ref BodyIDVector bodyIDs) => _bodyManager.GetActiveBodies(type, ref bodyIDs);

	/// <summary>
	/// Get the list of active bodies, use GetNumActiveBodies() to find out how long the list is.
	/// Note: Not thread safe. The active bodies list can change at any moment when other threads are doing work. Use GetActiveBodies() if you need a thread safe version.
	/// </summary>
	public BodyID[] GetActiveBodiesUnsafe(BodyType type) => _bodyManager.GetActiveBodiesUnsafe(type);

	/// <summary>
	/// Check if 2 bodies were in contact during the last simulation step. Since contacts are only detected between active bodies, so at least one of the bodies must be active in order for this function to work.
	/// It queries the state at the time of the last PhysicsSystem::Update and will return true if the bodies were in contact, even if one of the bodies was moved / removed afterwards.
	/// This function can be called from any thread when the PhysicsSystem::Update is not running. During PhysicsSystem::Update this function is only valid during contact callbacks:
	/// - During the ContactListener.OnContactAdded callback this function can be used to determine if a different contact pair between the bodies was active in the previous simulation step (function returns true) or if this is the first step that the bodies are touching (function returns false).
	/// - During the ContactListener.OnContactRemoved callback this function can be used to determine if this is the last contact pair between the bodies (function returns false) or if there are other contacts still present (function returns true).
	/// </summary>
	public bool WereBodiesInContact(in BodyID body1ID, in BodyID body2ID) => _contactManager.WereBodiesInContact(body1ID, body2ID);

	/// <summary>
	/// Get the bounding box of all bodies in the physics system.
	/// Deprecated: Use GetBroadPhaseQuery().GetBounds() instead.
	/// </summary>
	public AABox GetBounds() => _broadPhase.GetBounds();




	// Not in the source: the source holds a pointer to a Step. A Step is a struct kind that lives in PhysicsUpdateContext.Steps and cannot be held by a lambda or a class, so those hold the context and this index and bind the Step again with CollectionsMarshal.AsSpan(context.Steps)[index]
	private static int GetStepIndex(PhysicsUpdateContext context, ref PhysicsUpdateContext.Step step)
	{
		int index = (int)(Unsafe.ByteOffset(ref MemoryMarshal.GetReference(CollectionsMarshal.AsSpan(context.Steps)), ref step) / Unsafe.SizeOf<PhysicsUpdateContext.Step>());
		JPH.Assert(index >= 0 && index < context.Steps.Count);
		return index;
	}

	// Various job entry points
	private void JobStepListeners(ref PhysicsUpdateContext.Step step)
	{
#if JPH_ENABLE_ASSERTS
		// Read positions (broadphase updates concurrently so we can't write), read/write velocities
		using var grant = new BodyAccess.Grant(BodyAccess.Access.ReadWrite, BodyAccess.Access.Read);

		// Can activate bodies only (we cache the amount of active bodies at the beginning of the step in NumActiveBodiesAtStepStart so we cannot deactivate here)
		using var grantActive = new BodyManager.GrantActiveBodiesAccess(true, false);
#endif

		PhysicsStepListenerContext context = new();
		context.DeltaTime = step.Context.StepDeltaTime;
		context.IsFirstStep = step.IsFirst;
		context.IsLastStep = step.IsLast;
		context.PhysicsSystem = this;

		uint batchSize = (uint)_physicsSettings.StepListenersBatchSize;
		for (;;)
		{
			// Get the start of a new batch
			uint batch = Interlocked.Add(ref step.StepListenerReadIdx, batchSize) - batchSize;
			if (batch >= (uint)_stepListeners.Count)
				break;

			// Call the listeners
			for (uint i = batch, iEnd = (batch + batchSize < (uint)_stepListeners.Count ? batch + batchSize : (uint)_stepListeners.Count); i < iEnd; ++i)
				_stepListeners[(int)i].OnStep(context);
		}
	}

	private void JobDetermineActiveConstraints(ref PhysicsUpdateContext.Step step)
	{
#if JPH_ENABLE_ASSERTS
		// No body access
		using var grant = new BodyAccess.Grant(BodyAccess.Access.None, BodyAccess.Access.None);
#endif

		uint numConstraints = _constraintManager.NumConstraints;
		uint numActiveConstraints;
		Constraint[] activeConstraints = System.Buffers.ArrayPool<Constraint>.Shared.Rent(DetermineActiveConstraintsBatchSize);
		try
		{
			for (;;)
			{
				// Atomically fetch a batch of constraints
				uint constraintIdx = Interlocked.Add(ref step.DetermineActiveConstraintReadIdx, DetermineActiveConstraintsBatchSize) - DetermineActiveConstraintsBatchSize;
				if (constraintIdx >= numConstraints)
					break;

				// Calculate the end of the batch
				uint constraintIdxEnd = (constraintIdx + DetermineActiveConstraintsBatchSize < numConstraints ? constraintIdx + DetermineActiveConstraintsBatchSize : numConstraints);

				// Store the active constraints at the start of the step (bodies get activated during the step which in turn may activate constraints leading to an inconsistent shapshot)
				_constraintManager.GetActiveConstraints(constraintIdx, constraintIdxEnd, activeConstraints, out numActiveConstraints);

				// Copy the block of active constraints to the global list of active constraints
				if (numActiveConstraints > 0)
				{
					uint activeConstraintIdx = Interlocked.Add(ref step.NumActiveConstraints, numActiveConstraints) - numActiveConstraints;
					new Span<Constraint>(activeConstraints, 0, (int)numActiveConstraints).CopyTo(new Span<Constraint>(step.Context.ActiveConstraints, (int)activeConstraintIdx, (int)numActiveConstraints));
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
		using var grant = new BodyAccess.Grant(BodyAccess.Access.ReadWrite, BodyAccess.Access.Read);
#endif

		// Get list of active bodies that we had at the start of the physics update.
		// Any body that is activated as part of the simulation step does not receive gravity this frame.
		// Note that bodies may be activated during this job but not deactivated, this means that only elements
		// will be added to the array. Since the array is made to not reallocate, this is a safe operation.
		BodyID[] activeBodies = _bodyManager.GetActiveBodiesUnsafe(BodyType.RigidBody);
		uint numActiveBodiesAtStepStart = step.NumActiveBodiesAtStepStart;

		// Fetch delta time once outside the loop
		float deltaTime = context.StepDeltaTime;

		// Update velocities from forces
		for (;;)
		{
			// Atomically fetch a batch of bodies
			uint activeBodyIdx = Interlocked.Add(ref step.ApplyGravityReadIdx, ApplyGravityBatchSize) - ApplyGravityBatchSize;
			if (activeBodyIdx >= numActiveBodiesAtStepStart)
				break;

			// Calculate the end of the batch
			uint activeBodyIdxEnd = (activeBodyIdx + ApplyGravityBatchSize < numActiveBodiesAtStepStart ? activeBodyIdx + ApplyGravityBatchSize : numActiveBodiesAtStepStart);

			// Process the batch
			while (activeBodyIdx < activeBodyIdxEnd)
			{
				Body body = _bodyManager.GetBody(activeBodies[activeBodyIdx]);
				if (body.IsDynamic)
				{
					MotionProperties mp = body.GetMotionProperties();
					Quat rotation = body.GetRotation();

					if (body.GetApplyGyroscopicForce())
						mp.ApplyGyroscopicForceInternal(rotation, deltaTime);

					mp.ApplyForceTorqueAndDragInternal(rotation, _gravity, deltaTime);
				}
				activeBodyIdx++;
			}
		}
	}

	private void JobSetupVelocityConstraints(float deltaTime, ref PhysicsUpdateContext.Step step)
	{
#if JPH_ENABLE_ASSERTS
		// We only read positions
		using var grant = new BodyAccess.Grant(BodyAccess.Access.None, BodyAccess.Access.Read);
#endif

		uint numConstraints = Volatile.Read(ref step.NumActiveConstraints);

		for (;;)
		{
			// Atomically fetch a batch of constraints
			uint constraintIdx = Interlocked.Add(ref step.SetupVelocityConstraintsReadIdx, SetupVelocityConstraintsBatchSize) - SetupVelocityConstraintsBatchSize;
			if (constraintIdx >= numConstraints)
				break;

			ConstraintManager.SetupVelocityConstraints(new Span<Constraint>(step.Context.ActiveConstraints, (int)constraintIdx, (int)((numConstraints - constraintIdx) < (uint)SetupVelocityConstraintsBatchSize ? (numConstraints - constraintIdx) : (uint)SetupVelocityConstraintsBatchSize)), deltaTime);
		}
	}

	private void JobBuildIslandsFromConstraints(PhysicsUpdateContext context, ref PhysicsUpdateContext.Step step)
	{
#if JPH_ENABLE_ASSERTS
		// We read constraints and positions
		using var grant = new BodyAccess.Grant(BodyAccess.Access.Read, BodyAccess.Access.Read);

		// Can only activate bodies
		using var grantActive = new BodyManager.GrantActiveBodiesAccess(true, false);
#endif

		// Prepare the island builder
		_islandBuilder.PrepareNonContactConstraints(Volatile.Read(ref step.NumActiveConstraints), context.TempAllocator);

		// Build the islands
		ConstraintManager.BuildIslands(new Span<Constraint>(step.Context.ActiveConstraints, 0, (int)(uint)Volatile.Read(ref step.NumActiveConstraints)), ref _islandBuilder, _bodyManager);
	}


	private static void FinalizeContactAllocator(ref PhysicsUpdateContext.Step step, ContactConstraintManager.ContactAllocator allocator)
	{
		// Atomically accumulate the number of found manifolds and body pairs
		Interlocked.Add(ref step.NumBodyPairs, allocator.NumBodyPairs);
		Interlocked.Add(ref step.NumManifolds, allocator.NumManifolds);

		// Combine update errors
		Interlocked.Or(ref step.Context.Errors, (uint)allocator.Errors);
	}

	// Callback when a new body pair is found
	private unsafe class JobFindCollisions_MyBodyPairCallback : BodyPairCollector
	{
		// Constructor
		// The source holds the Step by pointer. A struct kind cannot be referenced from a class field, so the context and the index of the step in its Steps are held and the step is bound again where it is used
		public JobFindCollisions_MyBodyPairCallback(PhysicsUpdateContext context, int stepIndex, ContactConstraintManager.ContactAllocator contactAllocator, int jobIndex, ProcessBodyPair_State pairState)
		{
			_pairState = pairState;
			_context = context;
			_stepIndex = stepIndex;
			_contactAllocator = contactAllocator;
			_jobIndex = jobIndex;
			// Port: the source reads these through mStep and mStep->mContext on every hit, where the port would follow list, array and context references each time. They do not change while the job runs (the body pairs array is allocated before the jobs start)
			_steps = context.Steps;
			_physicsSystem = context.PhysicsSystem;
			_bodyPairs = context.BodyPairs!;
			_maxBodyPairsPerQueue = CollectionsMarshal.AsSpan(context.Steps)[stepIndex].MaxBodyPairsPerQueue;
		}

		// Callback function when a body pair is found
		public override void AddHit(in BodyPair pair)
		{
			ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(_steps)[_stepIndex];

			// Check if we have space in our write queue
			ref PhysicsUpdateContext.BodyPairQueue queue = ref step.BodyPairQueues.AsSpan()[_jobIndex];
			uint maxBodyPairsPerQueue = _maxBodyPairsPerQueue;
			uint writeIdx = Volatile.Read(ref queue.WriteIdx);
			uint bodyPairsInQueue = writeIdx - Volatile.Read(ref queue.ReadIdx);
			if (bodyPairsInQueue >= maxBodyPairsPerQueue)
			{
				// Buffer full, process the pair now
				_physicsSystem.ProcessBodyPair(_contactAllocator, pair, _pairState);
			}
			else
			{
				// Store the pair in our own queue
				_bodyPairs[_jobIndex * maxBodyPairsPerQueue + writeIdx % maxBodyPairsPerQueue] = pair;
				Interlocked.Add(ref queue.WriteIdx, 1);
			}
		}

		private readonly PhysicsUpdateContext _context;
		private readonly List<PhysicsUpdateContext.Step> _steps;
		private readonly PhysicsSystem _physicsSystem;
		private readonly BodyPair[] _bodyPairs;
		private readonly uint _maxBodyPairsPerQueue;
		private readonly int _stepIndex;
		private readonly ContactConstraintManager.ContactAllocator _contactAllocator;
		private readonly int _jobIndex;
		// Perf: reusable per body pair objects of this job's thread, see ProcessBodyPair_State
		private readonly ProcessBodyPair_State _pairState;
	}

	// Disable TSAN for this function. It detects a benign race condition on _bodyPairs.
	// _bodyPairs is a ring buffer per job: the owning job writes a pair and then does WriteIdx++, other jobs check WriteIdx before reading a pair.
	// A reader copies a pair out of the buffer and only then claims it through a compare exchange on ReadIdx. If another job claimed the pair first,
	// the owning job can already have reused that slot (the buffer wrapped around) while the reader was copying, so the copy can be torn.
	// In that case the compare exchange fails and the copy is discarded, so the race is harmless.
	private unsafe void JobFindCollisions(ref PhysicsUpdateContext.Step step, int jobIndex)
	{
#if JPH_ENABLE_ASSERTS
		// We read positions and read velocities (for elastic collisions)
		using var grant = new BodyAccess.Grant(BodyAccess.Access.Read, BodyAccess.Access.Read);

		// Can only activate bodies
		using var grantActive = new BodyManager.GrantActiveBodiesAccess(true, false);
#endif

		// Allocation context for allocating new contact points
		ContactConstraintManager.ContactAllocator contactAllocator = _contactManager.GetContactAllocator();
		BodyPairCollector? addPair = null;
		// Perf: reusable per body pair objects, kept per thread across steps, see ProcessBodyPair_State. A new state per job allocated a 67 KB
		// collector every step (twice when the job also processed pairs in its callback); the source's are stack objects
		ProcessBodyPair_State pairState = t_pairState ??= new();

		// Determine initial queue to read pairs from if no broadphase work can be done
		// (always start looking at results from the next job)
		int readQueueIdx = (jobIndex + 1) % step.BodyPairQueues.Count;

		// Allocate space to temporarily store a batch of active bodies
		Span<BodyID> activeBodies = stackalloc BodyID[ActiveBodiesBatchSize];

		for (;;)
		{
			// Check if there are active bodies to be processed
			uint activeBodiesReadIdx = Volatile.Read(ref step.ActiveBodyReadIdx);
			uint numActiveBodies = _bodyManager.GetNumActiveBodies(BodyType.RigidBody);
			if (activeBodiesReadIdx < numActiveBodies)
			{
				// Take a batch of active bodies
				uint activeBodiesReadIdxEnd = (activeBodiesReadIdx + ActiveBodiesBatchSize < numActiveBodies ? activeBodiesReadIdx + ActiveBodiesBatchSize : numActiveBodies);
				if (PortAtomic.CompareExchange(ref step.ActiveBodyReadIdx, ref activeBodiesReadIdx, activeBodiesReadIdxEnd))
				{
					// Port: the source constructs this callback on the stack for every batch; its arguments do not change within the job, so one object serves all batches of this job
					addPair ??= new JobFindCollisions_MyBodyPairCallback(step.Context, GetStepIndex(step.Context, ref step), contactAllocator, jobIndex, pairState);

					// Copy active bodies to temporary array, broadphase will reorder them
					uint batchSize = activeBodiesReadIdxEnd - activeBodiesReadIdx;
					new ReadOnlySpan<BodyID>(_bodyManager.GetActiveBodiesUnsafe(BodyType.RigidBody), (int)activeBodiesReadIdx, (int)batchSize).CopyTo(activeBodies);

					// Find pairs in the broadphase
					_broadPhase.FindCollidingPairs(activeBodies.Slice(0, (int)batchSize), _physicsSettings.SpeculativeContactDistance, _objectVsBroadPhaseLayerFilter, _objectLayerPairFilter, ref addPair);

					// Check if we have enough pairs in the buffer to start a new job
					ref readonly PhysicsUpdateContext.BodyPairQueue queue = ref step.BodyPairQueues.AsSpan()[jobIndex];
					uint bodyPairsInQueue = Volatile.Read(ref Unsafe.AsRef(in queue.WriteIdx)) - Volatile.Read(ref Unsafe.AsRef(in queue.ReadIdx));
					if (bodyPairsInQueue >= NarrowPhaseBatchSize)
						TrySpawnJobFindCollisions(ref step);
				}
			}
			else
			{
				// Lockless loop to get the next body pair from the pairs buffer
				PhysicsUpdateContext context = step.Context;
				int firstReadQueueIdx = readQueueIdx;
				for (;;)
				{
					ref PhysicsUpdateContext.BodyPairQueue queue = ref step.BodyPairQueues.AsSpan()[readQueueIdx];

					// Get the next pair to process
					uint pairIdx = Volatile.Read(ref queue.ReadIdx);

					// If the pair hasn't been written yet
					if (pairIdx >= Volatile.Read(ref queue.WriteIdx))
					{
						// Go to the next queue
						readQueueIdx = (readQueueIdx + 1) % step.BodyPairQueues.Count;

						// If we're back at the first queue, we've looked at all of them and found nothing
						if (readQueueIdx == firstReadQueueIdx)
						{
							// Collect information from the contact allocator and accumulate it in the step.
							FinalizeContactAllocator(ref step, contactAllocator);

							// Mark this job as inactive
							Interlocked.And(ref step.ActiveFindCollisionJobs, ~(uint)(1 << jobIndex));

							// Trigger the next jobs
							step.UpdateBroadphaseFinalize.RemoveDependency();
							step.FinalizeIslands.RemoveDependency();
							return;
						}

						// Try again reading from the next queue
						continue;
					}

					// Copy the body pair out of the buffer
					BodyPair bp = context.BodyPairs[readQueueIdx * step.MaxBodyPairsPerQueue + pairIdx % step.MaxBodyPairsPerQueue];

					// Mark this pair as taken
					if (PortAtomic.CompareExchange(ref queue.ReadIdx, ref pairIdx, pairIdx + 1))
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
		using var grant = new BodyAccess.Grant(BodyAccess.Access.None, BodyAccess.Access.None);
#endif

		// Finish collecting the islands, at this point the active body list doesn't change so it's safe to access
		_islandBuilder.Finalize(new ReadOnlySpan<BodyID>(_bodyManager.GetActiveBodiesUnsafe(BodyType.RigidBody), 0, (int)_bodyManager.GetNumActiveBodies(BodyType.RigidBody)), _contactManager.GetNumConstraints(), context.TempAllocator);

		// Prepare the large island splitter
		if (_physicsSettings.UseLargeIslandSplitter)
			_largeIslandSplitter.Prepare(_islandBuilder, _bodyManager.GetNumActiveBodies(BodyType.RigidBody), context.TempAllocator);
	}

	private unsafe void JobBodySetIslandIndex()
	{
#if JPH_ENABLE_ASSERTS
		// We only touch island data
		using var grant = new BodyAccess.Grant(BodyAccess.Access.None, BodyAccess.Access.None);
#endif

		// Loop through the result and tag all bodies with an island index
		for (uint islandIdx = 0, n = _islandBuilder.NumIslands; islandIdx < n; ++islandIdx)
		{
			BodyID* bodyStart, bodyEnd;
			_islandBuilder.GetBodiesInIsland(islandIdx, out bodyStart, out bodyEnd);
			for (BodyID* body = bodyStart; body < bodyEnd; ++body)
				_bodyManager.GetBody(*body).GetMotionProperties().IslandIndexInternal = islandIdx;
		}
	}

	// ConstraintManager.WarmStartVelocityConstraints / ContactConstraintManager.WarmStartVelocityConstraints is instantiated in the cpp file

	private unsafe void JobSolveVelocityConstraints(PhysicsUpdateContext context, ref PhysicsUpdateContext.Step step)
	{
#if JPH_ENABLE_ASSERTS
		// We update velocities and need to read positions to do so
		using var grant = new BodyAccess.Grant(BodyAccess.Access.ReadWrite, BodyAccess.Access.Read);
#endif

		float deltaTime = context.StepDeltaTime;
		Constraint[] activeConstraints = context.ActiveConstraints;

		// Only the first step to correct for the delta time difference in the previous update
		float warmStartImpulseRatio = _physicsSettings.ConstraintWarmStart ? (step.IsFirst ? context.WarmStartImpulseRatio : 1.0f) : 0.0f;

		bool checkIslands = true, checkSplitIslands = _physicsSettings.UseLargeIslandSplitter;
		for (;;)
		{
			// First try to get work from large islands
			if (checkSplitIslands)
			{
				bool firstIteration;
				uint splitIslandIndex;
				uint* constraintsBegin, constraintsEnd, contactsBegin, contactsEnd;
				switch (_largeIslandSplitter.FetchNextBatch(out splitIslandIndex, out constraintsBegin, out constraintsEnd, out contactsBegin, out contactsEnd, out firstIteration))
				{
				case LargeIslandSplitter.Status.BatchRetrieved:
					{
						// The callees of the island builder and the contact manager take the begin/end pair as a span
						Span<uint> constraints = new(constraintsBegin, (int)(constraintsEnd - constraintsBegin));
						Span<uint> contacts = new(contactsBegin, (int)(contactsEnd - contactsBegin));

						if (firstIteration)
						{
							// Iteration 0 is used to warm start the batch (we added 1 to the number of iterations in LargeIslandSplitter::SplitIsland)
							DummyCalculateSolverSteps dummy = new();
							ConstraintManager.WarmStartVelocityConstraints(activeConstraints, constraints, warmStartImpulseRatio, ref dummy);
							_contactManager.WarmStartVelocityConstraints(contacts, warmStartImpulseRatio, ref dummy);
						}
						else
						{
							// Solve velocity constraints
							ConstraintManager.SolveVelocityConstraints(activeConstraints, constraints, deltaTime);
							_contactManager.SolveVelocityConstraints(contacts);
						}

						// Mark the batch as processed
						bool lastIteration, finalBatch;
						_largeIslandSplitter.MarkBatchProcessed(splitIslandIndex, constraintsBegin, constraintsEnd, contactsBegin, contactsEnd, out lastIteration, out finalBatch);

						// Save back the lambdas in the contact cache for the warm start of the next physics update
						if (lastIteration)
							_contactManager.StoreAppliedImpulses(contacts);


						// We processed work, loop again
						continue;
					}

				case LargeIslandSplitter.Status.WaitingForBatch:
					break;

				case LargeIslandSplitter.Status.AllBatchesDone:
					checkSplitIslands = false;
					break;
				}
			}

			// If that didn't succeed try to process an island
			if (checkIslands)
			{
				// Next island
				uint islandIdx = Interlocked.Add(ref step.SolveVelocityConstraintsNextIsland, 1) - 1;
				if (islandIdx >= _islandBuilder.NumIslands)
				{
					// We processed all islands, stop checking islands
					checkIslands = false;
					continue;
				}

				// Get iterators for this island
				uint* constraintsBegin, constraintsEnd, contactsBegin, contactsEnd;
				bool hasConstraints = _islandBuilder.GetConstraintsInIsland(islandIdx, out constraintsBegin, out constraintsEnd);
				bool hasContacts = _islandBuilder.GetContactsInIsland(islandIdx, out contactsBegin, out contactsEnd);

				// If we don't have any contacts or constraints, we know that none of the following islands have any contacts or constraints
				// (because they're sorted by most constraints first). This means we're done.
				if (!hasContacts && !hasConstraints)
				{
				#if JPH_ENABLE_ASSERTS
					// Validate our assumption that the next islands don't have any constraints or contacts
					for (; islandIdx < _islandBuilder.NumIslands; ++islandIdx)
					{
						JPH.Assert(!_islandBuilder.GetConstraintsInIsland(islandIdx, out constraintsBegin, out constraintsEnd));
						JPH.Assert(!_islandBuilder.GetContactsInIsland(islandIdx, out contactsBegin, out contactsEnd));
					}
				#endif // JPH_ENABLE_ASSERTS

					checkIslands = false;
					continue;
				}


				// The callees of the island builder and the contact manager take the begin/end pair as a span
				Span<uint> constraints = new(constraintsBegin, (int)(constraintsEnd - constraintsBegin));
				Span<uint> contacts = new(contactsBegin, (int)(contactsEnd - contactsBegin));

				// Convert indices to offsets so that we lose one indirection in the solver. We couldn't do this earlier as we need constraint indices to build islands.
				_contactManager.ConstraintIdxToConstraintOffset(contacts);

				// Sort constraints to give a deterministic simulation
				ConstraintManager.SortConstraints(activeConstraints, constraints);

				// Sort contacts to give a deterministic simulation
				_contactManager.SortContacts(contacts);

				// Split up large islands
				CalculateSolverSteps stepsCalculator = new(_physicsSettings);
				if (!_physicsSettings.UseLargeIslandSplitter
					|| !_largeIslandSplitter.SplitIsland(islandIdx, _islandBuilder, _bodyManager, _contactManager, activeConstraints, ref stepsCalculator))
				{

					// We didn't create a split, just run the solver now for this entire island. Begin by warm starting.
					ConstraintManager.WarmStartVelocityConstraints(activeConstraints, constraints, warmStartImpulseRatio, ref stepsCalculator);
					_contactManager.WarmStartVelocityConstraints(contacts, warmStartImpulseRatio, ref stepsCalculator);
					stepsCalculator.Finalize();

					// Store the number of position steps for later
					_islandBuilder.SetNumPositionSteps(islandIdx, stepsCalculator.NumPositionSteps);

					// Solve velocity constraints
					for (uint velocityStep = 0; velocityStep < stepsCalculator.NumVelocitySteps; ++velocityStep)
					{
						bool appliedImpulse = ConstraintManager.SolveVelocityConstraints(activeConstraints, constraints, deltaTime);
						appliedImpulse |= _contactManager.SolveVelocityConstraints(contacts);
						if (!appliedImpulse)
							break;
					}

					// Save back the lambdas in the contact cache for the warm start of the next physics update
					_contactManager.StoreAppliedImpulses(contacts);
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
		TempAllocator tempAllocator = context.TempAllocator;
		JPH.Assert(step.CCDBodies == null);
		step.CCDBodiesCapacity = _bodyManager.NumActiveCCDBodies;
		// Port: the source takes this from the temp allocator. A pinned array lives on the pinned object heap and every allocation of one
		// drives garbage collections, so the array of the previous step is kept and reused when it is large enough (contents are uninitialised in the source too)
		PhysicsUpdateContext.Step.CCDBody[]? ccdBodies = Interlocked.Exchange(ref _ccdBodiesCache, null);
		if (ccdBodies == null || ccdBodies.Length < (int)step.CCDBodiesCapacity)
			ccdBodies = GC.AllocateUninitializedArray<PhysicsUpdateContext.Step.CCDBody>((int)step.CCDBodiesCapacity, pinned: true);
		step.CCDBodies = ccdBodies;

		// Initialize the mapping table between active body and CCD body
		JPH.Assert(step.ActiveBodyToCCDBody == null);
		step.NumActiveBodyToCCDBody = _bodyManager.GetNumActiveBodies(BodyType.RigidBody);
		step.ActiveBodyToCCDBody = System.Buffers.ArrayPool<int>.Shared.Rent((int)step.NumActiveBodyToCCDBody);

		// Prepare the split island builder for solving the position constraints
		_largeIslandSplitter.PrepareForSolvePositions();
	}

	private unsafe void JobIntegrateVelocity(PhysicsUpdateContext context, ref PhysicsUpdateContext.Step step)
	{
#if JPH_ENABLE_ASSERTS
		// We update positions and need velocity to do so, we also clamp velocities so need to write to them
		using var grant = new BodyAccess.Grant(BodyAccess.Access.ReadWrite, BodyAccess.Access.ReadWrite);
#endif

		float deltaTime = context.StepDeltaTime;
		BodyID[] activeBodies = _bodyManager.GetActiveBodiesUnsafe(BodyType.RigidBody);
		uint numActiveBodies = _bodyManager.GetNumActiveBodies(BodyType.RigidBody);

		for (;;)
		{
			// Atomically fetch a batch of bodies
			uint activeBodyIdx = Interlocked.Add(ref step.IntegrateVelocityReadIdx, IntegrateVelocityBatchSize) - IntegrateVelocityBatchSize;
			if (activeBodyIdx >= numActiveBodies)
				break;

			// Calculate the end of the batch
			uint activeBodyIdxEnd = (activeBodyIdx + IntegrateVelocityBatchSize < numActiveBodies ? activeBodyIdx + IntegrateVelocityBatchSize : numActiveBodies);

			// Process the batch
			while (activeBodyIdx < activeBodyIdxEnd)
			{
				// Update the positions using an Symplectic Euler step (which integrates using the updated velocity v1' rather
				// than the original velocity v1):
				// x1' = x1 + h * v1'
				// At this point the active bodies list does not change, so it is safe to access the array.
				BodyID bodyId = activeBodies[activeBodyIdx];
				Body body = _bodyManager.GetBody(bodyId);
				MotionProperties mp = body.GetMotionProperties();

				// Clamp velocities (not for kinematic bodies)
				if (body.IsDynamic)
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
				case MotionQuality.Discrete:
					// No additional collision checking to be done
					break;

				case MotionQuality.LinearCast:
					if (body.IsDynamic // Kinematic bodies cannot be stopped
						&& !body.IsSensor()) // We don't support CCD sensors
					{
						// Determine inner radius (the smallest sphere that fits into the shape)
						float innerRadius = body.GetShape().GetInnerRadius();
						JPH.Assert(innerRadius > 0.0f, "The shape has no inner radius, this makes the shape unsuitable for the linear cast motion quality as we cannot move it without risking tunneling.");

						// Measure translation in this step and check if it above the threshold to perform a linear cast
						float linearCastThresholdSq = Square(_physicsSettings.LinearCastThreshold * innerRadius);
						if (deltaPos.LengthSq() > linearCastThresholdSq)
						{
							// This body needs a cast
							uint ccdBodyIdx = Interlocked.Add(ref step.NumCCDBodies, 1) - 1;
							JPH.Assert(activeBodyIdx < step.NumActiveBodyToCCDBody);
							step.ActiveBodyToCCDBody[activeBodyIdx] = (int)ccdBodyIdx;
							step.CCDBodies[ccdBodyIdx] = new PhysicsUpdateContext.Step.CCDBody(bodyId, deltaPos, linearCastThresholdSq, (_physicsSettings.LinearCastMaxPenetration * innerRadius < _physicsSettings.PenetrationSlop ? _physicsSettings.LinearCastMaxPenetration * innerRadius : _physicsSettings.PenetrationSlop));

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
					step.ActiveBodyToCCDBody[activeBodyIdx] = -1;
				}

				activeBodyIdx++;
			}
		}
	}

	private void JobPostIntegrateVelocity(PhysicsUpdateContext context, ref PhysicsUpdateContext.Step step)
	{
		// Validate that our reservations were correct
		JPH.Assert(Volatile.Read(ref step.NumCCDBodies) <= _bodyManager.NumActiveCCDBodies);

		if (Volatile.Read(ref step.NumCCDBodies) == 0)
		{
			// No continuous collision detection jobs -> kick the next job ourselves
			step.ContactRemovedCallbacks.RemoveDependency();
		}
		else
		{
			// Run the continuous collision detection jobs
			int numContinuousCollisionJobs = (context.GetMaxConcurrency() < (int)(Volatile.Read(ref step.NumCCDBodies) + NumCCDBodiesPerJob - 1) / NumCCDBodiesPerJob ? context.GetMaxConcurrency() : (int)(Volatile.Read(ref step.NumCCDBodies) + NumCCDBodiesPerJob - 1) / NumCCDBodiesPerJob);
			step.ResolveCCDContacts.AddDependency(numContinuousCollisionJobs);
			step.ContactRemovedCallbacks.AddDependency(numContinuousCollisionJobs - 1); // Already had 1 dependency
			// ioStep is a ref parameter and cannot be captured by the lambda below, so the lambda binds it again from its index in the context
			int stepIndex = GetStepIndex(context, ref step);
			for (int i = 0; i < numContinuousCollisionJobs; ++i)
			{
				JobHandle job = context.JobSystem.CreateJob("FindCCDContacts", ColorFindCCDContacts, () =>
				{
					ref PhysicsUpdateContext.Step ioStep = ref CollectionsMarshal.AsSpan(context.Steps)[stepIndex];
					context.PhysicsSystem.JobFindCCDContacts(context, ref ioStep);

					ioStep.ResolveCCDContacts.RemoveDependency();
					ioStep.ContactRemovedCallbacks.RemoveDependency();
				});
				context.Barrier.AddJob(job);
			}
		}
	}

	// Helper function to calculate the motion of a body during this CCD step
	private static Vec3 CalculateBodyMotion(Body body, float deltaTime)
	{
		// If the body is linear casting, the body has not yet moved so we need to calculate its motion
		if (body.IsDynamic && body.GetMotionProperties().GetMotionQuality() == MotionQuality.LinearCast)
			return deltaTime * body.GetLinearVelocity();

		// Body has already moved, so we don't need to correct for anything
		return Vec3.Zero();
	}

	// Helper function that finds the CCD body corresponding to a body (if it exists)
	private static unsafe PhysicsUpdateContext.Step.CCDBody* GetCCDBody(Body body, ref PhysicsUpdateContext.Step step)
	{
		// Only rigid bodies can have a CCD body
		if (!body.IsRigidBody)
			return null;

		// If the body has no motion properties it cannot have a CCD body
		MotionProperties? motionProperties = body.MotionPropertiesUnchecked;
		if (motionProperties == null)
			return null;

		// If it is not active it cannot have a CCD body
		uint activeIndex = motionProperties.GetIndexInActiveBodiesInternal();
		if (activeIndex == Body.InactiveIndex)
			return null;

		// If it was activated after the CCD bodies were collected (a sleeping body hit by a CCD body, activated in batches in JobResolveCCDContacts) it cannot have a CCD body
		if (activeIndex >= step.NumActiveBodyToCCDBody)
			return null;

		// Check if the active body has a corresponding CCD body
		int ccdIndex = step.ActiveBodyToCCDBody[activeIndex];
		if (ccdIndex < 0)
			return null;

		PhysicsUpdateContext.Step.CCDBody* ccdBody = (PhysicsUpdateContext.Step.CCDBody*)Unsafe.AsPointer(ref step.CCDBodies[ccdIndex]);
		JPH.Assert(ccdBody->BodyID1 == body.ID, "We found the wrong CCD body!");
		return ccdBody;
	}

	// Create a collector that will find the maximum distance allowed to travel while not penetrating more than 'max penetration'
	private unsafe class JobFindCCDContacts_CCDNarrowPhaseCollector : CastShapeCollector
	{
		public JobFindCCDContacts_CCDNarrowPhaseCollector(BodyManager bodyManager, ContactConstraintManager contactConstraintManager, SoftBodyContactListener? softBodyContactListener, PhysicsUpdateContext.Step.CCDBody* ccdBody, ShapeCastResult* result, float deltaTime)
		{
			_bodyManager = bodyManager;
			_contactConstraintManager = contactConstraintManager;
			_softBodyContactListener = softBodyContactListener;
			_ccdBody = ccdBody;
			_result = result;
			_deltaTime = deltaTime;
		}

		// Perf: the source constructs the collector on the stack per CCD body; here it is a class, so the job keeps one and puts it into the state the constructor gives for the next body
		public void Reinitialize(PhysicsUpdateContext.Step.CCDBody* ccdBody)
		{
			Reset();
			ValidateBodyPair = true;
			RejectAll = false;
			_ccdBody = ccdBody;
		}

		public override void AddHit(in ShapeCastResult result)
		{
			// Check if this is a possible earlier hit than the one before
			float fraction = result.Fraction;
			if (fraction < _ccdBody->FractionPlusSlop)
			{
				// Normalize normal
				Vec3 normal = result.PenetrationAxis.Normalized();

				// Calculate how much we can add to the fraction to penetrate the collision point by MaxPenetration.
				// Note that the normal is pointing towards body 2!
				// Let the extra distance that we can travel along delta_pos be 'dist': MaxPenetration / dist = cos(angle between normal and delta_pos) = normal . delta_pos / |delta_pos|
				// <=> dist = MaxPenetration * |delta_pos| / normal . delta_pos
				// Converting to a faction: delta_fraction = dist / |delta_pos| = mLinearCastTreshold / normal . delta_pos
				float denominator = normal.Dot(_ccdBody->DeltaPosition);
				if (denominator > _ccdBody->MaxPenetration) // Avoid dividing by zero, if extra hit fraction > 1 there's also no point in continuing
				{
					float fractionPlusSlop = fraction + _ccdBody->MaxPenetration / denominator;

					// When two bodies are hit at exactly the same fraction, we take the one with the lowest body ID.
					// The order in which the broad phase returns bodies depends on how its tree was built, so without this the result
					// would depend on the order in which bodies were added to the physics system (e.g. after restoring a saved state).
					if (fractionPlusSlop < _ccdBody->FractionPlusSlop
						|| (fractionPlusSlop == _ccdBody->FractionPlusSlop && !_ccdBody->BodyID2.IsInvalid && result.BodyID2 < _ccdBody->BodyID2))
					{
						Body body2 = _bodyManager.GetBody(result.BodyID2);

						// Check if we've already accepted all hits from this body
						if (ValidateBodyPair)
						{
							// Validate the contact result
							Body body1 = _bodyManager.GetBody(_ccdBody->BodyID1);
							if (body2.IsRigidBody)
							{
								ValidateResult validateResult = _contactConstraintManager.ValidateContactPoint(body1, body2, body1.GetCenterOfMassPosition(), result); // Note that the center of mass of body 1 is the start of the sweep and is used as base offset below
								switch (validateResult)
								{
								case ValidateResult.AcceptContact:
									// Just continue
									break;

								case ValidateResult.AcceptAllContactsForThisBodyPair:
									// Accept this and all following contacts from this body
									ValidateBodyPair = false;
									break;

								case ValidateResult.RejectContact:
									return;

								case ValidateResult.RejectAllContactsForThisBodyPair:
									// Reject this and all following contacts from this body
									RejectAll = true;
									ForceEarlyOut();
									return;
								}
							}
							else
							{
								SoftBodyContactSettings sbSettings = new();
								sbSettings.IsSensor = false;
								if ((_softBodyContactListener == null
									|| _softBodyContactListener.OnSoftBodyContactValidate(body2, body1, ref sbSettings) == SoftBodyValidateResult.AcceptContact) // Note reversal, soft body needs to be first parameter
									&& !sbSettings.IsSensor) // If the contact listener turned this into a sensor, we want to ignore it
								{
									// Convert the soft body contact settings (note bodies are swapped)
									_ccdBody->ContactSettings.InvMassScale1 = sbSettings.InvMassScale2;
									_ccdBody->ContactSettings.InvMassScale2 = sbSettings.InvMassScale1;
									_ccdBody->ContactSettings.InvInertiaScale1 = sbSettings.InvInertiaScale2;

									// Accept this and all following contacts from this body
									ValidateBodyPair = false;
								}
								else
								{
									// Reject this and all following contacts from this body
									RejectAll = true;
									ForceEarlyOut();
									return;
								}
							}
						}

						// This is the earliest hit so far, store it
						_ccdBody->ContactNormal = normal;
						_ccdBody->BodyID2 = result.BodyID2;
						_ccdBody->SubShapeID2 = result.SubShapeID2;
						_ccdBody->Fraction = fraction;
						_ccdBody->FractionPlusSlop = fractionPlusSlop;
						*_result = result;

						// Result was assuming body 2 is not moving, but it is, so we need to correct for it
						Vec3 movement2 = fraction * CalculateBodyMotion(body2, _deltaTime);
						if (!movement2.IsNearZero())
						{
							_result->ContactPointOn1 += movement2;
							_result->ContactPointOn2 += movement2;
							foreach (ref Vec3 v in _result->Shape1Face.AsSpan())
								v += movement2;
							foreach (ref Vec3 v in _result->Shape2Face.AsSpan())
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
		public bool ValidateBodyPair = true;

		/// <summary>
		/// Reject all further contacts between this body pair
		/// </summary>
		public bool RejectAll = false;

		private readonly BodyManager _bodyManager;
		private readonly ContactConstraintManager _contactConstraintManager;
		private readonly SoftBodyContactListener? _softBodyContactListener;
		private PhysicsUpdateContext.Step.CCDBody* _ccdBody;
		private readonly ShapeCastResult* _result;
		private readonly float _deltaTime;
	}

	// This collector wraps the narrowphase collector and collects the closest hit
	private unsafe class JobFindCCDContacts_CCDBroadPhaseCollector : CastShapeBodyCollector
	{
		// The source holds the Step by pointer. A struct kind cannot be referenced from a class field, so the context and the index of the step in its mSteps are held and the step is bound again where it is used
		// Perf: the job keeps one collector and calls this for each body instead of constructing a new one (the source's is a stack object); it puts the collector into the state the constructor gives
		public void Reinitialize(PhysicsUpdateContext.Step.CCDBody* ccdBody, Body body1, in RShapeCast shapeCast)
		{
			Reset();
			CCDBody = ccdBody;
			Body1 = body1;
			Body1Extent = shapeCast.ShapeWorldBounds.Extent;
			ShapeCast = shapeCast;
		}

		public JobFindCCDContacts_CCDBroadPhaseCollector(PhysicsUpdateContext.Step.CCDBody* ccdBody, Body body1, in RShapeCast shapeCast, ShapeCastSettings* shapeCastSettings, SimShapeFilterWrapper shapeFilter, JobFindCCDContacts_CCDNarrowPhaseCollector collector, BodyManager bodyManager, PhysicsUpdateContext context, int stepIndex, float deltaTime)
		{
			CCDBody = ccdBody;
			Body1 = body1;
			Body1Extent = shapeCast.ShapeWorldBounds.Extent;
			ShapeCast = shapeCast;
			mShapeCastSettings = shapeCastSettings;
			ShapeFilter = shapeFilter;
			Collector = collector;
			BodyManager = bodyManager;
			Context = context;
			StepIndex = stepIndex;
			DeltaTime = deltaTime;
		}

		public override void AddHit(in BroadPhaseCastResult result)
		{
			JPH.Assert(result.Fraction <= GetEarlyOutFraction(), "This hit should not have been passed on to the collector");

			// Test if we're colliding with ourselves
			if (Body1.ID == result.BodyID)
				return;

			// Avoid treating duplicates, if both bodies are doing CCD then only consider collision if body ID < other body ID
			Body body2 = BodyManager.GetBody(result.BodyID);
			ref PhysicsUpdateContext.Step step = ref CollectionsMarshal.AsSpan(Context.Steps)[StepIndex];
			PhysicsUpdateContext.Step.CCDBody* ccdBody2 = GetCCDBody(body2, ref step);
			if (ccdBody2 != null && CCDBody->BodyID1 > ccdBody2->BodyID1)
				return;

			// Test group filter
			if (!Body1.GetCollisionGroup().CanCollide(body2.GetCollisionGroup()))
				return;

			// TODO: For now we ignore sensors
			if (body2.IsSensor())
				return;

			// Get relative movement of these two bodies
			Vec3 direction = ShapeCast.Direction - CalculateBodyMotion(body2, DeltaTime);

			// Test if the remaining movement is less than our movement threshold
			if (direction.LengthSq() < CCDBody->LinearCastThresholdSq)
				return;

			// Get the bounds of 2, widen it by the extent of 1 and test a ray to see if it hits earlier than the current early out fraction
			AABox bounds = body2.WorldSpaceBounds;
			bounds.Min -= Body1Extent;
			bounds.Max += Body1Extent;
			float hitFraction = RayAABox(ShapeCast.ShapeWorldBounds.Center, new RayInvDirection(direction), bounds.Min, bounds.Max);
			if (hitFraction > PositiveEarlyOutFraction) // If early out fraction <= 0, we have the possibility of finding a deeper hit so we need to clamp the early out fraction
				return;

			// Reset collector (this is a new body pair)
			Collector.ResetEarlyOutFraction(GetEarlyOutFraction());
			Collector.ValidateBodyPair = true;
			Collector.RejectAll = false;

			// Set body ID on shape filter
			ShapeFilter.SetBody2(body2);

			// Provide direction as hint for the active edges algorithm
			mShapeCastSettings->ActiveEdgeMovementDirection = direction;

			// Do narrow phase collision check
			RShapeCast relativeCast = new(ShapeCast.Shape, ShapeCast.Scale, ShapeCast.CenterOfMassStart, direction, ShapeCast.ShapeWorldBounds);
			body2.GetTransformedShape().CastShape(relativeCast, *mShapeCastSettings, ShapeCast.CenterOfMassStart.GetTranslation(), Collector, ShapeFilter.Filter);

			// Update early out fraction based on narrow phase collector
			if (!Collector.RejectAll)
				UpdateEarlyOutFraction(Collector.GetEarlyOutFraction());
		}

		public PhysicsUpdateContext.Step.CCDBody* CCDBody;
		public Body Body1;
		public Vec3 Body1Extent;
		public RShapeCast ShapeCast;
		public ShapeCastSettings* mShapeCastSettings;
		public SimShapeFilterWrapper ShapeFilter;
		public JobFindCCDContacts_CCDNarrowPhaseCollector Collector;
		public BodyManager BodyManager;
		public PhysicsUpdateContext Context;
		public int StepIndex;
		public float DeltaTime;
	}

	private unsafe void JobFindCCDContacts(PhysicsUpdateContext context, ref PhysicsUpdateContext.Step step)
	{
#if JPH_ENABLE_ASSERTS
		// We only read positions, but the validate callback may read body positions and velocities
		using var grant = new BodyAccess.Grant(BodyAccess.Access.Read, BodyAccess.Access.Read);
#endif

		// Allocation context for allocating new contact points
		ContactConstraintManager.ContactAllocator contactAllocator = _contactManager.GetContactAllocator();

		// Settings
		ShapeCastSettings settings = new();
		settings.UseShrunkenShapeAndConvexRadius = true;
		settings.BackFaceModeTriangles = BackFaceMode.IgnoreBackFaces;
		settings.BackFaceModeConvex = BackFaceMode.IgnoreBackFaces;
		settings.ReturnDeepestPoint = true;
		settings.CollectFacesMode = CollectFacesMode.CollectFaces;
		settings.ActiveEdgeMode = _physicsSettings.CheckActiveEdges ? ActiveEdgeMode.CollideOnlyWithActive : ActiveEdgeMode.CollideWithAll;

		// Perf: the collectors, the shape filter and the cast result are objects of the job, reused for every body (the source has them on the stack of the loop body)
		ShapeCastResult castShapeResult = new();
		JobFindCCDContacts_CCDNarrowPhaseCollector? npCollector = null;
		SimShapeFilterWrapper? shapeFilter = null;
		JobFindCCDContacts_CCDBroadPhaseCollector? bpCollector = null;
		int stepIndex = GetStepIndex(context, ref step);

		for (;;)
		{
			// Fetch the next body to cast
			uint idx = Interlocked.Add(ref step.NextCCDBody, 1) - 1;
			if (idx >= Volatile.Read(ref step.NumCCDBodies))
				break;
			PhysicsUpdateContext.Step.CCDBody* ccdBody = (PhysicsUpdateContext.Step.CCDBody*)Unsafe.AsPointer(ref step.CCDBodies[idx]);
			Body body = _bodyManager.GetBody(ccdBody->BodyID1);

			// Filter out layers
			DefaultBroadPhaseLayerFilter broadphaseLayerFilter = GetDefaultBroadPhaseLayerFilter(body.GetObjectLayer());
			DefaultObjectLayerFilter objectLayerFilter = GetDefaultLayerFilter(body.GetObjectLayer());

		#if JPH_DEBUG_RENDERER
			// Draw start and end shape of cast
			if (DrawMotionQualityLinearCast)
			{
				RMat44 com = body.GetCenterOfMassTransform();
				body.GetShape().Draw(DebugRenderer.Instance, com, Vec3.One(), Color.Green, false, true);
				DebugRenderer.Instance.DrawArrow(com.GetTranslation(), com.GetTranslation() + ccdBody->DeltaPosition, Color.Green, 0.1f);
				body.GetShape().Draw(DebugRenderer.Instance, com.PostTranslated(ccdBody->DeltaPosition), Vec3.One(), Color.Red, false, true);
			}
		#endif // JPH_DEBUG_RENDERER

			// Narrowphase collector
			if (npCollector == null)
				npCollector = new JobFindCCDContacts_CCDNarrowPhaseCollector(_bodyManager, _contactManager, _softBodyContactListener, ccdBody, &castShapeResult, context.StepDeltaTime);
			else
				npCollector.Reinitialize(ccdBody);

			// Create shape filter
			if (shapeFilter == null)
				shapeFilter = new SimShapeFilterWrapper(_simShapeFilter, body);
			else
				shapeFilter.Reinitialize(_simShapeFilter, body);


			// Check if we collide with any other body. Note that we use the non-locking interface as we know the broadphase cannot be modified at this point.
			RShapeCast shapeCast = new(body.GetShape(), Vec3.One(), body.GetCenterOfMassTransform(), ccdBody->DeltaPosition);
			if (bpCollector == null)
				bpCollector = new JobFindCCDContacts_CCDBroadPhaseCollector(ccdBody, body, shapeCast, &settings, shapeFilter, npCollector, _bodyManager, context, stepIndex, context.StepDeltaTime);
			else
				bpCollector.Reinitialize(ccdBody, body, shapeCast);
			_broadPhase.CastAABoxNoLock(new AABoxCast { Box = shapeCast.ShapeWorldBounds, Direction = shapeCast.Direction }, bpCollector, broadphaseLayerFilter, objectLayerFilter);


			// Check if there was a hit
			if (ccdBody->FractionPlusSlop < 1.0f)
			{
				Body body2 = _bodyManager.GetBody(ccdBody->BodyID2);

				// Determine contact manifold
				ContactManifold manifold = new();
				manifold.BaseOffset = shapeCast.CenterOfMassStart.GetTranslation();
				ManifoldBetweenTwoFaces(castShapeResult.ContactPointOn1, castShapeResult.ContactPointOn2, castShapeResult.PenetrationAxis, _physicsSettings.ManifoldTolerance, castShapeResult.Shape1Face, castShapeResult.Shape2Face, ref manifold.RelativeContactPointsOn1, ref manifold.RelativeContactPointsOn2
#if JPH_DEBUG_RENDERER
					, manifold.BaseOffset
#endif
					);
				manifold.SubShapeID1 = castShapeResult.SubShapeID1;
				manifold.SubShapeID2 = castShapeResult.SubShapeID2;
				manifold.PenetrationDepth = castShapeResult.PenetrationDepth;
				manifold.WorldSpaceNormal = ccdBody->ContactNormal;

				// Call contact point callbacks
				if (body2.IsRigidBody)
					_contactManager.OnCCDContactAdded(contactAllocator, body, body2, manifold, ref ccdBody->ContactSettings);
				else
				{
					// We already have mass and inertia scale from the OnSoftBodyContactValidate callback, but we need to fill in the rest of the contact settings
					ccdBody->ContactSettings.CombinedFriction = 0.0f; // Soft bodies CCD contacts don't apply friction
					ccdBody->ContactSettings.CombinedRestitution = _contactManager.CombineRestitution(body, new SubShapeID(), body2, new SubShapeID()); // Soft bodies don't pass sub shape IDs because the restitution is uniform across the entire body
					ccdBody->ContactSettings.IsSensor = false; // We've filtered out sensors already
				}

				if (ccdBody->ContactSettings.IsSensor)
				{
					// If this is a sensor, we don't want to solve the contact
					ccdBody->FractionPlusSlop = 1.0f;
					ccdBody->BodyID2 = new BodyID();
				}
				else
				{
					// Calculate the average position from the manifold (this will result in the same impulse applied as when we apply impulses to all contact points)
					if (manifold.RelativeContactPointsOn2.size() > 1)
					{
						Vec3 averageContactPoint = Vec3.Zero();
						foreach (Vec3 v in manifold.RelativeContactPointsOn2.AsSpan())
							averageContactPoint += v;
						averageContactPoint /= (float)manifold.RelativeContactPointsOn2.size();
						ccdBody->ContactPointOn2 = manifold.BaseOffset + averageContactPoint;
					}
					else
						ccdBody->ContactPointOn2 = manifold.BaseOffset + castShapeResult.ContactPointOn2;
				}
			}
		}

		// Collect information from the contact allocator and accumulate it in the step.
		FinalizeContactAllocator(ref step, contactAllocator);
	}

	// Function-local static of JobResolveCCDContacts (using DispatchFunc = void (*)(Body &, float, Mat44Arg, Vec3Arg, Body &, Vec3Arg, Vec3Arg, float, Vec3Arg, const ContactSettings &);)
	private delegate void JobResolveCCDContacts_DispatchFunc(Body body1, float invM1, Mat44 invI1, Vec3 r1PlusU, Body body2, Vec3 r2, Vec3 contactNormal, float normalVelocityBias, Vec3 frictionDirection, in ContactSettings contactSettings);

	private static readonly JobResolveCCDContacts_DispatchFunc[] JobResolveCCDContacts_table = [
		(Body body1, float invM1, Mat44 invI1, Vec3 r1PlusU, Body body2, Vec3 r2, Vec3 contactNormal, float normalVelocityBias, Vec3 frictionDirection, in ContactSettings contactSettings) => SolveCCDContact(body1, invM1, invI1, r1PlusU, body2, r2, contactNormal, normalVelocityBias, frictionDirection, contactSettings, MotionType.Static),
		(Body body1, float invM1, Mat44 invI1, Vec3 r1PlusU, Body body2, Vec3 r2, Vec3 contactNormal, float normalVelocityBias, Vec3 frictionDirection, in ContactSettings contactSettings) => SolveCCDContact(body1, invM1, invI1, r1PlusU, body2, r2, contactNormal, normalVelocityBias, frictionDirection, contactSettings, MotionType.Kinematic),
		(Body body1, float invM1, Mat44 invI1, Vec3 r1PlusU, Body body2, Vec3 r2, Vec3 contactNormal, float normalVelocityBias, Vec3 frictionDirection, in ContactSettings contactSettings) => SolveCCDContact(body1, invM1, invI1, r1PlusU, body2, r2, contactNormal, normalVelocityBias, frictionDirection, contactSettings, MotionType.Dynamic)
	];

	private const int JobResolveCCDContacts_cBodiesBatch = 64;

	private unsafe void JobResolveCCDContacts(PhysicsUpdateContext context, ref PhysicsUpdateContext.Step step)
	{
#if JPH_ENABLE_ASSERTS
		// Read/write body access
		using var grant = new BodyAccess.Grant(BodyAccess.Access.ReadWrite, BodyAccess.Access.ReadWrite);

		// We activate bodies that we collide with
		using var grantActive = new BodyManager.GrantActiveBodiesAccess(true, false);
#endif

		TempAllocator tempAllocator = context.TempAllocator;

		// Check if there's anything to do
		uint numCcdBodies = Volatile.Read(ref step.NumCCDBodies);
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
					PhysicsUpdateContext.Step.CCDBody* srcCcdBodies = (PhysicsUpdateContext.Step.CCDBody*)Unsafe.AsPointer(ref step.CCDBodies[0]);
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
					Body body1 = _bodyManager.GetBody(ccdBody->BodyID1);
					MotionProperties bodyMp = body1.GetMotionProperties();

					// If there was a hit
					if (!ccdBody->BodyID2.IsInvalid)
					{
						Body body2 = _bodyManager.GetBody(ccdBody->BodyID2);

						// Determine if the other body has a CCD body
						PhysicsUpdateContext.Step.CCDBody* ccdBody2 = GetCCDBody(body2, ref step);
						if (ccdBody2 != null)
						{
							JPH.Assert(ccdBody2->BodyID2 != ccdBody->BodyID1, "If we collided with another body, that other body should have ignored collisions with us!");

							// Check if the other body found a hit that is further away
							if (ccdBody2->Fraction > ccdBody->Fraction)
							{
								// Reset the colliding body of the other CCD body. The other body will shorten its distance traveled and will not do any collision response (we'll do that).
								// This means that at this point we have triggered a contact point add/persist for our further hit by accident for the other body.
								// We accept this as calling the contact point callbacks here would require persisting the manifolds up to this point and doing the callbacks single threaded.
								ccdBody2->BodyID2 = new BodyID();
								ccdBody2->FractionPlusSlop = ccdBody->Fraction;
							}
						}

						// If the other body moved less than us before hitting something, we're not colliding with it so we again have triggered contact point add/persist callbacks by accident.
						// We'll just move to the collision position anyway (as that's the last position we know is good), but we won't do any collision response.
						if (ccdBody2 == null || ccdBody2->Fraction >= ccdBody->Fraction)
						{
							ref readonly ContactSettings contactSettings = ref ccdBody->ContactSettings;

							// Calculate contact point velocity for body 1
							Vec3 r1PlusU = (Vec3)(ccdBody->ContactPointOn2 - (body1.GetCenterOfMassPosition() + ccdBody->Fraction * ccdBody->DeltaPosition));
							Vec3 v1 = body1.GetPointVelocityCOM(r1PlusU);

							// Calculate inverse mass for body 1
							float invM1 = contactSettings.InvMassScale1 * bodyMp.GetInverseMass();
							Mat44 invI1 = contactSettings.InvInertiaScale1 * body1.GetInverseInertia();

							if (body2.IsRigidBody)
							{
								// Calculate contact point velocity for body 2
								Vec3 r2 = (Vec3)(ccdBody->ContactPointOn2 - body2.GetCenterOfMassPosition());
								Vec3 v2 = body2.GetPointVelocityCOM(r2);

								// Calculate relative contact velocity
								Vec3 relativeVelocity = v2 - v1;
								float normalVelocity = relativeVelocity.Dot(ccdBody->ContactNormal);

								// Calculate velocity bias due to restitution
								float normalVelocityBias;
								if (contactSettings.CombinedRestitution > 0.0f && normalVelocity < -_physicsSettings.MinVelocityForRestitution)
									normalVelocityBias = contactSettings.CombinedRestitution * normalVelocity;
								else
									normalVelocityBias = 0.0f;

								// Calculate direction in which the friction operates
								Vec3 frictionDirection = relativeVelocity - normalVelocity * ccdBody->ContactNormal;

								// Dispatch to the correct form
								// static const DispatchFunc table[3] = { sSolveCCDContact<EMotionType::Static>, sSolveCCDContact<EMotionType::Kinematic>, sSolveCCDContact<EMotionType::Dynamic> }; (see JobResolveCCDContacts_table)
								JobResolveCCDContacts_table[(int)body2.GetMotionType()](body1, invM1, invI1, r1PlusU, body2, r2, ccdBody->ContactNormal, normalVelocityBias, frictionDirection, contactSettings);
							}
							else
							{
								SoftBodyMotionProperties softMp = (SoftBodyMotionProperties)body2.GetMotionProperties();
								SoftBodyShape softShape = (SoftBodyShape)body2.GetShape();

								// Convert the sub shape ID of the soft body to a face
								uint faceIdx = softShape.GetFaceIndex(ccdBody->SubShapeID2);
								ref readonly SoftBodySharedSettings.Face face = ref softMp.GetFace(faceIdx);

								// Get vertices of the face
								ref SoftBodyVertex vtx0 = ref softMp.GetVertex(face.mVertex[0]);
								ref SoftBodyVertex vtx1 = ref softMp.GetVertex(face.mVertex[1]);
								ref SoftBodyVertex vtx2 = ref softMp.GetVertex(face.mVertex[2]);

								// Inverse mass of the face
								float vtx0Mass = vtx0.InvMass > 0.0f ? 1.0f / vtx0.InvMass : 1.0e10f;
								float vtx1Mass = vtx1.InvMass > 0.0f ? 1.0f / vtx1.InvMass : 1.0e10f;
								float vtx2Mass = vtx2.InvMass > 0.0f ? 1.0f / vtx2.InvMass : 1.0e10f;
								float invM2 = 1.0f / (vtx0Mass + vtx1Mass + vtx2Mass);

								// Calculate barycentric coordinates of the contact point on the soft body's face
								float u, v, w;
								RMat44 invBody2Transform = body2.GetInverseCenterOfMassTransform();
								Vec3 localContact = (Vec3)(invBody2Transform * ccdBody->ContactPointOn2);
								ClosestPoint.GetBaryCentricCoordinates(vtx0.Position - localContact, vtx1.Position - localContact, vtx2.Position - localContact, out u, out v, out w);

								// Calculate contact point velocity for the face
								Vec3 v2 = invBody2Transform.Multiply3x3Transposed(u * vtx0.Velocity + v * vtx1.Velocity + w * vtx2.Velocity);
								float normalVelocity = (v2 - v1).Dot(ccdBody->ContactNormal);

								// Calculate velocity bias due to restitution
								float normalVelocityBias;
								if (contactSettings.CombinedRestitution > 0.0f && normalVelocity < -_physicsSettings.MinVelocityForRestitution)
									normalVelocityBias = contactSettings.CombinedRestitution * normalVelocity;
								else
									normalVelocityBias = 0.0f;

								// Calculate resulting velocity change (the math here is similar to AxisConstraintPart but without an inertia term for body 2 as we treat it as a point mass)
								Vec3 r1PlusUXN = r1PlusU.Cross(ccdBody->ContactNormal);
								Vec3 invi1R1PlusUXN = invI1.Multiply3x3(r1PlusUXN);
								float jv = r1PlusUXN.Dot(bodyMp.GetAngularVelocity()) - normalVelocity - normalVelocityBias;
								float invEffectiveMass = invM1 + invM2 + invi1R1PlusUXN.Dot(r1PlusUXN);
								float lambda = jv / invEffectiveMass;
								bodyMp.SubLinearVelocityStep((lambda * invM1) * ccdBody->ContactNormal);
								bodyMp.ClampLinearVelocity();
								bodyMp.SubAngularVelocityStep(lambda * invi1R1PlusUXN);
								bodyMp.ClampAngularVelocity();
								Vec3 deltaV2 = invBody2Transform.Multiply3x3(lambda * ccdBody->ContactNormal);
								vtx0.Velocity += deltaV2 * vtx0.InvMass;
								vtx1.Velocity += deltaV2 * vtx1.InvMass;
								vtx2.Velocity += deltaV2 * vtx2.InvMass;

								// If there's a contact listener, we need to flag this vertex as having had collision and force a contact callback.
								// Note that during the soft body update that follows this, it is likely that a new collision will be found and that this will be overwritten.
								if (_softBodyContactListener != null)
								{
									BodyID bodyId = ccdBody->BodyID1;
									Vec3 localNormal = invBody2Transform.Multiply3x3(ccdBody->ContactNormal);
									Plane contactPlane = Plane.FromPointAndNormal(localContact, localNormal);
									vtx0.MarkCCDContact(bodyId, contactPlane);
									vtx1.MarkCCDContact(bodyId, contactPlane);
									vtx2.MarkCCDContact(bodyId, contactPlane);
									softMp.RequestContactCallback();
								}
							}

							// Activate the 2nd body if it is not already active
							if (body2.IsDynamic && !body2.IsActive())
							{
								bodiesToActivate[numBodiesToActivate++] = ccdBody->BodyID2;
								if (numBodiesToActivate == JobResolveCCDContacts_cBodiesBatch)
								{
									// Batch is full, activate now
									_bodyManager.ActivateBodies(bodiesToActivate.Slice(0, numBodiesToActivate));
									numBodiesToActivate = 0;
								}
							}

						#if JPH_DEBUG_RENDERER
							if (DrawMotionQualityLinearCast)
							{
								// Draw the collision location
								RMat44 collisionTransform = body1.GetCenterOfMassTransform().PostTranslated(ccdBody->Fraction * ccdBody->DeltaPosition);
								body1.GetShape().Draw(DebugRenderer.Instance, collisionTransform, Vec3.One(), Color.Yellow, false, true);

								// Draw the collision location + slop
								RMat44 collisionTransformPlusSlop = body1.GetCenterOfMassTransform().PostTranslated(ccdBody->FractionPlusSlop * ccdBody->DeltaPosition);
								body1.GetShape().Draw(DebugRenderer.Instance, collisionTransformPlusSlop, Vec3.One(), Color.Orange, false, true);

								// Draw contact normal
								DebugRenderer.Instance.DrawArrow(ccdBody->ContactPointOn2, ccdBody->ContactPointOn2 - ccdBody->ContactNormal, Color.Yellow, 0.1f);

								// Draw post contact velocity
								DebugRenderer.Instance.DrawArrow(collisionTransform.GetTranslation(), collisionTransform.GetTranslation() + body1.GetLinearVelocity(), Color.Orange, 0.1f);
								DebugRenderer.Instance.DrawArrow(collisionTransform.GetTranslation(), collisionTransform.GetTranslation() + body1.GetAngularVelocity(), Color.Purple, 0.1f);
							}
						#endif // JPH_DEBUG_RENDERER
						}
					}

					// Update body position
					body1.AddPositionStep(ccdBody->DeltaPosition * ccdBody->FractionPlusSlop);
				}

				// Activate the requested bodies
				if (numBodiesToActivate > 0)
					_bodyManager.ActivateBodies(bodiesToActivate.Slice(0, numBodiesToActivate));
			}
			finally
			{
				tempAllocator.Free(sortedCcdBodies, numCcdBodies * (uint)sizeof(nint));
			}
		}

		// Ensure we free the CCD bodies array now, will not call the destructor!
		System.Buffers.ArrayPool<int>.Shared.Return(step.ActiveBodyToCCDBody);
		step.ActiveBodyToCCDBody = null;
		step.NumActiveBodyToCCDBody = 0;
		// temp_allocator.Free(ioStep.mCCDBodies, ioStep.mCCDBodiesCapacity * (uint)sizeof(PhysicsUpdateContext.Step.CCDBody)); (mCCDBodies is a pinned managed array, kept for the next step)
		Volatile.Write(ref _ccdBodiesCache, step.CCDBodies);
		step.CCDBodies = null;
		step.CCDBodiesCapacity = 0;
	}

	private void JobContactRemovedCallbacks(in PhysicsUpdateContext.Step step)
	{
#if JPH_ENABLE_ASSERTS
		// We don't touch any bodies
		using var grant = new BodyAccess.Grant(BodyAccess.Access.None, BodyAccess.Access.None);
#endif

		// Reset the Body::EFlags::InvalidateContactCache flag for all bodies
		_bodyManager.ValidateContactCacheForAllBodies();

		// Finalize the contact cache (this swaps the read and write versions of the contact cache)
		// Trigger all contact removed callbacks by looking at last step contact points that have not been flagged as reused
		_contactManager.FinalizeContactCacheAndCallContactPointRemovedCallbacks(Volatile.Read(ref Unsafe.AsRef(in step.NumBodyPairs)), Volatile.Read(ref Unsafe.AsRef(in step.NumManifolds)));
	}

	private unsafe void JobSolvePositionConstraints(PhysicsUpdateContext context, ref PhysicsUpdateContext.Step step)
	{
#if JPH_ENABLE_ASSERTS
		// We fix up position errors
		using var grant = new BodyAccess.Grant(BodyAccess.Access.None, BodyAccess.Access.ReadWrite);

		// Can only deactivate bodies
		using var grantActive = new BodyManager.GrantActiveBodiesAccess(false, true);
#endif

		float deltaTime = context.StepDeltaTime;
		float baumgarte = _physicsSettings.Baumgarte;
		Constraint[] activeConstraints = context.ActiveConstraints;

		// Keep a buffer of bodies that need to go to sleep in order to not constantly lock the active bodies mutex and create contention between all solving threads
		BodyID* bodiesToSleepBuffer = stackalloc BodyID[BodiesToSleep.BodiesToSleepSize];
		BodiesToSleep bodiesToSleep = new(_bodyManager, bodiesToSleepBuffer);

		try
		{
			bool checkIslands = true, checkSplitIslands = _physicsSettings.UseLargeIslandSplitter;
			for (;;)
			{
				// First try to get work from large islands
				if (checkSplitIslands)
				{
					bool firstIteration;
					uint splitIslandIndex;
					uint* constraintsBegin, constraintsEnd, contactsBegin, contactsEnd;
					switch (_largeIslandSplitter.FetchNextBatch(out splitIslandIndex, out constraintsBegin, out constraintsEnd, out contactsBegin, out contactsEnd, out firstIteration))
					{
					case LargeIslandSplitter.Status.BatchRetrieved:
						{
							// The callees of the island builder and the contact manager take the begin/end pair as a span
							Span<uint> constraints = new(constraintsBegin, (int)(constraintsEnd - constraintsBegin));
							Span<uint> contacts = new(contactsBegin, (int)(contactsEnd - contactsBegin));

							// Solve the batch
							ConstraintManager.SolvePositionConstraints(activeConstraints, constraints, deltaTime, baumgarte);
							_contactManager.SolvePositionConstraints(contacts);

							// Mark the batch as processed
							bool lastIteration, finalBatch;
							_largeIslandSplitter.MarkBatchProcessed(splitIslandIndex, constraintsBegin, constraintsEnd, contactsBegin, contactsEnd, out lastIteration, out finalBatch);

							// The final batch will update all bounds and check sleeping
							if (finalBatch)
								CheckSleepAndUpdateBounds(_largeIslandSplitter.GetIslandIndex(splitIslandIndex), context, step, ref bodiesToSleep);


							// We processed work, loop again
							continue;
						}

					case LargeIslandSplitter.Status.WaitingForBatch:
						break;

					case LargeIslandSplitter.Status.AllBatchesDone:
						checkSplitIslands = false;
						break;
					}
				}

				// If that didn't succeed try to process an island
				if (checkIslands)
				{
					// Next island
					uint islandIdx = Interlocked.Add(ref step.SolvePositionConstraintsNextIsland, 1) - 1;
					if (islandIdx >= _islandBuilder.NumIslands)
					{
						// We processed all islands, stop checking islands
						checkIslands = false;
						continue;
					}

					// Get iterators for this island
					uint* constraintsBegin, constraintsEnd, contactsBegin, contactsEnd;
					_islandBuilder.GetConstraintsInIsland(islandIdx, out constraintsBegin, out constraintsEnd);
					_islandBuilder.GetContactsInIsland(islandIdx, out contactsBegin, out contactsEnd);

					// If this island is a large island, it will be picked up as a batch and we don't need to do anything here
					uint numItems = (uint)(constraintsEnd - constraintsBegin) + (uint)(contactsEnd - contactsBegin);
					if (_physicsSettings.UseLargeIslandSplitter
						&& numItems >= LargeIslandSplitter.LargeIslandTreshold)
						continue;


					// Check if this island needs solving
					if (numItems > 0)
					{
						// Iterate
						// The callees of the island builder and the contact manager take the begin/end pair as a span
						Span<uint> constraints = new(constraintsBegin, (int)(constraintsEnd - constraintsBegin));
						Span<uint> contacts = new(contactsBegin, (int)(contactsEnd - contactsBegin));

						uint numPositionSteps = _islandBuilder.GetNumPositionSteps(islandIdx);
						for (uint positionStep = 0; positionStep < numPositionSteps; ++positionStep)
						{
							bool appliedImpulse = ConstraintManager.SolvePositionConstraints(activeConstraints, constraints, deltaTime, baumgarte);
							appliedImpulse |= _contactManager.SolvePositionConstraints(contacts);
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
			using var grant = new BodyAccess.Grant(BodyAccess.Access.None, BodyAccess.Access.Read);
		#endif

			// Get the active soft bodies
			BodyIDVector activeBodies = new();
			_bodyManager.GetActiveBodies(BodyType.SoftBody, ref activeBodies);

			// Quit if there are no active soft bodies
			if (activeBodies.Count == 0)
			{
				// Kick the next step
				if (step.StartNextStep != null && step.StartNextStep.IsValid)
					step.StartNextStep.RemoveDependency();
				return;
			}

			// Sort to get a deterministic update order
			QuickSort(CollectionsMarshal.AsSpan(activeBodies), 0, activeBodies.Count, new BodyID_Less());

			// Allocate soft body contexts
			context.NumSoftBodies = (uint)activeBodies.Count;
			context.SoftBodyUpdateContexts = System.Buffers.ArrayPool<SoftBodyUpdateContext>.Shared.Rent((int)context.NumSoftBodies);

			// Initialize soft body contexts
			for (int sbCtx = 0, sbCtxEnd = (int)context.NumSoftBodies; sbCtx < sbCtxEnd; ++sbCtx)
			{
				context.SoftBodyUpdateContexts[sbCtx] = new SoftBodyUpdateContext();
				Body body = _bodyManager.GetBody(activeBodies[sbCtx]);
				SoftBodyMotionProperties mp = (SoftBodyMotionProperties)body.GetMotionProperties();
				mp.InitializeUpdateContext(context.StepDeltaTime, body, this, context.SoftBodyUpdateContexts[sbCtx]);
			}
		}

		// We're ready to collide the first soft body
		Volatile.Write(ref context.SoftBodyToCollide, 0);

		// Determine number of jobs to spawn
		int numSoftBodyJobs = context.GetMaxConcurrency();

		// ioStep is a ref parameter and cannot be captured by the lambdas below, so each lambda binds it again from its index in the context
		int stepIndex = GetStepIndex(context, ref step);

		// Create finalize job
		step.SoftBodyFinalize = context.JobSystem.CreateJob("SoftBodyFinalize", ColorSoftBodyFinalize, () =>
		{
			ref PhysicsUpdateContext.Step ioStep = ref CollectionsMarshal.AsSpan(context.Steps)[stepIndex];
			context.PhysicsSystem.JobSoftBodyFinalize(context);

			// Kick the next step
			if (ioStep.StartNextStep != null && ioStep.StartNextStep.IsValid)
				ioStep.StartNextStep.RemoveDependency();
		}, (uint)numSoftBodyJobs); // depends on: soft body simulate
		context.Barrier.AddJob(step.SoftBodyFinalize);

		// Create simulate jobs
		step.SoftBodySimulate.resize(numSoftBodyJobs);
		for (int i = 0; i < numSoftBodyJobs; ++i)
		{
			int iValue = i; // The source lambda captures i by value
			step.SoftBodySimulate[i] = context.JobSystem.CreateJob("SoftBodySimulate", ColorSoftBodySimulate, () =>
				{
					ref PhysicsUpdateContext.Step ioStep = ref CollectionsMarshal.AsSpan(context.Steps)[stepIndex];
					ioStep.Context.PhysicsSystem.JobSoftBodySimulate(ioStep.Context, (uint)iValue);

					ioStep.SoftBodyFinalize.RemoveDependency();
				}, (uint)numSoftBodyJobs); // depends on: soft body collide
		}
		context.Barrier.AddJobs(step.SoftBodySimulate.AsSpan());

		// Create collision jobs
		step.SoftBodyCollide.resize(numSoftBodyJobs);
		for (int i = 0; i < numSoftBodyJobs; ++i)
			step.SoftBodyCollide[i] = context.JobSystem.CreateJob("SoftBodyCollide", ColorSoftBodyCollide, () =>
				{
					ref PhysicsUpdateContext.Step ioStep = ref CollectionsMarshal.AsSpan(context.Steps)[stepIndex];
					context.PhysicsSystem.JobSoftBodyCollide(context);

					foreach (JobHandle h in ioStep.SoftBodySimulate)
						h.RemoveDependency();
				}); // depends on: nothing
		context.Barrier.AddJobs(step.SoftBodyCollide.AsSpan());
	}

	private void JobSoftBodyCollide(PhysicsUpdateContext context)
	{
#if JPH_ENABLE_ASSERTS
		// Reading rigid body positions and velocities
		using var grant = new BodyAccess.Grant(BodyAccess.Access.Read, BodyAccess.Access.Read);
#endif

		for (;;)
		{
			// Fetch the next soft body
			uint sbIdx = Interlocked.Add(ref context.SoftBodyToCollide, 1) - 1;
			if (sbIdx >= context.NumSoftBodies)
				break;

			// Do a broadphase check
			SoftBodyUpdateContext sbCtx = context.SoftBodyUpdateContexts[sbIdx];
			sbCtx.MotionProperties.DetermineCollidingShapes(sbCtx, this, GetBodyLockInterfaceNoLock());
		}
	}

	private void JobSoftBodySimulate(PhysicsUpdateContext context, uint threadIndex)
	{
#if JPH_ENABLE_ASSERTS
		// Updating velocities of soft bodies, allow the contact listener to read the soft body state
		using var grant = new BodyAccess.Grant(BodyAccess.Access.ReadWrite, BodyAccess.Access.Read);
#endif

		// Calculate at which body we start to distribute the workload across the threads
		uint numSoftBodies = context.NumSoftBodies;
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
				SoftBodyUpdateContext sbCtx = context.SoftBodyUpdateContexts[(startIdx + i) % numSoftBodies];

				// To avoid trashing the cache too much, we prefer to stick to one soft body until we cannot progress it any further
				uint sbStatus;
				do
				{
					sbStatus = (uint)sbCtx.MotionProperties.ParallelUpdate(sbCtx, _physicsSettings);
					status |= sbStatus;
				} while (sbStatus == (uint)SoftBodyMotionProperties.Status.DidWork);
			}

			// If we didn't perform any work, yield the thread so that something else can run
			if ((status & (uint)SoftBodyMotionProperties.Status.DidWork) == 0)
			{
				Thread.Yield();
			}
		}
		while (status != (uint)SoftBodyMotionProperties.Status.Done);
	}

	private const int JobSoftBodyFinalize_cBodiesBatch = 64;

	private void JobSoftBodyFinalize(PhysicsUpdateContext context)
	{
#if JPH_ENABLE_ASSERTS
		// Updating rigid body velocities and soft body positions / velocities
		using var grant = new BodyAccess.Grant(BodyAccess.Access.ReadWrite, BodyAccess.Access.ReadWrite);

		// Can activate and deactivate bodies
		using var grantActive = new BodyManager.GrantActiveBodiesAccess(true, true);
#endif

		Span<BodyID> bodiesToUpdateBounds = stackalloc BodyID[JobSoftBodyFinalize_cBodiesBatch];
		int numBodiesToUpdateBounds = 0;
		Span<BodyID> bodiesToPutToSleep = stackalloc BodyID[JobSoftBodyFinalize_cBodiesBatch];
		int numBodiesToPutToSleep = 0;

		for (int sbCtxIdx = 0, sbCtxEnd = (int)context.NumSoftBodies; sbCtxIdx < sbCtxEnd; ++sbCtxIdx)
		{
			SoftBodyUpdateContext sbCtx = context.SoftBodyUpdateContexts[sbCtxIdx];

			// Apply the rigid body velocity deltas
			sbCtx.MotionProperties.UpdateRigidBodyVelocities(sbCtx, BodyInterfaceNoLock);

			// Update the position
			sbCtx.Body.SetPositionAndRotationInternal(sbCtx.Body.GetPosition() + sbCtx.DeltaPosition, sbCtx.Body.GetRotation(), false);

			BodyID id = sbCtx.Body.ID;
			bodiesToUpdateBounds[numBodiesToUpdateBounds++] = id;
			if (numBodiesToUpdateBounds == JobSoftBodyFinalize_cBodiesBatch)
			{
				// Buffer full, flush now
				_broadPhase.NotifyBodiesAABBChanged(bodiesToUpdateBounds.Slice(0, numBodiesToUpdateBounds), false);
				numBodiesToUpdateBounds = 0;
			}

			if (sbCtx.CanSleep == CanSleep.CanSleep)
			{
				// This body should go to sleep
				bodiesToPutToSleep[numBodiesToPutToSleep++] = id;
				if (numBodiesToPutToSleep == JobSoftBodyFinalize_cBodiesBatch)
				{
					_bodyManager.DeactivateBodies(bodiesToPutToSleep.Slice(0, numBodiesToPutToSleep));
					numBodiesToPutToSleep = 0;
				}
			}
		}

		// Notify change bounds on requested bodies
		if (numBodiesToUpdateBounds > 0)
			_broadPhase.NotifyBodiesAABBChanged(bodiesToUpdateBounds.Slice(0, numBodiesToUpdateBounds), false);

		// Notify bodies to go to sleep
		if (numBodiesToPutToSleep > 0)
			_bodyManager.DeactivateBodies(bodiesToPutToSleep.Slice(0, numBodiesToPutToSleep));

		// Free soft body contexts
		System.Buffers.ArrayPool<SoftBodyUpdateContext>.Shared.Return(context.SoftBodyUpdateContexts);
	}

	/// <summary>
	/// Tries to spawn a new FindCollisions job if max concurrency hasn't been reached yet
	/// </summary>
	private void TrySpawnJobFindCollisions(ref PhysicsUpdateContext.Step step)
	{
		// Get how many jobs we can spawn and check if we can spawn more
		uint maxJobs = (uint)step.BodyPairQueues.Count;
		if (CountBits(Volatile.Read(ref step.ActiveFindCollisionJobs)) >= maxJobs)
			return;

		// Count how many body pairs we have waiting
		uint numBodyPairs = 0;
		foreach (ref readonly PhysicsUpdateContext.BodyPairQueue queue in step.BodyPairQueues.AsSpan())
			numBodyPairs += Volatile.Read(ref Unsafe.AsRef(in queue.WriteIdx)) - Volatile.Read(ref Unsafe.AsRef(in queue.ReadIdx));

		// Count how many active bodies we have waiting
		uint numActiveBodies = _bodyManager.GetNumActiveBodies(BodyType.RigidBody) - Volatile.Read(ref step.ActiveBodyReadIdx);

		// Calculate how many jobs we would like
		uint desiredNumJobs = (maxJobs < (numBodyPairs + NarrowPhaseBatchSize - 1) / NarrowPhaseBatchSize + (numActiveBodies + ActiveBodiesBatchSize - 1) / ActiveBodiesBatchSize ? maxJobs : (numBodyPairs + NarrowPhaseBatchSize - 1) / NarrowPhaseBatchSize + (numActiveBodies + ActiveBodiesBatchSize - 1) / ActiveBodiesBatchSize);

		for (;;)
		{
			// Get the bit mask of active jobs and see if we can spawn more
			uint currentActiveJobs = Volatile.Read(ref step.ActiveFindCollisionJobs);
			uint jobIndex = CountTrailingZeros(~currentActiveJobs);
			if (jobIndex >= desiredNumJobs)
				break;

			// Try to claim the job index
			uint jobMask = (uint)1 << (int)jobIndex;
			uint prevValue = Interlocked.Or(ref step.ActiveFindCollisionJobs, jobMask);
			if ((prevValue & jobMask) == 0)
			{
				// Add dependencies from the find collisions job to the next jobs
				step.UpdateBroadphaseFinalize.AddDependency();
				step.FinalizeIslands.AddDependency();

				// Start the job
				// ioStep is a ref parameter and cannot be captured by the lambda below, so the lambda binds it again from its index in the context
				PhysicsUpdateContext stepContext = step.Context;
				int stepIndex = GetStepIndex(stepContext, ref step);
				JobHandle job = step.Context.JobSystem.CreateJob("FindCollisions", ColorFindCollisions, () =>
					{
						ref PhysicsUpdateContext.Step ioStep = ref CollectionsMarshal.AsSpan(stepContext.Steps)[stepIndex];
						ioStep.Context.PhysicsSystem.JobFindCollisions(ref ioStep, (int)jobIndex);
					});

				// Add the job to the job barrier so the main updating thread can execute the job too
				step.Context.Barrier.AddJob(job);

				// Spawn only 1 extra job at a time
				return;
			}
		}
	}



	// A temporary structure that allows us to keep track of the all manifolds between this body pair
	private struct ProcessBodyPair_MyManifold
	{
		// Members of ContactManifold
		/// <summary>
		/// Swaps shape 1 and 2
		/// </summary>
		public readonly ContactManifold SwapShapes() => new ContactManifold { BaseOffset = BaseOffset, WorldSpaceNormal = -WorldSpaceNormal, PenetrationDepth = PenetrationDepth, SubShapeID1 = SubShapeID2, SubShapeID2 = SubShapeID1, RelativeContactPointsOn1 = RelativeContactPointsOn2, RelativeContactPointsOn2 = RelativeContactPointsOn1 };

		/// <summary>
		/// Access to the world space contact positions
		/// </summary>
		public readonly RVec3 GetWorldSpaceContactPointOn1(uint index) => BaseOffset + RelativeContactPointsOn1[index];

		/// <summary>
		/// Access to the world space contact positions
		/// </summary>
		public readonly RVec3 GetWorldSpaceContactPointOn2(uint index) => BaseOffset + RelativeContactPointsOn2[index];

		/// <summary>
		/// Offset to which all the contact points are relative
		/// </summary>
		public RVec3 BaseOffset;

		/// <summary>
		/// Normal for this manifold, direction along which to move body 2 out of collision along the shortest path
		/// </summary>
		public Vec3 WorldSpaceNormal;

		/// <summary>
		/// Penetration depth (move shape 2 by this distance to resolve the collision). If this value is negative, this is a speculative contact point and may not actually result in a velocity change as during solving the bodies may not actually collide.
		/// </summary>
		public float PenetrationDepth;

		/// <summary>
		/// Sub shapes that formed this manifold (note that when multiple manifolds are combined because they're coplanar, we lose some information here because we only keep track of one sub shape pair that we encounter, see description at Body::SetUseManifoldReduction)
		/// </summary>
		public SubShapeID SubShapeID1;

		public SubShapeID SubShapeID2;

		/// <summary>
		/// Contact points on the surface of shape 1 relative to BaseOffset.
		/// </summary>
		public ContactPoints RelativeContactPointsOn1;

		/// <summary>
		/// Contact points on the surface of shape 2 relative to BaseOffset. If there's no penetration, this will be the same as RelativeContactPointsOn1. If there is penetration they will be different.
		/// </summary>
		public ContactPoints RelativeContactPointsOn2;

		public static implicit operator ContactManifold(in ProcessBodyPair_MyManifold value) => new ContactManifold { BaseOffset = value.BaseOffset, WorldSpaceNormal = value.WorldSpaceNormal, PenetrationDepth = value.PenetrationDepth, SubShapeID1 = value.SubShapeID1, SubShapeID2 = value.SubShapeID2, RelativeContactPointsOn1 = value.RelativeContactPointsOn1, RelativeContactPointsOn2 = value.RelativeContactPointsOn2 };

		// Members of MyManifold
		public Vec3 FirstWorldSpaceNormal;
	}

	// Create collector
	private class ProcessBodyPair_ReductionCollideShapeCollector : CollideShapeCollector
	{
		public ProcessBodyPair_ReductionCollideShapeCollector(PhysicsSystem system, Body body1, Body body2)
		{
			mSystem = system;
			Body1 = body1;
			Body2 = body2;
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
			Body1 = body1;
			Body2 = body2;
			ValidateBodyPair = true;
			// Perf: MyManifold is unmanaged, so only the size is reset; manifolds beyond the size are never read
			Manifolds.InitUninitialized();
		}

		// Perf: drops the references so a collector kept by the state keeps nothing alive
		public void ClearReferences()
		{
			// Perf: mSystem is not cleared, the state belongs to a job of that system; the context is never set, see Reinitialize
			Body1 = null!;
			Body2 = null!;
		}

		public override void AddHit(in CollideShapeResult result)
		{
			// The first body should be the one with the highest motion type
			JPH.Assert(Body1.GetMotionType() >= Body2.GetMotionType());
			JPH.Assert(!ShouldEarlyOut());

			// Test if we want to accept this hit
			if (ValidateBodyPair)
			{
				switch (mSystem._contactManager.ValidateContactPoint(Body1, Body2, Body1.GetCenterOfMassPosition(), result))
				{
				case ValidateResult.AcceptContact:
					// We're just accepting this one, nothing to do
					break;

				case ValidateResult.AcceptAllContactsForThisBodyPair:
					// Accept and stop calling the validate callback
					ValidateBodyPair = false;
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
			Vec3 worldSpaceNormal = result.PenetrationAxis.Normalized();

			// Check if we can add it to an existing manifold
			int manifold;
			float contactNormalCosMaxDeltaRot = mSystem._physicsSettings.ContactNormalCosMaxDeltaRotation;
			for (manifold = 0; manifold != (int)Manifolds.size(); ++manifold)
				if (worldSpaceNormal.Dot(Manifolds[manifold].FirstWorldSpaceNormal) >= contactNormalCosMaxDeltaRot)
				{
					// Update average normal
					Manifolds[manifold].WorldSpaceNormal += worldSpaceNormal;
					Manifolds[manifold].PenetrationDepth = (Manifolds[manifold].PenetrationDepth < result.PenetrationDepth ? result.PenetrationDepth : Manifolds[manifold].PenetrationDepth);
					break;
				}
			if (manifold == (int)Manifolds.size())
			{
				// Check if array is full
				if (Manifolds.size() == Manifolds.capacity())
				{
					// Full, find manifold with least amount of penetration
					manifold = 0;
					for (int m = 0 + 1; m < (int)Manifolds.size(); ++m)
						if (Manifolds[m].PenetrationDepth < Manifolds[manifold].PenetrationDepth)
							manifold = m;

					// If this contacts penetration is smaller than the smallest manifold, we skip this contact
					if (result.PenetrationDepth < Manifolds[manifold].PenetrationDepth)
						return;

					// Replace the manifold
					// Perf: every field of the aggregate is assigned in place; the contact point arrays are set to size 0 without clearing
					// their (unmanaged) storage, as the C++ { } does. A temporary would be zeroed and copied (2 KB each way).
					InitManifold(ref Manifolds[manifold], Body1.GetCenterOfMassPosition(), worldSpaceNormal, result.PenetrationDepth, result.SubShapeID1, result.SubShapeID2);
				}
				else
				{
					// Not full, create new manifold
					// Perf: constructed in place in the new slot, see InitManifold
					InitManifold(ref Manifolds.emplace_back_uninitialized(), Body1.GetCenterOfMassPosition(), worldSpaceNormal, result.PenetrationDepth, result.SubShapeID1, result.SubShapeID2);
					manifold = (int)Manifolds.size() - 1;
				}
			}

			// Determine contact points
			ref readonly PhysicsSettings settings = ref mSystem._physicsSettings;
			ManifoldBetweenTwoFaces(result.ContactPointOn1, result.ContactPointOn2, result.PenetrationAxis, settings.SpeculativeContactDistance + settings.ManifoldTolerance, result.Shape1Face, result.Shape2Face, ref Manifolds[manifold].RelativeContactPointsOn1, ref Manifolds[manifold].RelativeContactPointsOn2
#if JPH_DEBUG_RENDERER
				, Body1.GetCenterOfMassPosition()
#endif
				);

			// Prune if we have more than 32 points (this means we could run out of space in the next iteration)
			if (Manifolds[manifold].RelativeContactPointsOn1.size() > 32)
				PruneContactPoints(Manifolds[manifold].FirstWorldSpaceNormal, ref Manifolds[manifold].RelativeContactPointsOn1, ref Manifolds[manifold].RelativeContactPointsOn2
#if JPH_DEBUG_RENDERER
					, Manifolds[manifold].BaseOffset
#endif
					);
		}

		// Perf: assigns every field of { { baseOffset, normal, penetrationDepth, subShapeID1, subShapeID2, { }, { } }, normal }
		// in place. MyManifold is unmanaged and every field is written, only the contact point storage above size 0 stays uninitialised.
		private static void InitManifold(ref ProcessBodyPair_MyManifold manifold, RVec3 baseOffset, Vec3 normal, float penetrationDepth, SubShapeID subShapeID1, SubShapeID subShapeID2)
		{
			manifold.BaseOffset = baseOffset;
			manifold.WorldSpaceNormal = normal;
			manifold.PenetrationDepth = penetrationDepth;
			manifold.SubShapeID1 = subShapeID1;
			manifold.SubShapeID2 = subShapeID2;
			manifold.RelativeContactPointsOn1.InitUninitialized();
			manifold.RelativeContactPointsOn2.InitUninitialized();
			manifold.FirstWorldSpaceNormal = normal;
		}

		public PhysicsSystem mSystem;
		public Body Body1;
		public Body Body2;
		public bool ValidateBodyPair = true;
		// Perf: no initializer. The memory of a new object is zero, which is the empty state (size 0) the C++ default constructor gives;
		// `= new StaticArray<..., Storage_32<...>>()` would build a 67 KB temporary and copy it into the field.
		public StaticArray<ProcessBodyPair_MyManifold, Storage_32<ProcessBodyPair_MyManifold>> Manifolds;
	}

	// Create collector
	private class ProcessBodyPair_NonReductionCollideShapeCollector : CollideShapeCollector
	{
		public unsafe ProcessBodyPair_NonReductionCollideShapeCollector(PhysicsSystem system, ContactConstraintManager.ContactAllocator contactAllocator, Body body1, Body body2, void* pairHandle)
		{
			mSystem = system;
			ContactAllocator = contactAllocator;
			Body1 = body1;
			Body2 = body2;
			BodyPairHandle = pairHandle;
		}

		// Perf: locals are not zeroed on entry; the manifold is written before it is read, see below, and every other local is written before it is read
		[System.Runtime.CompilerServices.SkipLocalsInit]
		public override unsafe void AddHit(in CollideShapeResult result)
		{
			// The first body should be the one with the highest motion type
			JPH.Assert(Body1.GetMotionType() >= Body2.GetMotionType());
			JPH.Assert(!ShouldEarlyOut());

			// Test if we want to accept this hit
			if (ValidateBodyPair)
			{
				switch (mSystem._contactManager.ValidateContactPoint(Body1, Body2, Body1.GetCenterOfMassPosition(), result))
				{
				case ValidateResult.AcceptContact:
					// We're just accepting this one, nothing to do
					break;

				case ValidateResult.AcceptAllContactsForThisBodyPair:
					// Accept and stop calling the validate callback
					ValidateBodyPair = false;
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
			manifold.RelativeContactPointsOn1.InitUninitialized();
			manifold.RelativeContactPointsOn2.InitUninitialized();
			manifold.BaseOffset = Body1.GetCenterOfMassPosition();
			ref readonly PhysicsSettings settings = ref mSystem._physicsSettings;
			ManifoldBetweenTwoFaces(result.ContactPointOn1, result.ContactPointOn2, result.PenetrationAxis, settings.SpeculativeContactDistance + settings.ManifoldTolerance, result.Shape1Face, result.Shape2Face, ref manifold.RelativeContactPointsOn1, ref manifold.RelativeContactPointsOn2
#if JPH_DEBUG_RENDERER
				, manifold.BaseOffset
#endif
				);

			// Calculate normal
			manifold.WorldSpaceNormal = result.PenetrationAxis.Normalized();

			// Store penetration depth
			manifold.PenetrationDepth = result.PenetrationDepth;

			// Prune if we have more than 4 points
			if (manifold.RelativeContactPointsOn1.size() > 4)
				PruneContactPoints(manifold.WorldSpaceNormal, ref manifold.RelativeContactPointsOn1, ref manifold.RelativeContactPointsOn2
#if JPH_DEBUG_RENDERER
					, manifold.BaseOffset
#endif
					);

			// Set other properties
			manifold.SubShapeID1 = result.SubShapeID1;
			manifold.SubShapeID2 = result.SubShapeID2;

			// Actually add the contact points to the manager
			mSystem._contactManager.AddContactConstraint(ContactAllocator, ref LinkAndActivateBodies, BodyPairHandle, Body1, Body2, manifold);
		}

		public PhysicsSystem mSystem;
		public ContactConstraintManager.ContactAllocator ContactAllocator;
		public Body Body1;
		public Body Body2;
		public unsafe void* BodyPairHandle;
		public bool ValidateBodyPair = true;
		public bool LinkAndActivateBodies = true;
	}

	/// <summary>
	/// Perf: the reusable objects ProcessBodyPair needs for one pair. The C++ has them on the stack; here they are classes, so each job keeps
	/// one of each in its body pair callback (or job local) and passes the state in, which avoids a thread static lookup per body pair.
	/// Acquire takes the object out of its slot while it is in use (a nested call allocates a fresh one) and puts it into the state
	/// the constructor gives; Release returns it, dropping its references.
	/// </summary>
	[ThreadStatic] private static ProcessBodyPair_State? t_pairState;

	private sealed class ProcessBodyPair_State
	{
		// Perf: the slots keep their object for good and a flag says whether it is in use. Taking the object out of the slot and putting it back is
		// a reference store into a heap object, a write barrier call each time; a flag is a plain byte store. The helpers are inlined into
		// ProcessBodyPair, which the source's stack objects cost nothing in.
		[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
		public ProcessBodyPair_ReductionCollideShapeCollector AcquireCollector(PhysicsSystem system, Body body1, Body body2)
		{
			ProcessBodyPair_ReductionCollideShapeCollector? collector = _collector;
			if (collector == null)
			{
				// First use: the object stays in the slot, in use
				collector = new ProcessBodyPair_ReductionCollideShapeCollector(system, body1, body2);
				_collector = collector;
				_collectorInUse = true;
				return collector;
			}
			if (_collectorInUse)
				return new ProcessBodyPair_ReductionCollideShapeCollector(system, body1, body2); // nested call
			_collectorInUse = true;
			collector.Reinitialize(system, body1, body2);
			return collector;
		}

		[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
		public void Release(ProcessBodyPair_ReductionCollideShapeCollector collector)
		{
			collector.ClearReferences();
			// A collector from a nested call is not the one in the slot and is dropped
			if (ReferenceEquals(collector, _collector))
				_collectorInUse = false;
		}

		[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
		public SimShapeFilterWrapper AcquireShapeFilter(SimShapeFilter? filter, Body body1)
		{
			SimShapeFilterWrapper? wrapper = _shapeFilter;
			if (wrapper == null)
			{
				wrapper = new SimShapeFilterWrapper(filter, body1);
				_shapeFilter = wrapper;
				_shapeFilterInUse = true;
				return wrapper;
			}
			if (_shapeFilterInUse)
				return new SimShapeFilterWrapper(filter, body1); // nested call
			_shapeFilterInUse = true;
			wrapper.Reinitialize(filter, body1);
			return wrapper;
		}

		[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
		public void Release(SimShapeFilterWrapper wrapper)
		{
			wrapper.ClearReferences();
			if (ReferenceEquals(wrapper, _shapeFilter))
				_shapeFilterInUse = false;
		}

		private ProcessBodyPair_ReductionCollideShapeCollector? _collector;
		private SimShapeFilterWrapper? _shapeFilter;
		private bool _collectorInUse;
		private bool _shapeFilterInUse;
	}

	/// <summary>
	/// Process narrow phase for a single body pair
	/// </summary>
	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
	private unsafe void ProcessBodyPair(ContactConstraintManager.ContactAllocator contactAllocator, in BodyPair bodyPair, ProcessBodyPair_State state)
	{
		// Fetch body pair
		Body body1 = _bodyManager.GetBody(bodyPair.BodyA);
		Body body2 = _bodyManager.GetBody(bodyPair.BodyB);
		JPH.Assert(body1.IsActive());

		// Validates that a body that is sleeping has zero velocity.
#if JPH_ENABLE_ASSERTS
		body2.ValidateMotion();
#endif

		// Check for soft bodies
		if (body2.IsSoftBody)
		{
			// If the 2nd body is a soft body and not active, we activate it now
			if (!body2.IsActive())
				_bodyManager.ActivateBodies(new ReadOnlySpan<BodyID>(in bodyPair.BodyB));

			// Soft body processing is done later in the pipeline
			return;
		}

		// Ensure that body1 has the higher motion type (i.e. dynamic trumps kinematic), this ensures that we do the collision detection in the space of a moving body,
		// which avoids accuracy problems when testing a very large static object against a small dynamic object
		// Ensure that body1 id < body2 id when motion types are the same.
		if (body1.GetMotionType() < body2.GetMotionType()
			|| (body1.GetMotionType() == body2.GetMotionType() && bodyPair.BodyB < bodyPair.BodyA))
			(body1, body2) = (body2, body1);

		// Check if the contact points from the previous frame are reusable and if so copy them
		bool pairHandled = false;
		if (_physicsSettings.UseBodyPairContactCache && !(body1.IsCollisionCacheInvalid() || body2.IsCollisionCacheInvalid()))
			_contactManager.GetContactsFromCache(contactAllocator, body1, body2, out pairHandled);

		// If the cache hasn't handled this body pair do actual collision detection
		if (!pairHandled)
		{

			// Create entry in the cache for this body pair
			// Needs to happen irrespective if we found a collision or not (we want to remember that no collision was found too)
			void* bodyPairHandle = _contactManager.AddBodyPair(contactAllocator, body1, body2);
			if (bodyPairHandle == null)
				return; // Out of cache space

			// Create the query settings
			CollideShapeSettings settings = new();
			settings.CollectFacesMode = CollectFacesMode.CollectFaces;
			settings.ActiveEdgeMode = _physicsSettings.CheckActiveEdges ? ActiveEdgeMode.CollideOnlyWithActive : ActiveEdgeMode.CollideWithAll;
			settings.MaxSeparationDistance = body1.IsSensor() || body2.IsSensor() ? 0.0f : _physicsSettings.SpeculativeContactDistance;
			settings.ActiveEdgeMovementDirection = body1.GetLinearVelocity() - body2.GetLinearVelocity();
			settings.InternalEdgeRemovalVertexToleranceSq = _physicsSettings.InternalEdgeRemovalVertexToleranceSq;

			// Create shape filter
			// Perf: reused per-thread instance instead of a new wrapper and default filter per body pair, see sAcquire
			SimShapeFilterWrapper shapeFilter = state.AcquireShapeFilter(_simShapeFilter, body1);
			shapeFilter.SetBody2(body2);

			// Get transforms relative to body1
			RVec3 offset = body1.GetCenterOfMassPosition();
			Mat44 transform1 = Mat44.Rotation(body1.GetRotation());
			Mat44 transform2 = body2.GetCenterOfMassTransform().PostTranslated(-offset).ToMat44();

			if (_physicsSettings.UseManifoldReduction				// Check global flag
				&& body1.GetUseManifoldReductionWithBody(body2))	// Check body flag
			{
				// Version WITH contact manifold reduction

				// Perf: reused per-thread instance instead of a new 67 KB object per body pair, see sAcquire
				ProcessBodyPair_ReductionCollideShapeCollector collector = state.AcquireCollector(this, body1, body2);

				// Perform collision detection between the two shapes
				// Perf: the C++ std::function holds the default function and the call is cheap; a C# delegate to a static method goes through a thunk, so call the default directly
				if (_simCollideBodyVsBodyIsDefault)
					DefaultSimCollideBodyVsBody(body1, body2, transform1, transform2, ref settings, collector, shapeFilter.Filter);
				else
					_simCollideBodyVsBody(body1, body2, transform1, transform2, ref settings, collector, shapeFilter.Filter);

				// Add the contacts
				bool linkAndActivateBodies = true;
				// The source modifies the manifolds through a reference to their base type ContactManifold. The base members are repeated in the derived struct, which is modified in place and converted when passed on
				foreach (ref ProcessBodyPair_MyManifold manifold in collector.Manifolds.AsSpan())
				{
					// Normalize the normal (is a sum of all normals from merged manifolds)
					manifold.WorldSpaceNormal = manifold.WorldSpaceNormal.Normalized();

					// If we still have too many points, prune them now
					if (manifold.RelativeContactPointsOn1.size() > 4)
						PruneContactPoints(manifold.WorldSpaceNormal, ref manifold.RelativeContactPointsOn1, ref manifold.RelativeContactPointsOn2
#if JPH_DEBUG_RENDERER
							, manifold.BaseOffset
#endif
							);

					// Actually add the contact points to the manager
					// Perf: the C++ passes the MyManifold as a reference to its ContactManifold base. MyManifold starts with exactly the
					// fields of ContactManifold in the same order (both unmanaged, sequential layout), so it is viewed as one in place
					// instead of being converted into a 2 KB temporary.
					JPH.Assert(System.Runtime.CompilerServices.Unsafe.ByteOffset(ref System.Runtime.CompilerServices.Unsafe.As<ProcessBodyPair_MyManifold, byte>(ref manifold), ref System.Runtime.CompilerServices.Unsafe.As<ContactPoints, byte>(ref manifold.RelativeContactPointsOn2))
						== System.Runtime.CompilerServices.Unsafe.ByteOffset(ref System.Runtime.CompilerServices.Unsafe.As<ProcessBodyPair_MyManifold, byte>(ref manifold), ref System.Runtime.CompilerServices.Unsafe.As<ContactPoints, byte>(ref System.Runtime.CompilerServices.Unsafe.As<ProcessBodyPair_MyManifold, ContactManifold>(ref manifold).RelativeContactPointsOn2)));
					_contactManager.AddContactConstraint(contactAllocator, ref linkAndActivateBodies, bodyPairHandle, body1, body2, System.Runtime.CompilerServices.Unsafe.As<ProcessBodyPair_MyManifold, ContactManifold>(ref manifold));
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
				if (_simCollideBodyVsBodyIsDefault)
					DefaultSimCollideBodyVsBody(body1, body2, transform1, transform2, ref settings, collector, shapeFilter.Filter);
				else
					_simCollideBodyVsBody(body1, body2, transform1, transform2, ref settings, collector, shapeFilter.Filter);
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
		public const int BodiesToSleepSize = 512;
		public const int MaxBodiesToPutInBuffer = 128;

		public BodiesToSleep(BodyManager bodyManager, BodyID* bodiesToSleepBuffer)
		{
			_bodyManager = bodyManager;
			_bodiesToSleepBuffer = bodiesToSleepBuffer;
			_bodiesToSleepCur = bodiesToSleepBuffer;
		}

		public readonly void Dispose()
		{
			// Flush the bodies to sleep buffer
			int numBodiesInBuffer = (int)(_bodiesToSleepCur - _bodiesToSleepBuffer);
			if (numBodiesInBuffer > 0)
				_bodyManager.DeactivateBodies(new ReadOnlySpan<BodyID>(_bodiesToSleepBuffer, numBodiesInBuffer));
		}

		public void PutToSleep(BodyID* begin, BodyID* end)
		{
			int numBodiesToSleep = (int)(end - begin);
			if (numBodiesToSleep > MaxBodiesToPutInBuffer)
			{
				// Too many bodies, deactivate immediately
				_bodyManager.DeactivateBodies(new ReadOnlySpan<BodyID>(begin, numBodiesToSleep));
			}
			else
			{
				// Check if there's enough space in the bodies to sleep buffer
				int numBodiesInBuffer = (int)(_bodiesToSleepCur - _bodiesToSleepBuffer);
				if (numBodiesInBuffer + numBodiesToSleep > BodiesToSleepSize)
				{
					// Flush the bodies to sleep buffer
					_bodyManager.DeactivateBodies(new ReadOnlySpan<BodyID>(_bodiesToSleepBuffer, numBodiesInBuffer));
					_bodiesToSleepCur = _bodiesToSleepBuffer;
				}

				// Copy the bodies in the buffer
				new ReadOnlySpan<BodyID>(begin, numBodiesToSleep).CopyTo(new Span<BodyID>(_bodiesToSleepCur, numBodiesToSleep));
				_bodiesToSleepCur += numBodiesToSleep;
			}
		}

		private readonly BodyManager _bodyManager;
		private readonly BodyID* _bodiesToSleepBuffer;
		private BodyID* _bodiesToSleepCur;
	}

	/// <summary>
	/// Called at the end of JobSolveVelocityConstraints to check if bodies need to go to sleep and to update their bounding box in the broadphase
	/// </summary>
	private unsafe void CheckSleepAndUpdateBounds(uint islandIndex, PhysicsUpdateContext context, in PhysicsUpdateContext.Step step, ref BodiesToSleep bodiesToSleep)
	{
		// Get the bodies that belong to this island
		BodyID* bodiesBegin, bodiesEnd;
		_islandBuilder.GetBodiesInIsland(islandIndex, out bodiesBegin, out bodiesEnd);

		// Only check sleeping in the last step
		// Also resets force and torque used during the apply gravity phase
		if (step.IsLast)
		{
			// static_assert(int(ECanSleep::CannotSleep) == 0 && int(ECanSleep::CanSleep) == 1, "Loop below makes this assumption");
			int allCanSleep = _physicsSettings.AllowSleeping ? (int)CanSleep.CanSleep : (int)CanSleep.CannotSleep;

			float timeBeforeSleep = _physicsSettings.TimeBeforeSleep;
			float maxMovement = _physicsSettings.PointVelocitySleepThreshold * timeBeforeSleep;

			for (BodyID* bodyId = bodiesBegin; bodyId < bodiesEnd; ++bodyId)
			{
				Body body = _bodyManager.GetBody(*bodyId);

				// Update bounding box
				body.CalculateWorldSpaceBoundsInternal();

				// Update sleeping
				allCanSleep &= (int)body.UpdateSleepStateInternal(context.StepDeltaTime, maxMovement, timeBeforeSleep);

				// Reset force and torque
				MotionProperties mp = body.GetMotionProperties();
				mp.ResetForce();
				mp.ResetTorque();
			}

			// If all bodies indicate they can sleep we can deactivate them
			if (allCanSleep == (int)CanSleep.CanSleep)
				bodiesToSleep.PutToSleep(bodiesBegin, bodiesEnd);
		}
		else
		{
			// Update bounding box only for all other steps
			for (BodyID* bodyId = bodiesBegin; bodyId < bodiesEnd; ++bodyId)
			{
				Body body = _bodyManager.GetBody(*bodyId);
				body.CalculateWorldSpaceBoundsInternal();
			}
		}

		// Notify broadphase of changed objects
		// Note: Shuffles the BodyID's around!!!
		_broadPhase.NotifyBodiesAABBChanged(new Span<BodyID>(bodiesBegin, (int)(bodiesEnd - bodiesBegin)), false);
	}

	/// <summary>
	/// Helper function that solves the velocity of a CCD contact
	/// </summary>
	private static void SolveCCDContact(Body body1, float invM1, Mat44 invI1, Vec3 r1PlusU, Body body2, Vec3 r2, Vec3 contactNormal, float normalVelocityBias, Vec3 frictionDirection, in ContactSettings contactSettings, MotionType Type2)
	{
		MotionProperties bodyMp = body1.GetMotionProperties();

		// Get inverse mass of body 2
		float invM2;
		Mat44 invI2;
		if (Type2 == MotionType.Dynamic)
		{
			invM2 = contactSettings.InvMassScale2 * body2.MotionPropertiesUnchecked.InverseMassUnchecked;
			invI2 = contactSettings.InvInertiaScale2 * body2.GetInverseInertia();
		}
		else
		{
			invM2 = 0.0f;
			invI2 = Mat44.Zero();
		}

		// Get velocities
		Vec3 linearVelocity1 = bodyMp.GetLinearVelocity();
		Vec3 angularVelocity1 = bodyMp.GetAngularVelocity();
		Vec3 linearVelocity2, angularVelocity2;
		if (Type2 != MotionType.Static)
		{
			MotionProperties body2Mp = body2.MotionPropertiesUnchecked;
			linearVelocity2 = body2Mp.GetLinearVelocity();
			angularVelocity2 = body2Mp.GetAngularVelocity();
		}
		else
		{
			linearVelocity2 = Vec3.Zero();
			angularVelocity2 = Vec3.Zero();
		}

		// Solve contact constraint
		// ContactConstraintPart<MotionType.Dynamic, MotionType.Dynamic>: the non-type template arguments are passed as the trailing parameters Type1 and Type2 of each method that takes them
		ContactConstraintPart contactConstraint = new();
		contactConstraint.SetTotalLambda(0.0f);
		contactConstraint.CalculateConstraintProperties(invM1, invI1, r1PlusU, invM2, invI2, r2, contactNormal, MotionType.Dynamic, MotionType.Dynamic, normalVelocityBias);
		contactConstraint.SolveVelocityConstraint(ref linearVelocity1, ref angularVelocity1, ref linearVelocity2, ref angularVelocity2, invM1, invM2, contactNormal, -FLT_MAX, FLT_MAX, MotionType.Dynamic, MotionType.Dynamic);

		// Apply friction
		if (contactSettings.CombinedFriction > 0.0f)
		{
			// Calculate friction direction by removing normal velocity from the relative velocity
			float frictionDirectionLenSq = frictionDirection.LengthSq();
			if (frictionDirectionLenSq > 1.0e-12f)
			{
				// Normalize friction direction
				Vec3 friction_direction = frictionDirection / Sqrt(frictionDirectionLenSq);

				// Calculate max friction impulse
				float maxLambdaF = contactSettings.CombinedFriction * contactConstraint.TotalLambda;

				// ContactConstraintPart<MotionType.Dynamic, MotionType.Dynamic>: see above
				ContactConstraintPart friction = new();
				friction.SetTotalLambda(0.0f);
				friction.CalculateConstraintProperties(invM1, invI1, r1PlusU, invM2, invI2, r2, friction_direction, MotionType.Dynamic, MotionType.Dynamic, 0.0f);
				friction.SolveVelocityConstraint(ref linearVelocity1, ref angularVelocity1, ref linearVelocity2, ref angularVelocity2, invM1, invM2, friction_direction, -maxLambdaF, maxLambdaF, MotionType.Dynamic, MotionType.Dynamic);
			}
		}

		// Write back velocities
		bodyMp.SetLinearVelocityClamped(linearVelocity1);
		bodyMp.SetAngularVelocityClamped(angularVelocity1);
		if (Type2 != MotionType.Static)
		{
			MotionProperties body2Mp = body2.GetMotionProperties();
			body2Mp.SetLinearVelocityClamped(linearVelocity2);
			body2Mp.SetAngularVelocityClamped(angularVelocity2);
		}
	}

	/// <summary>
	/// Number of constraints to process at once in JobDetermineActiveConstraints
	/// </summary>
	private const int DetermineActiveConstraintsBatchSize = 64;

	/// <summary>
	/// Number of constraints to process at once in JobSetupVelocityConstraints, we want a low number of threads working on this so we take fairly large batches
	/// </summary>
	private const int SetupVelocityConstraintsBatchSize = 256;

	/// <summary>
	/// Number of bodies to process at once in JobApplyGravity
	/// </summary>
	private const int ApplyGravityBatchSize = 64;

	/// <summary>
	/// Number of active bodies to test for collisions per batch
	/// </summary>
	private const int ActiveBodiesBatchSize = 16;

	/// <summary>
	/// Number of active bodies to integrate velocities for
	/// </summary>
	private const int IntegrateVelocityBatchSize = 64;

	/// <summary>
	/// Number of contacts that need to be queued before another narrow phase job is started
	/// </summary>
	private const int NarrowPhaseBatchSize = 16;

	/// <summary>
	/// Number of continuous collision shape casts that need to be queued before another job is started
	/// </summary>
	private const int NumCCDBodiesPerJob = 4;

	/// <summary>
	/// Broadphase layer filter that decides if two objects can collide
	/// </summary>
	private ObjectVsBroadPhaseLayerFilter? _objectVsBroadPhaseLayerFilter = null;

	/// <summary>
	/// Object layer filter that decides if two objects can collide
	/// </summary>
	private ObjectLayerPairFilter? _objectLayerPairFilter = null;

	/// <summary>
	/// The body manager keeps track which bodies are in the simulation
	/// </summary>
	private readonly BodyManager _bodyManager = new();

	/// <summary>
	/// Body locking interfaces
	/// </summary>
	private readonly BodyLockInterfaceNoLock _bodyLockInterfaceNoLock;
	private readonly BodyLockInterfaceLocking _bodyLockInterfaceLocking;

	/// <summary>
	/// Body interfaces
	/// </summary>
	private readonly BodyInterface _bodyInterfaceNoLock = new();
	private readonly BodyInterface _bodyInterfaceLocking = new();

	/// <summary>
	/// Narrow phase query interface
	/// </summary>
	private readonly NarrowPhaseQuery _narrowPhaseQueryNoLock = new();
	private readonly NarrowPhaseQuery _narrowPhaseQueryLocking = new();

	/// <summary>
	/// The broadphase does quick collision detection between body pairs
	/// </summary>
	private BroadPhase? _broadPhase = null;

	/// <summary>
	/// The soft body contact listener
	/// </summary>
	private SoftBodyContactListener? _softBodyContactListener = null;

	/// <summary>
	/// The shape filter that is used to filter out sub shapes during simulation
	/// </summary>
	private SimShapeFilter? _simShapeFilter = null;

	/// <summary>
	/// The collision function that is used to collide two shapes during simulation
	/// </summary>
	private SimCollideBodyVsBody _simCollideBodyVsBody = DefaultSimCollideBodyVsBody;
	private bool _simCollideBodyVsBodyIsDefault = true;

	/// <summary>
	/// Simulation settings
	/// </summary>
	private PhysicsSettings _physicsSettings = new();

	/// <summary>
	/// The contact manager resolves all contacts during a simulation step
	/// </summary>
	private readonly ContactConstraintManager _contactManager;

	/// <summary>
	/// All non-contact constraints
	/// </summary>
	private readonly ConstraintManager _constraintManager;

	/// <summary>
	/// Keeps track of connected bodies and builds islands for multithreaded velocity/position update
	/// </summary>
	private IslandBuilder _islandBuilder = new();

	/// <summary>
	/// Will split large islands into smaller groups of bodies that can be processed in parallel
	/// </summary>
	private readonly LargeIslandSplitter _largeIslandSplitter = new();

	/// <summary>Port: pinned CCD body array of a finished step, reused by the next step (see JobPreIntegrateVelocity)</summary>
	private PhysicsUpdateContext.Step.CCDBody[]? _ccdBodiesCache;

	/// <summary>
	/// Mutex protecting _stepListeners
	/// </summary>
	private readonly Lock _stepListenersMutex = new();

	/// <summary>
	/// List of physics step listeners
	/// </summary>
	private readonly List<PhysicsStepListener> _stepListeners = new();

	/// <summary>
	/// This is the global gravity vector
	/// </summary>
	private Vec3 _gravity = new(0, -9.81f, 0);

	/// <summary>
	/// Previous frame's delta time of one sub step to allow scaling previous frame's constraint impulses
	/// </summary>
	private float _previousStepDeltaTime = 0.0f;

	// Port: the steps of the update in progress, reused across updates (see PhysicsUpdateContext); only Update uses it
	private readonly List<PhysicsUpdateContext.Step> _updateSteps = new();

	// The lambda that sorts CCD bodies on fraction, as a struct so that QuickSort is compiled for it (see ILess)
	private readonly unsafe struct CCDBodies_Less : ILess<nint>
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public bool Invoke(nint body1, nint body2)
		{
			if (((PhysicsUpdateContext.Step.CCDBody*)body1)->FractionPlusSlop != ((PhysicsUpdateContext.Step.CCDBody*)body2)->FractionPlusSlop)
				return ((PhysicsUpdateContext.Step.CCDBody*)body1)->FractionPlusSlop < ((PhysicsUpdateContext.Step.CCDBody*)body2)->FractionPlusSlop;

			return ((PhysicsUpdateContext.Step.CCDBody*)body1)->BodyID1 < ((PhysicsUpdateContext.Step.CCDBody*)body2)->BodyID1;
		}
	}

	// operator < of BodyID as a comparer (see ILess)
	private readonly struct BodyID_Less : ILess<BodyID>
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public bool Invoke(BodyID lhs, BodyID rhs) => lhs < rhs;
	}
}
