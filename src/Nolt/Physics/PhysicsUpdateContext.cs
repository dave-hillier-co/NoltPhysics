// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// @cond INTERNAL
/// <summary>
/// Internal information used during the PhysicsSystem::Update call
///
/// WARNING: This class is an internal part of PhysicsSystem, it has no functions that can be called by users of the library.
/// </summary>
public class PhysicsUpdateContext : IDisposable
{
	/// <summary>Destructor</summary>
	// Port: the source allocates mSteps from the temp allocator on every update. Step holds references, so the port reuses one
	// list owned by the PhysicsSystem (inSteps, empty on entry) instead of allocating a new array of these large structs each update
	public PhysicsUpdateContext(TempAllocator tempAllocator, List<Step> steps)
	{
		JPH.Assert(steps.Count == 0);
		TempAllocator = tempAllocator;
		Steps = steps;
	}

	public void Dispose()
	{
		JPH.Assert(BodyPairs == null);
		JPH.Assert(ActiveConstraints == null);
	}

	/// <summary>Maximum supported amount of concurrent jobs</summary>
	public const int MaxConcurrency = 32;

	// using JobHandleArray = StaticArray<JobHandle, cMaxConcurrency>;

	// struct Step;

	/// <summary>uint8 mPadding[JPH_CACHE_LINE_SIZE - sizeof(atomic<uint32>)]: inline storage, so the atomic before it gets its own cache line as in the source</summary>
	[InlineArray(JPH_CACHE_LINE_SIZE - 4)]
	public struct CacheLinePadding
	{
		private byte _element0;
	}

	public struct BodyPairQueue
	{
		public BodyPairQueue() { }

		/// <summary>Next index to write in mBodyPair array (need to add thread index * mMaxBodyPairsPerQueue and modulo mMaxBodyPairsPerQueue)</summary>
		public uint WriteIdx = 0;
		/// <summary>Moved to own cache line to avoid conflicts with consumer jobs</summary>
		public CacheLinePadding Padding1;

		/// <summary>Next index to read in mBodyPair array (need to add thread index * mMaxBodyPairsPerQueue and modulo mMaxBodyPairsPerQueue)</summary>
		public uint ReadIdx = 0;
		/// <summary>Moved to own cache line to avoid conflicts with producer/consumer jobs</summary>
		public CacheLinePadding Padding2;
	}

	// using BodyPairQueues = StaticArray<BodyPairQueue, cMaxConcurrency>;

	/// <summary>A mask that has as many bits as we can have concurrent jobs</summary>
	// using JobMask = uint32;
	// static_assert(sizeof(JobMask) * 8 >= cMaxConcurrency);

	/// <summary>Structure that contains data needed for each collision step.</summary>
	public struct Step
	{
		public Step() { }

		public Step(in Step rhs)
		{
			JPH.Assert(false); // vector needs a copy constructor, but we're never going to call it
		}

		/// <summary>The physics update context</summary>
		public PhysicsUpdateContext Context;

		/// <summary>If this is the first step</summary>
		public bool IsFirst;
		/// <summary>If this is the last step</summary>
		public bool IsLast;

		/// <summary>Handle returned by Broadphase::UpdatePrepare</summary>
		public BroadPhase.UpdateState BroadPhaseUpdateState;

		/// <summary>Number of bodies that were active at the start of the physics update step. Only these bodies will receive gravity (they are the first N in the active body list).</summary>
		public uint NumActiveBodiesAtStepStart;

		// Port: Step holds references, so the runtime lays its fields out automatically and would pack these six counters next
		// to each other, defeating the source's padding. They are kept with their padding in one sequential block without
		// references (each counter on its own cache line, as in the source) and reached through ref properties of the same names.
		public struct PaddedAtomics
		{
			/// <summary>Next constraint for determine active constraints</summary>
			public uint DetermineActiveConstraintReadIdx;
			/// <summary>Padding to avoid sharing cache line with the next atomic</summary>
			public CacheLinePadding Padding1;

			/// <summary>Number of constraints in the mActiveConstraints array</summary>
			public uint NumActiveConstraints;
			/// <summary>Padding to avoid sharing cache line with the next atomic</summary>
			public CacheLinePadding Padding2;

			/// <summary>Next constraint for setting up velocity constraints</summary>
			public uint SetupVelocityConstraintsReadIdx;
			/// <summary>Padding to avoid sharing cache line with the next atomic</summary>
			public CacheLinePadding Padding3;

			/// <summary>Next step listener to call</summary>
			public uint StepListenerReadIdx;
			/// <summary>Padding to avoid sharing cache line with the next atomic</summary>
			public CacheLinePadding Padding4;

			/// <summary>Next body to apply gravity to</summary>
			public uint ApplyGravityReadIdx;
			/// <summary>Padding to avoid sharing cache line with the next atomic</summary>
			public CacheLinePadding Padding5;

			/// <summary>Index of fist active body that has not yet been processed by the broadphase</summary>
			public uint ActiveBodyReadIdx;
			/// <summary>Padding to avoid sharing cache line with the next atomic</summary>
			public CacheLinePadding Padding6;
		}

		private PaddedAtomics _paddedAtomics;

		[UnscopedRef] public ref uint DetermineActiveConstraintReadIdx => ref _paddedAtomics.DetermineActiveConstraintReadIdx;
		[UnscopedRef] public ref uint NumActiveConstraints => ref _paddedAtomics.NumActiveConstraints;
		[UnscopedRef] public ref uint SetupVelocityConstraintsReadIdx => ref _paddedAtomics.SetupVelocityConstraintsReadIdx;
		[UnscopedRef] public ref uint StepListenerReadIdx => ref _paddedAtomics.StepListenerReadIdx;
		[UnscopedRef] public ref uint ApplyGravityReadIdx => ref _paddedAtomics.ApplyGravityReadIdx;
		[UnscopedRef] public ref uint ActiveBodyReadIdx => ref _paddedAtomics.ActiveBodyReadIdx;

		/// <summary>Queues in which to put body pairs that need to be tested by the narrowphase</summary>
		public StaticArray<BodyPairQueue, Storage_32<BodyPairQueue>> BodyPairQueues;

		/// <summary>Amount of body pairs that we can queue per queue</summary>
		public uint MaxBodyPairsPerQueue;

		/// <summary>A bitmask that indicates which jobs are still active</summary>
		public uint ActiveFindCollisionJobs;

		/// <summary>The number of body pairs found in this step (used to size the contact cache in the next step)</summary>
		public uint NumBodyPairs = 0;
		/// <summary>The number of manifolds found in this step (used to size the contact cache in the next step)</summary>
		public uint NumManifolds = 0;

		/// <summary>Next island that needs to be processed for the solve velocity constraints step (doesn't need own cache line since position jobs don't run at same time)</summary>
		public uint SolveVelocityConstraintsNextIsland = 0;
		/// <summary>Next island that needs to be processed for the solve position constraints step (doesn't need own cache line since velocity jobs don't run at same time)</summary>
		public uint SolvePositionConstraintsNextIsland = 0;

		/// <summary>Contains the information needed to cast a body through the scene to do continuous collision detection</summary>
		public struct CCDBody
		{
			public CCDBody() { }

			public CCDBody(BodyID bodyID1, Vec3 deltaPosition, float linearCastThresholdSq, float maxPenetration)
			{
				DeltaPosition = deltaPosition;
				BodyID1 = bodyID1;
				LinearCastThresholdSq = linearCastThresholdSq;
				MaxPenetration = maxPenetration;
			}

			/// <summary>Desired position step</summary>
			public Vec3 DeltaPosition;
			/// <summary>World space normal of closest hit (only valid if mFractionPlusSlop &lt; 1)</summary>
			public Vec3 ContactNormal;
			/// <summary>World space contact point on body 2 of closest hit (only valid if mFractionPlusSlop &lt; 1)</summary>
			public RVec3 ContactPointOn2;
			/// <summary>Body 1 (the body that is performing collision detection)</summary>
			public BodyID BodyID1 = new();
			/// <summary>Body 2 (the body of the closest hit, only valid if mFractionPlusSlop &lt; 1)</summary>
			public BodyID BodyID2 = new();
			/// <summary>Sub shape of body 2 that was hit (only valid if mFractionPlusSlop &lt; 1)</summary>
			public SubShapeID SubShapeID2 = new();
			/// <summary>Fraction at which the hit occurred</summary>
			public float Fraction = 1.0f;
			/// <summary>Fraction at which the hit occurred + extra delta to allow body to penetrate by mMaxPenetration</summary>
			public float FractionPlusSlop = 1.0f;
			/// <summary>Maximum allowed squared movement before doing a linear cast (determined by inner radius of shape)</summary>
			public float LinearCastThresholdSq;
			/// <summary>Maximum allowed penetration (determined by inner radius of shape)</summary>
			public float MaxPenetration;
			/// <summary>The contact settings for this contact</summary>
			public ContactSettings ContactSettings = new();
		}

		/// <summary>Next active body index to take when integrating velocities</summary>
		public uint IntegrateVelocityReadIdx = 0;
		/// <summary>List of bodies that need to do continuous collision detection</summary>
		public CCDBody[]? CCDBodies = null;
		/// <summary>Capacity of the mCCDBodies list</summary>
		public uint CCDBodiesCapacity = 0;
		/// <summary>Number of CCD bodies in mCCDBodies</summary>
		public uint NumCCDBodies = 0;
		/// <summary>Next unprocessed body index in mCCDBodies</summary>
		public uint NextCCDBody = 0;
		/// <summary>A mapping between an index in BodyManager::mActiveBodies and the index in mCCDBodies</summary>
		public int[]? ActiveBodyToCCDBody = null;
		/// <summary>Number of indices in mActiveBodyToCCDBody</summary>
		public uint NumActiveBodyToCCDBody = 0;

		// Jobs in order of execution (some run in parallel)
		/// <summary>Prepares the new tree in the background</summary>
		public JobHandle BroadPhasePrepare;
		/// <summary>Listeners to notify of the beginning of a physics step</summary>
		public StaticArray<JobHandle, Storage_32<JobHandle>> StepListeners;
		/// <summary>Determine which constraints will be active during this step</summary>
		public StaticArray<JobHandle, Storage_32<JobHandle>> DetermineActiveConstraints;
		/// <summary>Update velocities of bodies with gravity</summary>
		public StaticArray<JobHandle, Storage_32<JobHandle>> ApplyGravity;
		/// <summary>Find all collisions between active bodies an the world</summary>
		public StaticArray<JobHandle, Storage_32<JobHandle>> FindCollisions;
		/// <summary>Swap the newly built tree with the current tree</summary>
		public JobHandle UpdateBroadphaseFinalize;
		/// <summary>Calculate properties for all constraints in the constraint manager</summary>
		public StaticArray<JobHandle, Storage_32<JobHandle>> SetupVelocityConstraints;
		/// <summary>Go over all constraints and assign the bodies they're attached to to an island</summary>
		public JobHandle BuildIslandsFromConstraints;
		/// <summary>Finalize calculation simulation islands</summary>
		public JobHandle FinalizeIslands;
		/// <summary>Set the current island index on each body (not used by the simulation, only for drawing purposes)</summary>
		public JobHandle BodySetIslandIndex;
		/// <summary>Solve the constraints in the velocity domain</summary>
		public StaticArray<JobHandle, Storage_32<JobHandle>> SolveVelocityConstraints;
		/// <summary>Setup integration of all body positions</summary>
		public JobHandle PreIntegrateVelocity;
		/// <summary>Integrate all body positions</summary>
		public StaticArray<JobHandle, Storage_32<JobHandle>> IntegrateVelocity;
		/// <summary>Finalize integration of all body positions</summary>
		public JobHandle PostIntegrateVelocity;
		/// <summary>Updates the positions and velocities for all bodies that need continuous collision detection</summary>
		public JobHandle ResolveCCDContacts;
		/// <summary>Solve all constraints in the position domain</summary>
		public StaticArray<JobHandle, Storage_32<JobHandle>> SolvePositionConstraints;
		/// <summary>Calls the contact removed callbacks</summary>
		public JobHandle ContactRemovedCallbacks;
		/// <summary>Prepares updating the soft bodies</summary>
		public JobHandle SoftBodyPrepare;
		/// <summary>Finds all colliding shapes for soft bodies</summary>
		public StaticArray<JobHandle, Storage_32<JobHandle>> SoftBodyCollide;
		/// <summary>Simulates all particles</summary>
		public StaticArray<JobHandle, Storage_32<JobHandle>> SoftBodySimulate;
		/// <summary>Finalizes the soft body update</summary>
		public JobHandle SoftBodyFinalize;
		/// <summary>Job that kicks the next step (empty for the last step)</summary>
		public JobHandle StartNextStep;
	}

	// using Steps = Array<Step, STLTempAllocator<Step>>;

	/// <summary>Maximum amount of concurrent jobs on this machine. Need to put max concurrency in temp var as min requires a reference.</summary>
	public int GetMaxConcurrency()
	{
		const int MaxConcurrency = PhysicsUpdateContext.MaxConcurrency;
		return (JobSystem.GetMaxConcurrency() < MaxConcurrency ? JobSystem.GetMaxConcurrency() : MaxConcurrency);
	}

	/// <summary>The physics system we belong to</summary>
	public PhysicsSystem PhysicsSystem;
	/// <summary>Temporary allocator used during the update</summary>
	public TempAllocator TempAllocator;
	/// <summary>Job system that processes jobs</summary>
	public JobSystem JobSystem;
	/// <summary>Barrier used to wait for all physics jobs to complete</summary>
	public JobSystem.Barrier Barrier;

	/// <summary>Delta time for a simulation step (collision step)</summary>
	public float StepDeltaTime;
	/// <summary>Ratio of this step delta time vs last step</summary>
	public float WarmStartImpulseRatio;
	/// <summary>Errors that occurred during the update, actual type is EPhysicsUpdateError</summary>
	public uint Errors = 0;

	/// <summary>Constraints that were active at the start of the physics update step (activating bodies can activate constraints and we need a consistent snapshot). Only these constraints will be resolved.</summary>
	public Constraint[]? ActiveConstraints = null;

	/// <summary>A list of body pairs found by the broadphase</summary>
	public BodyPair[]? BodyPairs = null;

	/// <summary>Keeps track of all bodies in the simulation</summary>
	public BodyManager BodyManager;
	/// <summary>Keeps track of connected bodies and builds islands for multithreaded velocity/position update</summary>
	public IslandBuilder IslandBuilder;

	public List<Step> Steps;

	/// <summary>Number of active soft bodies in the simulation</summary>
	public uint NumSoftBodies;
	/// <summary>Contexts for updating soft bodies</summary>
	public SoftBodyUpdateContext[]? SoftBodyUpdateContexts = null;
	/// <summary>Next soft body to take when running SoftBodyCollide jobs</summary>
	public uint SoftBodyToCollide = 0;
}
// @endcond
