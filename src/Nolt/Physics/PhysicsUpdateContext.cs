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
	public PhysicsUpdateContext(TempAllocator inTempAllocator, List<Step> inSteps)
	{
		JPH.Assert(inSteps.Count == 0);
		mTempAllocator = inTempAllocator;
		mSteps = inSteps;
	}

	public void Dispose()
	{
		JPH.Assert(mBodyPairs == null);
		JPH.Assert(mActiveConstraints == null);
	}

	/// <summary>Maximum supported amount of concurrent jobs</summary>
	public const int cMaxConcurrency = 32;

	// using JobHandleArray = StaticArray<JobHandle, cMaxConcurrency>;

	// struct Step;

	/// <summary>uint8 mPadding[JPH_CACHE_LINE_SIZE - sizeof(atomic<uint32>)]: inline storage, so the atomic before it gets its own cache line as in the source</summary>
	[InlineArray(JPH_CACHE_LINE_SIZE - 4)]
	public struct CacheLinePadding
	{
		private uint8 mElement0;
	}

	public struct BodyPairQueue
	{
		public BodyPairQueue() { }

		/// <summary>Next index to write in mBodyPair array (need to add thread index * mMaxBodyPairsPerQueue and modulo mMaxBodyPairsPerQueue)</summary>
		public uint32 mWriteIdx = 0;
		/// <summary>Moved to own cache line to avoid conflicts with consumer jobs</summary>
		public CacheLinePadding mPadding1;

		/// <summary>Next index to read in mBodyPair array (need to add thread index * mMaxBodyPairsPerQueue and modulo mMaxBodyPairsPerQueue)</summary>
		public uint32 mReadIdx = 0;
		/// <summary>Moved to own cache line to avoid conflicts with producer/consumer jobs</summary>
		public CacheLinePadding mPadding2;
	}

	// using BodyPairQueues = StaticArray<BodyPairQueue, cMaxConcurrency>;

	/// <summary>A mask that has as many bits as we can have concurrent jobs</summary>
	// using JobMask = uint32;
	// static_assert(sizeof(JobMask) * 8 >= cMaxConcurrency);

	/// <summary>Structure that contains data needed for each collision step.</summary>
	public struct Step
	{
		public Step() { }

		public Step(in Step inRHS)
		{
			JPH.Assert(false); // vector needs a copy constructor, but we're never going to call it
		}

		/// <summary>The physics update context</summary>
		public PhysicsUpdateContext mContext;

		/// <summary>If this is the first step</summary>
		public bool mIsFirst;
		/// <summary>If this is the last step</summary>
		public bool mIsLast;

		/// <summary>Handle returned by Broadphase::UpdatePrepare</summary>
		public BroadPhase.UpdateState mBroadPhaseUpdateState;

		/// <summary>Number of bodies that were active at the start of the physics update step. Only these bodies will receive gravity (they are the first N in the active body list).</summary>
		public uint32 mNumActiveBodiesAtStepStart;

		// Port: Step holds references, so the runtime lays its fields out automatically and would pack these six counters next
		// to each other, defeating the source's padding. They are kept with their padding in one sequential block without
		// references (each counter on its own cache line, as in the source) and reached through ref properties of the same names.
		public struct PaddedAtomics
		{
			/// <summary>Next constraint for determine active constraints</summary>
			public uint32 mDetermineActiveConstraintReadIdx;
			/// <summary>Padding to avoid sharing cache line with the next atomic</summary>
			public CacheLinePadding mPadding1;

			/// <summary>Number of constraints in the mActiveConstraints array</summary>
			public uint32 mNumActiveConstraints;
			/// <summary>Padding to avoid sharing cache line with the next atomic</summary>
			public CacheLinePadding mPadding2;

			/// <summary>Next constraint for setting up velocity constraints</summary>
			public uint32 mSetupVelocityConstraintsReadIdx;
			/// <summary>Padding to avoid sharing cache line with the next atomic</summary>
			public CacheLinePadding mPadding3;

			/// <summary>Next step listener to call</summary>
			public uint32 mStepListenerReadIdx;
			/// <summary>Padding to avoid sharing cache line with the next atomic</summary>
			public CacheLinePadding mPadding4;

			/// <summary>Next body to apply gravity to</summary>
			public uint32 mApplyGravityReadIdx;
			/// <summary>Padding to avoid sharing cache line with the next atomic</summary>
			public CacheLinePadding mPadding5;

			/// <summary>Index of fist active body that has not yet been processed by the broadphase</summary>
			public uint32 mActiveBodyReadIdx;
			/// <summary>Padding to avoid sharing cache line with the next atomic</summary>
			public CacheLinePadding mPadding6;
		}

		private PaddedAtomics mPaddedAtomics;

		[UnscopedRef] public ref uint32 mDetermineActiveConstraintReadIdx => ref mPaddedAtomics.mDetermineActiveConstraintReadIdx;
		[UnscopedRef] public ref uint32 mNumActiveConstraints => ref mPaddedAtomics.mNumActiveConstraints;
		[UnscopedRef] public ref uint32 mSetupVelocityConstraintsReadIdx => ref mPaddedAtomics.mSetupVelocityConstraintsReadIdx;
		[UnscopedRef] public ref uint32 mStepListenerReadIdx => ref mPaddedAtomics.mStepListenerReadIdx;
		[UnscopedRef] public ref uint32 mApplyGravityReadIdx => ref mPaddedAtomics.mApplyGravityReadIdx;
		[UnscopedRef] public ref uint32 mActiveBodyReadIdx => ref mPaddedAtomics.mActiveBodyReadIdx;

		/// <summary>Queues in which to put body pairs that need to be tested by the narrowphase</summary>
		public StaticArray<BodyPairQueue, Storage_32<BodyPairQueue>> mBodyPairQueues;

		/// <summary>Amount of body pairs that we can queue per queue</summary>
		public uint32 mMaxBodyPairsPerQueue;

		/// <summary>A bitmask that indicates which jobs are still active</summary>
		public uint32 mActiveFindCollisionJobs;

		/// <summary>The number of body pairs found in this step (used to size the contact cache in the next step)</summary>
		public uint mNumBodyPairs = 0;
		/// <summary>The number of manifolds found in this step (used to size the contact cache in the next step)</summary>
		public uint mNumManifolds = 0;

		/// <summary>Next island that needs to be processed for the solve velocity constraints step (doesn't need own cache line since position jobs don't run at same time)</summary>
		public uint32 mSolveVelocityConstraintsNextIsland = 0;
		/// <summary>Next island that needs to be processed for the solve position constraints step (doesn't need own cache line since velocity jobs don't run at same time)</summary>
		public uint32 mSolvePositionConstraintsNextIsland = 0;

		/// <summary>Contains the information needed to cast a body through the scene to do continuous collision detection</summary>
		public struct CCDBody
		{
			public CCDBody() { }

			public CCDBody(BodyID inBodyID1, Vec3Arg inDeltaPosition, float inLinearCastThresholdSq, float inMaxPenetration)
			{
				mDeltaPosition = inDeltaPosition;
				mBodyID1 = inBodyID1;
				mLinearCastThresholdSq = inLinearCastThresholdSq;
				mMaxPenetration = inMaxPenetration;
			}

			/// <summary>Desired position step</summary>
			public Vec3 mDeltaPosition;
			/// <summary>World space normal of closest hit (only valid if mFractionPlusSlop &lt; 1)</summary>
			public Vec3 mContactNormal;
			/// <summary>World space contact point on body 2 of closest hit (only valid if mFractionPlusSlop &lt; 1)</summary>
			public RVec3 mContactPointOn2;
			/// <summary>Body 1 (the body that is performing collision detection)</summary>
			public BodyID mBodyID1 = new BodyID();
			/// <summary>Body 2 (the body of the closest hit, only valid if mFractionPlusSlop &lt; 1)</summary>
			public BodyID mBodyID2 = new BodyID();
			/// <summary>Sub shape of body 2 that was hit (only valid if mFractionPlusSlop &lt; 1)</summary>
			public SubShapeID mSubShapeID2 = new SubShapeID();
			/// <summary>Fraction at which the hit occurred</summary>
			public float mFraction = 1.0f;
			/// <summary>Fraction at which the hit occurred + extra delta to allow body to penetrate by mMaxPenetration</summary>
			public float mFractionPlusSlop = 1.0f;
			/// <summary>Maximum allowed squared movement before doing a linear cast (determined by inner radius of shape)</summary>
			public float mLinearCastThresholdSq;
			/// <summary>Maximum allowed penetration (determined by inner radius of shape)</summary>
			public float mMaxPenetration;
			/// <summary>The contact settings for this contact</summary>
			public ContactSettings mContactSettings = new ContactSettings();
		}

		/// <summary>Next active body index to take when integrating velocities</summary>
		public uint32 mIntegrateVelocityReadIdx = 0;
		/// <summary>List of bodies that need to do continuous collision detection</summary>
		public CCDBody[]? mCCDBodies = null;
		/// <summary>Capacity of the mCCDBodies list</summary>
		public uint32 mCCDBodiesCapacity = 0;
		/// <summary>Number of CCD bodies in mCCDBodies</summary>
		public uint32 mNumCCDBodies = 0;
		/// <summary>Next unprocessed body index in mCCDBodies</summary>
		public uint32 mNextCCDBody = 0;
		/// <summary>A mapping between an index in BodyManager::mActiveBodies and the index in mCCDBodies</summary>
		public int[]? mActiveBodyToCCDBody = null;
		/// <summary>Number of indices in mActiveBodyToCCDBody</summary>
		public uint32 mNumActiveBodyToCCDBody = 0;

		// Jobs in order of execution (some run in parallel)
		/// <summary>Prepares the new tree in the background</summary>
		public JobHandle mBroadPhasePrepare;
		/// <summary>Listeners to notify of the beginning of a physics step</summary>
		public StaticArray<JobHandle, Storage_32<JobHandle>> mStepListeners;
		/// <summary>Determine which constraints will be active during this step</summary>
		public StaticArray<JobHandle, Storage_32<JobHandle>> mDetermineActiveConstraints;
		/// <summary>Update velocities of bodies with gravity</summary>
		public StaticArray<JobHandle, Storage_32<JobHandle>> mApplyGravity;
		/// <summary>Find all collisions between active bodies an the world</summary>
		public StaticArray<JobHandle, Storage_32<JobHandle>> mFindCollisions;
		/// <summary>Swap the newly built tree with the current tree</summary>
		public JobHandle mUpdateBroadphaseFinalize;
		/// <summary>Calculate properties for all constraints in the constraint manager</summary>
		public StaticArray<JobHandle, Storage_32<JobHandle>> mSetupVelocityConstraints;
		/// <summary>Go over all constraints and assign the bodies they're attached to to an island</summary>
		public JobHandle mBuildIslandsFromConstraints;
		/// <summary>Finalize calculation simulation islands</summary>
		public JobHandle mFinalizeIslands;
		/// <summary>Set the current island index on each body (not used by the simulation, only for drawing purposes)</summary>
		public JobHandle mBodySetIslandIndex;
		/// <summary>Solve the constraints in the velocity domain</summary>
		public StaticArray<JobHandle, Storage_32<JobHandle>> mSolveVelocityConstraints;
		/// <summary>Setup integration of all body positions</summary>
		public JobHandle mPreIntegrateVelocity;
		/// <summary>Integrate all body positions</summary>
		public StaticArray<JobHandle, Storage_32<JobHandle>> mIntegrateVelocity;
		/// <summary>Finalize integration of all body positions</summary>
		public JobHandle mPostIntegrateVelocity;
		/// <summary>Updates the positions and velocities for all bodies that need continuous collision detection</summary>
		public JobHandle mResolveCCDContacts;
		/// <summary>Solve all constraints in the position domain</summary>
		public StaticArray<JobHandle, Storage_32<JobHandle>> mSolvePositionConstraints;
		/// <summary>Calls the contact removed callbacks</summary>
		public JobHandle mContactRemovedCallbacks;
		/// <summary>Prepares updating the soft bodies</summary>
		public JobHandle mSoftBodyPrepare;
		/// <summary>Finds all colliding shapes for soft bodies</summary>
		public StaticArray<JobHandle, Storage_32<JobHandle>> mSoftBodyCollide;
		/// <summary>Simulates all particles</summary>
		public StaticArray<JobHandle, Storage_32<JobHandle>> mSoftBodySimulate;
		/// <summary>Finalizes the soft body update</summary>
		public JobHandle mSoftBodyFinalize;
		/// <summary>Job that kicks the next step (empty for the last step)</summary>
		public JobHandle mStartNextStep;
	}

	// using Steps = Array<Step, STLTempAllocator<Step>>;

	/// <summary>Maximum amount of concurrent jobs on this machine. Need to put max concurrency in temp var as min requires a reference.</summary>
	public int GetMaxConcurrency()
	{
		const int max_concurrency = PhysicsUpdateContext.cMaxConcurrency;
		return (mJobSystem.GetMaxConcurrency() < max_concurrency ? mJobSystem.GetMaxConcurrency() : max_concurrency);
	}

	/// <summary>The physics system we belong to</summary>
	public PhysicsSystem mPhysicsSystem;
	/// <summary>Temporary allocator used during the update</summary>
	public TempAllocator mTempAllocator;
	/// <summary>Job system that processes jobs</summary>
	public JobSystem mJobSystem;
	/// <summary>Barrier used to wait for all physics jobs to complete</summary>
	public JobSystem.Barrier mBarrier;

	/// <summary>Delta time for a simulation step (collision step)</summary>
	public float mStepDeltaTime;
	/// <summary>Ratio of this step delta time vs last step</summary>
	public float mWarmStartImpulseRatio;
	/// <summary>Errors that occurred during the update, actual type is EPhysicsUpdateError</summary>
	public uint32 mErrors = 0;

	/// <summary>Constraints that were active at the start of the physics update step (activating bodies can activate constraints and we need a consistent snapshot). Only these constraints will be resolved.</summary>
	public Constraint[]? mActiveConstraints = null;

	/// <summary>A list of body pairs found by the broadphase</summary>
	public BodyPair[]? mBodyPairs = null;

	/// <summary>Keeps track of all bodies in the simulation</summary>
	public BodyManager mBodyManager;
	/// <summary>Keeps track of connected bodies and builds islands for multithreaded velocity/position update</summary>
	public IslandBuilder mIslandBuilder;

	public List<Step> mSteps;

	/// <summary>Number of active soft bodies in the simulation</summary>
	public uint mNumSoftBodies;
	/// <summary>Contexts for updating soft bodies</summary>
	public SoftBodyUpdateContext[]? mSoftBodyUpdateContexts = null;
	/// <summary>Next soft body to take when running SoftBodyCollide jobs</summary>
	public uint mSoftBodyToCollide = 0;
}
// @endcond
