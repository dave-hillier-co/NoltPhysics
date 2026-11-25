// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public static partial class JPH
{
	/// <summary>
	/// If objects are closer than this distance, they are considered to be colliding (used for GJK) (unit: meter)
	/// </summary>
	public const float cDefaultCollisionTolerance = 1.0e-4f;

	/// <summary>
	/// A factor that determines the accuracy of the penetration depth calculation. If the change of the squared distance is less than tolerance * current_penetration_depth^2 the algorithm will terminate. (unit: dimensionless)
	/// </summary>
	public const float cDefaultPenetrationTolerance = 1.0e-4f; // Stop when there's less than 1% change

	/// <summary>
	/// How much padding to add around objects
	/// </summary>
	public const float cDefaultConvexRadius = 0.05f;

	/// <summary>
	/// Used by (Tapered)CapsuleShape to determine when supporting face is an edge rather than a point (unit: meter)
	/// </summary>
	public const float cCapsuleProjectionSlop = 0.02f;

	/// <summary>
	/// Max squared distance to consider a vertex to be the same as another vertex, used by the internal edge removal algorithm to determine if two edges are shared (unit: meter^2)
	/// </summary>
	public const float cDefaultInternalEdgeRemovalVertexToleranceSq = 1.0e-8f;

	/// <summary>
	/// Maximum amount of jobs to allow
	/// </summary>
	public const int cMaxPhysicsJobs = 2048;

	/// <summary>
	/// Maximum amount of barriers to allow
	/// </summary>
	public const int cMaxPhysicsBarriers = 8;
}

public struct PhysicsSettings
{
	public PhysicsSettings()
	{
	}

	/// <summary>
	/// Size of body pairs array, corresponds to the maximum amount of potential body pairs that can be in flight at any time.
	/// Setting this to a low value will use less memory but slow down simulation as threads may run out of narrow phase work.
	/// </summary>
	public int			mMaxInFlightBodyPairs = 16384;

	/// <summary>
	/// How many PhysicsStepListeners to notify in 1 batch
	/// </summary>
	public int			mStepListenersBatchSize = 8;

	/// <summary>
	/// How many step listener batches are needed before spawning another job (set to INT_MAX if no parallelism is desired)
	/// </summary>
	public int			mStepListenerBatchesPerJob = 1;

	/// <summary>
	/// Baumgarte stabilization factor (how much of the position error to 'fix' in 1 update) (unit: dimensionless, 0 = nothing, 1 = 100%)
	/// </summary>
	public float		mBaumgarte = 0.2f;

	/// <summary>
	/// Radius around objects inside which speculative contact points will be detected. Note that if this is too big
	/// you will get ghost collisions as speculative contacts are based on the closest points during the collision detection
	/// step which may not be the actual closest points by the time the two objects hit (unit: meters)
	/// </summary>
	public float		mSpeculativeContactDistance = 0.02f;

	/// <summary>
	/// How much bodies are allowed to sink into each other (unit: meters)
	/// </summary>
	public float		mPenetrationSlop = 0.02f;

	/// <summary>
	/// Fraction of its inner radius a body must move per step to enable casting for the LinearCast motion quality
	/// </summary>
	public float		mLinearCastThreshold = 0.75f;

	/// <summary>
	/// Fraction of its inner radius a body may penetrate another body for the LinearCast motion quality
	/// </summary>
	public float		mLinearCastMaxPenetration = 0.25f;

	/// <summary>
	/// Max distance to use to determine if two points are on the same plane for determining the contact manifold between two shape faces (unit: meter)
	/// </summary>
	public float		mManifoldTolerance = 1.0e-3f;

	/// <summary>
	/// Maximum distance to correct in a single iteration when solving position constraints (unit: meters)
	/// </summary>
	public float		mMaxPenetrationDistance = 0.2f;

	/// <summary>
	/// Maximum relative delta position for body pairs to be able to reuse collision results from last frame (units: meter^2)
	/// </summary>
	public float		mBodyPairCacheMaxDeltaPositionSq = Square(0.001f); // 1 mm

	/// <summary>
	/// Maximum relative delta orientation for body pairs to be able to reuse collision results from last frame, stored as cos(max angle / 2)
	/// </summary>
	public float		mBodyPairCacheCosMaxDeltaRotationDiv2 = 0.99984769515639123915701155881391f; // cos(2 degrees / 2)

	/// <summary>
	/// Maximum angle between normals that allows manifolds between different sub shapes of the same body pair to be combined
	/// </summary>
	public float		mContactNormalCosMaxDeltaRotation = 0.99619469809174553229501040247389f; // cos(5 degree)

	/// <summary>
	/// Maximum allowed distance between old and new contact point to preserve contact forces for warm start (units: meter^2)
	/// </summary>
	public float		mContactPointPreserveLambdaMaxDistSq = Square(0.01f); // 1 cm

	/// <summary>
	/// Max squared distance to consider a vertex to be the same as another vertex, used by the internal edge removal algorithm to determine if two edges are shared. (unit: meter^2)
	/// </summary>
	public float		mInternalEdgeRemovalVertexToleranceSq = cDefaultInternalEdgeRemovalVertexToleranceSq;

	/// <summary>
	/// Number of solver velocity iterations to run
	/// Note that this needs to be &gt;= 2 in order for friction to work (friction is applied using the non-penetration impulse from the previous iteration)
	/// </summary>
	public uint		mNumVelocitySteps = 10;

	/// <summary>
	/// Number of solver position iterations to run
	/// </summary>
	public uint		mNumPositionSteps = 2;

	/// <summary>
	/// Minimal velocity needed before a collision can be elastic. If the relative velocity between colliding objects
	/// in the direction of the contact normal is lower than this, the restitution will be zero regardless of the configured
	/// value. This lets an object settle sooner. Must be a positive number. (unit: m)
	/// </summary>
	public float		mMinVelocityForRestitution = 1.0f;

	/// <summary>
	/// Time before object is allowed to go to sleep (unit: seconds)
	/// </summary>
	public float		mTimeBeforeSleep = 0.5f;

	/// <summary>
	/// To detect if an object is sleeping, we use 3 points:
	/// - The center of mass.
	/// - The centers of the faces of the bounding box that are furthest away from the center.
	/// The movement of these points is tracked and if the velocity of all 3 points is lower than this value,
	/// the object is allowed to go to sleep. Must be a positive number. (unit: m/s)
	/// </summary>
	public float		mPointVelocitySleepThreshold = 0.03f;

	/// <summary>
	/// @name These variables are mainly for debugging purposes, they allow turning on/off certain subsystems. You probably want to leave them alone.
	/// @{
	/// </summary>

	/// <summary>
	/// Whether or not to use warm starting for constraints (initially applying previous frames impulses)
	/// </summary>
	public bool		mConstraintWarmStart = true;

	/// <summary>
	/// Whether or not to use the body pair cache, which removes the need for narrow phase collision detection when orientation between two bodies didn't change
	/// </summary>
	public bool		mUseBodyPairContactCache = true;

	/// <summary>
	/// Whether or not to reduce manifolds with similar contact normals into one contact manifold (see description at Body::SetUseManifoldReduction)
	/// </summary>
	public bool		mUseManifoldReduction = true;

	/// <summary>
	/// If we split up large islands into smaller parallel batches of work (to improve performance)
	/// </summary>
	public bool		mUseLargeIslandSplitter = true;

	/// <summary>
	/// If objects can go to sleep or not
	/// </summary>
	public bool		mAllowSleeping = true;

	/// <summary>
	/// When false, we prevent collision against non-active (shared) edges. Mainly for debugging the algorithm.
	/// </summary>
	public bool		mCheckActiveEdges = true;

	// @}
}
