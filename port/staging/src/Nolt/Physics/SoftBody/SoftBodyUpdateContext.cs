// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// @cond INTERNAL
/// <summary>
/// Temporary data used by the update of a soft body
///
/// WARNING: This class is an internal part of PhysicsSystem, it has no functions that can be called by users of the library.
/// </summary>
public class SoftBodyUpdateContext
{
	/// <summary>Number of vertices to process in a batch in DetermineCollisionPlanes</summary>
	public const uint cVertexCollisionBatch = 64;

	/// <summary>Number of vertices to group for processing batches of constraints in ApplyEdgeConstraints</summary>
	public const uint cVertexConstraintBatch = 256;

	// Input

	/// <summary>Body that is being updated</summary>
	public Body mBody;

	/// <summary>Motion properties of that body</summary>
	public SoftBodyMotionProperties mMotionProperties;

	/// <summary>Contact listener to fire callbacks to</summary>
	public SoftBodyContactListener mContactListener;

	/// <summary>Shape filter to use for collision detection</summary>
	public SimShapeFilter mSimShapeFilter;

	/// <summary>Transform of the body relative to the soft body</summary>
	public RMat44 mCenterOfMassTransform;

	/// <summary>Gravity vector in local space of the soft body</summary>
	public Vec3 mGravity;

	/// <summary>Displacement of the center of mass due to gravity in the current time step</summary>
	public Vec3 mDisplacementDueToGravity;

	/// <summary>Delta time for the current time step</summary>
	public float mDeltaTime;

	/// <summary>Delta time for each sub step</summary>
	public float mSubStepDeltaTime;

	/// <summary>Describes progress in the current update</summary>
	public enum EState
	{
		/// <summary>Determine collision planes for vertices in parallel</summary>
		DetermineCollisionPlanes,

		/// <summary>Determine collisions with sensors in parallel</summary>
		DetermineSensorCollisions,

		/// <summary>Apply constraints in parallel</summary>
		ApplyConstraints,

		/// <summary>Update is finished</summary>
		Done
	}

	// State of the update

	/// <summary>Current state of the update</summary>
	public EState mState = EState.DetermineCollisionPlanes;

	/// <summary>Next vertex to process for DetermineCollisionPlanes</summary>
	public uint mNextCollisionVertex = 0;

	/// <summary>Number of vertices processed by DetermineCollisionPlanes, used to determine if we can go to the next step</summary>
	public uint mNumCollisionVerticesProcessed = 0;

	/// <summary>Next sensor to process for DetermineCollisionPlanes</summary>
	public uint mNextSensorIndex = 0;

	/// <summary>Number of sensors processed by DetermineSensorCollisions, used to determine if we can go to the next step</summary>
	public uint mNumSensorsProcessed = 0;

	/// <summary>Next simulation iteration to process</summary>
	public uint mNextIteration = 0;

	/// <summary>Next constraint group to process</summary>
	public uint mNextConstraintGroup = 0;

	/// <summary>Number of groups processed, used to determine if we can go to the next iteration</summary>
	public uint mNumConstraintGroupsProcessed = 0;

	// Output

	/// <summary>Delta position of the body in the current time step, should be applied after the update</summary>
	public Vec3 mDeltaPosition;

	/// <summary>Can the body sleep? Should be applied after the update</summary>
	public ECanSleep mCanSleep;
}
// @endcond
