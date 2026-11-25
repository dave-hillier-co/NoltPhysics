// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Run time information for a single particle of a soft body
/// Note that at run-time you should only modify the inverse mass and/or velocity of a vertex to control the soft body.
/// Modifying the position can lead to missed collisions.
/// The other members are used internally by the soft body solver.
/// </summary>
public struct SoftBodyVertex
{
	/// <summary>
	/// Reset collision information to prepare for a new collision check
	/// </summary>
	public void ResetCollision()
	{
		mLargestPenetration = -FLT_MAX;
		mCollidingShapeIndex = -1;
		mHasContact = false;
	}

	/// <summary>
	/// Mark this vertex as being in contact with inBodyID
	/// </summary>
	public void MarkCCDContact(in BodyID inBodyID, in Plane inContactPlane)
	{
		mCollisionPlane = inContactPlane;
		mCollidingShapeIndex = (int)(inBodyID.GetIndexAndSequenceNumber() | BodyID.cBroadPhaseBit); // We reuse the broad phase bit to indicate this is a CCD contact
		mHasContact = true;
	}

	/// <summary>
	/// Internal use only. Position at the previous time step
	/// </summary>
	public Vec3 mPreviousPosition;

	/// <summary>
	/// Position, relative to the center of mass of the soft body
	/// </summary>
	public Vec3 mPosition;

	/// <summary>
	/// Velocity, relative to the center of mass of the soft body
	/// </summary>
	public Vec3 mVelocity;

	/// <summary>
	/// Internal use only. Nearest collision plane, relative to the center of mass of the soft body
	/// </summary>
	public Plane mCollisionPlane;

	/// <summary>
	/// Internal use only. Index in the colliding shapes list of the body we may collide with
	/// </summary>
	public int mCollidingShapeIndex;

	/// <summary>
	/// True if the vertex has collided with anything in the last update
	/// </summary>
	public bool mHasContact;

	/// <summary>
	/// Internal use only. Used while finding the collision plane, stores the largest penetration found so far
	/// </summary>
	public float mLargestPenetration;

	/// <summary>
	/// Inverse mass (1 / mass)
	/// </summary>
	public float mInvMass;
}
