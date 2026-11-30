// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// An interface to query which vertices of a soft body are colliding with other bodies
/// </summary>
public readonly struct SoftBodyManifold
{
	/// <summary>
	/// Get the vertices of the soft body for iterating
	/// </summary>
	public readonly List<SoftBodyVertex> GetVertices()
	{
		return mVertices;
	}

	/// <summary>
	/// Check if a vertex has collided with something in this update
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool HasContact(in SoftBodyVertex inVertex)
	{
		return inVertex.mHasContact;
	}

	/// <summary>
	/// Get the local space contact point (multiply by GetCenterOfMassTransform() of the soft body to get world space)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 GetLocalContactPoint(in SoftBodyVertex inVertex)
	{
		return inVertex.mPosition - inVertex.mCollisionPlane.SignedDistance(inVertex.mPosition) * inVertex.mCollisionPlane.GetNormal();
	}

	/// <summary>
	/// Get the contact normal for the vertex (assumes there is a contact).
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 GetContactNormal(in SoftBodyVertex inVertex)
	{
		return -inVertex.mCollisionPlane.GetNormal();
	}

	/// <summary>
	/// Get the body with which the vertex has collided in this update
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly BodyID GetContactBodyID(in SoftBodyVertex inVertex)
	{
		if (!inVertex.mHasContact)
			return new BodyID();

		// If this is a CCD contact, the BodyID is encoded in mCollidingShapeIndex
		if ((inVertex.mCollidingShapeIndex & unchecked((int)BodyID.cBroadPhaseBit)) != 0)
			return new BodyID((uint32)inVertex.mCollidingShapeIndex ^ BodyID.cBroadPhaseBit);

		// Otherwise we can get it from mCollidingShapes
		return mCollidingShapes[inVertex.mCollidingShapeIndex].mBodyID;
	}

	/// <summary>
	/// Get the number of sensors that are in contact with the soft body
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly uint GetNumSensorContacts()
	{
		return (uint)mCollidingSensors.Count;
	}

	/// <summary>
	/// Get the i-th sensor that is in contact with the soft body
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly BodyID GetSensorContactBodyID(uint inIndex)
	{
		return mCollidingSensors[(int)inIndex].mBodyID;
	}

	/// <summary>
	/// Allow SoftBodyMotionProperties to construct us
	/// </summary>

	/// <summary>
	/// Constructor
	/// </summary>
	internal SoftBodyManifold(SoftBodyMotionProperties inMotionProperties)
	{
		mVertices = inMotionProperties.mVertices;
		mCollidingShapes = inMotionProperties.mCollidingShapes;
		mCollidingSensors = inMotionProperties.mCollidingSensors;
	}

	// using CollidingShape = SoftBodyMotionProperties::CollidingShape;
	// using CollidingSensor = SoftBodyMotionProperties::CollidingSensor;

	internal readonly List<SoftBodyVertex> mVertices;
	internal readonly List<SoftBodyMotionProperties.CollidingShape> mCollidingShapes;
	internal readonly List<SoftBodyMotionProperties.CollidingSensor> mCollidingSensors;
}
