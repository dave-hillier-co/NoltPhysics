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
	public readonly List<SoftBodyVertex> GetVertices() => _vertices;

	/// <summary>
	/// Check if a vertex has collided with something in this update
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly bool HasContact(in SoftBodyVertex vertex) => vertex.mHasContact;

	/// <summary>
	/// Get the local space contact point (multiply by GetCenterOfMassTransform() of the soft body to get world space)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 GetLocalContactPoint(in SoftBodyVertex vertex) => vertex.mPosition - vertex.mCollisionPlane.SignedDistance(vertex.mPosition) * vertex.mCollisionPlane.GetNormal();

	/// <summary>
	/// Get the contact normal for the vertex (assumes there is a contact).
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly Vec3 GetContactNormal(in SoftBodyVertex vertex) => -vertex.mCollisionPlane.GetNormal();

	/// <summary>
	/// Get the body with which the vertex has collided in this update
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly BodyID GetContactBodyID(in SoftBodyVertex vertex)
	{
		if (!vertex.mHasContact)
			return new BodyID();

		// If this is a CCD contact, the BodyID is encoded in mCollidingShapeIndex
		if ((vertex.mCollidingShapeIndex & unchecked((int)BodyID.cBroadPhaseBit)) != 0)
			return new BodyID((uint32)vertex.mCollidingShapeIndex ^ BodyID.cBroadPhaseBit);

		// Otherwise we can get it from mCollidingShapes
		return _collidingShapes[vertex.mCollidingShapeIndex].mBodyID;
	}

	/// <summary>
	/// Get the number of sensors that are in contact with the soft body
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly uint GetNumSensorContacts() => (uint)_collidingSensors.Count;

	/// <summary>
	/// Get the i-th sensor that is in contact with the soft body
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly BodyID GetSensorContactBodyID(uint index) => _collidingSensors[(int)index].mBodyID;

	/// <summary>
	/// Allow SoftBodyMotionProperties to construct us
	/// </summary>

	/// <summary>
	/// Constructor
	/// </summary>
	internal SoftBodyManifold(SoftBodyMotionProperties motionProperties)
	{
		_vertices = motionProperties._vertices;
		_collidingShapes = motionProperties._collidingShapes;
		_collidingSensors = motionProperties._collidingSensors;
	}

	// using CollidingShape = SoftBodyMotionProperties::CollidingShape;
	// using CollidingSensor = SoftBodyMotionProperties::CollidingSensor;

	internal readonly List<SoftBodyVertex> _vertices;
	internal readonly List<SoftBodyMotionProperties.CollidingShape> _collidingShapes;
	internal readonly List<SoftBodyMotionProperties.CollidingSensor> _collidingSensors;
}
