// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Class that allows iterating over the vertices of a soft body.
/// It tracks the largest penetration and allows storing the resulting collision in a different structure than the soft body vertex itself.
/// </summary>
public struct CollideSoftBodyVertexIterator
{
	// Default constructor: CollideSoftBodyVertexIterator() = default; (C# structs have an implicit parameterless constructor)
	// Copy constructor: CollideSoftBodyVertexIterator(const CollideSoftBodyVertexIterator &) = default; (a copy is plain assignment)

	/// <summary>
	/// Construct using (strided) pointers
	/// </summary>
	public CollideSoftBodyVertexIterator(in StridedPtr<Vec3> inPosition, in StridedPtr<float> inInvMass, in StridedPtr<Plane> inCollisionPlane, in StridedPtr<float> inLargestPenetration, in StridedPtr<int> inCollidingShapeIndex)
	{
		mPosition = inPosition;
		mInvMass = inInvMass;
		mCollisionPlane = inCollisionPlane;
		mLargestPenetration = inLargestPenetration;
		mCollidingShapeIndex = inCollidingShapeIndex;
	}

	/// <summary>
	/// Construct using a soft body vertex
	/// </summary>
	// PORT-TODO(memory): the StridedPtrs keep the address of a field of an element of inVertices after the call returns; the element storage must stay pinned while they are used
	public CollideSoftBodyVertexIterator(ref SoftBodyVertex inVertices)
	{
		mPosition = new StridedPtr<Vec3>(ref inVertices.mPosition, Unsafe.SizeOf<SoftBodyVertex>());
		mInvMass = new StridedPtr<float>(ref inVertices.mInvMass, Unsafe.SizeOf<SoftBodyVertex>());
		mCollisionPlane = new StridedPtr<Plane>(ref inVertices.mCollisionPlane, Unsafe.SizeOf<SoftBodyVertex>());
		mLargestPenetration = new StridedPtr<float>(ref inVertices.mLargestPenetration, Unsafe.SizeOf<SoftBodyVertex>());
		mCollidingShapeIndex = new StridedPtr<int>(ref inVertices.mCollidingShapeIndex, Unsafe.SizeOf<SoftBodyVertex>());
	}

	// Default assignment: CollideSoftBodyVertexIterator &operator = (const CollideSoftBodyVertexIterator &) = default; (C# assignment copies the fields)

	/// <summary>
	/// Equality operator.
	/// Note: Only used to determine end iterator, so we only compare position.
	/// </summary>
	public static bool operator !=(in CollideSoftBodyVertexIterator inLHS, in CollideSoftBodyVertexIterator inRHS)
	{
		return inLHS.mPosition != inRHS.mPosition;
	}

	// Required by C#: not in the source
	public static bool operator ==(in CollideSoftBodyVertexIterator inLHS, in CollideSoftBodyVertexIterator inRHS)
	{
		return !(inLHS != inRHS);
	}

	// Required by C#: not in the source
	public override bool Equals(object inObject)
	{
		return inObject is CollideSoftBodyVertexIterator other && this == other;
	}

	// Required by C#: not in the source. A type without a hash is never used as a key in the source.
	public override int GetHashCode()
	{
		throw new NotSupportedException();
	}

	/// <summary>
	/// Next vertex
	/// </summary>
	public static CollideSoftBodyVertexIterator operator ++(CollideSoftBodyVertexIterator inLHS)
	{
		++inLHS.mPosition;
		++inLHS.mInvMass;
		++inLHS.mCollisionPlane;
		++inLHS.mLargestPenetration;
		++inLHS.mCollidingShapeIndex;
		return inLHS;
	}

	/// <summary>
	/// Add an offset
	/// Note: Only used to determine end iterator, so we only set position.
	/// </summary>
	public static CollideSoftBodyVertexIterator operator +(in CollideSoftBodyVertexIterator inLHS, int inOffset)
	{
		return new CollideSoftBodyVertexIterator(inLHS.mPosition + inOffset, new StridedPtr<float>(), new StridedPtr<Plane>(), new StridedPtr<float>(), new StridedPtr<int>());
	}

	/// <summary>
	/// Get the position of the current vertex
	/// </summary>
	public readonly Vec3 GetPosition()
	{
		return mPosition.Value;
	}

	/// <summary>
	/// Get the inverse mass of the current vertex
	/// </summary>
	public readonly float GetInvMass()
	{
		return mInvMass.Value;
	}

	/// <summary>
	/// Update penetration of the current vertex
	/// @return Returns true if the vertex has the largest penetration so far, this means you need to follow up by calling SetCollision
	/// </summary>
	// PORT-TODO(readonly): const member writes through the StridedPtr field (the pointer is not const in the source), which a C# readonly member cannot do without a ref to Value
	public readonly bool UpdatePenetration(float inLargestPenetration)
	{
		ref float penetration = ref mLargestPenetration.Value;
		if (penetration >= inLargestPenetration)
			return false;
		penetration = inLargestPenetration;
		return true;
	}

	/// <summary>
	/// Update the collision of the current vertex
	/// </summary>
	// PORT-TODO(readonly): const member writes through the StridedPtr fields (the pointers are not const in the source), which a C# readonly member cannot do
	public readonly void SetCollision(in Plane inCollisionPlane, int inCollidingShapeIndex)
	{
		mCollisionPlane.Value = inCollisionPlane;
		mCollidingShapeIndex.Value = inCollidingShapeIndex;
	}

	/// <summary>
	/// Input data
	/// </summary>
	private StridedPtr<Vec3> mPosition;
	private StridedPtr<float> mInvMass;

	/// <summary>
	/// Output data
	/// </summary>
	private StridedPtr<Plane> mCollisionPlane;
	private StridedPtr<float> mLargestPenetration;
	private StridedPtr<int> mCollidingShapeIndex;
}
