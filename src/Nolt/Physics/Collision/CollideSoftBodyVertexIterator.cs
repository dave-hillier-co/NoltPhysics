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
	public CollideSoftBodyVertexIterator(in StridedPtr<Vec3> position, in StridedPtr<float> invMass, in StridedPtr<Plane> collisionPlane, in StridedPtr<float> largestPenetration, in StridedPtr<int> collidingShapeIndex)
	{
		mPosition = position;
		mInvMass = invMass;
		mCollisionPlane = collisionPlane;
		mLargestPenetration = largestPenetration;
		mCollidingShapeIndex = collidingShapeIndex;
	}

	/// <summary>
	/// Construct using a soft body vertex
	/// </summary>
	public unsafe CollideSoftBodyVertexIterator(ref SoftBodyVertex vertices)
	{
		mPosition = new StridedPtr<Vec3>((Vec3*)Unsafe.AsPointer(ref vertices.mPosition), Unsafe.SizeOf<SoftBodyVertex>());
		mInvMass = new StridedPtr<float>((float*)Unsafe.AsPointer(ref vertices.mInvMass), Unsafe.SizeOf<SoftBodyVertex>());
		mCollisionPlane = new StridedPtr<Plane>((Plane*)Unsafe.AsPointer(ref vertices.mCollisionPlane), Unsafe.SizeOf<SoftBodyVertex>());
		mLargestPenetration = new StridedPtr<float>((float*)Unsafe.AsPointer(ref vertices.mLargestPenetration), Unsafe.SizeOf<SoftBodyVertex>());
		mCollidingShapeIndex = new StridedPtr<int>((int*)Unsafe.AsPointer(ref vertices.mCollidingShapeIndex), Unsafe.SizeOf<SoftBodyVertex>());
	}

	// Default assignment: CollideSoftBodyVertexIterator &operator = (const CollideSoftBodyVertexIterator &) = default; (C# assignment copies the fields)

	/// <summary>
	/// Equality operator.
	/// Note: Only used to determine end iterator, so we only compare position.
	/// </summary>
	public static bool operator !=(in CollideSoftBodyVertexIterator lhs, in CollideSoftBodyVertexIterator rhs) => lhs.mPosition != rhs.mPosition;

	// Required by C#: not in the source
	public static bool operator ==(in CollideSoftBodyVertexIterator lhs, in CollideSoftBodyVertexIterator rhs) => !(lhs != rhs);

	// Required by C#: not in the source
	public override readonly bool Equals(object inObject) => inObject is CollideSoftBodyVertexIterator other && this == other;

	// Required by C#: not in the source. A type without a hash is never used as a key in the source.
	public override int GetHashCode() => throw new NotSupportedException();

	/// <summary>
	/// Next vertex
	/// </summary>
	public static CollideSoftBodyVertexIterator operator ++(CollideSoftBodyVertexIterator lhs)
	{
		++lhs.mPosition;
		++lhs.mInvMass;
		++lhs.mCollisionPlane;
		++lhs.mLargestPenetration;
		++lhs.mCollidingShapeIndex;
		return lhs;
	}

	/// <summary>
	/// Add an offset
	/// Note: Only used to determine end iterator, so we only set position.
	/// </summary>
	public static CollideSoftBodyVertexIterator operator +(in CollideSoftBodyVertexIterator lhs, int offset) => new CollideSoftBodyVertexIterator(lhs.mPosition + offset, new StridedPtr<float>(), new StridedPtr<Plane>(), new StridedPtr<float>(), new StridedPtr<int>());

	/// <summary>
	/// Get the position of the current vertex
	/// </summary>
	public readonly Vec3 GetPosition() => mPosition.Value;

	/// <summary>
	/// Get the inverse mass of the current vertex
	/// </summary>
	public readonly float GetInvMass() => mInvMass.Value;

	/// <summary>
	/// Update penetration of the current vertex
	/// @return Returns true if the vertex has the largest penetration so far, this means you need to follow up by calling SetCollision
	/// </summary>
	public readonly bool UpdatePenetration(float largestPenetration)
	{
		ref float penetration = ref mLargestPenetration.Value;
		if (penetration >= largestPenetration)
			return false;
		penetration = largestPenetration;
		return true;
	}

	/// <summary>
	/// Update the collision of the current vertex
	/// </summary>
	public readonly void SetCollision(in Plane inCollisionPlane, int inCollidingShapeIndex)
	{
		ref Plane collisionPlane = ref mCollisionPlane.Value;
		collisionPlane = inCollisionPlane;
		ref int collidingShapeIndex = ref mCollidingShapeIndex.Value;
		collidingShapeIndex = inCollidingShapeIndex;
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
