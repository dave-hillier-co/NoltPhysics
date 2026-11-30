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
		_position = position;
		_invMass = invMass;
		_collisionPlane = collisionPlane;
		_largestPenetration = largestPenetration;
		_collidingShapeIndex = collidingShapeIndex;
	}

	/// <summary>
	/// Construct using a soft body vertex
	/// </summary>
	public unsafe CollideSoftBodyVertexIterator(ref SoftBodyVertex vertices)
	{
		_position = new StridedPtr<Vec3>((Vec3*)Unsafe.AsPointer(ref vertices.mPosition), Unsafe.SizeOf<SoftBodyVertex>());
		_invMass = new StridedPtr<float>((float*)Unsafe.AsPointer(ref vertices.mInvMass), Unsafe.SizeOf<SoftBodyVertex>());
		_collisionPlane = new StridedPtr<Plane>((Plane*)Unsafe.AsPointer(ref vertices.mCollisionPlane), Unsafe.SizeOf<SoftBodyVertex>());
		_largestPenetration = new StridedPtr<float>((float*)Unsafe.AsPointer(ref vertices.mLargestPenetration), Unsafe.SizeOf<SoftBodyVertex>());
		_collidingShapeIndex = new StridedPtr<int>((int*)Unsafe.AsPointer(ref vertices.mCollidingShapeIndex), Unsafe.SizeOf<SoftBodyVertex>());
	}

	// Default assignment: CollideSoftBodyVertexIterator &operator = (const CollideSoftBodyVertexIterator &) = default; (C# assignment copies the fields)

	/// <summary>
	/// Equality operator.
	/// Note: Only used to determine end iterator, so we only compare position.
	/// </summary>
	public static bool operator !=(in CollideSoftBodyVertexIterator lhs, in CollideSoftBodyVertexIterator rhs) => lhs._position != rhs._position;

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
		++lhs._position;
		++lhs._invMass;
		++lhs._collisionPlane;
		++lhs._largestPenetration;
		++lhs._collidingShapeIndex;
		return lhs;
	}

	/// <summary>
	/// Add an offset
	/// Note: Only used to determine end iterator, so we only set position.
	/// </summary>
	public static CollideSoftBodyVertexIterator operator +(in CollideSoftBodyVertexIterator lhs, int offset) => new CollideSoftBodyVertexIterator(lhs._position + offset, new StridedPtr<float>(), new StridedPtr<Plane>(), new StridedPtr<float>(), new StridedPtr<int>());

	/// <summary>
	/// Get the position of the current vertex
	/// </summary>
	public readonly Vec3 GetPosition() => _position.Value;

	/// <summary>
	/// Get the inverse mass of the current vertex
	/// </summary>
	public readonly float GetInvMass() => _invMass.Value;

	/// <summary>
	/// Update penetration of the current vertex
	/// @return Returns true if the vertex has the largest penetration so far, this means you need to follow up by calling SetCollision
	/// </summary>
	public readonly bool UpdatePenetration(float largestPenetration)
	{
		ref float penetration = ref _largestPenetration.Value;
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
		ref Plane collisionPlane = ref _collisionPlane.Value;
		collisionPlane = inCollisionPlane;
		ref int collidingShapeIndex = ref _collidingShapeIndex.Value;
		collidingShapeIndex = inCollidingShapeIndex;
	}

	/// <summary>
	/// Input data
	/// </summary>
	private StridedPtr<Vec3> _position;
	private StridedPtr<float> _invMass;

	/// <summary>
	/// Output data
	/// </summary>
	private StridedPtr<Plane> _collisionPlane;
	private StridedPtr<float> _largestPenetration;
	private StridedPtr<int> _collidingShapeIndex;
}
