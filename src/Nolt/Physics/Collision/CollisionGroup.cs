// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Two objects collide with each other if:
/// - Both don't have a group filter
/// - The first group filter says that the objects can collide
/// - Or if there's no filter for the first object, the second group filter says the objects can collide
/// </summary>
public struct CollisionGroup
{
	// using GroupID = uint32;
	// using SubGroupID = uint32;

	public const uint32 cInvalidGroup = ~(uint32)0;
	public const uint32 cInvalidSubGroup = ~(uint32)0;

	/// <summary>
	/// Default constructor
	/// </summary>
	public CollisionGroup()
	{
	}

	/// <summary>
	/// Construct with all properties
	/// </summary>
	public CollisionGroup(GroupFilter filter, uint32 groupID, uint32 subGroupID)
	{
		_groupFilter = filter;
		_groupID = groupID;
		_subGroupID = subGroupID;
	}

	/// <summary>
	/// Test if two collision groups are equal
	/// </summary>
	public static bool operator ==(in CollisionGroup lhs, in CollisionGroup rhs) => lhs._groupFilter == rhs._groupFilter && lhs._groupID == rhs._groupID && lhs._subGroupID == rhs._subGroupID;

	public static bool operator !=(in CollisionGroup lhs, in CollisionGroup rhs) => !(lhs == rhs);

	public override readonly bool Equals(object? obj) => obj is CollisionGroup other && this == other;

	public override int GetHashCode() => throw new NotSupportedException();

	/// <summary>
	/// Set the collision group filter
	/// </summary>
	public void SetGroupFilter(GroupFilter filter) => _groupFilter = filter;

	/// <summary>
	/// Get the collision group filter
	/// </summary>
	public readonly GroupFilter? GetGroupFilter() => _groupFilter;

	/// <summary>
	/// Set the main group id for this object
	/// </summary>
	public void SetGroupID(uint32 id) => _groupID = id;

	public readonly uint32 GetGroupID() => _groupID;

	/// <summary>
	/// Add this object to a sub group
	/// </summary>
	public void SetSubGroupID(uint32 id) => _subGroupID = id;

	public readonly uint32 GetSubGroupID() => _subGroupID;

	/// <summary>
	/// Check if this object collides with another object
	/// </summary>
	public readonly bool CanCollide(in CollisionGroup other)
	{
		// Call the CanCollide function of the first group filter that's not null
		if (_groupFilter != null)
			return _groupFilter.CanCollide(this, other);
		else if (other._groupFilter != null)
			return other._groupFilter.CanCollide(other, this);
		else
			return true;
	}

	/// <summary>
	/// Saves the state of this object in binary form to inStream. Does not save group filter.
	/// </summary>
	public readonly void SaveBinaryState(StreamOut stream)
	{
		stream.Write(_groupID);
		stream.Write(_subGroupID);
	}

	/// <summary>
	/// Restore the state of this object from inStream. Does not save group filter.
	/// </summary>
	public void RestoreBinaryState(StreamIn stream)
	{
		stream.Read(ref _groupID);
		stream.Read(ref _subGroupID);
	}

	/// <summary>
	/// An invalid collision group
	/// </summary>
	public static readonly CollisionGroup sInvalid = new();

	[Serialize(0, "mGroupFilter")]
	private GroupFilter? _groupFilter;

	[Serialize(1, "mGroupID")]
	private uint32 _groupID = cInvalidGroup;

	[Serialize(2, "mSubGroupID")]
	private uint32 _subGroupID = cInvalidSubGroup;
}
