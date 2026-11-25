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
	public CollisionGroup(GroupFilter inFilter, uint32 inGroupID, uint32 inSubGroupID)
	{
		mGroupFilter = inFilter;
		mGroupID = inGroupID;
		mSubGroupID = inSubGroupID;
	}

	/// <summary>
	/// Test if two collision groups are equal
	/// </summary>
	public static bool operator ==(in CollisionGroup inLHS, in CollisionGroup inRHS)
	{
		return inLHS.mGroupFilter == inRHS.mGroupFilter && inLHS.mGroupID == inRHS.mGroupID && inLHS.mSubGroupID == inRHS.mSubGroupID;
	}

	public static bool operator !=(in CollisionGroup inLHS, in CollisionGroup inRHS)
	{
		return !(inLHS == inRHS);
	}

	public override bool Equals(object? obj)
	{
		return obj is CollisionGroup other && this == other;
	}

	public override int GetHashCode()
	{
		throw new NotSupportedException();
	}

	/// <summary>
	/// Set the collision group filter
	/// </summary>
	public void SetGroupFilter(GroupFilter inFilter)
	{
		mGroupFilter = inFilter;
	}

	/// <summary>
	/// Get the collision group filter
	/// </summary>
	public readonly GroupFilter? GetGroupFilter()
	{
		return mGroupFilter;
	}

	/// <summary>
	/// Set the main group id for this object
	/// </summary>
	public void SetGroupID(uint32 inID)
	{
		mGroupID = inID;
	}

	public readonly uint32 GetGroupID()
	{
		return mGroupID;
	}

	/// <summary>
	/// Add this object to a sub group
	/// </summary>
	public void SetSubGroupID(uint32 inID)
	{
		mSubGroupID = inID;
	}

	public readonly uint32 GetSubGroupID()
	{
		return mSubGroupID;
	}

	/// <summary>
	/// Check if this object collides with another object
	/// </summary>
	public readonly bool CanCollide(in CollisionGroup inOther)
	{
		// Call the CanCollide function of the first group filter that's not null
		if (mGroupFilter != null)
			return mGroupFilter.CanCollide(this, inOther);
		else if (inOther.mGroupFilter != null)
			return inOther.mGroupFilter.CanCollide(inOther, this);
		else
			return true;
	}

	/// <summary>
	/// Saves the state of this object in binary form to inStream. Does not save group filter.
	/// </summary>
	public readonly void SaveBinaryState(StreamOut inStream)
	{
		inStream.Write(mGroupID);
		inStream.Write(mSubGroupID);
	}

	/// <summary>
	/// Restore the state of this object from inStream. Does not save group filter.
	/// </summary>
	public void RestoreBinaryState(StreamIn inStream)
	{
		inStream.Read(ref mGroupID);
		inStream.Read(ref mSubGroupID);
	}

	/// <summary>
	/// An invalid collision group
	/// </summary>
	public static readonly CollisionGroup sInvalid = new CollisionGroup();

	[Serialize(0)]
	private GroupFilter? mGroupFilter;

	[Serialize(1)]
	private uint32 mGroupID = cInvalidGroup;

	[Serialize(2)]
	private uint32 mSubGroupID = cInvalidSubGroup;
}
