// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Implementation of GroupFilter that stores a bit table with one bit per sub shape ID pair to determine if they collide or not
///
/// The collision rules:
/// - If one of the objects is in the cInvalidGroup the objects will collide.
/// - If the objects are in different groups they will collide.
/// - If they're in the same group but their collision filter is different they will not collide.
/// - If they're in the same group and their collision filters match, we'll use the SubGroupID and the table below.
///
/// For N = 6 sub groups the table will look like:
///
///		            sub group 1 ---&gt;
///		sub group 2 x.....
///		     |      ox....
///		     |      oox...
///		     V      ooox..
///		            oooox.
///		            ooooox
///
/// * 'x' means sub group 1 == sub group 2 and we define this to never collide.
/// * 'o' is a bit that we have to store that defines if the sub groups collide or not.
/// * '.' is a bit we don't need to store because the table is symmetric, we take care that group 2 &gt; group 1 by swapping sub group 1 and sub group 2 if needed.
///
/// The total number of bits we need to store is (N * (N - 1)) / 2
/// </summary>
public sealed class GroupFilterTable : GroupFilter
{
	// using GroupID = CollisionGroup::GroupID;
	// using SubGroupID = CollisionGroup::SubGroupID;

	/// <summary>
	/// Get which bit corresponds to the pair (inSubGroup1, inSubGroup2)
	/// </summary>
	private int GetBit(uint32 subGroup1, uint32 subGroup2)
	{
		JPH.Assert(subGroup1 != subGroup2);

		// We store the lower left half only, so swap the inputs when trying to access the top right half
		if (subGroup1 > subGroup2)
			(subGroup1, subGroup2) = (subGroup2, subGroup1);

		JPH.Assert(subGroup2 < _numSubGroups);

		// Calculate at which bit the entry for this pair resides
		// We use the fact that a row always starts at inSubGroup2 * (inSubGroup2 - 1) / 2
		// (this is the amount of bits needed to store a table of inSubGroup2 entries)
		return (int)((subGroup2 * (subGroup2 - 1)) / 2 + subGroup1);
	}

	/// <summary>
	/// Constructs the table with inNumSubGroups subgroups, initially all collision pairs are enabled except when the sub group ID is the same
	/// </summary>
	public GroupFilterTable() : this(0)
	{
	}

	public GroupFilterTable(uint numSubGroups)
	{
		_numSubGroups = numSubGroups;

		// By default everything collides
		int tableSize = (int)(((numSubGroups * (numSubGroups - 1)) / 2 + 7) / 8);
		_table.Resize(tableSize, (uint8)0xff);
	}

	/// <summary>
	/// Copy constructor
	/// </summary>
	public GroupFilterTable(GroupFilterTable rhs)
	{
		_numSubGroups = rhs._numSubGroups;
		_table = new List<uint8>(rhs._table);
	}

	/// <summary>
	/// Disable collision between two sub groups
	/// </summary>
	public void DisableCollision(uint32 subGroup1, uint32 subGroup2)
	{
		int bit = GetBit(subGroup1, subGroup2);
		_table[bit >> 3] &= (uint8)(0xff ^ (1 << (bit & 0b111)));
	}

	/// <summary>
	/// Enable collision between two sub groups
	/// </summary>
	public void EnableCollision(uint32 subGroup1, uint32 subGroup2)
	{
		int bit = GetBit(subGroup1, subGroup2);
		_table[bit >> 3] |= (uint8)(1 << (bit & 0b111));
	}

	/// <summary>
	/// Check if the collision between two subgroups is enabled
	/// </summary>
	public bool IsCollisionEnabled(uint32 subGroup1, uint32 subGroup2)
	{
		// Test if the bit is set for this group pair
		int bit = GetBit(subGroup1, subGroup2);
		return (_table[bit >> 3] & (1 << (bit & 0b111))) != 0;
	}

	/// <summary>
	/// Checks if two CollisionGroups collide
	/// </summary>
	public override bool CanCollide(in CollisionGroup group1, in CollisionGroup group2)
	{
		// If one of the groups is cInvalidGroup the objects will collide (note that the if following this if will ensure that group2 is not cInvalidGroup)
		if (group1.GetGroupID() == CollisionGroup.cInvalidGroup)
			return true;

		// If the objects are in different groups, they collide
		if (group1.GetGroupID() != group2.GetGroupID())
			return true;

		// If the collision filters do not match, but they're in the same group we ignore the collision
		if (group1.GetGroupFilter() != group2.GetGroupFilter())
			return false;

		// If they are in the same sub group, they don't collide
		if (group1.GetSubGroupID() == group2.GetSubGroupID())
			return false;

		// Check the bit table
		return IsCollisionEnabled(group1.GetSubGroupID(), group2.GetSubGroupID());
	}

	// See: GroupFilter::SaveBinaryState
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(_numSubGroups);
		stream.Write(_table);
	}

	// See: GroupFilter::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref _numSubGroups);
		stream.Read(ref _table);
	}

	/// <summary>
	/// The number of subgroups that this group filter supports
	/// </summary>
	[Serialize(0, "mNumSubGroups")]
	private uint _numSubGroups;

	/// <summary>
	/// The table of bits that indicates which pairs collide
	/// </summary>
	[Serialize(1, "mTable")]
	private List<uint8> _table = new();
}
