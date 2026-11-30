// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Collections.Generic;

namespace Nolt;

/// <summary>
/// Filter class to test if two objects can collide based on their object layer. Used while finding collision pairs.
/// This implementation uses a table to determine if two layers can collide.
/// </summary>
public class ObjectLayerPairFilterTable : ObjectLayerPairFilter
{
	/// <summary>
	/// Get which bit corresponds to the pair (inLayer1, inLayer2)
	/// </summary>
	private size_t GetBit(ObjectLayer inLayer1, ObjectLayer inLayer2)
	{
		// We store the lower left half only, so swap the inputs when trying to access the top right half
		if (inLayer1 > inLayer2)
			(inLayer1, inLayer2) = (inLayer2, inLayer1);

		JPH.Assert(inLayer2 < mNumObjectLayers);

		// Calculate at which bit the entry for this pair resides
		// We use the fact that a row always starts at inLayer2 * (inLayer2 + 1) / 2
		// (this is the amount of bits needed to store a table of inLayer2 entries)
		size_t layer1 = inLayer1;
		size_t layer2 = inLayer2;
		return (layer2 * (layer2 + 1)) / 2 + layer1;
	}

	/// <summary>
	/// Constructs the table with inNumObjectLayers Layers, initially all layer pairs are disabled
	/// </summary>
	public ObjectLayerPairFilterTable(uint inNumObjectLayers)
	{
		mNumObjectLayers = inNumObjectLayers;

		// By default nothing collides
		// For the first layer we only need to store 1 bit, for the second 2 bits, for the third 3 bits, etc.
		// We use the formula Sum_i=1^N i = N * (N + 1) / 2 to calculate the size of the table
		int table_size = (int)((inNumObjectLayers * (inNumObjectLayers + 1) / 2 + 7) / 8);
		mTable.Resize(table_size, (uint8)0);
	}

	/// <summary>
	/// Get the number of object layers
	/// </summary>
	public uint GetNumObjectLayers()
	{
		return mNumObjectLayers;
	}

	/// <summary>
	/// Disable collision between two object layers
	/// </summary>
	public void DisableCollision(ObjectLayer inLayer1, ObjectLayer inLayer2)
	{
		size_t bit = GetBit(inLayer1, inLayer2);
		mTable[(int)(bit >> 3)] &= (byte)(0xff ^ (1 << (int)(bit & 0b111)));
	}

	/// <summary>
	/// Enable collision between two object layers
	/// </summary>
	public void EnableCollision(ObjectLayer inLayer1, ObjectLayer inLayer2)
	{
		size_t bit = GetBit(inLayer1, inLayer2);
		mTable[(int)(bit >> 3)] |= (byte)(1 << (int)(bit & 0b111));
	}

	/// <summary>
	/// Returns true if two layers can collide
	/// </summary>
	public override bool ShouldCollide(ObjectLayer inObject1, ObjectLayer inObject2)
	{
		// Test if the bit is set for this group pair
		size_t bit = GetBit(inObject1, inObject2);
		return (mTable[(int)(bit >> 3)] & (1 << (int)(bit & 0b111))) != 0;
	}

	/// <summary>
	/// The number of layers that this table supports
	/// </summary>
	private readonly uint mNumObjectLayers;

	/// <summary>
	/// The table of bits that indicates which layers collide
	/// </summary>
	private readonly List<uint8> mTable = [];
}
