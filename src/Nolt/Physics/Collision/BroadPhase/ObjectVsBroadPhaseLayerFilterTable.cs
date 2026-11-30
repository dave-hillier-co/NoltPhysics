// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Class that determines if an object layer can collide with a broadphase layer.
/// This implementation uses a table and constructs itself from an ObjectLayerPairFilter and a BroadPhaseLayerInterface.
/// </summary>
public class ObjectVsBroadPhaseLayerFilterTable : ObjectVsBroadPhaseLayerFilter
{
	/// <summary>
	/// Get which bit corresponds to the pair (inLayer1, inLayer2)
	/// </summary>
	private size_t GetBit(ObjectLayer inLayer1, BroadPhaseLayer inLayer2)
	{
		// Calculate at which bit the entry for this pair resides
		return (size_t)inLayer1 * mNumBroadPhaseLayers + (uint8)inLayer2;
	}

	/// <summary>
	/// Construct the table
	/// @param inBroadPhaseLayerInterface The broad phase layer interface that maps object layers to broad phase layers
	/// @param inNumBroadPhaseLayers Number of broad phase layers
	/// @param inObjectLayerPairFilter The object layer pair filter that determines which object layers can collide
	/// @param inNumObjectLayers Number of object layers
	/// </summary>
	public ObjectVsBroadPhaseLayerFilterTable(BroadPhaseLayerInterface inBroadPhaseLayerInterface, uint inNumBroadPhaseLayers, ObjectLayerPairFilter inObjectLayerPairFilter, uint inNumObjectLayers)
	{
		mNumBroadPhaseLayers = inNumBroadPhaseLayers;

		// Resize table and set all entries to false
		mTable.Resize((int)((inNumBroadPhaseLayers * inNumObjectLayers + 7) / 8), (uint8)0);

		// Loop over all object layer pairs
		for (ObjectLayer o1 = 0; o1 < inNumObjectLayers; ++o1)
			for (ObjectLayer o2 = 0; o2 < inNumObjectLayers; ++o2)
			{
				// Get the broad phase layer for the second object layer
				BroadPhaseLayer b2 = inBroadPhaseLayerInterface.GetBroadPhaseLayer(o2);
				JPH.Assert((uint8)b2 < inNumBroadPhaseLayers);

				// If the object layers collide then so should the object and broadphase layer
				if (inObjectLayerPairFilter.ShouldCollide(o1, o2))
				{
					size_t bit = GetBit(o1, b2);
					mTable[(int)(bit >> 3)] |= (uint8)(1 << (int)(bit & 0b111));
				}
			}
	}

	/// <summary>
	/// Returns true if an object layer should collide with a broadphase layer
	/// </summary>
	public override bool ShouldCollide(ObjectLayer inLayer1, BroadPhaseLayer inLayer2)
	{
		size_t bit = GetBit(inLayer1, inLayer2);
		return (mTable[(int)(bit >> 3)] & (1 << (int)(bit & 0b111))) != 0;
	}

	/// <summary>
	/// Get the total number of broadphase layers
	/// </summary>
	public uint GetNumBroadPhaseLayers()
	{
		return mNumBroadPhaseLayers;
	}

	/// <summary>
	/// The total number of broadphase layers
	/// </summary>
	private readonly uint mNumBroadPhaseLayers;

	/// <summary>
	/// The table of bits that indicates which layers collide
	/// </summary>
	private readonly List<uint8> mTable = new();
}
