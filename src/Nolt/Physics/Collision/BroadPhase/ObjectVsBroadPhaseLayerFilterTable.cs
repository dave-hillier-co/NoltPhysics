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
	private size_t GetBit(ObjectLayer layer1, BroadPhaseLayer layer2) =>
		// Calculate at which bit the entry for this pair resides
		(size_t)layer1 * _numBroadPhaseLayers + (uint8)layer2;

	/// <summary>
	/// Construct the table
	/// @param inBroadPhaseLayerInterface The broad phase layer interface that maps object layers to broad phase layers
	/// @param inNumBroadPhaseLayers Number of broad phase layers
	/// @param inObjectLayerPairFilter The object layer pair filter that determines which object layers can collide
	/// @param inNumObjectLayers Number of object layers
	/// </summary>
	public ObjectVsBroadPhaseLayerFilterTable(BroadPhaseLayerInterface broadPhaseLayerInterface, uint numBroadPhaseLayers, ObjectLayerPairFilter objectLayerPairFilter, uint numObjectLayers)
	{
		_numBroadPhaseLayers = numBroadPhaseLayers;

		// Resize table and set all entries to false
		_table.Resize((int)((numBroadPhaseLayers * numObjectLayers + 7) / 8), (uint8)0);

		// Loop over all object layer pairs
		for (ObjectLayer o1 = 0; o1 < numObjectLayers; ++o1)
			for (ObjectLayer o2 = 0; o2 < numObjectLayers; ++o2)
			{
				// Get the broad phase layer for the second object layer
				BroadPhaseLayer b2 = broadPhaseLayerInterface.GetBroadPhaseLayer(o2);
				JPH.Assert((uint8)b2 < numBroadPhaseLayers);

				// If the object layers collide then so should the object and broadphase layer
				if (objectLayerPairFilter.ShouldCollide(o1, o2))
				{
					size_t bit = GetBit(o1, b2);
					_table[(int)(bit >> 3)] |= (uint8)(1 << (int)(bit & 0b111));
				}
			}
	}

	/// <summary>
	/// Returns true if an object layer should collide with a broadphase layer
	/// </summary>
	public override bool ShouldCollide(ObjectLayer layer1, BroadPhaseLayer layer2)
	{
		size_t bit = GetBit(layer1, layer2);
		return (_table[(int)(bit >> 3)] & (1 << (int)(bit & 0b111))) != 0;
	}

	/// <summary>
	/// Get the total number of broadphase layers
	/// </summary>
	public uint GetNumBroadPhaseLayers() => _numBroadPhaseLayers;

	/// <summary>
	/// The total number of broadphase layers
	/// </summary>
	private readonly uint _numBroadPhaseLayers;

	/// <summary>
	/// The table of bits that indicates which layers collide
	/// </summary>
	private readonly List<uint8> _table = new();
}
