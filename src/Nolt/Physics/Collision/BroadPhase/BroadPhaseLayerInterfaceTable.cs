// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// BroadPhaseLayerInterface implementation.
/// This defines a mapping between object and broadphase layers.
/// This implementation uses a simple table
/// </summary>
public class BroadPhaseLayerInterfaceTable : BroadPhaseLayerInterface
{
	public BroadPhaseLayerInterfaceTable(uint numObjectLayers, uint numBroadPhaseLayers)
	{
		_numBroadPhaseLayers = numBroadPhaseLayers;
		_objectToBroadPhase.Resize((int)numObjectLayers, new BroadPhaseLayer(0));
	}

	public void MapObjectToBroadPhaseLayer(ObjectLayer objectLayer, BroadPhaseLayer broadPhaseLayer)
	{
		JPH.Assert((uint8)broadPhaseLayer < _numBroadPhaseLayers);
		_objectToBroadPhase[objectLayer] = broadPhaseLayer;
	}

	public override uint GetNumBroadPhaseLayers() => _numBroadPhaseLayers;

	public override BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer layer) => _objectToBroadPhase[layer];

	private readonly uint _numBroadPhaseLayers;
	private readonly List<BroadPhaseLayer> _objectToBroadPhase = new();
}
