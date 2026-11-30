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
		mNumBroadPhaseLayers = numBroadPhaseLayers;
		mObjectToBroadPhase.Resize((int)numObjectLayers, new BroadPhaseLayer(0));
	}

	public void MapObjectToBroadPhaseLayer(ObjectLayer objectLayer, BroadPhaseLayer broadPhaseLayer)
	{
		JPH.Assert((uint8)broadPhaseLayer < mNumBroadPhaseLayers);
		mObjectToBroadPhase[objectLayer] = broadPhaseLayer;
	}

	public override uint GetNumBroadPhaseLayers() => mNumBroadPhaseLayers;

	public override BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer layer) => mObjectToBroadPhase[layer];

	private readonly uint mNumBroadPhaseLayers;
	private readonly List<BroadPhaseLayer> mObjectToBroadPhase = new();
}
