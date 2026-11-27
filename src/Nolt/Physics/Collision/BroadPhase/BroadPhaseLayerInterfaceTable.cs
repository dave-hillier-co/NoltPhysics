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
	public BroadPhaseLayerInterfaceTable(uint inNumObjectLayers, uint inNumBroadPhaseLayers)
	{
		mNumBroadPhaseLayers = inNumBroadPhaseLayers;
		mObjectToBroadPhase.Resize((int)inNumObjectLayers, new BroadPhaseLayer(0));
	}

	public void MapObjectToBroadPhaseLayer(ObjectLayer inObjectLayer, BroadPhaseLayer inBroadPhaseLayer)
	{
		JPH.Assert((uint8)inBroadPhaseLayer < mNumBroadPhaseLayers);
		mObjectToBroadPhase[inObjectLayer] = inBroadPhaseLayer;
	}

	public override uint GetNumBroadPhaseLayers()
	{
		return mNumBroadPhaseLayers;
	}

	public override BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer inLayer)
	{
		return mObjectToBroadPhase[inLayer];
	}

	private uint mNumBroadPhaseLayers;
	private List<BroadPhaseLayer> mObjectToBroadPhase = new List<BroadPhaseLayer>();
}
