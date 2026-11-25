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
#if JPH_PROFILE_ENABLED
		mBroadPhaseLayerNames.Resize((int)inNumBroadPhaseLayers, "Undefined");
#endif // JPH_EXTERNAL_PROFILE || JPH_PROFILE_ENABLED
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

#if JPH_PROFILE_ENABLED
	public void SetBroadPhaseLayerName(BroadPhaseLayer inLayer, string inName)
	{
		mBroadPhaseLayerNames[(uint8)inLayer] = inName;
	}

	public override string GetBroadPhaseLayerName(BroadPhaseLayer inLayer)
	{
		return mBroadPhaseLayerNames[(uint8)inLayer];
	}
#endif // JPH_EXTERNAL_PROFILE || JPH_PROFILE_ENABLED

	private uint mNumBroadPhaseLayers;
	private List<BroadPhaseLayer> mObjectToBroadPhase = new List<BroadPhaseLayer>();
#if JPH_PROFILE_ENABLED
	private List<string> mBroadPhaseLayerNames = new List<string>();
#endif // JPH_EXTERNAL_PROFILE || JPH_PROFILE_ENABLED
}
