// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// BroadPhaseLayerInterface implementation.
/// This defines a mapping between object and broadphase layers.
/// This implementation works together with ObjectLayerPairFilterMask and ObjectVsBroadPhaseLayerFilterMask.
/// A broadphase layer is suitable for an object if its group &amp; inGroupsToInclude is not zero and its group &amp; inGroupsToExclude is zero.
/// The broadphase layers are iterated from lowest to highest value and the first one that matches is taken. If none match then it takes the last layer.
/// </summary>
public class BroadPhaseLayerInterfaceMask : BroadPhaseLayerInterface
{
	public BroadPhaseLayerInterfaceMask(uint inNumBroadPhaseLayers)
	{
		JPH.Assert(inNumBroadPhaseLayers > 0);
		mMapping.Resize((int)inNumBroadPhaseLayers);

#if JPH_PROFILE_ENABLED
		mBroadPhaseLayerNames.Resize((int)inNumBroadPhaseLayers, "Undefined");
#endif // JPH_EXTERNAL_PROFILE || JPH_PROFILE_ENABLED
	}

	// Configures a broadphase layer.
	public void ConfigureLayer(BroadPhaseLayer inBroadPhaseLayer, uint32 inGroupsToInclude, uint32 inGroupsToExclude)
	{
		JPH.Assert((uint8)inBroadPhaseLayer < (uint)mMapping.Count);
		ref Mapping m = ref CollectionsMarshal.AsSpan(mMapping)[(uint8)inBroadPhaseLayer];
		m.mGroupsToInclude = inGroupsToInclude;
		m.mGroupsToExclude = inGroupsToExclude;
	}

	public override uint GetNumBroadPhaseLayers()
	{
		return (uint)mMapping.Count;
	}

	public override BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer inLayer)
	{
		// Try to find the first broadphase layer that matches
		uint32 group = ObjectLayerPairFilterMask.sGetGroup(inLayer);
		for (int i = 0; i < mMapping.Count; i++)
		{
			Mapping m = mMapping[i];
			if ((group & m.mGroupsToInclude) != 0 && (group & m.mGroupsToExclude) == 0)
				return new BroadPhaseLayer((uint8)i);
		}

		// Fall back to the last broadphase layer
		return new BroadPhaseLayer((uint8)(mMapping.Count - 1));
	}

	/// <summary>
	/// Returns true if an object layer should collide with a broadphase layer, this function is being called from ObjectVsBroadPhaseLayerFilterMask
	/// </summary>
	public bool ShouldCollide(ObjectLayer inLayer1, BroadPhaseLayer inLayer2)
	{
		uint32 mask = ObjectLayerPairFilterMask.sGetMask(inLayer1);
		ref Mapping m = ref CollectionsMarshal.AsSpan(mMapping)[(uint8)inLayer2];
		return Unsafe.AreSame(ref m, ref CollectionsMarshal.AsSpan(mMapping)[^1]) // Last layer may collide with anything
			|| (m.mGroupsToInclude & mask) != 0; // Mask allows it to collide with objects that could reside in this layer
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

	private struct Mapping
	{
		public uint32 mGroupsToInclude = 0;
		public uint32 mGroupsToExclude = ~(uint32)0;

		public Mapping() { }
	}

	private List<Mapping> mMapping = new List<Mapping>();

#if JPH_PROFILE_ENABLED
	private List<string> mBroadPhaseLayerNames = new List<string>();
#endif // JPH_EXTERNAL_PROFILE || JPH_PROFILE_ENABLED
}
