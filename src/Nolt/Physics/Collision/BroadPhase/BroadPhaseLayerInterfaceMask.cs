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
	public BroadPhaseLayerInterfaceMask(uint numBroadPhaseLayers)
	{
		JPH.Assert(numBroadPhaseLayers > 0);
		mMapping.Resize((int)numBroadPhaseLayers);

	}

	// Configures a broadphase layer.
	public void ConfigureLayer(BroadPhaseLayer broadPhaseLayer, uint32 groupsToInclude, uint32 groupsToExclude)
	{
		JPH.Assert((uint8)broadPhaseLayer < (uint)mMapping.Count);
		ref Mapping m = ref CollectionsMarshal.AsSpan(mMapping)[(uint8)broadPhaseLayer];
		m.mGroupsToInclude = groupsToInclude;
		m.mGroupsToExclude = groupsToExclude;
	}

	public override uint GetNumBroadPhaseLayers() => (uint)mMapping.Count;

	public override BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer layer)
	{
		// Try to find the first broadphase layer that matches
		uint32 group = ObjectLayerPairFilterMask.sGetGroup(layer);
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
	public bool ShouldCollide(ObjectLayer layer1, BroadPhaseLayer layer2)
	{
		uint32 mask = ObjectLayerPairFilterMask.sGetMask(layer1);
		ref Mapping m = ref CollectionsMarshal.AsSpan(mMapping)[(uint8)layer2];
		return Unsafe.AreSame(ref m, ref CollectionsMarshal.AsSpan(mMapping)[^1]) // Last layer may collide with anything
			|| (m.mGroupsToInclude & mask) != 0; // Mask allows it to collide with objects that could reside in this layer
	}

	private struct Mapping
	{
		public uint32 mGroupsToInclude = 0;
		public uint32 mGroupsToExclude = ~(uint32)0;

		public Mapping() { }
	}

	private readonly List<Mapping> mMapping = new();

}
