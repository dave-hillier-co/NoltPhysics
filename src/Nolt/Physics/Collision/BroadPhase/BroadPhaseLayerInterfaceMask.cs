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
		_mapping.Resize((int)numBroadPhaseLayers);

	}

	// Configures a broadphase layer.
	public void ConfigureLayer(BroadPhaseLayer broadPhaseLayer, uint groupsToInclude, uint groupsToExclude)
	{
		JPH.Assert((byte)broadPhaseLayer < (uint)_mapping.Count);
		ref Mapping m = ref CollectionsMarshal.AsSpan(_mapping)[(byte)broadPhaseLayer];
		m.mGroupsToInclude = groupsToInclude;
		m.mGroupsToExclude = groupsToExclude;
	}

	public override uint GetNumBroadPhaseLayers() => (uint)_mapping.Count;

	public override BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer layer)
	{
		// Try to find the first broadphase layer that matches
		uint group = ObjectLayerPairFilterMask.GetGroup(layer);
		for (int i = 0; i < _mapping.Count; i++)
		{
			Mapping m = _mapping[i];
			if ((group & m.mGroupsToInclude) != 0 && (group & m.mGroupsToExclude) == 0)
				return new BroadPhaseLayer((byte)i);
		}

		// Fall back to the last broadphase layer
		return new BroadPhaseLayer((byte)(_mapping.Count - 1));
	}

	/// <summary>
	/// Returns true if an object layer should collide with a broadphase layer, this function is being called from ObjectVsBroadPhaseLayerFilterMask
	/// </summary>
	public bool ShouldCollide(ObjectLayer layer1, BroadPhaseLayer layer2)
	{
		uint mask = ObjectLayerPairFilterMask.GetMask(layer1);
		ref Mapping m = ref CollectionsMarshal.AsSpan(_mapping)[(byte)layer2];
		return Unsafe.AreSame(ref m, ref CollectionsMarshal.AsSpan(_mapping)[^1]) // Last layer may collide with anything
			|| (m.mGroupsToInclude & mask) != 0; // Mask allows it to collide with objects that could reside in this layer
	}

	private struct Mapping
	{
		public uint mGroupsToInclude = 0;
		public uint mGroupsToExclude = ~(uint)0;

		public Mapping() { }
	}

	private readonly List<Mapping> _mapping = new();

}
