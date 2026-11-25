// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Layer that objects can be in, determines which other objects it can collide with
/// </summary>
public static partial class Layers
{
	public const ObjectLayer NON_MOVING = 0;
	public const ObjectLayer MOVING = 1;
	public const ObjectLayer NUM_LAYERS = 2;
}

/// <summary>
/// Class that determines if two object layers can collide
/// </summary>
public class ObjectLayerPairFilterImpl : ObjectLayerPairFilter
{
	public override bool ShouldCollide(ObjectLayer inObject1, ObjectLayer inObject2)
	{
		switch (inObject1)
		{
		case Layers.NON_MOVING:
			return inObject2 == Layers.MOVING; // Non moving only collides with moving
		case Layers.MOVING:
			return true; // Moving collides with everything
		default:
			JPH.Assert(false);
			return false;
		}
	}
}

/// <summary>
/// Broadphase layers
/// </summary>
public static partial class BroadPhaseLayers
{
	public static readonly BroadPhaseLayer NON_MOVING = new BroadPhaseLayer(0);
	public static readonly BroadPhaseLayer MOVING = new BroadPhaseLayer(1);
	public const uint NUM_LAYERS = 2;
}

/// <summary>
/// BroadPhaseLayerInterface implementation
/// </summary>
public sealed class BPLayerInterfaceImpl : BroadPhaseLayerInterface
{
	public BPLayerInterfaceImpl()
	{
		// Create a mapping table from object to broad phase layer
		mObjectToBroadPhase[Layers.NON_MOVING] = BroadPhaseLayers.NON_MOVING;
		mObjectToBroadPhase[Layers.MOVING] = BroadPhaseLayers.MOVING;
	}

	public override uint GetNumBroadPhaseLayers()
	{
		return BroadPhaseLayers.NUM_LAYERS;
	}

	public override BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer inLayer)
	{
		JPH.Assert(inLayer < Layers.NUM_LAYERS);
		return mObjectToBroadPhase[inLayer];
	}

#if JPH_PROFILE_ENABLED
	public override string GetBroadPhaseLayerName(BroadPhaseLayer inLayer)
	{
		// PORT-TODO(flow): switch case labels must be constants; BroadPhaseLayers members are static readonly in C#
		switch ((uint8)inLayer)
		{
		case (uint8)BroadPhaseLayers.NON_MOVING:	return "NON_MOVING";
		case (uint8)BroadPhaseLayers.MOVING:		return "MOVING";
		default:													JPH.Assert(false); return "INVALID";
		}
	}
#endif // JPH_EXTERNAL_PROFILE || JPH_PROFILE_ENABLED

	private BroadPhaseLayer[] mObjectToBroadPhase = new BroadPhaseLayer[Layers.NUM_LAYERS];
}

/// <summary>
/// Class that determines if an object layer can collide with a broadphase layer
/// </summary>
public class ObjectVsBroadPhaseLayerFilterImpl : ObjectVsBroadPhaseLayerFilter
{
	public override bool ShouldCollide(ObjectLayer inLayer1, BroadPhaseLayer inLayer2)
	{
		switch (inLayer1)
		{
		case Layers.NON_MOVING:
			return inLayer2 == BroadPhaseLayers.MOVING;
		case Layers.MOVING:
			return true;
		default:
			JPH.Assert(false);
			return false;
		}
	}
}
