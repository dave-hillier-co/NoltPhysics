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
	public override bool ShouldCollide(ObjectLayer object1, ObjectLayer object2)
	{
		switch (object1)
		{
		case Layers.NON_MOVING:
			return object2 == Layers.MOVING; // Non moving only collides with moving
		case Layers.MOVING:
			return true; // Moving collides with everything
		default:
			Assert(false);
			return false;
		}
	}
}

/// <summary>
/// Broadphase layers
/// </summary>
public static partial class BroadPhaseLayers
{
	public static readonly BroadPhaseLayer NON_MOVING = new(0);
	public static readonly BroadPhaseLayer MOVING = new(1);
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
		_objectToBroadPhase[Layers.NON_MOVING] = BroadPhaseLayers.NON_MOVING;
		_objectToBroadPhase[Layers.MOVING] = BroadPhaseLayers.MOVING;
	}

	public override uint GetNumBroadPhaseLayers() => BroadPhaseLayers.NUM_LAYERS;

	public override BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer layer)
	{
		Assert(layer < Layers.NUM_LAYERS);
		return _objectToBroadPhase[layer];
	}

	private readonly BroadPhaseLayer[] _objectToBroadPhase = new BroadPhaseLayer[Layers.NUM_LAYERS];
}

/// <summary>
/// Class that determines if an object layer can collide with a broadphase layer
/// </summary>
public class ObjectVsBroadPhaseLayerFilterImpl : ObjectVsBroadPhaseLayerFilter
{
	public override bool ShouldCollide(ObjectLayer layer1, BroadPhaseLayer layer2)
	{
		switch (layer1)
		{
		case Layers.NON_MOVING:
			return layer2 == BroadPhaseLayers.MOVING;
		case Layers.MOVING:
			return true;
		default:
			Assert(false);
			return false;
		}
	}
}
