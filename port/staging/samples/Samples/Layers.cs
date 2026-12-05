// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Layer that objects can be in, determines which other objects it can collide with
/// </summary>
public static partial class Layers
{
	public const ObjectLayer UNUSED1 = 0; // 4 unused values so that broadphase layers values don't match with object layer values (for testing purposes)
	public const ObjectLayer UNUSED2 = 1;
	public const ObjectLayer UNUSED3 = 2;
	public const ObjectLayer UNUSED4 = 3;
	public const ObjectLayer NON_MOVING = 4;
	public const ObjectLayer MOVING = 5;
	public const ObjectLayer DEBRIS = 6; // Example: Debris collides only with NON_MOVING
	public const ObjectLayer SENSOR = 7; // Sensors only collide with MOVING objects
	public const ObjectLayer NUM_LAYERS = 8;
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
		case Layers.UNUSED1:
		case Layers.UNUSED2:
		case Layers.UNUSED3:
		case Layers.UNUSED4:
			return false;
		case Layers.NON_MOVING:
			return inObject2 == Layers.MOVING || inObject2 == Layers.DEBRIS;
		case Layers.MOVING:
			return inObject2 == Layers.NON_MOVING || inObject2 == Layers.MOVING || inObject2 == Layers.SENSOR;
		case Layers.DEBRIS:
			return inObject2 == Layers.NON_MOVING;
		case Layers.SENSOR:
			return inObject2 == Layers.MOVING;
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
	public static readonly BroadPhaseLayer DEBRIS = new BroadPhaseLayer(2);
	public static readonly BroadPhaseLayer SENSOR = new BroadPhaseLayer(3);
	public static readonly BroadPhaseLayer UNUSED = new BroadPhaseLayer(4);
	public const uint NUM_LAYERS = 5;
}

/// <summary>
/// BroadPhaseLayerInterface implementation
/// </summary>
public sealed class BPLayerInterfaceImpl : BroadPhaseLayerInterface
{
	public BPLayerInterfaceImpl()
	{
		// Create a mapping table from object to broad phase layer
		mObjectToBroadPhase[Layers.UNUSED1] = BroadPhaseLayers.UNUSED;
		mObjectToBroadPhase[Layers.UNUSED2] = BroadPhaseLayers.UNUSED;
		mObjectToBroadPhase[Layers.UNUSED3] = BroadPhaseLayers.UNUSED;
		mObjectToBroadPhase[Layers.UNUSED4] = BroadPhaseLayers.UNUSED;
		mObjectToBroadPhase[Layers.NON_MOVING] = BroadPhaseLayers.NON_MOVING;
		mObjectToBroadPhase[Layers.MOVING] = BroadPhaseLayers.MOVING;
		mObjectToBroadPhase[Layers.DEBRIS] = BroadPhaseLayers.DEBRIS;
		mObjectToBroadPhase[Layers.SENSOR] = BroadPhaseLayers.SENSOR;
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
			return inLayer2 == BroadPhaseLayers.MOVING || inLayer2 == BroadPhaseLayers.DEBRIS;
		case Layers.MOVING:
			return inLayer2 == BroadPhaseLayers.NON_MOVING || inLayer2 == BroadPhaseLayers.MOVING || inLayer2 == BroadPhaseLayers.SENSOR;
		case Layers.DEBRIS:
			return inLayer2 == BroadPhaseLayers.NON_MOVING;
		case Layers.SENSOR:
			return inLayer2 == BroadPhaseLayers.MOVING;
		case Layers.UNUSED1:
		case Layers.UNUSED2:
		case Layers.UNUSED3:
			return false;
		default:
			JPH.Assert(false);
			return false;
		}
	}
}
