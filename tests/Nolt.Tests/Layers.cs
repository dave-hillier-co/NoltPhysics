// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Layer that objects can be in, determines which other objects it can collide with
/// </summary>
public static partial class Layers
{
	public const ObjectLayer UNUSED1 = 0; // 5 unused values so that broadphase layers values don't match with object layer values (for testing purposes)
	public const ObjectLayer UNUSED2 = 1;
	public const ObjectLayer UNUSED3 = 2;
	public const ObjectLayer UNUSED4 = 3;
	public const ObjectLayer UNUSED5 = 4;
	public const ObjectLayer NON_MOVING = 5;
	public const ObjectLayer MOVING = 6;
	public const ObjectLayer MOVING2 = 7; // Another moving layer that acts as MOVING but doesn't collide with MOVING
	public const ObjectLayer HQ_DEBRIS = 8; // High quality debris collides with MOVING and NON_MOVING but not with any debris
	public const ObjectLayer LQ_DEBRIS = 9; // Low quality debris only collides with NON_MOVING
	public const ObjectLayer SENSOR = 10; // Sensors only collide with MOVING objects
	public const ObjectLayer NUM_LAYERS = 11;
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
		case Layers.UNUSED1:
		case Layers.UNUSED2:
		case Layers.UNUSED3:
		case Layers.UNUSED4:
		case Layers.UNUSED5:
			return false;
		case Layers.NON_MOVING:
			return object2 == Layers.MOVING || object2 == Layers.MOVING2 || object2 == Layers.HQ_DEBRIS || object2 == Layers.LQ_DEBRIS;
		case Layers.MOVING:
			return object2 == Layers.NON_MOVING || object2 == Layers.MOVING || object2 == Layers.HQ_DEBRIS || object2 == Layers.SENSOR;
		case Layers.MOVING2:
			return object2 == Layers.NON_MOVING || object2 == Layers.MOVING2 || object2 == Layers.HQ_DEBRIS || object2 == Layers.SENSOR;
		case Layers.HQ_DEBRIS:
			return object2 == Layers.NON_MOVING || object2 == Layers.MOVING || object2 == Layers.MOVING2;
		case Layers.LQ_DEBRIS:
			return object2 == Layers.NON_MOVING;
		case Layers.SENSOR:
			return object2 == Layers.MOVING || object2 == Layers.MOVING2;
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
	public static readonly BroadPhaseLayer NON_MOVING = new(0);
	public static readonly BroadPhaseLayer MOVING = new(1);
	public static readonly BroadPhaseLayer MOVING2 = new(2);
	public static readonly BroadPhaseLayer LQ_DEBRIS = new(3);
	public static readonly BroadPhaseLayer UNUSED = new(4);
	public static readonly BroadPhaseLayer SENSOR = new(5);
	public const uint NUM_LAYERS = 6;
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
		mObjectToBroadPhase[Layers.UNUSED5] = BroadPhaseLayers.UNUSED;
		mObjectToBroadPhase[Layers.NON_MOVING] = BroadPhaseLayers.NON_MOVING;
		mObjectToBroadPhase[Layers.MOVING] = BroadPhaseLayers.MOVING;
		mObjectToBroadPhase[Layers.MOVING2] = BroadPhaseLayers.MOVING2;
		mObjectToBroadPhase[Layers.HQ_DEBRIS] = BroadPhaseLayers.MOVING; // HQ_DEBRIS is also in the MOVING layer as an example on how to map multiple layers onto the same broadphase layer
		mObjectToBroadPhase[Layers.LQ_DEBRIS] = BroadPhaseLayers.LQ_DEBRIS;
		mObjectToBroadPhase[Layers.SENSOR] = BroadPhaseLayers.SENSOR;
	}

	// Copies the elements of the C array member, as the implicit C++ copy constructor does.
	public BPLayerInterfaceImpl(BPLayerInterfaceImpl rhs)
	{
		for (int i = 0; i < mObjectToBroadPhase.Length; ++i)
			mObjectToBroadPhase[i] = rhs.mObjectToBroadPhase[i];
	}

	public override uint GetNumBroadPhaseLayers() => BroadPhaseLayers.NUM_LAYERS;

	public override BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer layer)
	{
		JPH.Assert(layer < Layers.NUM_LAYERS);
		return mObjectToBroadPhase[layer];
	}

	private readonly BroadPhaseLayer[] mObjectToBroadPhase = new BroadPhaseLayer[Layers.NUM_LAYERS];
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
		case Layers.HQ_DEBRIS:
			return layer2 == BroadPhaseLayers.NON_MOVING || layer2 == BroadPhaseLayers.MOVING || layer2 == BroadPhaseLayers.SENSOR;
		case Layers.MOVING2:
			return layer2 == BroadPhaseLayers.NON_MOVING || layer2 == BroadPhaseLayers.MOVING2 || layer2 == BroadPhaseLayers.SENSOR;
		case Layers.LQ_DEBRIS:
			return layer2 == BroadPhaseLayers.NON_MOVING;
		case Layers.SENSOR:
			return layer2 == BroadPhaseLayers.MOVING;
		case Layers.UNUSED1:
		case Layers.UNUSED2:
		case Layers.UNUSED3:
		case Layers.UNUSED4:
		case Layers.UNUSED5:
			return false;
		default:
			JPH.Assert(false);
			return false;
		}
	}
}
