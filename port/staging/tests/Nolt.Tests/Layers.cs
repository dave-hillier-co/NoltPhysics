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
	public override bool ShouldCollide(ObjectLayer inObject1, ObjectLayer inObject2)
	{
		switch (inObject1)
		{
		case Layers.UNUSED1:
		case Layers.UNUSED2:
		case Layers.UNUSED3:
		case Layers.UNUSED4:
		case Layers.UNUSED5:
			return false;
		case Layers.NON_MOVING:
			return inObject2 == Layers.MOVING || inObject2 == Layers.MOVING2 || inObject2 == Layers.HQ_DEBRIS || inObject2 == Layers.LQ_DEBRIS;
		case Layers.MOVING:
			return inObject2 == Layers.NON_MOVING || inObject2 == Layers.MOVING || inObject2 == Layers.HQ_DEBRIS || inObject2 == Layers.SENSOR;
		case Layers.MOVING2:
			return inObject2 == Layers.NON_MOVING || inObject2 == Layers.MOVING2 || inObject2 == Layers.HQ_DEBRIS || inObject2 == Layers.SENSOR;
		case Layers.HQ_DEBRIS:
			return inObject2 == Layers.NON_MOVING || inObject2 == Layers.MOVING || inObject2 == Layers.MOVING2;
		case Layers.LQ_DEBRIS:
			return inObject2 == Layers.NON_MOVING;
		case Layers.SENSOR:
			return inObject2 == Layers.MOVING || inObject2 == Layers.MOVING2;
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
	public static readonly BroadPhaseLayer MOVING2 = new BroadPhaseLayer(2);
	public static readonly BroadPhaseLayer LQ_DEBRIS = new BroadPhaseLayer(3);
	public static readonly BroadPhaseLayer UNUSED = new BroadPhaseLayer(4);
	public static readonly BroadPhaseLayer SENSOR = new BroadPhaseLayer(5);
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
	public BPLayerInterfaceImpl(BPLayerInterfaceImpl inRHS)
	{
		for (int i = 0; i < mObjectToBroadPhase.Length; ++i)
			mObjectToBroadPhase[i] = inRHS.mObjectToBroadPhase[i];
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
	// PORT-TODO(flow): case labels are static readonly BroadPhaseLayer values, which C# does not accept as case labels; the switch needs an if chain
	public override string GetBroadPhaseLayerName(BroadPhaseLayer inLayer)
	{
		switch ((uint8)inLayer)
		{
		case (uint8)BroadPhaseLayers.NON_MOVING: return "NON_MOVING";
		case (uint8)BroadPhaseLayers.MOVING: return "MOVING";
		case (uint8)BroadPhaseLayers.MOVING2: return "MOVING2";
		case (uint8)BroadPhaseLayers.LQ_DEBRIS: return "LQ_DEBRIS";
		case (uint8)BroadPhaseLayers.UNUSED: return "UNUSED";
		case (uint8)BroadPhaseLayers.SENSOR: return "SENSOR";
		default:
			JPH.Assert(false);
			return "INVALID";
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
		case Layers.HQ_DEBRIS:
			return inLayer2 == BroadPhaseLayers.NON_MOVING || inLayer2 == BroadPhaseLayers.MOVING || inLayer2 == BroadPhaseLayers.SENSOR;
		case Layers.MOVING2:
			return inLayer2 == BroadPhaseLayers.NON_MOVING || inLayer2 == BroadPhaseLayers.MOVING2 || inLayer2 == BroadPhaseLayers.SENSOR;
		case Layers.LQ_DEBRIS:
			return inLayer2 == BroadPhaseLayers.NON_MOVING;
		case Layers.SENSOR:
			return inLayer2 == BroadPhaseLayers.MOVING;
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
