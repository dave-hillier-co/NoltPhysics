// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Class that determines if an object layer can collide with a broadphase layer.
/// This implementation works together with BroadPhaseLayerInterfaceMask and ObjectLayerPairFilterMask
/// </summary>
public class ObjectVsBroadPhaseLayerFilterMask : ObjectVsBroadPhaseLayerFilter
{
	/// <summary>
	/// Constructor
	/// </summary>
	public ObjectVsBroadPhaseLayerFilterMask(BroadPhaseLayerInterfaceMask inBroadPhaseLayerInterface)
	{
		mBroadPhaseLayerInterface = inBroadPhaseLayerInterface;
	}

	/// <summary>
	/// Returns true if an object layer should collide with a broadphase layer
	/// </summary>
	public override bool ShouldCollide(ObjectLayer inLayer1, BroadPhaseLayer inLayer2)
	{
		// Just defer to BroadPhaseLayerInterface
		return mBroadPhaseLayerInterface.ShouldCollide(inLayer1, inLayer2);
	}

	private readonly BroadPhaseLayerInterfaceMask mBroadPhaseLayerInterface;
}
