// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Filter class to test if two objects can collide based on their object layer. Used while finding collision pairs.
/// Uses group bits and mask bits. Two layers can collide if Object1.Group &amp; Object2.Mask is non-zero and Object2.Group &amp; Object1.Mask is non-zero.
/// The behavior is similar to that in e.g. Bullet.
/// This implementation works together with BroadPhaseLayerInterfaceMask and ObjectVsBroadPhaseLayerFilterMask
/// </summary>
public class ObjectLayerPairFilterMask : ObjectLayerPairFilter
{
	/// <summary>
	/// Number of bits for the group and mask bits
	/// </summary>
	// PORT-TODO(macro): JPH_OBJECT_LAYER_BITS has no rule in this brief; expression kept as written
	public const uint32 cNumBits = JPH_OBJECT_LAYER_BITS / 2;
	public const uint32 cMask = (uint32)(((uint64)1 << (int)cNumBits) - 1);

	/// <summary>
	/// Construct an ObjectLayer from a group and mask bits
	/// </summary>
	public static ObjectLayer sGetObjectLayer(uint32 inGroup, uint32 inMask = cMask)
	{
		JPH.Assert((inGroup & ~cMask) == 0);
		JPH.Assert((inMask & ~cMask) == 0);
		return (ObjectLayer)((ObjectLayer)(inGroup & cMask) | (ObjectLayer)((ObjectLayer)inMask << (int)cNumBits));
	}

	/// <summary>
	/// Get the group bits from an ObjectLayer
	/// </summary>
	public static uint32 sGetGroup(ObjectLayer inObjectLayer)
	{
		return (uint32)inObjectLayer & cMask;
	}

	/// <summary>
	/// Get the mask bits from an ObjectLayer
	/// </summary>
	public static uint32 sGetMask(ObjectLayer inObjectLayer)
	{
		return (uint32)(inObjectLayer >> (int)cNumBits);
	}

	/// <summary>
	/// Returns true if two layers can collide
	/// </summary>
	public override bool ShouldCollide(ObjectLayer inObject1, ObjectLayer inObject2)
	{
		return (sGetGroup(inObject1) & sGetMask(inObject2)) != 0
			&& (sGetGroup(inObject2) & sGetMask(inObject1)) != 0;
	}
}
