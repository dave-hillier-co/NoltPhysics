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
	public const uint32 cNumBits = 16 / 2;
	public const uint32 cMask = (uint32)(((uint64)1 << (int)cNumBits) - 1);

	/// <summary>
	/// Construct an ObjectLayer from a group and mask bits
	/// </summary>
	public static ObjectLayer sGetObjectLayer(uint32 group, uint32 mask = cMask)
	{
		JPH.Assert((group & ~cMask) == 0);
		JPH.Assert((mask & ~cMask) == 0);
		return (ObjectLayer)((ObjectLayer)(group & cMask) | (ObjectLayer)((ObjectLayer)mask << (int)cNumBits));
	}

	/// <summary>
	/// Get the group bits from an ObjectLayer
	/// </summary>
	public static uint32 sGetGroup(ObjectLayer objectLayer) => (uint32)objectLayer & cMask;

	/// <summary>
	/// Get the mask bits from an ObjectLayer
	/// </summary>
	public static uint32 sGetMask(ObjectLayer objectLayer) => (uint32)(objectLayer >> (int)cNumBits);

	/// <summary>
	/// Returns true if two layers can collide
	/// </summary>
	public override bool ShouldCollide(ObjectLayer object1, ObjectLayer object2)
	{
		return (sGetGroup(object1) & sGetMask(object2)) != 0
			&& (sGetGroup(object2) & sGetMask(object1)) != 0;
	}
}
