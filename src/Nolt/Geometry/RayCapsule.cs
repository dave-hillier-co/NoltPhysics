// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public static partial class JPH
{
	/// <summary>
	/// Tests a ray starting at inRayOrigin and extending infinitely in inRayDirection
	/// against a capsule centered around the origin with its axis along the Y axis and half height specified.
	/// @return FLT_MAX if there is no intersection, otherwise the fraction along the ray.
	/// @param inRayDirection Ray direction. Does not need to be normalized.
	/// @param inRayOrigin Origin of the ray. If the ray starts inside the capsule, the returned fraction will be 0.
	/// @param inCapsuleHalfHeight Distance from the origin to the center of the top sphere (or that of the bottom)
	/// @param inCapsuleRadius Radius of the top/bottom sphere
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static float RayCapsule(Vec3Arg rayOrigin, Vec3Arg rayDirection, float capsuleHalfHeight, float capsuleRadius)
	{
		// Test infinite cylinder
		float cylinder = RayCylinder(rayOrigin, rayDirection, capsuleRadius);
		if (cylinder == FLT_MAX)
			return FLT_MAX;

		// If this hit is in the finite cylinder we have our fraction
		if (MathF.Abs(rayOrigin.GetY() + cylinder * rayDirection.GetY()) <= capsuleHalfHeight)
			return cylinder;

		// Test upper and lower sphere
		Vec3 sphere_center = new(0, capsuleHalfHeight, 0);
		float upper = RaySphere(rayOrigin, rayDirection, sphere_center, capsuleRadius);
		float lower = RaySphere(rayOrigin, rayDirection, -sphere_center, capsuleRadius);
		return (lower < upper ? lower : upper);
	}
}
