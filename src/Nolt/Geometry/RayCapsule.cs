// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public static partial class JPH
{
	/// <summary>
	/// Tests a ray starting at rayOrigin and extending infinitely in rayDirection
	/// against a capsule centered around the origin with its axis along the Y axis and half height specified.
	/// </summary>
	/// <param name="rayDirection">Ray direction. Does not need to be normalized.</param>
	/// <param name="rayOrigin">Origin of the ray. If the ray starts inside the capsule, the returned fraction will be 0.</param>
	/// <param name="capsuleHalfHeight">Distance from the origin to the center of the top sphere (or that of the bottom)</param>
	/// <param name="capsuleRadius">Radius of the top/bottom sphere</param>
	/// <returns>FLT_MAX if there is no intersection, otherwise the fraction along the ray.</returns>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static float RayCapsule(Vec3 rayOrigin, Vec3 rayDirection, float capsuleHalfHeight, float capsuleRadius)
	{
		// Test infinite cylinder
		float cylinder = RayCylinder(rayOrigin, rayDirection, capsuleRadius);
		if (cylinder == FLT_MAX)
			return FLT_MAX;

		// If this hit is in the finite cylinder we have our fraction
		if (MathF.Abs(rayOrigin.GetY() + cylinder * rayDirection.GetY()) <= capsuleHalfHeight)
			return cylinder;

		// Test upper and lower sphere
		Vec3 sphereCenter = new(0, capsuleHalfHeight, 0);
		float upper = RaySphere(rayOrigin, rayDirection, sphereCenter, capsuleRadius);
		float lower = RaySphere(rayOrigin, rayDirection, -sphereCenter, capsuleRadius);
		return (lower < upper ? lower : upper);
	}
}
