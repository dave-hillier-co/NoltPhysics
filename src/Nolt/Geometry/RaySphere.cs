// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public static partial class JPH
{
	/// <summary>
	/// Tests a ray starting at rayOrigin and extending infinitely in rayDirection against a sphere,
	/// </summary>
	/// <param name="rayOrigin">Ray origin. If the ray starts inside the sphere, the returned fraction will be 0.</param>
	/// <param name="rayDirection">Ray direction. Does not need to be normalized.</param>
	/// <param name="sphereCenter">Position of the center of the sphere</param>
	/// <param name="sphereRadius">Radius of the sphere</param>
	/// <returns>FLT_MAX if there is no intersection, otherwise the fraction along the ray.</returns>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static float RaySphere(Vec3 rayOrigin, Vec3 rayDirection, Vec3 sphereCenter, float sphereRadius)
	{
		// Solve: |RayOrigin + fraction * RayDirection - SphereCenter|^2 = SphereRadius^2 for fraction
		Vec3 centerOrigin = rayOrigin - sphereCenter;
		float a = rayDirection.LengthSq();
		float b = 2.0f * rayDirection.Dot(centerOrigin);
		float c = centerOrigin.LengthSq() - sphereRadius * sphereRadius;
		float fraction1, fraction2;
		if (FindRoot(a, b, c, out fraction1, out fraction2) == 0)
			return c <= 0.0f? 0.0f : FLT_MAX; // Return if origin is inside the sphere

		// Sort so that the smallest is first
		if (fraction1 > fraction2)
			(fraction1, fraction2) = (fraction2, fraction1);

		// Test solution with lowest fraction, this will be the ray entering the sphere
		if (fraction1 >= 0.0f)
			return fraction1; // Sphere is before the ray start

		// Test solution with highest fraction, this will be the ray leaving the sphere
		if (fraction2 >= 0.0f)
			return 0.0f; // We start inside the sphere

		// No solution
		return FLT_MAX;
	}

	/// <summary>
	/// Tests a ray starting at rayOrigin and extending infinitely in rayDirection against a sphere.
	/// Outputs entry and exit points (minFraction and maxFraction) along the ray (which could be negative if the hit point is before the start of the ray).
	/// </summary>
	/// <param name="rayOrigin">Ray origin. If the ray starts inside the sphere, the returned fraction will be 0.</param>
	/// <param name="rayDirection">Ray direction. Does not need to be normalized.</param>
	/// <param name="sphereCenter">Position of the center of the sphere.</param>
	/// <param name="sphereRadius">Radius of the sphere.</param>
	/// <param name="minFraction">Returned lowest intersection fraction</param>
	/// <param name="maxFraction">Returned highest intersection fraction</param>
	/// <returns>The amount of intersections with the sphere.
	/// If 1 intersection is returned minFraction will be equal to maxFraction</returns>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static int RaySphere(Vec3 rayOrigin, Vec3 rayDirection, Vec3 sphereCenter, float sphereRadius, out float minFraction, out float maxFraction)
	{
		minFraction = maxFraction = default;
		// Solve: |RayOrigin + fraction * RayDirection - SphereCenter|^2 = SphereRadius^2 for fraction
		Vec3 centerOrigin = rayOrigin - sphereCenter;
		float a = rayDirection.LengthSq();
		float b = 2.0f * rayDirection.Dot(centerOrigin);
		float c = centerOrigin.LengthSq() - sphereRadius * sphereRadius;
		float fraction1, fraction2;
		switch (FindRoot(a, b, c, out fraction1, out fraction2))
		{
		case 0:
			if (c <= 0.0f)
			{
				// Origin inside sphere
				minFraction = maxFraction = 0.0f;
				return 1;
			}
			else
			{
				// Origin outside of the sphere
				return 0;
			}
			break;

		case 1:
			// Ray is touching the sphere
			minFraction = maxFraction = fraction1;
			return 1;

		default:
			// Ray enters and exits the sphere

			// Sort so that the smallest is first
			if (fraction1 > fraction2)
				(fraction1, fraction2) = (fraction2, fraction1);

			minFraction = fraction1;
			maxFraction = fraction2;
			return 2;
		}
	}
}
