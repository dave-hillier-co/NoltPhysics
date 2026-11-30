// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public static partial class JPH
{
	/// <summary>
	/// Tests a ray starting at rayOrigin and extending infinitely in rayDirection
	/// against an infinite cylinder centered along the Y axis
	/// </summary>
	/// <param name="rayDirection">Direction of the ray. Does not need to be normalized.</param>
	/// <param name="rayOrigin">Origin of the ray. If the ray starts inside the cylinder, the returned fraction will be 0.</param>
	/// <param name="cylinderRadius">Radius of the infinite cylinder</param>
	/// <returns>FLT_MAX if there is no intersection, otherwise the fraction along the ray.</returns>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static float RayCylinder(Vec3 rayOrigin, Vec3 rayDirection, float cylinderRadius)
	{
		// Remove Y component of ray to see of ray intersects with infinite cylinder
		UVec4 maskY = new(0, 0xffffffff, 0, 0);
		Vec3 originXz = Vec3.Select(rayOrigin, Vec3.Zero(), maskY);
		float originXzLenSq = originXz.LengthSq();
		float rSq = Square(cylinderRadius);
		if (originXzLenSq > rSq)
		{
			// Ray starts outside of the infinite cylinder
			// Solve: |RayOrigin_xz + fraction * RayDirection_xz|^2 = r^2 to find fraction
			Vec3 directionXz = Vec3.Select(rayDirection, Vec3.Zero(), maskY);
			float a = directionXz.LengthSq();
			float b = 2.0f * originXz.Dot(directionXz);
			float c = originXzLenSq - rSq;
			float fraction1, fraction2;
			if (FindRoot(a, b, c, out fraction1, out fraction2) == 0)
				return FLT_MAX; // No intersection with infinite cylinder

			// Get fraction corresponding to the ray entering the circle
			float fraction = (fraction2 < fraction1 ? fraction2 : fraction1);
			if (fraction >= 0.0f)
				return fraction;
		}
		else
		{
			// Ray starts inside the infinite cylinder
			return 0.0f;
		}

		// No collision
		return FLT_MAX;
	}

	/// <summary>
	/// Test a ray against a cylinder centered around the origin with its axis along the Y axis and half height specified.
	/// </summary>
	/// <param name="rayDirection">Ray direction. Does not need to be normalized.</param>
	/// <param name="rayOrigin">Origin of the ray. If the ray starts inside the cylinder, the returned fraction will be 0.</param>
	/// <param name="cylinderRadius">Radius of the cylinder</param>
	/// <param name="cylinderHalfHeight">Distance from the origin to the top (or bottom) of the cylinder</param>
	/// <returns>FLT_MAX if there is no intersection, otherwise the fraction along the ray.</returns>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static float RayCylinder(Vec3 rayOrigin, Vec3 rayDirection, float cylinderHalfHeight, float cylinderRadius)
	{
		// Test infinite cylinder
		float fraction = RayCylinder(rayOrigin, rayDirection, cylinderRadius);
		if (fraction == FLT_MAX)
			return FLT_MAX;

		// If this hit is in the finite cylinder we have our fraction
		if (MathF.Abs(rayOrigin.GetY() + fraction * rayDirection.GetY()) <= cylinderHalfHeight)
			return fraction;

		// Check if ray could hit the top or bottom plane of the cylinder
		float directionY = rayDirection.GetY();
		if (directionY != 0.0f)
		{
			// Solving line equation: x = rayOrigin + fraction * rayDirection
			// and plane equation: plane_normal . x + plane_constant = 0
			// fraction = (-plane_constant - plane_normal . rayOrigin) / (plane_normal . rayDirection)
			// when the ray_direction.y < 0:
			// plane_constant = -cylinderHalfHeight, plane_normal = (0, 1, 0)
			// else
			// plane_constant = -cylinderHalfHeight, plane_normal = (0, -1, 0)
			float originY = rayOrigin.GetY();
			float planeFraction;
			if (directionY < 0.0f)
				planeFraction = (cylinderHalfHeight - originY) / directionY;
			else
				planeFraction = -(cylinderHalfHeight + originY) / directionY;

			// Check if the hit is in front of the ray
			if (planeFraction >= 0.0f)
			{
				// Test if this hit is inside the cylinder
				Vec3 point = rayOrigin + planeFraction * rayDirection;
				float distSq = Square(point.GetX()) + Square(point.GetZ());
				if (distSq <= Square(cylinderRadius))
					return planeFraction;
			}
		}

		// No collision
		return FLT_MAX;
	}
}
