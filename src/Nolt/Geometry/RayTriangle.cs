// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public static partial class JPH
{
	/// <summary>
	/// Intersect ray with triangle, returns closest point or FLT_MAX if no hit (branch less version)
	/// Adapted from: http://en.wikipedia.org/wiki/M%C3%B6ller%E2%80%93Trumbore_intersection_algorithm
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static float RayTriangle(Vec3Arg origin, Vec3Arg direction, Vec3Arg v0, Vec3Arg v1, Vec3Arg v2)
	{
		// Epsilon
		Vec3 epsilon = Vec3.Replicate(1.0e-12f);

		// Zero & one
		Vec3 zero = Vec3.Zero();
		Vec3 one = Vec3.One();

		// Find vectors for two edges sharing inV0
		Vec3 e1 = v1 - v0;
		Vec3 e2 = v2 - v0;

		// Begin calculating determinant - also used to calculate u parameter
		Vec3 p = direction.CrossPrecise(e2);

		// if determinant is near zero, ray lies in plane of triangle
		Vec3 det = Vec3.Replicate(e1.Dot(p));

		// Check if determinant is near zero
		UVec4 detNearZero = Vec3.Less(det.Abs(), epsilon);

		// When the determinant is near zero, set it to one to avoid dividing by zero
		det = Vec3.Select(det, Vec3.One(), detNearZero);

		// Calculate distance from inV0 to ray origin
		Vec3 s = origin - v0;

		// Calculate u parameter
		Vec3 u = Vec3.Replicate(s.Dot(p)) / det;

		// Prepare to test v parameter
		Vec3 q = s.CrossPrecise(e1);

		// Calculate v parameter
		Vec3 v = Vec3.Replicate(direction.Dot(q)) / det;

		// Get intersection point
		Vec3 t = Vec3.Replicate(e2.Dot(q)) / det;

		// Check if there is an intersection
		UVec4 noIntersection =
			UVec4.Or
			(
				UVec4.Or
				(
					UVec4.Or
					(
						detNearZero,
						Vec3.Less(u, zero)
					),
					UVec4.Or
					(
						Vec3.Less(v, zero),
						Vec3.Greater(u + v, one)
					)
				),
				Vec3.Less(t, zero)
			);

		// Select intersection point or FLT_MAX based on if there is an intersection or not
		return Vec3.Select(t, Vec3.Replicate(FLT_MAX), noIntersection).GetX();
	}

	/// <summary>
	/// Intersect ray with 4 triangles in SOA format, returns 4 vector of closest points or FLT_MAX if no hit (uses bit tricks to do less divisions)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec4 RayTriangle4(Vec3Arg origin, Vec3Arg direction, Vec4Arg v0X, Vec4Arg v0Y, Vec4Arg v0Z, Vec4Arg v1X, Vec4Arg v1Y, Vec4Arg v1Z, Vec4Arg v2X, Vec4Arg v2Y, Vec4Arg v2Z)
	{
		// Epsilon
		Vec4 epsilon = Vec4.Replicate(1.0e-12f);

		// Zero
		Vec4 zero = Vec4.Zero();

		// Find vectors for two edges sharing inV0
		Vec4 e1x = v1X - v0X;
		Vec4 e1y = v1Y - v0Y;
		Vec4 e1z = v1Z - v0Z;
		Vec4 e2x = v2X - v0X;
		Vec4 e2y = v2Y - v0Y;
		Vec4 e2z = v2Z - v0Z;

		// Get direction vector components
		Vec4 dx = direction.SplatX();
		Vec4 dy = direction.SplatY();
		Vec4 dz = direction.SplatZ();

		// Begin calculating determinant - also used to calculate u parameter
		Vec4 px = Vec4.DifferenceOfProducts(dy, e2z, dz, e2y);
		Vec4 py = Vec4.DifferenceOfProducts(dz, e2x, dx, e2z);
		Vec4 pz = Vec4.DifferenceOfProducts(dx, e2y, dy, e2x);

		// if determinant is near zero, ray lies in plane of triangle
		Vec4 det = e1x * px + e1y * py + e1z * pz;

		// Get sign bit for determinant and make positive
		Vec4 detSign = Vec4.And(det, UVec4.Replicate(0x80000000).ReinterpretAsFloat());
		det = Vec4.Xor(det, detSign);

		// Check which determinants are near zero
		UVec4 detNearZero = Vec4.Less(det, epsilon);

		// Set components of the determinant to 1 that are near zero to avoid dividing by zero
		det = Vec4.Select(det, Vec4.One(), detNearZero);

		// Calculate distance from inV0 to ray origin
		Vec4 sx = origin.SplatX() - v0X;
		Vec4 sy = origin.SplatY() - v0Y;
		Vec4 sz = origin.SplatZ() - v0Z;

		// Calculate u parameter and flip sign if determinant was negative
		Vec4 u = Vec4.Xor(sx * px + sy * py + sz * pz, detSign);

		// Prepare to test v parameter
		Vec4 qx = Vec4.DifferenceOfProducts(sy, e1z, sz, e1y);
		Vec4 qy = Vec4.DifferenceOfProducts(sz, e1x, sx, e1z);
		Vec4 qz = Vec4.DifferenceOfProducts(sx, e1y, sy, e1x);

		// Calculate v parameter and flip sign if determinant was negative
		Vec4 v = Vec4.Xor(dx * qx + dy * qy + dz * qz, detSign);

		// Get intersection point and flip sign if determinant was negative
		Vec4 t = Vec4.Xor(e2x * qx + e2y * qy + e2z * qz, detSign);

		// Check if there is an intersection
		UVec4 noIntersection =
			UVec4.Or
			(
				UVec4.Or
				(
					UVec4.Or
					(
						detNearZero,
						Vec4.Less(u, zero)
					),
					UVec4.Or
					(
						Vec4.Less(v, zero),
						Vec4.Greater(u + v, det)
					)
				),
				Vec4.Less(t, zero)
			);

		// Select intersection point or FLT_MAX based on if there is an intersection or not
		return Vec4.Select(t / det, Vec4.Replicate(FLT_MAX), noIntersection);
	}
}
