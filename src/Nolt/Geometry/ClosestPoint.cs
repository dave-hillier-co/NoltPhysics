// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Helper utils to find the closest point to a line segment, triangle or tetrahedron
/// </summary>
public static partial class ClosestPoint
{
	/// <summary>
	/// Compute barycentric coordinates of closest point to origin for infinite line defined by (inA, inB)
	/// Point can then be computed as inA * outU + inB * outV
	/// Returns false if the points inA, inB do not form a line (are at the same point)
	/// </summary>
	// Port: the body is the Inline method, which CastShape for a triangle inlines; this NoInlining copy keeps the other callers as they were
	[MethodImpl(MethodImplOptions.NoInlining)]
	public static bool GetBaryCentricCoordinates(Vec3Arg a, Vec3Arg b, out float u, out float v) => GetBaryCentricCoordinatesInline(a, b, out u, out v);

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool GetBaryCentricCoordinatesInline(Vec3Arg a, Vec3Arg b, out float u, out float v)
	{
		Vec3 ab = b - a;
		float denominator = ab.LengthSq();
		if (denominator < Square(FLT_EPSILON))
		{
			// Degenerate line segment, fallback to points
			if (a.LengthSq() < b.LengthSq())
			{
				// A closest
				u = 1.0f;
				v = 0.0f;
			}
			else
			{
				// B closest
				u = 0.0f;
				v = 1.0f;
			}
			return false;
		}
		else
		{
			v = -a.Dot(ab) / denominator;
			u = 1.0f - v;
		}
		return true;
	}

	/// <summary>
	/// Compute barycentric coordinates of closest point to origin for plane defined by (inA, inB, inC)
	/// Point can then be computed as inA * outU + inB * outV + inC * outW
	/// Returns false if the points inA, inB, inC do not form a plane (are on the same line or at the same point)
	/// </summary>
	// Port: the body is the Inline method, which CastShape for a triangle inlines; this NoInlining copy keeps the other callers as they were
	[MethodImpl(MethodImplOptions.NoInlining)]
	public static bool GetBaryCentricCoordinates(Vec3Arg a, Vec3Arg b, Vec3Arg c, out float u, out float v, out float w) => GetBaryCentricCoordinatesInline(a, b, c, out u, out v, out w);

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static bool GetBaryCentricCoordinatesInline(Vec3Arg a, Vec3Arg b, Vec3Arg c, out float u, out float v, out float w)
	{
		// Taken from: Real-Time Collision Detection - Christer Ericson (Section: Barycentric Coordinates)
		// With p = 0
		// Adjusted to always include the shortest edge of the triangle in the calculation to improve numerical accuracy

		// First calculate the three edges
		Vec3 v0 = b - a;
		Vec3 v1 = c - a;
		Vec3 v2 = c - b;

		// Make sure that the shortest edge is included in the calculation to keep the products a * b - c * d as small as possible to preserve accuracy
		float d00 = v0.LengthSq();
		float d11 = v1.LengthSq();
		float d22 = v2.LengthSq();
		if (d00 <= d22)
		{
			// Use v0 and v1 to calculate barycentric coordinates
			float d01 = v0.Dot(v1);

			// Denominator must be positive:
			// |v0|^2 * |v1|^2 - (v0 . v1)^2 = |v0|^2 * |v1|^2 * (1 - cos(angle)^2) >= 0
			float denominator = DifferenceOfProducts(d00, d11, d01, d01);
			// (1 - cos(angle)^2) == 1.0e-6 or angle ~ 0.06 degrees which means the triangle is degenerate and we fall back to calculating the closest point on the longest edge
			if (denominator <= 1.0e-6f * d00 * d11)
			{
				// Degenerate triangle, return coordinates along longest edge
				if (d00 > d11)
				{
					GetBaryCentricCoordinates(a, b, out u, out v);
					w = 0.0f;
				}
				else
				{
					GetBaryCentricCoordinates(a, c, out u, out w);
					v = 0.0f;
				}
				return false;
			}
			else
			{
				float a0 = a.Dot(v0);
				float a1 = a.Dot(v1);
				v = DifferenceOfProducts(d01, a1, d11, a0) / denominator;
				w = DifferenceOfProducts(d01, a0, d00, a1) / denominator;
				u = 1.0f - v - w;
			}
		}
		else
		{
			// Use v1 and v2 to calculate barycentric coordinates
			float d12 = v1.Dot(v2);

			float denominator = DifferenceOfProducts(d11, d22, d12, d12);
			if (denominator <= 1.0e-6f * d11 * d22)
			{
				// Degenerate triangle, return coordinates along longest edge
				if (d11 > d22)
				{
					GetBaryCentricCoordinates(a, c, out u, out w);
					v = 0.0f;
				}
				else
				{
					GetBaryCentricCoordinates(b, c, out v, out w);
					u = 0.0f;
				}
				return false;
			}
			else
			{
				float c1 = c.Dot(v1);
				float c2 = c.Dot(v2);
				u = DifferenceOfProducts(d22, c1, d12, c2) / denominator;
				v = DifferenceOfProducts(d11, c2, d12, c1) / denominator;
				w = 1.0f - u - v;
			}
		}
		return true;
	}

	/// <summary>
	/// Get the closest point to the origin of line (inA, inB)
	/// outSet describes which features are closest: 1 = a, 2 = b, 3 = line segment ab
	/// </summary>
	// Port: the body is the Inline method, which CastShape for a triangle inlines; this NoInlining copy keeps the other callers as they were
	[MethodImpl(MethodImplOptions.NoInlining)]
	public static Vec3 GetClosestPointOnLine(Vec3Arg a, Vec3Arg b, out uint32 set) => GetClosestPointOnLineInline(a, b, out set);

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 GetClosestPointOnLineInline(Vec3Arg a, Vec3Arg b, out uint32 set)
	{
		float u, v;
		GetBaryCentricCoordinatesInline(a, b, out u, out v);
		if (v <= 0.0f)
		{
			// inA is closest point
			set = 0b0001;
			return a;
		}
		else if (u <= 0.0f)
		{
			// inB is closest point
			set = 0b0010;
			return b;
		}
		else
		{
			// Closest point lies on line inA inB
			set = 0b0011;
			return u * a + v * b;
		}
	}

	// Port: the degenerate case of GetClosestPointOnTriangle, outlined (it is rare) so that the rest has few enough locals (the JIT does not
	// inline a method with more than 32 IL locals, whatever its attributes) to be inlined into CastShape for a triangle
	[MethodImpl(MethodImplOptions.NoInlining)]
	private static Vec3 GetClosestPointOnTriangleDegenerate(Vec3Arg inA, Vec3Arg b, Vec3Arg c, Vec3Arg a, Vec3Arg ac, out uint32 set, bool MustIncludeC)
	{
		// Degenerate, fallback to vertices and edges

		// Start with vertex C being the closest
		uint32 closest_set = 0b0100;
		Vec3 closest_point = c;
		float best_dist_sq = c.LengthSq();

		// If the closest point must include C then A or B cannot be closest
		// Note that we test vertices first because we want to prefer a closest vertex over a closest edge (this results in an outSet with fewer bits set)
		if (!MustIncludeC)
		{
			// Try vertex A
			float a_len_sq = inA.LengthSq();
			if (a_len_sq < best_dist_sq)
			{
				closest_set = 0b0001;
				closest_point = inA;
				best_dist_sq = a_len_sq;
			}

			// Try vertex B
			float b_len_sq = b.LengthSq();
			if (b_len_sq < best_dist_sq)
			{
				closest_set = 0b0010;
				closest_point = b;
				best_dist_sq = b_len_sq;
			}
		}

		// Edge AC
		float ac_len_sq = ac.LengthSq();
		if (ac_len_sq > Square(FLT_EPSILON))
		{
			float v = Clamp(-a.Dot(ac) / ac_len_sq, 0.0f, 1.0f);
			Vec3 q = a + v * ac;
			float dist_sq = q.LengthSq();
			if (dist_sq < best_dist_sq)
			{
				closest_set = 0b0101;
				closest_point = q;
				best_dist_sq = dist_sq;
			}
		}

		// Edge BC
		Vec3 bc = c - b;
		float bc_len_sq = bc.LengthSq();
		if (bc_len_sq > Square(FLT_EPSILON))
		{
			float v = Clamp(-b.Dot(bc) / bc_len_sq, 0.0f, 1.0f);
			Vec3 q = b + v * bc;
			float dist_sq = q.LengthSq();
			if (dist_sq < best_dist_sq)
			{
				closest_set = 0b0110;
				closest_point = q;
				best_dist_sq = dist_sq;
			}
		}

		// If the closest point must include C then AB cannot be closest
		if (!MustIncludeC)
		{
			// Edge AB
			Vec3 ab = b - inA;
			float ab_len_sq = ab.LengthSq();
			if (ab_len_sq > Square(FLT_EPSILON))
			{
				float v = Clamp(-inA.Dot(ab) / ab_len_sq, 0.0f, 1.0f);
				Vec3 q = inA + v * ab;
				float dist_sq = q.LengthSq();
				if (dist_sq < best_dist_sq)
				{
					closest_set = 0b0011;
					closest_point = q;
					best_dist_sq = dist_sq;
				}
			}
		}

		set = closest_set;
		return closest_point;
	}

	/// <summary>
	/// Get the closest point to the origin of triangle (inA, inB, inC)
	/// outSet describes which features are closest: 1 = a, 2 = b, 4 = c, 5 = line segment ac, 7 = triangle interior etc.
	/// If MustIncludeC is true, the function assumes that C is part of the closest feature (vertex, edge, face) and does less work, if the assumption is not true then a closest point to the other features is returned.
	/// </summary>
	// Port: the body is the Inline method, which CastShape for a triangle inlines; this NoInlining copy keeps the other callers as they were
	[MethodImpl(MethodImplOptions.NoInlining)]
	public static Vec3 GetClosestPointOnTriangle(Vec3Arg a, Vec3Arg b, Vec3Arg c, out uint32 set, bool MustIncludeC = false) => GetClosestPointOnTriangleInline(a, b, c, out set, MustIncludeC);

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static Vec3 GetClosestPointOnTriangleInline(Vec3Arg inA, Vec3Arg b, Vec3Arg inC, out uint32 set, bool MustIncludeC = false)
	{
		// Taken from: Real-Time Collision Detection - Christer Ericson (Section: Closest Point on Triangle to Point)
		// With p = 0

		// The most accurate normal is calculated by using the two shortest edges
		// See: https://box2d.org/posts/2014/01/troublesome-triangle/
		// The difference in normals is most pronounced when one edge is much smaller than the others (in which case the other 2 must have roughly the same length).
		// Therefore we can suffice by just picking the shortest from 2 edges and use that with the 3rd edge to calculate the normal.
		// In this case we ensure that ab is shorter than bc by swapping a and c if it is not.
		UVec4 swap_ac;
		{
			Vec3 ba = inA - b;
			Vec3 bc = inC - b;
			swap_ac = Vec4.sLess(bc.DotV4(bc), ba.DotV4(ba));
		}
		Vec3 a = Vec3.sSelect(inA, inC, swap_ac);
		Vec3 c = Vec3.sSelect(inC, inA, swap_ac);

		// Calculate normal
		Vec3 ab = b - a;
		Vec3 ac = c - a;
		Vec3 n = ab.CrossPrecise(ac);
		float n_len_sq = n.LengthSq();

		// Check degenerate
		if (n_len_sq < 1.0e-10f) // Square(FLT_EPSILON) was too small and caused numerical problems, see test case TestCollideParallelTriangleVsCapsule
			return GetClosestPointOnTriangleDegenerate(inA, b, inC, a, ac, out set, MustIncludeC);

		// Check if P in vertex region outside A
		Vec3 ap = -a;
		float d1 = ab.Dot(ap);
		float d2 = ac.Dot(ap);
		if (d1 <= 0.0f && d2 <= 0.0f)
		{
			set = (uint32)(swap_ac.GetX() != 0 ? 0b0100 : 0b0001);
			return a; // barycentric coordinates (1,0,0)
		}

		// Check if P in vertex region outside B
		Vec3 bp = -b;
		float d3 = ab.Dot(bp);
		float d4 = ac.Dot(bp);
		if (d3 >= 0.0f && d4 <= d3)
		{
			set = 0b0010;
			return b; // barycentric coordinates (0,1,0)
		}

		// Check if P in edge region of AB, if so return projection of P onto AB
		if (d1 * d4 <= d3 * d2 && d1 >= 0.0f && d3 <= 0.0f)
		{
			float v = d1 / (d1 - d3);
			set = (uint32)(swap_ac.GetX() != 0 ? 0b0110 : 0b0011);
			return a + v * ab; // barycentric coordinates (1-v,v,0)
		}

		// Check if P in vertex region outside C
		Vec3 cp = -c;
		float d5 = ab.Dot(cp);
		float d6 = ac.Dot(cp);
		if (d6 >= 0.0f && d5 <= d6)
		{
			set = (uint32)(swap_ac.GetX() != 0 ? 0b0001 : 0b0100);
			return c; // barycentric coordinates (0,0,1)
		}

		// Check if P in edge region of AC, if so return projection of P onto AC
		if (d5 * d2 <= d1 * d6 && d2 >= 0.0f && d6 <= 0.0f)
		{
			float w = d2 / (d2 - d6);
			set = 0b0101;
			return a + w * ac; // barycentric coordinates (1-w,0,w)
		}

		// Check if P in edge region of BC, if so return projection of P onto BC
		float d4_d3 = d4 - d3;
		float d5_d6 = d5 - d6;
		if (d3 * d6 <= d5 * d4 && d4_d3 >= 0.0f && d5_d6 >= 0.0f)
		{
			float w = d4_d3 / (d4_d3 + d5_d6);
			set = (uint32)(swap_ac.GetX() != 0 ? 0b0011 : 0b0110);
			return b + w * (c - b); // barycentric coordinates (0,1-w,w)
		}

		// P inside face region.
		// Here we deviate from Christer Ericson's article to improve accuracy.
		// Determine distance between triangle and origin: distance = (centroid - origin) . normal / |normal|
		// Closest point to origin is then: distance . normal / |normal|
		// Note that this way of calculating the closest point is much more accurate than first calculating barycentric coordinates
		// and then calculating the closest point based on those coordinates.
		set = 0b0111;
		return n * (a + b + c).Dot(n) / (3.0f * n_len_sq);
	}

	/// <summary>
	/// Check if the origin is outside the plane of triangle (inA, inB, inC). inD specifies the front side of the plane.
	/// </summary>
	public static bool OriginOutsideOfPlane(Vec3Arg a, Vec3Arg b, Vec3Arg c, Vec3Arg d)
	{
		// Taken from: Real-Time Collision Detection - Christer Ericson (Section: Closest Point on Tetrahedron to Point)
		// With p = 0

		// Test if point p and d lie on opposite sides of plane through abc
		Vec3 n = (b - a).CrossPrecise(c - a);
		float signp = a.Dot(n); // [AP AB AC]
		float signd = (d - a).Dot(n); // [AD AB AC]

		// Points on opposite sides if expression signs are the same
		// Note that we left out the minus sign in signp so we need to check > 0 instead of < 0 as in Christer's book
		// We compare against a small negative value to allow for a little bit of slop in the calculations
		return signp * signd > -FLT_EPSILON;
	}

	/// <summary>
	/// Returns for each of the planes of the tetrahedron if the origin is inside it
	/// Roughly equivalent to:
	///	[OriginOutsideOfPlane(inA, inB, inC, inD),
	///	 OriginOutsideOfPlane(inA, inC, inD, inB),
	///	 OriginOutsideOfPlane(inA, inD, inB, inC),
	///	 OriginOutsideOfPlane(inB, inD, inC, inA)]
	/// </summary>
	// Port: the source declares this inline; it has a single caller
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static UVec4 OriginOutsideOfTetrahedronPlanes(Vec3Arg a, Vec3Arg b, Vec3Arg c, Vec3Arg d)
	{
		Vec3 ab = b - a;
		Vec3 ac = c - a;
		Vec3 ad = d - a;
		Vec3 bd = d - b;
		Vec3 bc = c - b;

		Vec3 ab_cross_ac = ab.CrossPrecise(ac);
		Vec3 ac_cross_ad = ac.CrossPrecise(ad);
		Vec3 ad_cross_ab = ad.CrossPrecise(ab);
		Vec3 bd_cross_bc = bd.CrossPrecise(bc);

		// For each plane get the side on which the origin is
		float signp0 = a.Dot(ab_cross_ac); // ABC
		float signp1 = a.Dot(ac_cross_ad); // ACD
		float signp2 = a.Dot(ad_cross_ab); // ADB
		float signp3 = b.Dot(bd_cross_bc); // BDC
		Vec4 signp = new(signp0, signp1, signp2, signp3);

		// For each plane get the side that is outside (determined by the 4th point)
		float signd0 = ad.Dot(ab_cross_ac);  // D
		float signd1 = ab.Dot(ac_cross_ad);  // B
		float signd2 = ac.Dot(ad_cross_ab);  // C
		float signd3 = -ab.Dot(bd_cross_bc); // A
		Vec4 signd = new(signd0, signd1, signd2, signd3);

		// The winding of all triangles has been chosen so that signd should have the
		// same sign for all components. If this is not the case the tetrahedron
		// is degenerate and we return that the origin is in front of all sides
		int sign_bits = signd.GetSignBits();
		return sign_bits switch
		{
			0 => Vec4.sGreaterOrEqual(signp, Vec4.sReplicate(-FLT_EPSILON)), // All positive
			0xf => Vec4.sLessOrEqual(signp, Vec4.sReplicate(FLT_EPSILON)), // All negative
			_ => UVec4.sReplicate(0xffffffff), // Mixed signs, degenerate tetrahedron
		};
	}

	/// <summary>
	/// Get the closest point between tetrahedron (inA, inB, inC, inD) to the origin
	/// outSet specifies which feature was closest, 1 = a, 2 = b, 4 = c, 8 = d. Edges have 2 bits set, triangles 3 and if the point is in the interior 4 bits are set.
	/// If MustIncludeD is true, the function assumes that D is part of the closest feature (vertex, edge, face, tetrahedron) and does less work, if the assumption is not true then a closest point to the other features is returned.
	/// </summary>
	public static Vec3 GetClosestPointOnTetrahedron(Vec3Arg a, Vec3Arg b, Vec3Arg c, Vec3Arg d, out uint32 outSet, bool MustIncludeD = false)
	{
		// Taken from: Real-Time Collision Detection - Christer Ericson (Section: Closest Point on Tetrahedron to Point)
		// With p = 0

		// Start out assuming point inside all halfspaces, so closest to itself
		uint32 closest_set = 0b1111;
		Vec3 closest_point = Vec3.sZero();
		float best_dist_sq = FLT_MAX;

		// Determine for each of the faces of the tetrahedron if the origin is in front of the plane
		UVec4 origin_out_of_planes = OriginOutsideOfTetrahedronPlanes(a, b, c, d);

		// If point outside face abc then compute closest point on abc
		if (origin_out_of_planes.GetX() != 0) // OriginOutsideOfPlane(inA, inB, inC, inD)
		{
			if (MustIncludeD)
			{
				// If the closest point must include D then ABC cannot be closest but the closest point
				// cannot be an interior point either so we return A as closest point
				closest_set = 0b0001;
				closest_point = a;
			}
			else
			{
				// Test the face normally
				closest_point = GetClosestPointOnTriangle(a, b, c, out closest_set, false);
			}
			best_dist_sq = closest_point.LengthSq();
		}

		// Repeat test for face acd
		if (origin_out_of_planes.GetY() != 0) // OriginOutsideOfPlane(inA, inC, inD, inB)
		{
			uint32 set;
			Vec3 q = GetClosestPointOnTriangle(a, c, d, out set, MustIncludeD);
			float dist_sq = q.LengthSq();
			if (dist_sq < best_dist_sq)
			{
				best_dist_sq = dist_sq;
				closest_point = q;
				closest_set = (set & 0b0001) + ((set & 0b0110) << 1);
			}
		}

		// Repeat test for face adb
		if (origin_out_of_planes.GetZ() != 0) // OriginOutsideOfPlane(inA, inD, inB, inC)
		{
			// Keep original vertex order, it doesn't matter if the triangle is facing inward or outward
			// and it improves consistency for GJK which will always add a new vertex D and keep the closest
			// feature from the previous iteration in ABC
			uint32 set;
			Vec3 q = GetClosestPointOnTriangle(a, b, d, out set, MustIncludeD);
			float dist_sq = q.LengthSq();
			if (dist_sq < best_dist_sq)
			{
				best_dist_sq = dist_sq;
				closest_point = q;
				closest_set = (set & 0b0011) + ((set & 0b0100) << 1);
			}
		}

		// Repeat test for face bdc
		if (origin_out_of_planes.GetW() != 0) // OriginOutsideOfPlane(inB, inD, inC, inA)
		{
			// Keep original vertex order, it doesn't matter if the triangle is facing inward or outward
			// and it improves consistency for GJK which will always add a new vertex D and keep the closest
			// feature from the previous iteration in ABC
			uint32 set;
			Vec3 q = GetClosestPointOnTriangle(b, c, d, out set, MustIncludeD);
			float dist_sq = q.LengthSq();
			if (dist_sq < best_dist_sq)
			{
				closest_point = q;
				closest_set = set << 1;
			}
		}

		outSet = closest_set;
		return closest_point;
	}
}
