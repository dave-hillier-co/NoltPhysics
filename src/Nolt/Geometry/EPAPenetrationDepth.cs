// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

//#define JPH_EPA_PENETRATION_DEPTH_DEBUG

namespace Nolt;

/// <summary>
/// Implementation of Expanding Polytope Algorithm as described in:
///
/// Proximity Queries and Penetration Depth Computation on 3D Game Objects - Gino van den Bergen
///
/// The implementation of this algorithm does not completely follow the article, instead of splitting
/// triangles at each edge as in fig. 7 in the article, we build a convex hull (removing any triangles that
/// are facing the new point, thereby avoiding the problem of getting really oblong triangles as mentioned in
/// the article).
///
/// The algorithm roughly works like:
///
/// - Start with a simplex of the Minkowski sum (difference) of two objects that was calculated by GJK
/// - This simplex should contain the origin (or else GJK would have reported: no collision)
/// - In cases where the simplex consists of 1 - 3 points, find some extra support points (of the Minkowski sum) to get to at least 4 points
/// - Convert this into a convex hull with non-zero volume (which includes the origin)
/// - A: Calculate the closest point to the origin for all triangles of the hull and take the closest one
/// - Calculate a new support point (of the Minkowski sum) in this direction and add this point to the convex hull
/// - This will remove all faces that are facing the new point and will create new triangles to fill up the hole
/// - Loop to A until no closer point found
/// - The closest point indicates the position / direction of least penetration
/// </summary>
public struct EPAPenetrationDepth
{
	public EPAPenetrationDepth() { }

	// Port: the state of the constructor without zeroing the GJK simplex arrays, which the source leaves uninitialised (every GJK entry point resets mNumPoints before reading them). For a struct made with Unsafe.SkipInit.
	[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
	public void Init()
	{
		mGJK.Init();
#if JPH_ENABLE_ASSERTS
		mGJKTolerance = 0.0f;
#endif // JPH_ENABLE_ASSERTS
	}

	// Typedefs
	private const int cMaxPoints = EPAConvexHullBuilder.cMaxPoints;
	private const int cMaxPointsToIncludeOriginInHull = 32;
	// static_assert(cMaxPointsToIncludeOriginInHull < cMaxPoints);

	// using Triangle = EPAConvexHullBuilder::Triangle;
	// using Points = EPAConvexHullBuilder::Points;

	/// <summary>
	/// The GJK algorithm, used to start the EPA algorithm
	/// </summary>
	private GJKClosestPoint mGJK = new GJKClosestPoint();

#if JPH_ENABLE_ASSERTS
	/// <summary>
	/// Tolerance as passed to the GJK algorithm, used for asserting.
	/// </summary>
	private float mGJKTolerance = 0.0f;
#endif // JPH_ENABLE_ASSERTS

	/// <summary>
	/// A list of support points for the EPA algorithm
	/// </summary>
	private struct SupportPoints
	{
		public SupportPoints() { }

		/// <summary>
		/// List of support points
		/// </summary>
		// Perf: the per-thread instance, released by the EPAConvexHullBuilder.ScopedRelease in GetPenetrationDepthStepEPA
		public EPAConvexHullBuilder.Points mY = EPAConvexHullBuilder.Points.sAcquire();

		[System.Runtime.CompilerServices.InlineArray(cMaxPoints)]
		public struct mP_Array
		{
			private Vec3 mElement0;
		}
		public mP_Array mP;

		[System.Runtime.CompilerServices.InlineArray(cMaxPoints)]
		public struct mQ_Array
		{
			private Vec3 mElement0;
		}
		public mQ_Array mQ;

		/// <summary>
		/// Calculate and add new support point to the list of points
		/// </summary>
		public Vec3 Add<A, B>(ref A inA, ref B inB, Vec3Arg inDirection, out int outIndex)
			where A : ISupport, allows ref struct
			where B : ISupport, allows ref struct
		{
			// Get support point of the minkowski sum A - B
			Vec3 p = inA.GetSupport(inDirection);
			Vec3 q = inB.GetSupport(-inDirection);
			Vec3 w = p - q;

			// Store new point
			outIndex = (int)mY.mBase.size();
			mY.mBase.push_back(w);
			mP[outIndex] = p;
			mQ[outIndex] = q;

			return w;
		}
	}

	/// <summary>
	/// Return code for GetPenetrationDepthStepGJK
	/// </summary>
	public enum EStatus
	{
		/// <summary>
		/// Returned if the objects don't collide, in this case outPointA/outPointB are invalid
		/// </summary>
		NotColliding,
		/// <summary>
		/// Returned if the objects penetrate
		/// </summary>
		Colliding,
		/// <summary>
		/// Returned if the objects penetrate further than the convex radius. In this case you need to call GetPenetrationDepthStepEPA to get the actual penetration depth.
		/// </summary>
		Indeterminate
	}

	/// <summary>
	/// Calculates penetration depth between two objects, first step of two (the GJK step)
	///
	/// @param inAExcludingConvexRadius Object A without convex radius.
	/// @param inBExcludingConvexRadius Object B without convex radius.
	/// @param inConvexRadiusA Convex radius for A.
	/// @param inConvexRadiusB Convex radius for B.
	/// @param ioV Pass in previously returned value or (1, 0, 0). On return this value is changed to direction to move B out of collision along the shortest path (magnitude is meaningless).
	/// @param inTolerance Minimal distance before A and B are considered colliding.
	/// @param outPointA Position on A that has the least amount of penetration.
	/// @param outPointB Position on B that has the least amount of penetration.
	/// Use |outPointB - outPointA| to get the distance of penetration.
	/// </summary>
	public EStatus GetPenetrationDepthStepGJK<AE, BE>(ref AE inAExcludingConvexRadius, float inConvexRadiusA, ref BE inBExcludingConvexRadius, float inConvexRadiusB, float inTolerance, ref Vec3 ioV, out Vec3 outPointA, out Vec3 outPointB)
		where AE : ISupport, allows ref struct
		where BE : ISupport, allows ref struct
	{
		outPointA = default;
		outPointB = default;

#if JPH_ENABLE_ASSERTS
		mGJKTolerance = inTolerance;
#endif

		// Don't supply a zero ioV, we only want to get points on the hull of the Minkowsky sum and not internal points.
		//
		// Note that if the assert below triggers, it is very likely that you have a MeshShape that contains a degenerate triangle (e.g. a sliver).
		// Go up a couple of levels in the call stack to see if we're indeed testing a triangle and if it is degenerate.
		// If this is the case then fix the triangles you supply to the MeshShape.
		JPH.Assert(!ioV.IsNearZero());

		// Get closest points
		float combined_radius = inConvexRadiusA + inConvexRadiusB;
		float combined_radius_sq = combined_radius * combined_radius;
		float closest_points_dist_sq = mGJK.GetClosestPoints(ref inAExcludingConvexRadius, ref inBExcludingConvexRadius, inTolerance, combined_radius_sq, ref ioV, out outPointA, out outPointB);
		if (closest_points_dist_sq > combined_radius_sq)
		{
			// No collision
			return EStatus.NotColliding;
		}
		if (closest_points_dist_sq > 0.0f)
		{
			// Collision within convex radius, adjust points for convex radius
			float v_len = Sqrt(closest_points_dist_sq); // GetClosestPoints function returns |ioV|^2 when return value < FLT_MAX
			outPointA += ioV * (inConvexRadiusA / v_len);
			outPointB -= ioV * (inConvexRadiusB / v_len);
			return EStatus.Colliding;
		}

		return EStatus.Indeterminate;
	}

	// Port: GetPenetrationDepthStepGJK for a ConvexShape.Support vs a triangle, calling the GJK GetClosestPoints specialised for them
	public EStatus GetPenetrationDepthStepGJK(ConvexShape.Support inAExcludingConvexRadius, float inConvexRadiusA, ref TriangleConvexSupport inBExcludingConvexRadius, float inConvexRadiusB, float inTolerance, ref Vec3 ioV, out Vec3 outPointA, out Vec3 outPointB)
	{
		outPointA = default;
		outPointB = default;

#if JPH_ENABLE_ASSERTS
		mGJKTolerance = inTolerance;
#endif

		// Don't supply a zero ioV, we only want to get points on the hull of the Minkowsky sum and not internal points.
		//
		// Note that if the assert below triggers, it is very likely that you have a MeshShape that contains a degenerate triangle (e.g. a sliver).
		// Go up a couple of levels in the call stack to see if we're indeed testing a triangle and if it is degenerate.
		// If this is the case then fix the triangles you supply to the MeshShape.
		JPH.Assert(!ioV.IsNearZero());

		// Get closest points
		float combined_radius = inConvexRadiusA + inConvexRadiusB;
		float combined_radius_sq = combined_radius * combined_radius;
		float closest_points_dist_sq = mGJK.GetClosestPoints(inAExcludingConvexRadius, ref inBExcludingConvexRadius, inTolerance, combined_radius_sq, ref ioV, out outPointA, out outPointB);
		if (closest_points_dist_sq > combined_radius_sq)
		{
			// No collision
			return EStatus.NotColliding;
		}
		if (closest_points_dist_sq > 0.0f)
		{
			// Collision within convex radius, adjust points for convex radius
			float v_len = Sqrt(closest_points_dist_sq); // GetClosestPoints function returns |ioV|^2 when return value < FLT_MAX
			outPointA += ioV * (inConvexRadiusA / v_len);
			outPointB -= ioV * (inConvexRadiusB / v_len);
			return EStatus.Colliding;
		}

		return EStatus.Indeterminate;
	}

	/// <summary>
	/// Calculates penetration depth between two objects, second step (the EPA step)
	///
	/// @param inAIncludingConvexRadius Object A with convex radius
	/// @param inBIncludingConvexRadius Object B with convex radius
	/// @param inTolerance A factor that determines the accuracy of the result. If the change of the squared distance is less than inTolerance * current_penetration_depth^2 the algorithm will terminate. Should be bigger or equal to FLT_EPSILON.
	/// @param outV Direction to move B out of collision along the shortest path (magnitude is meaningless)
	/// @param outPointA Position on A that has the least amount of penetration
	/// @param outPointB Position on B that has the least amount of penetration
	/// Use |outPointB - outPointA| to get the distance of penetration
	///
	/// @return False if the objects don't collide, in this case outPointA/outPointB are invalid.
	/// True if the objects penetrate
	/// </summary>
	// Perf: locals are not zeroed on entry (the source leaves them uninitialised, support_points.mP and mQ are 4 KB); every local is written before it is read, and the method has no stackalloc
	[System.Runtime.CompilerServices.SkipLocalsInit]
	public bool GetPenetrationDepthStepEPA<AI, BI>(scoped ref AI inAIncludingConvexRadius, scoped ref BI inBIncludingConvexRadius, float inTolerance, out Vec3 outV, out Vec3 outPointA, out Vec3 outPointB)
		where AI : ISupport, allows ref struct
		where BI : ISupport, allows ref struct
	{
		outV = default;
		outPointA = default;
		outPointB = default;

		// Check that the tolerance makes sense (smaller value than this will just result in needless iterations)
		JPH.Assert(inTolerance >= FLT_EPSILON);

		// Fetch the simplex from GJK algorithm
		SupportPoints support_points = new SupportPoints();
		// Perf: returns support_points.mY to its thread slot on every exit, see EPAConvexHullBuilder.Points.sAcquire
		using EPAConvexHullBuilder.ScopedRelease points_release = new EPAConvexHullBuilder.ScopedRelease(null, support_points.mY);
		// StaticArray.AsSpan() only spans the used elements (size 0 here), while C++ writes into the raw storage, so receive into a full capacity buffer and push
		SupportPoints.mP_Array simplex_y = default;
		mGJK.GetClosestPointsSimplex(simplex_y, support_points.mP, support_points.mQ, out uint simplex_size);
		for (uint i = 0; i < simplex_size; ++i)
			support_points.mY.mBase.push_back(simplex_y[(int)i]);

		// Fill up the amount of support points to 4
		switch (support_points.mY.mBase.size())
		{
		case 1:
			{
				// 1 vertex, which must be at the origin, which is useless for our purpose
#if JPH_ENABLE_ASSERTS
				JPH.Assert(support_points.mY.mBase[0].IsNearZero(Square(mGJKTolerance)));
#endif
				support_points.mY.mBase.pop_back();

				// Add support points in 4 directions to form a tetrahedron around the origin
				int idx1, idx2, idx3, idx4;
				support_points.Add(ref inAIncludingConvexRadius, ref inBIncludingConvexRadius, new Vec3(0, 1, 0), out idx1);
				support_points.Add(ref inAIncludingConvexRadius, ref inBIncludingConvexRadius, new Vec3(-1, -1, -1), out idx2);
				support_points.Add(ref inAIncludingConvexRadius, ref inBIncludingConvexRadius, new Vec3(1, -1, -1), out idx3);
				support_points.Add(ref inAIncludingConvexRadius, ref inBIncludingConvexRadius, new Vec3(0, -1, 1), out idx4);
				JPH.Assert(idx1 == 0);
				JPH.Assert(idx2 == 1);
				JPH.Assert(idx3 == 2);
				JPH.Assert(idx4 == 3);
				break;
			}

		case 2:
			{
				// Two vertices, create 3 extra by taking perpendicular axis and rotating it around in 120 degree increments
				Vec3 axis = (support_points.mY.mBase[1] - support_points.mY.mBase[0]).Normalized();
				Mat44 rotation = Mat44.sRotation(axis, DegreesToRadians(120.0f));
				Vec3 dir1 = axis.GetNormalizedPerpendicular();
				Vec3 dir2 = rotation * dir1;
				Vec3 dir3 = rotation * dir2;
				int idx1, idx2, idx3;
				support_points.Add(ref inAIncludingConvexRadius, ref inBIncludingConvexRadius, dir1, out idx1);
				support_points.Add(ref inAIncludingConvexRadius, ref inBIncludingConvexRadius, dir2, out idx2);
				support_points.Add(ref inAIncludingConvexRadius, ref inBIncludingConvexRadius, dir3, out idx3);
				JPH.Assert(idx1 == 2);
				JPH.Assert(idx2 == 3);
				JPH.Assert(idx3 == 4);
				break;
			}

		case 3:
		case 4:
			// We already have enough points
			break;
		}

		// Create hull out of the initial points
		JPH.Assert(support_points.mY.mBase.size() >= 3);
		// Perf: per-thread instance returned on every exit, see EPAConvexHullBuilder.sAcquire
		EPAConvexHullBuilder hull = EPAConvexHullBuilder.sAcquire(support_points.mY);
		using EPAConvexHullBuilder.ScopedRelease hull_release = new EPAConvexHullBuilder.ScopedRelease(hull, null);
		hull.Initialize(0, 1, 2);
		// The loop index has the unsigned size type of the points list, as the source's size_type is unsigned
		for (uint i = 3; i < support_points.mY.mBase.size(); ++i)
		{
			float dist_sq;
			int t = hull.FindFacingTriangle(support_points.mY.mBase[i], out dist_sq); // Port: triangles are block indices, -1 is the source's nullptr
			if (t != -1)
			{
				ref StaticArray<int, Storage_128<int>> new_triangles = ref hull.mNewTriangles; // Perf: see EPAConvexHullBuilder.mNewTriangles
				new_triangles.clear();
				if (!hull.AddPoint(t, (int)i, FLT_MAX, ref new_triangles))
				{
					// We can't recover from a failure to add a point to the hull because the old triangles have been unlinked already.
					// Assume no collision. This can happen if the shapes touch in 1 point (or plane) in which case the hull is degenerate.
					return false;
				}
			}
		}


		// Loop until we are sure that the origin is inside the hull
		for (;;)
		{
			// Get the next closest triangle
			int t_idx = hull.PeekClosestTriangleInQueue();
			ref EPAConvexHullBuilder.Triangle t = ref hull.GetTriangle(t_idx);

			// Don't process removed triangles, just free them (because they're in a heap we don't remove them earlier since we would have to rebuild the sorted heap)
			if (t.mRemoved)
			{
				hull.PopClosestTriangleFromQueue();

				// If we run out of triangles, we couldn't include the origin in the hull so there must be very little penetration and we report no collision.
				if (!hull.HasNextTriangle())
					return false;

				hull.FreeTriangle(t_idx);
				continue;
			}

			// If the closest to the triangle is zero or positive, the origin is in the hull and we can proceed to the main algorithm
			if (t.mClosestLenSq >= 0.0f)
				break;


			// Remove the triangle from the queue before we start adding new ones (which may result in a new closest triangle at the front of the queue)
			hull.PopClosestTriangleFromQueue();

			// Add a support point to get the origin inside the hull
			int new_index;
			Vec3 w = support_points.Add(ref inAIncludingConvexRadius, ref inBIncludingConvexRadius, t.mNormal, out new_index);


			// Add the point to the hull, if we fail we terminate and report no collision
			ref StaticArray<int, Storage_128<int>> new_triangles = ref hull.mNewTriangles; // Perf: see EPAConvexHullBuilder.mNewTriangles
			new_triangles.clear();
			if (!t.IsFacing(w) || !hull.AddPoint(t_idx, new_index, FLT_MAX, ref new_triangles))
				return false;

			// The triangle is facing the support point "w" and can now be safely removed
			JPH.Assert(t.mRemoved);
			hull.FreeTriangle(t_idx);

			// If we run out of triangles or points, we couldn't include the origin in the hull so there must be very little penetration and we report no collision.
			if (!hull.HasNextTriangle() || (int)support_points.mY.mBase.size() >= cMaxPointsToIncludeOriginInHull)
				return false;
		}


		// Current closest distance to origin
		float closest_dist_sq = FLT_MAX;

		// Remember last good triangle
		int last = -1; // Port: block index of the triangle, -1 is the source's nullptr

		// If we want to flip the penetration depth
		bool flip_v_sign = false;

		// Loop until closest point found
		do
		{
			// Get closest triangle to the origin
			int t_idx = hull.PopClosestTriangleFromQueue();
			ref EPAConvexHullBuilder.Triangle t = ref hull.GetTriangle(t_idx);

			// Don't process removed triangles, just free them (because they're in a heap we don't remove them earlier since we would have to rebuild the sorted heap)
			if (t.mRemoved)
			{
				hull.FreeTriangle(t_idx);
				continue;
			}

			// Check if next triangle is further away than closest point, we've found the closest point
			if (t.mClosestLenSq >= closest_dist_sq)
				break;

			// Replace last good with this triangle
			if (last != -1)
				hull.FreeTriangle(last);
			last = t_idx;

			// Add support point in direction of normal of the plane
			// Note that the article uses the closest point between the origin and plane, but this always has the exact same direction as the normal (if the origin is behind the plane)
			// and this way we do less calculations and lose less precision
			int new_index;
			Vec3 w = support_points.Add(ref inAIncludingConvexRadius, ref inBIncludingConvexRadius, t.mNormal, out new_index);

			// Project w onto the triangle normal
			float dot = t.mNormal.Dot(w);

			// Check if we just found a separating axis. This can happen if the shape shrunk by convex radius and then expanded by
			// convex radius is bigger then the original shape due to inaccuracies in the shrinking process.
			if (dot < 0.0f)
				return false;

			// Get the distance squared (along normal) to the support point
			float dist_sq = Square(dot) / t.mNormal.LengthSq();


			// If the error became small enough, we've converged
			if (dist_sq - t.mClosestLenSq < t.mClosestLenSq * inTolerance)
			{
				break;
			}

			// Keep track of the minimum distance
			closest_dist_sq = (dist_sq < closest_dist_sq ? dist_sq : closest_dist_sq);

			// If the triangle thinks this point is not front facing, we've reached numerical precision and we're done
			if (!t.IsFacing(w))
			{
				break;
			}

			// Add point to hull
			ref StaticArray<int, Storage_128<int>> new_triangles = ref hull.mNewTriangles; // Perf: see EPAConvexHullBuilder.mNewTriangles
			new_triangles.clear();
			if (!hull.AddPoint(t_idx, new_index, closest_dist_sq, ref new_triangles))
			{
				break;
			}

			// If the hull is starting to form defects then we're reaching numerical precision and we have to stop
			bool has_defect = false;
			foreach (int nt in new_triangles.AsSpan())
				if (hull.GetTriangle(nt).IsFacingOrigin())
				{
					has_defect = true;
					break;
				}
			if (has_defect)
			{
				// When the hull has defects it is possible that the origin has been classified on the wrong side of the triangle
				// so we do an additional check to see if the penetration in the -triangle normal direction is smaller than
				// the penetration in the triangle normal direction. If so we must flip the sign of the penetration depth.
				Vec3 w2 = inAIncludingConvexRadius.GetSupport(-t.mNormal) - inBIncludingConvexRadius.GetSupport(t.mNormal);
				float dot2 = -t.mNormal.Dot(w2);
				if (dot2 < dot)
					flip_v_sign = true;
				break;
			}
		}
		while (hull.HasNextTriangle() && (int)support_points.mY.mBase.size() < cMaxPoints);

		// Determine closest points, if last == null it means the hull was a plane so there's no penetration
		if (last == -1)
			return false;
		ref EPAConvexHullBuilder.Triangle last_triangle = ref hull.GetTriangle(last);


		// Calculate penetration by getting the vector from the origin to the closest point on the triangle:
		// distance = (centroid - origin) . normal / |normal|, closest = origin + distance * normal / |normal|
		outV = (last_triangle.mCentroid.Dot(last_triangle.mNormal) / last_triangle.mNormal.LengthSq()) * last_triangle.mNormal;

		// If penetration is near zero, treat this as a non collision since we cannot find a good normal
		if (outV.IsNearZero())
			return false;

		// Check if we have to flip the sign of the penetration depth
		if (flip_v_sign)
			outV = -outV;

		// Use the barycentric coordinates for the closest point to the origin to find the contact points on A and B
		Vec3 p0 = support_points.mP[last_triangle.mEdge[0].mStartIdx];
		Vec3 p1 = support_points.mP[last_triangle.mEdge[1].mStartIdx];
		Vec3 p2 = support_points.mP[last_triangle.mEdge[2].mStartIdx];

		Vec3 q0 = support_points.mQ[last_triangle.mEdge[0].mStartIdx];
		Vec3 q1 = support_points.mQ[last_triangle.mEdge[1].mStartIdx];
		Vec3 q2 = support_points.mQ[last_triangle.mEdge[2].mStartIdx];

		if (last_triangle.mLambdaRelativeTo0)
		{
			// y0 was the reference vertex
			outPointA = p0 + last_triangle.mLambda[0] * (p1 - p0) + last_triangle.mLambda[1] * (p2 - p0);
			outPointB = q0 + last_triangle.mLambda[0] * (q1 - q0) + last_triangle.mLambda[1] * (q2 - q0);
		}
		else
		{
			// y1 was the reference vertex
			outPointA = p1 + last_triangle.mLambda[0] * (p0 - p1) + last_triangle.mLambda[1] * (p2 - p1);
			outPointB = q1 + last_triangle.mLambda[0] * (q0 - q1) + last_triangle.mLambda[1] * (q2 - q1);
		}

		return true;
	}

	/// <summary>
	/// This function combines the GJK and EPA steps and is provided as a convenience function.
	/// Note: less performant since you're providing all support functions in one go
	/// Note 2: You need to initialize ioV, see documentation at GetPenetrationDepthStepGJK!
	/// </summary>
	public bool GetPenetrationDepth<AE, AI, BE, BI>(ref AE inAExcludingConvexRadius, ref AI inAIncludingConvexRadius, float inConvexRadiusA, ref BE inBExcludingConvexRadius, ref BI inBIncludingConvexRadius, float inConvexRadiusB, float inCollisionToleranceSq, float inPenetrationTolerance, ref Vec3 ioV, out Vec3 outPointA, out Vec3 outPointB)
		where AE : ISupport, allows ref struct
		where AI : ISupport, allows ref struct
		where BE : ISupport, allows ref struct
		where BI : ISupport, allows ref struct
	{
		outPointA = default;
		outPointB = default;

		// Check result of collision detection
		switch (GetPenetrationDepthStepGJK(ref inAExcludingConvexRadius, inConvexRadiusA, ref inBExcludingConvexRadius, inConvexRadiusB, inCollisionToleranceSq, ref ioV, out outPointA, out outPointB))
		{
		case EPAPenetrationDepth.EStatus.Colliding:
			return true;

		case EPAPenetrationDepth.EStatus.NotColliding:
			return false;

		case EPAPenetrationDepth.EStatus.Indeterminate:
			return GetPenetrationDepthStepEPA(ref inAIncludingConvexRadius, ref inBIncludingConvexRadius, inPenetrationTolerance, out ioV, out outPointA, out outPointB);
		}

		JPH.Assert(false);
		return false;
	}

	/// <summary>
	/// Test if a cast shape inA moving from inStart to lambda * inStart.GetTranslation() + inDirection where lambda e [0, ioLambda&gt; intersects inB
	///
	/// @param inStart Start position and orientation of the convex object
	/// @param inDirection Direction of the sweep (ioLambda * inDirection determines length)
	///	@param inCollisionTolerance The minimal distance between A and B before they are considered colliding
	/// @param inPenetrationTolerance A factor that determines the accuracy of the result. If the change of the squared distance is less than inTolerance * current_penetration_depth^2 the algorithm will terminate. Should be bigger or equal to FLT_EPSILON.
	/// @param inA The convex object A, must support the GetSupport(Vec3) function.
	/// @param inB The convex object B, must support the GetSupport(Vec3) function.
	/// @param inConvexRadiusA The convex radius of A, this will be added on all sides to pad A.
	/// @param inConvexRadiusB The convex radius of B, this will be added on all sides to pad B.
	/// @param inReturnDeepestPoint If the shapes are initially intersecting this determines if the EPA algorithm will run to find the deepest point
	/// @param ioLambda The max fraction along the sweep, on output updated with the actual collision fraction.
	///	@param outPointA is the contact point on A
	///	@param outPointB is the contact point on B
	/// @param outContactNormal is either the contact normal when the objects are touching or the penetration axis when the objects are penetrating at the start of the sweep (pointing from A to B, length will not be 1)
	///
	/// @return true if the a hit was found, in which case ioLambda, outPointA, outPointB and outSurfaceNormal are updated.
	/// </summary>
	public bool CastShape<A, B>(Mat44Arg inStart, Vec3Arg inDirection, float inCollisionTolerance, float inPenetrationTolerance, ref A inA, ref B inB, float inConvexRadiusA, float inConvexRadiusB, bool inReturnDeepestPoint, ref float ioLambda, ref Vec3 outPointA, ref Vec3 outPointB, ref Vec3 outContactNormal)
		where A : ISupport, allows ref struct
		where B : ISupport, allows ref struct
	{
#if JPH_ENABLE_ASSERTS
		mGJKTolerance = inCollisionTolerance;
#endif

		// First determine if there's a collision at all
		// GJK takes its outputs as out parameters (reset on entry), C++ leaves the caller's values untouched on a miss, so receive in locals and copy on a hit
		if (!mGJK.CastShape(inStart, inDirection, inCollisionTolerance, ref inA, ref inB, inConvexRadiusA, inConvexRadiusB, ref ioLambda, out Vec3 gjk_point_a, out Vec3 gjk_point_b, out Vec3 gjk_normal))
			return false;
		outPointA = gjk_point_a;
		outPointB = gjk_point_b;
		outContactNormal = gjk_normal;

		// When our contact normal is too small, we don't have an accurate result
		bool contact_normal_invalid = outContactNormal.IsNearZero(Square(inCollisionTolerance));

		if (inReturnDeepestPoint
			&& ioLambda == 0.0f // Only when lambda = 0 we can have the bodies overlap
			&& (inConvexRadiusA + inConvexRadiusB == 0.0f // When no convex radius was provided we can never trust contact points at lambda = 0
				|| contact_normal_invalid))
		{
			// If we're initially intersecting, we need to run the EPA algorithm in order to find the deepest contact point
			scoped AddConvexRadius<A> add_convex_a = new AddConvexRadius<A>(inA, inConvexRadiusA);
			scoped AddConvexRadius<B> add_convex_b = new AddConvexRadius<B>(inB, inConvexRadiusB);
			scoped TransformedConvexObject<AddConvexRadius<A>> transformed_a = new TransformedConvexObject<AddConvexRadius<A>>(inStart, add_convex_a);
			if (GetPenetrationDepthStepEPA(ref transformed_a, ref add_convex_b, inPenetrationTolerance, out Vec3 epa_v, out Vec3 epa_point_a, out Vec3 epa_point_b))
			{
				outContactNormal = epa_v;
				outPointA = epa_point_a;
				outPointB = epa_point_b;
			}
			else
				outContactNormal = inDirection; // Failed to get the deepest point, use points returned by GJK and use cast direction as normal
		}
		else if (contact_normal_invalid)
		{
			// If we weren't able to calculate a contact normal, use the cast direction instead
			outContactNormal = inDirection;
		}

		return true;
	}

	// Port: CastShape for a ConvexShape.Support vs a triangle, calling the GJK CastShape specialised for them (see GJKClosestPoint.CastShape for a triangle)
	public bool CastShape(Mat44Arg inStart, Vec3Arg inDirection, float inCollisionTolerance, float inPenetrationTolerance, ConvexShape.Support inA, ref TriangleConvexSupport inB, float inConvexRadiusA, float inConvexRadiusB, bool inReturnDeepestPoint, ref float ioLambda, ref Vec3 outPointA, ref Vec3 outPointB, ref Vec3 outContactNormal)
	{
#if JPH_ENABLE_ASSERTS
		mGJKTolerance = inCollisionTolerance;
#endif

		// First determine if there's a collision at all
		// GJK takes its outputs as out parameters (reset on entry), C++ leaves the caller's values untouched on a miss, so receive in locals and copy on a hit
		if (!mGJK.CastShape(inStart, inDirection, inCollisionTolerance, inA, ref inB, inConvexRadiusA, inConvexRadiusB, ref ioLambda, out Vec3 gjk_point_a, out Vec3 gjk_point_b, out Vec3 gjk_normal))
			return false;
		outPointA = gjk_point_a;
		outPointB = gjk_point_b;
		outContactNormal = gjk_normal;

		// When our contact normal is too small, we don't have an accurate result
		bool contact_normal_invalid = outContactNormal.IsNearZero(Square(inCollisionTolerance));

		if (inReturnDeepestPoint
			&& ioLambda == 0.0f // Only when lambda = 0 we can have the bodies overlap
			&& (inConvexRadiusA + inConvexRadiusB == 0.0f // When no convex radius was provided we can never trust contact points at lambda = 0
				|| contact_normal_invalid))
		{
			// If we're initially intersecting, we need to run the EPA algorithm in order to find the deepest contact point
			scoped AddConvexRadius<ConvexShape.Support> add_convex_a = new AddConvexRadius<ConvexShape.Support>(inA, inConvexRadiusA);
			scoped AddConvexRadius<TriangleConvexSupport> add_convex_b = new AddConvexRadius<TriangleConvexSupport>(inB, inConvexRadiusB);
			scoped TransformedConvexObject<AddConvexRadius<ConvexShape.Support>> transformed_a = new TransformedConvexObject<AddConvexRadius<ConvexShape.Support>>(inStart, add_convex_a);
			if (GetPenetrationDepthStepEPA(ref transformed_a, ref add_convex_b, inPenetrationTolerance, out Vec3 epa_v, out Vec3 epa_point_a, out Vec3 epa_point_b))
			{
				outContactNormal = epa_v;
				outPointA = epa_point_a;
				outPointB = epa_point_b;
			}
			else
				outContactNormal = inDirection; // Failed to get the deepest point, use points returned by GJK and use cast direction as normal
		}
		else if (contact_normal_invalid)
		{
			// If we weren't able to calculate a contact normal, use the cast direction instead
			outContactNormal = inDirection;
		}

		return true;
	}
}
