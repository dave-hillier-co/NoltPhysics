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

	// Port: the state of the constructor without zeroing the GJK simplex arrays, which the source leaves uninitialised (every GJK entry point resets _numPoints before reading them). For a struct made with Unsafe.SkipInit.
	[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
	public void Init()
	{
		_gjk.Init();
#if JPH_ENABLE_ASSERTS
		_gjkTolerance = 0.0f;
#endif // JPH_ENABLE_ASSERTS
	}

	// Typedefs
	private const int MaxPoints = EPAConvexHullBuilder.MaxPoints;
	private const int MaxPointsToIncludeOriginInHull = 32;
	// static_assert(cMaxPointsToIncludeOriginInHull < cMaxPoints);


	/// <summary>
	/// The GJK algorithm, used to start the EPA algorithm
	/// </summary>
	private GJKClosestPoint _gjk = new();

#if JPH_ENABLE_ASSERTS
	/// <summary>
	/// Tolerance as passed to the GJK algorithm, used for asserting.
	/// </summary>
	private float _gjkTolerance = 0.0f;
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
		public EPAConvexHullBuilder.Points Y = EPAConvexHullBuilder.Points.Acquire();

		[System.Runtime.CompilerServices.InlineArray(MaxPoints)]
		public struct mP_Array
		{
			private Vec3 _element0;
		}
		public mP_Array P;

		[System.Runtime.CompilerServices.InlineArray(MaxPoints)]
		public struct mQ_Array
		{
			private Vec3 _element0;
		}
		public mQ_Array Q;

		/// <summary>
		/// Calculate and add new support point to the list of points
		/// </summary>
		public Vec3 Add<A, B>(ref A a, ref B b, Vec3 direction, out int index)
			where A : ISupport, allows ref struct
			where B : ISupport, allows ref struct
		{
			// Get support point of the minkowski sum A - B
			Vec3 p = a.GetSupport(direction);
			Vec3 q = b.GetSupport(-direction);
			Vec3 w = p - q;

			// Store new point
			index = (int)Y.Base.size();
			Y.Base.push_back(w);
			P[index] = p;
			Q[index] = q;

			return w;
		}
	}

	/// <summary>
	/// Return code for GetPenetrationDepthStepGJK
	/// </summary>
	public enum Status
	{
		/// <summary>
		/// Returned if the objects don't collide, in this case pointA/pointB are invalid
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
	/// </summary>
	/// <param name="aExcludingConvexRadius">Object A without convex radius.</param>
	/// <param name="bExcludingConvexRadius">Object B without convex radius.</param>
	/// <param name="convexRadiusA">Convex radius for A.</param>
	/// <param name="convexRadiusB">Convex radius for B.</param>
	/// <param name="v">Pass in previously returned value or (1, 0, 0). On return this value is changed to direction to move B out of collision along the shortest path (magnitude is meaningless).</param>
	/// <param name="tolerance">Minimal distance before A and B are considered colliding.</param>
	/// <param name="pointA">Position on A that has the least amount of penetration.</param>
	/// <param name="pointB">Position on B that has the least amount of penetration.
	/// Use |pointB - pointA| to get the distance of penetration.</param>
	public Status GetPenetrationDepthStepGJK<AE, BE>(ref AE aExcludingConvexRadius, float convexRadiusA, ref BE bExcludingConvexRadius, float convexRadiusB, float tolerance, ref Vec3 v, out Vec3 pointA, out Vec3 pointB)
		where AE : ISupport, allows ref struct
		where BE : ISupport, allows ref struct
	{
		pointA = default;
		pointB = default;

#if JPH_ENABLE_ASSERTS
		_gjkTolerance = tolerance;
#endif

		// Don't supply a zero v, we only want to get points on the hull of the Minkowsky sum and not internal points.
		//
		// Note that if the assert below triggers, it is very likely that you have a MeshShape that contains a degenerate triangle (e.g. a sliver).
		// Go up a couple of levels in the call stack to see if we're indeed testing a triangle and if it is degenerate.
		// If this is the case then fix the triangles you supply to the MeshShape.
		JPH.Assert(!v.IsNearZero());

		// Get closest points
		float combinedRadius = convexRadiusA + convexRadiusB;
		float combinedRadiusSq = combinedRadius * combinedRadius;
		float closestPointsDistSq = _gjk.GetClosestPoints(ref aExcludingConvexRadius, ref bExcludingConvexRadius, tolerance, combinedRadiusSq, ref v, out pointA, out pointB);
		if (closestPointsDistSq > combinedRadiusSq)
		{
			// No collision
			return Status.NotColliding;
		}
		if (closestPointsDistSq > 0.0f)
		{
			// Collision within convex radius, adjust points for convex radius
			float vLen = Sqrt(closestPointsDistSq); // GetClosestPoints function returns |v|^2 when return value < FLT_MAX
			pointA += v * (convexRadiusA / vLen);
			pointB -= v * (convexRadiusB / vLen);
			return Status.Colliding;
		}

		return Status.Indeterminate;
	}

	// Port: GetPenetrationDepthStepGJK for a ConvexShape.Support vs a triangle, calling the GJK GetClosestPoints specialised for them
	public Status GetPenetrationDepthStepGJK(ConvexShape.Support aExcludingConvexRadius, float convexRadiusA, ref TriangleConvexSupport bExcludingConvexRadius, float convexRadiusB, float tolerance, ref Vec3 v, out Vec3 pointA, out Vec3 pointB)
	{
		pointA = default;
		pointB = default;

#if JPH_ENABLE_ASSERTS
		_gjkTolerance = tolerance;
#endif

		// Don't supply a zero v, we only want to get points on the hull of the Minkowsky sum and not internal points.
		//
		// Note that if the assert below triggers, it is very likely that you have a MeshShape that contains a degenerate triangle (e.g. a sliver).
		// Go up a couple of levels in the call stack to see if we're indeed testing a triangle and if it is degenerate.
		// If this is the case then fix the triangles you supply to the MeshShape.
		JPH.Assert(!v.IsNearZero());

		// Get closest points
		float combinedRadius = convexRadiusA + convexRadiusB;
		float combinedRadiusSq = combinedRadius * combinedRadius;
		float closestPointsDistSq = _gjk.GetClosestPoints(aExcludingConvexRadius, ref bExcludingConvexRadius, tolerance, combinedRadiusSq, ref v, out pointA, out pointB);
		if (closestPointsDistSq > combinedRadiusSq)
		{
			// No collision
			return Status.NotColliding;
		}
		if (closestPointsDistSq > 0.0f)
		{
			// Collision within convex radius, adjust points for convex radius
			float vLen = Sqrt(closestPointsDistSq); // GetClosestPoints function returns |v|^2 when return value < FLT_MAX
			pointA += v * (convexRadiusA / vLen);
			pointB -= v * (convexRadiusB / vLen);
			return Status.Colliding;
		}

		return Status.Indeterminate;
	}

	/// <summary>
	/// Calculates penetration depth between two objects, second step (the EPA step)
	///
	/// </summary>
	/// <param name="aIncludingConvexRadius">Object A with convex radius</param>
	/// <param name="bIncludingConvexRadius">Object B with convex radius</param>
	/// <param name="tolerance">A factor that determines the accuracy of the result. If the change of the squared distance is less than tolerance * current_penetration_depth^2 the algorithm will terminate. Should be bigger or equal to FLT_EPSILON.</param>
	/// <param name="v">Direction to move B out of collision along the shortest path (magnitude is meaningless)</param>
	/// <param name="pointA">Position on A that has the least amount of penetration</param>
	/// <param name="pointB">Position on B that has the least amount of penetration
	/// Use |pointB - pointA| to get the distance of penetration</param>
	/// <returns>False if the objects don't collide, in this case pointA/pointB are invalid.
	/// True if the objects penetrate</returns>
	// Perf: locals are not zeroed on entry (the source leaves them uninitialised, supportPoints.P and Q are 4 KB); every local is written before it is read, and the method has no stackalloc
	[System.Runtime.CompilerServices.SkipLocalsInit]
	public bool GetPenetrationDepthStepEPA<AI, BI>(scoped ref AI aIncludingConvexRadius, scoped ref BI bIncludingConvexRadius, float tolerance, out Vec3 v, out Vec3 pointA, out Vec3 pointB)
		where AI : ISupport, allows ref struct
		where BI : ISupport, allows ref struct
	{
		v = default;
		pointA = default;
		pointB = default;

		// Check that the tolerance makes sense (smaller value than this will just result in needless iterations)
		JPH.Assert(tolerance >= FLT_EPSILON);

		// Fetch the simplex from GJK algorithm
		SupportPoints supportPoints = new();
		// Perf: returns supportPoints.Y to its thread slot on every exit, see EPAConvexHullBuilder.Points.Acquire
		using EPAConvexHullBuilder.ScopedRelease pointsRelease = new(null, supportPoints.Y);
		// StaticArray.AsSpan() only spans the used elements (size 0 here), while C++ writes into the raw storage, so receive into a full capacity buffer and push
		SupportPoints.mP_Array simplexY = default;
		_gjk.GetClosestPointsSimplex(simplexY, supportPoints.P, supportPoints.Q, out uint simplexSize);
		for (uint i = 0; i < simplexSize; ++i)
			supportPoints.Y.Base.push_back(simplexY[(int)i]);

		// Fill up the amount of support points to 4
		switch (supportPoints.Y.Base.size())
		{
		case 1:
			{
				// 1 vertex, which must be at the origin, which is useless for our purpose
#if JPH_ENABLE_ASSERTS
				JPH.Assert(supportPoints.Y.Base[0].IsNearZero(Square(_gjkTolerance)));
#endif
				supportPoints.Y.Base.pop_back();

				// Add support points in 4 directions to form a tetrahedron around the origin
				int idx1, idx2, idx3, idx4;
				supportPoints.Add(ref aIncludingConvexRadius, ref bIncludingConvexRadius, new Vec3(0, 1, 0), out idx1);
				supportPoints.Add(ref aIncludingConvexRadius, ref bIncludingConvexRadius, new Vec3(-1, -1, -1), out idx2);
				supportPoints.Add(ref aIncludingConvexRadius, ref bIncludingConvexRadius, new Vec3(1, -1, -1), out idx3);
				supportPoints.Add(ref aIncludingConvexRadius, ref bIncludingConvexRadius, new Vec3(0, -1, 1), out idx4);
				JPH.Assert(idx1 == 0);
				JPH.Assert(idx2 == 1);
				JPH.Assert(idx3 == 2);
				JPH.Assert(idx4 == 3);
				break;
			}

		case 2:
			{
				// Two vertices, create 3 extra by taking perpendicular axis and rotating it around in 120 degree increments
				Vec3 axis = (supportPoints.Y.Base[1] - supportPoints.Y.Base[0]).Normalized();
				Mat44 rotation = Mat44.Rotation(axis, DegreesToRadians(120.0f));
				Vec3 dir1 = axis.GetNormalizedPerpendicular();
				Vec3 dir2 = rotation * dir1;
				Vec3 dir3 = rotation * dir2;
				int idx1, idx2, idx3;
				supportPoints.Add(ref aIncludingConvexRadius, ref bIncludingConvexRadius, dir1, out idx1);
				supportPoints.Add(ref aIncludingConvexRadius, ref bIncludingConvexRadius, dir2, out idx2);
				supportPoints.Add(ref aIncludingConvexRadius, ref bIncludingConvexRadius, dir3, out idx3);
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
		JPH.Assert(supportPoints.Y.Base.size() >= 3);
		// Perf: per-thread instance returned on every exit, see EPAConvexHullBuilder.Acquire
		EPAConvexHullBuilder hull = EPAConvexHullBuilder.Acquire(supportPoints.Y);
		using EPAConvexHullBuilder.ScopedRelease hullRelease = new(hull, null);
		hull.Initialize(0, 1, 2);
		// The loop index has the unsigned size type of the points list, as the source's size_type is unsigned
		for (uint i = 3; i < supportPoints.Y.Base.size(); ++i)
		{
			float distSq;
			int t = hull.FindFacingTriangle(supportPoints.Y.Base[i], out distSq); // Port: triangles are block indices, -1 is the source's nullptr
			if (t != -1)
			{
				ref StaticArray<int, Storage_128<int>> newTriangles = ref hull._newTriangles; // Perf: see EPAConvexHullBuilder._newTriangles
				newTriangles.clear();
				if (!hull.AddPoint(t, (int)i, FLT_MAX, ref newTriangles))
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
			int tIdx = hull.PeekClosestTriangleInQueue();
			ref EPAConvexHullBuilder.Triangle t = ref hull.GetTriangle(tIdx);

			// Don't process removed triangles, just free them (because they're in a heap we don't remove them earlier since we would have to rebuild the sorted heap)
			if (t.Removed)
			{
				hull.PopClosestTriangleFromQueue();

				// If we run out of triangles, we couldn't include the origin in the hull so there must be very little penetration and we report no collision.
				if (!hull.HasNextTriangle())
					return false;

				hull.FreeTriangle(tIdx);
				continue;
			}

			// If the closest to the triangle is zero or positive, the origin is in the hull and we can proceed to the main algorithm
			if (t.ClosestLenSq >= 0.0f)
				break;


			// Remove the triangle from the queue before we start adding new ones (which may result in a new closest triangle at the front of the queue)
			hull.PopClosestTriangleFromQueue();

			// Add a support point to get the origin inside the hull
			int newIndex;
			Vec3 w = supportPoints.Add(ref aIncludingConvexRadius, ref bIncludingConvexRadius, t.Normal, out newIndex);


			// Add the point to the hull, if we fail we terminate and report no collision
			ref StaticArray<int, Storage_128<int>> newTriangles = ref hull._newTriangles; // Perf: see EPAConvexHullBuilder._newTriangles
			newTriangles.clear();
			if (!t.IsFacing(w) || !hull.AddPoint(tIdx, newIndex, FLT_MAX, ref newTriangles))
				return false;

			// The triangle is facing the support point "w" and can now be safely removed
			JPH.Assert(t.Removed);
			hull.FreeTriangle(tIdx);

			// If we run out of triangles or points, we couldn't include the origin in the hull so there must be very little penetration and we report no collision.
			if (!hull.HasNextTriangle() || (int)supportPoints.Y.Base.size() >= MaxPointsToIncludeOriginInHull)
				return false;
		}


		// Current closest distance to origin
		float closestDistSq = FLT_MAX;

		// Remember last good triangle
		int last = -1; // Port: block index of the triangle, -1 is the source's nullptr

		// If we want to flip the penetration depth
		bool flipVSign = false;

		// Loop until closest point found
		do
		{
			// Get closest triangle to the origin
			int tIdx = hull.PopClosestTriangleFromQueue();
			ref EPAConvexHullBuilder.Triangle t = ref hull.GetTriangle(tIdx);

			// Don't process removed triangles, just free them (because they're in a heap we don't remove them earlier since we would have to rebuild the sorted heap)
			if (t.Removed)
			{
				hull.FreeTriangle(tIdx);
				continue;
			}

			// Check if next triangle is further away than closest point, we've found the closest point
			if (t.ClosestLenSq >= closestDistSq)
				break;

			// Replace last good with this triangle
			if (last != -1)
				hull.FreeTriangle(last);
			last = tIdx;

			// Add support point in direction of normal of the plane
			// Note that the article uses the closest point between the origin and plane, but this always has the exact same direction as the normal (if the origin is behind the plane)
			// and this way we do less calculations and lose less precision
			int newIndex;
			Vec3 w = supportPoints.Add(ref aIncludingConvexRadius, ref bIncludingConvexRadius, t.Normal, out newIndex);

			// Project w onto the triangle normal
			float dot = t.Normal.Dot(w);

			// Check if we just found a separating axis. This can happen if the shape shrunk by convex radius and then expanded by
			// convex radius is bigger then the original shape due to inaccuracies in the shrinking process.
			if (dot < 0.0f)
				return false;

			// Get the distance squared (along normal) to the support point
			float distSq = Square(dot) / t.Normal.LengthSq();


			// If the error became small enough, we've converged
			if (distSq - t.ClosestLenSq < t.ClosestLenSq * tolerance)
			{
				break;
			}

			// Keep track of the minimum distance
			closestDistSq = (distSq < closestDistSq ? distSq : closestDistSq);

			// If the triangle thinks this point is not front facing, we've reached numerical precision and we're done
			if (!t.IsFacing(w))
			{
				break;
			}

			// Add point to hull
			ref StaticArray<int, Storage_128<int>> newTriangles = ref hull._newTriangles; // Perf: see EPAConvexHullBuilder._newTriangles
			newTriangles.clear();
			if (!hull.AddPoint(tIdx, newIndex, closestDistSq, ref newTriangles))
			{
				break;
			}

			// If the hull is starting to form defects then we're reaching numerical precision and we have to stop
			bool hasDefect = false;
			foreach (int nt in newTriangles.AsSpan())
				if (hull.GetTriangle(nt).IsFacingOrigin())
				{
					hasDefect = true;
					break;
				}
			if (hasDefect)
			{
				// When the hull has defects it is possible that the origin has been classified on the wrong side of the triangle
				// so we do an additional check to see if the penetration in the -triangle normal direction is smaller than
				// the penetration in the triangle normal direction. If so we must flip the sign of the penetration depth.
				Vec3 w2 = aIncludingConvexRadius.GetSupport(-t.Normal) - bIncludingConvexRadius.GetSupport(t.Normal);
				float dot2 = -t.Normal.Dot(w2);
				if (dot2 < dot)
					flipVSign = true;
				break;
			}
		}
		while (hull.HasNextTriangle() && (int)supportPoints.Y.Base.size() < MaxPoints);

		// Determine closest points, if last == null it means the hull was a plane so there's no penetration
		if (last == -1)
			return false;
		ref EPAConvexHullBuilder.Triangle lastTriangle = ref hull.GetTriangle(last);


		// Calculate penetration by getting the vector from the origin to the closest point on the triangle:
		// distance = (centroid - origin) . normal / |normal|, closest = origin + distance * normal / |normal|
		v = (lastTriangle.Centroid.Dot(lastTriangle.Normal) / lastTriangle.Normal.LengthSq()) * lastTriangle.Normal;

		// If penetration is near zero, treat this as a non collision since we cannot find a good normal
		if (v.IsNearZero())
			return false;

		// Check if we have to flip the sign of the penetration depth
		if (flipVSign)
			v = -v;

		// Use the barycentric coordinates for the closest point to the origin to find the contact points on A and B
		Vec3 p0 = supportPoints.P[lastTriangle.mEdge[0].StartIdx];
		Vec3 p1 = supportPoints.P[lastTriangle.mEdge[1].StartIdx];
		Vec3 p2 = supportPoints.P[lastTriangle.mEdge[2].StartIdx];

		Vec3 q0 = supportPoints.Q[lastTriangle.mEdge[0].StartIdx];
		Vec3 q1 = supportPoints.Q[lastTriangle.mEdge[1].StartIdx];
		Vec3 q2 = supportPoints.Q[lastTriangle.mEdge[2].StartIdx];

		if (lastTriangle.LambdaRelativeTo0)
		{
			// y0 was the reference vertex
			pointA = p0 + lastTriangle.Lambda[0] * (p1 - p0) + lastTriangle.Lambda[1] * (p2 - p0);
			pointB = q0 + lastTriangle.Lambda[0] * (q1 - q0) + lastTriangle.Lambda[1] * (q2 - q0);
		}
		else
		{
			// y1 was the reference vertex
			pointA = p1 + lastTriangle.Lambda[0] * (p0 - p1) + lastTriangle.Lambda[1] * (p2 - p1);
			pointB = q1 + lastTriangle.Lambda[0] * (q0 - q1) + lastTriangle.Lambda[1] * (q2 - q1);
		}

		return true;
	}

	/// <summary>
	/// This function combines the GJK and EPA steps and is provided as a convenience function.
	/// Note: less performant since you're providing all support functions in one go
	/// Note 2: You need to initialize v, see documentation at GetPenetrationDepthStepGJK!
	/// </summary>
	public bool GetPenetrationDepth<AE, AI, BE, BI>(ref AE aExcludingConvexRadius, ref AI aIncludingConvexRadius, float convexRadiusA, ref BE bExcludingConvexRadius, ref BI bIncludingConvexRadius, float convexRadiusB, float collisionToleranceSq, float penetrationTolerance, ref Vec3 v, out Vec3 pointA, out Vec3 pointB)
		where AE : ISupport, allows ref struct
		where AI : ISupport, allows ref struct
		where BE : ISupport, allows ref struct
		where BI : ISupport, allows ref struct
	{
		pointA = default;
		pointB = default;

		// Check result of collision detection
		switch (GetPenetrationDepthStepGJK(ref aExcludingConvexRadius, convexRadiusA, ref bExcludingConvexRadius, convexRadiusB, collisionToleranceSq, ref v, out pointA, out pointB))
		{
		case EPAPenetrationDepth.Status.Colliding:
			return true;

		case EPAPenetrationDepth.Status.NotColliding:
			return false;

		case EPAPenetrationDepth.Status.Indeterminate:
			return GetPenetrationDepthStepEPA(ref aIncludingConvexRadius, ref bIncludingConvexRadius, penetrationTolerance, out v, out pointA, out pointB);
		}

		JPH.Assert(false);
		return false;
	}

	/// <summary>
	/// Test if a cast shape a moving from start to lambda * start.GetTranslation() + direction where lambda e [0, lambda&gt; intersects b
	///
	/// </summary>
	/// <param name="start">Start position and orientation of the convex object</param>
	/// <param name="direction">Direction of the sweep (lambda * direction determines length)</param>
	/// <param name="collisionTolerance">The minimal distance between A and B before they are considered colliding</param>
	/// <param name="penetrationTolerance">A factor that determines the accuracy of the result. If the change of the squared distance is less than tolerance * current_penetration_depth^2 the algorithm will terminate. Should be bigger or equal to FLT_EPSILON.</param>
	/// <param name="a">The convex object A, must support the GetSupport(Vec3) function.</param>
	/// <param name="b">The convex object B, must support the GetSupport(Vec3) function.</param>
	/// <param name="convexRadiusA">The convex radius of A, this will be added on all sides to pad A.</param>
	/// <param name="convexRadiusB">The convex radius of B, this will be added on all sides to pad B.</param>
	/// <param name="returnDeepestPoint">If the shapes are initially intersecting this determines if the EPA algorithm will run to find the deepest point</param>
	/// <param name="lambda">The max fraction along the sweep, on output updated with the actual collision fraction.</param>
	/// <param name="pointA">is the contact point on A</param>
	/// <param name="pointB">is the contact point on B</param>
	/// <param name="contactNormal">is either the contact normal when the objects are touching or the penetration axis when the objects are penetrating at the start of the sweep (pointing from A to B, length will not be 1)</param>
	/// <returns>true if the a hit was found, in which case lambda, pointA, pointB and contactNormal are updated.</returns>
	public bool CastShape<A, B>(Mat44 start, Vec3 direction, float collisionTolerance, float penetrationTolerance, ref A a, ref B b, float convexRadiusA, float convexRadiusB, bool returnDeepestPoint, ref float lambda, ref Vec3 pointA, ref Vec3 pointB, ref Vec3 contactNormal)
		where A : ISupport, allows ref struct
		where B : ISupport, allows ref struct
	{
#if JPH_ENABLE_ASSERTS
		_gjkTolerance = collisionTolerance;
#endif

		// First determine if there's a collision at all
		// GJK takes its outputs as out parameters (reset on entry), C++ leaves the caller's values untouched on a miss, so receive in locals and copy on a hit
		if (!_gjk.CastShape(start, direction, collisionTolerance, ref a, ref b, convexRadiusA, convexRadiusB, ref lambda, out Vec3 gjkPointA, out Vec3 gjkPointB, out Vec3 gjkNormal))
			return false;
		pointA = gjkPointA;
		pointB = gjkPointB;
		contactNormal = gjkNormal;

		// When our contact normal is too small, we don't have an accurate result
		bool contactNormalInvalid = contactNormal.IsNearZero(Square(collisionTolerance));

		if (returnDeepestPoint
			&& lambda == 0.0f // Only when lambda = 0 we can have the bodies overlap
			&& (convexRadiusA + convexRadiusB == 0.0f // When no convex radius was provided we can never trust contact points at lambda = 0
				|| contactNormalInvalid))
		{
			// If we're initially intersecting, we need to run the EPA algorithm in order to find the deepest contact point
			scoped AddConvexRadius<A> addConvexA = new AddConvexRadius<A>(a, convexRadiusA);
			scoped AddConvexRadius<B> addConvexB = new AddConvexRadius<B>(b, convexRadiusB);
			scoped TransformedConvexObject<AddConvexRadius<A>> transformedA = new TransformedConvexObject<AddConvexRadius<A>>(start, addConvexA);
			if (GetPenetrationDepthStepEPA(ref transformedA, ref addConvexB, penetrationTolerance, out Vec3 epaV, out Vec3 epaPointA, out Vec3 epaPointB))
			{
				contactNormal = epaV;
				pointA = epaPointA;
				pointB = epaPointB;
			}
			else
				contactNormal = direction; // Failed to get the deepest point, use points returned by GJK and use cast direction as normal
		}
		else if (contactNormalInvalid)
		{
			// If we weren't able to calculate a contact normal, use the cast direction instead
			contactNormal = direction;
		}

		return true;
	}

	// Port: CastShape for a ConvexShape.Support vs a triangle, calling the GJK CastShape specialised for them (see GJKClosestPoint.CastShape for a triangle)
	public bool CastShape(Mat44 start, Vec3 direction, float collisionTolerance, float penetrationTolerance, ConvexShape.Support a, ref TriangleConvexSupport b, float convexRadiusA, float convexRadiusB, bool returnDeepestPoint, ref float lambda, ref Vec3 pointA, ref Vec3 pointB, ref Vec3 contactNormal)
	{
#if JPH_ENABLE_ASSERTS
		_gjkTolerance = collisionTolerance;
#endif

		// First determine if there's a collision at all
		// GJK takes its outputs as out parameters (reset on entry), C++ leaves the caller's values untouched on a miss, so receive in locals and copy on a hit
		if (!_gjk.CastShape(start, direction, collisionTolerance, a, ref b, convexRadiusA, convexRadiusB, ref lambda, out Vec3 gjkPointA, out Vec3 gjkPointB, out Vec3 gjkNormal))
			return false;
		pointA = gjkPointA;
		pointB = gjkPointB;
		contactNormal = gjkNormal;

		// When our contact normal is too small, we don't have an accurate result
		bool contactNormalInvalid = contactNormal.IsNearZero(Square(collisionTolerance));

		if (returnDeepestPoint
			&& lambda == 0.0f // Only when lambda = 0 we can have the bodies overlap
			&& (convexRadiusA + convexRadiusB == 0.0f // When no convex radius was provided we can never trust contact points at lambda = 0
				|| contactNormalInvalid))
		{
			// If we're initially intersecting, we need to run the EPA algorithm in order to find the deepest contact point
			scoped AddConvexRadius<ConvexShape.Support> addConvexA = new AddConvexRadius<ConvexShape.Support>(a, convexRadiusA);
			scoped AddConvexRadius<TriangleConvexSupport> addConvexB = new AddConvexRadius<TriangleConvexSupport>(b, convexRadiusB);
			scoped TransformedConvexObject<AddConvexRadius<ConvexShape.Support>> transformedA = new TransformedConvexObject<AddConvexRadius<ConvexShape.Support>>(start, addConvexA);
			if (GetPenetrationDepthStepEPA(ref transformedA, ref addConvexB, penetrationTolerance, out Vec3 epaV, out Vec3 epaPointA, out Vec3 epaPointB))
			{
				contactNormal = epaV;
				pointA = epaPointA;
				pointB = epaPointB;
			}
			else
				contactNormal = direction; // Failed to get the deepest point, use points returned by GJK and use cast direction as normal
		}
		else if (contactNormalInvalid)
		{
			// If we weren't able to calculate a contact normal, use the cast direction instead
			contactNormal = direction;
		}

		return true;
	}
}
