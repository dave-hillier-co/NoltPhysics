// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

//#define JPH_GJK_DEBUG

/// <summary>
/// Convex vs convex collision detection
/// Based on: A Fast and Robust GJK Implementation for Collision Detection of Convex Objects - Gino van den Bergen
/// </summary>
// Perf: a struct kind. The source only ever holds it by value (a local per test, a member of EPAPenetrationDepth), and as a
// class it was a heap object per triangle tested in mesh collision. Copies are struct assignment.
public struct GJKClosestPoint
{
	public GJKClosestPoint()
	{
	}

	// Port: the state of the constructor without zeroing the simplex arrays, which the source leaves uninitialised. For a struct made with Unsafe.SkipInit.
	[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
	public void Init() => _numPoints = 0;

	/// <summary>
	/// Get new closest point to origin given simplex _y of _numPoints points
	///
	/// If LastPointPartOfClosestFeature is true then the last point added will be assumed to be part of the closest feature and the function will do less work.
	///
	/// </summary>
	/// <param name="prevVLenSq">Length of |v|^2 from the previous iteration, used as a maximum value when selecting a new closest point.</param>
	/// <param name="v">Closest point</param>
	/// <param name="vLenSq">|v|^2</param>
	/// <param name="set">Set of points that form the new simplex closest to the origin (bit 1 = _y[0], bit 2 = _y[1], ...)</param>
	/// <returns>True if new closest point was found.
	/// False if the function failed, in this case the output variables are not modified</returns>
	// Port: GetClosest is inlined into GetClosestPoints, CastRay and CastShape as the source's in-class definition is; Intersects
	// calls a non-inlined copy so its code does not grow
	[MethodImpl(MethodImplOptions.NoInlining)]
	private bool GetClosest(float prevVLenSq, ref Vec3 v, ref float vLenSq, ref uint set, bool LastPointPartOfClosestFeature) => GetClosestInline(prevVLenSq, ref v, ref vLenSq, ref set, LastPointPartOfClosestFeature);

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private readonly bool GetClosestInline(float prevVLenSq, ref Vec3 outV, ref float vLenSq, ref uint outSet, bool LastPointPartOfClosestFeature)
	{

		uint set;
		Vec3 v;

		switch (_numPoints)
		{
		case 1:
			// Single point
			set = 0b0001;
			v = _y[0];
			break;

		case 2:
			// Line segment
			v = ClosestPoint.GetClosestPointOnLine(_y[0], _y[1], out set);
			break;

		case 3:
			// Triangle
			v = ClosestPoint.GetClosestPointOnTriangle(_y[0], _y[1], _y[2], out set, LastPointPartOfClosestFeature);
			break;

		case 4:
			// Tetrahedron
			v = ClosestPoint.GetClosestPointOnTetrahedron(_y[0], _y[1], _y[2], _y[3], out set, LastPointPartOfClosestFeature);
			break;

		default:
			JPH.Assert(false);
			return false;
		}


		float v_len_sq = v.LengthSq();
		if (v_len_sq < prevVLenSq) // Note, comparison order important: If v_len_sq is NaN then this expression will be false so we will return false
		{
			// Return closest point
			outV = v;
			vLenSq = v_len_sq;
			outSet = set;
			return true;
		}

		// No better match found
		return false;
	}

	// Port: GetClosestInline with the line and triangle closest point functions inlined too, for CastShape vs a triangle
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private readonly bool GetClosestForCast(float prevVLenSq, ref Vec3 outV, ref float vLenSq, ref uint outSet, bool LastPointPartOfClosestFeature)
	{

		uint set;
		Vec3 v;

		switch (_numPoints)
		{
		case 1:
			// Single point
			set = 0b0001;
			v = _y[0];
			break;

		case 2:
			// Line segment
			v = ClosestPoint.GetClosestPointOnLineInline(_y[0], _y[1], out set);
			break;

		case 3:
			// Triangle
			v = ClosestPoint.GetClosestPointOnTriangleInline(_y[0], _y[1], _y[2], out set, LastPointPartOfClosestFeature);
			break;

		case 4:
			// Tetrahedron
			v = ClosestPoint.GetClosestPointOnTetrahedron(_y[0], _y[1], _y[2], _y[3], out set, LastPointPartOfClosestFeature);
			break;

		default:
			JPH.Assert(false);
			return false;
		}


		float v_len_sq = v.LengthSq();
		if (v_len_sq < prevVLenSq) // Note, comparison order important: If v_len_sq is NaN then this expression will be false so we will return false
		{
			// Return closest point
			outV = v;
			vLenSq = v_len_sq;
			outSet = set;
			return true;
		}

		// No better match found
		return false;
	}

	// Port: element access without the bounds check of the inline array (the index is always below _numPoints <= 4, which the
	// source does not check either); the assert keeps the check in the asserting builds
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private static ref Vec3 At(ref Vec3_Array4 array, int index)
	{
		JPH.Assert((uint)index < 4);
		return ref Unsafe.Add(ref Unsafe.As<Vec3_Array4, Vec3>(ref array), index);
	}

	// Get max(|Y_0|^2 .. |Y_n|^2)
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private float GetMaxYLengthSq()
	{
		// Port: the point count is read once and each length computed once (same values as evaluating them in the condition and the result)
		int numPoints = _numPoints;
		float yLenSq = _y[0].LengthSq();
		for (int i = 1; i < numPoints; ++i)
		{
			float lenSq = At(ref _y, i).LengthSq();
			yLenSq = (yLenSq < lenSq ? lenSq : yLenSq);
		}
		return yLenSq;
	}

	// Remove points that are not in the set, only updates _y
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private void UpdatePointSetY(uint set)
	{
		int numPoints = 0;
		int oldNumPoints = _numPoints;
		for (int i = 0; i < oldNumPoints; ++i)
			if ((set & (uint)(1 << i)) != 0)
			{
				At(ref _y, numPoints) = At(ref _y, i);
				++numPoints;
			}
		_numPoints = numPoints;
	}

	// Remove points that are not in the set, only updates _p
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private void UpdatePointSetP(uint set)
	{
		int numPoints = 0;
		int oldNumPoints = _numPoints;
		for (int i = 0; i < oldNumPoints; ++i)
			if ((set & (uint)(1 << i)) != 0)
			{
				At(ref _p, numPoints) = At(ref _p, i);
				++numPoints;
			}
		_numPoints = numPoints;
	}

	// Remove points that are not in the set, only updates _p and _q
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private void UpdatePointSetPQ(uint set)
	{
		int numPoints = 0;
		int oldNumPoints = _numPoints;
		for (int i = 0; i < oldNumPoints; ++i)
			if ((set & (uint)(1 << i)) != 0)
			{
				At(ref _p, numPoints) = At(ref _p, i);
				At(ref _q, numPoints) = At(ref _q, i);
				++numPoints;
			}
		_numPoints = numPoints;
	}

	// Remove points that are not in the set, updates _y, _p and _q
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private void UpdatePointSetYPQ(uint set)
	{
		int numPoints = 0;
		int oldNumPoints = _numPoints;
		for (int i = 0; i < oldNumPoints; ++i)
			if ((set & (uint)(1 << i)) != 0)
			{
				At(ref _y, numPoints) = At(ref _y, i);
				At(ref _p, numPoints) = At(ref _p, i);
				At(ref _q, numPoints) = At(ref _q, i);
				++numPoints;
			}
		_numPoints = numPoints;
	}

	// Calculate closest points on A and B
	private readonly void CalculatePointAAndB(out Vec3 pointA, out Vec3 pointB)
	{
		pointA = default;
		pointB = default;

		switch (_numPoints)
		{
		case 1:
			pointA = _p[0];
			pointB = _q[0];
			break;

		case 2:
			{
				float u, v;
				ClosestPoint.GetBaryCentricCoordinates(_y[0], _y[1], out u, out v);
				pointA = u * _p[0] + v * _p[1];
				pointB = u * _q[0] + v * _q[1];
			}
			break;

		case 3:
			{
				float u, v, w;
				ClosestPoint.GetBaryCentricCoordinates(_y[0], _y[1], _y[2], out u, out v, out w);
				pointA = u * _p[0] + v * _p[1] + w * _p[2];
				pointB = u * _q[0] + v * _q[1] + w * _q[2];
			}
			break;

		case 4:
#if DEBUG
			pointA = Vec3.Replicate(BitConverter.UInt32BitsToSingle(0xcdcdcdcd));
			pointB = Vec3.Replicate(BitConverter.UInt32BitsToSingle(0xcdcdcdcd));
			// memset(&outPointA, 0xcd, sizeof(outPointA));
			// memset(&outPointB, 0xcd, sizeof(outPointB));
#endif
			break;
		}
	}

	/// <summary>
	/// Test if a and b intersect
	///
	/// </summary>
	/// <param name="a">The convex object A, must support the GetSupport(Vec3) function.</param>
	/// <param name="b">The convex object B, must support the GetSupport(Vec3) function.</param>
	/// <param name="tolerance">Minimal distance between objects when the objects are considered to be colliding</param>
	/// <param name="v">is used as initial separating axis (provide a zero vector if you don't know yet)</param>
	/// <returns>True if they intersect (in which case v = (0, 0, 0)).
	/// False if they don't intersect in which case v is a separating axis in the direction from A to B (magnitude is meaningless)</returns>
	public bool Intersects<A, B>(ref A a, ref B b, float tolerance, ref Vec3 v)
		where A : ISupport, allows ref struct
		where B : ISupport, allows ref struct
	{
		float toleranceSq = Square(tolerance);

		// Reset state
		_numPoints = 0;


		// Previous length^2 of v
		float prevVLenSq = FLT_MAX;

		for (;;)
		{

			// Get support points for shape A and B in the direction of v
			Vec3 p = a.GetSupport(v);
			Vec3 q = b.GetSupport(-v);

			// Get support point of the minkowski sum A - B of v
			Vec3 w = p - q;

			// If the support point sA-B(v) is in the opposite direction as v, then we have found a separating axis and there is no intersection
			if (v.Dot(w) < 0.0f)
			{
				// Separating axis found
				return false;
			}

			// Store the point for later use
			At(ref _y, _numPoints) = w;
			++_numPoints;


			// Determine the new closest point
			float vLenSq = 0.0f;			// Length^2 of v
			uint set = 0;				// Set of points that form the new simplex
			if (!GetClosest(prevVLenSq, ref v, ref vLenSq, ref set, true))
				return false;

			// If there are 4 points, the origin is inside the tetrahedron and we're done
			if (set == 0xf)
			{
				v = Vec3.Zero();
				return true;
			}

			// If v is very close to zero, we consider this a collision
			if (vLenSq <= toleranceSq)
			{
				v = Vec3.Zero();
				return true;
			}

			// If v is very small compared to the length of y, we also consider this a collision
			if (vLenSq <= FLT_EPSILON * GetMaxYLengthSq())
			{
				v = Vec3.Zero();
				return true;
			}

			// The next separation axis to test is the negative of the closest point of the Minkowski sum to the origin
			// Note: This must be done before terminating as converged since the separating axis is -v
			v = -v;

			// If the squared length of v is not changing enough, we've converged and there is no collision
			JPH.Assert(prevVLenSq >= vLenSq);
			if (prevVLenSq - vLenSq <= FLT_EPSILON * prevVLenSq)
			{
				// v is a separating axis
				return false;
			}
			prevVLenSq = vLenSq;

			// Update the points of the simplex
			UpdatePointSetY(set);
		}
	}

	/// <summary>
	/// Get closest points between a and b
	///
	///
	/// </summary>
	/// <param name="a">The convex object A, must support the GetSupport(Vec3) function.</param>
	/// <param name="b">The convex object B, must support the GetSupport(Vec3) function.</param>
	/// <param name="tolerance">The minimal distance between A and B before the objects are considered colliding and processing is terminated.</param>
	/// <param name="maxDistSq">The maximum squared distance between A and B before the objects are considered infinitely far away and processing is terminated.</param>
	/// <param name="v">Initial guess for the separating axis. Start with any non-zero vector if you don't know.
	/// If return value is 0, v = (0, 0, 0).
	/// If the return value is bigger than 0 but smaller than FLT_MAX, v will be the separating axis in the direction from A to B and its length the squared distance between A and B.
	/// If the return value is FLT_MAX, v will be the separating axis in the direction from A to B and the magnitude of the vector is meaningless.</param>
	/// <param name="pointA">, pointB
	/// If the return value is 0 the points are invalid.
	/// If the return value is bigger than 0 but smaller than FLT_MAX these will contain the closest point on A and B.
	/// If the return value is FLT_MAX the points are invalid.</param>
	/// <returns>The squared distance between A and B or FLT_MAX when they are further away than maxDistSq.</returns>
	public float GetClosestPoints<A, B>(ref A a, ref B b, float tolerance, float maxDistSq, ref Vec3 v, out Vec3 pointA, out Vec3 pointB)
		where A : ISupport, allows ref struct
		where B : ISupport, allows ref struct
	{
		pointA = default;
		pointB = default;

		float toleranceSq = Square(tolerance);

		// Reset state
		_numPoints = 0;


		// Length^2 of v
		float vLenSq = v.LengthSq();

		// Previous length^2 of v
		float prevVLenSq = FLT_MAX;

		for (;;)
		{

			// Get support points for shape A and B in the direction of v
			Vec3 p = a.GetSupport(v);
			Vec3 q = b.GetSupport(-v);

			// Get support point of the minkowski sum A - B of v
			Vec3 w = p - q;

			float dot = v.Dot(w);


			// Test if we have a separation of more than maxDistSq, in which case we terminate early
			if (dot < 0.0f && dot * dot > vLenSq * maxDistSq)
			{
#if DEBUG
				pointA = Vec3.Replicate(BitConverter.UInt32BitsToSingle(0xcdcdcdcd));
				pointB = Vec3.Replicate(BitConverter.UInt32BitsToSingle(0xcdcdcdcd));
				// memset(&outPointA, 0xcd, sizeof(outPointA));
				// memset(&outPointB, 0xcd, sizeof(outPointB));
#endif
				return FLT_MAX;
			}

			// Store the point for later use
			At(ref _y, _numPoints) = w;
			At(ref _p, _numPoints) = p;
			At(ref _q, _numPoints) = q;
			++_numPoints;


			uint set = 0;
			if (!GetClosestInline(prevVLenSq, ref v, ref vLenSq, ref set, true))
			{
				--_numPoints; // Undo add last point
				break;
			}

			// If there are 4 points, the origin is inside the tetrahedron and we're done
			if (set == 0xf)
			{
				v = Vec3.Zero();
				vLenSq = 0.0f;
				break;
			}

			// Update the points of the simplex
			UpdatePointSetYPQ(set);

			// If v is very close to zero, we consider this a collision
			if (vLenSq <= toleranceSq)
			{
				v = Vec3.Zero();
				vLenSq = 0.0f;
				break;
			}

			// If v is very small compared to the length of y, we also consider this a collision
			if (vLenSq <= FLT_EPSILON * GetMaxYLengthSq())
			{
				v = Vec3.Zero();
				vLenSq = 0.0f;
				break;
			}

			// The next separation axis to test is the negative of the closest point of the Minkowski sum to the origin
			// Note: This must be done before terminating as converged since the separating axis is -v
			v = -v;

			// If the squared length of v is not changing enough, we've converged and there is no collision
			JPH.Assert(prevVLenSq >= vLenSq);
			if (prevVLenSq - vLenSq <= FLT_EPSILON * prevVLenSq)
			{
				// v is a separating axis
				break;
			}
			prevVLenSq = vLenSq;
		}

		// Get the closest points
		CalculatePointAAndB(out pointA, out pointB);


		JPH.Assert(v.LengthSq() == vLenSq);
		return vLenSq;
	}

	// Port: GetClosestPoints specialised for a ConvexShape.Support vs a triangle (CollideConvexVsTriangles.Collide, the per triangle collide of a mesh
	// or height field), with GetClosest and the line and triangle closest point functions inlined, so that the loop compiles to one function as the
	// source's template instantiation does. Same arithmetic in the same order as the generic GetClosestPoints above.
	public float GetClosestPoints(ConvexShape.Support a, ref TriangleConvexSupport b, float tolerance, float maxDistSq, ref Vec3 v, out Vec3 pointA, out Vec3 pointB)
	{
		// Port: one instantiation of the loop for the capsule without convex radius (the character of CharacterVirtual), whose support is then inlined, and one for any other support (virtual call)
		if (a is CapsuleShape.CapsuleNoConvex capsule)
			return GetClosestPointsTriangle(new CapsuleShape.CapsuleNoConvexSupport(capsule.HalfHeightOfCylinder), ref b, tolerance, maxDistSq, ref v, out pointA, out pointB);
		return GetClosestPointsTriangle(new ConvexShape.SupportRef(a), ref b, tolerance, maxDistSq, ref v, out pointA, out pointB);
	}

	[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.NoInlining)]
	[System.Runtime.CompilerServices.SkipLocalsInit]
	private float GetClosestPointsTriangle<A>(A a, ref TriangleConvexSupport b, float tolerance, float maxDistSq, ref Vec3 v, out Vec3 pointA, out Vec3 pointB)
		where A : struct, ISupport
	{
		pointA = default;
		pointB = default;

		float toleranceSq = Square(tolerance);

		// Reset state
		_numPoints = 0;


		// Length^2 of v
		float vLenSq = v.LengthSq();

		// Previous length^2 of v
		float prevVLenSq = FLT_MAX;

		for (;;)
		{

			// Get support points for shape A and B in the direction of v
			Vec3 p = a.GetSupport(v);
			Vec3 q = b.GetSupport(-v);

			// Get support point of the minkowski sum A - B of v
			Vec3 w = p - q;

			float dot = v.Dot(w);


			// Test if we have a separation of more than maxDistSq, in which case we terminate early
			if (dot < 0.0f && dot * dot > vLenSq * maxDistSq)
			{
#if DEBUG
				pointA = Vec3.Replicate(BitConverter.UInt32BitsToSingle(0xcdcdcdcd));
				pointB = Vec3.Replicate(BitConverter.UInt32BitsToSingle(0xcdcdcdcd));
				// memset(&outPointA, 0xcd, sizeof(outPointA));
				// memset(&outPointB, 0xcd, sizeof(outPointB));
#endif
				return FLT_MAX;
			}

			// Store the point for later use
			At(ref _y, _numPoints) = w;
			At(ref _p, _numPoints) = p;
			At(ref _q, _numPoints) = q;
			++_numPoints;


			uint set = 0;
			if (!GetClosestForCast(prevVLenSq, ref v, ref vLenSq, ref set, true))
			{
				--_numPoints; // Undo add last point
				break;
			}

			// If there are 4 points, the origin is inside the tetrahedron and we're done
			if (set == 0xf)
			{
				v = Vec3.Zero();
				vLenSq = 0.0f;
				break;
			}

			// Update the points of the simplex
			UpdatePointSetYPQ(set);

			// If v is very close to zero, we consider this a collision
			if (vLenSq <= toleranceSq)
			{
				v = Vec3.Zero();
				vLenSq = 0.0f;
				break;
			}

			// If v is very small compared to the length of y, we also consider this a collision
			if (vLenSq <= FLT_EPSILON * GetMaxYLengthSq())
			{
				v = Vec3.Zero();
				vLenSq = 0.0f;
				break;
			}

			// The next separation axis to test is the negative of the closest point of the Minkowski sum to the origin
			// Note: This must be done before terminating as converged since the separating axis is -v
			v = -v;

			// If the squared length of v is not changing enough, we've converged and there is no collision
			JPH.Assert(prevVLenSq >= vLenSq);
			if (prevVLenSq - vLenSq <= FLT_EPSILON * prevVLenSq)
			{
				// v is a separating axis
				break;
			}
			prevVLenSq = vLenSq;
		}

		// Get the closest points
		CalculatePointAAndB(out pointA, out pointB);


		JPH.Assert(v.LengthSq() == vLenSq);
		return vLenSq;
	}

	/// <summary>
	/// Get the resulting simplex after the GetClosestPoints algorithm finishes.
	/// If it returned a squared distance of 0, the origin will be contained in the simplex.
	/// </summary>
	public readonly void GetClosestPointsSimplex(Span<Vec3> y, Span<Vec3> p, Span<Vec3> q, out uint numPoints)
	{
		uint size = (uint)(Unsafe.SizeOf<Vec3>() * _numPoints);
		((ReadOnlySpan<Vec3>)_y).Slice(0, _numPoints).CopyTo(y);
		((ReadOnlySpan<Vec3>)_p).Slice(0, _numPoints).CopyTo(p);
		((ReadOnlySpan<Vec3>)_q).Slice(0, _numPoints).CopyTo(q);
		numPoints = (uint)_numPoints;
	}

	/// <summary>
	/// Test if a ray rayOrigin + lambda * rayDirection for lambda e [0, ioLambda&gt; intersects a
	///
	/// Code based upon: Ray Casting against General Convex Objects with Application to Continuous Collision Detection - Gino van den Bergen
	///
	///
	/// </summary>
	/// <param name="rayOrigin">Origin of the ray</param>
	/// <param name="rayDirection">Direction of the ray (ioLambda * rayDirection determines length)</param>
	/// <param name="tolerance">The minimal distance between the ray and A before it is considered colliding</param>
	/// <param name="a">A convex object that has the GetSupport(Vec3) function</param>
	/// <param name="ioLambda">The max fraction along the ray, on output updated with the actual collision fraction.</param>
	/// <returns>true if a hit was found, ioLambda is the solution for lambda.</returns>
	public bool CastRay<A>(Vec3 rayOrigin, Vec3 rayDirection, float tolerance, ref A a, ref float ioLambda)
		where A : ISupport, allows ref struct
	{
		float toleranceSq = Square(tolerance);

		// Reset state
		_numPoints = 0;

		float lambda = 0.0f;
		Vec3 x = rayOrigin;
		Vec3 v = x - a.GetSupport(Vec3.Zero());
		float vLenSq = FLT_MAX;
		bool allowRestart = false;

		for (;;)
		{

			// Get new support point
			Vec3 p = a.GetSupport(v);
			Vec3 w = x - p;


			float vDotW = v.Dot(w);
			if (vDotW > 0.0f)
			{
				// If ray and normal are in the same direction, we've passed A and there's no collision
				float vDotR = v.Dot(rayDirection);
				if (vDotR >= -1.0e-18f) // Instead of checking >= 0, check with epsilon as we don't want the division below to overflow to infinity as it can cause a float exception
					return false;

				// Update the lower bound for lambda
				float delta = vDotW / vDotR;
				float oldLambda = lambda;
				lambda -= delta;

				// If lambda didn't change, we cannot converge any further and we assume a hit
				if (oldLambda == lambda)
					break;

				// If lambda is bigger or equal than max, we don't have a hit
				if (lambda >= ioLambda)
					return false;

				// Update x to new closest point on the ray
				x = rayOrigin + lambda * rayDirection;

				// We've shifted x, so reset vLenSq so that it is not used as early out for GetClosest
				vLenSq = FLT_MAX;

				// We allow rebuilding the simplex once after x changes because the simplex was built
				// for another x and numerical round off builds up as you keep adding points to an
				// existing simplex
				allowRestart = true;
			}

			// Add p to set P: P = P U {p}
			At(ref _p, _numPoints) = p;
			++_numPoints;

			// Calculate Y = {x} - P
			for (int i = 0; i < _numPoints; ++i)
				At(ref _y, i) = x - At(ref _p, i);

			// Determine the new closest point from Y to origin
			uint set = 0;						// Set of points that form the new simplex
			if (!GetClosestInline(vLenSq, ref v, ref vLenSq, ref set, false))
			{

				// Only allow 1 restart, if we still can't get a closest point
				// we're so close that we return this as a hit
				if (!allowRestart)
					break;

				// If we fail to converge, we start again with the last point as simplex
				allowRestart = false;
				_p[0] = p;
				_numPoints = 1;
				v = x - p;
				vLenSq = FLT_MAX;
				continue;
			}
			else if (set == 0xf)
			{

				// We're inside the tetrahedron, we have a hit (verify that length of v is 0)
				JPH.Assert(vLenSq == 0.0f);
				break;
			}

			// Update the points P to form the new simplex
			// Note: We're not updating Y as Y will shift with x so we have to calculate it every iteration
			UpdatePointSetP(set);

			// Check if x is close enough to a
			if (vLenSq <= toleranceSq)
			{
				break;
			}
		}

		// Store hit fraction
		ioLambda = lambda;
		return true;
	}

	/// <summary>
	/// Test if a cast shape a moving from start to lambda * start.GetTranslation() + direction where lambda e [0, ioLambda&gt; intersects b
	///
	/// </summary>
	/// <param name="start">Start position and orientation of the convex object</param>
	/// <param name="direction">Direction of the sweep (ioLambda * direction determines length)</param>
	/// <param name="tolerance">The minimal distance between A and B before they are considered colliding</param>
	/// <param name="a">The convex object A, must support the GetSupport(Vec3) function.</param>
	/// <param name="b">The convex object B, must support the GetSupport(Vec3) function.</param>
	/// <param name="lambda">The max fraction along the sweep, on output updated with the actual collision fraction.</param>
	/// <returns>true if a hit was found, ioLambda is the solution for lambda.</returns>
	public bool CastShape<A, B>(Mat44 start, Vec3 direction, float tolerance, ref A a, ref B b, ref float lambda)
		where A : ISupport, allows ref struct
		where B : ISupport, allows ref struct
	{
		// Transform the shape to be cast to the starting position
		TransformedConvexObject<A> transformedA = new(start, a);

		// Calculate the minkowski difference b - a
		// a is moving, so we need to add the back side of b to the front side of a
		MinkowskiDifference<B, TransformedConvexObject<A>> difference = new(b, transformedA);

		// Do a raycast against the Minkowski difference
		return CastRay(Vec3.Zero(), direction, tolerance, ref difference, ref lambda);
	}

	/// <summary>
	/// Test if a cast shape a moving from start to lambda * start.GetTranslation() + direction where lambda e [0, ioLambda&gt; intersects b
	///
	/// </summary>
	/// <param name="start">Start position and orientation of the convex object</param>
	/// <param name="direction">Direction of the sweep (ioLambda * direction determines length)</param>
	/// <param name="tolerance">The minimal distance between A and B before they are considered colliding</param>
	/// <param name="a">The convex object A, must support the GetSupport(Vec3) function.</param>
	/// <param name="b">The convex object B, must support the GetSupport(Vec3) function.</param>
	/// <param name="convexRadiusA">The convex radius of A, this will be added on all sides to pad A.</param>
	/// <param name="convexRadiusB">The convex radius of B, this will be added on all sides to pad B.</param>
	/// <param name="ioLambda">The max fraction along the sweep, on output updated with the actual collision fraction.</param>
	/// <param name="pointA">is the contact point on A (if separatingAxis is near zero, this may not be not the deepest point)</param>
	/// <param name="pointB">is the contact point on B (if separatingAxis is near zero, this may not be not the deepest point)</param>
	/// <param name="separatingAxis">On return this will contain a vector that points from A to B along the smallest distance of separation.
	/// The length of this vector indicates the separation of A and B without their convex radius.
	/// If it is near zero, the direction may not be accurate as the bodies may overlap when lambda = 0.</param>
	/// <returns>true if a hit was found, ioLambda is the solution for lambda and outPoint and separatingAxis are valid.</returns>
	public bool CastShape<A, B>(Mat44 start, Vec3 direction, float tolerance, ref A a, ref B b, float convexRadiusA, float convexRadiusB, ref float ioLambda, out Vec3 pointA, out Vec3 pointB, out Vec3 separatingAxis)
		where A : ISupport, allows ref struct
		where B : ISupport, allows ref struct
	{
		pointA = default;
		pointB = default;
		separatingAxis = default;

		float toleranceSq = Square(tolerance);

		// Calculate how close A and B (without their convex radius) need to be to each other in order for us to consider this a collision
		float sumConvexRadius = convexRadiusA + convexRadiusB;

		// Transform the shape to be cast to the starting position
		TransformedConvexObject<A> transformedA = new(start, a);

		// Reset state
		_numPoints = 0;

		float lambda = 0.0f;
		Vec3 x = Vec3.Zero(); // Since A is already transformed we can start the cast from zero
		Vec3 v = -b.GetSupport(Vec3.Zero()) + transformedA.GetSupport(Vec3.Zero()); // See CastRay: v = x - a.GetSupport(Vec3.Zero()) where a is the Minkowski difference b - transformedA (see CastShape above) and x is zero
		float vLenSq = FLT_MAX;
		bool allowRestart = false;

		// Keeps track of separating axis of the previous iteration.
		// Initialized at zero as we don't know if our first v is actually a separating axis.
		Vec3 prevV = Vec3.Zero();

		for (;;)
		{

			// Calculate the minkowski difference b - a
			// a is moving, so we need to add the back side of b to the front side of a
			// Keep the support points on A and B separate so that in the end we can calculate a contact point
			Vec3 p = transformedA.GetSupport(-v);
			Vec3 q = b.GetSupport(v);
			Vec3 w = x - (q - p);


			// Difference from article to this code:
			// We did not include the convex radius in p and q in order to be able to calculate a good separating axis at the end of the algorithm.
			// However when moving forward along direction we do need to take this into account so that we keep A and B separated by the sum of their convex radii.
			// From p we have to subtract: convexRadiusA * v / |v|
			// To q we have to add: convexRadiusB * v / |v|
			// This means that to w we have to add: -(convexRadiusA + convexRadiusB) * v / |v|
			// So to v . w we have to add: v . (-(convexRadiusA + convexRadiusB) * v / |v|) = -(convexRadiusA + convexRadiusB) * |v|
			float vDotW = v.Dot(w) - sumConvexRadius * v.Length();
			if (vDotW > 0.0f)
			{
				// If ray and normal are in the same direction, we've passed A and there's no collision
				float vDotR = v.Dot(direction);
				if (vDotR >= -1.0e-18f) // Instead of checking >= 0, check with epsilon as we don't want the division below to overflow to infinity as it can cause a float exception
					return false;

				// Update the lower bound for lambda
				float delta = vDotW / vDotR;
				float oldLambda = lambda;
				lambda -= delta;

				// If lambda didn't change, we cannot converge any further and we assume a hit
				if (oldLambda == lambda)
					break;

				// If lambda is bigger or equal than max, we don't have a hit
				if (lambda >= ioLambda)
					return false;

				// Update x to new closest point on the ray
				x = lambda * direction;

				// We've shifted x, so reset vLenSq so that it is not used as early out when GetClosest returns false
				vLenSq = FLT_MAX;

				// Now that we've moved, we know that A and B are not intersecting at lambda = 0, so we can update our tolerance to stop iterating
				// as soon as A and B are convexRadiusA + convexRadiusB apart
				toleranceSq = Square(tolerance + sumConvexRadius);

				// We allow rebuilding the simplex once after x changes because the simplex was built
				// for another x and numerical round off builds up as you keep adding points to an
				// existing simplex
				allowRestart = true;
			}

			// Add p to set P, q to set Q: P = P U {p}, Q = Q U {q}
			At(ref _p, _numPoints) = p;
			At(ref _q, _numPoints) = q;
			++_numPoints;

			// Calculate Y = {x} - (Q - P)
			for (int i = 0; i < _numPoints; ++i)
				At(ref _y, i) = x - (At(ref _q, i) - At(ref _p, i));

			// Determine the new closest point from Y to origin
			uint set = 0;						// Set of points that form the new simplex
			if (!GetClosestInline(vLenSq, ref v, ref vLenSq, ref set, false))
			{

				// Only allow 1 restart, if we still can't get a closest point
				// we're so close that we return this as a hit
				if (!allowRestart)
				{
					// The last support point did not produce a closer simplex, remove it so that
					// the contact points are calculated from the previous valid simplex.
					--_numPoints;
					break;
				}

				// If we fail to converge, we start again with the last point as simplex
				allowRestart = false;
				_p[0] = p;
				_q[0] = q;
				_numPoints = 1;
				v = x - q;
				vLenSq = FLT_MAX;
				continue;
			}
			else if (set == 0xf)
			{

				// We're inside the tetrahedron, we have a hit (verify that length of v is 0)
				JPH.Assert(vLenSq == 0.0f);
				break;
			}

			// Update the points P and Q to form the new simplex
			// Note: We're not updating Y as Y will shift with x so we have to calculate it every iteration
			UpdatePointSetPQ(set);

			// Check if A and B are touching according to our tolerance
			if (vLenSq <= toleranceSq)
			{
				break;
			}

			// Store our v to return as separating axis
			prevV = v;
		}

		// Calculate Y = {x} - (Q - P) again so we can calculate the contact points
		for (int i = 0; i < _numPoints; ++i)
			At(ref _y, i) = x - (At(ref _q, i) - At(ref _p, i));

		// Calculate the offset we need to apply to A and B to correct for the convex radius
		Vec3 normalizedV = v.NormalizedOr(Vec3.Zero());
		Vec3 convex_radius_a = convexRadiusA * normalizedV;
		Vec3 convex_radius_b = convexRadiusB * normalizedV;

		// Get the contact point
		// Note that A and B will coincide when lambda > 0. In this case we calculate only B as it is more accurate as it contains less terms.
		switch (_numPoints)
		{
		case 1:
			pointB = _q[0] + convex_radius_b;
			pointA = lambda > 0.0f ? pointB : _p[0] - convex_radius_a;
			break;

		case 2:
			{
				float bu, bv;
				ClosestPoint.GetBaryCentricCoordinates(_y[0], _y[1], out bu, out bv);
				pointB = bu * _q[0] + bv * _q[1] + convex_radius_b;
				pointA = lambda > 0.0f ? pointB : bu * _p[0] + bv * _p[1] - convex_radius_a;
			}
			break;

		case 3:
		case 4: // A full simplex, we can't properly determine a contact point! As contact point we take the closest point of the previous iteration.
			{
				float bu, bv, bw;
				ClosestPoint.GetBaryCentricCoordinates(_y[0], _y[1], _y[2], out bu, out bv, out bw);
				pointB = bu * _q[0] + bv * _q[1] + bw * _q[2] + convex_radius_b;
				pointA = lambda > 0.0f ? pointB : bu * _p[0] + bv * _p[1] + bw * _p[2] - convex_radius_a;
			}
			break;
		}

		// Store separating axis, in case we have a convex radius we can just return v,
		// otherwise v will be very small and we resort to returning previous v as an approximation.
		separatingAxis = sumConvexRadius > 0.0f ? -v : -prevV;

		// Store hit fraction
		ioLambda = lambda;
		return true;
	}

	// Port: the contact point calculation at the end of CastShape for a triangle, outlined (it runs once per hit, not per iteration) so that
	// the loop's function is small enough for the closest point functions to be inlined into it
	[MethodImpl(MethodImplOptions.NoInlining)]
	private void CalculateCastContactPoints(Vec3 x, float lambda, Vec3 v, float convexRadiusA, float convexRadiusB, out Vec3 pointA, out Vec3 pointB)
	{
		pointA = default;
		pointB = default;

		// Calculate Y = {x} - (Q - P) again so we can calculate the contact points
		for (int i = 0; i < _numPoints; ++i)
			At(ref _y, i) = x - (At(ref _q, i) - At(ref _p, i));

		// Calculate the offset we need to apply to A and B to correct for the convex radius
		Vec3 normalizedV = v.NormalizedOr(Vec3.Zero());
		Vec3 convex_radius_a = convexRadiusA * normalizedV;
		Vec3 convex_radius_b = convexRadiusB * normalizedV;

		// Get the contact point
		// Note that A and B will coincide when lambda > 0. In this case we calculate only B as it is more accurate as it contains less terms.
		switch (_numPoints)
		{
		case 1:
			pointB = _q[0] + convex_radius_b;
			pointA = lambda > 0.0f ? pointB : _p[0] - convex_radius_a;
			break;

		case 2:
			{
				float bu, bv;
				ClosestPoint.GetBaryCentricCoordinatesInline(_y[0], _y[1], out bu, out bv);
				pointB = bu * _q[0] + bv * _q[1] + convex_radius_b;
				pointA = lambda > 0.0f ? pointB : bu * _p[0] + bv * _p[1] - convex_radius_a;
			}
			break;

		case 3:
		case 4: // A full simplex, we can't properly determine a contact point! As contact point we take the closest point of the previous iteration.
			{
				float bu, bv, bw;
				ClosestPoint.GetBaryCentricCoordinatesInline(_y[0], _y[1], _y[2], out bu, out bv, out bw);
				pointB = bu * _q[0] + bv * _q[1] + bw * _q[2] + convex_radius_b;
				pointA = lambda > 0.0f ? pointB : bu * _p[0] + bv * _p[1] + bw * _p[2] - convex_radius_a;
			}
			break;
		}
	}

	// Port: CastShape of GJK specialised for the cast of a ConvexShape.Support vs a triangle (CastConvexVsTriangles.Cast, the per triangle
	// cast of a mesh), with the transform of A held in local variables and GetClosest inlined, so that the loop compiles to one
	// function as the source's template instantiation does. Same arithmetic in the same order as the generic CastShape above.
	public bool CastShape(Mat44 start, Vec3 direction, float tolerance, ConvexShape.Support a, ref TriangleConvexSupport b, float convexRadiusA, float convexRadiusB, ref float lambda, out Vec3 pointA, out Vec3 pointB, out Vec3 separatingAxis)
	{
		// Port: one instantiation of the loop for the capsule without convex radius (the character of CharacterVirtual), whose support is then inlined, and one for any other support (virtual call)
		if (a is CapsuleShape.CapsuleNoConvex capsule)
			return CastShapeTriangle(start, direction, tolerance, new CapsuleShape.CapsuleNoConvexSupport(capsule.HalfHeightOfCylinder), ref b, convexRadiusA, convexRadiusB, ref lambda, out pointA, out pointB, out separatingAxis);
		return CastShapeTriangle(start, direction, tolerance, new ConvexShape.SupportRef(a), ref b, convexRadiusA, convexRadiusB, ref lambda, out pointA, out pointB, out separatingAxis);
	}

	[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.NoInlining)]
	[System.Runtime.CompilerServices.SkipLocalsInit]
	private bool CastShapeTriangle<A>(Mat44 start, Vec3 direction, float tolerance, A a, ref TriangleConvexSupport b, float convexRadiusA, float convexRadiusB, ref float ioLambda, out Vec3 pointA, out Vec3 pointB, out Vec3 separatingAxis)
		where A : struct, ISupport
	{
		pointA = default;
		pointB = default;
		separatingAxis = default;

		float toleranceSq = Square(tolerance);

		// Calculate how close A and B (without their convex radius) need to be to each other in order for us to consider this a collision
		float sumConvexRadius = convexRadiusA + convexRadiusB;

		// Transform the shape to be cast to the starting position
		// Port: TransformedConvexObject<A> held as two Mat44 locals (the transform and its transposed 3x3, see its constructor) so they stay in registers
		Mat44 transformA = start;
		Mat44 transformATransposed = start.Transposed3x3();

		// Reset state
		_numPoints = 0;

		float lambda = 0.0f;
		Vec3 x = Vec3.Zero(); // Since A is already transformed we can start the cast from zero
		Vec3 v = -b.GetSupport(Vec3.Zero()) + transformA.Multiply(a.GetSupport(transformATransposed.Multiply3x3(Vec3.Zero()))); // See CastRay: v = x - a.GetSupport(Vec3.Zero()) where a is the Minkowski difference b - transformed A (see CastShape above) and x is zero
		float vLenSq = FLT_MAX;
		bool allowRestart = false;

		// Keeps track of separating axis of the previous iteration.
		// Initialized at zero as we don't know if our first v is actually a separating axis.
		Vec3 prevV = Vec3.Zero();

		for (;;)
		{

			// Calculate the minkowski difference b - a
			// a is moving, so we need to add the back side of b to the front side of a
			// Keep the support points on A and B separate so that in the end we can calculate a contact point
			Vec3 p = transformA.Multiply(a.GetSupport(transformATransposed.Multiply3x3(-v)));
			Vec3 q = b.GetSupport(v);
			Vec3 w = x - (q - p);


			// Difference from article to this code:
			// We did not include the convex radius in p and q in order to be able to calculate a good separating axis at the end of the algorithm.
			// However when moving forward along direction we do need to take this into account so that we keep A and B separated by the sum of their convex radii.
			// From p we have to subtract: convexRadiusA * v / |v|
			// To q we have to add: convexRadiusB * v / |v|
			// This means that to w we have to add: -(convexRadiusA + convexRadiusB) * v / |v|
			// So to v . w we have to add: v . (-(convexRadiusA + convexRadiusB) * v / |v|) = -(convexRadiusA + convexRadiusB) * |v|
			float vDotW = v.Dot(w) - sumConvexRadius * v.Length();
			if (vDotW > 0.0f)
			{
				// If ray and normal are in the same direction, we've passed A and there's no collision
				float vDotR = v.Dot(direction);
				if (vDotR >= -1.0e-18f) // Instead of checking >= 0, check with epsilon as we don't want the division below to overflow to infinity as it can cause a float exception
					return false;

				// Update the lower bound for lambda
				float delta = vDotW / vDotR;
				float oldLambda = lambda;
				lambda -= delta;

				// If lambda didn't change, we cannot converge any further and we assume a hit
				if (oldLambda == lambda)
					break;

				// If lambda is bigger or equal than max, we don't have a hit
				if (lambda >= ioLambda)
					return false;

				// Update x to new closest point on the ray
				x = lambda * direction;

				// We've shifted x, so reset vLenSq so that it is not used as early out when GetClosest returns false
				vLenSq = FLT_MAX;

				// Now that we've moved, we know that A and B are not intersecting at lambda = 0, so we can update our tolerance to stop iterating
				// as soon as A and B are convexRadiusA + convexRadiusB apart
				toleranceSq = Square(tolerance + sumConvexRadius);

				// We allow rebuilding the simplex once after x changes because the simplex was built
				// for another x and numerical round off builds up as you keep adding points to an
				// existing simplex
				allowRestart = true;
			}

			// Add p to set P, q to set Q: P = P U {p}, Q = Q U {q}
			At(ref _p, _numPoints) = p;
			At(ref _q, _numPoints) = q;
			++_numPoints;

			// Calculate Y = {x} - (Q - P)
			for (int i = 0; i < _numPoints; ++i)
				At(ref _y, i) = x - (At(ref _q, i) - At(ref _p, i));

			// Determine the new closest point from Y to origin
			uint set = 0;						// Set of points that form the new simplex
			if (!GetClosestForCast(vLenSq, ref v, ref vLenSq, ref set, false))
			{

				// Only allow 1 restart, if we still can't get a closest point
				// we're so close that we return this as a hit
				if (!allowRestart)
				{
					// The last support point did not produce a closer simplex, remove it so that
					// the contact points are calculated from the previous valid simplex.
					--_numPoints;
					break;
				}

				// If we fail to converge, we start again with the last point as simplex
				allowRestart = false;
				_p[0] = p;
				_q[0] = q;
				_numPoints = 1;
				v = x - q;
				vLenSq = FLT_MAX;
				continue;
			}
			else if (set == 0xf)
			{

				// We're inside the tetrahedron, we have a hit (verify that length of v is 0)
				JPH.Assert(vLenSq == 0.0f);
				break;
			}

			// Update the points P and Q to form the new simplex
			// Note: We're not updating Y as Y will shift with x so we have to calculate it every iteration
			UpdatePointSetPQ(set);

			// Check if A and B are touching according to our tolerance
			if (vLenSq <= toleranceSq)
			{
				break;
			}

			// Store our v to return as separating axis
			prevV = v;
		}

		CalculateCastContactPoints(x, lambda, v, convexRadiusA, convexRadiusB, out pointA, out pointB);

		// Store separating axis, in case we have a convex radius we can just return v,
		// otherwise v will be very small and we resort to returning previous v as an approximation.
		separatingAxis = sumConvexRadius > 0.0f ? -v : -prevV;

		// Store hit fraction
		ioLambda = lambda;
		return true;
	}


	// Perf: the source's `Vec3 mY[4]` are fixed-size arrays inside the object; they were Vec3[] (three heap arrays per GJKClosestPoint,
	// which is constructed for every collision test). An inline array keeps them inside the object as in the source.
	[System.Runtime.CompilerServices.InlineArray(4)]
	private struct Vec3_Array4 { private Vec3 _element0; }

	/// <summary>Support points on A - B</summary>
	private Vec3_Array4 _y;
	/// <summary>Support point on A</summary>
	private Vec3_Array4 _p;
	/// <summary>Support point on B</summary>
	private Vec3_Array4 _q;
	/// <summary>Number of points in _y, _p and _q that are valid</summary>
	private int _numPoints = 0;

}
