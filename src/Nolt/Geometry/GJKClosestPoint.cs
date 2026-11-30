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
	public void Init()
	{
		mNumPoints = 0;
	}

	/// <summary>
	/// Get new closest point to origin given simplex mY of mNumPoints points
	///
	/// @param inPrevVLenSq Length of |outV|^2 from the previous iteration, used as a maximum value when selecting a new closest point.
	/// @param outV Closest point
	/// @param outVLenSq |outV|^2
	/// @param outSet Set of points that form the new simplex closest to the origin (bit 1 = mY[0], bit 2 = mY[1], ...)
	///
	/// If LastPointPartOfClosestFeature is true then the last point added will be assumed to be part of the closest feature and the function will do less work.
	///
	/// @return True if new closest point was found.
	/// False if the function failed, in this case the output variables are not modified
	/// </summary>
	// Port: GetClosest is inlined into GetClosestPoints, CastRay and CastShape as the source's in-class definition is; Intersects
	// calls a non-inlined copy so its code does not grow
	[MethodImpl(MethodImplOptions.NoInlining)]
	private bool GetClosest(float inPrevVLenSq, ref Vec3 outV, ref float outVLenSq, ref uint32 outSet, bool LastPointPartOfClosestFeature)
	{
		return GetClosestInline(inPrevVLenSq, ref outV, ref outVLenSq, ref outSet, LastPointPartOfClosestFeature);
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private bool GetClosestInline(float inPrevVLenSq, ref Vec3 outV, ref float outVLenSq, ref uint32 outSet, bool LastPointPartOfClosestFeature)
	{

		uint32 set;
		Vec3 v;

		switch (mNumPoints)
		{
		case 1:
			// Single point
			set = 0b0001;
			v = mY[0];
			break;

		case 2:
			// Line segment
			v = ClosestPoint.GetClosestPointOnLine(mY[0], mY[1], out set);
			break;

		case 3:
			// Triangle
			v = ClosestPoint.GetClosestPointOnTriangle(mY[0], mY[1], mY[2], out set, LastPointPartOfClosestFeature);
			break;

		case 4:
			// Tetrahedron
			v = ClosestPoint.GetClosestPointOnTetrahedron(mY[0], mY[1], mY[2], mY[3], out set, LastPointPartOfClosestFeature);
			break;

		default:
			JPH.Assert(false);
			return false;
		}


		float v_len_sq = v.LengthSq();
		if (v_len_sq < inPrevVLenSq) // Note, comparison order important: If v_len_sq is NaN then this expression will be false so we will return false
		{
			// Return closest point
			outV = v;
			outVLenSq = v_len_sq;
			outSet = set;
			return true;
		}

		// No better match found
		return false;
	}

	// Port: GetClosestInline with the line and triangle closest point functions inlined too, for CastShape vs a triangle
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private bool GetClosestForCast(float inPrevVLenSq, ref Vec3 outV, ref float outVLenSq, ref uint32 outSet, bool LastPointPartOfClosestFeature)
	{

		uint32 set;
		Vec3 v;

		switch (mNumPoints)
		{
		case 1:
			// Single point
			set = 0b0001;
			v = mY[0];
			break;

		case 2:
			// Line segment
			v = ClosestPoint.GetClosestPointOnLineInline(mY[0], mY[1], out set);
			break;

		case 3:
			// Triangle
			v = ClosestPoint.GetClosestPointOnTriangleInline(mY[0], mY[1], mY[2], out set, LastPointPartOfClosestFeature);
			break;

		case 4:
			// Tetrahedron
			v = ClosestPoint.GetClosestPointOnTetrahedron(mY[0], mY[1], mY[2], mY[3], out set, LastPointPartOfClosestFeature);
			break;

		default:
			JPH.Assert(false);
			return false;
		}


		float v_len_sq = v.LengthSq();
		if (v_len_sq < inPrevVLenSq) // Note, comparison order important: If v_len_sq is NaN then this expression will be false so we will return false
		{
			// Return closest point
			outV = v;
			outVLenSq = v_len_sq;
			outSet = set;
			return true;
		}

		// No better match found
		return false;
	}

	// Port: element access without the bounds check of the inline array (the index is always below mNumPoints <= 4, which the
	// source does not check either); the assert keeps the check in the asserting builds
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private static ref Vec3 At(ref Vec3_Array4 inArray, int inIndex)
	{
		JPH.Assert((uint)inIndex < 4);
		return ref Unsafe.Add(ref Unsafe.As<Vec3_Array4, Vec3>(ref inArray), inIndex);
	}

	// Get max(|Y_0|^2 .. |Y_n|^2)
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private float GetMaxYLengthSq()
	{
		// Port: the point count is read once and each length computed once (same values as evaluating them in the condition and the result)
		int num_points = mNumPoints;
		float y_len_sq = mY[0].LengthSq();
		for (int i = 1; i < num_points; ++i)
		{
			float len_sq = At(ref mY, i).LengthSq();
			y_len_sq = (y_len_sq < len_sq ? len_sq : y_len_sq);
		}
		return y_len_sq;
	}

	// Remove points that are not in the set, only updates mY
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private void UpdatePointSetY(uint32 inSet)
	{
		int num_points = 0;
		int old_num_points = mNumPoints;
		for (int i = 0; i < old_num_points; ++i)
			if ((inSet & (uint)(1 << i)) != 0)
			{
				At(ref mY, num_points) = At(ref mY, i);
				++num_points;
			}
		mNumPoints = num_points;
	}

	// Remove points that are not in the set, only updates mP
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private void UpdatePointSetP(uint32 inSet)
	{
		int num_points = 0;
		int old_num_points = mNumPoints;
		for (int i = 0; i < old_num_points; ++i)
			if ((inSet & (uint)(1 << i)) != 0)
			{
				At(ref mP, num_points) = At(ref mP, i);
				++num_points;
			}
		mNumPoints = num_points;
	}

	// Remove points that are not in the set, only updates mP and mQ
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private void UpdatePointSetPQ(uint32 inSet)
	{
		int num_points = 0;
		int old_num_points = mNumPoints;
		for (int i = 0; i < old_num_points; ++i)
			if ((inSet & (uint)(1 << i)) != 0)
			{
				At(ref mP, num_points) = At(ref mP, i);
				At(ref mQ, num_points) = At(ref mQ, i);
				++num_points;
			}
		mNumPoints = num_points;
	}

	// Remove points that are not in the set, updates mY, mP and mQ
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private void UpdatePointSetYPQ(uint32 inSet)
	{
		int num_points = 0;
		int old_num_points = mNumPoints;
		for (int i = 0; i < old_num_points; ++i)
			if ((inSet & (uint)(1 << i)) != 0)
			{
				At(ref mY, num_points) = At(ref mY, i);
				At(ref mP, num_points) = At(ref mP, i);
				At(ref mQ, num_points) = At(ref mQ, i);
				++num_points;
			}
		mNumPoints = num_points;
	}

	// Calculate closest points on A and B
	private void CalculatePointAAndB(out Vec3 outPointA, out Vec3 outPointB)
	{
		outPointA = default;
		outPointB = default;

		switch (mNumPoints)
		{
		case 1:
			outPointA = mP[0];
			outPointB = mQ[0];
			break;

		case 2:
			{
				float u, v;
				ClosestPoint.GetBaryCentricCoordinates(mY[0], mY[1], out u, out v);
				outPointA = u * mP[0] + v * mP[1];
				outPointB = u * mQ[0] + v * mQ[1];
			}
			break;

		case 3:
			{
				float u, v, w;
				ClosestPoint.GetBaryCentricCoordinates(mY[0], mY[1], mY[2], out u, out v, out w);
				outPointA = u * mP[0] + v * mP[1] + w * mP[2];
				outPointB = u * mQ[0] + v * mQ[1] + w * mQ[2];
			}
			break;

		case 4:
#if DEBUG
			outPointA = Vec3.sReplicate(BitConverter.UInt32BitsToSingle(0xcdcdcdcd));
			outPointB = Vec3.sReplicate(BitConverter.UInt32BitsToSingle(0xcdcdcdcd));
			// memset(&outPointA, 0xcd, sizeof(outPointA));
			// memset(&outPointB, 0xcd, sizeof(outPointB));
#endif
			break;
		}
	}

	/// <summary>
	/// Test if inA and inB intersect
	///
	/// @param inA The convex object A, must support the GetSupport(Vec3) function.
	/// @param inB The convex object B, must support the GetSupport(Vec3) function.
	///	@param inTolerance Minimal distance between objects when the objects are considered to be colliding
	///	@param ioV is used as initial separating axis (provide a zero vector if you don't know yet)
	///
	///	@return True if they intersect (in which case ioV = (0, 0, 0)).
	///	False if they don't intersect in which case ioV is a separating axis in the direction from A to B (magnitude is meaningless)
	/// </summary>
	public bool Intersects<A, B>(ref A inA, ref B inB, float inTolerance, ref Vec3 ioV)
		where A : ISupport, allows ref struct
		where B : ISupport, allows ref struct
	{
		float tolerance_sq = Square(inTolerance);

		// Reset state
		mNumPoints = 0;


		// Previous length^2 of v
		float prev_v_len_sq = FLT_MAX;

		for (;;)
		{

			// Get support points for shape A and B in the direction of v
			Vec3 p = inA.GetSupport(ioV);
			Vec3 q = inB.GetSupport(-ioV);

			// Get support point of the minkowski sum A - B of v
			Vec3 w = p - q;

			// If the support point sA-B(v) is in the opposite direction as v, then we have found a separating axis and there is no intersection
			if (ioV.Dot(w) < 0.0f)
			{
				// Separating axis found
				return false;
			}

			// Store the point for later use
			At(ref mY, mNumPoints) = w;
			++mNumPoints;


			// Determine the new closest point
			float v_len_sq = 0.0f;			// Length^2 of v
			uint32 set = 0;				// Set of points that form the new simplex
			if (!GetClosest(prev_v_len_sq, ref ioV, ref v_len_sq, ref set, true))
				return false;

			// If there are 4 points, the origin is inside the tetrahedron and we're done
			if (set == 0xf)
			{
				ioV = Vec3.sZero();
				return true;
			}

			// If v is very close to zero, we consider this a collision
			if (v_len_sq <= tolerance_sq)
			{
				ioV = Vec3.sZero();
				return true;
			}

			// If v is very small compared to the length of y, we also consider this a collision
			if (v_len_sq <= FLT_EPSILON * GetMaxYLengthSq())
			{
				ioV = Vec3.sZero();
				return true;
			}

			// The next separation axis to test is the negative of the closest point of the Minkowski sum to the origin
			// Note: This must be done before terminating as converged since the separating axis is -v
			ioV = -ioV;

			// If the squared length of v is not changing enough, we've converged and there is no collision
			JPH.Assert(prev_v_len_sq >= v_len_sq);
			if (prev_v_len_sq - v_len_sq <= FLT_EPSILON * prev_v_len_sq)
			{
				// v is a separating axis
				return false;
			}
			prev_v_len_sq = v_len_sq;

			// Update the points of the simplex
			UpdatePointSetY(set);
		}
	}

	/// <summary>
	/// Get closest points between inA and inB
	///
	/// @param inA The convex object A, must support the GetSupport(Vec3) function.
	/// @param inB The convex object B, must support the GetSupport(Vec3) function.
	///	@param inTolerance The minimal distance between A and B before the objects are considered colliding and processing is terminated.
	///	@param inMaxDistSq The maximum squared distance between A and B before the objects are considered infinitely far away and processing is terminated.
	///	@param ioV Initial guess for the separating axis. Start with any non-zero vector if you don't know.
	///		If return value is 0, ioV = (0, 0, 0).
	///		If the return value is bigger than 0 but smaller than FLT_MAX, ioV will be the separating axis in the direction from A to B and its length the squared distance between A and B.
	///		If the return value is FLT_MAX, ioV will be the separating axis in the direction from A to B and the magnitude of the vector is meaningless.
	///	@param outPointA , outPointB
	///		If the return value is 0 the points are invalid.
	///		If the return value is bigger than 0 but smaller than FLT_MAX these will contain the closest point on A and B.
	///		If the return value is FLT_MAX the points are invalid.
	///
	///	@return The squared distance between A and B or FLT_MAX when they are further away than inMaxDistSq.
	/// </summary>
	public float GetClosestPoints<A, B>(ref A inA, ref B inB, float inTolerance, float inMaxDistSq, ref Vec3 ioV, out Vec3 outPointA, out Vec3 outPointB)
		where A : ISupport, allows ref struct
		where B : ISupport, allows ref struct
	{
		outPointA = default;
		outPointB = default;

		float tolerance_sq = Square(inTolerance);

		// Reset state
		mNumPoints = 0;


		// Length^2 of v
		float v_len_sq = ioV.LengthSq();

		// Previous length^2 of v
		float prev_v_len_sq = FLT_MAX;

		for (;;)
		{

			// Get support points for shape A and B in the direction of v
			Vec3 p = inA.GetSupport(ioV);
			Vec3 q = inB.GetSupport(-ioV);

			// Get support point of the minkowski sum A - B of v
			Vec3 w = p - q;

			float dot = ioV.Dot(w);


			// Test if we have a separation of more than inMaxDistSq, in which case we terminate early
			if (dot < 0.0f && dot * dot > v_len_sq * inMaxDistSq)
			{
#if DEBUG
				outPointA = Vec3.sReplicate(BitConverter.UInt32BitsToSingle(0xcdcdcdcd));
				outPointB = Vec3.sReplicate(BitConverter.UInt32BitsToSingle(0xcdcdcdcd));
				// memset(&outPointA, 0xcd, sizeof(outPointA));
				// memset(&outPointB, 0xcd, sizeof(outPointB));
#endif
				return FLT_MAX;
			}

			// Store the point for later use
			At(ref mY, mNumPoints) = w;
			At(ref mP, mNumPoints) = p;
			At(ref mQ, mNumPoints) = q;
			++mNumPoints;


			uint32 set = 0;
			if (!GetClosestInline(prev_v_len_sq, ref ioV, ref v_len_sq, ref set, true))
			{
				--mNumPoints; // Undo add last point
				break;
			}

			// If there are 4 points, the origin is inside the tetrahedron and we're done
			if (set == 0xf)
			{
				ioV = Vec3.sZero();
				v_len_sq = 0.0f;
				break;
			}

			// Update the points of the simplex
			UpdatePointSetYPQ(set);

			// If v is very close to zero, we consider this a collision
			if (v_len_sq <= tolerance_sq)
			{
				ioV = Vec3.sZero();
				v_len_sq = 0.0f;
				break;
			}

			// If v is very small compared to the length of y, we also consider this a collision
			if (v_len_sq <= FLT_EPSILON * GetMaxYLengthSq())
			{
				ioV = Vec3.sZero();
				v_len_sq = 0.0f;
				break;
			}

			// The next separation axis to test is the negative of the closest point of the Minkowski sum to the origin
			// Note: This must be done before terminating as converged since the separating axis is -v
			ioV = -ioV;

			// If the squared length of v is not changing enough, we've converged and there is no collision
			JPH.Assert(prev_v_len_sq >= v_len_sq);
			if (prev_v_len_sq - v_len_sq <= FLT_EPSILON * prev_v_len_sq)
			{
				// v is a separating axis
				break;
			}
			prev_v_len_sq = v_len_sq;
		}

		// Get the closest points
		CalculatePointAAndB(out outPointA, out outPointB);


		JPH.Assert(ioV.LengthSq() == v_len_sq);
		return v_len_sq;
	}

	// Port: GetClosestPoints specialised for a ConvexShape.Support vs a triangle (CollideConvexVsTriangles.Collide, the per triangle collide of a mesh
	// or height field), with GetClosest and the line and triangle closest point functions inlined, so that the loop compiles to one function as the
	// source's template instantiation does. Same arithmetic in the same order as the generic GetClosestPoints above.
	public float GetClosestPoints(ConvexShape.Support inA, ref TriangleConvexSupport inB, float inTolerance, float inMaxDistSq, ref Vec3 ioV, out Vec3 outPointA, out Vec3 outPointB)
	{
		// Port: one instantiation of the loop for the capsule without convex radius (the character of CharacterVirtual), whose support is then inlined, and one for any other support (virtual call)
		if (inA is CapsuleShape.CapsuleNoConvex capsule)
			return GetClosestPointsTriangle(new CapsuleShape.CapsuleNoConvexSupport(capsule.GetHalfHeightOfCylinder()), ref inB, inTolerance, inMaxDistSq, ref ioV, out outPointA, out outPointB);
		return GetClosestPointsTriangle(new ConvexShape.SupportRef(inA), ref inB, inTolerance, inMaxDistSq, ref ioV, out outPointA, out outPointB);
	}

	[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.NoInlining)]
	[System.Runtime.CompilerServices.SkipLocalsInit]
	private float GetClosestPointsTriangle<A>(A inA, ref TriangleConvexSupport inB, float inTolerance, float inMaxDistSq, ref Vec3 ioV, out Vec3 outPointA, out Vec3 outPointB)
		where A : struct, ISupport
	{
		outPointA = default;
		outPointB = default;

		float tolerance_sq = Square(inTolerance);

		// Reset state
		mNumPoints = 0;


		// Length^2 of v
		float v_len_sq = ioV.LengthSq();

		// Previous length^2 of v
		float prev_v_len_sq = FLT_MAX;

		for (;;)
		{

			// Get support points for shape A and B in the direction of v
			Vec3 p = inA.GetSupport(ioV);
			Vec3 q = inB.GetSupport(-ioV);

			// Get support point of the minkowski sum A - B of v
			Vec3 w = p - q;

			float dot = ioV.Dot(w);


			// Test if we have a separation of more than inMaxDistSq, in which case we terminate early
			if (dot < 0.0f && dot * dot > v_len_sq * inMaxDistSq)
			{
#if DEBUG
				outPointA = Vec3.sReplicate(BitConverter.UInt32BitsToSingle(0xcdcdcdcd));
				outPointB = Vec3.sReplicate(BitConverter.UInt32BitsToSingle(0xcdcdcdcd));
				// memset(&outPointA, 0xcd, sizeof(outPointA));
				// memset(&outPointB, 0xcd, sizeof(outPointB));
#endif
				return FLT_MAX;
			}

			// Store the point for later use
			At(ref mY, mNumPoints) = w;
			At(ref mP, mNumPoints) = p;
			At(ref mQ, mNumPoints) = q;
			++mNumPoints;


			uint32 set = 0;
			if (!GetClosestForCast(prev_v_len_sq, ref ioV, ref v_len_sq, ref set, true))
			{
				--mNumPoints; // Undo add last point
				break;
			}

			// If there are 4 points, the origin is inside the tetrahedron and we're done
			if (set == 0xf)
			{
				ioV = Vec3.sZero();
				v_len_sq = 0.0f;
				break;
			}

			// Update the points of the simplex
			UpdatePointSetYPQ(set);

			// If v is very close to zero, we consider this a collision
			if (v_len_sq <= tolerance_sq)
			{
				ioV = Vec3.sZero();
				v_len_sq = 0.0f;
				break;
			}

			// If v is very small compared to the length of y, we also consider this a collision
			if (v_len_sq <= FLT_EPSILON * GetMaxYLengthSq())
			{
				ioV = Vec3.sZero();
				v_len_sq = 0.0f;
				break;
			}

			// The next separation axis to test is the negative of the closest point of the Minkowski sum to the origin
			// Note: This must be done before terminating as converged since the separating axis is -v
			ioV = -ioV;

			// If the squared length of v is not changing enough, we've converged and there is no collision
			JPH.Assert(prev_v_len_sq >= v_len_sq);
			if (prev_v_len_sq - v_len_sq <= FLT_EPSILON * prev_v_len_sq)
			{
				// v is a separating axis
				break;
			}
			prev_v_len_sq = v_len_sq;
		}

		// Get the closest points
		CalculatePointAAndB(out outPointA, out outPointB);


		JPH.Assert(ioV.LengthSq() == v_len_sq);
		return v_len_sq;
	}

	/// <summary>
	/// Get the resulting simplex after the GetClosestPoints algorithm finishes.
	/// If it returned a squared distance of 0, the origin will be contained in the simplex.
	/// </summary>
	public void GetClosestPointsSimplex(Span<Vec3> outY, Span<Vec3> outP, Span<Vec3> outQ, out uint outNumPoints)
	{
		uint size = (uint)(Unsafe.SizeOf<Vec3>() * mNumPoints);
		((ReadOnlySpan<Vec3>)mY).Slice(0, mNumPoints).CopyTo(outY);
		((ReadOnlySpan<Vec3>)mP).Slice(0, mNumPoints).CopyTo(outP);
		((ReadOnlySpan<Vec3>)mQ).Slice(0, mNumPoints).CopyTo(outQ);
		outNumPoints = (uint)mNumPoints;
	}

	/// <summary>
	/// Test if a ray inRayOrigin + lambda * inRayDirection for lambda e [0, ioLambda&gt; intersects inA
	///
	/// Code based upon: Ray Casting against General Convex Objects with Application to Continuous Collision Detection - Gino van den Bergen
	///
	/// @param inRayOrigin Origin of the ray
	/// @param inRayDirection Direction of the ray (ioLambda * inDirection determines length)
	///	@param inTolerance The minimal distance between the ray and A before it is considered colliding
	/// @param inA A convex object that has the GetSupport(Vec3) function
	/// @param ioLambda The max fraction along the ray, on output updated with the actual collision fraction.
	///
	///	@return true if a hit was found, ioLambda is the solution for lambda.
	/// </summary>
	public bool CastRay<A>(Vec3Arg inRayOrigin, Vec3Arg inRayDirection, float inTolerance, ref A inA, ref float ioLambda)
		where A : ISupport, allows ref struct
	{
		float tolerance_sq = Square(inTolerance);

		// Reset state
		mNumPoints = 0;

		float lambda = 0.0f;
		Vec3 x = inRayOrigin;
		Vec3 v = x - inA.GetSupport(Vec3.sZero());
		float v_len_sq = FLT_MAX;
		bool allow_restart = false;

		for (;;)
		{

			// Get new support point
			Vec3 p = inA.GetSupport(v);
			Vec3 w = x - p;


			float v_dot_w = v.Dot(w);
			if (v_dot_w > 0.0f)
			{
				// If ray and normal are in the same direction, we've passed A and there's no collision
				float v_dot_r = v.Dot(inRayDirection);
				if (v_dot_r >= -1.0e-18f) // Instead of checking >= 0, check with epsilon as we don't want the division below to overflow to infinity as it can cause a float exception
					return false;

				// Update the lower bound for lambda
				float delta = v_dot_w / v_dot_r;
				float old_lambda = lambda;
				lambda -= delta;

				// If lambda didn't change, we cannot converge any further and we assume a hit
				if (old_lambda == lambda)
					break;

				// If lambda is bigger or equal than max, we don't have a hit
				if (lambda >= ioLambda)
					return false;

				// Update x to new closest point on the ray
				x = inRayOrigin + lambda * inRayDirection;

				// We've shifted x, so reset v_len_sq so that it is not used as early out for GetClosest
				v_len_sq = FLT_MAX;

				// We allow rebuilding the simplex once after x changes because the simplex was built
				// for another x and numerical round off builds up as you keep adding points to an
				// existing simplex
				allow_restart = true;
			}

			// Add p to set P: P = P U {p}
			At(ref mP, mNumPoints) = p;
			++mNumPoints;

			// Calculate Y = {x} - P
			for (int i = 0; i < mNumPoints; ++i)
				At(ref mY, i) = x - At(ref mP, i);

			// Determine the new closest point from Y to origin
			uint32 set = 0;						// Set of points that form the new simplex
			if (!GetClosestInline(v_len_sq, ref v, ref v_len_sq, ref set, false))
			{

				// Only allow 1 restart, if we still can't get a closest point
				// we're so close that we return this as a hit
				if (!allow_restart)
					break;

				// If we fail to converge, we start again with the last point as simplex
				allow_restart = false;
				mP[0] = p;
				mNumPoints = 1;
				v = x - p;
				v_len_sq = FLT_MAX;
				continue;
			}
			else if (set == 0xf)
			{

				// We're inside the tetrahedron, we have a hit (verify that length of v is 0)
				JPH.Assert(v_len_sq == 0.0f);
				break;
			}

			// Update the points P to form the new simplex
			// Note: We're not updating Y as Y will shift with x so we have to calculate it every iteration
			UpdatePointSetP(set);

			// Check if x is close enough to inA
			if (v_len_sq <= tolerance_sq)
			{
				break;
			}
		}

		// Store hit fraction
		ioLambda = lambda;
		return true;
	}

	/// <summary>
	/// Test if a cast shape inA moving from inStart to lambda * inStart.GetTranslation() + inDirection where lambda e [0, ioLambda&gt; intersects inB
	///
	/// @param inStart Start position and orientation of the convex object
	/// @param inDirection Direction of the sweep (ioLambda * inDirection determines length)
	///	@param inTolerance The minimal distance between A and B before they are considered colliding
	/// @param inA The convex object A, must support the GetSupport(Vec3) function.
	/// @param inB The convex object B, must support the GetSupport(Vec3) function.
	/// @param ioLambda The max fraction along the sweep, on output updated with the actual collision fraction.
	///
	/// @return true if a hit was found, ioLambda is the solution for lambda.
	/// </summary>
	public bool CastShape<A, B>(Mat44Arg inStart, Vec3Arg inDirection, float inTolerance, ref A inA, ref B inB, ref float ioLambda)
		where A : ISupport, allows ref struct
		where B : ISupport, allows ref struct
	{
		// Transform the shape to be cast to the starting position
		TransformedConvexObject<A> transformed_a = new TransformedConvexObject<A>(inStart, inA);

		// Calculate the minkowski difference inB - inA
		// inA is moving, so we need to add the back side of inB to the front side of inA
		MinkowskiDifference<B, TransformedConvexObject<A>> difference = new MinkowskiDifference<B, TransformedConvexObject<A>>(inB, transformed_a);

		// Do a raycast against the Minkowski difference
		return CastRay(Vec3.sZero(), inDirection, inTolerance, ref difference, ref ioLambda);
	}

	/// <summary>
	/// Test if a cast shape inA moving from inStart to lambda * inStart.GetTranslation() + inDirection where lambda e [0, ioLambda&gt; intersects inB
	///
	/// @param inStart Start position and orientation of the convex object
	/// @param inDirection Direction of the sweep (ioLambda * inDirection determines length)
	///	@param inTolerance The minimal distance between A and B before they are considered colliding
	/// @param inA The convex object A, must support the GetSupport(Vec3) function.
	/// @param inB The convex object B, must support the GetSupport(Vec3) function.
	/// @param inConvexRadiusA The convex radius of A, this will be added on all sides to pad A.
	/// @param inConvexRadiusB The convex radius of B, this will be added on all sides to pad B.
	/// @param ioLambda The max fraction along the sweep, on output updated with the actual collision fraction.
	///	@param outPointA is the contact point on A (if outSeparatingAxis is near zero, this may not be not the deepest point)
	///	@param outPointB is the contact point on B (if outSeparatingAxis is near zero, this may not be not the deepest point)
	/// @param outSeparatingAxis On return this will contain a vector that points from A to B along the smallest distance of separation.
	/// The length of this vector indicates the separation of A and B without their convex radius.
	/// If it is near zero, the direction may not be accurate as the bodies may overlap when lambda = 0.
	///
	///	@return true if a hit was found, ioLambda is the solution for lambda and outPoint and outSeparatingAxis are valid.
	/// </summary>
	public bool CastShape<A, B>(Mat44Arg inStart, Vec3Arg inDirection, float inTolerance, ref A inA, ref B inB, float inConvexRadiusA, float inConvexRadiusB, ref float ioLambda, out Vec3 outPointA, out Vec3 outPointB, out Vec3 outSeparatingAxis)
		where A : ISupport, allows ref struct
		where B : ISupport, allows ref struct
	{
		outPointA = default;
		outPointB = default;
		outSeparatingAxis = default;

		float tolerance_sq = Square(inTolerance);

		// Calculate how close A and B (without their convex radius) need to be to each other in order for us to consider this a collision
		float sum_convex_radius = inConvexRadiusA + inConvexRadiusB;

		// Transform the shape to be cast to the starting position
		TransformedConvexObject<A> transformed_a = new TransformedConvexObject<A>(inStart, inA);

		// Reset state
		mNumPoints = 0;

		float lambda = 0.0f;
		Vec3 x = Vec3.sZero(); // Since A is already transformed we can start the cast from zero
		Vec3 v = -inB.GetSupport(Vec3.sZero()) + transformed_a.GetSupport(Vec3.sZero()); // See CastRay: v = x - inA.GetSupport(Vec3::sZero()) where inA is the Minkowski difference inB - transformed_a (see CastShape above) and x is zero
		float v_len_sq = FLT_MAX;
		bool allow_restart = false;

		// Keeps track of separating axis of the previous iteration.
		// Initialized at zero as we don't know if our first v is actually a separating axis.
		Vec3 prev_v = Vec3.sZero();

		for (;;)
		{

			// Calculate the minkowski difference inB - inA
			// inA is moving, so we need to add the back side of inB to the front side of inA
			// Keep the support points on A and B separate so that in the end we can calculate a contact point
			Vec3 p = transformed_a.GetSupport(-v);
			Vec3 q = inB.GetSupport(v);
			Vec3 w = x - (q - p);


			// Difference from article to this code:
			// We did not include the convex radius in p and q in order to be able to calculate a good separating axis at the end of the algorithm.
			// However when moving forward along inDirection we do need to take this into account so that we keep A and B separated by the sum of their convex radii.
			// From p we have to subtract: inConvexRadiusA * v / |v|
			// To q we have to add: inConvexRadiusB * v / |v|
			// This means that to w we have to add: -(inConvexRadiusA + inConvexRadiusB) * v / |v|
			// So to v . w we have to add: v . (-(inConvexRadiusA + inConvexRadiusB) * v / |v|) = -(inConvexRadiusA + inConvexRadiusB) * |v|
			float v_dot_w = v.Dot(w) - sum_convex_radius * v.Length();
			if (v_dot_w > 0.0f)
			{
				// If ray and normal are in the same direction, we've passed A and there's no collision
				float v_dot_r = v.Dot(inDirection);
				if (v_dot_r >= -1.0e-18f) // Instead of checking >= 0, check with epsilon as we don't want the division below to overflow to infinity as it can cause a float exception
					return false;

				// Update the lower bound for lambda
				float delta = v_dot_w / v_dot_r;
				float old_lambda = lambda;
				lambda -= delta;

				// If lambda didn't change, we cannot converge any further and we assume a hit
				if (old_lambda == lambda)
					break;

				// If lambda is bigger or equal than max, we don't have a hit
				if (lambda >= ioLambda)
					return false;

				// Update x to new closest point on the ray
				x = lambda * inDirection;

				// We've shifted x, so reset v_len_sq so that it is not used as early out when GetClosest returns false
				v_len_sq = FLT_MAX;

				// Now that we've moved, we know that A and B are not intersecting at lambda = 0, so we can update our tolerance to stop iterating
				// as soon as A and B are inConvexRadiusA + inConvexRadiusB apart
				tolerance_sq = Square(inTolerance + sum_convex_radius);

				// We allow rebuilding the simplex once after x changes because the simplex was built
				// for another x and numerical round off builds up as you keep adding points to an
				// existing simplex
				allow_restart = true;
			}

			// Add p to set P, q to set Q: P = P U {p}, Q = Q U {q}
			At(ref mP, mNumPoints) = p;
			At(ref mQ, mNumPoints) = q;
			++mNumPoints;

			// Calculate Y = {x} - (Q - P)
			for (int i = 0; i < mNumPoints; ++i)
				At(ref mY, i) = x - (At(ref mQ, i) - At(ref mP, i));

			// Determine the new closest point from Y to origin
			uint32 set = 0;						// Set of points that form the new simplex
			if (!GetClosestInline(v_len_sq, ref v, ref v_len_sq, ref set, false))
			{

				// Only allow 1 restart, if we still can't get a closest point
				// we're so close that we return this as a hit
				if (!allow_restart)
				{
					// The last support point did not produce a closer simplex, remove it so that
					// the contact points are calculated from the previous valid simplex.
					--mNumPoints;
					break;
				}

				// If we fail to converge, we start again with the last point as simplex
				allow_restart = false;
				mP[0] = p;
				mQ[0] = q;
				mNumPoints = 1;
				v = x - q;
				v_len_sq = FLT_MAX;
				continue;
			}
			else if (set == 0xf)
			{

				// We're inside the tetrahedron, we have a hit (verify that length of v is 0)
				JPH.Assert(v_len_sq == 0.0f);
				break;
			}

			// Update the points P and Q to form the new simplex
			// Note: We're not updating Y as Y will shift with x so we have to calculate it every iteration
			UpdatePointSetPQ(set);

			// Check if A and B are touching according to our tolerance
			if (v_len_sq <= tolerance_sq)
			{
				break;
			}

			// Store our v to return as separating axis
			prev_v = v;
		}

		// Calculate Y = {x} - (Q - P) again so we can calculate the contact points
		for (int i = 0; i < mNumPoints; ++i)
			At(ref mY, i) = x - (At(ref mQ, i) - At(ref mP, i));

		// Calculate the offset we need to apply to A and B to correct for the convex radius
		Vec3 normalized_v = v.NormalizedOr(Vec3.sZero());
		Vec3 convex_radius_a = inConvexRadiusA * normalized_v;
		Vec3 convex_radius_b = inConvexRadiusB * normalized_v;

		// Get the contact point
		// Note that A and B will coincide when lambda > 0. In this case we calculate only B as it is more accurate as it contains less terms.
		switch (mNumPoints)
		{
		case 1:
			outPointB = mQ[0] + convex_radius_b;
			outPointA = lambda > 0.0f ? outPointB : mP[0] - convex_radius_a;
			break;

		case 2:
			{
				float bu, bv;
				ClosestPoint.GetBaryCentricCoordinates(mY[0], mY[1], out bu, out bv);
				outPointB = bu * mQ[0] + bv * mQ[1] + convex_radius_b;
				outPointA = lambda > 0.0f ? outPointB : bu * mP[0] + bv * mP[1] - convex_radius_a;
			}
			break;

		case 3:
		case 4: // A full simplex, we can't properly determine a contact point! As contact point we take the closest point of the previous iteration.
			{
				float bu, bv, bw;
				ClosestPoint.GetBaryCentricCoordinates(mY[0], mY[1], mY[2], out bu, out bv, out bw);
				outPointB = bu * mQ[0] + bv * mQ[1] + bw * mQ[2] + convex_radius_b;
				outPointA = lambda > 0.0f ? outPointB : bu * mP[0] + bv * mP[1] + bw * mP[2] - convex_radius_a;
			}
			break;
		}

		// Store separating axis, in case we have a convex radius we can just return v,
		// otherwise v will be very small and we resort to returning previous v as an approximation.
		outSeparatingAxis = sum_convex_radius > 0.0f ? -v : -prev_v;

		// Store hit fraction
		ioLambda = lambda;
		return true;
	}

	// Port: the contact point calculation at the end of CastShape for a triangle, outlined (it runs once per hit, not per iteration) so that
	// the loop's function is small enough for the closest point functions to be inlined into it
	[MethodImpl(MethodImplOptions.NoInlining)]
	private void CalculateCastContactPoints(Vec3Arg x, float lambda, Vec3Arg v, float inConvexRadiusA, float inConvexRadiusB, out Vec3 outPointA, out Vec3 outPointB)
	{
		outPointA = default;
		outPointB = default;

		// Calculate Y = {x} - (Q - P) again so we can calculate the contact points
		for (int i = 0; i < mNumPoints; ++i)
			At(ref mY, i) = x - (At(ref mQ, i) - At(ref mP, i));

		// Calculate the offset we need to apply to A and B to correct for the convex radius
		Vec3 normalized_v = v.NormalizedOr(Vec3.sZero());
		Vec3 convex_radius_a = inConvexRadiusA * normalized_v;
		Vec3 convex_radius_b = inConvexRadiusB * normalized_v;

		// Get the contact point
		// Note that A and B will coincide when lambda > 0. In this case we calculate only B as it is more accurate as it contains less terms.
		switch (mNumPoints)
		{
		case 1:
			outPointB = mQ[0] + convex_radius_b;
			outPointA = lambda > 0.0f ? outPointB : mP[0] - convex_radius_a;
			break;

		case 2:
			{
				float bu, bv;
				ClosestPoint.GetBaryCentricCoordinatesInline(mY[0], mY[1], out bu, out bv);
				outPointB = bu * mQ[0] + bv * mQ[1] + convex_radius_b;
				outPointA = lambda > 0.0f ? outPointB : bu * mP[0] + bv * mP[1] - convex_radius_a;
			}
			break;

		case 3:
		case 4: // A full simplex, we can't properly determine a contact point! As contact point we take the closest point of the previous iteration.
			{
				float bu, bv, bw;
				ClosestPoint.GetBaryCentricCoordinatesInline(mY[0], mY[1], mY[2], out bu, out bv, out bw);
				outPointB = bu * mQ[0] + bv * mQ[1] + bw * mQ[2] + convex_radius_b;
				outPointA = lambda > 0.0f ? outPointB : bu * mP[0] + bv * mP[1] + bw * mP[2] - convex_radius_a;
			}
			break;
		}
	}

	// Port: CastShape of GJK specialised for the cast of a ConvexShape.Support vs a triangle (CastConvexVsTriangles.Cast, the per triangle
	// cast of a mesh), with the transform of A held in local variables and GetClosest inlined, so that the loop compiles to one
	// function as the source's template instantiation does. Same arithmetic in the same order as the generic CastShape above.
	public bool CastShape(Mat44Arg inStart, Vec3Arg inDirection, float inTolerance, ConvexShape.Support inA, ref TriangleConvexSupport inB, float inConvexRadiusA, float inConvexRadiusB, ref float ioLambda, out Vec3 outPointA, out Vec3 outPointB, out Vec3 outSeparatingAxis)
	{
		// Port: one instantiation of the loop for the capsule without convex radius (the character of CharacterVirtual), whose support is then inlined, and one for any other support (virtual call)
		if (inA is CapsuleShape.CapsuleNoConvex capsule)
			return CastShapeTriangle(inStart, inDirection, inTolerance, new CapsuleShape.CapsuleNoConvexSupport(capsule.GetHalfHeightOfCylinder()), ref inB, inConvexRadiusA, inConvexRadiusB, ref ioLambda, out outPointA, out outPointB, out outSeparatingAxis);
		return CastShapeTriangle(inStart, inDirection, inTolerance, new ConvexShape.SupportRef(inA), ref inB, inConvexRadiusA, inConvexRadiusB, ref ioLambda, out outPointA, out outPointB, out outSeparatingAxis);
	}

	[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.NoInlining)]
	[System.Runtime.CompilerServices.SkipLocalsInit]
	private bool CastShapeTriangle<A>(Mat44Arg inStart, Vec3Arg inDirection, float inTolerance, A inA, ref TriangleConvexSupport inB, float inConvexRadiusA, float inConvexRadiusB, ref float ioLambda, out Vec3 outPointA, out Vec3 outPointB, out Vec3 outSeparatingAxis)
		where A : struct, ISupport
	{
		outPointA = default;
		outPointB = default;
		outSeparatingAxis = default;

		float tolerance_sq = Square(inTolerance);

		// Calculate how close A and B (without their convex radius) need to be to each other in order for us to consider this a collision
		float sum_convex_radius = inConvexRadiusA + inConvexRadiusB;

		// Transform the shape to be cast to the starting position
		// Port: TransformedConvexObject<A> held as two Mat44 locals (the transform and its transposed 3x3, see its constructor) so they stay in registers
		Mat44 transform_a = inStart;
		Mat44 transform_a_transposed = inStart.Transposed3x3();

		// Reset state
		mNumPoints = 0;

		float lambda = 0.0f;
		Vec3 x = Vec3.sZero(); // Since A is already transformed we can start the cast from zero
		Vec3 v = -inB.GetSupport(Vec3.sZero()) + transform_a.Multiply(inA.GetSupport(transform_a_transposed.Multiply3x3(Vec3.sZero()))); // See CastRay: v = x - inA.GetSupport(Vec3::sZero()) where inA is the Minkowski difference inB - transformed A (see CastShape above) and x is zero
		float v_len_sq = FLT_MAX;
		bool allow_restart = false;

		// Keeps track of separating axis of the previous iteration.
		// Initialized at zero as we don't know if our first v is actually a separating axis.
		Vec3 prev_v = Vec3.sZero();

		for (;;)
		{

			// Calculate the minkowski difference inB - inA
			// inA is moving, so we need to add the back side of inB to the front side of inA
			// Keep the support points on A and B separate so that in the end we can calculate a contact point
			Vec3 p = transform_a.Multiply(inA.GetSupport(transform_a_transposed.Multiply3x3(-v)));
			Vec3 q = inB.GetSupport(v);
			Vec3 w = x - (q - p);


			// Difference from article to this code:
			// We did not include the convex radius in p and q in order to be able to calculate a good separating axis at the end of the algorithm.
			// However when moving forward along inDirection we do need to take this into account so that we keep A and B separated by the sum of their convex radii.
			// From p we have to subtract: inConvexRadiusA * v / |v|
			// To q we have to add: inConvexRadiusB * v / |v|
			// This means that to w we have to add: -(inConvexRadiusA + inConvexRadiusB) * v / |v|
			// So to v . w we have to add: v . (-(inConvexRadiusA + inConvexRadiusB) * v / |v|) = -(inConvexRadiusA + inConvexRadiusB) * |v|
			float v_dot_w = v.Dot(w) - sum_convex_radius * v.Length();
			if (v_dot_w > 0.0f)
			{
				// If ray and normal are in the same direction, we've passed A and there's no collision
				float v_dot_r = v.Dot(inDirection);
				if (v_dot_r >= -1.0e-18f) // Instead of checking >= 0, check with epsilon as we don't want the division below to overflow to infinity as it can cause a float exception
					return false;

				// Update the lower bound for lambda
				float delta = v_dot_w / v_dot_r;
				float old_lambda = lambda;
				lambda -= delta;

				// If lambda didn't change, we cannot converge any further and we assume a hit
				if (old_lambda == lambda)
					break;

				// If lambda is bigger or equal than max, we don't have a hit
				if (lambda >= ioLambda)
					return false;

				// Update x to new closest point on the ray
				x = lambda * inDirection;

				// We've shifted x, so reset v_len_sq so that it is not used as early out when GetClosest returns false
				v_len_sq = FLT_MAX;

				// Now that we've moved, we know that A and B are not intersecting at lambda = 0, so we can update our tolerance to stop iterating
				// as soon as A and B are inConvexRadiusA + inConvexRadiusB apart
				tolerance_sq = Square(inTolerance + sum_convex_radius);

				// We allow rebuilding the simplex once after x changes because the simplex was built
				// for another x and numerical round off builds up as you keep adding points to an
				// existing simplex
				allow_restart = true;
			}

			// Add p to set P, q to set Q: P = P U {p}, Q = Q U {q}
			At(ref mP, mNumPoints) = p;
			At(ref mQ, mNumPoints) = q;
			++mNumPoints;

			// Calculate Y = {x} - (Q - P)
			for (int i = 0; i < mNumPoints; ++i)
				At(ref mY, i) = x - (At(ref mQ, i) - At(ref mP, i));

			// Determine the new closest point from Y to origin
			uint32 set = 0;						// Set of points that form the new simplex
			if (!GetClosestForCast(v_len_sq, ref v, ref v_len_sq, ref set, false))
			{

				// Only allow 1 restart, if we still can't get a closest point
				// we're so close that we return this as a hit
				if (!allow_restart)
				{
					// The last support point did not produce a closer simplex, remove it so that
					// the contact points are calculated from the previous valid simplex.
					--mNumPoints;
					break;
				}

				// If we fail to converge, we start again with the last point as simplex
				allow_restart = false;
				mP[0] = p;
				mQ[0] = q;
				mNumPoints = 1;
				v = x - q;
				v_len_sq = FLT_MAX;
				continue;
			}
			else if (set == 0xf)
			{

				// We're inside the tetrahedron, we have a hit (verify that length of v is 0)
				JPH.Assert(v_len_sq == 0.0f);
				break;
			}

			// Update the points P and Q to form the new simplex
			// Note: We're not updating Y as Y will shift with x so we have to calculate it every iteration
			UpdatePointSetPQ(set);

			// Check if A and B are touching according to our tolerance
			if (v_len_sq <= tolerance_sq)
			{
				break;
			}

			// Store our v to return as separating axis
			prev_v = v;
		}

		CalculateCastContactPoints(x, lambda, v, inConvexRadiusA, inConvexRadiusB, out outPointA, out outPointB);

		// Store separating axis, in case we have a convex radius we can just return v,
		// otherwise v will be very small and we resort to returning previous v as an approximation.
		outSeparatingAxis = sum_convex_radius > 0.0f ? -v : -prev_v;

		// Store hit fraction
		ioLambda = lambda;
		return true;
	}


	// Perf: the source's `Vec3 mY[4]` are fixed-size arrays inside the object; they were Vec3[] (three heap arrays per GJKClosestPoint,
	// which is constructed for every collision test). An inline array keeps them inside the object as in the source.
	[System.Runtime.CompilerServices.InlineArray(4)]
	private struct Vec3_Array4 { private Vec3 mElement0; }

	/// <summary>Support points on A - B</summary>
	private Vec3_Array4 mY;
	/// <summary>Support point on A</summary>
	private Vec3_Array4 mP;
	/// <summary>Support point on B</summary>
	private Vec3_Array4 mQ;
	/// <summary>Number of points in mY, mP and mQ that are valid</summary>
	private int mNumPoints = 0;

}
