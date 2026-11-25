// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

//#define JPH_CONVEX_BUILDER_2D_DEBUG

namespace Nolt;

/// <summary>
/// A convex hull builder that tries to create 2D hulls as accurately as possible. Used for offline processing.
/// </summary>
public class ConvexHullBuilder2D : IDisposable
{
	public ConvexHullBuilder2D(ConvexHullBuilder2D inRHS)
	{
		mPositions = inRHS.mPositions;
		mFirstEdge = inRHS.mFirstEdge;
		mNumEdges = inRHS.mNumEdges;
	}

	// using Positions = Array<Vec3>;
	// using Edges = Array<int>;

	/// <summary>
	/// Constructor
	/// @param inPositions Positions used to make the hull. Uses X and Y component of Vec3 only!
	/// </summary>
	public ConvexHullBuilder2D(List<Vec3> inPositions)
	{
		mPositions = inPositions;
	}

	// PORT-TODO(destructor): ~ConvexHullBuilder2D body (FreeEdges) is now Dispose(); callers must dispose
	/// <summary>
	/// Destructor
	/// </summary>
	public void Dispose()
	{
		FreeEdges();
	}

	/// <summary>
	/// Result enum that indicates how the hull got created
	/// </summary>
	public enum EResult
	{
		/// <summary>
		/// Hull building finished successfully
		/// </summary>
		Success,

		/// <summary>
		/// Hull building finished successfully, but the desired accuracy was not reached because the max vertices limit was reached
		/// </summary>
		MaxVerticesReached,
	}

	/// <summary>
	/// Takes all positions as provided by the constructor and use them to build a hull
	/// Any points that are closer to the hull than inTolerance will be discarded
	/// @param inIdx1 , inIdx2 , inIdx3 The indices to use as initial hull (in any order)
	/// @param inMaxVertices Max vertices to allow in the hull. Specify INT_MAX if there is no limit.
	/// @param inTolerance Max distance that a point is allowed to be outside of the hull
	/// @param outEdges On success this will contain the list of indices that form the hull (counter clockwise)
	/// @return Status code that reports if the hull was created or not
	/// </summary>
	public EResult Initialize(int inIdx1, int inIdx2, int inIdx3, int inMaxVertices, float inTolerance, ref List<int> outEdges)
	{
		// Clear any leftovers
		FreeEdges();
		outEdges.Clear();

		// Reset flag
		EResult result = EResult.Success;

		// Determine a suitable tolerance for detecting that points are colinear
		// Formula as per: Implementing Quickhull - Dirk Gregorius.
		Vec3 vmax = Vec3.sZero();
		foreach (Vec3 v in mPositions)
			vmax = Vec3.sMax(vmax, v.Abs());
		float colinear_tolerance_sq = Square(2.0f * FLT_EPSILON * (vmax.GetX() + vmax.GetY()));

		// Increase desired tolerance if accuracy doesn't allow it
		float tolerance_sq = (colinear_tolerance_sq < Square(inTolerance) ? Square(inTolerance) : colinear_tolerance_sq);

		// Start with the initial indices in counter clockwise order
		float z = (mPositions[inIdx2] - mPositions[inIdx1]).Cross(mPositions[inIdx3] - mPositions[inIdx1]).GetZ();
		if (z < 0.0f)
			(inIdx1, inIdx2) = (inIdx2, inIdx1);

		// Create and link edges
		Edge e1 = new Edge(inIdx1);
		Edge e2 = new Edge(inIdx2);
		Edge e3 = new Edge(inIdx3);
		e1.mNextEdge = e2;
		e1.mPrevEdge = e3;
		e2.mNextEdge = e3;
		e2.mPrevEdge = e1;
		e3.mNextEdge = e1;
		e3.mPrevEdge = e2;
		mFirstEdge = e1;
		mNumEdges = 3;

		// Build the initial conflict lists
		List<Edge> edges = [e1, e2, e3];
		foreach (Edge edge in edges)
			edge.CalculateNormalAndCenter(CollectionsMarshal.AsSpan(mPositions));
		for (int idx = 0; idx < (int)mPositions.Count; ++idx)
			if (idx != inIdx1 && idx != inIdx2 && idx != inIdx3)
				AssignPointToEdge(idx, edges);

#if JPH_ENABLE_ASSERTS
		ValidateEdges();
#endif

		// Add the remaining points to the hull
		for (;;)
		{
			// Check if we've reached the max amount of vertices that are allowed
			if (mNumEdges >= inMaxVertices)
			{
				result = EResult.MaxVerticesReached;
				break;
			}

			// Find the edge with the furthest point on it
			Edge? edge_with_furthest_point = null;
			float furthest_dist_sq = 0.0f;
			Edge? edge = mFirstEdge;
			do
			{
				if (edge.mFurthestPointDistanceSq > furthest_dist_sq)
				{
					furthest_dist_sq = edge.mFurthestPointDistanceSq;
					edge_with_furthest_point = edge;
				}
				edge = edge.mNextEdge;
			} while (edge != mFirstEdge);

			// If there is none closer than our tolerance value, we're done
			if (edge_with_furthest_point == null || furthest_dist_sq < tolerance_sq)
				break;

			// Take the furthest point
			int furthest_point_idx = edge_with_furthest_point.mConflictList[^1];
			edge_with_furthest_point.mConflictList.RemoveAt(edge_with_furthest_point.mConflictList.Count - 1);
			Vec3 furthest_point = mPositions[furthest_point_idx];

			// Find the horizon of edges that need to be removed
			Edge first_edge = edge_with_furthest_point;
			do
			{
				Edge prev = first_edge.mPrevEdge;
				if (!prev.IsFacing(furthest_point))
					break;
				first_edge = prev;
			} while (first_edge != edge_with_furthest_point);

			Edge last_edge = edge_with_furthest_point;
			do
			{
				Edge next = last_edge.mNextEdge;
				if (!next.IsFacing(furthest_point))
					break;
				last_edge = next;
			} while (last_edge != edge_with_furthest_point);

			// Create new edges
			e1 = new Edge(first_edge.mStartIdx);
			e2 = new Edge(furthest_point_idx);
			e1.mNextEdge = e2;
			e1.mPrevEdge = first_edge.mPrevEdge;
			e2.mPrevEdge = e1;
			e2.mNextEdge = last_edge.mNextEdge;
			e1.mPrevEdge.mNextEdge = e1;
			e2.mNextEdge.mPrevEdge = e2;
			mFirstEdge = e1; // We could delete mFirstEdge so just update it to the newly created edge
			mNumEdges += 2;

			// Calculate normals
			List<Edge> new_edges = [e1, e2];
			foreach (Edge new_edge in new_edges)
				new_edge.CalculateNormalAndCenter(CollectionsMarshal.AsSpan(mPositions));

			// Delete the old edges
			for (;;)
			{
				Edge next = first_edge.mNextEdge;

				// Redistribute points in conflict list
				foreach (int idx in first_edge.mConflictList)
					AssignPointToEdge(idx, new_edges);

				// Delete the old edge
				--mNumEdges;

				if (first_edge == last_edge)
					break;
				first_edge = next;
			}

#if JPH_ENABLE_ASSERTS
			ValidateEdges();
#endif
		}

		// Convert the edge list to a list of indices
		outEdges.EnsureCapacity(mNumEdges);
		{
			Edge edge = mFirstEdge;
			do
			{
				outEdges.Add(edge.mStartIdx);
				edge = edge.mNextEdge;
			} while (edge != mFirstEdge);
		}

		return result;
	}

	private void FreeEdges()
	{
		if (mFirstEdge == null)
			return;

		Edge? edge = mFirstEdge;
		do
		{
			Edge next = edge.mNextEdge;
			edge = next;
		} while (edge != mFirstEdge);

		mFirstEdge = null;
		mNumEdges = 0;
	}

	/// <summary>
	/// Assigns a position to one of the supplied edges based on which edge is closest.
	/// @param inPositionIdx Index of the position to add
	/// @param inEdges List of edges to consider
	/// </summary>
	private void AssignPointToEdge(int inPositionIdx, List<Edge> inEdges)
	{
		Vec3 point = mPositions[inPositionIdx];

		Edge? best_edge = null;
		float best_dist_sq = 0.0f;

		// Test against all edges
		foreach (Edge edge in inEdges)
		{
			// Determine distance to edge
			float dot = edge.mNormal.Dot(point - edge.mCenter);
			if (dot > 0.0f)
			{
				float dist_sq = dot * dot / edge.mNormal.LengthSq();
				if (dist_sq > best_dist_sq)
				{
					best_edge = edge;
					best_dist_sq = dist_sq;
				}
			}
		}

		// If this point is in front of the edge, add it to the conflict list
		if (best_edge != null)
		{
			if (best_dist_sq > best_edge.mFurthestPointDistanceSq)
			{
				// This point is further away than any others, update the distance and add point as last point
				best_edge.mFurthestPointDistanceSq = best_dist_sq;
				best_edge.mConflictList.Add(inPositionIdx);
			}
			else
			{
				// Not the furthest point, add it as the before last point
				best_edge.mConflictList.Insert(best_edge.mConflictList.Count - 1, inPositionIdx);
			}
		}
	}

#if JPH_ENABLE_ASSERTS
	/// <summary>
	/// Validate that the edge structure is intact
	/// </summary>
	private void ValidateEdges()
	{
		if (mFirstEdge == null)
		{
			JPH.Assert(mNumEdges == 0);
			return;
		}

		int count = 0;

		Edge? edge = mFirstEdge;
		do
		{
			// Validate connectivity
			JPH.Assert(edge.mNextEdge.mPrevEdge == edge);
			JPH.Assert(edge.mPrevEdge.mNextEdge == edge);

			++count;
			edge = edge.mNextEdge;
		} while (edge != mFirstEdge);

		// Validate that count matches
		JPH.Assert(count == mNumEdges);
	}
#endif // JPH_ENABLE_ASSERTS

	// using ConflictList = Array<int>;

	/// <summary>
	/// Linked list of edges
	/// </summary>
	private class Edge
	{
		/// <summary>
		/// Constructor
		/// </summary>
		public Edge(int inStartIdx)
		{
			mStartIdx = inStartIdx;
		}

		public Edge(Edge inRHS)
		{
			mNormal = inRHS.mNormal;
			mCenter = inRHS.mCenter;
			mConflictList = new List<int>(inRHS.mConflictList);
			mPrevEdge = inRHS.mPrevEdge;
			mNextEdge = inRHS.mNextEdge;
			mStartIdx = inRHS.mStartIdx;
			mFurthestPointDistanceSq = inRHS.mFurthestPointDistanceSq;
		}

		/// <summary>
		/// Calculate the center of the edge and the edge normal
		/// </summary>
		public void CalculateNormalAndCenter(ReadOnlySpan<Vec3> inPositions)
		{
			Vec3 p1 = inPositions[mStartIdx];
			Vec3 p2 = inPositions[mNextEdge.mStartIdx];

			// Center of edge
			mCenter = 0.5f * (p1 + p2);

			// Create outward pointing normal.
			// We have two choices for the normal (which satisfies normal . edge = 0):
			// normal1 = (-edge.y, edge.x, 0)
			// normal2 = (edge.y, -edge.x, 0)
			// We want (normal x edge).z > 0 so that the normal points out of the polygon. Only normal2 satisfies this condition.
			Vec3 edge = p2 - p1;
			mNormal = new Vec3(edge.GetY(), -edge.GetX(), 0);
		}

		/// <summary>
		/// Check if this edge is facing inPosition
		/// </summary>
		public bool IsFacing(Vec3Arg inPosition)
		{
			return mNormal.Dot(inPosition - mCenter) > 0.0f;
		}

		/// <summary>
		/// Normal of the edge (not normalized)
		/// </summary>
		public Vec3 mNormal;

		/// <summary>
		/// Center of the edge
		/// </summary>
		public Vec3 mCenter;

		/// <summary>
		/// Positions associated with this edge (that are closest to this edge). Last entry is the one furthest away from the edge, remainder is unsorted.
		/// </summary>
		public List<int> mConflictList = new List<int>();

		/// <summary>
		/// Previous edge in circular list
		/// </summary>
		public Edge? mPrevEdge = null;

		/// <summary>
		/// Next edge in circular list
		/// </summary>
		public Edge? mNextEdge = null;

		/// <summary>
		/// Position index of start of this edge
		/// </summary>
		public int mStartIdx;

		/// <summary>
		/// Squared distance of furthest point from the conflict list to the edge
		/// </summary>
		public float mFurthestPointDistanceSq = 0.0f;
	}

	/// <summary>
	/// List of positions (some of them are part of the hull)
	/// </summary>
	private List<Vec3> mPositions;

	/// <summary>
	/// First edge of the hull
	/// </summary>
	private Edge? mFirstEdge = null;

	/// <summary>
	/// Number of edges in hull
	/// </summary>
	private int mNumEdges = 0;
}
