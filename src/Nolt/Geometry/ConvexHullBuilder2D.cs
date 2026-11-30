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
	/// <summary>
	/// Constructor
	/// </summary>
	/// <param name="positions">Positions used to make the hull. Uses X and Y component of Vec3 only!</param>
	public ConvexHullBuilder2D(List<Vec3> positions)
	{
		_positions = positions;
	}

	/// <summary>
	/// Destructor
	/// </summary>
	public void Dispose() => FreeEdges();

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
	/// Any points that are closer to the hull than tolerance will be discarded
	/// </summary>
	/// <param name="idx1">The indices to use as initial hull (in any order)</param>
	/// <param name="idx2">The indices to use as initial hull (in any order)</param>
	/// <param name="idx3">The indices to use as initial hull (in any order)</param>
	/// <param name="maxVertices">Max vertices to allow in the hull. Specify INT_MAX if there is no limit.</param>
	/// <param name="tolerance">Max distance that a point is allowed to be outside of the hull</param>
	/// <param name="outEdges">On success this will contain the list of indices that form the hull (counter clockwise)</param>
	/// <returns>Status code that reports if the hull was created or not</returns>
	public EResult Initialize(int idx1, int idx2, int idx3, int maxVertices, float tolerance, ref List<int> outEdges)
	{
		// Clear any leftovers
		FreeEdges();
		outEdges.Clear();

		// Reset flag
		EResult result = EResult.Success;

		// Determine a suitable tolerance for detecting that points are colinear
		// Formula as per: Implementing Quickhull - Dirk Gregorius.
		Vec3 vmax = Vec3.Zero();
		foreach (Vec3 v in _positions)
			vmax = Vec3.Max(vmax, v.Abs());
		float colinearToleranceSq = Square(2.0f * FLT_EPSILON * (vmax.GetX() + vmax.GetY()));

		// Increase desired tolerance if accuracy doesn't allow it
		float toleranceSq = (colinearToleranceSq < Square(tolerance) ? Square(tolerance) : colinearToleranceSq);

		// Start with the initial indices in counter clockwise order
		float z = (_positions[idx2] - _positions[idx1]).Cross(_positions[idx3] - _positions[idx1]).GetZ();
		if (z < 0.0f)
			(idx1, idx2) = (idx2, idx1);

		// Create and link edges
		Edge e1 = new(idx1);
		Edge e2 = new(idx2);
		Edge e3 = new(idx3);
		e1.NextEdge = e2;
		e1.PrevEdge = e3;
		e2.NextEdge = e3;
		e2.PrevEdge = e1;
		e3.NextEdge = e1;
		e3.PrevEdge = e2;
		_firstEdge = e1;
		_numEdges = 3;

		// Build the initial conflict lists
		List<Edge> edges = [e1, e2, e3];
		foreach (Edge edge in edges)
			edge.CalculateNormalAndCenter(CollectionsMarshal.AsSpan(_positions));
		for (int idx = 0; idx < (int)_positions.Count; ++idx)
			if (idx != idx1 && idx != idx2 && idx != idx3)
				AssignPointToEdge(idx, edges);

#if JPH_ENABLE_ASSERTS
		ValidateEdges();
#endif

		// Add the remaining points to the hull
		for (;;)
		{
			// Check if we've reached the max amount of vertices that are allowed
			if (_numEdges >= maxVertices)
			{
				result = EResult.MaxVerticesReached;
				break;
			}

			// Find the edge with the furthest point on it
			Edge? edgeWithFurthestPoint = null;
			float furthestDistSq = 0.0f;
			Edge? edge = _firstEdge;
			do
			{
				if (edge.FurthestPointDistanceSq > furthestDistSq)
				{
					furthestDistSq = edge.FurthestPointDistanceSq;
					edgeWithFurthestPoint = edge;
				}
				edge = edge.NextEdge;
			} while (edge != _firstEdge);

			// If there is none closer than our tolerance value, we're done
			if (edgeWithFurthestPoint == null || furthestDistSq < toleranceSq)
				break;

			// Take the furthest point
			int furthestPointIdx = edgeWithFurthestPoint.ConflictList[^1];
			edgeWithFurthestPoint.ConflictList.RemoveAt(edgeWithFurthestPoint.ConflictList.Count - 1);
			Vec3 furthestPoint = _positions[furthestPointIdx];

			// Find the horizon of edges that need to be removed
			Edge firstEdge = edgeWithFurthestPoint;
			do
			{
				Edge prev = firstEdge.PrevEdge;
				if (!prev.IsFacing(furthestPoint))
					break;
				firstEdge = prev;
			} while (firstEdge != edgeWithFurthestPoint);

			Edge lastEdge = edgeWithFurthestPoint;
			do
			{
				Edge next = lastEdge.NextEdge;
				if (!next.IsFacing(furthestPoint))
					break;
				lastEdge = next;
			} while (lastEdge != edgeWithFurthestPoint);

			// Create new edges
			e1 = new Edge(firstEdge.StartIdx);
			e2 = new Edge(furthestPointIdx);
			e1.NextEdge = e2;
			e1.PrevEdge = firstEdge.PrevEdge;
			e2.PrevEdge = e1;
			e2.NextEdge = lastEdge.NextEdge;
			e1.PrevEdge.NextEdge = e1;
			e2.NextEdge.PrevEdge = e2;
			_firstEdge = e1; // We could delete _firstEdge so just update it to the newly created edge
			_numEdges += 2;

			// Calculate normals
			List<Edge> newEdges = [e1, e2];
			foreach (Edge newEdge in newEdges)
				newEdge.CalculateNormalAndCenter(CollectionsMarshal.AsSpan(_positions));

			// Delete the old edges
			for (;;)
			{
				Edge next = firstEdge.NextEdge;

				// Redistribute points in conflict list
				foreach (int idx in firstEdge.ConflictList)
					AssignPointToEdge(idx, newEdges);

				// Delete the old edge
				--_numEdges;

				if (firstEdge == lastEdge)
					break;
				firstEdge = next;
			}

#if JPH_ENABLE_ASSERTS
			ValidateEdges();
#endif
		}

		// Convert the edge list to a list of indices
		outEdges.EnsureCapacity(_numEdges);
		{
			Edge edge = _firstEdge;
			do
			{
				outEdges.Add(edge.StartIdx);
				edge = edge.NextEdge;
			} while (edge != _firstEdge);
		}

		return result;
	}

	private void FreeEdges()
	{
		if (_firstEdge == null)
			return;

		Edge? edge = _firstEdge;
		do
		{
			Edge next = edge.NextEdge;
			edge = next;
		} while (edge != _firstEdge);

		_firstEdge = null;
		_numEdges = 0;
	}

	/// <summary>
	/// Assigns a position to one of the supplied edges based on which edge is closest.
	/// </summary>
	/// <param name="positionIdx">Index of the position to add</param>
	/// <param name="edges">List of edges to consider</param>
	private void AssignPointToEdge(int positionIdx, List<Edge> edges)
	{
		Vec3 point = _positions[positionIdx];

		Edge? bestEdge = null;
		float bestDistSq = 0.0f;

		// Test against all edges
		foreach (Edge edge in edges)
		{
			// Determine distance to edge
			float dot = edge.Normal.Dot(point - edge.Center);
			if (dot > 0.0f)
			{
				float distSq = dot * dot / edge.Normal.LengthSq();
				if (distSq > bestDistSq)
				{
					bestEdge = edge;
					bestDistSq = distSq;
				}
			}
		}

		// If this point is in front of the edge, add it to the conflict list
		if (bestEdge != null)
		{
			if (bestDistSq > bestEdge.FurthestPointDistanceSq)
			{
				// This point is further away than any others, update the distance and add point as last point
				bestEdge.FurthestPointDistanceSq = bestDistSq;
				bestEdge.ConflictList.Add(positionIdx);
			}
			else
			{
				// Not the furthest point, add it as the before last point
				bestEdge.ConflictList.Insert(bestEdge.ConflictList.Count - 1, positionIdx);
			}
		}
	}

#if JPH_ENABLE_ASSERTS
	/// <summary>
	/// Validate that the edge structure is intact
	/// </summary>
	private void ValidateEdges()
	{
		if (_firstEdge == null)
		{
			JPH.Assert(_numEdges == 0);
			return;
		}

		int count = 0;

		Edge? edge = _firstEdge;
		do
		{
			// Validate connectivity
			JPH.Assert(edge.NextEdge.PrevEdge == edge);
			JPH.Assert(edge.PrevEdge.NextEdge == edge);

			++count;
			edge = edge.NextEdge;
		} while (edge != _firstEdge);

		// Validate that count matches
		JPH.Assert(count == _numEdges);
	}
#endif // JPH_ENABLE_ASSERTS


	/// <summary>
	/// Linked list of edges
	/// </summary>
	private class Edge
	{
		/// <summary>
		/// Constructor
		/// </summary>
		public Edge(int startIdx)
		{
			StartIdx = startIdx;
		}

		/// <summary>
		/// Calculate the center of the edge and the edge normal
		/// </summary>
		public void CalculateNormalAndCenter(ReadOnlySpan<Vec3> positions)
		{
			Vec3 p1 = positions[StartIdx];
			Vec3 p2 = positions[NextEdge.StartIdx];

			// Center of edge
			Center = 0.5f * (p1 + p2);

			// Create outward pointing normal.
			// We have two choices for the normal (which satisfies normal . edge = 0):
			// normal1 = (-edge.y, edge.x, 0)
			// normal2 = (edge.y, -edge.x, 0)
			// We want (normal x edge).z > 0 so that the normal points out of the polygon. Only normal2 satisfies this condition.
			Vec3 edge = p2 - p1;
			Normal = new Vec3(edge.GetY(), -edge.GetX(), 0);
		}

		/// <summary>
		/// Check if this edge is facing position
		/// </summary>
		public bool IsFacing(Vec3 position) => Normal.Dot(position - Center) > 0.0f;

		/// <summary>
		/// Normal of the edge (not normalized)
		/// </summary>
		public Vec3 Normal;

		/// <summary>
		/// Center of the edge
		/// </summary>
		public Vec3 Center;

		/// <summary>
		/// Positions associated with this edge (that are closest to this edge). Last entry is the one furthest away from the edge, remainder is unsorted.
		/// </summary>
		public List<int> ConflictList = new();

		/// <summary>
		/// Previous edge in circular list
		/// </summary>
		public Edge? PrevEdge = null;

		/// <summary>
		/// Next edge in circular list
		/// </summary>
		public Edge? NextEdge = null;

		/// <summary>
		/// Position index of start of this edge
		/// </summary>
		public int StartIdx;

		/// <summary>
		/// Squared distance of furthest point from the conflict list to the edge
		/// </summary>
		public float FurthestPointDistanceSq = 0.0f;
	}

	/// <summary>
	/// List of positions (some of them are part of the hull)
	/// </summary>
	private readonly List<Vec3> _positions;

	/// <summary>
	/// First edge of the hull
	/// </summary>
	private Edge? _firstEdge = null;

	/// <summary>
	/// Number of edges in hull
	/// </summary>
	private int _numEdges = 0;
}
