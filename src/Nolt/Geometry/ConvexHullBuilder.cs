// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Runtime.CompilerServices;

namespace Nolt;

//#define JPH_CONVEX_BUILDER_DEBUG
//#define JPH_CONVEX_BUILDER_DUMP_SHAPE

/// <summary>
/// A convex hull builder that tries to create hulls as accurately as possible. Used for offline processing.
/// </summary>
public class ConvexHullBuilder : IDisposable
{
	// Forward declare
	// class Face;

	/// <summary>
	/// Class that holds the information of an edge
	/// </summary>
	public class Edge
	{
		/// <summary>
		/// Constructor
		/// </summary>
		public Edge(Face face, int startIdx)
		{
			mFace = face;
			mStartIdx = startIdx;
		}

		/// <summary>
		/// Get the previous edge
		/// </summary>
		public Edge GetPreviousEdge()
		{
			Edge prevEdge = this;
			while (prevEdge.mNextEdge != this)
				prevEdge = prevEdge.mNextEdge;
			return prevEdge;
		}

		/// <summary>
		/// Face that this edge belongs to
		/// </summary>
		public Face mFace;
		/// <summary>
		/// Next edge of this face
		/// </summary>
		public Edge mNextEdge = null;
		/// <summary>
		/// Edge that this edge is connected to
		/// </summary>
		public Edge mNeighbourEdge = null;
		/// <summary>
		/// Vertex index in mPositions that indicates the start vertex of this edge
		/// </summary>
		public int mStartIdx;
	}

	// using ConflictList = Array<int>;

	/// <summary>
	/// Class that holds the information of one face
	/// </summary>
	public class Face : IDisposable
	{
		/// <summary>
		/// Destructor
		/// </summary>
		public void Dispose()
		{
			// Free all edges
			Edge e = mFirstEdge;
			if (e != null)
			{
				do
				{
					Edge next = e.mNextEdge;
					e = next;
				} while (e != mFirstEdge);
			}
		}

		/// <summary>
		/// Initialize a face with three indices
		/// </summary>
		public void Initialize(int idx0, int idx1, int idx2, ReadOnlySpan<Vec3> positions)
		{
			JPH.Assert(mFirstEdge == null);
			JPH.Assert(idx0 != idx1 && idx0 != idx2 && idx1 != idx2);

			// Create 3 edges
			Edge e0 = new(this, idx0);
			Edge e1 = new(this, idx1);
			Edge e2 = new(this, idx2);

			// Link edges
			e0.mNextEdge = e1;
			e1.mNextEdge = e2;
			e2.mNextEdge = e0;
			mFirstEdge = e0;

			CalculateNormalAndCentroid(positions);
		}

		/// <summary>
		/// Calculates the centroid and normal for this face
		/// </summary>
		public void CalculateNormalAndCentroid(ReadOnlySpan<Vec3> positions)
		{
			// Get point that we use to construct a triangle fan
			Edge e = mFirstEdge;
			Vec3 y0 = positions[e.mStartIdx];

			// Get the 2nd point
			e = e.mNextEdge;
			Vec3 y1 = positions[e.mStartIdx];

			// Start accumulating the centroid
			mCentroid = y0 + y1;
			int n = 2;

			// Start accumulating the normal
			mNormal = Vec3.sZero();

			// Loop over remaining edges accumulating normals in a triangle fan fashion
			for (e = e.mNextEdge; e != mFirstEdge; e = e.mNextEdge)
			{
				// Get the 3rd point
				Vec3 y2 = positions[e.mStartIdx];

				// Calculate edges (counter clockwise)
				Vec3 e0 = y1 - y0;
				Vec3 e1 = y2 - y1;
				Vec3 e2 = y0 - y2;

				// The best normal is calculated by using the two shortest edges
				// See: https://box2d.org/posts/2014/01/troublesome-triangle/
				// The difference in normals is most pronounced when one edge is much smaller than the others (in which case the others must have roughly the same length).
				// Therefore we can suffice by just picking the shortest from 2 edges and use that with the 3rd edge to calculate the normal.
				// We first check which of the edges is shorter: e1 or e2
				UVec4 e1ShorterThanE2 = Vec4.sLess(e1.DotV4(e1), e2.DotV4(e2));

				// We calculate both normals and then select the one that had the shortest edge for our normal (this avoids branching)
				Vec3 normalE01 = e0.Cross(e1);
				Vec3 normalE02 = e2.Cross(e0);
				mNormal += Vec3.sSelect(normalE02, normalE01, e1ShorterThanE2);

				// Accumulate centroid
				mCentroid += y2;
				n++;

				// Update y1 for next triangle
				y1 = y2;
			}

			// Finalize centroid
			mCentroid /= (float)n;
		}

		/// <summary>
		/// Check if face inFace is facing inPosition
		/// </summary>
		public bool IsFacing(Vec3Arg position)
		{
			JPH.Assert(!mRemoved);
			return mNormal.Dot(position - mCentroid) > 0.0f;
		}

		/// <summary>
		/// Normal of this face, length is 2 times area of face
		/// </summary>
		public Vec3 mNormal;
		/// <summary>
		/// Center of the face
		/// </summary>
		public Vec3 mCentroid;
		/// <summary>
		/// Positions associated with this edge (that are closest to this edge). The last position in the list is the point that is furthest away from the face.
		/// </summary>
		public List<int> mConflictList = new();
		/// <summary>
		/// First edge of this face
		/// </summary>
		public Edge mFirstEdge = null;
		/// <summary>
		/// Squared distance of furthest point from the conflict list to the face
		/// </summary>
		public float mFurthestPointDistanceSq = 0.0f;
		/// <summary>
		/// Flag that indicates that face has been removed (face will be freed later)
		/// </summary>
		public bool mRemoved = false;
	}

	// Typedefs
	// using Positions = Array<Vec3>;
	// using Faces = Array<Face *>;

	/// <summary>
	/// Constructor
	/// </summary>
	public ConvexHullBuilder(List<Vec3> positions)
	{
		_positions = positions;
	}

	/// <summary>
	/// Destructor
	/// </summary>
	public void Dispose() => FreeFaces();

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
		/// <summary>
		/// Too few points to create a hull
		/// </summary>
		TooFewPoints,
		/// <summary>
		/// Too few faces in the created hull (signifies precision errors during building)
		/// </summary>
		TooFewFaces,
		/// <summary>
		/// Degenerate hull detected
		/// </summary>
		Degenerate,
	}

	/// <summary>
	/// Takes all positions as provided by the constructor and use them to build a hull
	/// Any points that are closer to the hull than inTolerance will be discarded
	/// @param inMaxVertices Max vertices to allow in the hull. Specify INT_MAX if there is no limit.
	/// @param inTolerance Max distance that a point is allowed to be outside of the hull
	/// @param outError Error message when building fails
	/// @return Status code that reports if the hull was created or not
	/// </summary>
	public EResult Initialize(int maxVertices, float tolerance, out string error)
	{
		error = default;

		// Free the faces possibly left over from an earlier hull
		FreeFaces();

		// Test that we have at least 3 points
		if (_positions.Count < 3)
		{
			error = "Need at least 3 points to make a hull";
			return EResult.TooFewPoints;
		}

		// Determine a suitable tolerance for detecting that points are coplanar
		float coplanarToleranceSq = Square(DetermineCoplanarDistance());

		// Increase desired tolerance if accuracy doesn't allow it
		float toleranceSq = (coplanarToleranceSq < Square(tolerance) ? Square(tolerance) : coplanarToleranceSq);

		// Find point furthest from the origin
		int idx1 = -1;
		float maxDistSq = -1.0f;
		for (int i = 0; i < (int)_positions.Count; ++i)
		{
			float distSq = _positions[i].LengthSq();
			if (distSq > maxDistSq)
			{
				maxDistSq = distSq;
				idx1 = i;
			}
		}
		JPH.Assert(idx1 >= 0);

		// Find point that is furthest away from this point
		int idx2 = -1;
		maxDistSq = -1.0f;
		for (int i = 0; i < (int)_positions.Count; ++i)
			if (i != idx1)
			{
				float distSq = (_positions[i] - _positions[idx1]).LengthSq();
				if (distSq > maxDistSq)
				{
					maxDistSq = distSq;
					idx2 = i;
				}
			}
		JPH.Assert(idx2 >= 0);

		// Find point that forms the biggest triangle
		int idx3 = -1;
		float bestTriangleAreaSq = -1.0f;
		for (int i = 0; i < (int)_positions.Count; ++i)
			if (i != idx1 && i != idx2)
			{
				float triangleAreaSq = (_positions[idx1] - _positions[i]).Cross(_positions[idx2] - _positions[i]).LengthSq();
				if (triangleAreaSq > bestTriangleAreaSq)
				{
					bestTriangleAreaSq = triangleAreaSq;
					idx3 = i;
				}
			}
		JPH.Assert(idx3 >= 0);
		if (bestTriangleAreaSq < cMinTriangleAreaSq)
		{
			error = "Could not find a suitable initial triangle because its area was too small";
			return EResult.Degenerate;
		}

		// Check if we have only 3 vertices
		if (_positions.Count == 3)
		{
			// Create two triangles (back to back)
			Face t13 = CreateTriangle(idx1, idx2, idx3);
			Face t23 = CreateTriangle(idx1, idx3, idx2);

			// Link faces edges
			sLinkFace(t13.mFirstEdge, t23.mFirstEdge.mNextEdge.mNextEdge);
			sLinkFace(t13.mFirstEdge.mNextEdge, t23.mFirstEdge.mNextEdge);
			sLinkFace(t13.mFirstEdge.mNextEdge.mNextEdge, t23.mFirstEdge);


			return EResult.Success;
		}

		// Find point that forms the biggest tetrahedron
		Vec3 initialPlaneNormal = (_positions[idx2] - _positions[idx1]).Cross(_positions[idx3] - _positions[idx1]).Normalized();
		Vec3 initialPlaneCentroid = (_positions[idx1] + _positions[idx2] + _positions[idx3]) / 3.0f;
		int idx4 = -1;
		float maxDist = 0.0f;
		for (int i = 0; i < (int)_positions.Count; ++i)
			if (i != idx1 && i != idx2 && i != idx3)
			{
				float dist = (_positions[i] - initialPlaneCentroid).Dot(initialPlaneNormal);
				if (MathF.Abs(dist) > MathF.Abs(maxDist))
				{
					maxDist = dist;
					idx4 = i;
				}
			}

		// Check if the hull is coplanar
		if (Square(maxDist) <= Square(cCoplanarSlopFactor) * coplanarToleranceSq)
		{
			// First project all points in 2D space
			Vec3 base1 = initialPlaneNormal.GetNormalizedPerpendicular();
			Vec3 base2 = initialPlaneNormal.Cross(base1);
			List<Vec3> positions2d = new();
			positions2d.EnsureCapacity(_positions.Count);
			foreach (Vec3 v in _positions)
				positions2d.Add(new Vec3(base1.Dot(v), base2.Dot(v), 0.0f));

			// Build hull
			List<int> edges2d = new();
			ConvexHullBuilder2D builder2d = new(positions2d);
			ConvexHullBuilder2D.EResult result = builder2d.Initialize(idx1, idx2, idx3, maxVertices, tolerance, ref edges2d);

			// Create faces (back to back)
			Face f1 = CreateFace();
			Face f2 = CreateFace();

			// Create edges for face 1
			List<Edge> edgesF1 = new();
			edgesF1.EnsureCapacity(edges2d.Count);
			foreach (int startIdx in edges2d)
			{
				Edge edge = new(f1, startIdx);
				if (edgesF1.Count == 0)
					f1.mFirstEdge = edge;
				else
					edgesF1[^1].mNextEdge = edge;
				edgesF1.Add(edge);
			}
			edgesF1[^1].mNextEdge = f1.mFirstEdge;

			// Create edges for face 2
			List<Edge> edgesF2 = new();
			edgesF2.EnsureCapacity(edges2d.Count);
			for (int i = (int)edges2d.Count - 1; i >= 0; --i)
			{
				Edge edge = new(f2, edges2d[i]);
				if (edgesF2.Count == 0)
					f2.mFirstEdge = edge;
				else
					edgesF2[^1].mNextEdge = edge;
				edgesF2.Add(edge);
			}
			edgesF2[^1].mNextEdge = f2.mFirstEdge;

			// Link edges
			for (size_t i = 0; i < (size_t)edges2d.Count; ++i)
				sLinkFace(edgesF1[(int)i], edgesF2[(int)((2 * (size_t)edges2d.Count - 2 - i) % (size_t)edges2d.Count)]);

			// Calculate the plane for both faces
			f1.CalculateNormalAndCentroid(CollectionsMarshal.AsSpan(_positions));
			f2.mNormal = -f1.mNormal;
			f2.mCentroid = f1.mCentroid;


			return result == ConvexHullBuilder2D.EResult.MaxVerticesReached ? EResult.MaxVerticesReached : EResult.Success;
		}

		// Ensure the planes are facing outwards
		if (maxDist < 0.0f)
			(idx2, idx3) = (idx3, idx2);

		// Create tetrahedron
		Face t1 = CreateTriangle(idx1, idx2, idx4);
		Face t2 = CreateTriangle(idx2, idx3, idx4);
		Face t3 = CreateTriangle(idx3, idx1, idx4);
		Face t4 = CreateTriangle(idx1, idx3, idx2);

		// Link face edges
		sLinkFace(t1.mFirstEdge, t4.mFirstEdge.mNextEdge.mNextEdge);
		sLinkFace(t1.mFirstEdge.mNextEdge, t2.mFirstEdge.mNextEdge.mNextEdge);
		sLinkFace(t1.mFirstEdge.mNextEdge.mNextEdge, t3.mFirstEdge.mNextEdge);
		sLinkFace(t2.mFirstEdge, t4.mFirstEdge.mNextEdge);
		sLinkFace(t2.mFirstEdge.mNextEdge, t3.mFirstEdge.mNextEdge.mNextEdge);
		sLinkFace(t3.mFirstEdge, t4.mFirstEdge);

		// Build the initial conflict lists
		List<Face> faces = [t1, t2, t3, t4];
		for (int idx = 0; idx < (int)_positions.Count; ++idx)
			if (idx != idx1 && idx != idx2 && idx != idx3 && idx != idx4)
				AssignPointToFace(idx, faces, toleranceSq);


		// Overestimate of the actual amount of vertices we use, for limiting the amount of vertices in the hull
		int numVerticesUsed = 4;

		// Loop through the remainder of the points and add them
		for (;;)
		{
			// Find the face with the furthest point on it
			Face faceWithFurthestPoint = null;
			float furthestDistSq = 0.0f;
			foreach (Face f in _faces)
				if (f.mFurthestPointDistanceSq > furthestDistSq)
				{
					furthestDistSq = f.mFurthestPointDistanceSq;
					faceWithFurthestPoint = f;
				}

			int furthestPointIdx;
			if (faceWithFurthestPoint != null)
			{
				// Take the furthest point
				furthestPointIdx = faceWithFurthestPoint.mConflictList[^1];
				faceWithFurthestPoint.mConflictList.RemoveAt(faceWithFurthestPoint.mConflictList.Count - 1);
			}
			else if (!(_coplanarList.Count == 0))
			{
				// Try to assign points to faces (this also recalculates the distance to the hull for the coplanar vertices)
				List<Coplanar> coplanar = new();
				(_coplanarList, coplanar) = (coplanar, _coplanarList);
				bool added = false;
				foreach (Coplanar c in coplanar)
					added |= AssignPointToFace(c.mPositionIdx, _faces, toleranceSq);

				// If we were able to assign a point, loop again to pick it up
				if (added)
					continue;

				// If the coplanar list is empty, there are no points left and we're done
				if (_coplanarList.Count == 0)
					break;

				do
				{
					// Find the vertex that is furthest from the hull
					size_t bestIdx = 0;
					float bestDistSq = _coplanarList[0].mDistanceSq;
					for (size_t idx = 1; idx < (size_t)_coplanarList.Count; ++idx)
					{
						Coplanar c = _coplanarList[(int)idx];
						if (c.mDistanceSq > bestDistSq)
						{
							bestIdx = idx;
							bestDistSq = c.mDistanceSq;
						}
					}

					// Swap it to the end
					(_coplanarList[(int)bestIdx], _coplanarList[^1]) = (_coplanarList[^1], _coplanarList[(int)bestIdx]);

					// Remove it
					furthestPointIdx = _coplanarList[^1].mPositionIdx;
					_coplanarList.RemoveAt(_coplanarList.Count - 1);

					// Find the face for which the point is furthest away
					GetFaceForPoint(_positions[furthestPointIdx], _faces, out faceWithFurthestPoint, out bestDistSq);
				} while (!(_coplanarList.Count == 0) && faceWithFurthestPoint == null);

				if (faceWithFurthestPoint == null)
					break;
			}
			else
			{
				// If there are no more vertices, we're done
				break;
			}

			// Check if we have a limit on the max vertices that we should produce
			if (numVerticesUsed >= maxVertices)
			{
				// Count the actual amount of used vertices (we did not take the removal of any vertices into account)
				numVerticesUsed = GetNumVerticesUsed();

				// Check if there are too many
				if (numVerticesUsed >= maxVertices)
					return EResult.MaxVerticesReached;
			}

			// We're about to add another vertex
			++numVerticesUsed;

			// Add the point to the hull
			List<Face> newFaces = new();
			AddPoint(faceWithFurthestPoint, furthestPointIdx, coplanarToleranceSq, ref newFaces);

			// Redistribute points on conflict lists belonging to removed faces
			foreach (Face face in _faces)
				if (face.mRemoved)
					foreach (int idx in face.mConflictList)
						AssignPointToFace(idx, newFaces, toleranceSq);

			// Permanently delete faces that we removed in AddPoint()
			GarbageCollectFaces();

		}

		// Check if we are left with a hull. It is possible that hull building fails if the points are nearly coplanar.
		if (_faces.Count < 2)
		{
			error = "Too few faces in hull";
			return EResult.TooFewFaces;
		}

		return EResult.Success;
	}

	/// <summary>
	/// Returns the amount of vertices that are currently used by the hull
	/// </summary>
	public int GetNumVerticesUsed()
	{
		UnorderedSet<int> usedVerts = new();
		usedVerts.reserve((uint32)_positions.Count);
		foreach (Face f in _faces)
		{
			Edge e = f.mFirstEdge;
			do
			{
				usedVerts.insert(e.mStartIdx);
				e = e.mNextEdge;
			} while (e != f.mFirstEdge);
		}
		return (int)usedVerts.size();
	}

	/// <summary>
	/// Returns true if the hull contains a polygon with inIndices (counter clockwise indices in mPositions)
	/// </summary>
	public bool ContainsFace(List<int> indices)
	{
		foreach (Face f in _faces)
		{
			Edge e = f.mFirstEdge;
			int index = indices.IndexOf(e.mStartIdx);
			if (index != -1)
			{
				size_t matches = 0;

				do
				{
					// Check if index matches
					if (indices[index] != e.mStartIdx)
						break;

					// Increment number of matches
					matches++;

					// Next index in list of inIndices
					index++;
					if (index == indices.Count)
						index = 0;

					// Next edge
					e = e.mNextEdge;
				} while (e != f.mFirstEdge);

				if (matches == (size_t)indices.Count)
					return true;
			}
		}

		return false;
	}

	/// <summary>
	/// Calculate the center of mass and the volume of the current convex hull
	/// </summary>
	public void GetCenterOfMassAndVolume(out Vec3 centerOfMass, out float volume)
	{
		// Fourth point is the average of all face centroids
		Vec3 v4 = Vec3.sZero();
		foreach (Face f in _faces)
			v4 += f.mCentroid;
		v4 /= (float)_faces.Count;

		// Calculate mass and center of mass of this convex hull by summing all tetrahedrons
		volume = 0.0f;
		centerOfMass = Vec3.sZero();
		foreach (Face f in _faces)
		{
			// Get the first vertex that we'll use to create a triangle fan
			Edge e = f.mFirstEdge;
			Vec3 v1 = _positions[e.mStartIdx];

			// Get the second vertex
			e = e.mNextEdge;
			Vec3 v2 = _positions[e.mStartIdx];

			for (e = e.mNextEdge; e != f.mFirstEdge; e = e.mNextEdge)
			{
				// Fetch the last point of the triangle
				Vec3 v3 = _positions[e.mStartIdx];

				// Calculate center of mass and mass of this tetrahedron,
				// see: https://en.wikipedia.org/wiki/Tetrahedron#Volume
				float volumeTetrahedron = (v1 - v4).Dot((v2 - v4).Cross(v3 - v4)); // Needs to be divided by 6, postpone this until the end of the loop
				Vec3 centerOfMassTetrahedron = v1 + v2 + v3 + v4; // Needs to be divided by 4, postpone this until the end of the loop

				// Accumulate results
				volume += volumeTetrahedron;
				centerOfMass += volumeTetrahedron * centerOfMassTetrahedron;

				// Update v2 for next triangle
				v2 = v3;
			}
		}

		// Calculate center of mass, fall back to average point in case there is no volume (everything is on a plane in this case)
		if (volume > FLT_EPSILON)
			centerOfMass /= 4.0f * volume;
		else
			centerOfMass = v4;

		volume /= 6.0f;
	}

	/// <summary>
	/// Determines the point that is furthest outside of the hull and reports how far it is outside of the hull (which indicates a failure during hull building)
	/// @param outFaceWithMaxError The face that caused the error
	/// @param outMaxError The maximum distance of a point to the hull
	/// @param outMaxErrorPositionIdx The index of the point that had this distance
	/// @param outCoplanarDistance Points that are less than this distance from the hull are considered on the hull. This should be used as a lowerbound for the allowed error.
	/// </summary>
	public void DetermineMaxError(out Face faceWithMaxError, out float maxError, out int maxErrorPositionIdx, out float coplanarDistance)
	{
		coplanarDistance = DetermineCoplanarDistance();

		// This measures the distance from a polygon to the furthest point outside of the hull
		float max_error = 0.0f;
		Face maxErrorFace = null;
		int maxErrorPoint = -1;

		for (int i = 0; i < (int)_positions.Count; ++i)
		{
			Vec3 v = _positions[i];

			// This measures the closest edge from all faces to point v
			// Note that we take the min of all faces since there may be multiple near coplanar faces so if we were to test this per face
			// we may find that a point is outside of a polygon and mark it as an error, while it is actually inside a nearly coplanar
			// polygon.
			float minEdgeDistSq = FLT_MAX;
			Face minEdgeDistFace = null;

			foreach (Face f in _faces)
			{
				// Check if point is on or in front of plane
				float normalLen = f.mNormal.Length();
				JPH.Assert(normalLen > 0.0f);
				float planeDist = f.mNormal.Dot(v - f.mCentroid) / normalLen;
				if (planeDist > -cCoplanarSlopFactor * coplanarDistance)
				{
					// Check distance to the edges of this face
					float edgeDistSq = GetDistanceToEdgeSq(v, f);
					if (edgeDistSq < minEdgeDistSq)
					{
						minEdgeDistSq = edgeDistSq;
						minEdgeDistFace = f;
					}

					// If the point is inside the polygon and the point is in front of the plane, measure the distance
					if (edgeDistSq == 0.0f && planeDist > max_error)
					{
						max_error = planeDist;
						maxErrorFace = f;
						maxErrorPoint = i;
					}
				}
			}

			// If the minimum distance to an edge is further than our current max error, we use that as max error
			float minEdgeDist = Sqrt(minEdgeDistSq);
			if (minEdgeDistFace != null && minEdgeDist > max_error)
			{
				max_error = minEdgeDist;
				maxErrorFace = minEdgeDistFace;
				maxErrorPoint = i;
			}
		}

		faceWithMaxError = maxErrorFace;
		maxError = max_error;
		maxErrorPositionIdx = maxErrorPoint;
	}

	/// <summary>
	/// Access to the created faces. Memory is owned by the convex hull builder.
	/// </summary>
	public List<Face> GetFaces() => _faces;

	/// <summary>
	/// Minimal square area of a triangle (used for merging and checking if a triangle is degenerate)
	/// </summary>
	private const float cMinTriangleAreaSq = 1.0e-12f;

	/// <summary>
	/// Extra slop used to determine if the hull is coplanar / a point is on a face.
	/// </summary>
	private const float cCoplanarSlopFactor = 6.0f;


	/// <summary>
	/// Class that holds an edge including start and end index
	/// </summary>
	private struct FullEdge
	{
		/// <summary>
		/// Edge that this edge is connected to
		/// </summary>
		public Edge mNeighbourEdge;
		/// <summary>
		/// Vertex index in mPositions that indicates the start vertex of this edge
		/// </summary>
		public int mStartIdx;
		/// <summary>
		/// Vertex index in mPosition that indicates the end vertex of this edge
		/// </summary>
		public int mEndIdx;
	}

	// Private typedefs
	// using FullEdges = Array<FullEdge>;

	// Determine a suitable tolerance for detecting that points are coplanar
	private float DetermineCoplanarDistance()
	{
		// Formula as per: Implementing Quickhull - Dirk Gregorius.
		Vec3 vmax = Vec3.sZero();
		foreach (Vec3 v in _positions)
			vmax = Vec3.sMax(vmax, v.Abs());
		return 3.0f * FLT_EPSILON * (vmax.GetX() + vmax.GetY() + vmax.GetZ());
	}

	/// <summary>
	/// Find the face for which inPoint is furthest to the front
	/// @param inPoint Point to test
	/// @param inFaces List of faces to test
	/// @param outFace Returns the best face
	/// @param outDistSq Returns the squared distance how much inPoint is in front of the plane of the face
	/// </summary>
	private void GetFaceForPoint(Vec3Arg point, List<Face> faces, out Face face, out float distSq)
	{
		face = null;
		distSq = 0.0f;

		foreach (Face f in faces)
			if (!f.mRemoved)
			{
				// Determine distance to face
				float dot = f.mNormal.Dot(point - f.mCentroid);
				if (dot > 0.0f)
				{
					float dist_sq = dot * dot / f.mNormal.LengthSq();
					if (dist_sq > distSq)
					{
						face = f;
						distSq = dist_sq;
					}
				}
			}
	}

	/// <summary>
	/// @brief Calculates the distance between inPoint and inFace
	/// @param inFace Face to test
	/// @param inPoint Point to test
	/// @return If the projection of the point on the plane is interior to the face 0, otherwise the squared distance to the closest edge
	/// </summary>
	private float GetDistanceToEdgeSq(Vec3Arg point, Face face)
	{
		bool allInside = true;
		float edgeDistSq = FLT_MAX;

		// Test if it is inside the edges of the polygon
		Edge edge = face.mFirstEdge;
		Vec3 p1 = _positions[edge.GetPreviousEdge().mStartIdx];
		do
		{
			Vec3 p2 = _positions[edge.mStartIdx];
			if ((p2 - p1).Cross(point - p1).Dot(face.mNormal) < 0.0f)
			{
				// It is outside
				allInside = false;

				// Measure distance to this edge
				uint32 s;
				edgeDistSq = (ClosestPoint.GetClosestPointOnLine(p1 - point, p2 - point, out s).LengthSq() < edgeDistSq ? ClosestPoint.GetClosestPointOnLine(p1 - point, p2 - point, out s).LengthSq() : edgeDistSq);
			}
			p1 = p2;
			edge = edge.mNextEdge;
		} while (edge != face.mFirstEdge);

		return allInside ? 0.0f : edgeDistSq;
	}

	/// <summary>
	/// Assigns a position to one of the supplied faces based on which face is closest.
	/// @param inPositionIdx Index of the position to add
	/// @param inFaces List of faces to consider
	/// @param inToleranceSq Tolerance of the hull, if the point is closer to the face than this, we ignore it
	/// @return True if point was assigned, false if it was discarded or added to the coplanar list
	/// </summary>
	private bool AssignPointToFace(int positionIdx, List<Face> faces, float toleranceSq)
	{
		Vec3 point = _positions[positionIdx];

		// Find the face for which the point is furthest away
		Face bestFace;
		float bestDistSq;
		GetFaceForPoint(point, faces, out bestFace, out bestDistSq);

		if (bestFace != null)
		{
			// Check if this point is within the tolerance margin to the plane
			if (bestDistSq <= toleranceSq)
			{
				// Check distance to edges
				float distToEdgeSq = GetDistanceToEdgeSq(point, bestFace);
				if (distToEdgeSq > toleranceSq)
				{
					// Point is outside of the face and too far away to discard
					_coplanarList.Add(new Coplanar { mPositionIdx = positionIdx, mDistanceSq = distToEdgeSq });
				}
			}
			else
			{
				// This point is in front of the face, add it to the conflict list
				if (bestDistSq > bestFace.mFurthestPointDistanceSq)
				{
					// This point is further away than any others, update the distance and add point as last point
					bestFace.mFurthestPointDistanceSq = bestDistSq;
					bestFace.mConflictList.Add(positionIdx);
				}
				else
				{
					// Not the furthest point, add it as the before last point
					bestFace.mConflictList.Insert(0 + bestFace.mConflictList.Count - 1, positionIdx);
				}

				return true;
			}
		}

		return false;
	}

	/// <summary>
	/// Add a new point to the convex hull
	/// </summary>
	private void AddPoint(Face facingFace, int idx, float coplanarToleranceSq, ref List<Face> newFaces)
	{
		// Get position
		Vec3 pos = _positions[idx];


#if JPH_ENABLE_ASSERTS
		// Check if structure is intact
		ValidateFaces();
#endif

		// Find edge of convex hull of faces that are not facing the new vertex
		List<FullEdge> edges = new();
		FindEdge(facingFace, pos, ref edges);
		JPH.Assert(edges.Count >= 3);

		// Create new faces
		newFaces.EnsureCapacity(edges.Count);
		foreach (FullEdge e in edges)
		{
			JPH.Assert(e.mStartIdx != e.mEndIdx);
			Face f = CreateTriangle(e.mStartIdx, e.mEndIdx, idx);
			newFaces.Add(f);
		}

		// Link edges
		for (size_t i = 0; i < (size_t)newFaces.Count; ++i)
		{
			sLinkFace(newFaces[(int)i].mFirstEdge, edges[(int)i].mNeighbourEdge);
			sLinkFace(newFaces[(int)i].mFirstEdge.mNextEdge, newFaces[(int)((i + 1) % (size_t)newFaces.Count)].mFirstEdge.mNextEdge.mNextEdge);
		}

		// Loop on faces that were modified until nothing needs to be checked anymore
		List<Face> affectedFaces = new(newFaces);
		while (!(affectedFaces.Count == 0))
		{
			// Take the next face
			Face face = affectedFaces[^1];
			affectedFaces.RemoveAt(affectedFaces.Count - 1);

			if (!face.mRemoved)
			{
				// Merge with neighbour if this is a degenerate face
				MergeDegenerateFace(face, ref affectedFaces);

				// Merge with coplanar neighbours (or when the neighbour forms a concave edge)
				if (!face.mRemoved)
					MergeCoplanarOrConcaveFaces(face, coplanarToleranceSq, ref affectedFaces);
			}
		}

#if JPH_ENABLE_ASSERTS
		// Check if structure is intact
		ValidateFaces();
#endif
	}

	/// <summary>
	/// Remove all faces that have been marked 'removed' from mFaces list
	/// </summary>
	private void GarbageCollectFaces()
	{
		for (int i = (int)_faces.Count - 1; i >= 0; --i)
		{
			Face f = _faces[i];
			if (f.mRemoved)
			{
				FreeFace(f);
				_faces.RemoveAt(i);
			}
		}
	}

	/// <summary>
	/// Create a new face
	/// </summary>
	private Face CreateFace()
	{
		// Call provider to create face
		Face f = new();


		// Add to list
		_faces.Add(f);
		return f;
	}

	/// <summary>
	/// Create a new triangle
	/// </summary>
	private Face CreateTriangle(int idx1, int idx2, int idx3)
	{
		Face f = CreateFace();
		f.Initialize(idx1, idx2, idx3, CollectionsMarshal.AsSpan(_positions));
		return f;
	}

	/// <summary>
	/// Delete a face (checking that it is not connected to any other faces)
	/// </summary>
	private void FreeFace(Face face)
	{
		JPH.Assert(face.mRemoved);

#if JPH_ENABLE_ASSERTS
		// Make sure that this face is not connected
		Edge e = face.mFirstEdge;
		if (e != null)
			do
			{
				JPH.Assert(e.mNeighbourEdge == null);
				e = e.mNextEdge;
			} while (e != face.mFirstEdge);
#endif

		// Free the face
		face.Dispose();
	}

	/// <summary>
	/// Release all faces and edges
	/// </summary>
	private void FreeFaces()
	{
		foreach (Face f in _faces)
		{
			f.Dispose(); // delete f
		}
		_faces.Clear();
	}

	/// <summary>
	/// Link face edge to other face edge
	/// </summary>
	private static void sLinkFace(Edge edge1, Edge edge2)
	{
		// Check not connected yet
		JPH.Assert(edge1.mNeighbourEdge == null);
		JPH.Assert(edge2.mNeighbourEdge == null);
		JPH.Assert(edge1.mFace != edge2.mFace);

		// Check vertices match
		JPH.Assert(edge1.mStartIdx == edge2.mNextEdge.mStartIdx);
		JPH.Assert(edge2.mStartIdx == edge1.mNextEdge.mStartIdx);

		// Link up
		edge1.mNeighbourEdge = edge2;
		edge2.mNeighbourEdge = edge1;
	}

	/// <summary>
	/// Unlink this face from all of its neighbours
	/// </summary>
	private static void sUnlinkFace(Face face)
	{
		// Unlink from neighbours
		Edge e = face.mFirstEdge;
		do
		{
			if (e.mNeighbourEdge != null)
			{
				// Validate that neighbour points to us
				JPH.Assert(e.mNeighbourEdge.mNeighbourEdge == e);

				// Unlink
				e.mNeighbourEdge.mNeighbourEdge = null;
				e.mNeighbourEdge = null;
			}
			e = e.mNextEdge;
		} while (e != face.mFirstEdge);
	}

	private struct FindEdge_StackEntry
	{
		public Edge mFirstEdge;
		public Edge mCurrentEdge;
		// Deviation: C# cannot tag the lowest bit of a pointer; this flag holds that tag
		public bool mCurrentEdgeTagged;
	}

	/// <summary>
	/// Given one face that faces inVertex, find the edges of the faces that are not facing inVertex.
	/// Will flag all those faces for removal.
	/// </summary>
	private void FindEdge(Face facingFace, Vec3Arg vertex, ref List<FullEdge> edges)
	{
		// Assert that we were given an empty array
		JPH.Assert(edges.Count == 0);

		// Should start with a facing face
		JPH.Assert(facingFace.IsFacing(vertex));

		// Flag as removed
		facingFace.mRemoved = true;

		// Instead of recursing, we build our own stack with the information we need
		const int MaxEdgeLength = 128;
		FindEdge_StackEntry[] stack = new FindEdge_StackEntry[MaxEdgeLength];
		int curStackPos = 0;

		// static_assert(alignof(Edge) >= 2, "Need lowest bit to indicate to tell if we completed the loop");

		// Start with the face / edge provided
		stack[0].mFirstEdge = facingFace.mFirstEdge;
		stack[0].mCurrentEdge = facingFace.mFirstEdge;
		stack[0].mCurrentEdgeTagged = true; // Set lowest bit of pointer to make it different from the first edge

		for (;;)
		{
			ref FindEdge_StackEntry curEntry = ref stack[curStackPos];

			// Next edge
			Edge rawE = curEntry.mCurrentEdge;
			bool rawETagged = curEntry.mCurrentEdgeTagged;
			Edge e = rawE; // The lowest bit is held in mCurrentEdgeTagged: this is the first edge we're testing if set
			curEntry.mCurrentEdge = e.mNextEdge;
			curEntry.mCurrentEdgeTagged = false;

			// If we're back at the first edge we've completed the face and we're done
			if (!rawETagged && rawE == curEntry.mFirstEdge)
			{
				// This face needs to be removed, unlink it now, caller will free
				sUnlinkFace(e.mFace);

				// Pop from stack
				if (--curStackPos < 0)
					break;
			}
			else
			{
				// Visit neighbour face
				Edge ne = e.mNeighbourEdge;
				if (ne != null)
				{
					Face n = ne.mFace;
					if (!n.mRemoved)
					{
						// Check if vertex is on the front side of this face
						if (n.IsFacing(vertex))
						{
							// Vertex on front, this face needs to be removed
							n.mRemoved = true;

							// Add element to the stack of elements to visit
							curStackPos++;
							JPH.Assert(curStackPos < MaxEdgeLength);
							ref FindEdge_StackEntry newEntry = ref stack[curStackPos];
							newEntry.mFirstEdge = ne;
							newEntry.mCurrentEdge = ne.mNextEdge; // We don't need to test this edge again since we came from it
							newEntry.mCurrentEdgeTagged = false;
						}
						else
						{
							// Vertex behind, keep edge
							FullEdge full = new();
							full.mNeighbourEdge = ne;
							full.mStartIdx = e.mStartIdx;
							full.mEndIdx = ne.mStartIdx;
							edges.Add(full);
						}
					}
				}
			}
		}

		// Assert that we have a fully connected loop
#if JPH_ENABLE_ASSERTS
		for (int i = 0; i < (int)edges.Count; ++i)
			JPH.Assert(edges[i].mEndIdx == edges[(i + 1) % edges.Count].mStartIdx);
#endif

	}

	/// <summary>
	/// Merges the two faces that share inEdge into the face inEdge-&gt;mFace
	/// </summary>
	private void MergeFaces(Edge inEdge)
	{
		// Get the face
		Face face = inEdge.mFace;

		// Find the previous and next edge
		Edge nextEdge = inEdge.mNextEdge;
		Edge prevEdge = inEdge.GetPreviousEdge();

		// Get the other face
		Edge otherEdge = inEdge.mNeighbourEdge;
		Face otherFace = otherEdge.mFace;

		// Check if attempting to merge with self
		JPH.Assert(face != otherFace);


		// Loop over the edges of the other face and make them belong to inFace
		Edge edge = otherEdge.mNextEdge;
		prevEdge.mNextEdge = edge;
		for (;;)
		{
			edge.mFace = face;
			if (edge.mNextEdge == otherEdge)
			{
				// Terminate when we are back at other_edge
				edge.mNextEdge = nextEdge;
				break;
			}
			edge = edge.mNextEdge;
		}

		// If the first edge happens to be inEdge we need to fix it because this edge is no longer part of the face.
		// Note that we replace it with the first edge of the merged face so that if the MergeFace function is called
		// from a loop that loops around the face that it will still terminate after visiting all edges once.
		if (face.mFirstEdge == inEdge)
			face.mFirstEdge = prevEdge.mNextEdge;

		// Free the edges

		// Mark the other face as removed
		otherFace.mFirstEdge = null;
		otherFace.mRemoved = true;

		// Recalculate plane
		face.CalculateNormalAndCentroid(CollectionsMarshal.AsSpan(_positions));

		// Merge conflict lists
		if (face.mFurthestPointDistanceSq > otherFace.mFurthestPointDistanceSq)
		{
			// This face has a point that's further away, make sure it remains the last one as we add the other points to this faces list
			face.mConflictList.InsertRange(face.mConflictList.Count - 1, otherFace.mConflictList);
		}
		else
		{
			// The other face has a point that's furthest away, add that list at the end.
			face.mConflictList.InsertRange(face.mConflictList.Count, otherFace.mConflictList);
			face.mFurthestPointDistanceSq = otherFace.mFurthestPointDistanceSq;
		}
		otherFace.mConflictList.Clear();

	}

	/// <summary>
	/// Merges inFace with a neighbour if it is degenerate (a sliver)
	/// </summary>
	private void MergeDegenerateFace(Face face, ref List<Face> affectedFaces)
	{
		// Check area of face
		if (face.mNormal.LengthSq() < cMinTriangleAreaSq)
		{
			// Find longest edge, since this face is a sliver this should keep the face convex
			float maxLengthSq = 0.0f;
			Edge longestEdge = null;
			Edge e = face.mFirstEdge;
			Vec3 p1 = _positions[e.mStartIdx];
			do
			{
				Edge next = e.mNextEdge;
				Vec3 p2 = _positions[next.mStartIdx];
				float lengthSq = (p2 - p1).LengthSq();
				if (lengthSq >= maxLengthSq)
				{
					maxLengthSq = lengthSq;
					longestEdge = e;
				}
				p1 = p2;
				e = next;
			} while (e != face.mFirstEdge);

			// Merge with face on longest edge
			MergeFaces(longestEdge);

			// Remove any invalid edges
			RemoveInvalidEdges(face, ref affectedFaces);
		}
	}

	/// <summary>
	/// Merges any coplanar as well as neighbours that form a non-convex edge into inFace.
	/// Faces are considered coplanar if the distance^2 of the other face's centroid is smaller than inToleranceSq.
	/// </summary>
	private void MergeCoplanarOrConcaveFaces(Face face, float coplanarToleranceSq, ref List<Face> affectedFaces)
	{
		bool merged = false;

		Edge edge = face.mFirstEdge;
		do
		{
			// Store next edge since this edge can be removed
			Edge nextEdge = edge.mNextEdge;

			// Test if centroid of one face is above plane of the other face by inCoplanarToleranceSq.
			// If so we need to merge other face into inFace.
			Face otherFace = edge.mNeighbourEdge.mFace;
			Vec3 deltaCentroid = otherFace.mCentroid - face.mCentroid;
			float distOtherFaceCentroid = face.mNormal.Dot(deltaCentroid);
			float signedDistOtherFaceCentroidSq = MathF.Abs(distOtherFaceCentroid) * distOtherFaceCentroid;
			float distFaceCentroid = -otherFace.mNormal.Dot(deltaCentroid);
			float signedDistFaceCentroidSq = MathF.Abs(distFaceCentroid) * distFaceCentroid;
			float faceNormalLenSq = face.mNormal.LengthSq();
			float otherFaceNormalLenSq = otherFace.mNormal.LengthSq();
			if ((signedDistOtherFaceCentroidSq > -coplanarToleranceSq * faceNormalLenSq
				|| signedDistFaceCentroidSq > -coplanarToleranceSq * otherFaceNormalLenSq)
				&& face.mNormal.Dot(otherFace.mNormal) > 0.0f) // Never merge faces that are back to back
			{
				MergeFaces(edge);
				merged = true;
			}

			edge = nextEdge;
		} while (edge != face.mFirstEdge);

		if (merged)
			RemoveInvalidEdges(face, ref affectedFaces);
	}

	/// <summary>
	/// Mark face as affected if it is not already in the list
	/// </summary>
	private static void sMarkAffected(Face face, ref List<Face> affectedFaces)
	{
		if (affectedFaces.IndexOf(face) == -1)
			affectedFaces.Add(face);
	}

	/// <summary>
	/// Removes all invalid edges.
	/// 1. Merges inFace with faces that share two edges with it since this means inFace or the other face cannot be convex or the edge is colinear.
	/// 2. Removes edges that are interior to inFace (that have inFace on both sides)
	/// Any faces that need to be checked for validity will be added to ioAffectedFaces.
	/// </summary>
	private void RemoveInvalidEdges(Face face, ref List<Face> affectedFaces)
	{
		// This marks that the plane needs to be recalculated (we delay this until the end of the
		// function since we don't use the plane and we want to avoid calculating it multiple times)
		bool recalculatePlane = false;

		// We keep going through this loop until no more edges were removed
		bool removed;
		do
		{
			removed = false;

			// Loop over all edges in this face
			Edge edge = face.mFirstEdge;
			Face neighbourFace = edge.mNeighbourEdge.mFace;
			do
			{
				Edge nextEdge = edge.mNextEdge;
				Face nextNeighbourFace = nextEdge.mNeighbourEdge.mFace;

				if (neighbourFace == face)
				{
					// We only remove 1 edge at a time, check if this edge's next edge is our neighbour.
					// If this check fails, we will continue to scan along the edge until we find an edge where this is the case.
					if (edge.mNeighbourEdge == nextEdge)
					{
						// This edge leads back to the starting point, this means the edge is interior and needs to be removed

						// Remove edge
						Edge prevEdge = edge.GetPreviousEdge();
						prevEdge.mNextEdge = nextEdge.mNextEdge;
						if (face.mFirstEdge == edge || face.mFirstEdge == nextEdge)
							face.mFirstEdge = prevEdge;


						// Check if inFace now has only 2 edges left
						if (RemoveTwoEdgeFace(face, ref affectedFaces))
							return; // Bail if face no longer exists

						// Restart the loop
						recalculatePlane = true;
						removed = true;
						break;
					}
				}
				else if (neighbourFace == nextNeighbourFace)
				{
					// There are two edges that connect to the same face, we will remove the second one

					// First merge the neighbours edges
					Edge neighbourEdge = nextEdge.mNeighbourEdge;
					Edge nextNeighbourEdge = neighbourEdge.mNextEdge;
					if (neighbourFace.mFirstEdge == nextNeighbourEdge)
						neighbourFace.mFirstEdge = neighbourEdge;
					neighbourEdge.mNextEdge = nextNeighbourEdge.mNextEdge;
					neighbourEdge.mNeighbourEdge = edge;

					// Then merge my own edges
					if (face.mFirstEdge == nextEdge)
						face.mFirstEdge = edge;
					edge.mNextEdge = nextEdge.mNextEdge;
					edge.mNeighbourEdge = neighbourEdge;


					// Check if neighbour has only 2 edges left
					if (!RemoveTwoEdgeFace(neighbourFace, ref affectedFaces))
					{
						// No, we need to recalculate its plane
						neighbourFace.CalculateNormalAndCentroid(CollectionsMarshal.AsSpan(_positions));

						// Mark neighbour face as affected
						sMarkAffected(neighbourFace, ref affectedFaces);
					}

					// Check if inFace now has only 2 edges left
					if (RemoveTwoEdgeFace(face, ref affectedFaces))
						return; // Bail if face no longer exists

					// Restart loop
					recalculatePlane = true;
					removed = true;
					break;
				}

				// This edge is ok, go to the next edge
				edge = nextEdge;
				neighbourFace = nextNeighbourFace;

			} while (edge != face.mFirstEdge);
		} while (removed);

		// Recalculate plane?
		if (recalculatePlane)
			face.CalculateNormalAndCentroid(CollectionsMarshal.AsSpan(_positions));
	}

	/// <summary>
	/// Removes inFace if it consists of only 2 edges, linking its neighbouring faces together
	/// Any faces that need to be checked for validity will be added to ioAffectedFaces.
	/// @return True if face was removed.
	/// </summary>
	private bool RemoveTwoEdgeFace(Face face, ref List<Face> affectedFaces)
	{
		// Check if this face contains only 2 edges
		Edge edge = face.mFirstEdge;
		Edge nextEdge = edge.mNextEdge;
		JPH.Assert(edge != nextEdge); // 1 edge faces should not exist
		if (nextEdge.mNextEdge == edge)
		{

			// Schedule both neighbours for re-checking
			Edge neighbourEdge = edge.mNeighbourEdge;
			Face neighbourFace = neighbourEdge.mFace;
			Edge nextNeighbourEdge = nextEdge.mNeighbourEdge;
			Face nextNeighbourFace = nextNeighbourEdge.mFace;
			sMarkAffected(neighbourFace, ref affectedFaces);
			sMarkAffected(nextNeighbourFace, ref affectedFaces);

			// Link my neighbours to each other
			neighbourEdge.mNeighbourEdge = nextNeighbourEdge;
			nextNeighbourEdge.mNeighbourEdge = neighbourEdge;

			// Unlink my edges
			edge.mNeighbourEdge = null;
			nextEdge.mNeighbourEdge = null;

			// Mark this face as removed
			face.mRemoved = true;

			return true;
		}

		return false;
	}

#if JPH_ENABLE_ASSERTS
	/// <summary>
	/// Dumps the text representation of a face to the TTY
	/// </summary>
	private void DumpFace(Face face)
	{
		Trace($"f:0x{RuntimeHelpers.GetHashCode(face):x}");

		Edge e = face.mFirstEdge;
		do
		{
			Trace($"\te:0x{RuntimeHelpers.GetHashCode(e):x} {{ i:{e.mStartIdx} e:0x{RuntimeHelpers.GetHashCode(e.mNeighbourEdge):x} f:0x{RuntimeHelpers.GetHashCode(e.mNeighbourEdge.mFace):x} }}");
			e = e.mNextEdge;
		} while (e != face.mFirstEdge);
	}

	/// <summary>
	/// Dumps the text representation of all faces to the TTY
	/// </summary>
	private void DumpFaces()
	{
		Trace("Dump Faces:");

		foreach (Face f in _faces)
			if (!f.mRemoved)
				DumpFace(f);
	}

	/// <summary>
	/// Check consistency of 1 face
	/// </summary>
	private void ValidateFace(Face face)
	{
		if (face.mRemoved)
		{
			Edge e = face.mFirstEdge;
			if (e != null)
				do
				{
					JPH.Assert(e.mNeighbourEdge == null);
					e = e.mNextEdge;
				} while (e != face.mFirstEdge);
		}
		else
		{
			int edgeCount = 0;

			Edge e = face.mFirstEdge;
			do
			{
				// Count edge
				++edgeCount;

				// Validate that adjacent faces are all different
				if (_faces.Count > 2)
					for (Edge otherEdge = e.mNextEdge; otherEdge != face.mFirstEdge; otherEdge = otherEdge.mNextEdge)
						JPH.Assert(e.mNeighbourEdge.mFace != otherEdge.mNeighbourEdge.mFace);

				// Assert that the face is correct
				JPH.Assert(e.mFace == face);

				// Assert that we have a neighbour
				Edge nbEdge = e.mNeighbourEdge;
				JPH.Assert(nbEdge != null);
				if (nbEdge != null)
				{
					// Assert that our neighbours edge points to us
					JPH.Assert(nbEdge.mNeighbourEdge == e);

					// Assert that it belongs to a different face
					JPH.Assert(nbEdge.mFace != face);

					// Assert that the next edge of the neighbour points to the same vertex as this edge's vertex
					JPH.Assert(nbEdge.mNextEdge.mStartIdx == e.mStartIdx);

					// Assert that my next edge points to the same vertex as my neighbours vertex
					JPH.Assert(e.mNextEdge.mStartIdx == nbEdge.mStartIdx);
				}
				e = e.mNextEdge;
			} while (e != face.mFirstEdge);

			// Assert that we have 3 or more edges
			JPH.Assert(edgeCount >= 3);
		}
	}

	/// <summary>
	/// Check consistency of all faces
	/// </summary>
	private void ValidateFaces()
	{
		foreach (Face f in _faces)
			ValidateFace(f);
	}
#endif

	/// <summary>
	/// List of positions (some of them are part of the hull)
	/// </summary>
	private readonly List<Vec3> _positions;
	/// <summary>
	/// List of faces that are part of the hull (if !mRemoved)
	/// </summary>
	private readonly List<Face> _faces = new();

	private struct Coplanar
	{
		/// <summary>
		/// Index in mPositions
		/// </summary>
		public int mPositionIdx;
		/// <summary>
		/// Distance to the edge of closest face (should be &gt; 0)
		/// </summary>
		public float mDistanceSq;
	}
	// using CoplanarList = Array<Coplanar>;

	/// <summary>
	/// List of positions that are coplanar to a face but outside of the face, these are added to the hull at the end
	/// </summary>
	private List<Coplanar> _coplanarList = new();

}
