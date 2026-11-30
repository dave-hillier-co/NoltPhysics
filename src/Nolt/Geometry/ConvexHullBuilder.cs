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
			StartIdx = startIdx;
		}

		/// <summary>
		/// Get the previous edge
		/// </summary>
		public Edge GetPreviousEdge()
		{
			Edge prevEdge = this;
			while (prevEdge.NextEdge != this)
				prevEdge = prevEdge.NextEdge;
			return prevEdge;
		}

		/// <summary>
		/// Face that this edge belongs to
		/// </summary>
		public Face mFace;
		/// <summary>
		/// Next edge of this face
		/// </summary>
		public Edge NextEdge = null;
		/// <summary>
		/// Edge that this edge is connected to
		/// </summary>
		public Edge NeighbourEdge = null;
		/// <summary>
		/// Vertex index in _positions that indicates the start vertex of this edge
		/// </summary>
		public int StartIdx;
	}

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
			Edge e = FirstEdge;
			if (e != null)
			{
				do
				{
					Edge next = e.NextEdge;
					e = next;
				} while (e != FirstEdge);
			}
		}

		/// <summary>
		/// Initialize a face with three indices
		/// </summary>
		public void Initialize(int idx0, int idx1, int idx2, ReadOnlySpan<Vec3> positions)
		{
			JPH.Assert(FirstEdge == null);
			JPH.Assert(idx0 != idx1 && idx0 != idx2 && idx1 != idx2);

			// Create 3 edges
			Edge e0 = new(this, idx0);
			Edge e1 = new(this, idx1);
			Edge e2 = new(this, idx2);

			// Link edges
			e0.NextEdge = e1;
			e1.NextEdge = e2;
			e2.NextEdge = e0;
			FirstEdge = e0;

			CalculateNormalAndCentroid(positions);
		}

		/// <summary>
		/// Calculates the centroid and normal for this face
		/// </summary>
		public void CalculateNormalAndCentroid(ReadOnlySpan<Vec3> positions)
		{
			// Get point that we use to construct a triangle fan
			Edge e = FirstEdge;
			Vec3 y0 = positions[e.StartIdx];

			// Get the 2nd point
			e = e.NextEdge;
			Vec3 y1 = positions[e.StartIdx];

			// Start accumulating the centroid
			Centroid = y0 + y1;
			int n = 2;

			// Start accumulating the normal
			Normal = Vec3.Zero();

			// Loop over remaining edges accumulating normals in a triangle fan fashion
			for (e = e.NextEdge; e != FirstEdge; e = e.NextEdge)
			{
				// Get the 3rd point
				Vec3 y2 = positions[e.StartIdx];

				// Calculate edges (counter clockwise)
				Vec3 e0 = y1 - y0;
				Vec3 e1 = y2 - y1;
				Vec3 e2 = y0 - y2;

				// The best normal is calculated by using the two shortest edges
				// See: https://box2d.org/posts/2014/01/troublesome-triangle/
				// The difference in normals is most pronounced when one edge is much smaller than the others (in which case the others must have roughly the same length).
				// Therefore we can suffice by just picking the shortest from 2 edges and use that with the 3rd edge to calculate the normal.
				// We first check which of the edges is shorter: e1 or e2
				UVec4 e1ShorterThanE2 = Vec4.Less(e1.DotV4(e1), e2.DotV4(e2));

				// We calculate both normals and then select the one that had the shortest edge for our normal (this avoids branching)
				Vec3 normalE01 = e0.Cross(e1);
				Vec3 normalE02 = e2.Cross(e0);
				Normal += Vec3.Select(normalE02, normalE01, e1ShorterThanE2);

				// Accumulate centroid
				Centroid += y2;
				n++;

				// Update y1 for next triangle
				y1 = y2;
			}

			// Finalize centroid
			Centroid /= (float)n;
		}

		/// <summary>
		/// Check if face face is facing position
		/// </summary>
		public bool IsFacing(Vec3 position)
		{
			JPH.Assert(!Removed);
			return Normal.Dot(position - Centroid) > 0.0f;
		}

		/// <summary>
		/// Normal of this face, length is 2 times area of face
		/// </summary>
		public Vec3 Normal;
		/// <summary>
		/// Center of the face
		/// </summary>
		public Vec3 Centroid;
		/// <summary>
		/// Positions associated with this edge (that are closest to this edge). The last position in the list is the point that is furthest away from the face.
		/// </summary>
		public List<int> ConflictList = new();
		/// <summary>
		/// First edge of this face
		/// </summary>
		public Edge FirstEdge = null;
		/// <summary>
		/// Squared distance of furthest point from the conflict list to the face
		/// </summary>
		public float FurthestPointDistanceSq = 0.0f;
		/// <summary>
		/// Flag that indicates that face has been removed (face will be freed later)
		/// </summary>
		public bool Removed = false;
	}

	// Typedefs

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
	/// Any points that are closer to the hull than tolerance will be discarded
	/// </summary>
	/// <param name="maxVertices">Max vertices to allow in the hull. Specify INT_MAX if there is no limit.</param>
	/// <param name="tolerance">Max distance that a point is allowed to be outside of the hull</param>
	/// <param name="error">Error message when building fails</param>
	/// <returns>Status code that reports if the hull was created or not</returns>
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
		if (bestTriangleAreaSq < MinTriangleAreaSq)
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
			LinkFace(t13.FirstEdge, t23.FirstEdge.NextEdge.NextEdge);
			LinkFace(t13.FirstEdge.NextEdge, t23.FirstEdge.NextEdge);
			LinkFace(t13.FirstEdge.NextEdge.NextEdge, t23.FirstEdge);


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
		if (Square(maxDist) <= Square(CoplanarSlopFactor) * coplanarToleranceSq)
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
					f1.FirstEdge = edge;
				else
					edgesF1[^1].NextEdge = edge;
				edgesF1.Add(edge);
			}
			edgesF1[^1].NextEdge = f1.FirstEdge;

			// Create edges for face 2
			List<Edge> edgesF2 = new();
			edgesF2.EnsureCapacity(edges2d.Count);
			for (int i = (int)edges2d.Count - 1; i >= 0; --i)
			{
				Edge edge = new(f2, edges2d[i]);
				if (edgesF2.Count == 0)
					f2.FirstEdge = edge;
				else
					edgesF2[^1].NextEdge = edge;
				edgesF2.Add(edge);
			}
			edgesF2[^1].NextEdge = f2.FirstEdge;

			// Link edges
			for (nuint i = 0; i < (nuint)edges2d.Count; ++i)
				LinkFace(edgesF1[(int)i], edgesF2[(int)((2 * (nuint)edges2d.Count - 2 - i) % (nuint)edges2d.Count)]);

			// Calculate the plane for both faces
			f1.CalculateNormalAndCentroid(CollectionsMarshal.AsSpan(_positions));
			f2.Normal = -f1.Normal;
			f2.Centroid = f1.Centroid;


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
		LinkFace(t1.FirstEdge, t4.FirstEdge.NextEdge.NextEdge);
		LinkFace(t1.FirstEdge.NextEdge, t2.FirstEdge.NextEdge.NextEdge);
		LinkFace(t1.FirstEdge.NextEdge.NextEdge, t3.FirstEdge.NextEdge);
		LinkFace(t2.FirstEdge, t4.FirstEdge.NextEdge);
		LinkFace(t2.FirstEdge.NextEdge, t3.FirstEdge.NextEdge.NextEdge);
		LinkFace(t3.FirstEdge, t4.FirstEdge);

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
				if (f.FurthestPointDistanceSq > furthestDistSq)
				{
					furthestDistSq = f.FurthestPointDistanceSq;
					faceWithFurthestPoint = f;
				}

			int furthestPointIdx;
			if (faceWithFurthestPoint != null)
			{
				// Take the furthest point
				furthestPointIdx = faceWithFurthestPoint.ConflictList[^1];
				faceWithFurthestPoint.ConflictList.RemoveAt(faceWithFurthestPoint.ConflictList.Count - 1);
			}
			else if (!(_coplanarList.Count == 0))
			{
				// Try to assign points to faces (this also recalculates the distance to the hull for the coplanar vertices)
				List<Coplanar> coplanar = new();
				(_coplanarList, coplanar) = (coplanar, _coplanarList);
				bool added = false;
				foreach (Coplanar c in coplanar)
					added |= AssignPointToFace(c.PositionIdx, _faces, toleranceSq);

				// If we were able to assign a point, loop again to pick it up
				if (added)
					continue;

				// If the coplanar list is empty, there are no points left and we're done
				if (_coplanarList.Count == 0)
					break;

				do
				{
					// Find the vertex that is furthest from the hull
					nuint bestIdx = 0;
					float bestDistSq = _coplanarList[0].DistanceSq;
					for (nuint idx = 1; idx < (nuint)_coplanarList.Count; ++idx)
					{
						Coplanar c = _coplanarList[(int)idx];
						if (c.DistanceSq > bestDistSq)
						{
							bestIdx = idx;
							bestDistSq = c.DistanceSq;
						}
					}

					// Swap it to the end
					(_coplanarList[(int)bestIdx], _coplanarList[^1]) = (_coplanarList[^1], _coplanarList[(int)bestIdx]);

					// Remove it
					furthestPointIdx = _coplanarList[^1].PositionIdx;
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
				if (face.Removed)
					foreach (int idx in face.ConflictList)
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
		usedVerts.reserve((uint)_positions.Count);
		foreach (Face f in _faces)
		{
			Edge e = f.FirstEdge;
			do
			{
				usedVerts.insert(e.StartIdx);
				e = e.NextEdge;
			} while (e != f.FirstEdge);
		}
		return (int)usedVerts.size();
	}

	/// <summary>
	/// Returns true if the hull contains a polygon with indices (counter clockwise indices in _positions)
	/// </summary>
	public bool ContainsFace(List<int> indices)
	{
		foreach (Face f in _faces)
		{
			Edge e = f.FirstEdge;
			int index = indices.IndexOf(e.StartIdx);
			if (index != -1)
			{
				nuint matches = 0;

				do
				{
					// Check if index matches
					if (indices[index] != e.StartIdx)
						break;

					// Increment number of matches
					matches++;

					// Next index in list of indices
					index++;
					if (index == indices.Count)
						index = 0;

					// Next edge
					e = e.NextEdge;
				} while (e != f.FirstEdge);

				if (matches == (nuint)indices.Count)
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
		Vec3 v4 = Vec3.Zero();
		foreach (Face f in _faces)
			v4 += f.Centroid;
		v4 /= (float)_faces.Count;

		// Calculate mass and center of mass of this convex hull by summing all tetrahedrons
		volume = 0.0f;
		centerOfMass = Vec3.Zero();
		foreach (Face f in _faces)
		{
			// Get the first vertex that we'll use to create a triangle fan
			Edge e = f.FirstEdge;
			Vec3 v1 = _positions[e.StartIdx];

			// Get the second vertex
			e = e.NextEdge;
			Vec3 v2 = _positions[e.StartIdx];

			for (e = e.NextEdge; e != f.FirstEdge; e = e.NextEdge)
			{
				// Fetch the last point of the triangle
				Vec3 v3 = _positions[e.StartIdx];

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
	/// </summary>
	/// <param name="faceWithMaxError">The face that caused the error</param>
	/// <param name="maxError">The maximum distance of a point to the hull</param>
	/// <param name="maxErrorPositionIdx">The index of the point that had this distance</param>
	/// <param name="coplanarDistance">Points that are less than this distance from the hull are considered on the hull. This should be used as a lowerbound for the allowed error.</param>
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
				float normalLen = f.Normal.Length();
				JPH.Assert(normalLen > 0.0f);
				float planeDist = f.Normal.Dot(v - f.Centroid) / normalLen;
				if (planeDist > -CoplanarSlopFactor * coplanarDistance)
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
	public List<Face> Faces => _faces;

	/// <summary>
	/// Minimal square area of a triangle (used for merging and checking if a triangle is degenerate)
	/// </summary>
	private const float MinTriangleAreaSq = 1.0e-12f;

	/// <summary>
	/// Extra slop used to determine if the hull is coplanar / a point is on a face.
	/// </summary>
	private const float CoplanarSlopFactor = 6.0f;


	/// <summary>
	/// Class that holds an edge including start and end index
	/// </summary>
	private struct FullEdge
	{
		/// <summary>
		/// Edge that this edge is connected to
		/// </summary>
		public Edge NeighbourEdge;
		/// <summary>
		/// Vertex index in _positions that indicates the start vertex of this edge
		/// </summary>
		public int StartIdx;
		/// <summary>
		/// Vertex index in _positions that indicates the end vertex of this edge
		/// </summary>
		public int EndIdx;
	}

	// Private typedefs

	// Determine a suitable tolerance for detecting that points are coplanar
	private float DetermineCoplanarDistance()
	{
		// Formula as per: Implementing Quickhull - Dirk Gregorius.
		Vec3 vmax = Vec3.Zero();
		foreach (Vec3 v in _positions)
			vmax = Vec3.Max(vmax, v.Abs());
		return 3.0f * FLT_EPSILON * (vmax.GetX() + vmax.GetY() + vmax.GetZ());
	}

	/// <summary>
	/// Find the face for which point is furthest to the front
	/// </summary>
	/// <param name="point">Point to test</param>
	/// <param name="faces">List of faces to test</param>
	/// <param name="face">Returns the best face</param>
	/// <param name="distSq">Returns the squared distance how much point is in front of the plane of the face</param>
	private void GetFaceForPoint(Vec3 point, List<Face> faces, out Face face, out float distSq)
	{
		face = null;
		distSq = 0.0f;

		foreach (Face f in faces)
			if (!f.Removed)
			{
				// Determine distance to face
				float dot = f.Normal.Dot(point - f.Centroid);
				if (dot > 0.0f)
				{
					float dist_sq = dot * dot / f.Normal.LengthSq();
					if (dist_sq > distSq)
					{
						face = f;
						distSq = dist_sq;
					}
				}
			}
	}

	/// <summary>
	/// @brief Calculates the distance between point and face
	/// </summary>
	/// <param name="face">Face to test</param>
	/// <param name="point">Point to test</param>
	/// <returns>If the projection of the point on the plane is interior to the face 0, otherwise the squared distance to the closest edge</returns>
	private float GetDistanceToEdgeSq(Vec3 point, Face face)
	{
		bool allInside = true;
		float edgeDistSq = FLT_MAX;

		// Test if it is inside the edges of the polygon
		Edge edge = face.FirstEdge;
		Vec3 p1 = _positions[edge.GetPreviousEdge().StartIdx];
		do
		{
			Vec3 p2 = _positions[edge.StartIdx];
			if ((p2 - p1).Cross(point - p1).Dot(face.Normal) < 0.0f)
			{
				// It is outside
				allInside = false;

				// Measure distance to this edge
				uint s;
				edgeDistSq = (ClosestPoint.GetClosestPointOnLine(p1 - point, p2 - point, out s).LengthSq() < edgeDistSq ? ClosestPoint.GetClosestPointOnLine(p1 - point, p2 - point, out s).LengthSq() : edgeDistSq);
			}
			p1 = p2;
			edge = edge.NextEdge;
		} while (edge != face.FirstEdge);

		return allInside ? 0.0f : edgeDistSq;
	}

	/// <summary>
	/// Assigns a position to one of the supplied faces based on which face is closest.
	/// </summary>
	/// <param name="positionIdx">Index of the position to add</param>
	/// <param name="faces">List of faces to consider</param>
	/// <param name="toleranceSq">Tolerance of the hull, if the point is closer to the face than this, we ignore it</param>
	/// <returns>True if point was assigned, false if it was discarded or added to the coplanar list</returns>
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
					_coplanarList.Add(new Coplanar { PositionIdx = positionIdx, DistanceSq = distToEdgeSq });
				}
			}
			else
			{
				// This point is in front of the face, add it to the conflict list
				if (bestDistSq > bestFace.FurthestPointDistanceSq)
				{
					// This point is further away than any others, update the distance and add point as last point
					bestFace.FurthestPointDistanceSq = bestDistSq;
					bestFace.ConflictList.Add(positionIdx);
				}
				else
				{
					// Not the furthest point, add it as the before last point
					bestFace.ConflictList.Insert(0 + bestFace.ConflictList.Count - 1, positionIdx);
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
			JPH.Assert(e.StartIdx != e.EndIdx);
			Face f = CreateTriangle(e.StartIdx, e.EndIdx, idx);
			newFaces.Add(f);
		}

		// Link edges
		for (nuint i = 0; i < (nuint)newFaces.Count; ++i)
		{
			LinkFace(newFaces[(int)i].FirstEdge, edges[(int)i].NeighbourEdge);
			LinkFace(newFaces[(int)i].FirstEdge.NextEdge, newFaces[(int)((i + 1) % (nuint)newFaces.Count)].FirstEdge.NextEdge.NextEdge);
		}

		// Loop on faces that were modified until nothing needs to be checked anymore
		List<Face> affectedFaces = new(newFaces);
		while (!(affectedFaces.Count == 0))
		{
			// Take the next face
			Face face = affectedFaces[^1];
			affectedFaces.RemoveAt(affectedFaces.Count - 1);

			if (!face.Removed)
			{
				// Merge with neighbour if this is a degenerate face
				MergeDegenerateFace(face, ref affectedFaces);

				// Merge with coplanar neighbours (or when the neighbour forms a concave edge)
				if (!face.Removed)
					MergeCoplanarOrConcaveFaces(face, coplanarToleranceSq, ref affectedFaces);
			}
		}

#if JPH_ENABLE_ASSERTS
		// Check if structure is intact
		ValidateFaces();
#endif
	}

	/// <summary>
	/// Remove all faces that have been marked 'removed' from _faces list
	/// </summary>
	private void GarbageCollectFaces()
	{
		for (int i = (int)_faces.Count - 1; i >= 0; --i)
		{
			Face f = _faces[i];
			if (f.Removed)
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
		JPH.Assert(face.Removed);

#if JPH_ENABLE_ASSERTS
		// Make sure that this face is not connected
		Edge e = face.FirstEdge;
		if (e != null)
			do
			{
				JPH.Assert(e.NeighbourEdge == null);
				e = e.NextEdge;
			} while (e != face.FirstEdge);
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
	private static void LinkFace(Edge edge1, Edge edge2)
	{
		// Check not connected yet
		JPH.Assert(edge1.NeighbourEdge == null);
		JPH.Assert(edge2.NeighbourEdge == null);
		JPH.Assert(edge1.mFace != edge2.mFace);

		// Check vertices match
		JPH.Assert(edge1.StartIdx == edge2.NextEdge.StartIdx);
		JPH.Assert(edge2.StartIdx == edge1.NextEdge.StartIdx);

		// Link up
		edge1.NeighbourEdge = edge2;
		edge2.NeighbourEdge = edge1;
	}

	/// <summary>
	/// Unlink this face from all of its neighbours
	/// </summary>
	private static void UnlinkFace(Face face)
	{
		// Unlink from neighbours
		Edge e = face.FirstEdge;
		do
		{
			if (e.NeighbourEdge != null)
			{
				// Validate that neighbour points to us
				JPH.Assert(e.NeighbourEdge.NeighbourEdge == e);

				// Unlink
				e.NeighbourEdge.NeighbourEdge = null;
				e.NeighbourEdge = null;
			}
			e = e.NextEdge;
		} while (e != face.FirstEdge);
	}

	private struct FindEdge_StackEntry
	{
		public Edge FirstEdge;
		public Edge CurrentEdge;
		// Deviation: C# cannot tag the lowest bit of a pointer; this flag holds that tag
		public bool CurrentEdgeTagged;
	}

	/// <summary>
	/// Given one face that faces vertex, find the edges of the faces that are not facing vertex.
	/// Will flag all those faces for removal.
	/// </summary>
	private void FindEdge(Face facingFace, Vec3 vertex, ref List<FullEdge> edges)
	{
		// Assert that we were given an empty array
		JPH.Assert(edges.Count == 0);

		// Should start with a facing face
		JPH.Assert(facingFace.IsFacing(vertex));

		// Flag as removed
		facingFace.Removed = true;

		// Instead of recursing, we build our own stack with the information we need
		const int MaxEdgeLength = 128;
		FindEdge_StackEntry[] stack = new FindEdge_StackEntry[MaxEdgeLength];
		int curStackPos = 0;

		// static_assert(alignof(Edge) >= 2, "Need lowest bit to indicate to tell if we completed the loop");

		// Start with the face / edge provided
		stack[0].FirstEdge = facingFace.FirstEdge;
		stack[0].CurrentEdge = facingFace.FirstEdge;
		stack[0].CurrentEdgeTagged = true; // Set lowest bit of pointer to make it different from the first edge

		for (;;)
		{
			ref FindEdge_StackEntry curEntry = ref stack[curStackPos];

			// Next edge
			Edge rawE = curEntry.CurrentEdge;
			bool rawETagged = curEntry.CurrentEdgeTagged;
			Edge e = rawE; // The lowest bit is held in CurrentEdgeTagged: this is the first edge we're testing if set
			curEntry.CurrentEdge = e.NextEdge;
			curEntry.CurrentEdgeTagged = false;

			// If we're back at the first edge we've completed the face and we're done
			if (!rawETagged && rawE == curEntry.FirstEdge)
			{
				// This face needs to be removed, unlink it now, caller will free
				UnlinkFace(e.mFace);

				// Pop from stack
				if (--curStackPos < 0)
					break;
			}
			else
			{
				// Visit neighbour face
				Edge ne = e.NeighbourEdge;
				if (ne != null)
				{
					Face n = ne.mFace;
					if (!n.Removed)
					{
						// Check if vertex is on the front side of this face
						if (n.IsFacing(vertex))
						{
							// Vertex on front, this face needs to be removed
							n.Removed = true;

							// Add element to the stack of elements to visit
							curStackPos++;
							JPH.Assert(curStackPos < MaxEdgeLength);
							ref FindEdge_StackEntry newEntry = ref stack[curStackPos];
							newEntry.FirstEdge = ne;
							newEntry.CurrentEdge = ne.NextEdge; // We don't need to test this edge again since we came from it
							newEntry.CurrentEdgeTagged = false;
						}
						else
						{
							// Vertex behind, keep edge
							FullEdge full = new();
							full.NeighbourEdge = ne;
							full.StartIdx = e.StartIdx;
							full.EndIdx = ne.StartIdx;
							edges.Add(full);
						}
					}
				}
			}
		}

		// Assert that we have a fully connected loop
#if JPH_ENABLE_ASSERTS
		for (int i = 0; i < (int)edges.Count; ++i)
			JPH.Assert(edges[i].EndIdx == edges[(i + 1) % edges.Count].StartIdx);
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
		Edge nextEdge = inEdge.NextEdge;
		Edge prevEdge = inEdge.GetPreviousEdge();

		// Get the other face
		Edge otherEdge = inEdge.NeighbourEdge;
		Face otherFace = otherEdge.mFace;

		// Check if attempting to merge with self
		JPH.Assert(face != otherFace);


		// Loop over the edges of the other face and make them belong to face
		Edge edge = otherEdge.NextEdge;
		prevEdge.NextEdge = edge;
		for (;;)
		{
			edge.mFace = face;
			if (edge.NextEdge == otherEdge)
			{
				// Terminate when we are back at otherEdge
				edge.NextEdge = nextEdge;
				break;
			}
			edge = edge.NextEdge;
		}

		// If the first edge happens to be inEdge we need to fix it because this edge is no longer part of the face.
		// Note that we replace it with the first edge of the merged face so that if the MergeFace function is called
		// from a loop that loops around the face that it will still terminate after visiting all edges once.
		if (face.FirstEdge == inEdge)
			face.FirstEdge = prevEdge.NextEdge;

		// Free the edges

		// Mark the other face as removed
		otherFace.FirstEdge = null;
		otherFace.Removed = true;

		// Recalculate plane
		face.CalculateNormalAndCentroid(CollectionsMarshal.AsSpan(_positions));

		// Merge conflict lists
		if (face.FurthestPointDistanceSq > otherFace.FurthestPointDistanceSq)
		{
			// This face has a point that's further away, make sure it remains the last one as we add the other points to this faces list
			face.ConflictList.InsertRange(face.ConflictList.Count - 1, otherFace.ConflictList);
		}
		else
		{
			// The other face has a point that's furthest away, add that list at the end.
			face.ConflictList.InsertRange(face.ConflictList.Count, otherFace.ConflictList);
			face.FurthestPointDistanceSq = otherFace.FurthestPointDistanceSq;
		}
		otherFace.ConflictList.Clear();

	}

	/// <summary>
	/// Merges face with a neighbour if it is degenerate (a sliver)
	/// </summary>
	private void MergeDegenerateFace(Face face, ref List<Face> affectedFaces)
	{
		// Check area of face
		if (face.Normal.LengthSq() < MinTriangleAreaSq)
		{
			// Find longest edge, since this face is a sliver this should keep the face convex
			float maxLengthSq = 0.0f;
			Edge longestEdge = null;
			Edge e = face.FirstEdge;
			Vec3 p1 = _positions[e.StartIdx];
			do
			{
				Edge next = e.NextEdge;
				Vec3 p2 = _positions[next.StartIdx];
				float lengthSq = (p2 - p1).LengthSq();
				if (lengthSq >= maxLengthSq)
				{
					maxLengthSq = lengthSq;
					longestEdge = e;
				}
				p1 = p2;
				e = next;
			} while (e != face.FirstEdge);

			// Merge with face on longest edge
			MergeFaces(longestEdge);

			// Remove any invalid edges
			RemoveInvalidEdges(face, ref affectedFaces);
		}
	}

	/// <summary>
	/// Merges any coplanar as well as neighbours that form a non-convex edge into face.
	/// Faces are considered coplanar if the distance^2 of the other face's centroid is smaller than coplanarToleranceSq.
	/// </summary>
	private void MergeCoplanarOrConcaveFaces(Face face, float coplanarToleranceSq, ref List<Face> affectedFaces)
	{
		bool merged = false;

		Edge edge = face.FirstEdge;
		do
		{
			// Store next edge since this edge can be removed
			Edge nextEdge = edge.NextEdge;

			// Test if centroid of one face is above plane of the other face by coplanarToleranceSq.
			// If so we need to merge other face into face.
			Face otherFace = edge.NeighbourEdge.mFace;
			Vec3 deltaCentroid = otherFace.Centroid - face.Centroid;
			float distOtherFaceCentroid = face.Normal.Dot(deltaCentroid);
			float signedDistOtherFaceCentroidSq = MathF.Abs(distOtherFaceCentroid) * distOtherFaceCentroid;
			float distFaceCentroid = -otherFace.Normal.Dot(deltaCentroid);
			float signedDistFaceCentroidSq = MathF.Abs(distFaceCentroid) * distFaceCentroid;
			float faceNormalLenSq = face.Normal.LengthSq();
			float otherFaceNormalLenSq = otherFace.Normal.LengthSq();
			if ((signedDistOtherFaceCentroidSq > -coplanarToleranceSq * faceNormalLenSq
				|| signedDistFaceCentroidSq > -coplanarToleranceSq * otherFaceNormalLenSq)
				&& face.Normal.Dot(otherFace.Normal) > 0.0f) // Never merge faces that are back to back
			{
				MergeFaces(edge);
				merged = true;
			}

			edge = nextEdge;
		} while (edge != face.FirstEdge);

		if (merged)
			RemoveInvalidEdges(face, ref affectedFaces);
	}

	/// <summary>
	/// Mark face as affected if it is not already in the list
	/// </summary>
	private static void MarkAffected(Face face, ref List<Face> affectedFaces)
	{
		if (affectedFaces.IndexOf(face) == -1)
			affectedFaces.Add(face);
	}

	/// <summary>
	/// Removes all invalid edges.
	/// 1. Merges face with faces that share two edges with it since this means face or the other face cannot be convex or the edge is colinear.
	/// 2. Removes edges that are interior to face (that have face on both sides)
	/// Any faces that need to be checked for validity will be added to affectedFaces.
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
			Edge edge = face.FirstEdge;
			Face neighbourFace = edge.NeighbourEdge.mFace;
			do
			{
				Edge nextEdge = edge.NextEdge;
				Face nextNeighbourFace = nextEdge.NeighbourEdge.mFace;

				if (neighbourFace == face)
				{
					// We only remove 1 edge at a time, check if this edge's next edge is our neighbour.
					// If this check fails, we will continue to scan along the edge until we find an edge where this is the case.
					if (edge.NeighbourEdge == nextEdge)
					{
						// This edge leads back to the starting point, this means the edge is interior and needs to be removed

						// Remove edge
						Edge prevEdge = edge.GetPreviousEdge();
						prevEdge.NextEdge = nextEdge.NextEdge;
						if (face.FirstEdge == edge || face.FirstEdge == nextEdge)
							face.FirstEdge = prevEdge;


						// Check if face now has only 2 edges left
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
					Edge neighbourEdge = nextEdge.NeighbourEdge;
					Edge nextNeighbourEdge = neighbourEdge.NextEdge;
					if (neighbourFace.FirstEdge == nextNeighbourEdge)
						neighbourFace.FirstEdge = neighbourEdge;
					neighbourEdge.NextEdge = nextNeighbourEdge.NextEdge;
					neighbourEdge.NeighbourEdge = edge;

					// Then merge my own edges
					if (face.FirstEdge == nextEdge)
						face.FirstEdge = edge;
					edge.NextEdge = nextEdge.NextEdge;
					edge.NeighbourEdge = neighbourEdge;


					// Check if neighbour has only 2 edges left
					if (!RemoveTwoEdgeFace(neighbourFace, ref affectedFaces))
					{
						// No, we need to recalculate its plane
						neighbourFace.CalculateNormalAndCentroid(CollectionsMarshal.AsSpan(_positions));

						// Mark neighbour face as affected
						MarkAffected(neighbourFace, ref affectedFaces);
					}

					// Check if face now has only 2 edges left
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

			} while (edge != face.FirstEdge);
		} while (removed);

		// Recalculate plane?
		if (recalculatePlane)
			face.CalculateNormalAndCentroid(CollectionsMarshal.AsSpan(_positions));
	}

	/// <summary>
	/// Removes face if it consists of only 2 edges, linking its neighbouring faces together
	/// Any faces that need to be checked for validity will be added to affectedFaces.
	/// </summary>
	/// <returns>True if face was removed.</returns>
	private bool RemoveTwoEdgeFace(Face face, ref List<Face> affectedFaces)
	{
		// Check if this face contains only 2 edges
		Edge edge = face.FirstEdge;
		Edge nextEdge = edge.NextEdge;
		JPH.Assert(edge != nextEdge); // 1 edge faces should not exist
		if (nextEdge.NextEdge == edge)
		{

			// Schedule both neighbours for re-checking
			Edge neighbourEdge = edge.NeighbourEdge;
			Face neighbourFace = neighbourEdge.mFace;
			Edge nextNeighbourEdge = nextEdge.NeighbourEdge;
			Face nextNeighbourFace = nextNeighbourEdge.mFace;
			MarkAffected(neighbourFace, ref affectedFaces);
			MarkAffected(nextNeighbourFace, ref affectedFaces);

			// Link my neighbours to each other
			neighbourEdge.NeighbourEdge = nextNeighbourEdge;
			nextNeighbourEdge.NeighbourEdge = neighbourEdge;

			// Unlink my edges
			edge.NeighbourEdge = null;
			nextEdge.NeighbourEdge = null;

			// Mark this face as removed
			face.Removed = true;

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

		Edge e = face.FirstEdge;
		do
		{
			Trace($"\te:0x{RuntimeHelpers.GetHashCode(e):x} {{ i:{e.StartIdx} e:0x{RuntimeHelpers.GetHashCode(e.NeighbourEdge):x} f:0x{RuntimeHelpers.GetHashCode(e.NeighbourEdge.mFace):x} }}");
			e = e.NextEdge;
		} while (e != face.FirstEdge);
	}

	/// <summary>
	/// Dumps the text representation of all faces to the TTY
	/// </summary>
	private void DumpFaces()
	{
		Trace("Dump Faces:");

		foreach (Face f in _faces)
			if (!f.Removed)
				DumpFace(f);
	}

	/// <summary>
	/// Check consistency of 1 face
	/// </summary>
	private void ValidateFace(Face face)
	{
		if (face.Removed)
		{
			Edge e = face.FirstEdge;
			if (e != null)
				do
				{
					JPH.Assert(e.NeighbourEdge == null);
					e = e.NextEdge;
				} while (e != face.FirstEdge);
		}
		else
		{
			int edgeCount = 0;

			Edge e = face.FirstEdge;
			do
			{
				// Count edge
				++edgeCount;

				// Validate that adjacent faces are all different
				if (_faces.Count > 2)
					for (Edge otherEdge = e.NextEdge; otherEdge != face.FirstEdge; otherEdge = otherEdge.NextEdge)
						JPH.Assert(e.NeighbourEdge.mFace != otherEdge.NeighbourEdge.mFace);

				// Assert that the face is correct
				JPH.Assert(e.mFace == face);

				// Assert that we have a neighbour
				Edge nbEdge = e.NeighbourEdge;
				JPH.Assert(nbEdge != null);
				if (nbEdge != null)
				{
					// Assert that our neighbours edge points to us
					JPH.Assert(nbEdge.NeighbourEdge == e);

					// Assert that it belongs to a different face
					JPH.Assert(nbEdge.mFace != face);

					// Assert that the next edge of the neighbour points to the same vertex as this edge's vertex
					JPH.Assert(nbEdge.NextEdge.StartIdx == e.StartIdx);

					// Assert that my next edge points to the same vertex as my neighbours vertex
					JPH.Assert(e.NextEdge.StartIdx == nbEdge.StartIdx);
				}
				e = e.NextEdge;
			} while (e != face.FirstEdge);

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
	/// List of faces that are part of the hull (if !Removed)
	/// </summary>
	private readonly List<Face> _faces = new();

	private struct Coplanar
	{
		/// <summary>
		/// Index in _positions
		/// </summary>
		public int PositionIdx;
		/// <summary>
		/// Distance to the edge of closest face (should be &gt; 0)
		/// </summary>
		public float DistanceSq;
	}

	/// <summary>
	/// List of positions that are coplanar to a face but outside of the face, these are added to the hull at the end
	/// </summary>
	private List<Coplanar> _coplanarList = new();

}
