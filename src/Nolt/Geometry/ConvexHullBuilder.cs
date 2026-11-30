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
		public Edge(Face inFace, int inStartIdx)
		{
			mFace = inFace;
			mStartIdx = inStartIdx;
		}

		/// <summary>
		/// Get the previous edge
		/// </summary>
		public Edge GetPreviousEdge()
		{
			Edge prev_edge = this;
			while (prev_edge.mNextEdge != this)
				prev_edge = prev_edge.mNextEdge;
			return prev_edge;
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
		public void Initialize(int inIdx0, int inIdx1, int inIdx2, ReadOnlySpan<Vec3> inPositions)
		{
			JPH.Assert(mFirstEdge == null);
			JPH.Assert(inIdx0 != inIdx1 && inIdx0 != inIdx2 && inIdx1 != inIdx2);

			// Create 3 edges
			Edge e0 = new Edge(this, inIdx0);
			Edge e1 = new Edge(this, inIdx1);
			Edge e2 = new Edge(this, inIdx2);

			// Link edges
			e0.mNextEdge = e1;
			e1.mNextEdge = e2;
			e2.mNextEdge = e0;
			mFirstEdge = e0;

			CalculateNormalAndCentroid(inPositions);
		}

		/// <summary>
		/// Calculates the centroid and normal for this face
		/// </summary>
		public void CalculateNormalAndCentroid(ReadOnlySpan<Vec3> inPositions)
		{
			// Get point that we use to construct a triangle fan
			Edge e = mFirstEdge;
			Vec3 y0 = inPositions[e.mStartIdx];

			// Get the 2nd point
			e = e.mNextEdge;
			Vec3 y1 = inPositions[e.mStartIdx];

			// Start accumulating the centroid
			mCentroid = y0 + y1;
			int n = 2;

			// Start accumulating the normal
			mNormal = Vec3.sZero();

			// Loop over remaining edges accumulating normals in a triangle fan fashion
			for (e = e.mNextEdge; e != mFirstEdge; e = e.mNextEdge)
			{
				// Get the 3rd point
				Vec3 y2 = inPositions[e.mStartIdx];

				// Calculate edges (counter clockwise)
				Vec3 e0 = y1 - y0;
				Vec3 e1 = y2 - y1;
				Vec3 e2 = y0 - y2;

				// The best normal is calculated by using the two shortest edges
				// See: https://box2d.org/posts/2014/01/troublesome-triangle/
				// The difference in normals is most pronounced when one edge is much smaller than the others (in which case the others must have roughly the same length).
				// Therefore we can suffice by just picking the shortest from 2 edges and use that with the 3rd edge to calculate the normal.
				// We first check which of the edges is shorter: e1 or e2
				UVec4 e1_shorter_than_e2 = Vec4.sLess(e1.DotV4(e1), e2.DotV4(e2));

				// We calculate both normals and then select the one that had the shortest edge for our normal (this avoids branching)
				Vec3 normal_e01 = e0.Cross(e1);
				Vec3 normal_e02 = e2.Cross(e0);
				mNormal += Vec3.sSelect(normal_e02, normal_e01, e1_shorter_than_e2);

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
		public bool IsFacing(Vec3Arg inPosition)
		{
			JPH.Assert(!mRemoved);
			return mNormal.Dot(inPosition - mCentroid) > 0.0f;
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
		public List<int> mConflictList = new List<int>();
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
	public ConvexHullBuilder(List<Vec3> inPositions)
	{
		mPositions = inPositions;
	}

	/// <summary>
	/// Destructor
	/// </summary>
	public void Dispose()
	{
		FreeFaces();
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
	public EResult Initialize(int inMaxVertices, float inTolerance, out string outError)
	{
		outError = default;

		// Free the faces possibly left over from an earlier hull
		FreeFaces();

		// Test that we have at least 3 points
		if (mPositions.Count < 3)
		{
			outError = "Need at least 3 points to make a hull";
			return EResult.TooFewPoints;
		}

		// Determine a suitable tolerance for detecting that points are coplanar
		float coplanar_tolerance_sq = Square(DetermineCoplanarDistance());

		// Increase desired tolerance if accuracy doesn't allow it
		float tolerance_sq = (coplanar_tolerance_sq < Square(inTolerance) ? Square(inTolerance) : coplanar_tolerance_sq);

		// Find point furthest from the origin
		int idx1 = -1;
		float max_dist_sq = -1.0f;
		for (int i = 0; i < (int)mPositions.Count; ++i)
		{
			float dist_sq = mPositions[i].LengthSq();
			if (dist_sq > max_dist_sq)
			{
				max_dist_sq = dist_sq;
				idx1 = i;
			}
		}
		JPH.Assert(idx1 >= 0);

		// Find point that is furthest away from this point
		int idx2 = -1;
		max_dist_sq = -1.0f;
		for (int i = 0; i < (int)mPositions.Count; ++i)
			if (i != idx1)
			{
				float dist_sq = (mPositions[i] - mPositions[idx1]).LengthSq();
				if (dist_sq > max_dist_sq)
				{
					max_dist_sq = dist_sq;
					idx2 = i;
				}
			}
		JPH.Assert(idx2 >= 0);

		// Find point that forms the biggest triangle
		int idx3 = -1;
		float best_triangle_area_sq = -1.0f;
		for (int i = 0; i < (int)mPositions.Count; ++i)
			if (i != idx1 && i != idx2)
			{
				float triangle_area_sq = (mPositions[idx1] - mPositions[i]).Cross(mPositions[idx2] - mPositions[i]).LengthSq();
				if (triangle_area_sq > best_triangle_area_sq)
				{
					best_triangle_area_sq = triangle_area_sq;
					idx3 = i;
				}
			}
		JPH.Assert(idx3 >= 0);
		if (best_triangle_area_sq < cMinTriangleAreaSq)
		{
			outError = "Could not find a suitable initial triangle because its area was too small";
			return EResult.Degenerate;
		}

		// Check if we have only 3 vertices
		if (mPositions.Count == 3)
		{
			// Create two triangles (back to back)
			Face t1_3 = CreateTriangle(idx1, idx2, idx3);
			Face t2_3 = CreateTriangle(idx1, idx3, idx2);

			// Link faces edges
			sLinkFace(t1_3.mFirstEdge, t2_3.mFirstEdge.mNextEdge.mNextEdge);
			sLinkFace(t1_3.mFirstEdge.mNextEdge, t2_3.mFirstEdge.mNextEdge);
			sLinkFace(t1_3.mFirstEdge.mNextEdge.mNextEdge, t2_3.mFirstEdge);


			return EResult.Success;
		}

		// Find point that forms the biggest tetrahedron
		Vec3 initial_plane_normal = (mPositions[idx2] - mPositions[idx1]).Cross(mPositions[idx3] - mPositions[idx1]).Normalized();
		Vec3 initial_plane_centroid = (mPositions[idx1] + mPositions[idx2] + mPositions[idx3]) / 3.0f;
		int idx4 = -1;
		float max_dist = 0.0f;
		for (int i = 0; i < (int)mPositions.Count; ++i)
			if (i != idx1 && i != idx2 && i != idx3)
			{
				float dist = (mPositions[i] - initial_plane_centroid).Dot(initial_plane_normal);
				if (MathF.Abs(dist) > MathF.Abs(max_dist))
				{
					max_dist = dist;
					idx4 = i;
				}
			}

		// Check if the hull is coplanar
		if (Square(max_dist) <= Square(cCoplanarSlopFactor) * coplanar_tolerance_sq)
		{
			// First project all points in 2D space
			Vec3 base1 = initial_plane_normal.GetNormalizedPerpendicular();
			Vec3 base2 = initial_plane_normal.Cross(base1);
			List<Vec3> positions_2d = new List<Vec3>();
			positions_2d.EnsureCapacity(mPositions.Count);
			foreach (Vec3 v in mPositions)
				positions_2d.Add(new Vec3(base1.Dot(v), base2.Dot(v), 0.0f));

			// Build hull
			List<int> edges_2d = new List<int>();
			ConvexHullBuilder2D builder_2d = new ConvexHullBuilder2D(positions_2d);
			ConvexHullBuilder2D.EResult result = builder_2d.Initialize(idx1, idx2, idx3, inMaxVertices, inTolerance, ref edges_2d);

			// Create faces (back to back)
			Face f1 = CreateFace();
			Face f2 = CreateFace();

			// Create edges for face 1
			List<Edge> edges_f1 = new List<Edge>();
			edges_f1.EnsureCapacity(edges_2d.Count);
			foreach (int start_idx in edges_2d)
			{
				Edge edge = new Edge(f1, start_idx);
				if (edges_f1.Count == 0)
					f1.mFirstEdge = edge;
				else
					edges_f1[^1].mNextEdge = edge;
				edges_f1.Add(edge);
			}
			edges_f1[^1].mNextEdge = f1.mFirstEdge;

			// Create edges for face 2
			List<Edge> edges_f2 = new List<Edge>();
			edges_f2.EnsureCapacity(edges_2d.Count);
			for (int i = (int)edges_2d.Count - 1; i >= 0; --i)
			{
				Edge edge = new Edge(f2, edges_2d[i]);
				if (edges_f2.Count == 0)
					f2.mFirstEdge = edge;
				else
					edges_f2[^1].mNextEdge = edge;
				edges_f2.Add(edge);
			}
			edges_f2[^1].mNextEdge = f2.mFirstEdge;

			// Link edges
			for (size_t i = 0; i < (size_t)edges_2d.Count; ++i)
				sLinkFace(edges_f1[(int)i], edges_f2[(int)((2 * (size_t)edges_2d.Count - 2 - i) % (size_t)edges_2d.Count)]);

			// Calculate the plane for both faces
			f1.CalculateNormalAndCentroid(CollectionsMarshal.AsSpan(mPositions));
			f2.mNormal = -f1.mNormal;
			f2.mCentroid = f1.mCentroid;


			return result == ConvexHullBuilder2D.EResult.MaxVerticesReached ? EResult.MaxVerticesReached : EResult.Success;
		}

		// Ensure the planes are facing outwards
		if (max_dist < 0.0f)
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
		for (int idx = 0; idx < (int)mPositions.Count; ++idx)
			if (idx != idx1 && idx != idx2 && idx != idx3 && idx != idx4)
				AssignPointToFace(idx, faces, tolerance_sq);


		// Overestimate of the actual amount of vertices we use, for limiting the amount of vertices in the hull
		int num_vertices_used = 4;

		// Loop through the remainder of the points and add them
		for (;;)
		{
			// Find the face with the furthest point on it
			Face face_with_furthest_point = null;
			float furthest_dist_sq = 0.0f;
			foreach (Face f in mFaces)
				if (f.mFurthestPointDistanceSq > furthest_dist_sq)
				{
					furthest_dist_sq = f.mFurthestPointDistanceSq;
					face_with_furthest_point = f;
				}

			int furthest_point_idx;
			if (face_with_furthest_point != null)
			{
				// Take the furthest point
				furthest_point_idx = face_with_furthest_point.mConflictList[^1];
				face_with_furthest_point.mConflictList.RemoveAt(face_with_furthest_point.mConflictList.Count - 1);
			}
			else if (!(mCoplanarList.Count == 0))
			{
				// Try to assign points to faces (this also recalculates the distance to the hull for the coplanar vertices)
				List<Coplanar> coplanar = new List<Coplanar>();
				(mCoplanarList, coplanar) = (coplanar, mCoplanarList);
				bool added = false;
				foreach (Coplanar c in coplanar)
					added |= AssignPointToFace(c.mPositionIdx, mFaces, tolerance_sq);

				// If we were able to assign a point, loop again to pick it up
				if (added)
					continue;

				// If the coplanar list is empty, there are no points left and we're done
				if (mCoplanarList.Count == 0)
					break;

				do
				{
					// Find the vertex that is furthest from the hull
					size_t best_idx = 0;
					float best_dist_sq = mCoplanarList[0].mDistanceSq;
					for (size_t idx = 1; idx < (size_t)mCoplanarList.Count; ++idx)
					{
						Coplanar c = mCoplanarList[(int)idx];
						if (c.mDistanceSq > best_dist_sq)
						{
							best_idx = idx;
							best_dist_sq = c.mDistanceSq;
						}
					}

					// Swap it to the end
					(mCoplanarList[(int)best_idx], mCoplanarList[^1]) = (mCoplanarList[^1], mCoplanarList[(int)best_idx]);

					// Remove it
					furthest_point_idx = mCoplanarList[^1].mPositionIdx;
					mCoplanarList.RemoveAt(mCoplanarList.Count - 1);

					// Find the face for which the point is furthest away
					GetFaceForPoint(mPositions[furthest_point_idx], mFaces, out face_with_furthest_point, out best_dist_sq);
				} while (!(mCoplanarList.Count == 0) && face_with_furthest_point == null);

				if (face_with_furthest_point == null)
					break;
			}
			else
			{
				// If there are no more vertices, we're done
				break;
			}

			// Check if we have a limit on the max vertices that we should produce
			if (num_vertices_used >= inMaxVertices)
			{
				// Count the actual amount of used vertices (we did not take the removal of any vertices into account)
				num_vertices_used = GetNumVerticesUsed();

				// Check if there are too many
				if (num_vertices_used >= inMaxVertices)
					return EResult.MaxVerticesReached;
			}

			// We're about to add another vertex
			++num_vertices_used;

			// Add the point to the hull
			List<Face> new_faces = new List<Face>();
			AddPoint(face_with_furthest_point, furthest_point_idx, coplanar_tolerance_sq, ref new_faces);

			// Redistribute points on conflict lists belonging to removed faces
			foreach (Face face in mFaces)
				if (face.mRemoved)
					foreach (int idx in face.mConflictList)
						AssignPointToFace(idx, new_faces, tolerance_sq);

			// Permanently delete faces that we removed in AddPoint()
			GarbageCollectFaces();

		}

		// Check if we are left with a hull. It is possible that hull building fails if the points are nearly coplanar.
		if (mFaces.Count < 2)
		{
			outError = "Too few faces in hull";
			return EResult.TooFewFaces;
		}

		return EResult.Success;
	}

	/// <summary>
	/// Returns the amount of vertices that are currently used by the hull
	/// </summary>
	public int GetNumVerticesUsed()
	{
		UnorderedSet<int> used_verts = new UnorderedSet<int>();
		used_verts.reserve((uint32)mPositions.Count);
		foreach (Face f in mFaces)
		{
			Edge e = f.mFirstEdge;
			do
			{
				used_verts.insert(e.mStartIdx);
				e = e.mNextEdge;
			} while (e != f.mFirstEdge);
		}
		return (int)used_verts.size();
	}

	/// <summary>
	/// Returns true if the hull contains a polygon with inIndices (counter clockwise indices in mPositions)
	/// </summary>
	public bool ContainsFace(List<int> inIndices)
	{
		foreach (Face f in mFaces)
		{
			Edge e = f.mFirstEdge;
			int index = inIndices.IndexOf(e.mStartIdx);
			if (index != -1)
			{
				size_t matches = 0;

				do
				{
					// Check if index matches
					if (inIndices[index] != e.mStartIdx)
						break;

					// Increment number of matches
					matches++;

					// Next index in list of inIndices
					index++;
					if (index == inIndices.Count)
						index = 0;

					// Next edge
					e = e.mNextEdge;
				} while (e != f.mFirstEdge);

				if (matches == (size_t)inIndices.Count)
					return true;
			}
		}

		return false;
	}

	/// <summary>
	/// Calculate the center of mass and the volume of the current convex hull
	/// </summary>
	public void GetCenterOfMassAndVolume(out Vec3 outCenterOfMass, out float outVolume)
	{
		// Fourth point is the average of all face centroids
		Vec3 v4 = Vec3.sZero();
		foreach (Face f in mFaces)
			v4 += f.mCentroid;
		v4 /= (float)mFaces.Count;

		// Calculate mass and center of mass of this convex hull by summing all tetrahedrons
		outVolume = 0.0f;
		outCenterOfMass = Vec3.sZero();
		foreach (Face f in mFaces)
		{
			// Get the first vertex that we'll use to create a triangle fan
			Edge e = f.mFirstEdge;
			Vec3 v1 = mPositions[e.mStartIdx];

			// Get the second vertex
			e = e.mNextEdge;
			Vec3 v2 = mPositions[e.mStartIdx];

			for (e = e.mNextEdge; e != f.mFirstEdge; e = e.mNextEdge)
			{
				// Fetch the last point of the triangle
				Vec3 v3 = mPositions[e.mStartIdx];

				// Calculate center of mass and mass of this tetrahedron,
				// see: https://en.wikipedia.org/wiki/Tetrahedron#Volume
				float volume_tetrahedron = (v1 - v4).Dot((v2 - v4).Cross(v3 - v4)); // Needs to be divided by 6, postpone this until the end of the loop
				Vec3 center_of_mass_tetrahedron = v1 + v2 + v3 + v4; // Needs to be divided by 4, postpone this until the end of the loop

				// Accumulate results
				outVolume += volume_tetrahedron;
				outCenterOfMass += volume_tetrahedron * center_of_mass_tetrahedron;

				// Update v2 for next triangle
				v2 = v3;
			}
		}

		// Calculate center of mass, fall back to average point in case there is no volume (everything is on a plane in this case)
		if (outVolume > FLT_EPSILON)
			outCenterOfMass /= 4.0f * outVolume;
		else
			outCenterOfMass = v4;

		outVolume /= 6.0f;
	}

	/// <summary>
	/// Determines the point that is furthest outside of the hull and reports how far it is outside of the hull (which indicates a failure during hull building)
	/// @param outFaceWithMaxError The face that caused the error
	/// @param outMaxError The maximum distance of a point to the hull
	/// @param outMaxErrorPositionIdx The index of the point that had this distance
	/// @param outCoplanarDistance Points that are less than this distance from the hull are considered on the hull. This should be used as a lowerbound for the allowed error.
	/// </summary>
	public void DetermineMaxError(out Face outFaceWithMaxError, out float outMaxError, out int outMaxErrorPositionIdx, out float outCoplanarDistance)
	{
		outCoplanarDistance = DetermineCoplanarDistance();

		// This measures the distance from a polygon to the furthest point outside of the hull
		float max_error = 0.0f;
		Face max_error_face = null;
		int max_error_point = -1;

		for (int i = 0; i < (int)mPositions.Count; ++i)
		{
			Vec3 v = mPositions[i];

			// This measures the closest edge from all faces to point v
			// Note that we take the min of all faces since there may be multiple near coplanar faces so if we were to test this per face
			// we may find that a point is outside of a polygon and mark it as an error, while it is actually inside a nearly coplanar
			// polygon.
			float min_edge_dist_sq = FLT_MAX;
			Face min_edge_dist_face = null;

			foreach (Face f in mFaces)
			{
				// Check if point is on or in front of plane
				float normal_len = f.mNormal.Length();
				JPH.Assert(normal_len > 0.0f);
				float plane_dist = f.mNormal.Dot(v - f.mCentroid) / normal_len;
				if (plane_dist > -cCoplanarSlopFactor * outCoplanarDistance)
				{
					// Check distance to the edges of this face
					float edge_dist_sq = GetDistanceToEdgeSq(v, f);
					if (edge_dist_sq < min_edge_dist_sq)
					{
						min_edge_dist_sq = edge_dist_sq;
						min_edge_dist_face = f;
					}

					// If the point is inside the polygon and the point is in front of the plane, measure the distance
					if (edge_dist_sq == 0.0f && plane_dist > max_error)
					{
						max_error = plane_dist;
						max_error_face = f;
						max_error_point = i;
					}
				}
			}

			// If the minimum distance to an edge is further than our current max error, we use that as max error
			float min_edge_dist = Sqrt(min_edge_dist_sq);
			if (min_edge_dist_face != null && min_edge_dist > max_error)
			{
				max_error = min_edge_dist;
				max_error_face = min_edge_dist_face;
				max_error_point = i;
			}
		}

		outFaceWithMaxError = max_error_face;
		outMaxError = max_error;
		outMaxErrorPositionIdx = max_error_point;
	}

	/// <summary>
	/// Access to the created faces. Memory is owned by the convex hull builder.
	/// </summary>
	public List<Face> GetFaces() { return mFaces; }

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
		foreach (Vec3 v in mPositions)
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
	private void GetFaceForPoint(Vec3Arg inPoint, List<Face> inFaces, out Face outFace, out float outDistSq)
	{
		outFace = null;
		outDistSq = 0.0f;

		foreach (Face f in inFaces)
			if (!f.mRemoved)
			{
				// Determine distance to face
				float dot = f.mNormal.Dot(inPoint - f.mCentroid);
				if (dot > 0.0f)
				{
					float dist_sq = dot * dot / f.mNormal.LengthSq();
					if (dist_sq > outDistSq)
					{
						outFace = f;
						outDistSq = dist_sq;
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
	private float GetDistanceToEdgeSq(Vec3Arg inPoint, Face inFace)
	{
		bool all_inside = true;
		float edge_dist_sq = FLT_MAX;

		// Test if it is inside the edges of the polygon
		Edge edge = inFace.mFirstEdge;
		Vec3 p1 = mPositions[edge.GetPreviousEdge().mStartIdx];
		do
		{
			Vec3 p2 = mPositions[edge.mStartIdx];
			if ((p2 - p1).Cross(inPoint - p1).Dot(inFace.mNormal) < 0.0f)
			{
				// It is outside
				all_inside = false;

				// Measure distance to this edge
				uint32 s;
				edge_dist_sq = (ClosestPoint.GetClosestPointOnLine(p1 - inPoint, p2 - inPoint, out s).LengthSq() < edge_dist_sq ? ClosestPoint.GetClosestPointOnLine(p1 - inPoint, p2 - inPoint, out s).LengthSq() : edge_dist_sq);
			}
			p1 = p2;
			edge = edge.mNextEdge;
		} while (edge != inFace.mFirstEdge);

		return all_inside ? 0.0f : edge_dist_sq;
	}

	/// <summary>
	/// Assigns a position to one of the supplied faces based on which face is closest.
	/// @param inPositionIdx Index of the position to add
	/// @param inFaces List of faces to consider
	/// @param inToleranceSq Tolerance of the hull, if the point is closer to the face than this, we ignore it
	/// @return True if point was assigned, false if it was discarded or added to the coplanar list
	/// </summary>
	private bool AssignPointToFace(int inPositionIdx, List<Face> inFaces, float inToleranceSq)
	{
		Vec3 point = mPositions[inPositionIdx];

		// Find the face for which the point is furthest away
		Face best_face;
		float best_dist_sq;
		GetFaceForPoint(point, inFaces, out best_face, out best_dist_sq);

		if (best_face != null)
		{
			// Check if this point is within the tolerance margin to the plane
			if (best_dist_sq <= inToleranceSq)
			{
				// Check distance to edges
				float dist_to_edge_sq = GetDistanceToEdgeSq(point, best_face);
				if (dist_to_edge_sq > inToleranceSq)
				{
					// Point is outside of the face and too far away to discard
					mCoplanarList.Add(new Coplanar { mPositionIdx = inPositionIdx, mDistanceSq = dist_to_edge_sq });
				}
			}
			else
			{
				// This point is in front of the face, add it to the conflict list
				if (best_dist_sq > best_face.mFurthestPointDistanceSq)
				{
					// This point is further away than any others, update the distance and add point as last point
					best_face.mFurthestPointDistanceSq = best_dist_sq;
					best_face.mConflictList.Add(inPositionIdx);
				}
				else
				{
					// Not the furthest point, add it as the before last point
					best_face.mConflictList.Insert(0 + best_face.mConflictList.Count - 1, inPositionIdx);
				}

				return true;
			}
		}

		return false;
	}

	/// <summary>
	/// Add a new point to the convex hull
	/// </summary>
	private void AddPoint(Face inFacingFace, int inIdx, float inCoplanarToleranceSq, ref List<Face> outNewFaces)
	{
		// Get position
		Vec3 pos = mPositions[inIdx];


#if JPH_ENABLE_ASSERTS
		// Check if structure is intact
		ValidateFaces();
#endif

		// Find edge of convex hull of faces that are not facing the new vertex
		List<FullEdge> edges = new List<FullEdge>();
		FindEdge(inFacingFace, pos, ref edges);
		JPH.Assert(edges.Count >= 3);

		// Create new faces
		outNewFaces.EnsureCapacity(edges.Count);
		foreach (FullEdge e in edges)
		{
			JPH.Assert(e.mStartIdx != e.mEndIdx);
			Face f = CreateTriangle(e.mStartIdx, e.mEndIdx, inIdx);
			outNewFaces.Add(f);
		}

		// Link edges
		for (size_t i = 0; i < (size_t)outNewFaces.Count; ++i)
		{
			sLinkFace(outNewFaces[(int)i].mFirstEdge, edges[(int)i].mNeighbourEdge);
			sLinkFace(outNewFaces[(int)i].mFirstEdge.mNextEdge, outNewFaces[(int)((i + 1) % (size_t)outNewFaces.Count)].mFirstEdge.mNextEdge.mNextEdge);
		}

		// Loop on faces that were modified until nothing needs to be checked anymore
		List<Face> affected_faces = new List<Face>(outNewFaces);
		while (!(affected_faces.Count == 0))
		{
			// Take the next face
			Face face = affected_faces[^1];
			affected_faces.RemoveAt(affected_faces.Count - 1);

			if (!face.mRemoved)
			{
				// Merge with neighbour if this is a degenerate face
				MergeDegenerateFace(face, ref affected_faces);

				// Merge with coplanar neighbours (or when the neighbour forms a concave edge)
				if (!face.mRemoved)
					MergeCoplanarOrConcaveFaces(face, inCoplanarToleranceSq, ref affected_faces);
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
		for (int i = (int)mFaces.Count - 1; i >= 0; --i)
		{
			Face f = mFaces[i];
			if (f.mRemoved)
			{
				FreeFace(f);
				mFaces.RemoveAt(i);
			}
		}
	}

	/// <summary>
	/// Create a new face
	/// </summary>
	private Face CreateFace()
	{
		// Call provider to create face
		Face f = new Face();


		// Add to list
		mFaces.Add(f);
		return f;
	}

	/// <summary>
	/// Create a new triangle
	/// </summary>
	private Face CreateTriangle(int inIdx1, int inIdx2, int inIdx3)
	{
		Face f = CreateFace();
		f.Initialize(inIdx1, inIdx2, inIdx3, CollectionsMarshal.AsSpan(mPositions));
		return f;
	}

	/// <summary>
	/// Delete a face (checking that it is not connected to any other faces)
	/// </summary>
	private void FreeFace(Face inFace)
	{
		JPH.Assert(inFace.mRemoved);

#if JPH_ENABLE_ASSERTS
		// Make sure that this face is not connected
		Edge e = inFace.mFirstEdge;
		if (e != null)
			do
			{
				JPH.Assert(e.mNeighbourEdge == null);
				e = e.mNextEdge;
			} while (e != inFace.mFirstEdge);
#endif

		// Free the face
		inFace.Dispose();
	}

	/// <summary>
	/// Release all faces and edges
	/// </summary>
	private void FreeFaces()
	{
		foreach (Face f in mFaces)
		{
			f.Dispose(); // delete f
		}
		mFaces.Clear();
	}

	/// <summary>
	/// Link face edge to other face edge
	/// </summary>
	private static void sLinkFace(Edge inEdge1, Edge inEdge2)
	{
		// Check not connected yet
		JPH.Assert(inEdge1.mNeighbourEdge == null);
		JPH.Assert(inEdge2.mNeighbourEdge == null);
		JPH.Assert(inEdge1.mFace != inEdge2.mFace);

		// Check vertices match
		JPH.Assert(inEdge1.mStartIdx == inEdge2.mNextEdge.mStartIdx);
		JPH.Assert(inEdge2.mStartIdx == inEdge1.mNextEdge.mStartIdx);

		// Link up
		inEdge1.mNeighbourEdge = inEdge2;
		inEdge2.mNeighbourEdge = inEdge1;
	}

	/// <summary>
	/// Unlink this face from all of its neighbours
	/// </summary>
	private static void sUnlinkFace(Face inFace)
	{
		// Unlink from neighbours
		Edge e = inFace.mFirstEdge;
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
		} while (e != inFace.mFirstEdge);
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
	private void FindEdge(Face inFacingFace, Vec3Arg inVertex, ref List<FullEdge> outEdges)
	{
		// Assert that we were given an empty array
		JPH.Assert(outEdges.Count == 0);

		// Should start with a facing face
		JPH.Assert(inFacingFace.IsFacing(inVertex));

		// Flag as removed
		inFacingFace.mRemoved = true;

		// Instead of recursing, we build our own stack with the information we need
		const int cMaxEdgeLength = 128;
		FindEdge_StackEntry[] stack = new FindEdge_StackEntry[cMaxEdgeLength];
		int cur_stack_pos = 0;

		// static_assert(alignof(Edge) >= 2, "Need lowest bit to indicate to tell if we completed the loop");

		// Start with the face / edge provided
		stack[0].mFirstEdge = inFacingFace.mFirstEdge;
		stack[0].mCurrentEdge = inFacingFace.mFirstEdge;
		stack[0].mCurrentEdgeTagged = true; // Set lowest bit of pointer to make it different from the first edge

		for (;;)
		{
			ref FindEdge_StackEntry cur_entry = ref stack[cur_stack_pos];

			// Next edge
			Edge raw_e = cur_entry.mCurrentEdge;
			bool raw_e_tagged = cur_entry.mCurrentEdgeTagged;
			Edge e = raw_e; // The lowest bit is held in mCurrentEdgeTagged: this is the first edge we're testing if set
			cur_entry.mCurrentEdge = e.mNextEdge;
			cur_entry.mCurrentEdgeTagged = false;

			// If we're back at the first edge we've completed the face and we're done
			if (!raw_e_tagged && raw_e == cur_entry.mFirstEdge)
			{
				// This face needs to be removed, unlink it now, caller will free
				sUnlinkFace(e.mFace);

				// Pop from stack
				if (--cur_stack_pos < 0)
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
						if (n.IsFacing(inVertex))
						{
							// Vertex on front, this face needs to be removed
							n.mRemoved = true;

							// Add element to the stack of elements to visit
							cur_stack_pos++;
							JPH.Assert(cur_stack_pos < cMaxEdgeLength);
							ref FindEdge_StackEntry new_entry = ref stack[cur_stack_pos];
							new_entry.mFirstEdge = ne;
							new_entry.mCurrentEdge = ne.mNextEdge; // We don't need to test this edge again since we came from it
							new_entry.mCurrentEdgeTagged = false;
						}
						else
						{
							// Vertex behind, keep edge
							FullEdge full = new FullEdge();
							full.mNeighbourEdge = ne;
							full.mStartIdx = e.mStartIdx;
							full.mEndIdx = ne.mStartIdx;
							outEdges.Add(full);
						}
					}
				}
			}
		}

		// Assert that we have a fully connected loop
#if JPH_ENABLE_ASSERTS
		for (int i = 0; i < (int)outEdges.Count; ++i)
			JPH.Assert(outEdges[i].mEndIdx == outEdges[(i + 1) % outEdges.Count].mStartIdx);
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
		Edge next_edge = inEdge.mNextEdge;
		Edge prev_edge = inEdge.GetPreviousEdge();

		// Get the other face
		Edge other_edge = inEdge.mNeighbourEdge;
		Face other_face = other_edge.mFace;

		// Check if attempting to merge with self
		JPH.Assert(face != other_face);


		// Loop over the edges of the other face and make them belong to inFace
		Edge edge = other_edge.mNextEdge;
		prev_edge.mNextEdge = edge;
		for (;;)
		{
			edge.mFace = face;
			if (edge.mNextEdge == other_edge)
			{
				// Terminate when we are back at other_edge
				edge.mNextEdge = next_edge;
				break;
			}
			edge = edge.mNextEdge;
		}

		// If the first edge happens to be inEdge we need to fix it because this edge is no longer part of the face.
		// Note that we replace it with the first edge of the merged face so that if the MergeFace function is called
		// from a loop that loops around the face that it will still terminate after visiting all edges once.
		if (face.mFirstEdge == inEdge)
			face.mFirstEdge = prev_edge.mNextEdge;

		// Free the edges

		// Mark the other face as removed
		other_face.mFirstEdge = null;
		other_face.mRemoved = true;

		// Recalculate plane
		face.CalculateNormalAndCentroid(CollectionsMarshal.AsSpan(mPositions));

		// Merge conflict lists
		if (face.mFurthestPointDistanceSq > other_face.mFurthestPointDistanceSq)
		{
			// This face has a point that's further away, make sure it remains the last one as we add the other points to this faces list
			face.mConflictList.InsertRange(face.mConflictList.Count - 1, other_face.mConflictList);
		}
		else
		{
			// The other face has a point that's furthest away, add that list at the end.
			face.mConflictList.InsertRange(face.mConflictList.Count, other_face.mConflictList);
			face.mFurthestPointDistanceSq = other_face.mFurthestPointDistanceSq;
		}
		other_face.mConflictList.Clear();

	}

	/// <summary>
	/// Merges inFace with a neighbour if it is degenerate (a sliver)
	/// </summary>
	private void MergeDegenerateFace(Face inFace, ref List<Face> ioAffectedFaces)
	{
		// Check area of face
		if (inFace.mNormal.LengthSq() < cMinTriangleAreaSq)
		{
			// Find longest edge, since this face is a sliver this should keep the face convex
			float max_length_sq = 0.0f;
			Edge longest_edge = null;
			Edge e = inFace.mFirstEdge;
			Vec3 p1 = mPositions[e.mStartIdx];
			do
			{
				Edge next = e.mNextEdge;
				Vec3 p2 = mPositions[next.mStartIdx];
				float length_sq = (p2 - p1).LengthSq();
				if (length_sq >= max_length_sq)
				{
					max_length_sq = length_sq;
					longest_edge = e;
				}
				p1 = p2;
				e = next;
			} while (e != inFace.mFirstEdge);

			// Merge with face on longest edge
			MergeFaces(longest_edge);

			// Remove any invalid edges
			RemoveInvalidEdges(inFace, ref ioAffectedFaces);
		}
	}

	/// <summary>
	/// Merges any coplanar as well as neighbours that form a non-convex edge into inFace.
	/// Faces are considered coplanar if the distance^2 of the other face's centroid is smaller than inToleranceSq.
	/// </summary>
	private void MergeCoplanarOrConcaveFaces(Face inFace, float inCoplanarToleranceSq, ref List<Face> ioAffectedFaces)
	{
		bool merged = false;

		Edge edge = inFace.mFirstEdge;
		do
		{
			// Store next edge since this edge can be removed
			Edge next_edge = edge.mNextEdge;

			// Test if centroid of one face is above plane of the other face by inCoplanarToleranceSq.
			// If so we need to merge other face into inFace.
			Face other_face = edge.mNeighbourEdge.mFace;
			Vec3 delta_centroid = other_face.mCentroid - inFace.mCentroid;
			float dist_other_face_centroid = inFace.mNormal.Dot(delta_centroid);
			float signed_dist_other_face_centroid_sq = MathF.Abs(dist_other_face_centroid) * dist_other_face_centroid;
			float dist_face_centroid = -other_face.mNormal.Dot(delta_centroid);
			float signed_dist_face_centroid_sq = MathF.Abs(dist_face_centroid) * dist_face_centroid;
			float face_normal_len_sq = inFace.mNormal.LengthSq();
			float other_face_normal_len_sq = other_face.mNormal.LengthSq();
			if ((signed_dist_other_face_centroid_sq > -inCoplanarToleranceSq * face_normal_len_sq
				|| signed_dist_face_centroid_sq > -inCoplanarToleranceSq * other_face_normal_len_sq)
				&& inFace.mNormal.Dot(other_face.mNormal) > 0.0f) // Never merge faces that are back to back
			{
				MergeFaces(edge);
				merged = true;
			}

			edge = next_edge;
		} while (edge != inFace.mFirstEdge);

		if (merged)
			RemoveInvalidEdges(inFace, ref ioAffectedFaces);
	}

	/// <summary>
	/// Mark face as affected if it is not already in the list
	/// </summary>
	private static void sMarkAffected(Face inFace, ref List<Face> ioAffectedFaces)
	{
		if (ioAffectedFaces.IndexOf(inFace) == -1)
			ioAffectedFaces.Add(inFace);
	}

	/// <summary>
	/// Removes all invalid edges.
	/// 1. Merges inFace with faces that share two edges with it since this means inFace or the other face cannot be convex or the edge is colinear.
	/// 2. Removes edges that are interior to inFace (that have inFace on both sides)
	/// Any faces that need to be checked for validity will be added to ioAffectedFaces.
	/// </summary>
	private void RemoveInvalidEdges(Face inFace, ref List<Face> ioAffectedFaces)
	{
		// This marks that the plane needs to be recalculated (we delay this until the end of the
		// function since we don't use the plane and we want to avoid calculating it multiple times)
		bool recalculate_plane = false;

		// We keep going through this loop until no more edges were removed
		bool removed;
		do
		{
			removed = false;

			// Loop over all edges in this face
			Edge edge = inFace.mFirstEdge;
			Face neighbour_face = edge.mNeighbourEdge.mFace;
			do
			{
				Edge next_edge = edge.mNextEdge;
				Face next_neighbour_face = next_edge.mNeighbourEdge.mFace;

				if (neighbour_face == inFace)
				{
					// We only remove 1 edge at a time, check if this edge's next edge is our neighbour.
					// If this check fails, we will continue to scan along the edge until we find an edge where this is the case.
					if (edge.mNeighbourEdge == next_edge)
					{
						// This edge leads back to the starting point, this means the edge is interior and needs to be removed

						// Remove edge
						Edge prev_edge = edge.GetPreviousEdge();
						prev_edge.mNextEdge = next_edge.mNextEdge;
						if (inFace.mFirstEdge == edge || inFace.mFirstEdge == next_edge)
							inFace.mFirstEdge = prev_edge;


						// Check if inFace now has only 2 edges left
						if (RemoveTwoEdgeFace(inFace, ref ioAffectedFaces))
							return; // Bail if face no longer exists

						// Restart the loop
						recalculate_plane = true;
						removed = true;
						break;
					}
				}
				else if (neighbour_face == next_neighbour_face)
				{
					// There are two edges that connect to the same face, we will remove the second one

					// First merge the neighbours edges
					Edge neighbour_edge = next_edge.mNeighbourEdge;
					Edge next_neighbour_edge = neighbour_edge.mNextEdge;
					if (neighbour_face.mFirstEdge == next_neighbour_edge)
						neighbour_face.mFirstEdge = neighbour_edge;
					neighbour_edge.mNextEdge = next_neighbour_edge.mNextEdge;
					neighbour_edge.mNeighbourEdge = edge;

					// Then merge my own edges
					if (inFace.mFirstEdge == next_edge)
						inFace.mFirstEdge = edge;
					edge.mNextEdge = next_edge.mNextEdge;
					edge.mNeighbourEdge = neighbour_edge;


					// Check if neighbour has only 2 edges left
					if (!RemoveTwoEdgeFace(neighbour_face, ref ioAffectedFaces))
					{
						// No, we need to recalculate its plane
						neighbour_face.CalculateNormalAndCentroid(CollectionsMarshal.AsSpan(mPositions));

						// Mark neighbour face as affected
						sMarkAffected(neighbour_face, ref ioAffectedFaces);
					}

					// Check if inFace now has only 2 edges left
					if (RemoveTwoEdgeFace(inFace, ref ioAffectedFaces))
						return; // Bail if face no longer exists

					// Restart loop
					recalculate_plane = true;
					removed = true;
					break;
				}

				// This edge is ok, go to the next edge
				edge = next_edge;
				neighbour_face = next_neighbour_face;

			} while (edge != inFace.mFirstEdge);
		} while (removed);

		// Recalculate plane?
		if (recalculate_plane)
			inFace.CalculateNormalAndCentroid(CollectionsMarshal.AsSpan(mPositions));
	}

	/// <summary>
	/// Removes inFace if it consists of only 2 edges, linking its neighbouring faces together
	/// Any faces that need to be checked for validity will be added to ioAffectedFaces.
	/// @return True if face was removed.
	/// </summary>
	private bool RemoveTwoEdgeFace(Face inFace, ref List<Face> ioAffectedFaces)
	{
		// Check if this face contains only 2 edges
		Edge edge = inFace.mFirstEdge;
		Edge next_edge = edge.mNextEdge;
		JPH.Assert(edge != next_edge); // 1 edge faces should not exist
		if (next_edge.mNextEdge == edge)
		{

			// Schedule both neighbours for re-checking
			Edge neighbour_edge = edge.mNeighbourEdge;
			Face neighbour_face = neighbour_edge.mFace;
			Edge next_neighbour_edge = next_edge.mNeighbourEdge;
			Face next_neighbour_face = next_neighbour_edge.mFace;
			sMarkAffected(neighbour_face, ref ioAffectedFaces);
			sMarkAffected(next_neighbour_face, ref ioAffectedFaces);

			// Link my neighbours to each other
			neighbour_edge.mNeighbourEdge = next_neighbour_edge;
			next_neighbour_edge.mNeighbourEdge = neighbour_edge;

			// Unlink my edges
			edge.mNeighbourEdge = null;
			next_edge.mNeighbourEdge = null;

			// Mark this face as removed
			inFace.mRemoved = true;

			return true;
		}

		return false;
	}

#if JPH_ENABLE_ASSERTS
	/// <summary>
	/// Dumps the text representation of a face to the TTY
	/// </summary>
	private void DumpFace(Face inFace)
	{
		Trace($"f:0x{RuntimeHelpers.GetHashCode(inFace):x}");

		Edge e = inFace.mFirstEdge;
		do
		{
			Trace($"\te:0x{RuntimeHelpers.GetHashCode(e):x} {{ i:{e.mStartIdx} e:0x{RuntimeHelpers.GetHashCode(e.mNeighbourEdge):x} f:0x{RuntimeHelpers.GetHashCode(e.mNeighbourEdge.mFace):x} }}");
			e = e.mNextEdge;
		} while (e != inFace.mFirstEdge);
	}

	/// <summary>
	/// Dumps the text representation of all faces to the TTY
	/// </summary>
	private void DumpFaces()
	{
		Trace("Dump Faces:");

		foreach (Face f in mFaces)
			if (!f.mRemoved)
				DumpFace(f);
	}

	/// <summary>
	/// Check consistency of 1 face
	/// </summary>
	private void ValidateFace(Face inFace)
	{
		if (inFace.mRemoved)
		{
			Edge e = inFace.mFirstEdge;
			if (e != null)
				do
				{
					JPH.Assert(e.mNeighbourEdge == null);
					e = e.mNextEdge;
				} while (e != inFace.mFirstEdge);
		}
		else
		{
			int edge_count = 0;

			Edge e = inFace.mFirstEdge;
			do
			{
				// Count edge
				++edge_count;

				// Validate that adjacent faces are all different
				if (mFaces.Count > 2)
					for (Edge other_edge = e.mNextEdge; other_edge != inFace.mFirstEdge; other_edge = other_edge.mNextEdge)
						JPH.Assert(e.mNeighbourEdge.mFace != other_edge.mNeighbourEdge.mFace);

				// Assert that the face is correct
				JPH.Assert(e.mFace == inFace);

				// Assert that we have a neighbour
				Edge nb_edge = e.mNeighbourEdge;
				JPH.Assert(nb_edge != null);
				if (nb_edge != null)
				{
					// Assert that our neighbours edge points to us
					JPH.Assert(nb_edge.mNeighbourEdge == e);

					// Assert that it belongs to a different face
					JPH.Assert(nb_edge.mFace != inFace);

					// Assert that the next edge of the neighbour points to the same vertex as this edge's vertex
					JPH.Assert(nb_edge.mNextEdge.mStartIdx == e.mStartIdx);

					// Assert that my next edge points to the same vertex as my neighbours vertex
					JPH.Assert(e.mNextEdge.mStartIdx == nb_edge.mStartIdx);
				}
				e = e.mNextEdge;
			} while (e != inFace.mFirstEdge);

			// Assert that we have 3 or more edges
			JPH.Assert(edge_count >= 3);
		}
	}

	/// <summary>
	/// Check consistency of all faces
	/// </summary>
	private void ValidateFaces()
	{
		foreach (Face f in mFaces)
			ValidateFace(f);
	}
#endif

	/// <summary>
	/// List of positions (some of them are part of the hull)
	/// </summary>
	private readonly List<Vec3> mPositions;
	/// <summary>
	/// List of faces that are part of the hull (if !mRemoved)
	/// </summary>
	private List<Face> mFaces = new List<Face>();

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
	private List<Coplanar> mCoplanarList = new List<Coplanar>();

}
