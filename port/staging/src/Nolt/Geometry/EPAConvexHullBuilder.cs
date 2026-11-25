// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

// Define to validate the integrity of the hull structure
//#define JPH_EPA_CONVEX_BUILDER_VALIDATE

// Define to draw the building of the hull for debugging purposes
//#define JPH_EPA_CONVEX_BUILDER_DRAW

namespace Nolt;

/// <summary>
/// A convex hull builder specifically made for the EPA penetration depth calculation. It trades accuracy for speed and will simply abort of the hull forms defects due to numerical precision problems.
/// </summary>
public class EPAConvexHullBuilder
{
	// Due to the Euler characteristic (https://en.wikipedia.org/wiki/Euler_characteristic) we know that Vertices - Edges + Faces = 2
	// In our case we only have triangles and they are always fully connected, so each edge is shared exactly between 2 faces: Edges = Faces * 3 / 2
	// Substituting: Vertices = Faces / 2 + 2 which is approximately Faces / 2.
	/// <summary>Max triangles in hull</summary>
	public const int cMaxTriangles = 256;
	/// <summary>Max number of points in hull</summary>
	public const int cMaxPoints = cMaxTriangles / 2;

	// Constants
	/// <summary>Max number of edges in FindEdge</summary>
	public const int cMaxEdgeLength = 128;
	/// <summary>Minimum area of a triangle before, if smaller than this it will not be added to the priority queue</summary>
	public const float cMinTriangleArea = 1.0e-10f;
	/// <summary>Epsilon value used to determine if a point is in the interior of a triangle</summary>
	public const float cBarycentricEpsilon = 1.0e-3f;

	// Forward declare
	// class Triangle;

	/// <summary>Class that holds the information of an edge</summary>
	public struct Edge
	{
		// Information about neighbouring triangle
		/// <summary>Triangle that neighbours this triangle</summary>
		public Triangle? mNeighbourTriangle;
		/// <summary>Index in mEdge that specifies edge that this Edge is connected to</summary>
		public int mNeighbourEdge;

		/// <summary>Vertex index in mPositions that indicates the start vertex of this edge</summary>
		public int mStartIdx;
	}

	// using Edges = StaticArray<Edge, cMaxEdgeLength>;
	// using NewTriangles = StaticArray<Triangle *, cMaxEdgeLength>;

	/// <summary>Class that holds the information of one triangle</summary>
	public class Triangle
	{
		/// <summary>Constructor</summary>
		public Triangle(int inIdx0, int inIdx1, int inIdx2, ReadOnlySpan<Vec3> inPositions)
		{
			// Fill in indexes
			JPH.Assert(inIdx0 != inIdx1 && inIdx0 != inIdx2 && inIdx1 != inIdx2);
			mEdge[0].mStartIdx = inIdx0;
			mEdge[1].mStartIdx = inIdx1;
			mEdge[2].mStartIdx = inIdx2;

			// Clear links
			mEdge[0].mNeighbourTriangle = null;
			mEdge[1].mNeighbourTriangle = null;
			mEdge[2].mNeighbourTriangle = null;

			// Get vertex positions
			Vec3 y0 = inPositions[inIdx0];
			Vec3 y1 = inPositions[inIdx1];
			Vec3 y2 = inPositions[inIdx2];

			// Calculate centroid
			mCentroid = (y0 + y1 + y2) / 3.0f;

			// Calculate edges
			Vec3 y10 = y1 - y0;
			Vec3 y20 = y2 - y0;
			Vec3 y21 = y2 - y1;

			// The most accurate normal is calculated by using the two shortest edges
			// See: https://box2d.org/posts/2014/01/troublesome-triangle/
			// The difference in normals is most pronounced when one edge is much smaller than the others (in which case the other 2 must have roughly the same length).
			// Therefore we can suffice by just picking the shortest from 2 edges and use that with the 3rd edge to calculate the normal.
			// We first check which of the edges is shorter.
			float y20_dot_y20 = y20.Dot(y20);
			float y21_dot_y21 = y21.Dot(y21);
			if (y20_dot_y20 < y21_dot_y21)
			{
				// We select the edges y10 and y20
				mNormal = y10.CrossPrecise(y20);

				// Check if triangle is degenerate
				float normal_len_sq = mNormal.LengthSq();
				if (normal_len_sq > cMinTriangleArea)
				{
					// Determine distance between triangle and origin: distance = (centroid - origin) . normal / |normal|
					// Note that this way of calculating the closest point is much more accurate than first calculating barycentric coordinates and then calculating the closest
					// point based on those coordinates. Note that we preserve the sign of the distance to check on which side the origin is.
					float c_dot_n = mCentroid.Dot(mNormal);
					mClosestLenSq = MathF.Abs(c_dot_n) * c_dot_n / normal_len_sq;

					// Calculate closest point to origin using barycentric coordinates:
					//
					// v = y0 + l0 * (y1 - y0) + l1 * (y2 - y0)
					// v . (y1 - y0) = 0
					// v . (y2 - y0) = 0
					//
					// Written in matrix form:
					//
					// | y10.y10  y20.y10 | | l0 | = | -y0.y10 |
					// | y10.y20  y20.y20 | | l1 |   | -y0.y20 |
					//
					// (y10 = y1 - y0 etc.)
					//
					// Cramers rule to invert matrix:
					float y10_dot_y10 = y10.LengthSq();
					float y10_dot_y20 = y10.Dot(y20);
					float determinant = DifferenceOfProducts(y10_dot_y10, y20_dot_y20, y10_dot_y20, y10_dot_y20);
					if (determinant > 0.0f) // If determinant == 0 then the system is linearly dependent and the triangle is degenerate, since y10.10 * y20.y20 > y10.y20^2 it should also be > 0
					{
						float y0_dot_y10 = y0.Dot(y10);
						float y0_dot_y20 = y0.Dot(y20);
						float l0 = DifferenceOfProducts(y10_dot_y20, y0_dot_y20, y20_dot_y20, y0_dot_y10) / determinant;
						float l1 = DifferenceOfProducts(y10_dot_y20, y0_dot_y10, y10_dot_y10, y0_dot_y20) / determinant;
						mLambda[0] = l0;
						mLambda[1] = l1;
						mLambdaRelativeTo0 = true;

						// Check if closest point is interior to the triangle. For a convex hull which contains the origin each face must contain the origin, but because
						// our faces are triangles, we can have multiple coplanar triangles and only 1 will have the origin as an interior point. We want to use this triangle
						// to calculate the contact points because it gives the most accurate results, so we will only add these triangles to the priority queue.
						if (l0 > -cBarycentricEpsilon && l1 > -cBarycentricEpsilon && l0 + l1 < 1.0f + cBarycentricEpsilon)
							mClosestPointInterior = true;
					}
				}
			}
			else
			{
				// We select the edges y10 and y21
				mNormal = y10.CrossPrecise(y21);

				// Check if triangle is degenerate
				float normal_len_sq = mNormal.LengthSq();
				if (normal_len_sq > cMinTriangleArea)
				{
					// Again calculate distance between triangle and origin
					float c_dot_n = mCentroid.Dot(mNormal);
					mClosestLenSq = MathF.Abs(c_dot_n) * c_dot_n / normal_len_sq;

					// Calculate closest point to origin using barycentric coordinates but this time using y1 as the reference vertex
					//
					// v = y1 + l0 * (y0 - y1) + l1 * (y2 - y1)
					// v . (y0 - y1) = 0
					// v . (y2 - y1) = 0
					//
					// Written in matrix form:
					//
					// | y10.y10  -y21.y10 | | l0 | = | y1.y10 |
					// | -y10.y21  y21.y21 | | l1 |   | -y1.y21 |
					//
					// Cramers rule to invert matrix:
					float y10_dot_y10 = y10.LengthSq();
					float y10_dot_y21 = y10.Dot(y21);
					float determinant = DifferenceOfProducts(y10_dot_y10, y21_dot_y21, y10_dot_y21, y10_dot_y21);
					if (determinant > 0.0f)
					{
						float y1_dot_y10 = y1.Dot(y10);
						float y1_dot_y21 = y1.Dot(y21);
						float l0 = DifferenceOfProducts(y21_dot_y21, y1_dot_y10, y10_dot_y21, y1_dot_y21) / determinant;
						float l1 = DifferenceOfProducts(y10_dot_y21, y1_dot_y10, y10_dot_y10, y1_dot_y21) / determinant;
						mLambda[0] = l0;
						mLambda[1] = l1;
						mLambdaRelativeTo0 = false;

						// Again check if the closest point is inside the triangle
						if (l0 > -cBarycentricEpsilon && l1 > -cBarycentricEpsilon && l0 + l1 < 1.0f + cBarycentricEpsilon)
							mClosestPointInterior = true;
					}
				}
			}
		}

		/// <summary>Memberwise copy constructor (not in the source; required for class kinds)</summary>
		public Triangle(Triangle inRHS)
		{
			inRHS.mEdge.AsSpan().CopyTo(mEdge);
			mNormal = inRHS.mNormal;
			mCentroid = inRHS.mCentroid;
			mClosestLenSq = inRHS.mClosestLenSq;
			inRHS.mLambda.AsSpan().CopyTo(mLambda);
			mLambdaRelativeTo0 = inRHS.mLambdaRelativeTo0;
			mClosestPointInterior = inRHS.mClosestPointInterior;
			mRemoved = inRHS.mRemoved;
			mInQueue = inRHS.mInQueue;
		}

		/// <summary>Check if triangle is facing inPosition</summary>
		public bool IsFacing(Vec3Arg inPosition)
		{
			JPH.Assert(!mRemoved);
			return mNormal.Dot(inPosition - mCentroid) > 0.0f;
		}

		/// <summary>Check if triangle is facing the origin</summary>
		public bool IsFacingOrigin()
		{
			JPH.Assert(!mRemoved);
			return mNormal.Dot(mCentroid) < 0.0f;
		}

		/// <summary>Get the next edge of edge inIndex</summary>
		public ref readonly Edge GetNextEdge(int inIndex)
		{
			return ref mEdge[(inIndex + 1) % 3];
		}

		/// <summary>3 edges of this triangle</summary>
		public Edge[] mEdge = new Edge[3];
		/// <summary>Normal of this triangle, length is 2 times area of triangle</summary>
		public Vec3 mNormal;
		/// <summary>Center of the triangle</summary>
		public Vec3 mCentroid;
		/// <summary>Closest distance^2 from origin to triangle</summary>
		public float mClosestLenSq = FLT_MAX;
		/// <summary>Barycentric coordinates of closest point to origin on triangle</summary>
		public float[] mLambda = new float[2];
		/// <summary>How to calculate the closest point, true: y0 + l0 * (y1 - y0) + l1 * (y2 - y0), false: y1 + l0 * (y0 - y1) + l1 * (y2 - y1)</summary>
		public bool mLambdaRelativeTo0;
		/// <summary>Flag that indicates that the closest point from this triangle to the origin is an interior point</summary>
		public bool mClosestPointInterior = false;
		/// <summary>Flag that indicates that triangle has been removed</summary>
		public bool mRemoved = false;
		/// <summary>Flag that indicates that this triangle was placed in the sorted heap (stays true after it is popped because the triangle is freed by the main EPA algorithm loop)</summary>
		public bool mInQueue = false;
	}

	/// <summary>Factory that creates triangles in a fixed size buffer</summary>
	public class TriangleFactory
	{
		/// <summary>Struct that stores both a triangle or a next pointer in case the triangle is unused</summary>
		// PORT-TODO(memory): union alignas(Triangle) of uint8 mTriangle[sizeof(Triangle)] and Block *mNextFree; a class-kind Triangle cannot be placed in raw bytes
		private struct Block
		{
			// uint8 mTriangle[sizeof(Triangle)];
			// PORT-TODO(type): Block *mNextFree is a pointer into mTriangles, held here as the index of the next free block; -1 for none
			public int mNextFree;
		}

		/// <summary>Storage for triangle data</summary>
		private Block[] mTriangles = new Block[cMaxTriangles];
		// PORT-TODO(type): Block *mNextFree is a pointer to a struct kind tested against nullptr; held as an index into mTriangles, -1 for none
		/// <summary>List of free triangles</summary>
		private int mNextFree = -1;
		/// <summary>High water mark for used triangles (if mNextFree == nullptr we can take one from here)</summary>
		private int mHighWatermark = 0;

		/// <summary>Memberwise copy constructor (not in the source; required for class kinds)</summary>
		public TriangleFactory(TriangleFactory inRHS)
		{
			inRHS.mTriangles.AsSpan().CopyTo(mTriangles);
			mNextFree = inRHS.mNextFree;
			mHighWatermark = inRHS.mHighWatermark;
		}

		/// <summary>Return all triangles to the free pool</summary>
		public void Clear()
		{
			mNextFree = -1;
			mHighWatermark = 0;
		}

		/// <summary>Allocate a new triangle with 3 indexes</summary>
		public Triangle? CreateTriangle(int inIdx0, int inIdx1, int inIdx2, ReadOnlySpan<Vec3> inPositions)
		{
			Triangle? t;
			if (mNextFree != -1)
			{
				// Entry available from the free list
				// PORT-TODO(cast): t = reinterpret_cast<Triangle *>(&mNextFree->mTriangle); the free block's storage is not a Triangle in C#
				mNextFree = mTriangles[mNextFree].mNextFree;
			}
			else
			{
				// Allocate from never used before triangle store
				if (mHighWatermark >= cMaxTriangles)
					return null; // Buffer full
				// PORT-TODO(cast): t = reinterpret_cast<Triangle *>(&mTriangles[mHighWatermark].mTriangle);
				++mHighWatermark;
			}

			// PORT-TODO(memory): placement new (t) Triangle(inIdx0, inIdx1, inIdx2, inPositions) on the storage above
			t = new Triangle(inIdx0, inIdx1, inIdx2, inPositions);

			return t;
		}

		/// <summary>Free a triangle</summary>
		public void FreeTriangle(Triangle inT)
		{
			// Destruct triangle
			// PORT-TODO(memory): inT->~Triangle(); explicit destructor call on a class-kind object
#if DEBUG
			// PORT-TODO(memory): memset(inT, 0xcd, sizeof(Triangle)); no C# form for clearing a class-kind object
#endif

			// Add triangle to the free list
			// PORT-TODO(cast): Block *tu = reinterpret_cast<Block *>(inT);
			// PORT-TODO(type): tu->mNextFree = mNextFree; mNextFree = tu; (index form, see mNextFree)
		}
	}

	// Typedefs
	// using PointsBase = StaticArray<Vec3, cMaxPoints>;
	// using Triangles = StaticArray<Triangle *, cMaxTriangles>;

	/// <summary>Specialized points list that allows direct access to the size</summary>
	// PORT-TODO(type): Points derives from StaticArray_cMaxPoints<Vec3>; the derived type holds it as the field mBase and the inherited members are called on mBase
	public class Points
	{
		/// <summary>The StaticArray base of this list</summary>
		public StaticArray_cMaxPoints<Vec3> mBase = new();

		/// <summary>Memberwise copy constructor (not in the source; required for class kinds)</summary>
		public Points(Points inRHS)
		{
			mBase = inRHS.mBase;
		}

		public ref uint GetSizeRef()
		{
			// PORT-TODO(other): mSize is private to StaticArray and has no entry in the StaticArray table; this reference is the size field of mBase
			return ref mBase.mSize;
		}
	}

	/// <summary>Specialized triangles list that keeps them sorted on closest distance to origin</summary>
	// PORT-TODO(type): TriangleQueue derives from StaticArray_cMaxTriangles<Triangle>; the derived type holds it as the field mBase and the inherited members are called on mBase
	public class TriangleQueue
	{
		/// <summary>The StaticArray base of this queue</summary>
		public StaticArray_cMaxTriangles<Triangle> mBase = new();

		/// <summary>Memberwise copy constructor (not in the source; required for class kinds)</summary>
		public TriangleQueue(TriangleQueue inRHS)
		{
			mBase = inRHS.mBase;
		}

		/// <summary>Function to sort triangles on closest distance to origin</summary>
		public static bool sTriangleSorter(Triangle inT1, Triangle inT2)
		{
			return inT1.mClosestLenSq > inT2.mClosestLenSq;
		}

		/// <summary>Add triangle to the list</summary>
		public void push_back(Triangle inT)
		{
			// Add to base
			mBase.push_back(inT);

			// Mark in queue
			inT.mInQueue = true;

			// Resort heap
			// PORT-TODO(other): begin() and end() are the iterator pair of the heap range; the brief maps them to AsSpan() but gives no BinaryHeapPush overload for a span
			BinaryHeapPush(mBase.AsSpan(), sTriangleSorter);
		}

		/// <summary>Peek the next closest triangle without removing it</summary>
		public Triangle PeekClosest()
		{
			return mBase.front();
		}

		/// <summary>Get next closest triangle</summary>
		public Triangle PopClosest()
		{
			// Move closest to end
			// PORT-TODO(other): begin() and end() are the iterator pair of the heap range; the brief maps them to AsSpan() but gives no BinaryHeapPop overload for a span
			BinaryHeapPop(mBase.AsSpan(), sTriangleSorter);

			// Remove last triangle
			Triangle t = mBase.back();
			mBase.pop_back();
			return t;
		}
	}

	/// <summary>Constructor</summary>
	public EPAConvexHullBuilder(Points inPositions)
	{
		mPositions = inPositions;
	}

	/// <summary>Memberwise copy constructor (not in the source; required for class kinds)</summary>
	public EPAConvexHullBuilder(EPAConvexHullBuilder inRHS)
	{
		mFactory = new TriangleFactory(inRHS.mFactory);
		mPositions = inRHS.mPositions;
		mTriangleQueue = new TriangleQueue(inRHS.mTriangleQueue);
	}

	/// <summary>Initialize the hull with 3 points</summary>
	public void Initialize(int inIdx1, int inIdx2, int inIdx3)
	{
		// Release triangles
		mFactory.Clear();

		// Create triangles (back to back)
		Triangle? t1 = CreateTriangle(inIdx1, inIdx2, inIdx3);
		Triangle? t2 = CreateTriangle(inIdx1, inIdx3, inIdx2);

		// Link triangles edges
		sLinkTriangle(t1, 0, t2, 2);
		sLinkTriangle(t1, 1, t2, 1);
		sLinkTriangle(t1, 2, t2, 0);

		// Always add both triangles to the priority queue
		mTriangleQueue.push_back(t1);
		mTriangleQueue.push_back(t2);

	}

	/// <summary>Check if there's another triangle to process from the queue</summary>
	public bool HasNextTriangle()
	{
		return !mTriangleQueue.mBase.empty();
	}

	/// <summary>Access to the next closest triangle to the origin (won't remove it from the queue).</summary>
	public Triangle PeekClosestTriangleInQueue()
	{
		return mTriangleQueue.PeekClosest();
	}

	/// <summary>Access to the next closest triangle to the origin and remove it from the queue.</summary>
	public Triangle PopClosestTriangleFromQueue()
	{
		return mTriangleQueue.PopClosest();
	}

	/// <summary>
	/// Find the triangle on which inPosition is the furthest to the front
	/// Note this function works as long as all points added have been added with AddPoint(..., FLT_MAX).
	/// </summary>
	public Triangle? FindFacingTriangle(Vec3Arg inPosition, out float outBestDistSq)
	{
		Triangle? best = null;
		float best_dist_sq = 0.0f;

		foreach (Triangle t in mTriangleQueue.mBase.AsSpan())
			if (!t.mRemoved)
			{
				float dot = t.mNormal.Dot(inPosition - t.mCentroid);
				if (dot > 0.0f)
				{
					float dist_sq = dot * dot / t.mNormal.LengthSq();
					if (dist_sq > best_dist_sq)
					{
						best = t;
						best_dist_sq = dist_sq;
					}
				}
			}

		outBestDistSq = best_dist_sq;
		return best;
	}

	/// <summary>Add a new point to the convex hull</summary>
	public bool AddPoint(Triangle inFacingTriangle, int inIdx, float inClosestDistSq, ref StaticArray_cMaxEdgeLength<Triangle> outTriangles)
	{
		// Get position
		Vec3 pos = mPositions.mBase[inIdx];



		// Find edge of convex hull of triangles that are not facing the new vertex w
		StaticArray_cMaxEdgeLength<Edge> edges = new();
		if (!FindEdge(inFacingTriangle, pos, ref edges))
			return false;

		// Create new triangles
		int num_edges = (int)edges.size();
		for (int i = 0; i < num_edges; ++i)
		{
			// Create new triangle
			Triangle? nt = CreateTriangle(edges[i].mStartIdx, edges[(i + 1) % num_edges].mStartIdx, inIdx);
			if (nt == null)
				return false;
			outTriangles.push_back(nt);

			// Check if we need to put this triangle in the priority queue
			if ((nt.mClosestPointInterior && nt.mClosestLenSq < inClosestDistSq)	// For the main algorithm
				|| nt.mClosestLenSq < 0.0f)										// For when the origin is not inside the hull yet
				mTriangleQueue.push_back(nt);
		}

		// Link edges
		for (int i = 0; i < num_edges; ++i)
		{
			sLinkTriangle(outTriangles[i], 0, edges[i].mNeighbourTriangle, edges[i].mNeighbourEdge);
			sLinkTriangle(outTriangles[i], 1, outTriangles[(i + 1) % num_edges], 2);
		}



		return true;
	}

	/// <summary>Free a triangle</summary>
	public void FreeTriangle(Triangle inT)
	{
#if JPH_ENABLE_ASSERTS
		// Make sure that this triangle is not connected
		JPH.Assert(inT.mRemoved);
		foreach (Edge e in inT.mEdge)
			JPH.Assert(e.mNeighbourTriangle == null);
#endif


		mFactory.FreeTriangle(inT);
	}

	/// <summary>Create a new triangle</summary>
	private Triangle? CreateTriangle(int inIdx1, int inIdx2, int inIdx3)
	{
		// Call provider to create triangle
		Triangle? t = mFactory.CreateTriangle(inIdx1, inIdx2, inIdx3, mPositions.mBase.AsSpan());
		if (t == null)
			return null;



		return t;
	}

	/// <summary>Link triangle edge to other triangle edge</summary>
	private static void sLinkTriangle(Triangle inT1, int inEdge1, Triangle inT2, int inEdge2)
	{
		JPH.Assert(inEdge1 >= 0 && inEdge1 < 3);
		JPH.Assert(inEdge2 >= 0 && inEdge2 < 3);
		ref Edge e1 = ref inT1.mEdge[inEdge1];
		ref Edge e2 = ref inT2.mEdge[inEdge2];

		// Check not connected yet
		JPH.Assert(e1.mNeighbourTriangle == null);
		JPH.Assert(e2.mNeighbourTriangle == null);

		// Check vertices match
		JPH.Assert(e1.mStartIdx == inT2.GetNextEdge(inEdge2).mStartIdx);
		JPH.Assert(e2.mStartIdx == inT1.GetNextEdge(inEdge1).mStartIdx);

		// Link up
		e1.mNeighbourTriangle = inT2;
		e1.mNeighbourEdge = inEdge2;
		e2.mNeighbourTriangle = inT1;
		e2.mNeighbourEdge = inEdge1;
	}

	/// <summary>Unlink this triangle</summary>
	private void UnlinkTriangle(Triangle inT)
	{
		// Unlink from neighbours
		for (int i = 0; i < 3; ++i)
		{
			ref Edge edge = ref inT.mEdge[i];
			if (edge.mNeighbourTriangle != null)
			{
				ref Edge neighbour_edge = ref edge.mNeighbourTriangle.mEdge[edge.mNeighbourEdge];

				// Validate that neighbour points to us
				JPH.Assert(neighbour_edge.mNeighbourTriangle == inT);
				JPH.Assert(neighbour_edge.mNeighbourEdge == i);

				// Unlink
				neighbour_edge.mNeighbourTriangle = null;
				edge.mNeighbourTriangle = null;
			}
		}

		// If this triangle is not in the priority queue, we can delete it now
		if (!inT.mInQueue)
			FreeTriangle(inT);
	}

	/// <summary>Stack entry hoisted from the local struct StackEntry of FindEdge</summary>
	private struct FindEdge_StackEntry
	{
		public Triangle mTriangle;
		public int mEdge;
		public int mIter;
	}

	/// <summary>
	/// Given one triangle that faces inVertex, find the edges of the triangles that are not facing inVertex.
	/// Will flag all those triangles for removal.
	/// </summary>
	private bool FindEdge(Triangle inFacingTriangle, Vec3Arg inVertex, ref StaticArray_cMaxEdgeLength<Edge> outEdges)
	{
		// Assert that we were given an empty array
		JPH.Assert(outEdges.empty());

		// Should start with a facing triangle
		JPH.Assert(inFacingTriangle.IsFacing(inVertex));

		// Flag as removed
		inFacingTriangle.mRemoved = true;

		// Instead of recursing, we build our own stack with the information we need
		FindEdge_StackEntry[] stack = new FindEdge_StackEntry[cMaxEdgeLength];
		int cur_stack_pos = 0;

		// Start with the triangle / edge provided
		stack[0].mTriangle = inFacingTriangle;
		stack[0].mEdge = 0;
		stack[0].mIter = -1; // Start with edge 0 (is incremented below before use)

		// Next index that we expect to find, if we don't then there are 'islands'
		int next_expected_start_idx = -1;

		for (;;)
		{
			ref FindEdge_StackEntry cur_entry = ref stack[cur_stack_pos];

			// Next iteration
			if (++cur_entry.mIter >= 3)
			{
				// This triangle needs to be removed, unlink it now
				UnlinkTriangle(cur_entry.mTriangle);

				// Pop from stack
				if (--cur_stack_pos < 0)
					break;
			}
			else
			{
				// Visit neighbour
				ref Edge e = ref cur_entry.mTriangle.mEdge[(cur_entry.mEdge + cur_entry.mIter) % 3];
				Triangle? n = e.mNeighbourTriangle;
				if (n != null && !n.mRemoved)
				{
					// Check if vertex is on the front side of this triangle
					if (n.IsFacing(inVertex))
					{
						// Vertex on front, this triangle needs to be removed
						n.mRemoved = true;

						// Add element to the stack of elements to visit
						cur_stack_pos++;
						JPH.Assert(cur_stack_pos < cMaxEdgeLength);
						ref FindEdge_StackEntry new_entry = ref stack[cur_stack_pos];
						new_entry.mTriangle = n;
						new_entry.mEdge = e.mNeighbourEdge;
						new_entry.mIter = 0; // Is incremented before use, we don't need to test this edge again since we came from it
					}
					else
					{
						// Detect if edge doesn't connect to previous edge, if this happens we have found and 'island' which means
						// the newly added point is so close to the triangles of the hull that we classified some (nearly) coplanar
						// triangles as before and some behind the point. At this point we just abort adding the point because
						// we've reached numerical precision.
						// Note that we do not need to test if the first and last edge connect, since when there are islands
						// there should be at least 2 disconnects.
						if (e.mStartIdx != next_expected_start_idx && next_expected_start_idx != -1)
							return false;

						// Next expected index is the start index of our neighbour's edge
						next_expected_start_idx = n.mEdge[e.mNeighbourEdge].mStartIdx;

						// Vertex behind, keep edge
						outEdges.push_back(e);
					}
				}
			}
		}

		// Assert that we have a fully connected loop
		JPH.Assert(outEdges.empty() || outEdges[0].mStartIdx == next_expected_start_idx);


		// When we start with two triangles facing away from each other and adding a point that is on the plane,
		// sometimes we consider the point in front of both causing both triangles to be removed resulting in an empty edge list.
		// In this case we fail to add the point which will result in no collision reported (the shapes are contacting in 1 point so there's 0 penetration)
		return outEdges.size() >= 3;
	}

	/// <summary>Factory to create new triangles and remove old ones</summary>
	private TriangleFactory mFactory = new();
	/// <summary>List of positions (some of them are part of the hull)</summary>
	private Points mPositions;
	/// <summary>List of triangles that are part of the hull that still need to be checked (if !mRemoved)</summary>
	private TriangleQueue mTriangleQueue = new();
}
