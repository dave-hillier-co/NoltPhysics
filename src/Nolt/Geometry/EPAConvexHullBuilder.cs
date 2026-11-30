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
		// Port: a block index in the TriangleFactory instead of a Triangle pointer; -1 is the source's nullptr
		public int mNeighbourTriangle;
		/// <summary>Index in mEdge that specifies edge that this Edge is connected to</summary>
		public int mNeighbourEdge;

		/// <summary>Vertex index in mPositions that indicates the start vertex of this edge</summary>
		public int mStartIdx;
	}

	// using Edges = StaticArray<Edge, cMaxEdgeLength>;
	// using NewTriangles = StaticArray<Triangle *, cMaxEdgeLength>;

	/// <summary>Port: inline storage for the 3 edges of a triangle (the C++ Edge mEdge[3]), so the struct holds no array reference</summary>
	[System.Runtime.CompilerServices.InlineArray(3)]
	public struct EdgeArray
	{
		private Edge mElement0;
	}

	/// <summary>Port: inline storage for the 2 barycentric coordinates of a triangle (the C++ float mLambda[2])</summary>
	[System.Runtime.CompilerServices.InlineArray(2)]
	public struct LambdaArray
	{
		private float mElement0;
	}

	/// <summary>Class that holds the information of one triangle</summary>
	// Port: a struct stored in the TriangleFactory's block array and referred to by block index, as the C++ links raw pointers into
	// that array. Perf: no references in the data, so links, stack entries and list stores are not garbage collector write barriers.
	public struct Triangle
	{
		/// <summary>
		/// Constructor
		/// Port: a struct cannot be constructed in the factory's storage by a constructor, so the factory calls this on the block,
		/// which first puts the members that have default member initialisers back to their initial state, as a new object
		/// has before the body of the source's constructor runs
		/// </summary>
		public void Construct(int inIdx0, int inIdx1, int inIdx2, ReadOnlySpan<Vec3> inPositions)
		{
			// Port: only the members the source's constructor initialises (the default member initialisers) are written. A block is
			// reused without being cleared, as in the source, so mNeighbourEdge, mLambda and mLambdaRelativeTo0 keep stale values until
			// set; every reader checks the link or flag that says they were set first. Perf: clearing the whole struct was a zeroing
			// the source does not do.
			mClosestLenSq = FLT_MAX;
			mClosestPointInterior = false;
			mRemoved = false;
			mInQueue = false;

			// Fill in indexes
			JPH.Assert(inIdx0 != inIdx1 && inIdx0 != inIdx2 && inIdx1 != inIdx2);
			mEdge[0].mStartIdx = inIdx0;
			mEdge[1].mStartIdx = inIdx1;
			mEdge[2].mStartIdx = inIdx2;

			// Clear links
			mEdge[0].mNeighbourTriangle = -1;
			mEdge[1].mNeighbourTriangle = -1;
			mEdge[2].mNeighbourTriangle = -1;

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

		/// <summary>Check if triangle is facing inPosition</summary>
		public readonly bool IsFacing(Vec3Arg inPosition)
		{
			JPH.Assert(!mRemoved);
			return mNormal.Dot(inPosition - mCentroid) > 0.0f;
		}

		/// <summary>Check if triangle is facing the origin</summary>
		public readonly bool IsFacingOrigin()
		{
			JPH.Assert(!mRemoved);
			return mNormal.Dot(mCentroid) < 0.0f;
		}

		/// <summary>Get the next edge of edge inIndex</summary>
		public readonly Edge GetNextEdge(int inIndex)
		{
			// Port: returned by value, a ref to an element of the inline array is not returnable from a struct member
			return mEdge[(inIndex + 1) % 3];
		}

		/// <summary>3 edges of this triangle</summary>
		public EdgeArray mEdge;
		/// <summary>Normal of this triangle, length is 2 times area of triangle</summary>
		public Vec3 mNormal;
		/// <summary>Center of the triangle</summary>
		public Vec3 mCentroid;
		/// <summary>Closest distance^2 from origin to triangle</summary>
		public float mClosestLenSq;
		/// <summary>Barycentric coordinates of closest point to origin on triangle</summary>
		public LambdaArray mLambda;
		/// <summary>How to calculate the closest point, true: y0 + l0 * (y1 - y0) + l1 * (y2 - y0), false: y1 + l0 * (y0 - y1) + l1 * (y2 - y1)</summary>
		public bool mLambdaRelativeTo0;
		/// <summary>Flag that indicates that the closest point from this triangle to the origin is an interior point</summary>
		public bool mClosestPointInterior;
		/// <summary>Flag that indicates that triangle has been removed</summary>
		public bool mRemoved;
		/// <summary>Flag that indicates that this triangle was placed in the sorted heap (stays true after it is popped because the triangle is freed by the main EPA algorithm loop)</summary>
		public bool mInQueue;
	}

	/// <summary>Factory that creates triangles in a fixed size buffer</summary>
	public class TriangleFactory
	{
		/// <summary>Struct that stores both a triangle or a next pointer in case the triangle is unused</summary>
		private struct Block
		{
			// uint8 mTriangle[sizeof(Triangle)];
			// The C++ union is held as two fields; mTriangle is valid while the block holds a triangle and mNextFree is used while
			// the block is on the free list.
			public Triangle mTriangle;
			// Block *mNextFree, held as the index of the next free block in mTriangles; -1 for none
			public int mNextFree;
		}

		/// <summary>Storage for triangle data</summary>
		private readonly Block[] mTriangles = new Block[cMaxTriangles];
		// Block *mNextFree, held as an index into mTriangles; -1 for none
		/// <summary>List of free triangles</summary>
		private int mNextFree = -1;
		/// <summary>High water mark for used triangles (if mNextFree == nullptr we can take one from here)</summary>
		private int mHighWatermark = 0;

		/// <summary>Default constructor (implicit in the source; required because a copy constructor is declared)</summary>
		public TriangleFactory()
		{
		}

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
		// Port: returns the block index of the triangle, -1 when the buffer is full (the source's nullptr)
		public int CreateTriangle(int inIdx0, int inIdx1, int inIdx2, ReadOnlySpan<Vec3> inPositions)
		{
			int index;
			if (mNextFree != -1)
			{
				// Entry available from the free list
				index = mNextFree;
				mNextFree = mTriangles[index].mNextFree;
			}
			else
			{
				// Allocate from never used before triangle store
				if (mHighWatermark >= cMaxTriangles)
					return -1; // Buffer full
				index = mHighWatermark;
				++mHighWatermark;
			}

			// Call constructor
			// Port: constructed in place in the block, see Triangle.Construct
			mTriangles[index].mTriangle.Construct(inIdx0, inIdx1, inIdx2, inPositions);

			return index;
		}

		/// <summary>Port: the triangle held by block inIndex, triangles are referred to by block index</summary>
		public ref Triangle this[int inIndex]
		{
			get { return ref mTriangles[inIndex].mTriangle; }
		}

		/// <summary>Free a triangle</summary>
		// Port: takes the block index of the triangle instead of a pointer
		public void FreeTriangle(int inT)
		{
			// Destruct triangle
			// inT->~Triangle();
			// memset(inT, 0xcd, sizeof(Triangle)); debug-only poisoning of freed memory, not needed (Construct overwrites a reused block)

			// The block that holds inT, this replaces the reinterpret_cast of inT to Block *
			JPH.Assert(inT >= 0 && inT < mHighWatermark);

			// Add triangle to the free list
			mTriangles[inT].mNextFree = mNextFree;
			mNextFree = inT;
		}
	}

	// Typedefs
	// using PointsBase = StaticArray<Vec3, cMaxPoints>;
	// using Triangles = StaticArray<Triangle *, cMaxTriangles>; (Port: triangles are block indices, see Triangle)

	/// <summary>Specialized points list that allows direct access to the size</summary>
	public class Points
	{
		/// <summary>The StaticArray base of this list</summary>
		public StaticArray<Vec3, Storage_128<Vec3>> mBase = new();

		/// <summary>Default constructor (implicit in the source; required because a copy constructor is declared)</summary>
		public Points()
		{
		}

		/// <summary>Memberwise copy constructor (not in the source; required for class kinds)</summary>
		public Points(Points inRHS)
		{
			mBase = inRHS.mBase;
		}

		public ref uint GetSizeRef()
		{
			return ref mBase.mSize;
		}

		// Perf: the C++ Points is a member of a stack object (EPAPenetrationDepth::SupportPoints); here it is a class, so one instance
		// per thread is reused instead of a new 2 KB object per EPA run. sAcquire takes it out of the slot while in use (a nested
		// run allocates a fresh one) and empties it, which is the state the constructor gives (only elements below the size are read).
		[ThreadStatic] private static Points? sThreadInstance;

		public static Points sAcquire()
		{
			Points? points = sThreadInstance;
			if (points == null)
				return new Points();
			sThreadInstance = null;
			points.mBase.clear();
			return points;
		}

		public void Release()
		{
			sThreadInstance = this;
		}
	}

	/// <summary>Specialized triangles list that keeps them sorted on closest distance to origin</summary>
	public class TriangleQueue
	{
		// Perf: the source's heap holds Triangle pointers and compares their mClosestLenSq. Here each entry carries the key and the
		// triangle's factory block, so a comparison reads the key in place instead of following a reference, and a sift moves no
		// object references (each would be a garbage collector write barrier). The key is fixed once the triangle is constructed,
		// and a queued triangle is not freed until it is popped, so its block stays valid as the source's pointer does.
		public struct Entry
		{
			public float mClosestLenSq;
			public int mBlockIndex;
		}

		/// <summary>The StaticArray base of this queue</summary>
		public StaticArray<Entry, Storage_256<Entry>> mBase = new();

		/// <summary>Port: the factory whose blocks the entries index</summary>
		internal TriangleFactory mFactory = null!;

		/// <summary>Default constructor (implicit in the source; required because a copy constructor is declared)</summary>
		public TriangleQueue()
		{
		}

		/// <summary>Memberwise copy constructor (not in the source; required for class kinds)</summary>
		public TriangleQueue(TriangleQueue inRHS)
		{
			mBase = inRHS.mBase;
			mFactory = inRHS.mFactory;
		}

		/// <summary>Function to sort triangles on closest distance to origin</summary>
		public static bool sTriangleSorter(ref Triangle inT1, ref Triangle inT2)
		{
			return inT1.mClosestLenSq > inT2.mClosestLenSq;
		}

		/// <summary>Port: sTriangleSorter on the keys the entries carry, as the comparer struct the heap functions take (contract Less)</summary>
		private readonly struct TriangleSorter_Less : ILess<Entry>
		{
			[MethodImpl(MethodImplOptions.AggressiveInlining)]
			public bool Invoke(Entry inT1, Entry inT2) => inT1.mClosestLenSq > inT2.mClosestLenSq;
		}

		/// <summary>Number of triangles in the queue</summary>
		public int Count => (int)mBase.size();

		/// <summary>The triangle of entry inIndex (heap order)</summary>
		public ref Triangle this[int inIndex] => ref mFactory[mBase[inIndex].mBlockIndex];

		/// <summary>Add triangle to the list</summary>
		// Port: takes the block index of the triangle
		public void push_back(int inT)
		{
			ref Triangle t = ref mFactory[inT];

			// Add to base
			mBase.push_back(new Entry { mClosestLenSq = t.mClosestLenSq, mBlockIndex = inT });

			// Mark in queue
			t.mInQueue = true;

			// Resort heap
			Span<Entry> heap = mBase.AsSpan();
			BinaryHeapPush(heap, 0, heap.Length, new TriangleSorter_Less());
		}

		/// <summary>Peek the next closest triangle without removing it</summary>
		public int PeekClosest()
		{
			return mBase.front().mBlockIndex;
		}

		/// <summary>Get next closest triangle</summary>
		public int PopClosest()
		{
			// Move closest to end
			Span<Entry> heap = mBase.AsSpan();
			BinaryHeapPop(heap, 0, heap.Length, new TriangleSorter_Less());

			// Remove last triangle
			int t = mBase.back().mBlockIndex;
			mBase.pop_back();
			return t;
		}
	}


	/// <summary>Constructor</summary>
	public EPAConvexHullBuilder(Points inPositions)
	{
		mPositions = inPositions;
		mTriangleQueue.mFactory = mFactory;
	}

	// Perf: the C++ builder is a stack object in EPAPenetrationDepth::GetPenetrationDepthStepEPA; here it is a class holding a
	// triangle factory (256 blocks) and a triangle queue, so one instance per thread is reused instead of new ones per EPA run.
	// sAcquire takes it out of the slot while in use (a nested run allocates a fresh one) and puts it in the state the constructor
	// gives: the factory has no triangles (Clear: blocks above the high water mark are never read), the queue is empty, mPositions set.
	[ThreadStatic] private static EPAConvexHullBuilder? sThreadInstance;

	public static EPAConvexHullBuilder sAcquire(Points inPositions)
	{
		EPAConvexHullBuilder? builder = sThreadInstance;
		if (builder == null)
			return new EPAConvexHullBuilder(inPositions);
		sThreadInstance = null;
		builder.mFactory.Clear();
		builder.mTriangleQueue.mBase.clear();
		builder.mPositions = inPositions;
		return builder;
	}

	public void Release()
	{
		mTriangleQueue.mBase.clear();
		mPositions = null!;
		sThreadInstance = this;
	}

	/// <summary>Perf: returns the thread instances of the builder and its points when the C++ stack objects go out of scope</summary>
	public readonly ref struct ScopedRelease
	{
		private readonly EPAConvexHullBuilder? mBuilder;
		private readonly Points? mPoints;

		public ScopedRelease(EPAConvexHullBuilder? inBuilder, Points? inPoints)
		{
			mBuilder = inBuilder;
			mPoints = inPoints;
		}

		public readonly void Dispose()
		{
			mBuilder?.Release();
			mPoints?.Release();
		}
	}

	/// <summary>Memberwise copy constructor (not in the source; required for class kinds)</summary>
	public EPAConvexHullBuilder(EPAConvexHullBuilder inRHS)
	{
		mFactory = new TriangleFactory(inRHS.mFactory);
		mPositions = inRHS.mPositions;
		mTriangleQueue = new TriangleQueue(inRHS.mTriangleQueue);
		mTriangleQueue.mFactory = mFactory;
	}

	/// <summary>Initialize the hull with 3 points</summary>
	public void Initialize(int inIdx1, int inIdx2, int inIdx3)
	{
		// Release triangles
		mFactory.Clear();

		// Create triangles (back to back)
		int t1 = CreateTriangle(inIdx1, inIdx2, inIdx3);
		int t2 = CreateTriangle(inIdx1, inIdx3, inIdx2);

		// Link triangles edges
		sLinkTriangle(mFactory, t1, 0, t2, 2);
		sLinkTriangle(mFactory, t1, 1, t2, 1);
		sLinkTriangle(mFactory, t1, 2, t2, 0);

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
	public int PeekClosestTriangleInQueue()
	{
		return mTriangleQueue.PeekClosest();
	}

	/// <summary>Access to the next closest triangle to the origin and remove it from the queue.</summary>
	public int PopClosestTriangleFromQueue()
	{
		return mTriangleQueue.PopClosest();
	}

	/// <summary>Port: the triangle with block index inIndex, triangles are referred to by index instead of pointer</summary>
	public ref Triangle GetTriangle(int inIndex)
	{
		return ref mFactory[inIndex];
	}

	/// <summary>
	/// Find the triangle on which inPosition is the furthest to the front
	/// Note this function works as long as all points added have been added with AddPoint(..., FLT_MAX).
	/// </summary>
	public int FindFacingTriangle(Vec3Arg inPosition, out float outBestDistSq)
	{
		int best = -1; // Port: -1 is the source's nullptr
		float best_dist_sq = 0.0f;

		for (int q = 0; q < mTriangleQueue.Count; ++q)
		{
			ref Triangle t = ref mTriangleQueue[q];
			if (!t.mRemoved)
			{
				float dot = t.mNormal.Dot(inPosition - t.mCentroid);
				if (dot > 0.0f)
				{
					float dist_sq = dot * dot / t.mNormal.LengthSq();
					if (dist_sq > best_dist_sq)
					{
						best = mTriangleQueue.mBase[q].mBlockIndex;
						best_dist_sq = dist_sq;
					}
				}
			}
		}

		outBestDistSq = best_dist_sq;
		return best;
	}

	/// <summary>Add a new point to the convex hull</summary>
	public bool AddPoint(int inFacingTriangle, int inIdx, float inClosestDistSq, ref StaticArray<int, Storage_128<int>> outTriangles)
	{
		// Get position
		Vec3 pos = mPositions.mBase[inIdx];



		// Find edge of convex hull of triangles that are not facing the new vertex w
		// Perf: a field of the per-thread builder instead of a local zeroed in full (cMaxEdgeLength edges) on every call
		ref StaticArray<Edge, Storage_128<Edge>> edges = ref mAddPointEdges;
		edges.clear();
		if (!FindEdge(inFacingTriangle, pos, ref edges))
			return false;

		// Create new triangles
		int num_edges = (int)edges.size();
		for (int i = 0; i < num_edges; ++i)
		{
			// Create new triangle
			int nt = CreateTriangle(edges[i].mStartIdx, edges[(i + 1) % num_edges].mStartIdx, inIdx);
			if (nt == -1)
				return false;
			outTriangles.push_back(nt);

			// Check if we need to put this triangle in the priority queue
			ref Triangle nt_ref = ref mFactory[nt];
			if ((nt_ref.mClosestPointInterior && nt_ref.mClosestLenSq < inClosestDistSq)	// For the main algorithm
				|| nt_ref.mClosestLenSq < 0.0f)											// For when the origin is not inside the hull yet
				mTriangleQueue.push_back(nt);
		}

		// Link edges
		for (int i = 0; i < num_edges; ++i)
		{
			sLinkTriangle(mFactory, outTriangles[i], 0, edges[i].mNeighbourTriangle, edges[i].mNeighbourEdge);
			sLinkTriangle(mFactory, outTriangles[i], 1, outTriangles[(i + 1) % num_edges], 2);
		}



		return true;
	}

	/// <summary>Free a triangle</summary>
	// Port: takes the block index of the triangle
	public void FreeTriangle(int inT)
	{
#if JPH_ENABLE_ASSERTS
		// Make sure that this triangle is not connected
		ref Triangle t = ref mFactory[inT];
		JPH.Assert(t.mRemoved);
		for (int i = 0; i < 3; ++i)
			JPH.Assert(t.mEdge[i].mNeighbourTriangle == -1);
#endif


		mFactory.FreeTriangle(inT);
	}

	/// <summary>Create a new triangle</summary>
	// Port: returns the block index, -1 when the buffer is full
	private int CreateTriangle(int inIdx1, int inIdx2, int inIdx3)
	{
		// Call provider to create triangle
		int t = mFactory.CreateTriangle(inIdx1, inIdx2, inIdx3, mPositions.mBase.AsSpan());
		if (t == -1)
			return -1;



		return t;
	}

	/// <summary>Link triangle edge to other triangle edge</summary>
	// Port: triangles are block indices, so the factory is needed to reach them
	private static void sLinkTriangle(TriangleFactory inFactory, int inT1, int inEdge1, int inT2, int inEdge2)
	{
		JPH.Assert(inEdge1 >= 0 && inEdge1 < 3);
		JPH.Assert(inEdge2 >= 0 && inEdge2 < 3);
		ref Triangle t1 = ref inFactory[inT1];
		ref Triangle t2 = ref inFactory[inT2];
		ref Edge e1 = ref t1.mEdge[inEdge1];
		ref Edge e2 = ref t2.mEdge[inEdge2];

		// Check not connected yet
		JPH.Assert(e1.mNeighbourTriangle == -1);
		JPH.Assert(e2.mNeighbourTriangle == -1);

		// Check vertices match
		JPH.Assert(e1.mStartIdx == t2.GetNextEdge(inEdge2).mStartIdx);
		JPH.Assert(e2.mStartIdx == t1.GetNextEdge(inEdge1).mStartIdx);

		// Link up
		e1.mNeighbourTriangle = inT2;
		e1.mNeighbourEdge = inEdge2;
		e2.mNeighbourTriangle = inT1;
		e2.mNeighbourEdge = inEdge1;
	}

	/// <summary>Unlink this triangle</summary>
	// Port: takes the block index of the triangle
	private void UnlinkTriangle(int inT)
	{
		ref Triangle t = ref mFactory[inT];

		// Unlink from neighbours
		for (int i = 0; i < 3; ++i)
		{
			ref Edge edge = ref t.mEdge[i];
			if (edge.mNeighbourTriangle != -1)
			{
				ref Edge neighbour_edge = ref mFactory[edge.mNeighbourTriangle].mEdge[edge.mNeighbourEdge];

				// Validate that neighbour points to us
				JPH.Assert(neighbour_edge.mNeighbourTriangle == inT);
				JPH.Assert(neighbour_edge.mNeighbourEdge == i);

				// Unlink
				neighbour_edge.mNeighbourTriangle = -1;
				edge.mNeighbourTriangle = -1;
			}
		}

		// If this triangle is not in the priority queue, we can delete it now
		if (!t.mInQueue)
			FreeTriangle(inT);
	}

	/// <summary>Perf: the C++ StackEntry stack[cMaxEdgeLength] of FindEdge as an inline array</summary>
	[System.Runtime.CompilerServices.InlineArray(cMaxEdgeLength)]
	private struct FindEdge_Stack
	{
		private FindEdge_StackEntry mElement0;
	}

	/// <summary>Stack entry hoisted from the local struct StackEntry of FindEdge</summary>
	private struct FindEdge_StackEntry
	{
		public int mTriangle; // Port: block index
		public int mEdge;
		public int mIter;
	}

	// Perf: scratch storage the source keeps in uninitialised locals, see FindEdge and AddPoint
	private FindEdge_Stack mFindEdgeStack;
	private StaticArray<Edge, Storage_128<Edge>> mAddPointEdges = new();
	/// <summary>Perf: the new_triangles local of EPAPenetrationDepth, held here so it is not zeroed in full on every iteration</summary>
	internal StaticArray<int, Storage_128<int>> mNewTriangles = new();

	/// <summary>
	/// Given one triangle that faces inVertex, find the edges of the triangles that are not facing inVertex.
	/// Will flag all those triangles for removal.
	/// </summary>
	private bool FindEdge(int inFacingTriangle, Vec3Arg inVertex, ref StaticArray<Edge, Storage_128<Edge>> outEdges)
	{
		// Assert that we were given an empty array
		JPH.Assert(outEdges.empty());

		// Should start with a facing triangle
		JPH.Assert(mFactory[inFacingTriangle].IsFacing(inVertex));

		// Flag as removed
		mFactory[inFacingTriangle].mRemoved = true;

		// Instead of recursing, we build our own stack with the information we need
		// Perf: a stack array as in the C++ instead of a new managed array per call 
		// Perf: the source's stack array is an uninitialised local; as a local it would be zeroed in full (cMaxEdgeLength entries)
		// on every call. The builder is reused per thread, so the stack is a field: every entry is written before it is read, as in the source.
		ref FindEdge_Stack stack = ref mFindEdgeStack;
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
				ref Edge e = ref mFactory[cur_entry.mTriangle].mEdge[(cur_entry.mEdge + cur_entry.mIter) % 3];
				int n = e.mNeighbourTriangle;
				if (n != -1 && !mFactory[n].mRemoved)
				{
					ref Triangle nt = ref mFactory[n];

					// Check if vertex is on the front side of this triangle
					if (nt.IsFacing(inVertex))
					{
						// Vertex on front, this triangle needs to be removed
						nt.mRemoved = true;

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
						next_expected_start_idx = nt.mEdge[e.mNeighbourEdge].mStartIdx;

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
	private readonly TriangleFactory mFactory = new();
	/// <summary>List of positions (some of them are part of the hull)</summary>
	private Points mPositions;
	/// <summary>List of triangles that are part of the hull that still need to be checked (if !mRemoved)</summary>
	private readonly TriangleQueue mTriangleQueue = new();
}
