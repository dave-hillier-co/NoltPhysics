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
	public const int MaxTriangles = 256;
	/// <summary>Max number of points in hull</summary>
	public const int MaxPoints = MaxTriangles / 2;

	// Constants
	/// <summary>Max number of edges in FindEdge</summary>
	public const int MaxEdgeLength = 128;
	/// <summary>Minimum area of a triangle before, if smaller than this it will not be added to the priority queue</summary>
	public const float MinTriangleArea = 1.0e-10f;
	/// <summary>Epsilon value used to determine if a point is in the interior of a triangle</summary>
	public const float BarycentricEpsilon = 1.0e-3f;

	// Forward declare
	// class Triangle;

	/// <summary>Class that holds the information of an edge</summary>
	public struct Edge
	{
		// Information about neighbouring triangle
		/// <summary>Triangle that neighbours this triangle</summary>
		// Port: a block index in the TriangleFactory instead of a Triangle pointer; -1 is the source's nullptr
		public int NeighbourTriangle;
		/// <summary>Index in mEdge that specifies edge that this Edge is connected to</summary>
		public int NeighbourEdge;

		/// <summary>Vertex index in mPositions that indicates the start vertex of this edge</summary>
		public int StartIdx;
	}

	// using Edges = StaticArray<Edge, cMaxEdgeLength>;
	// using NewTriangles = StaticArray<Triangle *, cMaxEdgeLength>;

	/// <summary>Port: inline storage for the 3 edges of a triangle (the C++ Edge mEdge[3]), so the struct holds no array reference</summary>
	[System.Runtime.CompilerServices.InlineArray(3)]
	public struct EdgeArray
	{
		private Edge _element0;
	}

	/// <summary>Port: inline storage for the 2 barycentric coordinates of a triangle (the C++ float mLambda[2])</summary>
	[System.Runtime.CompilerServices.InlineArray(2)]
	public struct LambdaArray
	{
		private float _element0;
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
		public void Construct(int idx0, int idx1, int idx2, ReadOnlySpan<Vec3> positions)
		{
			// Port: only the members the source's constructor initialises (the default member initialisers) are written. A block is
			// reused without being cleared, as in the source, so mNeighbourEdge, mLambda and mLambdaRelativeTo0 keep stale values until
			// set; every reader checks the link or flag that says they were set first. Perf: clearing the whole struct was a zeroing
			// the source does not do.
			ClosestLenSq = FLT_MAX;
			ClosestPointInterior = false;
			Removed = false;
			InQueue = false;

			// Fill in indexes
			JPH.Assert(idx0 != idx1 && idx0 != idx2 && idx1 != idx2);
			mEdge[0].StartIdx = idx0;
			mEdge[1].StartIdx = idx1;
			mEdge[2].StartIdx = idx2;

			// Clear links
			mEdge[0].NeighbourTriangle = -1;
			mEdge[1].NeighbourTriangle = -1;
			mEdge[2].NeighbourTriangle = -1;

			// Get vertex positions
			Vec3 y0 = positions[idx0];
			Vec3 y1 = positions[idx1];
			Vec3 y2 = positions[idx2];

			// Calculate centroid
			Centroid = (y0 + y1 + y2) / 3.0f;

			// Calculate edges
			Vec3 y10 = y1 - y0;
			Vec3 y20 = y2 - y0;
			Vec3 y21 = y2 - y1;

			// The most accurate normal is calculated by using the two shortest edges
			// See: https://box2d.org/posts/2014/01/troublesome-triangle/
			// The difference in normals is most pronounced when one edge is much smaller than the others (in which case the other 2 must have roughly the same length).
			// Therefore we can suffice by just picking the shortest from 2 edges and use that with the 3rd edge to calculate the normal.
			// We first check which of the edges is shorter.
			float y20DotY20 = y20.Dot(y20);
			float y21DotY21 = y21.Dot(y21);
			if (y20DotY20 < y21DotY21)
			{
				// We select the edges y10 and y20
				Normal = y10.CrossPrecise(y20);

				// Check if triangle is degenerate
				float normalLenSq = Normal.LengthSq();
				if (normalLenSq > MinTriangleArea)
				{
					// Determine distance between triangle and origin: distance = (centroid - origin) . normal / |normal|
					// Note that this way of calculating the closest point is much more accurate than first calculating barycentric coordinates and then calculating the closest
					// point based on those coordinates. Note that we preserve the sign of the distance to check on which side the origin is.
					float cDotN = Centroid.Dot(Normal);
					ClosestLenSq = MathF.Abs(cDotN) * cDotN / normalLenSq;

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
					float y10DotY10 = y10.LengthSq();
					float y10DotY20 = y10.Dot(y20);
					float determinant = DifferenceOfProducts(y10DotY10, y20DotY20, y10DotY20, y10DotY20);
					if (determinant > 0.0f) // If determinant == 0 then the system is linearly dependent and the triangle is degenerate, since y10.10 * y20.y20 > y10.y20^2 it should also be > 0
					{
						float y0DotY10 = y0.Dot(y10);
						float y0DotY20 = y0.Dot(y20);
						float l0 = DifferenceOfProducts(y10DotY20, y0DotY20, y20DotY20, y0DotY10) / determinant;
						float l1 = DifferenceOfProducts(y10DotY20, y0DotY10, y10DotY10, y0DotY20) / determinant;
						Lambda[0] = l0;
						Lambda[1] = l1;
						LambdaRelativeTo0 = true;

						// Check if closest point is interior to the triangle. For a convex hull which contains the origin each face must contain the origin, but because
						// our faces are triangles, we can have multiple coplanar triangles and only 1 will have the origin as an interior point. We want to use this triangle
						// to calculate the contact points because it gives the most accurate results, so we will only add these triangles to the priority queue.
						if (l0 > -BarycentricEpsilon && l1 > -BarycentricEpsilon && l0 + l1 < 1.0f + BarycentricEpsilon)
							ClosestPointInterior = true;
					}
				}
			}
			else
			{
				// We select the edges y10 and y21
				Normal = y10.CrossPrecise(y21);

				// Check if triangle is degenerate
				float normalLenSq = Normal.LengthSq();
				if (normalLenSq > MinTriangleArea)
				{
					// Again calculate distance between triangle and origin
					float cDotN = Centroid.Dot(Normal);
					ClosestLenSq = MathF.Abs(cDotN) * cDotN / normalLenSq;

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
					float y10DotY10 = y10.LengthSq();
					float y10DotY21 = y10.Dot(y21);
					float determinant = DifferenceOfProducts(y10DotY10, y21DotY21, y10DotY21, y10DotY21);
					if (determinant > 0.0f)
					{
						float y1DotY10 = y1.Dot(y10);
						float y1DotY21 = y1.Dot(y21);
						float l0 = DifferenceOfProducts(y21DotY21, y1DotY10, y10DotY21, y1DotY21) / determinant;
						float l1 = DifferenceOfProducts(y10DotY21, y1DotY10, y10DotY10, y1DotY21) / determinant;
						Lambda[0] = l0;
						Lambda[1] = l1;
						LambdaRelativeTo0 = false;

						// Again check if the closest point is inside the triangle
						if (l0 > -BarycentricEpsilon && l1 > -BarycentricEpsilon && l0 + l1 < 1.0f + BarycentricEpsilon)
							ClosestPointInterior = true;
					}
				}
			}
		}

		/// <summary>Check if triangle is facing inPosition</summary>
		public readonly bool IsFacing(Vec3 position)
		{
			JPH.Assert(!Removed);
			return Normal.Dot(position - Centroid) > 0.0f;
		}

		/// <summary>Check if triangle is facing the origin</summary>
		public readonly bool IsFacingOrigin()
		{
			JPH.Assert(!Removed);
			return Normal.Dot(Centroid) < 0.0f;
		}

		/// <summary>Get the next edge of edge inIndex</summary>
		public readonly Edge GetNextEdge(int index) =>
			// Port: returned by value, a ref to an element of the inline array is not returnable from a struct member
			mEdge[(index + 1) % 3];

		/// <summary>3 edges of this triangle</summary>
		public EdgeArray mEdge;
		/// <summary>Normal of this triangle, length is 2 times area of triangle</summary>
		public Vec3 Normal;
		/// <summary>Center of the triangle</summary>
		public Vec3 Centroid;
		/// <summary>Closest distance^2 from origin to triangle</summary>
		public float ClosestLenSq;
		/// <summary>Barycentric coordinates of closest point to origin on triangle</summary>
		public LambdaArray Lambda;
		/// <summary>How to calculate the closest point, true: y0 + l0 * (y1 - y0) + l1 * (y2 - y0), false: y1 + l0 * (y0 - y1) + l1 * (y2 - y1)</summary>
		public bool LambdaRelativeTo0;
		/// <summary>Flag that indicates that the closest point from this triangle to the origin is an interior point</summary>
		public bool ClosestPointInterior;
		/// <summary>Flag that indicates that triangle has been removed</summary>
		public bool Removed;
		/// <summary>Flag that indicates that this triangle was placed in the sorted heap (stays true after it is popped because the triangle is freed by the main EPA algorithm loop)</summary>
		public bool InQueue;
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
			public int NextFree;
		}

		/// <summary>Storage for triangle data</summary>
		private readonly Block[] _triangles = new Block[MaxTriangles];
		// Block *mNextFree, held as an index into mTriangles; -1 for none
		/// <summary>List of free triangles</summary>
		private int _nextFree = -1;
		/// <summary>High water mark for used triangles (if mNextFree == nullptr we can take one from here)</summary>
		private int _highWatermark = 0;

		/// <summary>Default constructor (implicit in the source; required because a copy constructor is declared)</summary>
		public TriangleFactory()
		{
		}

		/// <summary>Memberwise copy constructor (not in the source; required for class kinds)</summary>
		public TriangleFactory(TriangleFactory rhs)
		{
			rhs._triangles.AsSpan().CopyTo(_triangles);
			_nextFree = rhs._nextFree;
			_highWatermark = rhs._highWatermark;
		}

		/// <summary>Return all triangles to the free pool</summary>
		public void Clear()
		{
			_nextFree = -1;
			_highWatermark = 0;
		}

		/// <summary>Allocate a new triangle with 3 indexes</summary>
		// Port: returns the block index of the triangle, -1 when the buffer is full (the source's nullptr)
		public int CreateTriangle(int idx0, int idx1, int idx2, ReadOnlySpan<Vec3> positions)
		{
			int index;
			if (_nextFree != -1)
			{
				// Entry available from the free list
				index = _nextFree;
				_nextFree = _triangles[index].NextFree;
			}
			else
			{
				// Allocate from never used before triangle store
				if (_highWatermark >= MaxTriangles)
					return -1; // Buffer full
				index = _highWatermark;
				++_highWatermark;
			}

			// Call constructor
			// Port: constructed in place in the block, see Triangle.Construct
			_triangles[index].mTriangle.Construct(idx0, idx1, idx2, positions);

			return index;
		}

		/// <summary>Port: the triangle held by block inIndex, triangles are referred to by block index</summary>
		public ref Triangle this[int index] => ref _triangles[index].mTriangle;

		/// <summary>Free a triangle</summary>
		// Port: takes the block index of the triangle instead of a pointer
		public void FreeTriangle(int t)
		{
			// Destruct triangle
			// inT->~Triangle();
			// memset(inT, 0xcd, sizeof(Triangle)); debug-only poisoning of freed memory, not needed (Construct overwrites a reused block)

			// The block that holds inT, this replaces the reinterpret_cast of inT to Block *
			JPH.Assert(t >= 0 && t < _highWatermark);

			// Add triangle to the free list
			_triangles[t].NextFree = _nextFree;
			_nextFree = t;
		}
	}

	// Typedefs
	// using PointsBase = StaticArray<Vec3, cMaxPoints>;
	// using Triangles = StaticArray<Triangle *, cMaxTriangles>; (Port: triangles are block indices, see Triangle)

	/// <summary>Specialized points list that allows direct access to the size</summary>
	public class Points
	{
		/// <summary>The StaticArray base of this list</summary>
		public StaticArray<Vec3, Storage_128<Vec3>> Base = new();

		/// <summary>Default constructor (implicit in the source; required because a copy constructor is declared)</summary>
		public Points()
		{
		}

		/// <summary>Memberwise copy constructor (not in the source; required for class kinds)</summary>
		public Points(Points rhs)
		{
			Base = rhs.Base;
		}

		public ref uint GetSizeRef() => ref Base._size;

		// Perf: the C++ Points is a member of a stack object (EPAPenetrationDepth::SupportPoints); here it is a class, so one instance
		// per thread is reused instead of a new 2 KB object per EPA run. sAcquire takes it out of the slot while in use (a nested
		// run allocates a fresh one) and empties it, which is the state the constructor gives (only elements below the size are read).
		[ThreadStatic] private static Points? t_threadInstance;

		public static Points Acquire()
		{
			Points? points = t_threadInstance;
			if (points == null)
				return new Points();
			t_threadInstance = null;
			points.Base.clear();
			return points;
		}

		public void Release() => t_threadInstance = this;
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
			public float ClosestLenSq;
			public int BlockIndex;
		}

		/// <summary>The StaticArray base of this queue</summary>
		public StaticArray<Entry, Storage_256<Entry>> Base = new();

		/// <summary>Port: the factory whose blocks the entries index</summary>
		internal TriangleFactory _factory = null!;

		/// <summary>Default constructor (implicit in the source; required because a copy constructor is declared)</summary>
		public TriangleQueue()
		{
		}

		/// <summary>Memberwise copy constructor (not in the source; required for class kinds)</summary>
		public TriangleQueue(TriangleQueue rhs)
		{
			Base = rhs.Base;
			_factory = rhs._factory;
		}

		/// <summary>Function to sort triangles on closest distance to origin</summary>
		public static bool TriangleSorter(ref Triangle t1, ref Triangle t2) => t1.ClosestLenSq > t2.ClosestLenSq;

		/// <summary>Port: sTriangleSorter on the keys the entries carry, as the comparer struct the heap functions take (contract Less)</summary>
		private readonly struct TriangleSorter_Less : ILess<Entry>
		{
			[MethodImpl(MethodImplOptions.AggressiveInlining)]
			public bool Invoke(Entry t1, Entry t2) => t1.ClosestLenSq > t2.ClosestLenSq;
		}

		/// <summary>Number of triangles in the queue</summary>
		public int Count => (int)Base.size();

		/// <summary>The triangle of entry inIndex (heap order)</summary>
		public ref Triangle this[int index] => ref _factory[Base[index].BlockIndex];

		/// <summary>Add triangle to the list</summary>
		// Port: takes the block index of the triangle
		public void push_back(int inT)
		{
			ref Triangle t = ref _factory[inT];

			// Add to base
			Base.push_back(new Entry { ClosestLenSq = t.ClosestLenSq, BlockIndex = inT });

			// Mark in queue
			t.InQueue = true;

			// Resort heap
			Span<Entry> heap = Base.AsSpan();
			BinaryHeapPush(heap, 0, heap.Length, new TriangleSorter_Less());
		}

		/// <summary>Peek the next closest triangle without removing it</summary>
		public int PeekClosest() => Base.front().BlockIndex;

		/// <summary>Get next closest triangle</summary>
		public int PopClosest()
		{
			// Move closest to end
			Span<Entry> heap = Base.AsSpan();
			BinaryHeapPop(heap, 0, heap.Length, new TriangleSorter_Less());

			// Remove last triangle
			int t = Base.back().BlockIndex;
			Base.pop_back();
			return t;
		}
	}


	/// <summary>Constructor</summary>
	public EPAConvexHullBuilder(Points positions)
	{
		_positions = positions;
		_triangleQueue._factory = _factory;
	}

	// Perf: the C++ builder is a stack object in EPAPenetrationDepth::GetPenetrationDepthStepEPA; here it is a class holding a
	// triangle factory (256 blocks) and a triangle queue, so one instance per thread is reused instead of new ones per EPA run.
	// sAcquire takes it out of the slot while in use (a nested run allocates a fresh one) and puts it in the state the constructor
	// gives: the factory has no triangles (Clear: blocks above the high water mark are never read), the queue is empty, mPositions set.
	[ThreadStatic] private static EPAConvexHullBuilder? t_threadInstance;

	public static EPAConvexHullBuilder Acquire(Points positions)
	{
		EPAConvexHullBuilder? builder = t_threadInstance;
		if (builder == null)
			return new EPAConvexHullBuilder(positions);
		t_threadInstance = null;
		builder._factory.Clear();
		builder._triangleQueue.Base.clear();
		builder._positions = positions;
		return builder;
	}

	public void Release()
	{
		_triangleQueue.Base.clear();
		_positions = null!;
		t_threadInstance = this;
	}

	/// <summary>Perf: returns the thread instances of the builder and its points when the C++ stack objects go out of scope</summary>
	public readonly ref struct ScopedRelease
	{
		private readonly EPAConvexHullBuilder? _builder;
		private readonly Points? _points;

		public ScopedRelease(EPAConvexHullBuilder? builder, Points? points)
		{
			_builder = builder;
			_points = points;
		}

		public readonly void Dispose()
		{
			_builder?.Release();
			_points?.Release();
		}
	}

	/// <summary>Memberwise copy constructor (not in the source; required for class kinds)</summary>
	public EPAConvexHullBuilder(EPAConvexHullBuilder rhs)
	{
		_factory = new TriangleFactory(rhs._factory);
		_positions = rhs._positions;
		_triangleQueue = new TriangleQueue(rhs._triangleQueue);
		_triangleQueue._factory = _factory;
	}

	/// <summary>Initialize the hull with 3 points</summary>
	public void Initialize(int idx1, int idx2, int idx3)
	{
		// Release triangles
		_factory.Clear();

		// Create triangles (back to back)
		int t1 = CreateTriangle(idx1, idx2, idx3);
		int t2 = CreateTriangle(idx1, idx3, idx2);

		// Link triangles edges
		LinkTriangle(_factory, t1, 0, t2, 2);
		LinkTriangle(_factory, t1, 1, t2, 1);
		LinkTriangle(_factory, t1, 2, t2, 0);

		// Always add both triangles to the priority queue
		_triangleQueue.push_back(t1);
		_triangleQueue.push_back(t2);

	}

	/// <summary>Check if there's another triangle to process from the queue</summary>
	public bool HasNextTriangle() => !_triangleQueue.Base.empty();

	/// <summary>Access to the next closest triangle to the origin (won't remove it from the queue).</summary>
	public int PeekClosestTriangleInQueue() => _triangleQueue.PeekClosest();

	/// <summary>Access to the next closest triangle to the origin and remove it from the queue.</summary>
	public int PopClosestTriangleFromQueue() => _triangleQueue.PopClosest();

	/// <summary>Port: the triangle with block index inIndex, triangles are referred to by index instead of pointer</summary>
	public ref Triangle GetTriangle(int index) => ref _factory[index];

	/// <summary>
	/// Find the triangle on which inPosition is the furthest to the front
	/// Note this function works as long as all points added have been added with AddPoint(..., FLT_MAX).
	/// </summary>
	public int FindFacingTriangle(Vec3 position, out float bestDistSq)
	{
		int best = -1; // Port: -1 is the source's nullptr
		float best_dist_sq = 0.0f;

		for (int q = 0; q < _triangleQueue.Count; ++q)
		{
			ref Triangle t = ref _triangleQueue[q];
			if (!t.Removed)
			{
				float dot = t.Normal.Dot(position - t.Centroid);
				if (dot > 0.0f)
				{
					float distSq = dot * dot / t.Normal.LengthSq();
					if (distSq > best_dist_sq)
					{
						best = _triangleQueue.Base[q].BlockIndex;
						best_dist_sq = distSq;
					}
				}
			}
		}

		bestDistSq = best_dist_sq;
		return best;
	}

	/// <summary>Add a new point to the convex hull</summary>
	public bool AddPoint(int facingTriangle, int idx, float closestDistSq, ref StaticArray<int, Storage_128<int>> triangles)
	{
		// Get position
		Vec3 pos = _positions.Base[idx];



		// Find edge of convex hull of triangles that are not facing the new vertex w
		// Perf: a field of the per-thread builder instead of a local zeroed in full (cMaxEdgeLength edges) on every call
		ref StaticArray<Edge, Storage_128<Edge>> edges = ref _addPointEdges;
		edges.clear();
		if (!FindEdge(facingTriangle, pos, ref edges))
			return false;

		// Create new triangles
		int numEdges = (int)edges.size();
		for (int i = 0; i < numEdges; ++i)
		{
			// Create new triangle
			int nt = CreateTriangle(edges[i].StartIdx, edges[(i + 1) % numEdges].StartIdx, idx);
			if (nt == -1)
				return false;
			triangles.push_back(nt);

			// Check if we need to put this triangle in the priority queue
			ref Triangle ntRef = ref _factory[nt];
			if ((ntRef.ClosestPointInterior && ntRef.ClosestLenSq < closestDistSq)	// For the main algorithm
				|| ntRef.ClosestLenSq < 0.0f)											// For when the origin is not inside the hull yet
				_triangleQueue.push_back(nt);
		}

		// Link edges
		for (int i = 0; i < numEdges; ++i)
		{
			LinkTriangle(_factory, triangles[i], 0, edges[i].NeighbourTriangle, edges[i].NeighbourEdge);
			LinkTriangle(_factory, triangles[i], 1, triangles[(i + 1) % numEdges], 2);
		}



		return true;
	}

	/// <summary>Free a triangle</summary>
	// Port: takes the block index of the triangle
	public void FreeTriangle(int inT)
	{
#if JPH_ENABLE_ASSERTS
		// Make sure that this triangle is not connected
		ref Triangle t = ref _factory[inT];
		JPH.Assert(t.Removed);
		for (int i = 0; i < 3; ++i)
			JPH.Assert(t.mEdge[i].NeighbourTriangle == -1);
#endif


		_factory.FreeTriangle(inT);
	}

	/// <summary>Create a new triangle</summary>
	// Port: returns the block index, -1 when the buffer is full
	private int CreateTriangle(int idx1, int idx2, int idx3)
	{
		// Call provider to create triangle
		int t = _factory.CreateTriangle(idx1, idx2, idx3, _positions.Base.AsSpan());
		if (t == -1)
			return -1;



		return t;
	}

	/// <summary>Link triangle edge to other triangle edge</summary>
	// Port: triangles are block indices, so the factory is needed to reach them
	private static void LinkTriangle(TriangleFactory factory, int inT1, int edge1, int inT2, int edge2)
	{
		JPH.Assert(edge1 >= 0 && edge1 < 3);
		JPH.Assert(edge2 >= 0 && edge2 < 3);
		ref Triangle t1 = ref factory[inT1];
		ref Triangle t2 = ref factory[inT2];
		ref Edge e1 = ref t1.mEdge[edge1];
		ref Edge e2 = ref t2.mEdge[edge2];

		// Check not connected yet
		JPH.Assert(e1.NeighbourTriangle == -1);
		JPH.Assert(e2.NeighbourTriangle == -1);

		// Check vertices match
		JPH.Assert(e1.StartIdx == t2.GetNextEdge(edge2).StartIdx);
		JPH.Assert(e2.StartIdx == t1.GetNextEdge(edge1).StartIdx);

		// Link up
		e1.NeighbourTriangle = inT2;
		e1.NeighbourEdge = edge2;
		e2.NeighbourTriangle = inT1;
		e2.NeighbourEdge = edge1;
	}

	/// <summary>Unlink this triangle</summary>
	// Port: takes the block index of the triangle
	private void UnlinkTriangle(int inT)
	{
		ref Triangle t = ref _factory[inT];

		// Unlink from neighbours
		for (int i = 0; i < 3; ++i)
		{
			ref Edge edge = ref t.mEdge[i];
			if (edge.NeighbourTriangle != -1)
			{
				ref Edge neighbourEdge = ref _factory[edge.NeighbourTriangle].mEdge[edge.NeighbourEdge];

				// Validate that neighbour points to us
				JPH.Assert(neighbourEdge.NeighbourTriangle == inT);
				JPH.Assert(neighbourEdge.NeighbourEdge == i);

				// Unlink
				neighbourEdge.NeighbourTriangle = -1;
				edge.NeighbourTriangle = -1;
			}
		}

		// If this triangle is not in the priority queue, we can delete it now
		if (!t.InQueue)
			FreeTriangle(inT);
	}

	/// <summary>Perf: the C++ StackEntry stack[cMaxEdgeLength] of FindEdge as an inline array</summary>
	[System.Runtime.CompilerServices.InlineArray(MaxEdgeLength)]
	private struct FindEdge_Stack
	{
		private FindEdge_StackEntry _element0;
	}

	/// <summary>Stack entry hoisted from the local struct StackEntry of FindEdge</summary>
	private struct FindEdge_StackEntry
	{
		public int mTriangle; // Port: block index
		public int mEdge;
		public int Iter;
	}

	// Perf: scratch storage the source keeps in uninitialised locals, see FindEdge and AddPoint
	private FindEdge_Stack _findEdgeStack;
	private StaticArray<Edge, Storage_128<Edge>> _addPointEdges = new();
	/// <summary>Perf: the new_triangles local of EPAPenetrationDepth, held here so it is not zeroed in full on every iteration</summary>
	internal StaticArray<int, Storage_128<int>> _newTriangles = new();

	/// <summary>
	/// Given one triangle that faces inVertex, find the edges of the triangles that are not facing inVertex.
	/// Will flag all those triangles for removal.
	/// </summary>
	private bool FindEdge(int facingTriangle, Vec3 vertex, ref StaticArray<Edge, Storage_128<Edge>> edges)
	{
		// Assert that we were given an empty array
		JPH.Assert(edges.empty());

		// Should start with a facing triangle
		JPH.Assert(_factory[facingTriangle].IsFacing(vertex));

		// Flag as removed
		_factory[facingTriangle].Removed = true;

		// Instead of recursing, we build our own stack with the information we need
		// Perf: a stack array as in the C++ instead of a new managed array per call 
		// Perf: the source's stack array is an uninitialised local; as a local it would be zeroed in full (cMaxEdgeLength entries)
		// on every call. The builder is reused per thread, so the stack is a field: every entry is written before it is read, as in the source.
		ref FindEdge_Stack stack = ref _findEdgeStack;
		int curStackPos = 0;

		// Start with the triangle / edge provided
		stack[0].mTriangle = facingTriangle;
		stack[0].mEdge = 0;
		stack[0].Iter = -1; // Start with edge 0 (is incremented below before use)

		// Next index that we expect to find, if we don't then there are 'islands'
		int nextExpectedStartIdx = -1;

		for (;;)
		{
			ref FindEdge_StackEntry curEntry = ref stack[curStackPos];

			// Next iteration
			if (++curEntry.Iter >= 3)
			{
				// This triangle needs to be removed, unlink it now
				UnlinkTriangle(curEntry.mTriangle);

				// Pop from stack
				if (--curStackPos < 0)
					break;
			}
			else
			{
				// Visit neighbour
				ref Edge e = ref _factory[curEntry.mTriangle].mEdge[(curEntry.mEdge + curEntry.Iter) % 3];
				int n = e.NeighbourTriangle;
				if (n != -1 && !_factory[n].Removed)
				{
					ref Triangle nt = ref _factory[n];

					// Check if vertex is on the front side of this triangle
					if (nt.IsFacing(vertex))
					{
						// Vertex on front, this triangle needs to be removed
						nt.Removed = true;

						// Add element to the stack of elements to visit
						curStackPos++;
						JPH.Assert(curStackPos < MaxEdgeLength);
						ref FindEdge_StackEntry newEntry = ref stack[curStackPos];
						newEntry.mTriangle = n;
						newEntry.mEdge = e.NeighbourEdge;
						newEntry.Iter = 0; // Is incremented before use, we don't need to test this edge again since we came from it
					}
					else
					{
						// Detect if edge doesn't connect to previous edge, if this happens we have found and 'island' which means
						// the newly added point is so close to the triangles of the hull that we classified some (nearly) coplanar
						// triangles as before and some behind the point. At this point we just abort adding the point because
						// we've reached numerical precision.
						// Note that we do not need to test if the first and last edge connect, since when there are islands
						// there should be at least 2 disconnects.
						if (e.StartIdx != nextExpectedStartIdx && nextExpectedStartIdx != -1)
							return false;

						// Next expected index is the start index of our neighbour's edge
						nextExpectedStartIdx = nt.mEdge[e.NeighbourEdge].StartIdx;

						// Vertex behind, keep edge
						edges.push_back(e);
					}
				}
			}
		}

		// Assert that we have a fully connected loop
		JPH.Assert(edges.empty() || edges[0].StartIdx == nextExpectedStartIdx);


		// When we start with two triangles facing away from each other and adding a point that is on the plane,
		// sometimes we consider the point in front of both causing both triangles to be removed resulting in an empty edge list.
		// In this case we fail to add the point which will result in no collision reported (the shapes are contacting in 1 point so there's 0 penetration)
		return edges.size() >= 3;
	}

	/// <summary>Factory to create new triangles and remove old ones</summary>
	private readonly TriangleFactory _factory = new();
	/// <summary>List of positions (some of them are part of the hull)</summary>
	private Points _positions;
	/// <summary>List of triangles that are part of the hull that still need to be checked (if !mRemoved)</summary>
	private readonly TriangleQueue _triangleQueue = new();
}
