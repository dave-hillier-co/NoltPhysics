// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public struct AABBTreeBuilderStats
{
	/// <summary>@name Splitter stats</summary>
	/// <summary>Stats returned by the triangle splitter algorithm</summary>
	public TriangleSplitter.Stats mSplitterStats;

	/// <summary>@name Tree structure</summary>
	/// <summary>Surface Area Heuristic cost of this tree</summary>
	public float mSAHCost;
	/// <summary>Minimal depth of tree (number of nodes)</summary>
	public int mMinDepth;
	/// <summary>Maximum depth of tree (number of nodes)</summary>
	public int mMaxDepth;
	/// <summary>Number of nodes in the tree</summary>
	public int mNodeCount;
	/// <summary>Number of leaf nodes (that contain triangles)</summary>
	public int mLeafNodeCount;

	/// <summary>@name Configured stats</summary>
	/// <summary>Configured max triangles per leaf</summary>
	public int mMaxTrianglesPerLeaf;

	/// <summary>@name Actual stats</summary>
	/// <summary>Minimal amount of triangles in a leaf</summary>
	public int mTreeMinTrianglesPerLeaf;
	/// <summary>Maximal amount of triangles in a leaf</summary>
	public int mTreeMaxTrianglesPerLeaf;
	/// <summary>Average amount of triangles in leaf nodes</summary>
	public float mTreeAvgTrianglesPerLeaf;

	public AABBTreeBuilderStats()
	{
		mSAHCost = 0.0f;
		mMinDepth = 0;
		mMaxDepth = 0;
		mNodeCount = 0;
		mLeafNodeCount = 0;
		mMaxTrianglesPerLeaf = 0;
		mTreeMinTrianglesPerLeaf = 0;
		mTreeMaxTrianglesPerLeaf = 0;
		mTreeAvgTrianglesPerLeaf = 0.0f;
	}
}

/// <summary>
/// Helper class to build an AABB tree
/// </summary>
public class AABBTreeBuilder
{
	/// <summary>
	/// A node in the tree, contains the AABox for the tree and any child nodes or triangles
	/// </summary>
	public struct Node
	{
		/// <summary>Indicates that there is no child</summary>
		public const uint cInvalidNodeIndex = ~(uint)0;

		/// <summary>Get number of triangles in this node</summary>
		public readonly uint GetTriangleCount() => mNumTriangles;

		/// <summary>Check if this node has any children</summary>
		public readonly bool HasChildren() => mChild[0] != cInvalidNodeIndex || mChild[1] != cInvalidNodeIndex;

		/// <summary>Get child node</summary>
		// The const Node * result is the node index in inNodes, cInvalidNodeIndex stands for nullptr
		public readonly uint GetChild(uint idx, List<Node> nodes) => mChild[(int)idx] != cInvalidNodeIndex ? mChild[(int)idx] : cInvalidNodeIndex;

		/// <summary>Min depth of tree</summary>
		public readonly uint GetMinDepth(List<Node> nodes)
		{
			if (HasChildren())
			{
				uint left = nodes[(int)mChild[0]].GetMinDepth(nodes);
				uint right = nodes[(int)mChild[1]].GetMinDepth(nodes);
				return (right < left ? right : left) + 1;
			}
			else
				return 1;
		}

		/// <summary>Max depth of tree</summary>
		public readonly uint GetMaxDepth(List<Node> nodes)
		{
			if (HasChildren())
			{
				uint left = nodes[(int)mChild[0]].GetMaxDepth(nodes);
				uint right = nodes[(int)mChild[1]].GetMaxDepth(nodes);
				return (left < right ? right : left) + 1;
			}
			else
				return 1;
		}

		/// <summary>Number of nodes in tree</summary>
		public readonly uint GetNodeCount(List<Node> nodes)
		{
			if (HasChildren())
				return nodes[(int)mChild[0]].GetNodeCount(nodes) + nodes[(int)mChild[1]].GetNodeCount(nodes) + 1;
			else
				return 1;
		}

		/// <summary>Number of leaf nodes in tree</summary>
		public readonly uint GetLeafNodeCount(List<Node> nodes)
		{
			if (HasChildren())
				return nodes[(int)mChild[0]].GetLeafNodeCount(nodes) + nodes[(int)mChild[1]].GetLeafNodeCount(nodes);
			else
				return 1;
		}

		/// <summary>Get triangle count in tree</summary>
		public readonly uint GetTriangleCountInTree(List<Node> nodes)
		{
			if (HasChildren())
				return nodes[(int)mChild[0]].GetTriangleCountInTree(nodes) + nodes[(int)mChild[1]].GetTriangleCountInTree(nodes);
			else
				return GetTriangleCount();
		}

		/// <summary>Calculate min and max triangles per node</summary>
		public readonly void GetTriangleCountPerNode(List<Node> nodes, out float average, out uint min, out uint max)
		{
			min = INT_MAX;
			max = 0;
			average = 0;
			uint avgDivisor = 0;
			GetTriangleCountPerNodeInternal(nodes, ref average, ref avgDivisor, ref min, ref max);
			if (avgDivisor > 0)
				average /= avgDivisor;
		}

		/// <summary>Calculate the total cost of the tree using the surface area heuristic</summary>
		public readonly float CalculateSAHCost(List<Node> nodes, float costTraversal, float costLeaf)
		{
			float surfaceArea = mBounds.GetSurfaceArea();
			return surfaceArea > 0.0f ? CalculateSAHCostInternal(nodes, costTraversal / surfaceArea, costLeaf / surfaceArea) : 0.0f;
		}

		/// <summary>Recursively get children (breadth first) to get in total inN children (or less if there are no more)</summary>
		// Array<const Node *> is a list of node indices into inNodes
		public readonly void GetNChildren(List<Node> nodes, uint n, ref List<uint> children)
		{
			JPH.Assert(children.Count == 0);

			// Check if there is anything to expand
			if (!HasChildren())
				return;

			// Start with the children of this node
			children.Add(mChild[0]);
			children.Add(mChild[1]);

			size_t next = 0;
			bool allTriangles = true;
			while (children.Count < n)
			{
				// If we have looped over all nodes, start over with the first node again
				if (next >= (size_t)children.Count)
				{
					// If there only triangle nodes left, we have to terminate
					if (allTriangles)
						return;
					next = 0;
					allTriangles = true;
				}

				// Try to expand this node into its two children
				ref readonly Node toExpand = ref CollectionsMarshal.AsSpan(nodes)[(int)children[(int)next]];
				if (toExpand.HasChildren())
				{
					children.RemoveAt((int)next);
					children.Add(toExpand.mChild[0]);
					children.Add(toExpand.mChild[1]);
					allTriangles = false;
				}
				else
				{
					++next;
				}
			}
		}

		/// <summary>Bounding box</summary>
		public AABox mBounds = new();

		/// <summary>Triangles (if no child nodes)</summary>
		public uint mTrianglesBegin; // Index into mTriangles
		public uint mNumTriangles;

		/// <summary>Child node indices (if no triangles)</summary>
		[System.Runtime.CompilerServices.InlineArray(2)] public struct mChild_Array { private uint _element0; }
		public mChild_Array mChild;

		public Node()
		{
			mBounds = new AABox();
			mNumTriangles = 0;
			mChild[0] = cInvalidNodeIndex;
			mChild[1] = cInvalidNodeIndex;
		}

		/// <summary>Recursive helper function to calculate cost of the tree</summary>
		internal readonly float CalculateSAHCostInternal(List<Node> nodes, float costTraversalDivSurfaceArea, float costLeafDivSurfaceArea)
		{
			if (HasChildren())
				return costTraversalDivSurfaceArea * mBounds.GetSurfaceArea()
					+ nodes[(int)mChild[0]].CalculateSAHCostInternal(nodes, costTraversalDivSurfaceArea, costLeafDivSurfaceArea)
					+ nodes[(int)mChild[1]].CalculateSAHCostInternal(nodes, costTraversalDivSurfaceArea, costLeafDivSurfaceArea);
			else
				return costLeafDivSurfaceArea * mBounds.GetSurfaceArea() * GetTriangleCount();
		}

		/// <summary>Recursive helper function to calculate min and max triangles per node</summary>
		internal readonly void GetTriangleCountPerNodeInternal(List<Node> nodes, ref float average, ref uint averageDivisor, ref uint min, ref uint max)
		{
			if (HasChildren())
			{
				nodes[(int)mChild[0]].GetTriangleCountPerNodeInternal(nodes, ref average, ref averageDivisor, ref min, ref max);
				nodes[(int)mChild[1]].GetTriangleCountPerNodeInternal(nodes, ref average, ref averageDivisor, ref min, ref max);
			}
			else
			{
				average += GetTriangleCount();
				averageDivisor++;
				min = (GetTriangleCount() < min ? GetTriangleCount() : min);
				max = (max < GetTriangleCount() ? GetTriangleCount() : max);
			}
		}
	}

	/// <summary>Constructor</summary>
	public AABBTreeBuilder(TriangleSplitter splitter, uint maxTrianglesPerLeaf = 16)
	{
		_triangleSplitter = splitter;
		_maxTrianglesPerLeaf = maxTrianglesPerLeaf;
	}

	/// <summary>Memberwise copy constructor</summary>
	public AABBTreeBuilder(AABBTreeBuilder rhs)
	{
		_triangleSplitter = rhs._triangleSplitter;
		_maxTrianglesPerLeaf = rhs._maxTrianglesPerLeaf;
		_nodes = new List<Node>(rhs._nodes);
		_triangles = new List<IndexedTriangle>(rhs._triangles);
	}

	/// <summary>Recursively build tree, returns the root node of the tree</summary>
	// The Node * result is the index of the root node in GetNodes()
	public uint Build(ref AABBTreeBuilderStats stats)
	{
		TriangleSplitter.Range initial = _triangleSplitter.GetInitialRange();

		// Worst case for number of nodes: 1 leaf node per triangle. At each level above, the number of nodes is half that of the level below.
		// This means that at most we'll be allocating 2x the number of triangles in nodes.
		_nodes.EnsureCapacity((int)(2 * initial.Count()));
		_triangles.EnsureCapacity((int)initial.Count());

		// Build the tree
		uint rootIndex = BuildInternal(initial);
		ref readonly Node root = ref CollectionsMarshal.AsSpan(_nodes)[(int)rootIndex];

		// Collect stats
		float avgTrianglesPerLeaf;
		uint minTrianglesPerLeaf, maxTrianglesPerLeaf;
		root.GetTriangleCountPerNode(_nodes, out avgTrianglesPerLeaf, out minTrianglesPerLeaf, out maxTrianglesPerLeaf);

		_triangleSplitter.GetStats(ref stats.mSplitterStats);

		stats.mSAHCost = root.CalculateSAHCost(_nodes, 1.0f, 1.0f);
		stats.mMinDepth = (int)root.GetMinDepth(_nodes);
		stats.mMaxDepth = (int)root.GetMaxDepth(_nodes);
		stats.mNodeCount = (int)root.GetNodeCount(_nodes);
		stats.mLeafNodeCount = (int)root.GetLeafNodeCount(_nodes);
		stats.mMaxTrianglesPerLeaf = (int)_maxTrianglesPerLeaf;
		stats.mTreeMinTrianglesPerLeaf = (int)minTrianglesPerLeaf;
		stats.mTreeMaxTrianglesPerLeaf = (int)maxTrianglesPerLeaf;
		stats.mTreeAvgTrianglesPerLeaf = avgTrianglesPerLeaf;

		return rootIndex;
	}

	/// <summary>Get all nodes</summary>
	public List<Node> GetNodes() => _nodes;

	/// <summary>Get all triangles</summary>
	public List<IndexedTriangle> GetTriangles() => _triangles;

	private uint BuildInternal(in TriangleSplitter.Range triangles)
	{
		// Check if there are too many triangles left
		if (triangles.Count() > _maxTrianglesPerLeaf)
		{
			// Split triangles in two batches
			TriangleSplitter.Range left, right;
			if (!_triangleSplitter.Split(triangles, out left, out right))
			{
				// When the trace below triggers:
				//
				// This code builds a tree structure to accelerate collision detection.
				// At top level it will start with all triangles in a mesh and then divides the triangles into two batches.
				// This process repeats until until the batch size is smaller than mMaxTrianglePerLeaf.
				//
				// It uses a TriangleSplitter to find a good split. When this warning triggers, the splitter was not able
				// to create a reasonable split for the triangles. This usually happens when the triangles in a batch are
				// intersecting. They could also be overlapping when projected on the 3 coordinate axis.
				//
				// To solve this issue, you could try to pass your mesh through a mesh cleaning / optimization algorithm.
				// You could also inspect the triangles that cause this issue and see if that part of the mesh can be fixed manually.
				//
				// When you do not fix this warning, the tree will be less efficient for collision detection, but it will still work.
#if DEBUG
				Trace($"AABBTreeBuilder: Doing random split for {(int)triangles.Count()} triangles (max per node: {_maxTrianglesPerLeaf})!");
#endif
				int half = (int)(triangles.Count() / 2);
				JPH.Assert(half > 0);
				left = new TriangleSplitter.Range(triangles.mBegin, triangles.mBegin + (uint)half);
				right = new TriangleSplitter.Range(triangles.mBegin + (uint)half, triangles.mEnd);
			}

			// Recursively build
			uint nodeIndex = (uint)_nodes.Count;
			_nodes.Add(new Node());
			uint leftIndex = BuildInternal(left);
			uint rightIndex = BuildInternal(right);
			ref Node node = ref CollectionsMarshal.AsSpan(_nodes)[(int)nodeIndex];
			node.mChild[0] = leftIndex;
			node.mChild[1] = rightIndex;
			node.mBounds = _nodes[(int)node.mChild[0]].mBounds;
			node.mBounds.Encapsulate(_nodes[(int)node.mChild[1]].mBounds);
			return nodeIndex;
		}

		// Create leaf node
		uint leafNodeIndex = (uint)_nodes.Count;
		_nodes.Add(new Node());
		ref Node leaf = ref CollectionsMarshal.AsSpan(_nodes)[^1];
		leaf.mTrianglesBegin = (uint)_triangles.Count;
		leaf.mNumTriangles = triangles.mEnd - triangles.mBegin;
		VertexList v = _triangleSplitter.GetVertices();
		for (uint i = triangles.mBegin; i < triangles.mEnd; ++i)
		{
			IndexedTriangle t = _triangleSplitter.GetTriangle(i);
			_triangles.Add(t);
			leaf.mBounds.Encapsulate(v, t);
		}

		return leafNodeIndex;
	}

	private readonly TriangleSplitter _triangleSplitter;
	private readonly uint _maxTrianglesPerLeaf;
	private readonly List<Node> _nodes = new();
	private readonly List<IndexedTriangle> _triangles = new();
}
