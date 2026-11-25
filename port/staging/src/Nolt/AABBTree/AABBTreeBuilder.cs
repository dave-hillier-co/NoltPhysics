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
		public readonly uint GetTriangleCount() { return mNumTriangles; }

		/// <summary>Check if this node has any children</summary>
		public readonly bool HasChildren() { return mChild[0] != cInvalidNodeIndex || mChild[1] != cInvalidNodeIndex; }

		/// <summary>Get child node</summary>
		// PORT-TODO(type): const Node * is nullptr when there is no child; a struct pointer has no null form, so the result is unresolved
		public readonly Node GetChild(uint inIdx, List<Node> inNodes)
		{
			// return mChild[inIdx] != cInvalidNodeIndex? &inNodes[mChild[inIdx]] : nullptr;
			throw new NotSupportedException();
		}

		/// <summary>Min depth of tree</summary>
		public readonly uint GetMinDepth(List<Node> inNodes)
		{
			if (HasChildren())
			{
				uint left = inNodes[(int)mChild[0]].GetMinDepth(inNodes);
				uint right = inNodes[(int)mChild[1]].GetMinDepth(inNodes);
				return (right < left ? right : left) + 1;
			}
			else
				return 1;
		}

		/// <summary>Max depth of tree</summary>
		public readonly uint GetMaxDepth(List<Node> inNodes)
		{
			if (HasChildren())
			{
				uint left = inNodes[(int)mChild[0]].GetMaxDepth(inNodes);
				uint right = inNodes[(int)mChild[1]].GetMaxDepth(inNodes);
				return (left < right ? right : left) + 1;
			}
			else
				return 1;
		}

		/// <summary>Number of nodes in tree</summary>
		public readonly uint GetNodeCount(List<Node> inNodes)
		{
			if (HasChildren())
				return inNodes[(int)mChild[0]].GetNodeCount(inNodes) + inNodes[(int)mChild[1]].GetNodeCount(inNodes) + 1;
			else
				return 1;
		}

		/// <summary>Number of leaf nodes in tree</summary>
		public readonly uint GetLeafNodeCount(List<Node> inNodes)
		{
			if (HasChildren())
				return inNodes[(int)mChild[0]].GetLeafNodeCount(inNodes) + inNodes[(int)mChild[1]].GetLeafNodeCount(inNodes);
			else
				return 1;
		}

		/// <summary>Get triangle count in tree</summary>
		public readonly uint GetTriangleCountInTree(List<Node> inNodes)
		{
			if (HasChildren())
				return inNodes[(int)mChild[0]].GetTriangleCountInTree(inNodes) + inNodes[(int)mChild[1]].GetTriangleCountInTree(inNodes);
			else
				return GetTriangleCount();
		}

		/// <summary>Calculate min and max triangles per node</summary>
		public readonly void GetTriangleCountPerNode(List<Node> inNodes, out float outAverage, out uint outMin, out uint outMax)
		{
			outMin = INT_MAX;
			outMax = 0;
			outAverage = 0;
			uint avg_divisor = 0;
			GetTriangleCountPerNodeInternal(inNodes, ref outAverage, ref avg_divisor, ref outMin, ref outMax);
			if (avg_divisor > 0)
				outAverage /= avg_divisor;
		}

		/// <summary>Calculate the total cost of the tree using the surface area heuristic</summary>
		public readonly float CalculateSAHCost(List<Node> inNodes, float inCostTraversal, float inCostLeaf)
		{
			float surface_area = mBounds.GetSurfaceArea();
			return surface_area > 0.0f ? CalculateSAHCostInternal(inNodes, inCostTraversal / surface_area, inCostLeaf / surface_area) : 0.0f;
		}

		/// <summary>Recursively get children (breadth first) to get in total inN children (or less if there are no more)</summary>
		// PORT-TODO(type): Array<const Node *> holds pointers into inNodes; C# has no pointer-to-struct element form, so the element type is unresolved and the copies below are placeholders for pointers
		public readonly void GetNChildren(List<Node> inNodes, uint inN, ref List<Node> outChildren)
		{
			JPH.Assert(outChildren.Count == 0);

			// Check if there is anything to expand
			if (!HasChildren())
				return;

			// Start with the children of this node
			outChildren.Add(inNodes[(int)mChild[0]]);
			outChildren.Add(inNodes[(int)mChild[1]]);

			size_t next = 0;
			bool all_triangles = true;
			while (outChildren.Count < inN)
			{
				// If we have looped over all nodes, start over with the first node again
				if (next >= (size_t)outChildren.Count)
				{
					// If there only triangle nodes left, we have to terminate
					if (all_triangles)
						return;
					next = 0;
					all_triangles = true;
				}

				// Try to expand this node into its two children
				Node to_expand = outChildren[(int)next];
				if (to_expand.HasChildren())
				{
					outChildren.RemoveAt((int)next);
					outChildren.Add(inNodes[(int)to_expand.mChild[0]]);
					outChildren.Add(inNodes[(int)to_expand.mChild[1]]);
					all_triangles = false;
				}
				else
				{
					++next;
				}
			}
		}

		/// <summary>Bounding box</summary>
		public AABox mBounds;

		/// <summary>Triangles (if no child nodes)</summary>
		public uint mTrianglesBegin; // Index into mTriangles
		public uint mNumTriangles;

		/// <summary>Child node indices (if no triangles)</summary>
		[System.Runtime.CompilerServices.InlineArray(2)] public struct mChild_Array { private uint mElement0; }
		public mChild_Array mChild;

		public Node()
		{
			mNumTriangles = 0;
			mChild[0] = cInvalidNodeIndex;
			mChild[1] = cInvalidNodeIndex;
		}

		/// <summary>Recursive helper function to calculate cost of the tree</summary>
		internal readonly float CalculateSAHCostInternal(List<Node> inNodes, float inCostTraversalDivSurfaceArea, float inCostLeafDivSurfaceArea)
		{
			if (HasChildren())
				return inCostTraversalDivSurfaceArea * mBounds.GetSurfaceArea()
					+ inNodes[(int)mChild[0]].CalculateSAHCostInternal(inNodes, inCostTraversalDivSurfaceArea, inCostLeafDivSurfaceArea)
					+ inNodes[(int)mChild[1]].CalculateSAHCostInternal(inNodes, inCostTraversalDivSurfaceArea, inCostLeafDivSurfaceArea);
			else
				return inCostLeafDivSurfaceArea * mBounds.GetSurfaceArea() * GetTriangleCount();
		}

		/// <summary>Recursive helper function to calculate min and max triangles per node</summary>
		internal readonly void GetTriangleCountPerNodeInternal(List<Node> inNodes, ref float outAverage, ref uint outAverageDivisor, ref uint outMin, ref uint outMax)
		{
			if (HasChildren())
			{
				inNodes[(int)mChild[0]].GetTriangleCountPerNodeInternal(inNodes, ref outAverage, ref outAverageDivisor, ref outMin, ref outMax);
				inNodes[(int)mChild[1]].GetTriangleCountPerNodeInternal(inNodes, ref outAverage, ref outAverageDivisor, ref outMin, ref outMax);
			}
			else
			{
				outAverage += GetTriangleCount();
				outAverageDivisor++;
				outMin = (GetTriangleCount() < outMin ? GetTriangleCount() : outMin);
				outMax = (outMax < GetTriangleCount() ? GetTriangleCount() : outMax);
			}
		}
	}

	/// <summary>Constructor</summary>
	public AABBTreeBuilder(TriangleSplitter inSplitter, uint inMaxTrianglesPerLeaf = 16)
	{
		mTriangleSplitter = inSplitter;
		mMaxTrianglesPerLeaf = inMaxTrianglesPerLeaf;
	}

	/// <summary>Memberwise copy constructor</summary>
	public AABBTreeBuilder(AABBTreeBuilder inRHS)
	{
		mTriangleSplitter = inRHS.mTriangleSplitter;
		mMaxTrianglesPerLeaf = inRHS.mMaxTrianglesPerLeaf;
		mNodes = new List<Node>(inRHS.mNodes);
		mTriangles = new List<IndexedTriangle>(inRHS.mTriangles);
	}

	/// <summary>Recursively build tree, returns the root node of the tree</summary>
	// PORT-TODO(type): returns a pointer to an element of mNodes; a span over a List cannot escape the method, so the element reference is unresolved
	public ref Node Build(ref AABBTreeBuilderStats outStats)
	{
		TriangleSplitter.Range initial = mTriangleSplitter.GetInitialRange();

		// Worst case for number of nodes: 1 leaf node per triangle. At each level above, the number of nodes is half that of the level below.
		// This means that at most we'll be allocating 2x the number of triangles in nodes.
		mNodes.EnsureCapacity((int)(2 * initial.Count()));
		mTriangles.EnsureCapacity((int)initial.Count());

		// Build the tree
		ref Node root = ref CollectionsMarshal.AsSpan(mNodes)[(int)BuildInternal(initial)];

		// Collect stats
		float avg_triangles_per_leaf;
		uint min_triangles_per_leaf, max_triangles_per_leaf;
		root.GetTriangleCountPerNode(mNodes, out avg_triangles_per_leaf, out min_triangles_per_leaf, out max_triangles_per_leaf);

		mTriangleSplitter.GetStats(outStats.mSplitterStats);

		outStats.mSAHCost = root.CalculateSAHCost(mNodes, 1.0f, 1.0f);
		outStats.mMinDepth = (int)root.GetMinDepth(mNodes);
		outStats.mMaxDepth = (int)root.GetMaxDepth(mNodes);
		outStats.mNodeCount = (int)root.GetNodeCount(mNodes);
		outStats.mLeafNodeCount = (int)root.GetLeafNodeCount(mNodes);
		outStats.mMaxTrianglesPerLeaf = (int)mMaxTrianglesPerLeaf;
		outStats.mTreeMinTrianglesPerLeaf = (int)min_triangles_per_leaf;
		outStats.mTreeMaxTrianglesPerLeaf = (int)max_triangles_per_leaf;
		outStats.mTreeAvgTrianglesPerLeaf = avg_triangles_per_leaf;

		return ref root;
	}

	/// <summary>Get all nodes</summary>
	public List<Node> GetNodes() { return mNodes; }

	/// <summary>Get all triangles</summary>
	public List<IndexedTriangle> GetTriangles() { return mTriangles; }

	private uint BuildInternal(in TriangleSplitter.Range inTriangles)
	{
		// Check if there are too many triangles left
		if (inTriangles.Count() > mMaxTrianglesPerLeaf)
		{
			// Split triangles in two batches
			TriangleSplitter.Range left, right;
			if (!mTriangleSplitter.Split(inTriangles, left, right))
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
				Trace("AABBTreeBuilder: Doing random split for %d triangles (max per node: %u)!", (int)inTriangles.Count(), mMaxTrianglesPerLeaf);
#endif
				int half = (int)(inTriangles.Count() / 2);
				JPH.Assert(half > 0);
				left = new TriangleSplitter.Range(inTriangles.mBegin, inTriangles.mBegin + (uint)half);
				right = new TriangleSplitter.Range(inTriangles.mBegin + (uint)half, inTriangles.mEnd);
			}

			// Recursively build
			uint node_index = (uint)mNodes.Count;
			mNodes.Add(new Node());
			uint left_index = BuildInternal(left);
			uint right_index = BuildInternal(right);
			ref Node node = ref CollectionsMarshal.AsSpan(mNodes)[(int)node_index];
			node.mChild[0] = left_index;
			node.mChild[1] = right_index;
			node.mBounds = mNodes[(int)node.mChild[0]].mBounds;
			node.mBounds.Encapsulate(mNodes[(int)node.mChild[1]].mBounds);
			return node_index;
		}

		// Create leaf node
		uint leaf_node_index = (uint)mNodes.Count;
		mNodes.Add(new Node());
		ref Node leaf = ref CollectionsMarshal.AsSpan(mNodes)[^1];
		leaf.mTrianglesBegin = (uint)mTriangles.Count;
		leaf.mNumTriangles = inTriangles.mEnd - inTriangles.mBegin;
		VertexList v = mTriangleSplitter.GetVertices();
		for (uint i = inTriangles.mBegin; i < inTriangles.mEnd; ++i)
		{
			IndexedTriangle t = mTriangleSplitter.GetTriangle(i);
			mTriangles.Add(t);
			leaf.mBounds.Encapsulate(v, t);
		}

		return leaf_node_index;
	}

	private TriangleSplitter mTriangleSplitter;
	private readonly uint mMaxTrianglesPerLeaf;
	private List<Node> mNodes = new List<Node>();
	private List<IndexedTriangle> mTriangles = new List<IndexedTriangle>();
}
