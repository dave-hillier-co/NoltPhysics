// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Conversion algorithm that converts an AABB tree to an optimized binary buffer
/// </summary>
public struct AABBTreeToBuffer
{
	/// <summary>
	/// Default constructor, creates the tree buffer as the C++ member default-constructs it
	/// </summary>
	public AABBTreeToBuffer()
	{
	}

	// Header for the tree
	// using NodeHeader = typename NodeCodec::Header;

	/// <summary>
	/// Size in bytes of the header of the tree
	/// </summary>
	public static readonly int HeaderSize = NodeCodecQuadTreeHalfFloat.HeaderSize;

	/// <summary>
	/// Maximum number of children per node in the tree
	/// </summary>
	public static readonly int NumChildrenPerNode = NodeCodecQuadTreeHalfFloat.NumChildrenPerNode;

	// Header for the triangles
	// using TriangleHeader = typename TriangleCodec::TriangleHeader;

	/// <summary>
	/// Size in bytes of the header for the triangles
	/// </summary>
	public static readonly int TriangleHeaderSize = TriangleCodecIndexed8BitPackSOA4Flags.TriangleHeaderSize;

	// Node pointers of the source are indices into inNodes, the owning list (see Convert)
	// Child arrays are managed arrays: NumChildrenPerNode is not a C# constant in this generic struct, so InlineArray cannot take it
	private struct Convert_NodeData
	{
		public uint mNode;							// Index into inNodes of the node that this entry belongs to
		public Vec3 mNodeBoundsMin;								// Quantized node bounds
		public Vec3 mNodeBoundsMax;
		public size_t mNodeStart = unchecked((size_t)(-1));					// Start of node in mTree
		public size_t mTriangleStart = unchecked((size_t)(-1));				// Start of the triangle data in mTree
		public size_t[] mChildNodeStart;		// Start of the children of the node in mTree
		public size_t[] mChildTrianglesStart;	// Start of the triangle data in mTree
		public int mParentIndex = -1;						// Index in node_list of the parent that stores mNodeStart (to patch mChildNodeStart of my parent), -1 for the root
		public int mParentSlot;								// Child slot in the parent that stores mNodeStart and mTriangleStart
		public uint mNumChildren = 0;							// Number of children

		public Convert_NodeData()
		{
			mChildNodeStart = new size_t[NumChildrenPerNode];
			mChildTrianglesStart = new size_t[NumChildrenPerNode];
		}
	}

	/// <summary>
	/// Convert AABB tree. Returns false if failed.
	/// </summary>
	public bool Convert(List<IndexedTriangle> triangles, List<AABBTreeBuilder.Node> nodes, VertexList vertices, uint inRoot, bool storeUserData, out string error)
	{
		error = default;

		NodeCodecQuadTreeHalfFloat.EncodingContext nodeCtx = new();
		TriangleCodecIndexed8BitPackSOA4Flags.EncodingContext triCtx = new(vertices);

		// Child nodes out of loop so we don't constantly realloc it
		List<uint> childNodes = new();
		childNodes.EnsureCapacity(NumChildrenPerNode);

		// First calculate how big the tree is going to be.
		// Since the tree can be huge for very large meshes, we don't want
		// to reallocate the buffer as it may cause out of memory situations.
		// This loop mimics the construction loop below.
		uint64 totalSize = (uint64)(HeaderSize + TriangleHeaderSize);
		size_t nodeCount = 1; // Start with root node
		size_t toProcessMaxSize = 1; // Track size of queues so we can do a single reserve below
		size_t toProcessTrianglesMaxSize = 0;
		{	// A scope to free the memory associated with to_estimate and to_estimate_triangles
			List<uint> toEstimate = new();
			List<uint> toEstimateTriangles = new();
			toEstimate.Add(inRoot);
			for (;;)
			{
				while (toEstimate.Count != 0)
				{
					// Get the next node to process
					uint nodeIndex = toEstimate[^1];
					toEstimate.RemoveAt(toEstimate.Count - 1);
					ref readonly AABBTreeBuilder.Node node = ref CollectionsMarshal.AsSpan(nodes)[(int)nodeIndex];

					// Update total size
					nodeCtx.PrepareNodeAllocate(node, ref totalSize);

					if (node.HasChildren())
					{
						// Collect the first NumChildrenPerNode sub-nodes in the tree
						childNodes.Clear(); // Won't free the memory
						node.GetNChildren(nodes, (uint)NumChildrenPerNode, ref childNodes);

						// Increment the number of nodes we're going to store
						nodeCount += (size_t)childNodes.Count;

						// Insert in reverse order so we estimate left child first when taking nodes from the back
						for (int idx = (int)childNodes.Count - 1; idx >= 0; --idx)
						{
							// Store triangles in separate list so we process them last
							uint child = childNodes[idx];
							if (nodes[(int)child].HasChildren())
							{
								toEstimate.Add(child);
								toProcessMaxSize = ((size_t)toEstimate.Count < toProcessMaxSize ? toProcessMaxSize : (size_t)toEstimate.Count);
							}
							else
							{
								toEstimateTriangles.Add(child);
								toProcessTrianglesMaxSize = ((size_t)toEstimateTriangles.Count < toProcessTrianglesMaxSize ? toProcessTrianglesMaxSize : (size_t)toEstimateTriangles.Count);
							}
						}
					}
					else
					{
						// Update total size
						triCtx.PreparePack(CollectionsMarshal.AsSpan(triangles).Slice((int)node.mTrianglesBegin, (int)node.mNumTriangles), storeUserData, ref totalSize);
					}
				}

				// If we've got triangles to estimate, loop again with just the triangles
				if (toEstimateTriangles.Count == 0)
					break;
				else
					(toEstimate, toEstimateTriangles) = (toEstimateTriangles, toEstimate);
			}
		}

		// Finalize the prepare stage for the triangle context
		triCtx.FinalizePreparePack(ref totalSize);

		// Reserve the buffer
		if ((size_t)totalSize != totalSize)
		{
			error = "AABBTreeToBuffer: Out of memory!";
			return false;
		}
		mTree.EnsureCapacity((int)totalSize);

		// Add headers
		ref NodeCodecQuadTreeHalfFloat.Header header = ref (HeaderSize > 0 ? ref mTree.Allocate<NodeCodecQuadTreeHalfFloat.Header>() : ref Unsafe.NullRef<NodeCodecQuadTreeHalfFloat.Header>());
		ref TriangleCodecIndexed8BitPackSOA4Flags.TriangleHeader triangleHeader = ref (TriangleHeaderSize > 0 ? ref mTree.Allocate<TriangleCodecIndexed8BitPackSOA4Flags.TriangleHeader>() : ref Unsafe.NullRef<TriangleCodecIndexed8BitPackSOA4Flags.TriangleHeader>());

		List<int> toProcess = new();
		toProcess.EnsureCapacity((int)toProcessMaxSize);
		List<int> toProcessTriangles = new();
		toProcessTriangles.EnsureCapacity((int)toProcessTrianglesMaxSize);
		// List<T>.EnsureCapacity may round up, so record the capacities actually obtained by the reserve
		size_t toProcessReserved = (size_t)toProcess.Capacity;
		size_t toProcessTrianglesReserved = (size_t)toProcessTriangles.Capacity;
		List<Convert_NodeData> nodeList = new();
		nodeList.EnsureCapacity((int)nodeCount); // Needed to ensure that array is not reallocated, so we can keep pointers in the array

		Convert_NodeData root = new();
		root.mNode = inRoot;
		root.mNodeBoundsMin = nodes[(int)inRoot].mBounds.mMin;
		root.mNodeBoundsMax = nodes[(int)inRoot].mBounds.mMax;
		nodeList.Add(root);
		toProcess.Add(nodeList.Count - 1);

		// Child bounds are declared out of the loop below so the stack does not grow on every iteration
		Span<Vec3> childBoundsMin = stackalloc Vec3[NumChildrenPerNode];
		Span<Vec3> childBoundsMax = stackalloc Vec3[NumChildrenPerNode];

		for (;;)
		{
			while (toProcess.Count != 0)
			{
				// Get the next node to process
				int nodeDataIndex = toProcess[^1];
				toProcess.RemoveAt(toProcess.Count - 1);
				ref Convert_NodeData nodeData = ref CollectionsMarshal.AsSpan(nodeList)[nodeDataIndex];

				// Due to quantization box could have become bigger, not smaller
				JPH.Assert(new AABox(nodeData.mNodeBoundsMin, nodeData.mNodeBoundsMax).Contains(nodes[(int)nodeData.mNode].mBounds), "AABBTreeToBuffer: Bounding box became smaller!");

				// Collect the first NumChildrenPerNode sub-nodes in the tree
				childNodes.Clear(); // Won't free the memory
				nodes[(int)nodeData.mNode].GetNChildren(nodes, (uint)NumChildrenPerNode, ref childNodes);
				nodeData.mNumChildren = (uint)childNodes.Count;

				// Fill in default child bounds
				for (size_t i = 0; i < (size_t)NumChildrenPerNode; ++i)
					if (i < (size_t)childNodes.Count)
					{
						childBoundsMin[(int)i] = nodes[(int)childNodes[(int)i]].mBounds.mMin;
						childBoundsMax[(int)i] = nodes[(int)childNodes[(int)i]].mBounds.mMax;
					}
					else
					{
						childBoundsMin[(int)i] = Vec3.sZero();
						childBoundsMax[(int)i] = Vec3.sZero();
					}

				// Start a new node
				nodeData.mNodeStart = nodeCtx.NodeAllocate(nodes, nodes[(int)nodeData.mNode], nodeData.mNodeBoundsMin, nodeData.mNodeBoundsMax, ref childNodes, childBoundsMin, childBoundsMax, ref mTree, out error);
				if (nodeData.mNodeStart == unchecked((size_t)(-1)))
					return false;

				if (nodes[(int)nodeData.mNode].HasChildren())
				{
					// Insert in reverse order so we process left child first when taking nodes from the back
					for (int idx = (int)childNodes.Count - 1; idx >= 0; --idx)
					{
						uint childNode = childNodes[idx];

						// Due to quantization box could have become bigger, not smaller
						JPH.Assert(new AABox(childBoundsMin[idx], childBoundsMax[idx]).Contains(nodes[(int)childNode].mBounds), "AABBTreeToBuffer: Bounding box became smaller!");

						// Add child to list of nodes to be processed
						Convert_NodeData child = new();
						child.mNode = childNode;
						child.mNodeBoundsMin = childBoundsMin[idx];
						child.mNodeBoundsMax = childBoundsMax[idx];
						child.mParentIndex = nodeDataIndex;
						child.mParentSlot = idx;
						nodeList.Add(child);

						// Store triangles in separate list so we process them last
						if (nodes[(int)childNode].HasChildren())
							toProcess.Add(nodeList.Count - 1);
						else
							toProcessTriangles.Add(nodeList.Count - 1);
					}
				}
				else
				{
					// Add triangles
					nodeData.mTriangleStart = triCtx.Pack(CollectionsMarshal.AsSpan(triangles).Slice((int)nodes[(int)nodeData.mNode].mTrianglesBegin, (int)nodes[(int)nodeData.mNode].mNumTriangles), storeUserData, ref mTree, out error);
					if (nodeData.mTriangleStart == unchecked((size_t)(-1)))
						return false;
				}

				// Patch offset into parent
				if (nodeData.mParentIndex >= 0)
				{
					ref Convert_NodeData parent = ref CollectionsMarshal.AsSpan(nodeList)[nodeData.mParentIndex];
					parent.mChildNodeStart[nodeData.mParentSlot] = nodeData.mNodeStart;
					parent.mChildTrianglesStart[nodeData.mParentSlot] = nodeData.mTriangleStart;
				}
			}

			// If we've got triangles to process, loop again with just the triangles
			if (toProcessTriangles.Count == 0)
				break;
			else
				(toProcess, toProcessTriangles) = (toProcessTriangles, toProcess);
		}

		// Assert that our reservation was correct (we don't know if we swapped the arrays or not)
		JPH.Assert(toProcessReserved == (size_t)toProcess.Capacity || toProcessTrianglesReserved == (size_t)toProcess.Capacity);
		JPH.Assert(toProcessReserved == (size_t)toProcessTriangles.Capacity || toProcessTrianglesReserved == (size_t)toProcessTriangles.Capacity);

		// Finalize all nodes
		foreach (ref Convert_NodeData n in CollectionsMarshal.AsSpan(nodeList))
			if (!nodeCtx.NodeFinalize(nodes[(int)n.mNode], n.mNodeStart, n.mNumChildren, n.mChildNodeStart, n.mChildTrianglesStart, ref mTree, out error))
				return false;

		// Finalize the triangles
		triCtx.Finalize(vertices, ref triangleHeader, ref mTree);

		// Validate that our reservations were correct
		if (nodeCount != (size_t)nodeList.Count)
		{
			error = "Internal Error: Node memory estimate was incorrect, memory corruption!";
			return false;
		}
		if (totalSize != (uint64)mTree.Count)
		{
			error = "Internal Error: Tree memory estimate was incorrect, memory corruption!";
			return false;
		}

		// Finalize the nodes
		return nodeCtx.Finalize(ref header, nodes[(int)inRoot], nodeList[0].mNodeStart, nodeList[0].mTriangleStart, out error);
	}

	/// <summary>
	/// Get resulting data
	/// </summary>
	public readonly ByteBuffer GetBuffer() => mTree;

	// inline ByteBuffer &				GetBuffer()
	// {
	// 	return mTree;
	// }

	/// <summary>
	/// Get header for tree
	/// </summary>
	public readonly ref readonly NodeCodecQuadTreeHalfFloat.Header GetNodeHeader() => ref mTree.Get<NodeCodecQuadTreeHalfFloat.Header>(0);

	/// <summary>
	/// Get header for triangles
	/// </summary>
	public readonly ref readonly TriangleCodecIndexed8BitPackSOA4Flags.TriangleHeader GetTriangleHeader() => ref mTree.Get<TriangleCodecIndexed8BitPackSOA4Flags.TriangleHeader>((size_t)HeaderSize);

	/// <summary>
	/// Get root of resulting tree
	/// </summary>
	public readonly ReadOnlySpan<byte> GetRoot() => mTree.Get((size_t)(HeaderSize + TriangleHeaderSize));

	/// <summary>
	/// Resulting tree structure
	/// </summary>
	private ByteBuffer mTree = new();
}
