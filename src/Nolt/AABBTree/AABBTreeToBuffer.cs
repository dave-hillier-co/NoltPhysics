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
		public uint Node;							// Index into inNodes of the node that this entry belongs to
		public Vec3 NodeBoundsMin;								// Quantized node bounds
		public Vec3 NodeBoundsMax;
		public nuint NodeStart = unchecked((nuint)(-1));					// Start of node in mTree
		public nuint TriangleStart = unchecked((nuint)(-1));				// Start of the triangle data in mTree
		public nuint[] ChildNodeStart;		// Start of the children of the node in mTree
		public nuint[] ChildTrianglesStart;	// Start of the triangle data in mTree
		public int ParentIndex = -1;						// Index in node_list of the parent that stores mNodeStart (to patch mChildNodeStart of my parent), -1 for the root
		public int ParentSlot;								// Child slot in the parent that stores mNodeStart and mTriangleStart
		public uint NumChildren = 0;							// Number of children

		public Convert_NodeData()
		{
			ChildNodeStart = new nuint[NumChildrenPerNode];
			ChildTrianglesStart = new nuint[NumChildrenPerNode];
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
		ulong totalSize = (ulong)(HeaderSize + TriangleHeaderSize);
		nuint nodeCount = 1; // Start with root node
		nuint toProcessMaxSize = 1; // Track size of queues so we can do a single reserve below
		nuint toProcessTrianglesMaxSize = 0;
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
						nodeCount += (nuint)childNodes.Count;

						// Insert in reverse order so we estimate left child first when taking nodes from the back
						for (int idx = (int)childNodes.Count - 1; idx >= 0; --idx)
						{
							// Store triangles in separate list so we process them last
							uint child = childNodes[idx];
							if (nodes[(int)child].HasChildren())
							{
								toEstimate.Add(child);
								toProcessMaxSize = ((nuint)toEstimate.Count < toProcessMaxSize ? toProcessMaxSize : (nuint)toEstimate.Count);
							}
							else
							{
								toEstimateTriangles.Add(child);
								toProcessTrianglesMaxSize = ((nuint)toEstimateTriangles.Count < toProcessTrianglesMaxSize ? toProcessTrianglesMaxSize : (nuint)toEstimateTriangles.Count);
							}
						}
					}
					else
					{
						// Update total size
						triCtx.PreparePack(CollectionsMarshal.AsSpan(triangles).Slice((int)node.TrianglesBegin, (int)node.NumTriangles), storeUserData, ref totalSize);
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
		if ((nuint)totalSize != totalSize)
		{
			error = "AABBTreeToBuffer: Out of memory!";
			return false;
		}
		_tree.EnsureCapacity((int)totalSize);

		// Add headers
		ref NodeCodecQuadTreeHalfFloat.Header header = ref (HeaderSize > 0 ? ref _tree.Allocate<NodeCodecQuadTreeHalfFloat.Header>() : ref Unsafe.NullRef<NodeCodecQuadTreeHalfFloat.Header>());
		ref TriangleCodecIndexed8BitPackSOA4Flags.TriangleHeader triangleHeader = ref (TriangleHeaderSize > 0 ? ref _tree.Allocate<TriangleCodecIndexed8BitPackSOA4Flags.TriangleHeader>() : ref Unsafe.NullRef<TriangleCodecIndexed8BitPackSOA4Flags.TriangleHeader>());

		List<int> toProcess = new();
		toProcess.EnsureCapacity((int)toProcessMaxSize);
		List<int> toProcessTriangles = new();
		toProcessTriangles.EnsureCapacity((int)toProcessTrianglesMaxSize);
		// List<T>.EnsureCapacity may round up, so record the capacities actually obtained by the reserve
		nuint toProcessReserved = (nuint)toProcess.Capacity;
		nuint toProcessTrianglesReserved = (nuint)toProcessTriangles.Capacity;
		List<Convert_NodeData> nodeList = new();
		nodeList.EnsureCapacity((int)nodeCount); // Needed to ensure that array is not reallocated, so we can keep pointers in the array

		Convert_NodeData root = new();
		root.Node = inRoot;
		root.NodeBoundsMin = nodes[(int)inRoot].Bounds.Min;
		root.NodeBoundsMax = nodes[(int)inRoot].Bounds.Max;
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
				JPH.Assert(new AABox(nodeData.NodeBoundsMin, nodeData.NodeBoundsMax).Contains(nodes[(int)nodeData.Node].Bounds), "AABBTreeToBuffer: Bounding box became smaller!");

				// Collect the first NumChildrenPerNode sub-nodes in the tree
				childNodes.Clear(); // Won't free the memory
				nodes[(int)nodeData.Node].GetNChildren(nodes, (uint)NumChildrenPerNode, ref childNodes);
				nodeData.NumChildren = (uint)childNodes.Count;

				// Fill in default child bounds
				for (nuint i = 0; i < (nuint)NumChildrenPerNode; ++i)
					if (i < (nuint)childNodes.Count)
					{
						childBoundsMin[(int)i] = nodes[(int)childNodes[(int)i]].Bounds.Min;
						childBoundsMax[(int)i] = nodes[(int)childNodes[(int)i]].Bounds.Max;
					}
					else
					{
						childBoundsMin[(int)i] = Vec3.Zero();
						childBoundsMax[(int)i] = Vec3.Zero();
					}

				// Start a new node
				nodeData.NodeStart = nodeCtx.NodeAllocate(nodes, nodes[(int)nodeData.Node], nodeData.NodeBoundsMin, nodeData.NodeBoundsMax, ref childNodes, childBoundsMin, childBoundsMax, ref _tree, out error);
				if (nodeData.NodeStart == unchecked((nuint)(-1)))
					return false;

				if (nodes[(int)nodeData.Node].HasChildren())
				{
					// Insert in reverse order so we process left child first when taking nodes from the back
					for (int idx = (int)childNodes.Count - 1; idx >= 0; --idx)
					{
						uint childNode = childNodes[idx];

						// Due to quantization box could have become bigger, not smaller
						JPH.Assert(new AABox(childBoundsMin[idx], childBoundsMax[idx]).Contains(nodes[(int)childNode].Bounds), "AABBTreeToBuffer: Bounding box became smaller!");

						// Add child to list of nodes to be processed
						Convert_NodeData child = new();
						child.Node = childNode;
						child.NodeBoundsMin = childBoundsMin[idx];
						child.NodeBoundsMax = childBoundsMax[idx];
						child.ParentIndex = nodeDataIndex;
						child.ParentSlot = idx;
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
					nodeData.TriangleStart = triCtx.Pack(CollectionsMarshal.AsSpan(triangles).Slice((int)nodes[(int)nodeData.Node].TrianglesBegin, (int)nodes[(int)nodeData.Node].NumTriangles), storeUserData, ref _tree, out error);
					if (nodeData.TriangleStart == unchecked((nuint)(-1)))
						return false;
				}

				// Patch offset into parent
				if (nodeData.ParentIndex >= 0)
				{
					ref Convert_NodeData parent = ref CollectionsMarshal.AsSpan(nodeList)[nodeData.ParentIndex];
					parent.ChildNodeStart[nodeData.ParentSlot] = nodeData.NodeStart;
					parent.ChildTrianglesStart[nodeData.ParentSlot] = nodeData.TriangleStart;
				}
			}

			// If we've got triangles to process, loop again with just the triangles
			if (toProcessTriangles.Count == 0)
				break;
			else
				(toProcess, toProcessTriangles) = (toProcessTriangles, toProcess);
		}

		// Assert that our reservation was correct (we don't know if we swapped the arrays or not)
		JPH.Assert(toProcessReserved == (nuint)toProcess.Capacity || toProcessTrianglesReserved == (nuint)toProcess.Capacity);
		JPH.Assert(toProcessReserved == (nuint)toProcessTriangles.Capacity || toProcessTrianglesReserved == (nuint)toProcessTriangles.Capacity);

		// Finalize all nodes
		foreach (ref Convert_NodeData n in CollectionsMarshal.AsSpan(nodeList))
			if (!nodeCtx.NodeFinalize(nodes[(int)n.Node], n.NodeStart, n.NumChildren, n.ChildNodeStart, n.ChildTrianglesStart, ref _tree, out error))
				return false;

		// Finalize the triangles
		triCtx.Finalize(vertices, ref triangleHeader, ref _tree);

		// Validate that our reservations were correct
		if (nodeCount != (nuint)nodeList.Count)
		{
			error = "Internal Error: Node memory estimate was incorrect, memory corruption!";
			return false;
		}
		if (totalSize != (ulong)_tree.Count)
		{
			error = "Internal Error: Tree memory estimate was incorrect, memory corruption!";
			return false;
		}

		// Finalize the nodes
		return nodeCtx.Finalize(ref header, nodes[(int)inRoot], nodeList[0].NodeStart, nodeList[0].TriangleStart, out error);
	}

	/// <summary>
	/// Get resulting data
	/// </summary>
	public readonly ByteBuffer GetBuffer() => _tree;

	// inline ByteBuffer &				GetBuffer()
	// {
	// 	return mTree;
	// }

	/// <summary>
	/// Get header for tree
	/// </summary>
	public readonly ref readonly NodeCodecQuadTreeHalfFloat.Header GetNodeHeader() => ref _tree.Get<NodeCodecQuadTreeHalfFloat.Header>(0);

	/// <summary>
	/// Get header for triangles
	/// </summary>
	public readonly ref readonly TriangleCodecIndexed8BitPackSOA4Flags.TriangleHeader GetTriangleHeader() => ref _tree.Get<TriangleCodecIndexed8BitPackSOA4Flags.TriangleHeader>((nuint)HeaderSize);

	/// <summary>
	/// Get root of resulting tree
	/// </summary>
	public readonly ReadOnlySpan<byte> GetRoot() => _tree.Get((nuint)(HeaderSize + TriangleHeaderSize));

	/// <summary>
	/// Resulting tree structure
	/// </summary>
	private ByteBuffer _tree = new();
}
