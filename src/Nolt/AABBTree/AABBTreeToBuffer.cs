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
	public bool Convert(List<IndexedTriangle> inTriangles, List<AABBTreeBuilder.Node> inNodes, VertexList inVertices, uint inRoot, bool inStoreUserData, out string outError)
	{
		outError = default;

		NodeCodecQuadTreeHalfFloat.EncodingContext node_ctx = new NodeCodecQuadTreeHalfFloat.EncodingContext();
		TriangleCodecIndexed8BitPackSOA4Flags.EncodingContext tri_ctx = new TriangleCodecIndexed8BitPackSOA4Flags.EncodingContext(inVertices);

		// Child nodes out of loop so we don't constantly realloc it
		List<uint> child_nodes = new List<uint>();
		child_nodes.EnsureCapacity(NumChildrenPerNode);

		// First calculate how big the tree is going to be.
		// Since the tree can be huge for very large meshes, we don't want
		// to reallocate the buffer as it may cause out of memory situations.
		// This loop mimics the construction loop below.
		uint64 total_size = (uint64)(HeaderSize + TriangleHeaderSize);
		size_t node_count = 1; // Start with root node
		size_t to_process_max_size = 1; // Track size of queues so we can do a single reserve below
		size_t to_process_triangles_max_size = 0;
		{	// A scope to free the memory associated with to_estimate and to_estimate_triangles
			List<uint> to_estimate = new List<uint>();
			List<uint> to_estimate_triangles = new List<uint>();
			to_estimate.Add(inRoot);
			for (;;)
			{
				while (to_estimate.Count != 0)
				{
					// Get the next node to process
					uint node_index = to_estimate[^1];
					to_estimate.RemoveAt(to_estimate.Count - 1);
					ref readonly AABBTreeBuilder.Node node = ref CollectionsMarshal.AsSpan(inNodes)[(int)node_index];

					// Update total size
					node_ctx.PrepareNodeAllocate(node, ref total_size);

					if (node.HasChildren())
					{
						// Collect the first NumChildrenPerNode sub-nodes in the tree
						child_nodes.Clear(); // Won't free the memory
						node.GetNChildren(inNodes, (uint)NumChildrenPerNode, ref child_nodes);

						// Increment the number of nodes we're going to store
						node_count += (size_t)child_nodes.Count;

						// Insert in reverse order so we estimate left child first when taking nodes from the back
						for (int idx = (int)child_nodes.Count - 1; idx >= 0; --idx)
						{
							// Store triangles in separate list so we process them last
							uint child = child_nodes[idx];
							if (inNodes[(int)child].HasChildren())
							{
								to_estimate.Add(child);
								to_process_max_size = ((size_t)to_estimate.Count < to_process_max_size ? to_process_max_size : (size_t)to_estimate.Count);
							}
							else
							{
								to_estimate_triangles.Add(child);
								to_process_triangles_max_size = ((size_t)to_estimate_triangles.Count < to_process_triangles_max_size ? to_process_triangles_max_size : (size_t)to_estimate_triangles.Count);
							}
						}
					}
					else
					{
						// Update total size
						tri_ctx.PreparePack(CollectionsMarshal.AsSpan(inTriangles).Slice((int)node.mTrianglesBegin, (int)node.mNumTriangles), inStoreUserData, ref total_size);
					}
				}

				// If we've got triangles to estimate, loop again with just the triangles
				if (to_estimate_triangles.Count == 0)
					break;
				else
					(to_estimate, to_estimate_triangles) = (to_estimate_triangles, to_estimate);
			}
		}

		// Finalize the prepare stage for the triangle context
		tri_ctx.FinalizePreparePack(ref total_size);

		// Reserve the buffer
		if ((size_t)total_size != total_size)
		{
			outError = "AABBTreeToBuffer: Out of memory!";
			return false;
		}
		mTree.EnsureCapacity((int)total_size);

		// Add headers
		ref NodeCodecQuadTreeHalfFloat.Header header = ref (HeaderSize > 0 ? ref mTree.Allocate<NodeCodecQuadTreeHalfFloat.Header>() : ref Unsafe.NullRef<NodeCodecQuadTreeHalfFloat.Header>());
		ref TriangleCodecIndexed8BitPackSOA4Flags.TriangleHeader triangle_header = ref (TriangleHeaderSize > 0 ? ref mTree.Allocate<TriangleCodecIndexed8BitPackSOA4Flags.TriangleHeader>() : ref Unsafe.NullRef<TriangleCodecIndexed8BitPackSOA4Flags.TriangleHeader>());

		List<int> to_process = new List<int>();
		to_process.EnsureCapacity((int)to_process_max_size);
		List<int> to_process_triangles = new List<int>();
		to_process_triangles.EnsureCapacity((int)to_process_triangles_max_size);
		// List<T>.EnsureCapacity may round up, so record the capacities actually obtained by the reserve
		size_t to_process_reserved = (size_t)to_process.Capacity;
		size_t to_process_triangles_reserved = (size_t)to_process_triangles.Capacity;
		List<Convert_NodeData> node_list = new List<Convert_NodeData>();
		node_list.EnsureCapacity((int)node_count); // Needed to ensure that array is not reallocated, so we can keep pointers in the array

		Convert_NodeData root = new Convert_NodeData();
		root.mNode = inRoot;
		root.mNodeBoundsMin = inNodes[(int)inRoot].mBounds.mMin;
		root.mNodeBoundsMax = inNodes[(int)inRoot].mBounds.mMax;
		node_list.Add(root);
		to_process.Add(node_list.Count - 1);

		// Child bounds are declared out of the loop below so the stack does not grow on every iteration
		Span<Vec3> child_bounds_min = stackalloc Vec3[NumChildrenPerNode];
		Span<Vec3> child_bounds_max = stackalloc Vec3[NumChildrenPerNode];

		for (;;)
		{
			while (to_process.Count != 0)
			{
				// Get the next node to process
				int node_data_index = to_process[^1];
				to_process.RemoveAt(to_process.Count - 1);
				ref Convert_NodeData node_data = ref CollectionsMarshal.AsSpan(node_list)[node_data_index];

				// Due to quantization box could have become bigger, not smaller
				JPH.Assert(new AABox(node_data.mNodeBoundsMin, node_data.mNodeBoundsMax).Contains(inNodes[(int)node_data.mNode].mBounds), "AABBTreeToBuffer: Bounding box became smaller!");

				// Collect the first NumChildrenPerNode sub-nodes in the tree
				child_nodes.Clear(); // Won't free the memory
				inNodes[(int)node_data.mNode].GetNChildren(inNodes, (uint)NumChildrenPerNode, ref child_nodes);
				node_data.mNumChildren = (uint)child_nodes.Count;

				// Fill in default child bounds
				for (size_t i = 0; i < (size_t)NumChildrenPerNode; ++i)
					if (i < (size_t)child_nodes.Count)
					{
						child_bounds_min[(int)i] = inNodes[(int)child_nodes[(int)i]].mBounds.mMin;
						child_bounds_max[(int)i] = inNodes[(int)child_nodes[(int)i]].mBounds.mMax;
					}
					else
					{
						child_bounds_min[(int)i] = Vec3.sZero();
						child_bounds_max[(int)i] = Vec3.sZero();
					}

				// Start a new node
				node_data.mNodeStart = node_ctx.NodeAllocate(inNodes, inNodes[(int)node_data.mNode], node_data.mNodeBoundsMin, node_data.mNodeBoundsMax, ref child_nodes, child_bounds_min, child_bounds_max, ref mTree, out outError);
				if (node_data.mNodeStart == unchecked((size_t)(-1)))
					return false;

				if (inNodes[(int)node_data.mNode].HasChildren())
				{
					// Insert in reverse order so we process left child first when taking nodes from the back
					for (int idx = (int)child_nodes.Count - 1; idx >= 0; --idx)
					{
						uint child_node = child_nodes[idx];

						// Due to quantization box could have become bigger, not smaller
						JPH.Assert(new AABox(child_bounds_min[idx], child_bounds_max[idx]).Contains(inNodes[(int)child_node].mBounds), "AABBTreeToBuffer: Bounding box became smaller!");

						// Add child to list of nodes to be processed
						Convert_NodeData child = new Convert_NodeData();
						child.mNode = child_node;
						child.mNodeBoundsMin = child_bounds_min[idx];
						child.mNodeBoundsMax = child_bounds_max[idx];
						child.mParentIndex = node_data_index;
						child.mParentSlot = idx;
						node_list.Add(child);

						// Store triangles in separate list so we process them last
						if (inNodes[(int)child_node].HasChildren())
							to_process.Add(node_list.Count - 1);
						else
							to_process_triangles.Add(node_list.Count - 1);
					}
				}
				else
				{
					// Add triangles
					node_data.mTriangleStart = tri_ctx.Pack(CollectionsMarshal.AsSpan(inTriangles).Slice((int)inNodes[(int)node_data.mNode].mTrianglesBegin, (int)inNodes[(int)node_data.mNode].mNumTriangles), inStoreUserData, ref mTree, out outError);
					if (node_data.mTriangleStart == unchecked((size_t)(-1)))
						return false;
				}

				// Patch offset into parent
				if (node_data.mParentIndex >= 0)
				{
					ref Convert_NodeData parent = ref CollectionsMarshal.AsSpan(node_list)[node_data.mParentIndex];
					parent.mChildNodeStart[node_data.mParentSlot] = node_data.mNodeStart;
					parent.mChildTrianglesStart[node_data.mParentSlot] = node_data.mTriangleStart;
				}
			}

			// If we've got triangles to process, loop again with just the triangles
			if (to_process_triangles.Count == 0)
				break;
			else
				(to_process, to_process_triangles) = (to_process_triangles, to_process);
		}

		// Assert that our reservation was correct (we don't know if we swapped the arrays or not)
		JPH.Assert(to_process_reserved == (size_t)to_process.Capacity || to_process_triangles_reserved == (size_t)to_process.Capacity);
		JPH.Assert(to_process_reserved == (size_t)to_process_triangles.Capacity || to_process_triangles_reserved == (size_t)to_process_triangles.Capacity);

		// Finalize all nodes
		foreach (ref Convert_NodeData n in CollectionsMarshal.AsSpan(node_list))
			if (!node_ctx.NodeFinalize(inNodes[(int)n.mNode], n.mNodeStart, n.mNumChildren, n.mChildNodeStart, n.mChildTrianglesStart, ref mTree, out outError))
				return false;

		// Finalize the triangles
		tri_ctx.Finalize(inVertices, ref triangle_header, ref mTree);

		// Validate that our reservations were correct
		if (node_count != (size_t)node_list.Count)
		{
			outError = "Internal Error: Node memory estimate was incorrect, memory corruption!";
			return false;
		}
		if (total_size != (uint64)mTree.Count)
		{
			outError = "Internal Error: Tree memory estimate was incorrect, memory corruption!";
			return false;
		}

		// Finalize the nodes
		return node_ctx.Finalize(ref header, inNodes[(int)inRoot], node_list[0].mNodeStart, node_list[0].mTriangleStart, out outError);
	}

	/// <summary>
	/// Get resulting data
	/// </summary>
	public readonly ByteBuffer GetBuffer()
	{
		return mTree;
	}

	// inline ByteBuffer &				GetBuffer()
	// {
	// 	return mTree;
	// }

	/// <summary>
	/// Get header for tree
	/// </summary>
	public readonly ref readonly NodeCodecQuadTreeHalfFloat.Header GetNodeHeader()
	{
		return ref mTree.Get<NodeCodecQuadTreeHalfFloat.Header>(0);
	}

	/// <summary>
	/// Get header for triangles
	/// </summary>
	public readonly ref readonly TriangleCodecIndexed8BitPackSOA4Flags.TriangleHeader GetTriangleHeader()
	{
		return ref mTree.Get<TriangleCodecIndexed8BitPackSOA4Flags.TriangleHeader>((size_t)HeaderSize);
	}

	/// <summary>
	/// Get root of resulting tree
	/// </summary>
	public readonly ReadOnlySpan<byte> GetRoot()
	{
		return mTree.Get((size_t)(HeaderSize + TriangleHeaderSize));
	}

	/// <summary>
	/// Resulting tree structure
	/// </summary>
	private ByteBuffer mTree = new ByteBuffer();
}
