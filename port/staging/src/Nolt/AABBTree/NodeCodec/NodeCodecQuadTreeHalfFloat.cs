// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public struct NodeCodecQuadTreeHalfFloat
{
	/// <summary>
	/// Number of child nodes of this node
	/// </summary>
	public const int NumChildrenPerNode = 4;

	/// <summary>
	/// Header for the tree
	/// </summary>
	public struct Header
	{
		public Float3 mRootBoundsMin;
		public Float3 mRootBoundsMax;
		public uint32 mRootProperties;
		/// <summary>
		/// Number of bits to address a triangle block
		/// </summary>
		public uint8 mBlockIDBits;
		[InlineArray(3)]
		public struct mPadding_Array
		{
			private uint8 mElement0;
		}
		public mPadding_Array mPadding;

		public Header()
		{
			mPadding[0] = 0;
			mPadding[1] = 0;
			mPadding[2] = 0;
		}
	}

	/// <summary>
	/// Size of the header (an empty struct is always &gt; 0 bytes so this needs a separate variable)
	/// </summary>
	public static readonly int HeaderSize = Unsafe.SizeOf<Header>();

	/// <summary>
	/// Stack size to use during DecodingContext::sWalkTree
	/// </summary>
	public const int StackSize = 128;

	/// <summary>
	/// Node properties
	/// </summary>
	public const int TRIANGLE_COUNT_BITS = 4;
	public const int TRIANGLE_COUNT_SHIFT = 28;
	public const int TRIANGLE_COUNT_MASK = (1 << TRIANGLE_COUNT_BITS) - 1;
	public const int OFFSET_BITS = 28;
	public const int OFFSET_MASK = (1 << OFFSET_BITS) - 1;
	public const int OFFSET_NON_SIGNIFICANT_BITS = 2;
	public const int OFFSET_NON_SIGNIFICANT_MASK = (1 << OFFSET_NON_SIGNIFICANT_BITS) - 1;

	/// <summary>
	/// Node structure
	/// </summary>
	public struct Node
	{
		/// <summary>
		/// 4 child bounding boxes
		/// </summary>
		[InlineArray(4)]
		public struct mBoundsMinX_Array
		{
			private HalfFloat mElement0;
		}
		public mBoundsMinX_Array mBoundsMinX;

		[InlineArray(4)]
		public struct mBoundsMinY_Array
		{
			private HalfFloat mElement0;
		}
		public mBoundsMinY_Array mBoundsMinY;

		[InlineArray(4)]
		public struct mBoundsMinZ_Array
		{
			private HalfFloat mElement0;
		}
		public mBoundsMinZ_Array mBoundsMinZ;

		[InlineArray(4)]
		public struct mBoundsMaxX_Array
		{
			private HalfFloat mElement0;
		}
		public mBoundsMaxX_Array mBoundsMaxX;

		[InlineArray(4)]
		public struct mBoundsMaxY_Array
		{
			private HalfFloat mElement0;
		}
		public mBoundsMaxY_Array mBoundsMaxY;

		[InlineArray(4)]
		public struct mBoundsMaxZ_Array
		{
			private HalfFloat mElement0;
		}
		public mBoundsMaxZ_Array mBoundsMaxZ;

		/// <summary>
		/// 4 child node properties
		/// </summary>
		[InlineArray(4)]
		public struct mNodeProperties_Array
		{
			private uint32 mElement0;
		}
		public mNodeProperties_Array mNodeProperties;
	}

	// static_assert(sizeof(Node) == 64, "Node should be 64 bytes");

	/// <summary>
	/// This class encodes and compresses quad tree nodes
	/// </summary>
	public struct EncodingContext
	{
		public EncodingContext() { }

		/// <summary>
		/// Mimics the size a call to NodeAllocate() would add to the buffer
		/// </summary>
		// PORT-TODO(type): AABBTreeBuilder::Node is nested in AABBTreeBuilder, which the brief does not give a kind for
		public readonly void PrepareNodeAllocate(AABBTreeBuilder.Node inNode, ref uint64 ioBufferSize)
		{
			// We don't emit nodes for leafs
			if (!inNode.HasChildren())
				return;

			// Add size of node
			ioBufferSize += (uint64)Unsafe.SizeOf<Node>();
		}

		/// <summary>
		/// Allocate a new node for inNode.
		/// Algorithm can modify the order of ioChildren to indicate in which order children should be compressed
		/// Algorithm can enlarge the bounding boxes of the children during compression and returns these in outChildBoundsMin, outChildBoundsMax
		/// inNodeBoundsMin, inNodeBoundsMax is the bounding box if inNode possibly widened by compressing the parent node
		/// Returns size_t(-1) on error and reports the error in outError
		/// </summary>
		// PORT-TODO(type): AABBTreeBuilder::Node is nested in AABBTreeBuilder, which the brief does not give a kind for
		public readonly size_t NodeAllocate(AABBTreeBuilder.Node inNode, Vec3Arg inNodeBoundsMin, Vec3Arg inNodeBoundsMax, ref List<AABBTreeBuilder.Node> ioChildren, Span<Vec3> outChildBoundsMin, Span<Vec3> outChildBoundsMax, ref ByteBuffer ioBuffer, out string outError)
		{
			outError = default;

			// We don't emit nodes for leafs
			if (!inNode.HasChildren())
				return (size_t)ioBuffer.Count;

			// Remember the start of the node
			size_t node_start = (size_t)ioBuffer.Count;

			// Fill in bounds
			ref Node node = ref ioBuffer.Allocate<Node>();

			for (size_t i = 0; i < 4; ++i)
			{
				if (i < (size_t)ioChildren.Count)
				{
					AABBTreeBuilder.Node this_node = ioChildren[(int)i];

					// Copy bounding box
					node.mBoundsMinX[(int)i] = HalfFloatConversion.FromFloat(this_node.mBounds.mMin.GetX(), HalfFloatConversion.ROUND_TO_NEG_INF);
					node.mBoundsMinY[(int)i] = HalfFloatConversion.FromFloat(this_node.mBounds.mMin.GetY(), HalfFloatConversion.ROUND_TO_NEG_INF);
					node.mBoundsMinZ[(int)i] = HalfFloatConversion.FromFloat(this_node.mBounds.mMin.GetZ(), HalfFloatConversion.ROUND_TO_NEG_INF);
					node.mBoundsMaxX[(int)i] = HalfFloatConversion.FromFloat(this_node.mBounds.mMax.GetX(), HalfFloatConversion.ROUND_TO_POS_INF);
					node.mBoundsMaxY[(int)i] = HalfFloatConversion.FromFloat(this_node.mBounds.mMax.GetY(), HalfFloatConversion.ROUND_TO_POS_INF);
					node.mBoundsMaxZ[(int)i] = HalfFloatConversion.FromFloat(this_node.mBounds.mMax.GetZ(), HalfFloatConversion.ROUND_TO_POS_INF);

					// Store triangle count
					node.mNodeProperties[(int)i] = this_node.GetTriangleCount() << TRIANGLE_COUNT_SHIFT;
					if (this_node.GetTriangleCount() >= TRIANGLE_COUNT_MASK)
					{
						outError = "NodeCodecQuadTreeHalfFloat: Too many triangles";
						return unchecked((size_t)(-1));
					}
				}
				else
				{
					// Make this an invalid triangle node
					node.mNodeProperties[(int)i] = (uint32)TRIANGLE_COUNT_MASK << TRIANGLE_COUNT_SHIFT;

					// Make bounding box invalid
					node.mBoundsMinX[(int)i] = HALF_FLT_MAX;
					node.mBoundsMinY[(int)i] = HALF_FLT_MAX;
					node.mBoundsMinZ[(int)i] = HALF_FLT_MAX;
					node.mBoundsMaxX[(int)i] = HALF_FLT_MAX;
					node.mBoundsMaxY[(int)i] = HALF_FLT_MAX;
					node.mBoundsMaxZ[(int)i] = HALF_FLT_MAX;
				}
			}

			// Since we don't keep track of the bounding box while descending the tree, we keep the root bounds at all levels for triangle compression
			for (int i = 0; i < NumChildrenPerNode; ++i)
			{
				outChildBoundsMin[i] = inNodeBoundsMin;
				outChildBoundsMax[i] = inNodeBoundsMax;
			}

			return node_start;
		}

		/// <summary>
		/// Once all nodes have been added, this call finalizes all nodes by patching in the offsets of the child nodes (that were added after the node itself was added)
		/// </summary>
		// PORT-TODO(type): AABBTreeBuilder::Node is nested in AABBTreeBuilder, which the brief does not give a kind for
		public bool NodeFinalize(AABBTreeBuilder.Node inNode, size_t inNodeStart, uint inNumChildren, ReadOnlySpan<size_t> inChildrenNodeStart, ReadOnlySpan<size_t> inChildrenTrianglesStart, ref ByteBuffer ioBuffer, out string outError)
		{
			outError = default;

			if (!inNode.HasChildren())
				return true;

			ref Node node = ref ioBuffer.Get<Node>(inNodeStart);
			for (uint i = 0; i < inNumChildren; ++i)
			{
				size_t offset;
				if (node.mNodeProperties[(int)i] != 0)
				{
					// This is a triangle block
					offset = inChildrenTrianglesStart[(int)i];

					// Store highest block with triangles so we can count the number of bits we need
					mHighestTriangleBlock = (mHighestTriangleBlock < offset ? offset : mHighestTriangleBlock);
				}
				else
				{
					// This is a node block
					offset = inChildrenNodeStart[(int)i];
				}

				// Store offset of next node / triangles
				if ((offset & OFFSET_NON_SIGNIFICANT_MASK) != 0)
				{
					outError = "NodeCodecQuadTreeHalfFloat: Internal Error: Offset has non-significant bits set";
					return false;
				}
				offset >>= OFFSET_NON_SIGNIFICANT_BITS;
				if (offset > OFFSET_MASK)
				{
					outError = "NodeCodecQuadTreeHalfFloat: Offset too large. Too much data.";
					return false;
				}
				node.mNodeProperties[(int)i] |= (uint32)offset;
			}

			return true;
		}

		/// <summary>
		/// Once all nodes have been finalized, this will finalize the header of the nodes
		/// </summary>
		// PORT-TODO(type): AABBTreeBuilder::Node is nested in AABBTreeBuilder, which the brief does not give a kind for
		public readonly bool Finalize(ref Header outHeader, AABBTreeBuilder.Node inRoot, size_t inRootNodeStart, size_t inRootTrianglesStart, out string outError)
		{
			outError = default;

			// Check if we can address the root node
			size_t offset = inRoot.HasChildren() ? inRootNodeStart : inRootTrianglesStart;
			if ((offset & OFFSET_NON_SIGNIFICANT_MASK) != 0)
			{
				outError = "NodeCodecQuadTreeHalfFloat: Internal Error: Offset has non-significant bits set";
				return false;
			}
			offset >>= OFFSET_NON_SIGNIFICANT_BITS;
			if (offset > OFFSET_MASK)
			{
				outError = "NodeCodecQuadTreeHalfFloat: Offset too large. Too much data.";
				return false;
			}

			// If the root has triangles, we need to take that offset instead since the mHighestTriangleBlock will be zero
			size_t highest_triangle_block = inRootTrianglesStart != unchecked((size_t)(-1)) ? inRootTrianglesStart : mHighestTriangleBlock;
			highest_triangle_block >>= OFFSET_NON_SIGNIFICANT_BITS;

			inRoot.mBounds.mMin.StoreFloat3(outHeader.mRootBoundsMin);
			inRoot.mBounds.mMax.StoreFloat3(outHeader.mRootBoundsMax);
			outHeader.mRootProperties = (uint32)offset + (inRoot.GetTriangleCount() << TRIANGLE_COUNT_SHIFT);
			outHeader.mBlockIDBits = (uint8)(32 - CountLeadingZeros((uint32)highest_triangle_block));
			if (inRoot.GetTriangleCount() >= TRIANGLE_COUNT_MASK)
			{
				outError = "NodeCodecQuadTreeHalfFloat: Too many triangles";
				return false;
			}

			return true;
		}

		private size_t mHighestTriangleBlock = 0;
	}

	/// <summary>
	/// This class decodes and decompresses quad tree nodes
	/// </summary>
	public struct DecodingContext
	{
		/// <summary>
		/// Get the amount of bits needed to store an ID to a triangle block
		/// </summary>
		public static uint sTriangleBlockIDBits(in Header inHeader)
		{
			return inHeader.mBlockIDBits;
		}

		/// <summary>
		/// Convert a triangle block ID to the start of the triangle buffer
		/// </summary>
		public static ReadOnlySpan<byte> sGetTriangleBlockStart(ReadOnlySpan<byte> inBufferStart, uint inTriangleBlockID)
		{
			return inBufferStart.Slice((int)(inTriangleBlockID << OFFSET_NON_SIGNIFICANT_BITS));
		}

		public DecodingContext() { }

		/// <summary>
		/// Constructor
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public DecodingContext(in Header inHeader)
		{
			// Start with the root node on the stack
			mNodeStack[0] = inHeader.mRootProperties;
		}

		/// <summary>
		/// Walk the node tree calling the Visitor::VisitNodes for each node encountered and Visitor::VisitTriangles for each triangle encountered
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void WalkTree<TriangleContext, Visitor>(ReadOnlySpan<byte> inBufferStart, in TriangleContext inTriangleContext, ref Visitor ioVisitor) where Visitor : INodeCodecVisitor<TriangleContext>, allows ref struct
		{
			do
			{
				// Test if node contains triangles
				uint32 node_properties = mNodeStack[mTop];
				uint32 tri_count = node_properties >> TRIANGLE_COUNT_SHIFT;
				if (tri_count == 0)
				{
					ReadOnlySpan<byte> node = inBufferStart.Slice((int)(node_properties << OFFSET_NON_SIGNIFICANT_BITS));

					// Unpack bounds
					UVec4 bounds_minxy = UVec4.sLoadInt4(MemoryMarshal.Cast<byte, uint>(node));
					Vec4 bounds_minx = HalfFloatConversion.ToFloat(bounds_minxy);
					Vec4 bounds_miny = HalfFloatConversion.ToFloat(bounds_minxy.Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_UNUSED, SWIZZLE_UNUSED));

					UVec4 bounds_minzmaxx = UVec4.sLoadInt4(MemoryMarshal.Cast<byte, uint>(node.Slice(16)));
					Vec4 bounds_minz = HalfFloatConversion.ToFloat(bounds_minzmaxx);
					Vec4 bounds_maxx = HalfFloatConversion.ToFloat(bounds_minzmaxx.Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_UNUSED, SWIZZLE_UNUSED));

					UVec4 bounds_maxyz = UVec4.sLoadInt4(MemoryMarshal.Cast<byte, uint>(node.Slice(32)));
					Vec4 bounds_maxy = HalfFloatConversion.ToFloat(bounds_maxyz);
					Vec4 bounds_maxz = HalfFloatConversion.ToFloat(bounds_maxyz.Swizzle(SWIZZLE_Z, SWIZZLE_W, SWIZZLE_UNUSED, SWIZZLE_UNUSED));

					// Load properties for 4 children
					UVec4 properties = UVec4.sLoadInt4(MemoryMarshal.Cast<byte, uint>(node.Slice(48)));

					// Check which sub nodes to visit
					int num_results = ioVisitor.VisitNodes(bounds_minx, bounds_miny, bounds_minz, bounds_maxx, bounds_maxy, bounds_maxz, ref properties, mTop);

					// Push them onto the stack
					JPH.Assert(mTop + 4 < StackSize);
					Span<uint> nodeStack = mNodeStack;
					properties.StoreInt4(nodeStack.Slice(mTop));
					mTop += num_results;
				}
				else if (tri_count != TRIANGLE_COUNT_MASK) // TRIANGLE_COUNT_MASK indicates a padding node, normally we shouldn't visit these nodes but when querying with a big enough box you could touch HALF_FLT_MAX (about 65K)
				{
					// Node contains triangles, do individual tests
					uint32 triangle_block_id = node_properties & OFFSET_MASK;
					ReadOnlySpan<byte> triangles = sGetTriangleBlockStart(inBufferStart, triangle_block_id);

					ioVisitor.VisitTriangles(inTriangleContext, triangles, (int)tri_count, triangle_block_id);
				}

				// Check if we're done
				if (ioVisitor.ShouldAbort())
					break;

				// Fetch next node until we find one that the visitor wants to see
				do
					--mTop;
				while (mTop >= 0 && !ioVisitor.ShouldVisitNode(mTop));
			}
			while (mTop >= 0);
		}

		/// <summary>
		/// This can be used to have the visitor early out (ioVisitor.ShouldAbort() returns true) and later continue again (call WalkTree() again)
		/// </summary>
		public readonly bool IsDoneWalking()
		{
			return mTop < 0;
		}

		[InlineArray(StackSize)]
		public struct mNodeStack_Array
		{
			private uint32 mElement0;
		}
		private mNodeStack_Array mNodeStack;
		private int mTop = 0;
	}
}
