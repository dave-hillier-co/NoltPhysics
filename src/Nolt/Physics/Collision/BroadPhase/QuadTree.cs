// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

//#define JPH_DUMP_BROADPHASE_TREE

/// <summary>
/// Internal tree structure in broadphase, is essentially a quad AABB tree.
/// Tree is lockless (except for UpdatePrepare/Finalize() function), modifying objects in the tree will widen the aabbs of parent nodes to make the node fit.
/// During the UpdatePrepare/Finalize() call the tree is rebuilt to achieve a tight fit again.
/// </summary>
public class QuadTree : IDisposable
{
	// Forward declare
	// class AtomicNodeID;

	/// <summary>Class that points to either a body or a node in the tree</summary>
	public struct NodeID
	{
		// Default constructor does not initialize
		// inline					NodeID() = default;

		/// <summary>Construct a node ID</summary>
		public static NodeID sInvalid() { return new NodeID(cInvalidNodeIndex); }
		public static NodeID sFromBodyID(BodyID inID) { NodeID node_id = new NodeID(inID.GetIndexAndSequenceNumber()); JPH.Assert(node_id.IsBody()); return node_id; }
		public static NodeID sFromNodeIndex(uint32 inIdx) { JPH.Assert((inIdx & cIsNode) == 0); return new NodeID(inIdx | cIsNode); }

		/// <summary>Check what type of ID it is</summary>
		public readonly bool IsValid() { return mID != cInvalidNodeIndex; }
		public readonly bool IsBody() { return (mID & cIsNode) == 0; }
		public readonly bool IsNode() { return (mID & cIsNode) != 0; }

		/// <summary>Get body or node index</summary>
		public readonly BodyID GetBodyID() { JPH.Assert(IsBody()); return new BodyID(mID); }
		public readonly uint32 GetNodeIndex() { JPH.Assert(IsNode()); return mID & ~cIsNode; }

		/// <summary>Comparison</summary>
		public static bool operator ==(in NodeID inLHS, in BodyID inRHS) { return inLHS.mID == inRHS.GetIndexAndSequenceNumber(); }
		public static bool operator !=(in NodeID inLHS, in BodyID inRHS) { return !(inLHS == inRHS); }
		public static bool operator ==(in NodeID inLHS, in NodeID inRHS) { return inLHS.mID == inRHS.mID; }
		public static bool operator !=(in NodeID inLHS, in NodeID inRHS) { return !(inLHS == inRHS); }

		public override bool Equals(object? inObj) { return inObj is NodeID inOther && this == inOther; }
		public override int GetHashCode() { throw new NotSupportedException(); }

		// friend class AtomicNodeID;

		internal NodeID(uint32 inID) { mID = inID; }

		/// <summary>If this bit is set it means that the ID refers to a node, otherwise it refers to a body</summary>
		internal const uint32 cIsNode = BodyID.cBroadPhaseBit;

		internal uint32 mID;
	}

	// static_assert(sizeof(NodeID) == sizeof(BodyID), "Body id's should have the same size as NodeIDs");

	/// <summary>A NodeID that uses atomics to store the value</summary>
	private struct AtomicNodeID
	{
		// Constructor
		// AtomicNodeID() = default;
		public AtomicNodeID(in NodeID inRHS) { mID = inRHS.mID; }

		// Assignment
		// inline void				operator = (const NodeID &inRHS)			{ mID = inRHS.mID; }
		public static implicit operator AtomicNodeID(in NodeID inRHS) { return new AtomicNodeID(inRHS); }

		// Getting the value
		public static implicit operator NodeID(in AtomicNodeID inValue) { return new NodeID(Volatile.Read(in inValue.mID)); }

		// Check if the ID is valid
		public readonly bool IsValid() { return Volatile.Read(in mID) != cInvalidNodeIndex; }

		// Comparison
		public static bool operator ==(in AtomicNodeID inLHS, in BodyID inRHS) { return Volatile.Read(in inLHS.mID) == inRHS.GetIndexAndSequenceNumber(); }
		public static bool operator !=(in AtomicNodeID inLHS, in BodyID inRHS) { return !(inLHS == inRHS); }
		public static bool operator ==(in AtomicNodeID inLHS, in NodeID inRHS) { return Volatile.Read(in inLHS.mID) == inRHS.mID; }
		public static bool operator !=(in AtomicNodeID inLHS, in NodeID inRHS) { return !(inLHS == inRHS); }

		public override bool Equals(object? inObj) { return inObj is NodeID inOther && this == inOther; }
		public override int GetHashCode() { throw new NotSupportedException(); }

		/// <summary>Atomically compare and swap value. Expects inOld value, replaces with inNew value or returns false</summary>
		public bool CompareExchange(NodeID inOld, NodeID inNew) { return PortAtomic.CompareExchange(ref mID, ref inOld.mID, inNew.mID); }

		private uint32 mID; // atomic<uint32>
	}

	/// <summary>Class that represents a node in the tree</summary>
	public struct Node
	{
		public Node() { }

		/// <summary>Construct node</summary>
		public Node(bool inIsChanged)
		{
			mIsChanged = inIsChanged ? 1u : 0u;

			// First reset bounds
			Vec4 val = Vec4.sReplicate(cLargeFloat);
			val.StoreFloat4(out Unsafe.As<mBoundsMinX_Array, Float4>(ref mBoundsMinX));
			val.StoreFloat4(out Unsafe.As<mBoundsMinY_Array, Float4>(ref mBoundsMinY));
			val.StoreFloat4(out Unsafe.As<mBoundsMinZ_Array, Float4>(ref mBoundsMinZ));
			val = Vec4.sReplicate(-cLargeFloat);
			val.StoreFloat4(out Unsafe.As<mBoundsMaxX_Array, Float4>(ref mBoundsMaxX));
			val.StoreFloat4(out Unsafe.As<mBoundsMaxY_Array, Float4>(ref mBoundsMaxY));
			val.StoreFloat4(out Unsafe.As<mBoundsMaxZ_Array, Float4>(ref mBoundsMaxZ));

			// Reset child node ids
			mChildNodeID[0] = NodeID.sInvalid();
			mChildNodeID[1] = NodeID.sInvalid();
			mChildNodeID[2] = NodeID.sInvalid();
			mChildNodeID[3] = NodeID.sInvalid();
		}

		/// <summary>Get bounding box encapsulating all children</summary>
		public readonly void GetNodeBounds(out AABox outBounds)
		{
			// Get first child bounds
			GetChildBounds(0, out outBounds);

			// Encapsulate other child bounds
			for (int child_idx = 1; child_idx < 4; ++child_idx)
			{
				AABox tmp = new AABox();
				GetChildBounds(child_idx, out tmp);
				outBounds.Encapsulate(tmp);
			}
		}

		/// <summary>Get bounding box in a consistent way with the functions below (check outBounds.IsValid() before using the box)</summary>
		public readonly void GetChildBounds(int inChildIndex, out AABox outBounds)
		{
			// Read bounding box in order min -> max
			outBounds.mMin = new Vec3(Volatile.Read(in mBoundsMinX[inChildIndex]), Volatile.Read(in mBoundsMinY[inChildIndex]), Volatile.Read(in mBoundsMinZ[inChildIndex]));
			outBounds.mMax = new Vec3(Volatile.Read(in mBoundsMaxX[inChildIndex]), Volatile.Read(in mBoundsMaxY[inChildIndex]), Volatile.Read(in mBoundsMaxZ[inChildIndex]));
		}

		/// <summary>Set the bounds in such a way that other threads will either see a fully correct bounding box or a bounding box with no volume</summary>
		public void SetChildBounds(int inChildIndex, in AABox inBounds)
		{
			// Bounding boxes provided to the quad tree should never be larger than cLargeFloat because this may trigger overflow exceptions
			// e.g. when squaring the value while testing sphere overlaps
			JPH.Assert(inBounds.mMin.GetX() >= -cLargeFloat && inBounds.mMin.GetX() <= cLargeFloat
					   && inBounds.mMin.GetY() >= -cLargeFloat && inBounds.mMin.GetY() <= cLargeFloat
					   && inBounds.mMin.GetZ() >= -cLargeFloat && inBounds.mMin.GetZ() <= cLargeFloat
					   && inBounds.mMax.GetX() >= -cLargeFloat && inBounds.mMax.GetX() <= cLargeFloat
					   && inBounds.mMax.GetY() >= -cLargeFloat && inBounds.mMax.GetY() <= cLargeFloat
					   && inBounds.mMax.GetZ() >= -cLargeFloat && inBounds.mMax.GetZ() <= cLargeFloat);

			// Set max first (this keeps the bounding box invalid for reading threads)
			Volatile.Write(ref mBoundsMaxZ[inChildIndex], inBounds.mMax.GetZ());
			Volatile.Write(ref mBoundsMaxY[inChildIndex], inBounds.mMax.GetY());
			Volatile.Write(ref mBoundsMaxX[inChildIndex], inBounds.mMax.GetX());

			// Then set min (and make box valid)
			Volatile.Write(ref mBoundsMinZ[inChildIndex], inBounds.mMin.GetZ());
			Volatile.Write(ref mBoundsMinY[inChildIndex], inBounds.mMin.GetY());
			Volatile.Write(ref mBoundsMinX[inChildIndex], inBounds.mMin.GetX()); // Min X becomes valid last
		}

		/// <summary>Invalidate bounding box in such a way that other threads will not temporarily see a very large bounding box</summary>
		public void InvalidateChildBounds(int inChildIndex)
		{
			// First we make the box invalid by setting the min to cLargeFloat
			Volatile.Write(ref mBoundsMinX[inChildIndex], cLargeFloat); // Min X becomes invalid first
			Volatile.Write(ref mBoundsMinY[inChildIndex], cLargeFloat);
			Volatile.Write(ref mBoundsMinZ[inChildIndex], cLargeFloat);

			// Then we reset the max values too
			Volatile.Write(ref mBoundsMaxX[inChildIndex], -cLargeFloat);
			Volatile.Write(ref mBoundsMaxY[inChildIndex], -cLargeFloat);
			Volatile.Write(ref mBoundsMaxZ[inChildIndex], -cLargeFloat);
		}

		/// <summary>Encapsulate inBounds in node bounds, returns true if there were changes</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)] // Perf: the source's compiler inlines it into its two callers; a call, a frame and a bounds check per child otherwise
		public bool EncapsulateChildBounds(int inChildIndex, in AABox inBounds)
		{
			// Port: the source indexes raw arrays; the index is checked once here instead of once per array
			if ((uint)inChildIndex >= 4)
				ThrowChildIndexOutOfRange();
			bool changed = PortAtomic.Min(ref Unsafe.Add(ref mBoundsMinX[0], inChildIndex), inBounds.mMin.GetX());
			changed |= PortAtomic.Min(ref Unsafe.Add(ref mBoundsMinY[0], inChildIndex), inBounds.mMin.GetY());
			changed |= PortAtomic.Min(ref Unsafe.Add(ref mBoundsMinZ[0], inChildIndex), inBounds.mMin.GetZ());
			changed |= PortAtomic.Max(ref Unsafe.Add(ref mBoundsMaxX[0], inChildIndex), inBounds.mMax.GetX());
			changed |= PortAtomic.Max(ref Unsafe.Add(ref mBoundsMaxY[0], inChildIndex), inBounds.mMax.GetY());
			changed |= PortAtomic.Max(ref Unsafe.Add(ref mBoundsMaxZ[0], inChildIndex), inBounds.mMax.GetZ());
			return changed;
		}

		[MethodImpl(MethodImplOptions.NoInlining)]
		private static void ThrowChildIndexOutOfRange() => throw new IndexOutOfRangeException();

		// The functions below read the atomic bounds / child IDs using a non-atomic SIMD load while other threads may be modifying them.
		// This is by design: SetChildBounds / InvalidateChildBounds write the values in an order that ensures readers see either a valid or an empty box.
		// TSAN reports this as a data race, so we suppress the warning here. Note that these functions should not be marked JPH_INLINE, as force inlining
		// them into an instrumented function would remove the attribute.

		/// <summary>Load the bounds of all 4 children</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)] // Perf: a call per node visited otherwise (the source's compiler inlines it)
		public readonly void LoadChildBounds(out Vec4 outMinX, out Vec4 outMinY, out Vec4 outMinZ, out Vec4 outMaxX, out Vec4 outMaxY, out Vec4 outMaxZ)
		{
			outMinX = Vec4.sLoadFloat4Aligned(Unsafe.As<mBoundsMinX_Array, Float4>(ref Unsafe.AsRef(in mBoundsMinX)));
			outMinY = Vec4.sLoadFloat4Aligned(Unsafe.As<mBoundsMinY_Array, Float4>(ref Unsafe.AsRef(in mBoundsMinY)));
			outMinZ = Vec4.sLoadFloat4Aligned(Unsafe.As<mBoundsMinZ_Array, Float4>(ref Unsafe.AsRef(in mBoundsMinZ)));
			outMaxX = Vec4.sLoadFloat4Aligned(Unsafe.As<mBoundsMaxX_Array, Float4>(ref Unsafe.AsRef(in mBoundsMaxX)));
			outMaxY = Vec4.sLoadFloat4Aligned(Unsafe.As<mBoundsMaxY_Array, Float4>(ref Unsafe.AsRef(in mBoundsMaxY)));
			outMaxZ = Vec4.sLoadFloat4Aligned(Unsafe.As<mBoundsMaxZ_Array, Float4>(ref Unsafe.AsRef(in mBoundsMaxZ)));
		}

		/// <summary>Load the IDs of all 4 children</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)] // Perf: a call per node visited otherwise (the source's compiler inlines it)
		public readonly UVec4 LoadChildNodeIDs()
		{
			return UVec4.sLoadInt4Aligned(MemoryMarshal.Cast<mChildNodeID_Array, uint32>(MemoryMarshal.CreateReadOnlySpan(ref Unsafe.AsRef(in mChildNodeID), 1)));
		}

		/// <summary>Bounding box for child nodes or bodies (all initially set to invalid so no collision test will ever traverse to the leaf)</summary>
		[InlineArray(4)] public struct mBoundsMinX_Array { private float mElement0; }
		public mBoundsMinX_Array mBoundsMinX; // atomic<float>
		[InlineArray(4)] public struct mBoundsMinY_Array { private float mElement0; }
		public mBoundsMinY_Array mBoundsMinY; // atomic<float>
		[InlineArray(4)] public struct mBoundsMinZ_Array { private float mElement0; }
		public mBoundsMinZ_Array mBoundsMinZ; // atomic<float>
		[InlineArray(4)] public struct mBoundsMaxX_Array { private float mElement0; }
		public mBoundsMaxX_Array mBoundsMaxX; // atomic<float>
		[InlineArray(4)] public struct mBoundsMaxY_Array { private float mElement0; }
		public mBoundsMaxY_Array mBoundsMaxY; // atomic<float>
		[InlineArray(4)] public struct mBoundsMaxZ_Array { private float mElement0; }
		public mBoundsMaxZ_Array mBoundsMaxZ; // atomic<float>

		/// <summary>Index of child node or body ID.</summary>
		[InlineArray(4)] public struct mChildNodeID_Array { private AtomicNodeID mElement0; }
		public mChildNodeID_Array mChildNodeID;

		/// <summary>
		/// Index of the parent node.
		/// Note: This value is unreliable during the UpdatePrepare/Finalize() function as a node may be relinked to the newly built tree.
		/// </summary>
		public uint32 mParentNodeIndex = cInvalidNodeIndex; // atomic<uint32>

		/// <summary>
		/// If this part of the tree has changed, if not, we will treat this sub tree as a single body during the UpdatePrepare/Finalize().
		/// If any changes are made to an object inside this sub tree then the direct path from the body to the top of the tree will become changed.
		/// </summary>
		public uint32 mIsChanged; // atomic<uint32>

		// Padding to align to 124 bytes
		public uint32 mPadding = 0;
	}

	// Maximum size of the stack during tree walk
	private const int cStackSize = 128;

	// static_assert(sizeof(atomic<float>) == 4, "Assuming that an atomic doesn't add any additional storage");
	// static_assert(sizeof(atomic<uint32>) == 4, "Assuming that an atomic doesn't add any additional storage");

	// Class that allocates tree nodes, can be shared between multiple trees
	// using Allocator = FixedSizeFreeList<Node>;

	// static_assert(Allocator::ObjectStorageSize == 128, "Node should be 128 bytes");

	/// <summary>Data to track location of a Body in the tree</summary>
	public struct Tracking
	{
		// Constructor to satisfy the vector class
		public Tracking() { }
		public Tracking(in Tracking inRHS)
		{
			mBroadPhaseLayer = Volatile.Read(in inRHS.mBroadPhaseLayer);
			mObjectLayer = Volatile.Read(in inRHS.mObjectLayer);
			mBodyLocation = Volatile.Read(in inRHS.mBodyLocation);
		}

		/// <summary>Invalid body location identifier</summary>
		public const uint32 cInvalidBodyLocation = 0xffffffff;

		public uint8 mBroadPhaseLayer = (uint8)cBroadPhaseLayerInvalid; // atomic<BroadPhaseLayer::Type>
		public ObjectLayer mObjectLayer = cObjectLayerInvalid; // atomic<ObjectLayer>
		public uint32 mBodyLocation = cInvalidBodyLocation; // atomic<uint32>
	}

	// using TrackingVector = Array<Tracking>;

	/// <summary>Destructor</summary>
	public void Dispose()
	{
		// Get rid of any nodes that are still to be freed
		DiscardOldTree();

		// Get the current root node
		ref RootNode root_node = ref GetCurrentRoot();

		// Collect all bodies
		FixedSizeFreeList<Node>.Batch free_batch = new FixedSizeFreeList<Node>.Batch();
		using var node_stack = new LocalList<NodeID>(stackalloc NodeID[cStackSize]);
		node_stack.EnsureCapacity(cStackSize);
		node_stack.Add(root_node.GetNodeID());
		JPH.Assert(node_stack[0].IsValid());
		if (node_stack[0].IsNode())
		{
			do
			{
				// Process node
				NodeID node_id = node_stack[^1];
				node_stack.RemoveAt(node_stack.Count - 1);
				JPH.Assert(!node_id.IsBody());
				uint32 node_idx = node_id.GetNodeIndex();
				ref readonly Node node = ref mAllocator.Get(node_idx);

				// Recurse and get all child nodes
				foreach (NodeID child_node_id in node.mChildNodeID)
					if (child_node_id.IsValid() && child_node_id.IsNode())
						node_stack.Add(child_node_id);

				// Mark node to be freed
				mAllocator.AddObjectToBatch(ref free_batch, node_idx);
			}
			while (node_stack.Count != 0);
		}

		// Now free all nodes
		mAllocator.DestructObjectBatch(ref free_batch);
	}

	/// <summary>Check if there is anything in the tree</summary>
	public bool HasBodies() { return Volatile.Read(ref mNumBodies) != 0; }

	/// <summary>Check if the tree needs an UpdatePrepare/Finalize()</summary>
	public bool IsDirty() { return Volatile.Read(ref mIsDirty); }

	/// <summary>Check if this tree can get an UpdatePrepare/Finalize() or if it needs a DiscardOldTree() first</summary>
	public bool CanBeUpdated() { return mFreeNodeBatch.mNumObjects == 0; }

	/// <summary>Initialization</summary>
	public void Init(FixedSizeFreeList<Node> inAllocator)
	{
		// Store allocator
		mAllocator = inAllocator;

		// Allocate root node
		Volatile.Write(ref mRootNode[(int)Volatile.Read(ref mRootNodeIndex)].mIndex, AllocateNode(false));
	}

	public struct UpdateState
	{
		/// <summary>This will be the new root node id</summary>
		public NodeID mRootNodeID;
	}

	/// <summary>Will throw away the previous frame's nodes so that we can start building a new tree in the background</summary>
	public void DiscardOldTree()
	{
		// Check if there is an old tree
		ref RootNode old_root_node = ref mRootNode[(int)(Volatile.Read(ref mRootNodeIndex) ^ 1)];
		if (Volatile.Read(ref old_root_node.mIndex) != cInvalidNodeIndex)
		{
			// Clear the root
			Volatile.Write(ref old_root_node.mIndex, cInvalidNodeIndex);

			// Now free all old nodes
			mAllocator.DestructObjectBatch(ref mFreeNodeBatch);

			// Clear the batch
			mFreeNodeBatch = new FixedSizeFreeList<Node>.Batch();
		}
	}

	/// <summary>Get the bounding box for this tree</summary>
	public AABox GetBounds()
	{
		uint32 node_idx = Volatile.Read(ref GetCurrentRoot().mIndex);
		JPH.Assert(node_idx != cInvalidNodeIndex);
		ref readonly Node node = ref mAllocator.Get(node_idx);

		AABox bounds = new AABox();
		node.GetNodeBounds(out bounds);
		return bounds;
	}

	/// <summary>
	/// Update the broadphase, needs to be called regularly to achieve a tight fit of the tree when bodies have been modified.
	/// UpdatePrepare() will build the tree, UpdateFinalize() will lock the root of the tree shortly and swap the trees and afterwards clean up temporary data structures.
	/// </summary>
	public void UpdatePrepare(BodyVector inBodies, List<Tracking> ioTracking, out UpdateState outUpdateState, bool inFullRebuild)
	{
#if JPH_ENABLE_ASSERTS
		// We only read positions
		using var grant = new BodyAccess.Grant(BodyAccess.EAccess.None, BodyAccess.EAccess.Read);
#endif

		// Assert we have no nodes pending deletion, this means DiscardOldTree wasn't called yet
		JPH.Assert(mFreeNodeBatch.mNumObjects == 0);

		// Mark tree non-dirty
		Volatile.Write(ref mIsDirty, false);

		// Get the current root node
		ref RootNode root_node = ref GetCurrentRoot();


		// Assert sane data
#if DEBUG
		ValidateTree(inBodies, ioTracking, Volatile.Read(ref root_node.mIndex), Volatile.Read(ref mNumBodies));
#endif

		// Create space for all body ID's
		// Port: the source's new NodeID[n] leaves the ids uninitialised; only the first num_node_ids are written and read, so the array is not zeroed
		NodeID[]? node_ids = Volatile.Read(ref mNumBodies) > 0 ? GC.AllocateUninitializedArray<NodeID>((int)Volatile.Read(ref mNumBodies)) : null;
		int cur_node_id = 0;

		// Collect all bodies
		using var node_stack = new LocalList<NodeID>(stackalloc NodeID[cStackSize]);
		node_stack.EnsureCapacity(cStackSize);
		node_stack.Add(root_node.GetNodeID());
		JPH.Assert(node_stack[0].IsValid());
		do
		{
			// Pop node from stack
			NodeID node_id = node_stack[^1];
			node_stack.RemoveAt(node_stack.Count - 1);

			// Check if node is a body
			if (node_id.IsBody())
			{
				// Validate that we're still in the right layer
#if JPH_ENABLE_ASSERTS
				uint32 body_index = node_id.GetBodyID().GetIndex();
				JPH.Assert(Volatile.Read(ref CollectionsMarshal.AsSpan(ioTracking)[(int)body_index].mObjectLayer) == inBodies[(int)body_index].GetObjectLayer());
#endif

				// Store body
				node_ids![cur_node_id] = node_id;
				++cur_node_id;
			}
			else
			{
				// Process normal node
				uint32 node_idx = node_id.GetNodeIndex();
				ref readonly Node node = ref mAllocator.Get(node_idx);

				if (Volatile.Read(in node.mIsChanged) == 0 && !inFullRebuild)
				{
					// Node is unchanged, treat it as a whole
					node_ids![cur_node_id] = node_id;
					++cur_node_id;
				}
				else
				{
					// Node is changed, recurse and get all children
					foreach (NodeID child_node_id in node.mChildNodeID)
						if (child_node_id.IsValid())
							node_stack.Add(child_node_id);

					// Mark node to be freed
					mAllocator.AddObjectToBatch(ref mFreeNodeBatch, node_idx);
				}
			}
		}
		while (node_stack.Count != 0);

		// Check that our book keeping matches
		uint32 num_node_ids = (uint32)cur_node_id;
		JPH.Assert(inFullRebuild ? num_node_ids == Volatile.Read(ref mNumBodies) : num_node_ids <= Volatile.Read(ref mNumBodies));

		// This will be the new root node id
		NodeID root_node_id;

		if (num_node_ids > 0)
		{
			// We mark the first 5 levels (max 1024 nodes) of the newly built tree as 'changed' so that
			// those nodes get recreated every time when we rebuild the tree. This balances the amount of
			// time we spend on rebuilding the tree ('unchanged' nodes will be put in the new tree as a whole)
			// vs the quality of the built tree.
			const uint cMaxDepthMarkChanged = 5;

			// Build new tree
			AABox root_bounds = new AABox();
			root_node_id = BuildTree(inBodies, ioTracking, node_ids!.AsSpan(0, (int)num_node_ids), cMaxDepthMarkChanged, out root_bounds);

			if (root_node_id.IsBody())
			{
				// For a single body we need to allocate a new root node
				uint32 root_idx = AllocateNode(false);
				ref Node root = ref mAllocator.Get(root_idx);
				root.SetChildBounds(0, root_bounds);
				root.mChildNodeID[0] = root_node_id;
				SetBodyLocation(ioTracking, root_node_id.GetBodyID(), root_idx, 0);
				root_node_id = NodeID.sFromNodeIndex(root_idx);
			}
		}
		else
		{
			// Empty tree, create root node
			uint32 root_idx = AllocateNode(false);
			root_node_id = NodeID.sFromNodeIndex(root_idx);
		}

		// Delete temporary data
		// delete [] node_ids;

		outUpdateState.mRootNodeID = root_node_id;
	}

	public void UpdateFinalize(BodyVector inBodies, List<Tracking> inTracking, in UpdateState inUpdateState)
	{
		// Tree building is complete, now we switch the old with the new tree
		uint32 new_root_idx = Volatile.Read(ref mRootNodeIndex) ^ 1;
		ref RootNode new_root_node = ref mRootNode[(int)new_root_idx];
		{
			// Note: We don't need to lock here as the old tree stays available so any queries
			// that use it can continue using it until DiscardOldTree is called. This slot
			// should be empty and unused at this moment.
			JPH.Assert(Volatile.Read(ref new_root_node.mIndex) == cInvalidNodeIndex);
			Volatile.Write(ref new_root_node.mIndex, inUpdateState.mRootNodeID.GetNodeIndex());
		}

		// All queries that start from now on will use this new tree
		Volatile.Write(ref mRootNodeIndex, new_root_idx);


#if DEBUG
		ValidateTree(inBodies, inTracking, Volatile.Read(ref new_root_node.mIndex), Volatile.Read(ref mNumBodies));
#endif
	}

	/// <summary>Temporary data structure to pass information between AddBodiesPrepare and AddBodiesFinalize/Abort</summary>
	public struct AddState
	{
		public AddState() { }

		public NodeID mLeafID = NodeID.sInvalid();
		public AABox mLeafBounds = new AABox();
	}

	/// <summary>
	/// Prepare adding inNumber bodies at ioBodyIDs to the quad tree, returns the state in outState that should be used in AddBodiesFinalize.
	/// This can be done on a background thread without influencing the broadphase.
	/// ioBodyIDs may be shuffled around by this function.
	/// </summary>
	public void AddBodiesPrepare(BodyVector inBodies, List<Tracking> ioTracking, Span<BodyID> ioBodyIDs, out AddState outState)
	{
		// Assert sane input
		JPH.Assert(!ioBodyIDs.IsEmpty);
		JPH.Assert(ioBodyIDs.Length > 0);

#if JPH_ENABLE_ASSERTS
		// Below we just cast the body ID's to node ID's, check here that that is valid
		for (int b = 0, b_end = ioBodyIDs.Length; b < b_end; ++b)
			NodeID.sFromBodyID(ioBodyIDs[b]);
#endif

		// Build subtree for the new bodies, note that we mark all nodes as 'not changed'
		// so they will stay together as a batch and will make the tree rebuild cheaper
		outState = new AddState();
		outState.mLeafID = BuildTree(inBodies, ioTracking, MemoryMarshal.Cast<BodyID, NodeID>(ioBodyIDs), 0, out outState.mLeafBounds);

#if DEBUG
		if (outState.mLeafID.IsNode())
			ValidateTree(inBodies, ioTracking, outState.mLeafID.GetNodeIndex(), (uint32)ioBodyIDs.Length);
#endif
	}

	/// <summary>Finalize adding bodies to the quadtree, supply the same number of bodies as in AddBodiesPrepare.</summary>
	public void AddBodiesFinalize(List<Tracking> ioTracking, int inNumberBodies, in AddState inState)
	{
		// Assert sane input
		JPH.Assert(inNumberBodies > 0);

		// Mark tree dirty
		Volatile.Write(ref mIsDirty, true);

		// Get the current root node
		ref RootNode root_node = ref GetCurrentRoot();

		for (;;)
		{
			// Check if we can insert the body in the root
			if (TryInsertLeaf(ioTracking, (int)Volatile.Read(ref root_node.mIndex), inState.mLeafID, inState.mLeafBounds, inNumberBodies))
				return;

			// Check if we can create a new root
			if (TryCreateNewRoot(ioTracking, ref root_node.mIndex, inState.mLeafID, inState.mLeafBounds, inNumberBodies))
				return;
		}
	}

	/// <summary>
	/// Abort adding bodies to the quadtree, supply the same bodies and state as in AddBodiesPrepare.
	/// This can be done on a background thread without influencing the broadphase.
	/// </summary>
	public void AddBodiesAbort(List<Tracking> ioTracking, in AddState inState)
	{
		// Collect all bodies
		FixedSizeFreeList<Node>.Batch free_batch = new FixedSizeFreeList<Node>.Batch();
		Span<NodeID> node_stack = stackalloc NodeID[cStackSize];
		node_stack[0] = inState.mLeafID;
		JPH.Assert(node_stack[0].IsValid());
		int top = 0;
		do
		{
			// Check if node is a body
			NodeID child_node_id = node_stack[top];
			if (child_node_id.IsBody())
			{
				// Reset location of body
				sInvalidateBodyLocation(ioTracking, child_node_id.GetBodyID());
			}
			else
			{
				// Process normal node
				uint32 node_idx = child_node_id.GetNodeIndex();
				ref readonly Node node = ref mAllocator.Get(node_idx);
				foreach (NodeID sub_child_node_id in node.mChildNodeID)
					if (sub_child_node_id.IsValid())
					{
						JPH.Assert(top < cStackSize);
						node_stack[top] = sub_child_node_id;
						top++;
					}

				// Mark it to be freed
				mAllocator.AddObjectToBatch(ref free_batch, node_idx);
			}
			--top;
		}
		while (top >= 0);

		// Now free all nodes as a single batch
		mAllocator.DestructObjectBatch(ref free_batch);
	}

	/// <summary>Remove inNumber bodies in ioBodyIDs from the quadtree.</summary>
	public void RemoveBodies(BodyVector inBodies, List<Tracking> ioTracking, ReadOnlySpan<BodyID> ioBodyIDs)
	{
		// Assert sane input
		JPH.Assert(!ioBodyIDs.IsEmpty);
		JPH.Assert(ioBodyIDs.Length > 0);

		// Mark tree dirty
		Volatile.Write(ref mIsDirty, true);

		for (int cur = 0, end = ioBodyIDs.Length; cur < end; ++cur)
		{
			// Check if BodyID is correct
			JPH.Assert(inBodies[(int)ioBodyIDs[cur].GetIndex()].GetID() == ioBodyIDs[cur], "Provided BodyID doesn't match BodyID in body manager");

			// Get location of body
			uint32 node_idx, child_idx;
			GetBodyLocation(ioTracking, ioBodyIDs[cur], out node_idx, out child_idx);

			// First we reset our internal bookkeeping
			sInvalidateBodyLocation(ioTracking, ioBodyIDs[cur]);

			// Then we make the bounding box invalid, no queries can find this node anymore
			ref Node node = ref mAllocator.Get(node_idx);
			node.InvalidateChildBounds((int)child_idx);

			// Finally we reset the child id, this makes the node available for adds again
			node.mChildNodeID[(int)child_idx] = NodeID.sInvalid();

			// We don't need to bubble up our bounding box changes to our parents since we never make volumes smaller, only bigger
			// But we do need to mark the nodes as changed so that the tree can be rebuilt
			MarkNodeAndParentsChanged(node_idx);
		}

		Interlocked.Add(ref mNumBodies, (uint32)(-ioBodyIDs.Length));
	}

	/// <summary>Call whenever the aabb of a body changes.</summary>
	public void NotifyBodiesAABBChanged(BodyVector inBodies, List<Tracking> inTracking, ReadOnlySpan<BodyID> ioBodyIDs)
	{
		// Assert sane input
		JPH.Assert(!ioBodyIDs.IsEmpty);
		JPH.Assert(ioBodyIDs.Length > 0);

		for (int cur = 0, end = ioBodyIDs.Length; cur < end; ++cur)
		{
			// Check if BodyID is correct
			Body body = inBodies[(int)ioBodyIDs[cur].GetIndex()];
			JPH.Assert(body.GetID() == ioBodyIDs[cur], "Provided BodyID doesn't match BodyID in body manager");

			// Get the new bounding box
			ref readonly AABox new_bounds = ref body.GetWorldSpaceBounds();

			// Get location of body
			uint32 node_idx, child_idx;
			GetBodyLocation(inTracking, ioBodyIDs[cur], out node_idx, out child_idx);

			// Widen bounds for node
			ref Node node = ref mAllocator.Get(node_idx);
			if (node.EncapsulateChildBounds((int)child_idx, new_bounds))
			{
				// Mark tree dirty
				Volatile.Write(ref mIsDirty, true);

				// If bounds changed, widen the bounds for our parents too
				WidenAndMarkNodeAndParentsChanged(node_idx, new_bounds);
			}
		}
	}

	private ref struct CastRay_Visitor : IQuadTreeVisitor
	{
		/// <summary>Constructor</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		// Perf: Init on a default visitor (a constructor call leaves a copy), and the fraction stack starts on the caller's stack as in the source (STLLocalAllocator) instead of renting from the array pool
		public void Init(in RayCast inRay, RayCastBodyCollector ioCollector, Span<float> inFractionBuffer)
		{
			mOrigin = inRay.mOrigin;
			mInvDirection = new RayInvDirection(inRay.mDirection);
			mCollector = ioCollector;
			mFractionStack = new LocalList<float>(inFractionBuffer);
			mFractionStack.ResizeUninitialized(cStackSize); // Perf: the source's resize of floats leaves them uninitialised; entries are written before they are read
			mFractionStack[0] = -1;
		}

		// Releases mFractionStack, which C++ does in the implicit destructor
		public void Dispose()
		{
			mFractionStack.Dispose();
		}

		/// <summary>Returns true if further processing of the tree should be aborted</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mCollector.ShouldEarlyOut();
		}

		/// <summary>Returns true if this node / body should be visited, false if no hit can be generated</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int inStackTop)
		{
			return mFractionStack[inStackTop] < mCollector.GetEarlyOutFraction();
		}

		/// <summary>Visit nodes, returns number of hits found and sorts ioChildNodeIDs so that they are at the beginning of the vector.</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public int VisitNodes(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ, ref UVec4 ioChildNodeIDs, int inStackTop)
		{
			// Test the ray against 4 bounding boxes
			Vec4 fraction = RayAABox4(mOrigin, mInvDirection, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ);

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(fraction, mCollector.GetEarlyOutFraction(), ref ioChildNodeIDs, mFractionStack.AsSpan().Slice(inStackTop, 4));
		}

		/// <summary>Visit a body, returns false if the algorithm should terminate because no hits can be generated anymore</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitBody(in BodyID inBodyID, int inStackTop)
		{
			// Store potential hit with body
			BroadPhaseCastResult result = new BroadPhaseCastResult { mBodyID = inBodyID, mFraction = mFractionStack[inStackTop] };
			mCollector.AddHit(result);
		}

		/// <summary>Called when the stack is resized, this allows us to resize the fraction stack to match the new stack size</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void OnStackResized(size_t inNewStackSize)
		{
			mFractionStack.Resize((int)inNewStackSize);
		}

		private Vec3 mOrigin;
		private RayInvDirection mInvDirection;
		private RayCastBodyCollector mCollector;
		private LocalList<float> mFractionStack;
	}

	/// <summary>Cast a ray and get the intersecting bodies in ioCollector.</summary>
	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: the source's stacks are uninitialised
	public void CastRay(in RayCast inRay, RayCastBodyCollector ioCollector, ObjectLayerFilter inObjectLayerFilter, List<Tracking> inTracking)
	{
		scoped CastRay_Visitor visitor = default;
		visitor.Init(inRay, ioCollector, stackalloc float[cStackSize]);
		try
		{
			Span<NodeID> node_stack = stackalloc NodeID[cStackSize];
			WalkTree(inObjectLayerFilter, inTracking, ref visitor, node_stack);
		}
		finally
		{
			visitor.Dispose();
		}
	}

	private ref struct CollideAABox_Visitor : IQuadTreeVisitor
	{
		/// <summary>Constructor</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CollideAABox_Visitor(in AABox inBox, CollideShapeBodyCollector ioCollector)
		{
			mBox = ref inBox;
			mCollector = ioCollector;
		}

		/// <summary>Returns true if further processing of the tree should be aborted</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mCollector.ShouldEarlyOut();
		}

		/// <summary>Returns true if this node / body should be visited, false if no hit can be generated</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int inStackTop)
		{
			return true;
		}

		/// <summary>Visit nodes, returns number of hits found and sorts ioChildNodeIDs so that they are at the beginning of the vector.</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int VisitNodes(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ, ref UVec4 ioChildNodeIDs, int inStackTop)
		{
			// Test the box vs 4 boxes
			UVec4 hitting = AABox4VsBox(mBox, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ);
			return CountAndSortTrues(hitting, ref ioChildNodeIDs);
		}

		/// <summary>Visit a body, returns false if the algorithm should terminate because no hits can be generated anymore</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitBody(in BodyID inBodyID, int inStackTop)
		{
			// Store potential hit with body
			mCollector.AddHit(inBodyID);
		}

		/// <summary>Called when the stack is resized</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void OnStackResized(size_t inNewStackSize)
		{
			// Nothing to do
		}

		private readonly ref readonly AABox mBox;
		private CollideShapeBodyCollector mCollector;
	}

	/// <summary>Get bodies intersecting with inBox in ioCollector</summary>
	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: the source's stacks are uninitialised
	public void CollideAABox(in AABox inBox, CollideShapeBodyCollector ioCollector, ObjectLayerFilter inObjectLayerFilter, List<Tracking> inTracking)
	{
		var visitor = new CollideAABox_Visitor(inBox, ioCollector);
		Span<NodeID> node_stack = stackalloc NodeID[cStackSize];
		WalkTree(inObjectLayerFilter, inTracking, ref visitor, node_stack);
	}

	private struct CollideSphere_Visitor : IQuadTreeVisitor
	{
		/// <summary>Constructor</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CollideSphere_Visitor(Vec3Arg inCenter, float inRadius, CollideShapeBodyCollector ioCollector)
		{
			mCenterX = inCenter.SplatX();
			mCenterY = inCenter.SplatY();
			mCenterZ = inCenter.SplatZ();
			mRadiusSq = Vec4.sReplicate(Square(inRadius));
			mCollector = ioCollector;
		}

		/// <summary>Returns true if further processing of the tree should be aborted</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mCollector.ShouldEarlyOut();
		}

		/// <summary>Returns true if this node / body should be visited, false if no hit can be generated</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int inStackTop)
		{
			return true;
		}

		/// <summary>Visit nodes, returns number of hits found and sorts ioChildNodeIDs so that they are at the beginning of the vector.</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int VisitNodes(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ, ref UVec4 ioChildNodeIDs, int inStackTop)
		{
			// Test 4 boxes vs sphere
			UVec4 hitting = AABox4VsSphere(mCenterX, mCenterY, mCenterZ, mRadiusSq, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ);
			return CountAndSortTrues(hitting, ref ioChildNodeIDs);
		}

		/// <summary>Visit a body, returns false if the algorithm should terminate because no hits can be generated anymore</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitBody(in BodyID inBodyID, int inStackTop)
		{
			// Store potential hit with body
			mCollector.AddHit(inBodyID);
		}

		/// <summary>Called when the stack is resized</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void OnStackResized(size_t inNewStackSize)
		{
			// Nothing to do
		}

		private Vec4 mCenterX;
		private Vec4 mCenterY;
		private Vec4 mCenterZ;
		private Vec4 mRadiusSq;
		private CollideShapeBodyCollector mCollector;
	}

	/// <summary>Get bodies intersecting with a sphere in ioCollector</summary>
	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: the source's stacks are uninitialised
	public void CollideSphere(Vec3Arg inCenter, float inRadius, CollideShapeBodyCollector ioCollector, ObjectLayerFilter inObjectLayerFilter, List<Tracking> inTracking)
	{
		var visitor = new CollideSphere_Visitor(inCenter, inRadius, ioCollector);
		Span<NodeID> node_stack = stackalloc NodeID[cStackSize];
		WalkTree(inObjectLayerFilter, inTracking, ref visitor, node_stack);
	}

	private struct CollidePoint_Visitor : IQuadTreeVisitor
	{
		/// <summary>Constructor</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CollidePoint_Visitor(Vec3Arg inPoint, CollideShapeBodyCollector ioCollector)
		{
			mPoint = inPoint;
			mCollector = ioCollector;
		}

		/// <summary>Returns true if further processing of the tree should be aborted</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mCollector.ShouldEarlyOut();
		}

		/// <summary>Returns true if this node / body should be visited, false if no hit can be generated</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int inStackTop)
		{
			return true;
		}

		/// <summary>Visit nodes, returns number of hits found and sorts ioChildNodeIDs so that they are at the beginning of the vector.</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int VisitNodes(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ, ref UVec4 ioChildNodeIDs, int inStackTop)
		{
			// Test if point overlaps with box
			UVec4 hitting = AABox4VsPoint(mPoint, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ);
			return CountAndSortTrues(hitting, ref ioChildNodeIDs);
		}

		/// <summary>Visit a body, returns false if the algorithm should terminate because no hits can be generated anymore</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitBody(in BodyID inBodyID, int inStackTop)
		{
			// Store potential hit with body
			mCollector.AddHit(inBodyID);
		}

		/// <summary>Called when the stack is resized</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void OnStackResized(size_t inNewStackSize)
		{
			// Nothing to do
		}

		private Vec3 mPoint;
		private CollideShapeBodyCollector mCollector;
	}

	/// <summary>Get bodies intersecting with a point and any hits to ioCollector</summary>
	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: the source's stacks are uninitialised
	public void CollidePoint(Vec3Arg inPoint, CollideShapeBodyCollector ioCollector, ObjectLayerFilter inObjectLayerFilter, List<Tracking> inTracking)
	{
		var visitor = new CollidePoint_Visitor(inPoint, ioCollector);
		Span<NodeID> node_stack = stackalloc NodeID[cStackSize];
		WalkTree(inObjectLayerFilter, inTracking, ref visitor, node_stack);
	}

	private struct CollideOrientedBox_Visitor : IQuadTreeVisitor
	{
		/// <summary>Constructor</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CollideOrientedBox_Visitor(in OrientedBox inBox, CollideShapeBodyCollector ioCollector)
		{
			mBox = inBox;
			mCollector = ioCollector;
		}

		/// <summary>Returns true if further processing of the tree should be aborted</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mCollector.ShouldEarlyOut();
		}

		/// <summary>Returns true if this node / body should be visited, false if no hit can be generated</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int inStackTop)
		{
			return true;
		}

		/// <summary>Visit nodes, returns number of hits found and sorts ioChildNodeIDs so that they are at the beginning of the vector.</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int VisitNodes(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ, ref UVec4 ioChildNodeIDs, int inStackTop)
		{
			// Test if point overlaps with box
			UVec4 hitting = AABox4VsBox(mBox, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ);
			return CountAndSortTrues(hitting, ref ioChildNodeIDs);
		}

		/// <summary>Visit a body, returns false if the algorithm should terminate because no hits can be generated anymore</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitBody(in BodyID inBodyID, int inStackTop)
		{
			// Store potential hit with body
			mCollector.AddHit(inBodyID);
		}

		/// <summary>Called when the stack is resized</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void OnStackResized(size_t inNewStackSize)
		{
			// Nothing to do
		}

		private OrientedBox mBox;
		private CollideShapeBodyCollector mCollector;
	}

	/// <summary>Get bodies intersecting with an oriented box and any hits to ioCollector</summary>
	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: the source's stacks are uninitialised
	public void CollideOrientedBox(in OrientedBox inBox, CollideShapeBodyCollector ioCollector, ObjectLayerFilter inObjectLayerFilter, List<Tracking> inTracking)
	{
		var visitor = new CollideOrientedBox_Visitor(inBox, ioCollector);
		Span<NodeID> node_stack = stackalloc NodeID[cStackSize];
		WalkTree(inObjectLayerFilter, inTracking, ref visitor, node_stack);
	}

	private ref struct CastAABox_Visitor : IQuadTreeVisitor
	{
		/// <summary>Constructor</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CastAABox_Visitor(in AABoxCast inBox, CastShapeBodyCollector ioCollector, Span<float> inFractionBuffer)
		{
			mOrigin = inBox.mBox.GetCenter();
			mExtent = inBox.mBox.GetExtent();
			mInvDirection = new RayInvDirection(inBox.mDirection);
			mCollector = ioCollector;
			// Port: the fraction stack lives on the caller's stackalloc (the source's fixed array) instead of ArrayPool, which costs a thread-static lookup per cast
			mFractionStack = new LocalList<float>(inFractionBuffer);
			mFractionStack.ResizeUninitialized(cStackSize); // Perf: the source's resize of floats leaves them uninitialised; entries are written before they are read
			mFractionStack[0] = -1;
		}

		// Releases mFractionStack, which C++ does in the implicit destructor
		public void Dispose()
		{
			mFractionStack.Dispose();
		}

		/// <summary>Returns true if further processing of the tree should be aborted</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mCollector.ShouldEarlyOut();
		}

		/// <summary>Returns true if this node / body should be visited, false if no hit can be generated</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int inStackTop)
		{
			return mFractionStack[inStackTop] < mCollector.GetPositiveEarlyOutFraction();
		}

		/// <summary>Visit nodes, returns number of hits found and sorts ioChildNodeIDs so that they are at the beginning of the vector.</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public int VisitNodes(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ, ref UVec4 ioChildNodeIDs, int inStackTop)
		{
			// Enlarge them by the casted aabox extents
			Vec4 bounds_min_x = inBoundsMinX, bounds_min_y = inBoundsMinY, bounds_min_z = inBoundsMinZ, bounds_max_x = inBoundsMaxX, bounds_max_y = inBoundsMaxY, bounds_max_z = inBoundsMaxZ;
			AABox4EnlargeWithExtent(mExtent, ref bounds_min_x, ref bounds_min_y, ref bounds_min_z, ref bounds_max_x, ref bounds_max_y, ref bounds_max_z);

			// Test 4 children
			Vec4 fraction = RayAABox4(mOrigin, mInvDirection, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(fraction, mCollector.GetPositiveEarlyOutFraction(), ref ioChildNodeIDs, mFractionStack.AsSpan().Slice(inStackTop, 4));
		}

		/// <summary>Visit a body, returns false if the algorithm should terminate because no hits can be generated anymore</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitBody(in BodyID inBodyID, int inStackTop)
		{
			// Store potential hit with body
			BroadPhaseCastResult result = new BroadPhaseCastResult { mBodyID = inBodyID, mFraction = mFractionStack[inStackTop] };
			mCollector.AddHit(result);
		}

		/// <summary>Called when the stack is resized, this allows us to resize the fraction stack to match the new stack size</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void OnStackResized(size_t inNewStackSize)
		{
			mFractionStack.Resize((int)inNewStackSize);
		}

		private Vec3 mOrigin;
		private Vec3 mExtent;
		private RayInvDirection mInvDirection;
		private CastShapeBodyCollector mCollector;
		private LocalList<float> mFractionStack;
	}

	/// <summary>Cast a box and get intersecting bodies in ioCollector</summary>
	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: the source's stacks are uninitialised
	public void CastAABox(in AABoxCast inBox, CastShapeBodyCollector ioCollector, ObjectLayerFilter inObjectLayerFilter, List<Tracking> inTracking)
	{
		Span<float> fraction_buffer = stackalloc float[cStackSize];
		var visitor = new CastAABox_Visitor(inBox, ioCollector, fraction_buffer);
		try
		{
			Span<NodeID> node_stack = stackalloc NodeID[cStackSize];
			WalkTree(inObjectLayerFilter, inTracking, ref visitor, node_stack);
		}
		finally
		{
			visitor.Dispose();
		}
	}

	/// <summary>Find all colliding pairs between dynamic bodies, calls ioPairCollector for every pair found</summary>
	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: the source's node stack is uninitialised
	public void FindCollidingPairs(BodyVector inBodies, ReadOnlySpan<BodyID> inActiveBodies, float inSpeculativeContactDistance, BodyPairCollector ioPairCollector, ObjectLayerPairFilter inObjectLayerPairFilter)
	{
		// Note that we don't lock the tree at this point. We know that the tree is not going to be swapped or deleted while finding collision pairs due to the way the jobs are scheduled in the PhysicsSystem::Update.
		// We double check this at the end of the function.
		ref RootNode root_node = ref GetCurrentRoot();
		JPH.Assert(Volatile.Read(ref root_node.mIndex) != cInvalidNodeIndex);

		// Assert sane input
		JPH.Assert(!inActiveBodies.IsEmpty);
		JPH.Assert(inActiveBodies.Length > 0);

		using var node_stack_array = new LocalList<NodeID>(stackalloc NodeID[cStackSize]);
		// Perf: the source's resize leaves the NodeIDs uninitialised; entries are written before they are read
		node_stack_array.ResizeUninitialized(cStackSize);
		Span<NodeID> node_stack = node_stack_array.AsSpan();

		// Loop over all active bodies
		for (int b1 = 0; b1 < inActiveBodies.Length; ++b1)
		{
			BodyID b1_id = inActiveBodies[b1];
			Body body1 = inBodies[(int)b1_id.GetIndex()];
			JPH.Assert(!body1.IsStatic());


			// Expand the bounding box by the speculative contact distance
			AABox bounds1 = body1.GetWorldSpaceBounds();
			bounds1.ExpandBy(Vec3.sReplicate(inSpeculativeContactDistance));

			// Test each body with the tree
			node_stack[0] = root_node.GetNodeID();
			int top = 0;
			do
			{
				// Check if node is a body
				NodeID child_node_id = node_stack[top];
				if (child_node_id.IsBody())
				{
					// Don't collide with self
					BodyID b2_id = child_node_id.GetBodyID();
					if (b1_id != b2_id)
					{
						// Collision between dynamic pairs need to be picked up only once
						Body body2 = inBodies[(int)b2_id.GetIndex()];
						if (inObjectLayerPairFilter.ShouldCollide(body1.GetObjectLayer(), body2.GetObjectLayer())
							&& Body.sFindCollidingPairsCanCollide(body1, body2)
							&& bounds1.Overlaps(body2.GetWorldSpaceBounds())) // In the broadphase we widen the bounding box when a body moves, do a final check to see if the bounding boxes actually overlap
						{
							// Store potential hit between bodies
							ioPairCollector.AddHit(new BodyPair(b1_id, b2_id));
						}
					}
				}
				else if (child_node_id.IsValid())
				{
					// Process normal node
					ref readonly Node node = ref mAllocator.Get(child_node_id.GetNodeIndex());
					// JPH_ASSERT(IsAligned(&node, JPH_CACHE_LINE_SIZE)); (no C# form: managed references have no address to align)

					// Get bounds of 4 children
					Vec4 bounds_minx, bounds_miny, bounds_minz, bounds_maxx, bounds_maxy, bounds_maxz;
					node.LoadChildBounds(out bounds_minx, out bounds_miny, out bounds_minz, out bounds_maxx, out bounds_maxy, out bounds_maxz);

					// Test overlap
					UVec4 overlap = AABox4VsBox(bounds1, bounds_minx, bounds_miny, bounds_minz, bounds_maxx, bounds_maxy, bounds_maxz);
					int num_results = overlap.CountTrues();
					if (num_results > 0)
					{
						// Load ids for 4 children
						UVec4 child_ids = node.LoadChildNodeIDs();

						// Sort so that overlaps are first
						child_ids = UVec4.sSort4True(overlap, child_ids);

						// Ensure there is space on the stack (falls back to heap if there isn't)
						if (top + 4 >= node_stack_array.Count)
						{
							sQuadTreePerformanceWarning();
							node_stack_array.Resize(node_stack_array.Count << 1);
							node_stack = node_stack_array.AsSpan();
						}

						// Push them onto the stack
						child_ids.StoreInt4(MemoryMarshal.Cast<NodeID, uint32>(node_stack.Slice(top, 4)));
						top += num_results;
					}
				}
				--top;
			}
			while (top >= 0);

		}

		// Test that the root node was not swapped while finding collision pairs.
		// This would mean that UpdateFinalize/DiscardOldTree ran during collision detection which should not be possible due to the way the jobs are scheduled.
		JPH.Assert(Volatile.Read(ref root_node.mIndex) != cInvalidNodeIndex);
		JPH.Assert(Unsafe.AreSame(ref root_node, ref GetCurrentRoot()));
	}


	/// <summary>Constants</summary>
	private const uint32 cInvalidNodeIndex = 0xffffffff; // Value used to indicate node index is invalid
	/// <summary>Invalid bounding box using cLargeFloat</summary>
	private static readonly AABox cInvalidBounds = new AABox(Vec3.sReplicate(cLargeFloat), Vec3.sReplicate(-cLargeFloat));

	/// <summary>We alternate between two trees in order to let collision queries complete in parallel to adding/removing objects to the tree</summary>
	private struct RootNode
	{
		public RootNode() { }

		/// <summary>Get the ID of the root node</summary>
		public readonly NodeID GetNodeID() { return NodeID.sFromNodeIndex(Volatile.Read(in mIndex)); }

		/// <summary>Index of the root node of the tree (this is always a node, never a body id)</summary>
		public uint32 mIndex = cInvalidNodeIndex; // atomic<uint32>
	}

#if JPH_ENABLE_ASSERTS
	private static bool sQuadTreePerformanceWarning_triggered_report = false; // atomic<bool>
#endif

	private static void sQuadTreePerformanceWarning()
	{
#if JPH_ENABLE_ASSERTS
		bool expected = false;
		if (PortAtomic.CompareExchange(ref sQuadTreePerformanceWarning_triggered_report, ref expected, true))
			Trace("QuadTree: Performance warning: Stack full!\n" +
				"This must be a very deep tree. Are you batch adding bodies through BodyInterface::AddBodiesPrepare/AddBodiesFinalize?\n" +
				"If you add lots of bodies through BodyInterface::AddBody you may need to call PhysicsSystem::OptimizeBroadPhase to rebuild the tree.");
#endif
	}

	/// <summary>Caches location of body inBodyID in the tracker, body can be found in mNodes[inNodeIdx].mChildNodeID[inChildIdx]</summary>
	private void GetBodyLocation(List<Tracking> inTracking, BodyID inBodyID, out uint32 outNodeIdx, out uint32 outChildIdx)
	{
		uint32 body_location = Volatile.Read(ref CollectionsMarshal.AsSpan(inTracking)[(int)inBodyID.GetIndex()].mBodyLocation);
		JPH.Assert(body_location != Tracking.cInvalidBodyLocation);
		outNodeIdx = body_location & 0x3fffffff;
		outChildIdx = body_location >> 30;
		JPH.Assert(mAllocator.Get(outNodeIdx).mChildNodeID[(int)outChildIdx] == inBodyID, "Make sure that the body is in the node where it should be");
	}

	private void SetBodyLocation(List<Tracking> ioTracking, BodyID inBodyID, uint32 inNodeIdx, uint32 inChildIdx)
	{
		JPH.Assert(inNodeIdx <= 0x3fffffff);
		JPH.Assert(inChildIdx < 4);
		JPH.Assert(mAllocator.Get(inNodeIdx).mChildNodeID[(int)inChildIdx] == inBodyID, "Make sure that the body is in the node where it should be");
		Volatile.Write(ref CollectionsMarshal.AsSpan(ioTracking)[(int)inBodyID.GetIndex()].mBodyLocation, inNodeIdx + (inChildIdx << 30));

#if JPH_ENABLE_ASSERTS
		uint32 v1, v2;
		GetBodyLocation(ioTracking, inBodyID, out v1, out v2);
		JPH.Assert(v1 == inNodeIdx);
		JPH.Assert(v2 == inChildIdx);
#endif
	}

	private static void sInvalidateBodyLocation(List<Tracking> ioTracking, BodyID inBodyID)
	{
		Volatile.Write(ref CollectionsMarshal.AsSpan(ioTracking)[(int)inBodyID.GetIndex()].mBodyLocation, Tracking.cInvalidBodyLocation);
	}

	/// <summary>Get the current root of the tree</summary>
	// JPH_INLINE const RootNode &	GetCurrentRoot() const				{ return mRootNode[mRootNodeIndex]; }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private ref RootNode GetCurrentRoot() { return ref mRootNode[(int)Volatile.Read(ref mRootNodeIndex)]; }

	/// <summary>Depending on if inNodeID is a body or tree node return the bounding box</summary>
	private AABox GetNodeOrBodyBounds(BodyVector inBodies, NodeID inNodeID)
	{
		if (inNodeID.IsNode())
		{
			// It is a node
			uint32 node_idx = inNodeID.GetNodeIndex();
			ref readonly Node node = ref mAllocator.Get(node_idx);

			AABox bounds = new AABox();
			node.GetNodeBounds(out bounds);
			return bounds;
		}
		else
		{
			// It is a body
			return inBodies[(int)inNodeID.GetBodyID().GetIndex()].GetWorldSpaceBounds();
		}
	}

	/// <summary>Mark node and all of its parents as changed</summary>
	private void MarkNodeAndParentsChanged(uint32 inNodeIndex)
	{
		uint32 node_idx = inNodeIndex;

		do
		{
			// If node has changed, parent will be too
			ref Node node = ref mAllocator.Get(node_idx);
			if (Volatile.Read(ref node.mIsChanged) != 0)
				break;

			// Mark node as changed
			Volatile.Write(ref node.mIsChanged, 1);

			// Get our parent
			node_idx = Volatile.Read(ref node.mParentNodeIndex);
		}
		while (node_idx != cInvalidNodeIndex);
	}

	/// <summary>Widen parent bounds of node inNodeIndex to encapsulate inNewBounds, also mark node and all of its parents as changed</summary>
	private void WidenAndMarkNodeAndParentsChanged(uint32 inNodeIndex, in AABox inNewBounds)
	{
		uint32 node_idx = inNodeIndex;

		for (;;)
		{
			// Mark node as changed
			ref Node node = ref mAllocator.Get(node_idx);
			Volatile.Write(ref node.mIsChanged, 1);

			// Get our parent
			uint32 parent_idx = Volatile.Read(ref node.mParentNodeIndex);
			if (parent_idx == cInvalidNodeIndex)
				break;

			// Find which child of the parent we're in
			ref Node parent_node = ref mAllocator.Get(parent_idx);
			NodeID node_id = NodeID.sFromNodeIndex(node_idx);
			int child_idx = -1;
			for (int i = 0; i < 4; ++i)
				if (parent_node.mChildNodeID[i] == node_id)
				{
					// Found one, set the node index and child index and update the bounding box too
					child_idx = i;
					break;
				}
			JPH.Assert(child_idx != -1, "Nodes don't get removed from the tree, we must have found it");

			// To avoid any race conditions with other threads we only enlarge bounding boxes
			if (!parent_node.EncapsulateChildBounds(child_idx, inNewBounds))
			{
				// No changes to bounding box, only marking as changed remains to be done
				if (Volatile.Read(ref parent_node.mIsChanged) == 0)
					MarkNodeAndParentsChanged(parent_idx);
				break;
			}

			// Update node index
			node_idx = parent_idx;
		}
	}

	/// <summary>Allocate a new node</summary>
	private uint32 AllocateNode(bool inIsChanged)
	{
		uint32 index = mAllocator.ConstructObject(new Node(inIsChanged));
		if (index == FixedSizeFreeList<Node>.cInvalidObjectIndex)
		{
			// If you're running out of nodes, you're most likely adding too many individual bodies to the tree.
			// Because of the lock free nature of this tree, any individual body is added to the root of the tree.
			// This means that if you add a lot of bodies individually, you will end up with a very deep tree and you'll be
			// using a lot more nodes than you would if you added them in batches.
			// Please look at BodyInterface::AddBodiesPrepare/AddBodiesFinalize.
			//
			// If you have created a wrapper around Jolt then a possible solution is to activate a mode during loading
			// that queues up any bodies that need to be added. When loading is done, insert all of them as a single batch.
			// This could be implemented as a 'start batching' / 'end batching' call to switch in and out of that mode.
			// The rest of the code can then just use the regular 'add single body' call on your wrapper and doesn't need to know
			// if this mode is active or not.
			//
			// Calling PhysicsSystem::Update or PhysicsSystem::OptimizeBroadPhase will perform maintenance
			// on the tree and will make it efficient again. If you're not calling these functions and are adding a lot of bodies
			// you could still be running out of nodes because the tree is not being maintained. If your application is paused,
			// consider still calling PhysicsSystem::Update with a delta time of 0 to keep the tree in good shape.
			//
			// The number of nodes that is allocated is related to the max number of bodies that is passed in PhysicsSystem::Init.
			// For normal situations there are plenty of nodes available. If all else fails, you can increase the number of nodes
			// by increasing the maximum number of bodies.
			Trace("QuadTree: Out of nodes!");
			Environment.FailFast("QuadTree: Out of nodes!");
		}
		return index;
	}

	/// <summary>Try to insert a new leaf to the tree at inNodeIndex</summary>
	private bool TryInsertLeaf(List<Tracking> ioTracking, int inNodeIndex, NodeID inLeafID, in AABox inLeafBounds, int inLeafNumBodies)
	{
		// Tentatively assign the node as parent
		bool leaf_is_node = inLeafID.IsNode();
		if (leaf_is_node)
		{
			uint32 leaf_idx = inLeafID.GetNodeIndex();
			Volatile.Write(ref mAllocator.Get(leaf_idx).mParentNodeIndex, (uint32)inNodeIndex);
		}

		// Fetch node that we're adding to
		ref Node node = ref mAllocator.Get((uint32)inNodeIndex);

		// Find an empty child
		for (uint32 child_idx = 0; child_idx < 4; ++child_idx)
			if (node.mChildNodeID[(int)child_idx].CompareExchange(NodeID.sInvalid(), inLeafID)) // Check if we can claim it
			{
				// We managed to add it to the node

				// If leaf was a body, we need to update its bookkeeping
				if (!leaf_is_node)
					SetBodyLocation(ioTracking, inLeafID.GetBodyID(), (uint32)inNodeIndex, child_idx);

				// Now set the bounding box making the child valid for queries
				node.SetChildBounds((int)child_idx, inLeafBounds);

				// Widen the bounds for our parents too
				WidenAndMarkNodeAndParentsChanged((uint32)inNodeIndex, inLeafBounds);

				// Update body counter
				Interlocked.Add(ref mNumBodies, (uint32)inLeafNumBodies);

				// And we're done
				return true;
			}

		return false;
	}

	/// <summary>Try to replace the existing root with a new root that contains both the existing root and the new leaf</summary>
	private bool TryCreateNewRoot(List<Tracking> ioTracking, ref uint32 ioRootNodeIndex, NodeID inLeafID, in AABox inLeafBounds, int inLeafNumBodies)
	{
		// Fetch old root
		uint32 root_idx = Volatile.Read(ref ioRootNodeIndex);
		ref Node root = ref mAllocator.Get(root_idx);

		// Create new root, mark this new root as changed as we're not creating a very efficient tree at this point
		uint32 new_root_idx = AllocateNode(true);
		ref Node new_root = ref mAllocator.Get(new_root_idx);

		// First child is current root, note that since the tree may be modified concurrently we cannot assume that the bounds of our child will be correct so we set a very large bounding box
		new_root.mChildNodeID[0] = NodeID.sFromNodeIndex(root_idx);
		new_root.SetChildBounds(0, new AABox(Vec3.sReplicate(-cLargeFloat), Vec3.sReplicate(cLargeFloat)));

		// Second child is new leaf
		new_root.mChildNodeID[1] = inLeafID;
		new_root.SetChildBounds(1, inLeafBounds);

		// Tentatively assign new root as parent
		bool leaf_is_node = inLeafID.IsNode();
		if (leaf_is_node)
		{
			uint32 leaf_idx = inLeafID.GetNodeIndex();
			Volatile.Write(ref mAllocator.Get(leaf_idx).mParentNodeIndex, new_root_idx);
		}

		// Try to swap it
		if (PortAtomic.CompareExchange(ref ioRootNodeIndex, ref root_idx, new_root_idx))
		{
			// We managed to set the new root

			// If leaf was a body, we need to update its bookkeeping
			if (!leaf_is_node)
				SetBodyLocation(ioTracking, inLeafID.GetBodyID(), new_root_idx, 1);

			// Store parent node for old root
			Volatile.Write(ref root.mParentNodeIndex, new_root_idx);

			// Update body counter
			Interlocked.Add(ref mNumBodies, (uint32)inLeafNumBodies);

			// And we're done
			return true;
		}

		// Failed to swap, someone else must have created a new root, try again
		mAllocator.DestructObject(new_root_idx);
		return false;
	}

	/// <summary>Build a tree for ioBodyIDs, returns the NodeID of the root (which will be the ID of a single body if inNumber = 1). All tree levels up to inMaxDepthMarkChanged will be marked as 'changed'.</summary>
	private struct BuildTree_StackEntry
	{
		public uint32 mNodeIdx; // Node index of node that is generated
		public int mChildIdx; // Index of child that we're currently processing
		[InlineArray(5)] public struct mSplit_Array { private int mElement0; }
		public mSplit_Array mSplit; // Indices where the node ID's have been split to form 4 partitions
		public uint32 mDepth; // Depth of this node in the tree
		public Vec3 mNodeBoundsMin; // Bounding box of this node, accumulated while iterating over children
		public Vec3 mNodeBoundsMax;
	}

	private NodeID BuildTree(BodyVector inBodies, List<Tracking> ioTracking, Span<NodeID> ioNodeIDs, uint inMaxDepthMarkChanged, out AABox outBounds)
	{
		// Trivial case: No bodies in tree
		if (ioNodeIDs.Length == 0)
		{
			outBounds = cInvalidBounds;
			return NodeID.sInvalid();
		}

		// Trivial case: When we have 1 body or node, return it
		if (ioNodeIDs.Length == 1)
		{
			if (ioNodeIDs[0].IsNode())
			{
				// When returning an existing node as root, ensure that no parent has been set
				ref Node node = ref mAllocator.Get(ioNodeIDs[0].GetNodeIndex());
				Volatile.Write(ref node.mParentNodeIndex, cInvalidNodeIndex);
			}
			outBounds = GetNodeOrBodyBounds(inBodies, ioNodeIDs[0]);
			return ioNodeIDs[0];
		}

		// Calculate centers of all bodies that are to be inserted
		// Port: the source's centers buffer is uninitialised, every element is written by the loop below before it is read, so the array is not zeroed
		Vec3[] centers = GC.AllocateUninitializedArray<Vec3>(ioNodeIDs.Length);
		// JPH_ASSERT(IsAligned(centers, JPH_VECTOR_ALIGNMENT)); (no C# form: managed references have no address to align)
		int c = 0;
		for (int n = 0, n_end = ioNodeIDs.Length; n < n_end; ++n, ++c)
			centers[c] = GetNodeOrBodyBounds(inBodies, ioNodeIDs[n]).GetCenter();

		// The algorithm is a recursive tree build, but to avoid the call overhead we keep track of a stack here
		// static_assert(sizeof(StackEntry) == 64);
		Span<BuildTree_StackEntry> stack = stackalloc BuildTree_StackEntry[cStackSize / 4]; // We don't process 4 at a time in this loop but 1, so the stack can be 4x as small
		int top = 0;

		// Create root node
		stack[0].mNodeIdx = AllocateNode(inMaxDepthMarkChanged > 0);
		stack[0].mChildIdx = -1;
		stack[0].mDepth = 0;
		stack[0].mNodeBoundsMin = Vec3.sReplicate(cLargeFloat);
		stack[0].mNodeBoundsMax = Vec3.sReplicate(-cLargeFloat);
		sPartition4(ioNodeIDs, centers, 0, ioNodeIDs.Length, stack[0].mSplit);

		for (;;)
		{
			ref BuildTree_StackEntry cur_stack = ref stack[top];

			// Next child
			cur_stack.mChildIdx++;

			// Check if all children processed
			if (cur_stack.mChildIdx >= 4)
			{
				// Terminate if there's nothing left to pop
				if (top <= 0)
					break;

				// Add our bounds to our parents bounds
				ref BuildTree_StackEntry prev_stack = ref stack[top - 1];
				prev_stack.mNodeBoundsMin = Vec3.sMin(prev_stack.mNodeBoundsMin, cur_stack.mNodeBoundsMin);
				prev_stack.mNodeBoundsMax = Vec3.sMax(prev_stack.mNodeBoundsMax, cur_stack.mNodeBoundsMax);

				// Store parent node
				ref Node node = ref mAllocator.Get(cur_stack.mNodeIdx);
				Volatile.Write(ref node.mParentNodeIndex, prev_stack.mNodeIdx);

				// Store this node's properties in the parent node
				ref Node parent_node = ref mAllocator.Get(prev_stack.mNodeIdx);
				parent_node.mChildNodeID[prev_stack.mChildIdx] = NodeID.sFromNodeIndex(cur_stack.mNodeIdx);
				parent_node.SetChildBounds(prev_stack.mChildIdx, new AABox(cur_stack.mNodeBoundsMin, cur_stack.mNodeBoundsMax));

				// Pop entry from stack
				--top;
			}
			else
			{
				// Get low and high index to bodies to process
				int low = cur_stack.mSplit[cur_stack.mChildIdx];
				int high = cur_stack.mSplit[cur_stack.mChildIdx + 1];
				int num_bodies = high - low;

				if (num_bodies == 1)
				{
					// Get body info
					NodeID child_node_id = ioNodeIDs[low];
					AABox bounds = GetNodeOrBodyBounds(inBodies, child_node_id);

					// Update node
					ref Node node = ref mAllocator.Get(cur_stack.mNodeIdx);
					node.mChildNodeID[cur_stack.mChildIdx] = child_node_id;
					node.SetChildBounds(cur_stack.mChildIdx, bounds);

					if (child_node_id.IsNode())
					{
						// Update parent for this node
						ref Node child_node = ref mAllocator.Get(child_node_id.GetNodeIndex());
						Volatile.Write(ref child_node.mParentNodeIndex, cur_stack.mNodeIdx);
					}
					else
					{
						// Set location in tracking
						SetBodyLocation(ioTracking, child_node_id.GetBodyID(), cur_stack.mNodeIdx, (uint32)cur_stack.mChildIdx);
					}

					// Encapsulate bounding box in parent
					cur_stack.mNodeBoundsMin = Vec3.sMin(cur_stack.mNodeBoundsMin, bounds.mMin);
					cur_stack.mNodeBoundsMax = Vec3.sMax(cur_stack.mNodeBoundsMax, bounds.mMax);
				}
				else if (num_bodies > 1)
				{
					// Allocate new node
					ref BuildTree_StackEntry new_stack = ref stack[++top];
					JPH.Assert(top < cStackSize / 4);
					uint32 next_depth = cur_stack.mDepth + 1;
					new_stack.mNodeIdx = AllocateNode(inMaxDepthMarkChanged > next_depth);
					new_stack.mChildIdx = -1;
					new_stack.mDepth = next_depth;
					new_stack.mNodeBoundsMin = Vec3.sReplicate(cLargeFloat);
					new_stack.mNodeBoundsMax = Vec3.sReplicate(-cLargeFloat);
					sPartition4(ioNodeIDs, centers, low, high, new_stack.mSplit);
				}
			}
		}

		// Delete temporary data
		// delete [] centers;

		// Store bounding box of root
		outBounds.mMin = stack[0].mNodeBoundsMin;
		outBounds.mMax = stack[0].mNodeBoundsMax;

		// Return root
		return NodeID.sFromNodeIndex(stack[0].mNodeIdx);
	}

	/// <summary>
	/// Sorts ioNodeIDs spatially into 2 groups. Second groups starts at ioNodeIDs + outMidPoint.
	/// After the function returns ioNodeIDs and ioNodeCenters will be shuffled
	/// </summary>
	private static void sPartition(Span<NodeID> ioNodeIDs, Span<Vec3> ioNodeCenters, int inNumber, out int outMidPoint)
	{
		// Handle trivial case
		if (inNumber <= 4)
		{
			outMidPoint = inNumber / 2;
			return;
		}

		// Port: the source indexes raw pointers; the spans are walked through refs, with their lengths asserted, so there is no bounds check per element
		JPH.Assert(inNumber <= ioNodeIDs.Length && inNumber <= ioNodeCenters.Length);
		ref NodeID node_ids = ref MemoryMarshal.GetReference(ioNodeIDs);
		ref Vec3 node_centers = ref MemoryMarshal.GetReference(ioNodeCenters);

		// Calculate bounding box of box centers
		Vec3 center_min = Vec3.sReplicate(cLargeFloat);
		Vec3 center_max = Vec3.sReplicate(-cLargeFloat);
		// Port: walked with a ref that advances, instead of an index scaled per element
		ref Vec3 c_ptr = ref node_centers;
		for (int c = 0, c_end = inNumber; c < c_end; ++c)
		{
			Vec3 center = c_ptr;
			center_min = Vec3.sMin(center_min, center);
			center_max = Vec3.sMax(center_max, center);
			c_ptr = ref Unsafe.Add(ref c_ptr, 1);
		}

		// Calculate split plane
		int dimension = (center_max - center_min).GetHighestComponentIndex();
		float split = 0.5f * (center_min + center_max)[(uint)dimension];

		// Port: the loops below only read one component, so the base is offset by the dimension once (the source's compiler does the same) and walked with refs that move with the indices
		ref float left = ref Unsafe.Add(ref Unsafe.As<Vec3, float>(ref node_centers), dimension);
		ref float right = ref Unsafe.Add(ref left, (nint)inNumber * 4 - 4); // Element end - 1

		// Divide bodies
		nint start = 0, end = inNumber;
		while (start < end)
		{
			// Search for first element that is on the right hand side of the split plane
			while (start < end && left < split)
			{
				++start;
				left = ref Unsafe.Add(ref left, 4);
			}

			// Search for the first element that is on the left hand side of the split plane
			while (start < end && right >= split)
			{
				--end;
				right = ref Unsafe.Add(ref right, -4);
			}

			if (start < end)
			{
				// Swap the two elements
				ref NodeID id_start = ref Unsafe.Add(ref node_ids, start);
				ref NodeID id_end = ref Unsafe.Add(ref node_ids, end - 1);
				(id_start, id_end) = (id_end, id_start);
				ref Vec3 center_start = ref Unsafe.Add(ref node_centers, start);
				ref Vec3 center_end = ref Unsafe.Add(ref node_centers, end - 1);
				(center_start, center_end) = (center_end, center_start);
				++start;
				left = ref Unsafe.Add(ref left, 4);
				--end;
				right = ref Unsafe.Add(ref right, -4);
			}
		}
		JPH.Assert(start == end);

		if (start > 0 && start < inNumber)
		{
			// Success!
			outMidPoint = (int)start;
		}
		else
		{
			// Failed to divide bodies
			outMidPoint = inNumber / 2;
		}
	}

	/// <summary>
	/// Sorts ioNodeIDs from inBegin to (but excluding) inEnd spatially into 4 groups.
	/// outSplit needs to be 5 ints long, when the function returns each group runs from outSplit[i] to (but excluding) outSplit[i + 1]
	/// After the function returns ioNodeIDs and ioNodeCenters will be shuffled
	/// </summary>
	private static void sPartition4(Span<NodeID> ioNodeIDs, Span<Vec3> ioNodeCenters, int inBegin, int inEnd, Span<int> outSplit)
	{
		Span<NodeID> node_ids = ioNodeIDs.Slice(inBegin);
		Span<Vec3> node_centers = ioNodeCenters.Slice(inBegin);
		int number = inEnd - inBegin;

		// Partition entire range
		sPartition(node_ids, node_centers, number, out outSplit[2]);

		// Partition lower half
		sPartition(node_ids, node_centers, outSplit[2], out outSplit[1]);

		// Partition upper half
		sPartition(node_ids.Slice(outSplit[2]), node_centers.Slice(outSplit[2]), number - outSplit[2], out outSplit[3]);

		// Convert to proper range
		outSplit[0] = inBegin;
		outSplit[1] += inBegin;
		outSplit[2] += inBegin;
		outSplit[3] += outSplit[2];
		outSplit[4] = inEnd;
	}

#if DEBUG
	private struct ValidateTree_StackEntry
	{
		public ValidateTree_StackEntry(uint32 inNodeIndex, uint32 inParentNodeIndex) { mNodeIndex = inNodeIndex; mParentNodeIndex = inParentNodeIndex; }

		public uint32 mNodeIndex;
		public uint32 mParentNodeIndex;
	}

	/// <summary>
	/// Validate that the tree is consistent.
	/// Note: This function only works if the tree is not modified while we're traversing it.
	/// </summary>
	private void ValidateTree(BodyVector inBodies, List<Tracking> inTracking, uint32 inNodeIndex, uint32 inNumExpectedBodies)
	{
		// Root should be valid
		JPH.Assert(inNodeIndex != cInvalidNodeIndex);

		// To avoid call overhead, create a stack in place
		using var stack = new LocalList<ValidateTree_StackEntry>(stackalloc ValidateTree_StackEntry[cStackSize]);
		stack.EnsureCapacity(cStackSize);
		stack.Add(new ValidateTree_StackEntry(inNodeIndex, cInvalidNodeIndex));

		uint32 num_bodies = 0;

		do
		{
			// Copy entry from the stack
			ValidateTree_StackEntry cur_stack = stack[^1];
			stack.RemoveAt(stack.Count - 1);

			// Validate parent
			ref readonly Node node = ref mAllocator.Get(cur_stack.mNodeIndex);
			JPH.Assert(Volatile.Read(in node.mParentNodeIndex) == cur_stack.mParentNodeIndex);

			// Validate that when a parent is not-changed that all of its children are also
			JPH.Assert(cur_stack.mParentNodeIndex == cInvalidNodeIndex || Volatile.Read(in mAllocator.Get(cur_stack.mParentNodeIndex).mIsChanged) != 0 || Volatile.Read(in node.mIsChanged) == 0);

			// Loop children
			for (uint32 i = 0; i < 4; ++i)
			{
				NodeID child_node_id = node.mChildNodeID[(int)i];
				if (child_node_id.IsValid())
				{
					if (child_node_id.IsNode())
					{
						// Child is a node, recurse
						uint32 child_idx = child_node_id.GetNodeIndex();
						stack.Add(new ValidateTree_StackEntry(child_idx, cur_stack.mNodeIndex));

						// Validate that the bounding box is bigger or equal to the bounds in the tree
						// Bounding box could also be invalid if all children of our child were removed
						AABox child_bounds = new AABox();
						node.GetChildBounds((int)i, out child_bounds);
						AABox real_child_bounds = new AABox();
						mAllocator.Get(child_idx).GetNodeBounds(out real_child_bounds);
						JPH.Assert(child_bounds.Contains(real_child_bounds) || !real_child_bounds.IsValid());
					}
					else
					{
						// Increment number of bodies found
						++num_bodies;

						// Check if tracker matches position of body
						uint32 node_idx, child_idx;
						GetBodyLocation(inTracking, child_node_id.GetBodyID(), out node_idx, out child_idx);
						JPH.Assert(node_idx == cur_stack.mNodeIndex);
						JPH.Assert(child_idx == i);

						// Validate that the body cached bounds still match the actual bounds
						Body body = inBodies[(int)child_node_id.GetBodyID().GetIndex()];
						body.ValidateCachedBounds();

						// Validate that the node bounds are bigger or equal to the body bounds
						AABox body_bounds = new AABox();
						node.GetChildBounds((int)i, out body_bounds);
						JPH.Assert(body_bounds.Contains(body.GetWorldSpaceBounds()));
					}
				}
			}
		}
		while (stack.Count != 0);

		// Check that the amount of bodies in the tree matches our counter
		JPH.Assert(num_bodies == inNumExpectedBodies);
	}
#endif


	/// <summary>Allocator that controls adding / freeing nodes</summary>
	private FixedSizeFreeList<Node> mAllocator = null!;

	/// <summary>This is a list of nodes that must be deleted after the trees are swapped and the old tree is no longer in use</summary>
	private FixedSizeFreeList<Node>.Batch mFreeNodeBatch = new FixedSizeFreeList<Node>.Batch();

	/// <summary>
	/// Number of bodies currently in the tree
	/// This is aligned to be in a different cache line from the `Allocator` pointer to prevent cross-thread syncs
	/// when reading nodes.
	/// </summary>
	private uint32 mNumBodies = 0; // atomic<uint32>

	/// <summary>
	/// We alternate between two tree root nodes. When updating, we activate the new tree and we keep the old tree alive.
	/// for queries that are in progress until the next time DiscardOldTree() is called.
	/// </summary>
	private RootNode[] mRootNode = [new RootNode(), new RootNode()];
	private uint32 mRootNodeIndex = 0; // atomic<uint32>

	/// <summary>Flag to keep track of changes to the broadphase, if false, we don't need to UpdatePrepare/Finalize()</summary>
	private bool mIsDirty = false; // atomic<bool>


	/// <summary>Debug function to get the depth of the tree from node inNodeID</summary>
	private uint GetMaxTreeDepth(in NodeID inNodeID)
	{
		// Reached a leaf?
		if (!inNodeID.IsValid() || inNodeID.IsBody())
			return 0;

		// Recurse to children
		uint max_depth = 0;
		ref readonly Node node = ref mAllocator.Get(inNodeID.GetNodeIndex());
		foreach (NodeID child_node_id in node.mChildNodeID)
		{
			uint child_depth = GetMaxTreeDepth(child_node_id);
			max_depth = (max_depth < child_depth ? child_depth : max_depth);
		}
		return max_depth + 1;
	}

	/// <summary>Port: the source's resize of the node stack onto the heap, kept out of line so that WalkTree stays small enough to inline</summary>
	[MethodImpl(MethodImplOptions.NoInlining)]
	private static Span<NodeID> GrowStack<Visitor>(scoped Span<NodeID> inStack, ref Visitor ioVisitor)
		where Visitor : struct, IQuadTreeVisitor, allows ref struct
	{
		sQuadTreePerformanceWarning();
		NodeID[] new_stack = new NodeID[inStack.Length << 1];
		inStack.CopyTo(new_stack);
		ioVisitor.OnStackResized((size_t)new_stack.Length);
		return new_stack;
	}

	/// <summary>Walk the node tree calling the Visitor::VisitNodes for each node encountered and Visitor::VisitBody for each body encountered</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: the source's node stack is uninitialised; entries are written before they are read
	private void WalkTree<Visitor>(ObjectLayerFilter inObjectLayerFilter, List<Tracking> inTracking, ref Visitor ioVisitor, scoped Span<NodeID> node_stack)
		where Visitor : struct, IQuadTreeVisitor, allows ref struct
	{
		// Port: the stack is allocated by the caller (stackalloc, uninitialised as in the source, sized cStackSize) because a method with stackalloc is never inlined
		// Get the root
		ref RootNode root_node = ref GetCurrentRoot();

		node_stack[0] = root_node.GetNodeID();
		int top = 0;
		do
		{
			// Check if node is a body
			NodeID child_node_id = node_stack[top];
			if (child_node_id.IsBody())
			{
				// Track amount of bodies visited

				BodyID body_id = child_node_id.GetBodyID();
				ObjectLayer object_layer = Volatile.Read(ref CollectionsMarshal.AsSpan(inTracking)[(int)body_id.GetIndex()].mObjectLayer); // We're not taking a lock on the body, so it may be in the process of being removed so check if the object layer is invalid
				if (object_layer != cObjectLayerInvalid && inObjectLayerFilter.ShouldCollide(object_layer))
				{
					// Track amount of hits

					// Start track time the collector takes

					// We found a body we collide with, call our visitor
					ioVisitor.VisitBody(body_id, top);

					// End track time the collector takes

					// Check if we're done
					if (ioVisitor.ShouldAbort())
						break;
				}
			}
			else if (child_node_id.IsValid())
			{

				// Ensure there is space on the stack (falls back to heap if there isn't)
				if (top + 4 >= node_stack.Length)
					node_stack = GrowStack(node_stack, ref ioVisitor);

				// Process normal node
				ref readonly Node node = ref mAllocator.Get(child_node_id.GetNodeIndex());
				// JPH_ASSERT(IsAligned(&node, JPH_CACHE_LINE_SIZE)); (no C# form: managed references have no address to align)

				// Load bounds of 4 children
				Vec4 bounds_minx, bounds_miny, bounds_minz, bounds_maxx, bounds_maxy, bounds_maxz;
				node.LoadChildBounds(out bounds_minx, out bounds_miny, out bounds_minz, out bounds_maxx, out bounds_maxy, out bounds_maxz);

				// Load ids for 4 children
				UVec4 child_ids = node.LoadChildNodeIDs();

				// Check which sub nodes to visit
				int num_results = ioVisitor.VisitNodes(bounds_minx, bounds_miny, bounds_minz, bounds_maxx, bounds_maxy, bounds_maxz, ref child_ids, top);
				child_ids.StoreInt4(MemoryMarshal.Cast<NodeID, uint32>(node_stack.Slice(top, 4)));
				top += num_results;
			}

			// Fetch next node until we find one that the visitor wants to see
			do
				--top;
			while (top >= 0 && !ioVisitor.ShouldVisitNode(top));
		}
		while (top >= 0);

	}

}
