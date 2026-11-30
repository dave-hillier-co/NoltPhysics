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
		public static NodeID sInvalid() => new NodeID(cInvalidNodeIndex);
		public static NodeID sFromBodyID(BodyID id) { NodeID nodeId = new(id.GetIndexAndSequenceNumber()); JPH.Assert(nodeId.IsBody()); return nodeId; }
		public static NodeID sFromNodeIndex(uint32 idx) { JPH.Assert((idx & cIsNode) == 0); return new NodeID(idx | cIsNode); }

		/// <summary>Check what type of ID it is</summary>
		public readonly bool IsValid() => mID != cInvalidNodeIndex;
		public readonly bool IsBody() => (mID & cIsNode) == 0;
		public readonly bool IsNode() => (mID & cIsNode) != 0;

		/// <summary>Get body or node index</summary>
		public readonly BodyID GetBodyID() { JPH.Assert(IsBody()); return new BodyID(mID); }
		public readonly uint32 GetNodeIndex() { JPH.Assert(IsNode()); return mID & ~cIsNode; }

		/// <summary>Comparison</summary>
		public static bool operator ==(in NodeID lhs, in BodyID rhs) => lhs.mID == rhs.GetIndexAndSequenceNumber();
		public static bool operator !=(in NodeID lhs, in BodyID rhs) => !(lhs == rhs);
		public static bool operator ==(in NodeID lhs, in NodeID rhs) => lhs.mID == rhs.mID;
		public static bool operator !=(in NodeID lhs, in NodeID rhs) => !(lhs == rhs);

		public override readonly bool Equals(object? obj) => obj is NodeID inOther && this == inOther;
		public override int GetHashCode() => throw new NotSupportedException();

		// friend class AtomicNodeID;

		internal NodeID(uint32 id) { mID = id; }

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
		public AtomicNodeID(in NodeID rhs) { mID = rhs.mID; }

		// Assignment
		// inline void				operator = (const NodeID &inRHS)			{ mID = inRHS.mID; }
		public static implicit operator AtomicNodeID(in NodeID rhs) => new AtomicNodeID(rhs);

		// Getting the value
		public static implicit operator NodeID(in AtomicNodeID value) => new NodeID(Volatile.Read(in value.mID));

		// Check if the ID is valid
		public readonly bool IsValid() => Volatile.Read(in mID) != cInvalidNodeIndex;

		// Comparison
		public static bool operator ==(in AtomicNodeID lhs, in BodyID rhs) => Volatile.Read(in lhs.mID) == rhs.GetIndexAndSequenceNumber();
		public static bool operator !=(in AtomicNodeID lhs, in BodyID rhs) => !(lhs == rhs);
		public static bool operator ==(in AtomicNodeID lhs, in NodeID rhs) => Volatile.Read(in lhs.mID) == rhs.mID;
		public static bool operator !=(in AtomicNodeID lhs, in NodeID rhs) => !(lhs == rhs);

		public override readonly bool Equals(object? obj) => obj is NodeID inOther && this == inOther;
		public override int GetHashCode() => throw new NotSupportedException();

		/// <summary>Atomically compare and swap value. Expects inOld value, replaces with inNew value or returns false</summary>
		public bool CompareExchange(NodeID old, NodeID inNew) => PortAtomic.CompareExchange(ref mID, ref old.mID, inNew.mID);

		private uint32 mID; // atomic<uint32>
	}

	/// <summary>Class that represents a node in the tree</summary>
	public struct Node
	{
		public Node() { }

		/// <summary>Construct node</summary>
		public Node(bool isChanged)
		{
			mIsChanged = isChanged ? 1u : 0u;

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
		public readonly void GetNodeBounds(out AABox bounds)
		{
			// Get first child bounds
			GetChildBounds(0, out bounds);

			// Encapsulate other child bounds
			for (int childIdx = 1; childIdx < 4; ++childIdx)
			{
				AABox tmp = new();
				GetChildBounds(childIdx, out tmp);
				bounds.Encapsulate(tmp);
			}
		}

		/// <summary>Get bounding box in a consistent way with the functions below (check outBounds.IsValid() before using the box)</summary>
		public readonly void GetChildBounds(int childIndex, out AABox bounds)
		{
			// Read bounding box in order min -> max
			bounds.mMin = new Vec3(Volatile.Read(in mBoundsMinX[childIndex]), Volatile.Read(in mBoundsMinY[childIndex]), Volatile.Read(in mBoundsMinZ[childIndex]));
			bounds.mMax = new Vec3(Volatile.Read(in mBoundsMaxX[childIndex]), Volatile.Read(in mBoundsMaxY[childIndex]), Volatile.Read(in mBoundsMaxZ[childIndex]));
		}

		/// <summary>Set the bounds in such a way that other threads will either see a fully correct bounding box or a bounding box with no volume</summary>
		public void SetChildBounds(int childIndex, in AABox bounds)
		{
			// Bounding boxes provided to the quad tree should never be larger than cLargeFloat because this may trigger overflow exceptions
			// e.g. when squaring the value while testing sphere overlaps
			JPH.Assert(bounds.mMin.GetX() >= -cLargeFloat && bounds.mMin.GetX() <= cLargeFloat
					   && bounds.mMin.GetY() >= -cLargeFloat && bounds.mMin.GetY() <= cLargeFloat
					   && bounds.mMin.GetZ() >= -cLargeFloat && bounds.mMin.GetZ() <= cLargeFloat
					   && bounds.mMax.GetX() >= -cLargeFloat && bounds.mMax.GetX() <= cLargeFloat
					   && bounds.mMax.GetY() >= -cLargeFloat && bounds.mMax.GetY() <= cLargeFloat
					   && bounds.mMax.GetZ() >= -cLargeFloat && bounds.mMax.GetZ() <= cLargeFloat);

			// Set max first (this keeps the bounding box invalid for reading threads)
			Volatile.Write(ref mBoundsMaxZ[childIndex], bounds.mMax.GetZ());
			Volatile.Write(ref mBoundsMaxY[childIndex], bounds.mMax.GetY());
			Volatile.Write(ref mBoundsMaxX[childIndex], bounds.mMax.GetX());

			// Then set min (and make box valid)
			Volatile.Write(ref mBoundsMinZ[childIndex], bounds.mMin.GetZ());
			Volatile.Write(ref mBoundsMinY[childIndex], bounds.mMin.GetY());
			Volatile.Write(ref mBoundsMinX[childIndex], bounds.mMin.GetX()); // Min X becomes valid last
		}

		/// <summary>Invalidate bounding box in such a way that other threads will not temporarily see a very large bounding box</summary>
		public void InvalidateChildBounds(int childIndex)
		{
			// First we make the box invalid by setting the min to cLargeFloat
			Volatile.Write(ref mBoundsMinX[childIndex], cLargeFloat); // Min X becomes invalid first
			Volatile.Write(ref mBoundsMinY[childIndex], cLargeFloat);
			Volatile.Write(ref mBoundsMinZ[childIndex], cLargeFloat);

			// Then we reset the max values too
			Volatile.Write(ref mBoundsMaxX[childIndex], -cLargeFloat);
			Volatile.Write(ref mBoundsMaxY[childIndex], -cLargeFloat);
			Volatile.Write(ref mBoundsMaxZ[childIndex], -cLargeFloat);
		}

		/// <summary>Encapsulate inBounds in node bounds, returns true if there were changes</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)] // Perf: the source's compiler inlines it into its two callers; a call, a frame and a bounds check per child otherwise
		public bool EncapsulateChildBounds(int childIndex, in AABox bounds)
		{
			// Port: the source indexes raw arrays; the index is checked once here instead of once per array
			if ((uint)childIndex >= 4)
				ThrowChildIndexOutOfRange();
			bool changed = PortAtomic.Min(ref Unsafe.Add(ref mBoundsMinX[0], childIndex), bounds.mMin.GetX());
			changed |= PortAtomic.Min(ref Unsafe.Add(ref mBoundsMinY[0], childIndex), bounds.mMin.GetY());
			changed |= PortAtomic.Min(ref Unsafe.Add(ref mBoundsMinZ[0], childIndex), bounds.mMin.GetZ());
			changed |= PortAtomic.Max(ref Unsafe.Add(ref mBoundsMaxX[0], childIndex), bounds.mMax.GetX());
			changed |= PortAtomic.Max(ref Unsafe.Add(ref mBoundsMaxY[0], childIndex), bounds.mMax.GetY());
			changed |= PortAtomic.Max(ref Unsafe.Add(ref mBoundsMaxZ[0], childIndex), bounds.mMax.GetZ());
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
		public readonly void LoadChildBounds(out Vec4 minX, out Vec4 minY, out Vec4 minZ, out Vec4 maxX, out Vec4 maxY, out Vec4 maxZ)
		{
			minX = Vec4.sLoadFloat4Aligned(Unsafe.As<mBoundsMinX_Array, Float4>(ref Unsafe.AsRef(in mBoundsMinX)));
			minY = Vec4.sLoadFloat4Aligned(Unsafe.As<mBoundsMinY_Array, Float4>(ref Unsafe.AsRef(in mBoundsMinY)));
			minZ = Vec4.sLoadFloat4Aligned(Unsafe.As<mBoundsMinZ_Array, Float4>(ref Unsafe.AsRef(in mBoundsMinZ)));
			maxX = Vec4.sLoadFloat4Aligned(Unsafe.As<mBoundsMaxX_Array, Float4>(ref Unsafe.AsRef(in mBoundsMaxX)));
			maxY = Vec4.sLoadFloat4Aligned(Unsafe.As<mBoundsMaxY_Array, Float4>(ref Unsafe.AsRef(in mBoundsMaxY)));
			maxZ = Vec4.sLoadFloat4Aligned(Unsafe.As<mBoundsMaxZ_Array, Float4>(ref Unsafe.AsRef(in mBoundsMaxZ)));
		}

		/// <summary>Load the IDs of all 4 children</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)] // Perf: a call per node visited otherwise (the source's compiler inlines it)
		public readonly UVec4 LoadChildNodeIDs() => UVec4.sLoadInt4Aligned(MemoryMarshal.Cast<mChildNodeID_Array, uint32>(MemoryMarshal.CreateReadOnlySpan(ref Unsafe.AsRef(in mChildNodeID), 1)));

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
		public Tracking(in Tracking rhs)
		{
			mBroadPhaseLayer = Volatile.Read(in rhs.mBroadPhaseLayer);
			mObjectLayer = Volatile.Read(in rhs.mObjectLayer);
			mBodyLocation = Volatile.Read(in rhs.mBodyLocation);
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
		ref RootNode rootNode = ref GetCurrentRoot();

		// Collect all bodies
		FixedSizeFreeList<Node>.Batch freeBatch = new();
		using var nodeStack = new LocalList<NodeID>(stackalloc NodeID[cStackSize]);
		nodeStack.EnsureCapacity(cStackSize);
		nodeStack.Add(rootNode.GetNodeID());
		JPH.Assert(nodeStack[0].IsValid());
		if (nodeStack[0].IsNode())
		{
			do
			{
				// Process node
				NodeID nodeId = nodeStack[^1];
				nodeStack.RemoveAt(nodeStack.Count - 1);
				JPH.Assert(!nodeId.IsBody());
				uint32 nodeIdx = nodeId.GetNodeIndex();
				ref readonly Node node = ref mAllocator.Get(nodeIdx);

				// Recurse and get all child nodes
				foreach (NodeID childNodeId in node.mChildNodeID)
					if (childNodeId.IsValid() && childNodeId.IsNode())
						nodeStack.Add(childNodeId);

				// Mark node to be freed
				mAllocator.AddObjectToBatch(ref freeBatch, nodeIdx);
			}
			while (nodeStack.Count != 0);
		}

		// Now free all nodes
		mAllocator.DestructObjectBatch(ref freeBatch);
	}

	/// <summary>Check if there is anything in the tree</summary>
	public bool HasBodies() => Volatile.Read(ref mNumBodies) != 0;

	/// <summary>Check if the tree needs an UpdatePrepare/Finalize()</summary>
	public bool IsDirty() => Volatile.Read(ref mIsDirty);

	/// <summary>Check if this tree can get an UpdatePrepare/Finalize() or if it needs a DiscardOldTree() first</summary>
	public bool CanBeUpdated() => mFreeNodeBatch.mNumObjects == 0;

	/// <summary>Initialization</summary>
	public void Init(FixedSizeFreeList<Node> allocator)
	{
		// Store allocator
		mAllocator = allocator;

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
		ref RootNode oldRootNode = ref mRootNode[(int)(Volatile.Read(ref mRootNodeIndex) ^ 1)];
		if (Volatile.Read(ref oldRootNode.mIndex) != cInvalidNodeIndex)
		{
			// Clear the root
			Volatile.Write(ref oldRootNode.mIndex, cInvalidNodeIndex);

			// Now free all old nodes
			mAllocator.DestructObjectBatch(ref mFreeNodeBatch);

			// Clear the batch
			mFreeNodeBatch = new FixedSizeFreeList<Node>.Batch();
		}
	}

	/// <summary>Get the bounding box for this tree</summary>
	public AABox GetBounds()
	{
		uint32 nodeIdx = Volatile.Read(ref GetCurrentRoot().mIndex);
		JPH.Assert(nodeIdx != cInvalidNodeIndex);
		ref readonly Node node = ref mAllocator.Get(nodeIdx);

		AABox bounds = new();
		node.GetNodeBounds(out bounds);
		return bounds;
	}

	/// <summary>
	/// Update the broadphase, needs to be called regularly to achieve a tight fit of the tree when bodies have been modified.
	/// UpdatePrepare() will build the tree, UpdateFinalize() will lock the root of the tree shortly and swap the trees and afterwards clean up temporary data structures.
	/// </summary>
	public void UpdatePrepare(BodyVector bodies, List<Tracking> tracking, out UpdateState updateState, bool fullRebuild)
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
		ref RootNode rootNode = ref GetCurrentRoot();


		// Assert sane data
#if DEBUG
		ValidateTree(bodies, tracking, Volatile.Read(ref rootNode.mIndex), Volatile.Read(ref mNumBodies));
#endif

		// Create space for all body ID's
		// Port: the source's new NodeID[n] leaves the ids uninitialised; only the first num_node_ids are written and read, so the array is not zeroed
		NodeID[]? nodeIds = Volatile.Read(ref mNumBodies) > 0 ? GC.AllocateUninitializedArray<NodeID>((int)Volatile.Read(ref mNumBodies)) : null;
		int curNodeId = 0;

		// Collect all bodies
		using var nodeStack = new LocalList<NodeID>(stackalloc NodeID[cStackSize]);
		nodeStack.EnsureCapacity(cStackSize);
		nodeStack.Add(rootNode.GetNodeID());
		JPH.Assert(nodeStack[0].IsValid());
		do
		{
			// Pop node from stack
			NodeID nodeId = nodeStack[^1];
			nodeStack.RemoveAt(nodeStack.Count - 1);

			// Check if node is a body
			if (nodeId.IsBody())
			{
				// Validate that we're still in the right layer
#if JPH_ENABLE_ASSERTS
				uint32 bodyIndex = nodeId.GetBodyID().GetIndex();
				JPH.Assert(Volatile.Read(ref CollectionsMarshal.AsSpan(tracking)[(int)bodyIndex].mObjectLayer) == bodies[(int)bodyIndex].GetObjectLayer());
#endif

				// Store body
				nodeIds![curNodeId] = nodeId;
				++curNodeId;
			}
			else
			{
				// Process normal node
				uint32 nodeIdx = nodeId.GetNodeIndex();
				ref readonly Node node = ref mAllocator.Get(nodeIdx);

				if (Volatile.Read(in node.mIsChanged) == 0 && !fullRebuild)
				{
					// Node is unchanged, treat it as a whole
					nodeIds![curNodeId] = nodeId;
					++curNodeId;
				}
				else
				{
					// Node is changed, recurse and get all children
					foreach (NodeID childNodeId in node.mChildNodeID)
						if (childNodeId.IsValid())
							nodeStack.Add(childNodeId);

					// Mark node to be freed
					mAllocator.AddObjectToBatch(ref mFreeNodeBatch, nodeIdx);
				}
			}
		}
		while (nodeStack.Count != 0);

		// Check that our book keeping matches
		uint32 numNodeIds = (uint32)curNodeId;
		JPH.Assert(fullRebuild ? numNodeIds == Volatile.Read(ref mNumBodies) : numNodeIds <= Volatile.Read(ref mNumBodies));

		// This will be the new root node id
		NodeID rootNodeId;

		if (numNodeIds > 0)
		{
			// We mark the first 5 levels (max 1024 nodes) of the newly built tree as 'changed' so that
			// those nodes get recreated every time when we rebuild the tree. This balances the amount of
			// time we spend on rebuilding the tree ('unchanged' nodes will be put in the new tree as a whole)
			// vs the quality of the built tree.
			const uint MaxDepthMarkChanged = 5;

			// Build new tree
			AABox rootBounds = new();
			rootNodeId = BuildTree(bodies, tracking, nodeIds!.AsSpan(0, (int)numNodeIds), MaxDepthMarkChanged, out rootBounds);

			if (rootNodeId.IsBody())
			{
				// For a single body we need to allocate a new root node
				uint32 rootIdx = AllocateNode(false);
				ref Node root = ref mAllocator.Get(rootIdx);
				root.SetChildBounds(0, rootBounds);
				root.mChildNodeID[0] = rootNodeId;
				SetBodyLocation(tracking, rootNodeId.GetBodyID(), rootIdx, 0);
				rootNodeId = NodeID.sFromNodeIndex(rootIdx);
			}
		}
		else
		{
			// Empty tree, create root node
			uint32 rootIdx = AllocateNode(false);
			rootNodeId = NodeID.sFromNodeIndex(rootIdx);
		}

		// Delete temporary data
		// delete [] node_ids;

		updateState.mRootNodeID = rootNodeId;
	}

	public void UpdateFinalize(BodyVector bodies, List<Tracking> tracking, in UpdateState updateState)
	{
		// Tree building is complete, now we switch the old with the new tree
		uint32 newRootIdx = Volatile.Read(ref mRootNodeIndex) ^ 1;
		ref RootNode newRootNode = ref mRootNode[(int)newRootIdx];
		{
			// Note: We don't need to lock here as the old tree stays available so any queries
			// that use it can continue using it until DiscardOldTree is called. This slot
			// should be empty and unused at this moment.
			JPH.Assert(Volatile.Read(ref newRootNode.mIndex) == cInvalidNodeIndex);
			Volatile.Write(ref newRootNode.mIndex, updateState.mRootNodeID.GetNodeIndex());
		}

		// All queries that start from now on will use this new tree
		Volatile.Write(ref mRootNodeIndex, newRootIdx);


#if DEBUG
		ValidateTree(bodies, tracking, Volatile.Read(ref newRootNode.mIndex), Volatile.Read(ref mNumBodies));
#endif
	}

	/// <summary>Temporary data structure to pass information between AddBodiesPrepare and AddBodiesFinalize/Abort</summary>
	public struct AddState
	{
		public AddState() { }

		public NodeID mLeafID = NodeID.sInvalid();
		public AABox mLeafBounds = new();
	}

	/// <summary>
	/// Prepare adding inNumber bodies at ioBodyIDs to the quad tree, returns the state in outState that should be used in AddBodiesFinalize.
	/// This can be done on a background thread without influencing the broadphase.
	/// ioBodyIDs may be shuffled around by this function.
	/// </summary>
	public void AddBodiesPrepare(BodyVector bodies, List<Tracking> tracking, Span<BodyID> bodyIDs, out AddState state)
	{
		// Assert sane input
		JPH.Assert(!bodyIDs.IsEmpty);
		JPH.Assert(bodyIDs.Length > 0);

#if JPH_ENABLE_ASSERTS
		// Below we just cast the body ID's to node ID's, check here that that is valid
		for (int b = 0, bEnd = bodyIDs.Length; b < bEnd; ++b)
			NodeID.sFromBodyID(bodyIDs[b]);
#endif

		// Build subtree for the new bodies, note that we mark all nodes as 'not changed'
		// so they will stay together as a batch and will make the tree rebuild cheaper
		state = new AddState();
		state.mLeafID = BuildTree(bodies, tracking, MemoryMarshal.Cast<BodyID, NodeID>(bodyIDs), 0, out state.mLeafBounds);

#if DEBUG
		if (state.mLeafID.IsNode())
			ValidateTree(bodies, tracking, state.mLeafID.GetNodeIndex(), (uint32)bodyIDs.Length);
#endif
	}

	/// <summary>Finalize adding bodies to the quadtree, supply the same number of bodies as in AddBodiesPrepare.</summary>
	public void AddBodiesFinalize(List<Tracking> tracking, int numberBodies, in AddState state)
	{
		// Assert sane input
		JPH.Assert(numberBodies > 0);

		// Mark tree dirty
		Volatile.Write(ref mIsDirty, true);

		// Get the current root node
		ref RootNode rootNode = ref GetCurrentRoot();

		for (;;)
		{
			// Check if we can insert the body in the root
			if (TryInsertLeaf(tracking, (int)Volatile.Read(ref rootNode.mIndex), state.mLeafID, state.mLeafBounds, numberBodies))
				return;

			// Check if we can create a new root
			if (TryCreateNewRoot(tracking, ref rootNode.mIndex, state.mLeafID, state.mLeafBounds, numberBodies))
				return;
		}
	}

	/// <summary>
	/// Abort adding bodies to the quadtree, supply the same bodies and state as in AddBodiesPrepare.
	/// This can be done on a background thread without influencing the broadphase.
	/// </summary>
	public void AddBodiesAbort(List<Tracking> tracking, in AddState state)
	{
		// Collect all bodies
		FixedSizeFreeList<Node>.Batch freeBatch = new();
		Span<NodeID> nodeStack = stackalloc NodeID[cStackSize];
		nodeStack[0] = state.mLeafID;
		JPH.Assert(nodeStack[0].IsValid());
		int top = 0;
		do
		{
			// Check if node is a body
			NodeID childNodeId = nodeStack[top];
			if (childNodeId.IsBody())
			{
				// Reset location of body
				sInvalidateBodyLocation(tracking, childNodeId.GetBodyID());
			}
			else
			{
				// Process normal node
				uint32 nodeIdx = childNodeId.GetNodeIndex();
				ref readonly Node node = ref mAllocator.Get(nodeIdx);
				foreach (NodeID subChildNodeId in node.mChildNodeID)
					if (subChildNodeId.IsValid())
					{
						JPH.Assert(top < cStackSize);
						nodeStack[top] = subChildNodeId;
						top++;
					}

				// Mark it to be freed
				mAllocator.AddObjectToBatch(ref freeBatch, nodeIdx);
			}
			--top;
		}
		while (top >= 0);

		// Now free all nodes as a single batch
		mAllocator.DestructObjectBatch(ref freeBatch);
	}

	/// <summary>Remove inNumber bodies in ioBodyIDs from the quadtree.</summary>
	public void RemoveBodies(BodyVector bodies, List<Tracking> tracking, ReadOnlySpan<BodyID> bodyIDs)
	{
		// Assert sane input
		JPH.Assert(!bodyIDs.IsEmpty);
		JPH.Assert(bodyIDs.Length > 0);

		// Mark tree dirty
		Volatile.Write(ref mIsDirty, true);

		for (int cur = 0, end = bodyIDs.Length; cur < end; ++cur)
		{
			// Check if BodyID is correct
			JPH.Assert(bodies[(int)bodyIDs[cur].GetIndex()].GetID() == bodyIDs[cur], "Provided BodyID doesn't match BodyID in body manager");

			// Get location of body
			uint32 nodeIdx, childIdx;
			GetBodyLocation(tracking, bodyIDs[cur], out nodeIdx, out childIdx);

			// First we reset our internal bookkeeping
			sInvalidateBodyLocation(tracking, bodyIDs[cur]);

			// Then we make the bounding box invalid, no queries can find this node anymore
			ref Node node = ref mAllocator.Get(nodeIdx);
			node.InvalidateChildBounds((int)childIdx);

			// Finally we reset the child id, this makes the node available for adds again
			node.mChildNodeID[(int)childIdx] = NodeID.sInvalid();

			// We don't need to bubble up our bounding box changes to our parents since we never make volumes smaller, only bigger
			// But we do need to mark the nodes as changed so that the tree can be rebuilt
			MarkNodeAndParentsChanged(nodeIdx);
		}

		Interlocked.Add(ref mNumBodies, (uint32)(-bodyIDs.Length));
	}

	/// <summary>Call whenever the aabb of a body changes.</summary>
	public void NotifyBodiesAABBChanged(BodyVector bodies, List<Tracking> tracking, ReadOnlySpan<BodyID> bodyIDs)
	{
		// Assert sane input
		JPH.Assert(!bodyIDs.IsEmpty);
		JPH.Assert(bodyIDs.Length > 0);

		for (int cur = 0, end = bodyIDs.Length; cur < end; ++cur)
		{
			// Check if BodyID is correct
			Body body = bodies[(int)bodyIDs[cur].GetIndex()];
			JPH.Assert(body.GetID() == bodyIDs[cur], "Provided BodyID doesn't match BodyID in body manager");

			// Get the new bounding box
			ref readonly AABox newBounds = ref body.GetWorldSpaceBounds();

			// Get location of body
			uint32 nodeIdx, childIdx;
			GetBodyLocation(tracking, bodyIDs[cur], out nodeIdx, out childIdx);

			// Widen bounds for node
			ref Node node = ref mAllocator.Get(nodeIdx);
			if (node.EncapsulateChildBounds((int)childIdx, newBounds))
			{
				// Mark tree dirty
				Volatile.Write(ref mIsDirty, true);

				// If bounds changed, widen the bounds for our parents too
				WidenAndMarkNodeAndParentsChanged(nodeIdx, newBounds);
			}
		}
	}

	private ref struct CastRay_Visitor : IQuadTreeVisitor
	{
		/// <summary>Constructor</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		// Perf: Init on a default visitor (a constructor call leaves a copy), and the fraction stack starts on the caller's stack as in the source (STLLocalAllocator) instead of renting from the array pool
		public void Init(in RayCast ray, RayCastBodyCollector collector, Span<float> fractionBuffer)
		{
			mOrigin = ray.mOrigin;
			mInvDirection = new RayInvDirection(ray.mDirection);
			mCollector = collector;
			mFractionStack = new LocalList<float>(fractionBuffer);
			mFractionStack.ResizeUninitialized(cStackSize); // Perf: the source's resize of floats leaves them uninitialised; entries are written before they are read
			mFractionStack[0] = -1;
		}

		// Releases mFractionStack, which C++ does in the implicit destructor
		public void Dispose() => mFractionStack.Dispose();

		/// <summary>Returns true if further processing of the tree should be aborted</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => mCollector.ShouldEarlyOut();

		/// <summary>Returns true if this node / body should be visited, false if no hit can be generated</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int stackTop) => mFractionStack[stackTop] < mCollector.GetEarlyOutFraction();

		/// <summary>Visit nodes, returns number of hits found and sorts ioChildNodeIDs so that they are at the beginning of the vector.</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int VisitNodes(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ, ref UVec4 childNodeIDs, int stackTop)
		{
			// Test the ray against 4 bounding boxes
			Vec4 fraction = RayAABox4(mOrigin, mInvDirection, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(fraction, mCollector.GetEarlyOutFraction(), ref childNodeIDs, mFractionStack.AsSpan().Slice(stackTop, 4));
		}

		/// <summary>Visit a body, returns false if the algorithm should terminate because no hits can be generated anymore</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitBody(in BodyID bodyID, int stackTop)
		{
			// Store potential hit with body
			BroadPhaseCastResult result = new() { mBodyID = bodyID, mFraction = mFractionStack[stackTop] };
			mCollector.AddHit(result);
		}

		/// <summary>Called when the stack is resized, this allows us to resize the fraction stack to match the new stack size</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void OnStackResized(size_t newStackSize) => mFractionStack.Resize((int)newStackSize);

		private Vec3 mOrigin;
		private RayInvDirection mInvDirection;
		private RayCastBodyCollector mCollector;
		private LocalList<float> mFractionStack;
	}

	/// <summary>Cast a ray and get the intersecting bodies in ioCollector.</summary>
	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: the source's stacks are uninitialised
	public void CastRay(in RayCast ray, RayCastBodyCollector collector, ObjectLayerFilter objectLayerFilter, List<Tracking> tracking)
	{
		scoped CastRay_Visitor visitor = default;
		visitor.Init(ray, collector, stackalloc float[cStackSize]);
		try
		{
			Span<NodeID> nodeStack = stackalloc NodeID[cStackSize];
			WalkTree(objectLayerFilter, tracking, ref visitor, nodeStack);
		}
		finally
		{
			visitor.Dispose();
		}
	}

	private readonly ref struct CollideAABox_Visitor : IQuadTreeVisitor
	{
		/// <summary>Constructor</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CollideAABox_Visitor(in AABox box, CollideShapeBodyCollector collector)
		{
			mBox = ref box;
			mCollector = collector;
		}

		/// <summary>Returns true if further processing of the tree should be aborted</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => mCollector.ShouldEarlyOut();

		/// <summary>Returns true if this node / body should be visited, false if no hit can be generated</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int stackTop) => true;

		/// <summary>Visit nodes, returns number of hits found and sorts ioChildNodeIDs so that they are at the beginning of the vector.</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int VisitNodes(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ, ref UVec4 childNodeIDs, int stackTop)
		{
			// Test the box vs 4 boxes
			UVec4 hitting = AABox4VsBox(mBox, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);
			return CountAndSortTrues(hitting, ref childNodeIDs);
		}

		/// <summary>Visit a body, returns false if the algorithm should terminate because no hits can be generated anymore</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitBody(in BodyID bodyID, int stackTop) =>
			// Store potential hit with body
			mCollector.AddHit(bodyID);

		/// <summary>Called when the stack is resized</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void OnStackResized(size_t newStackSize)
		{
			// Nothing to do
		}

		private readonly ref readonly AABox mBox;
		private readonly CollideShapeBodyCollector mCollector;
	}

	/// <summary>Get bodies intersecting with inBox in ioCollector</summary>
	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: the source's stacks are uninitialised
	public void CollideAABox(in AABox box, CollideShapeBodyCollector collector, ObjectLayerFilter objectLayerFilter, List<Tracking> tracking)
	{
		var visitor = new CollideAABox_Visitor(box, collector);
		Span<NodeID> nodeStack = stackalloc NodeID[cStackSize];
		WalkTree(objectLayerFilter, tracking, ref visitor, nodeStack);
	}

	private struct CollideSphere_Visitor : IQuadTreeVisitor
	{
		/// <summary>Constructor</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CollideSphere_Visitor(Vec3Arg center, float radius, CollideShapeBodyCollector collector)
		{
			mCenterX = center.SplatX();
			mCenterY = center.SplatY();
			mCenterZ = center.SplatZ();
			mRadiusSq = Vec4.sReplicate(Square(radius));
			mCollector = collector;
		}

		/// <summary>Returns true if further processing of the tree should be aborted</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => mCollector.ShouldEarlyOut();

		/// <summary>Returns true if this node / body should be visited, false if no hit can be generated</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int stackTop) => true;

		/// <summary>Visit nodes, returns number of hits found and sorts ioChildNodeIDs so that they are at the beginning of the vector.</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int VisitNodes(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ, ref UVec4 childNodeIDs, int stackTop)
		{
			// Test 4 boxes vs sphere
			UVec4 hitting = AABox4VsSphere(mCenterX, mCenterY, mCenterZ, mRadiusSq, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);
			return CountAndSortTrues(hitting, ref childNodeIDs);
		}

		/// <summary>Visit a body, returns false if the algorithm should terminate because no hits can be generated anymore</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitBody(in BodyID bodyID, int stackTop) =>
			// Store potential hit with body
			mCollector.AddHit(bodyID);

		/// <summary>Called when the stack is resized</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void OnStackResized(size_t newStackSize)
		{
			// Nothing to do
		}

		private Vec4 mCenterX;
		private Vec4 mCenterY;
		private Vec4 mCenterZ;
		private Vec4 mRadiusSq;
		private readonly CollideShapeBodyCollector mCollector;
	}

	/// <summary>Get bodies intersecting with a sphere in ioCollector</summary>
	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: the source's stacks are uninitialised
	public void CollideSphere(Vec3Arg center, float radius, CollideShapeBodyCollector collector, ObjectLayerFilter objectLayerFilter, List<Tracking> tracking)
	{
		var visitor = new CollideSphere_Visitor(center, radius, collector);
		Span<NodeID> nodeStack = stackalloc NodeID[cStackSize];
		WalkTree(objectLayerFilter, tracking, ref visitor, nodeStack);
	}

	private struct CollidePoint_Visitor : IQuadTreeVisitor
	{
		/// <summary>Constructor</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CollidePoint_Visitor(Vec3Arg point, CollideShapeBodyCollector collector)
		{
			mPoint = point;
			mCollector = collector;
		}

		/// <summary>Returns true if further processing of the tree should be aborted</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => mCollector.ShouldEarlyOut();

		/// <summary>Returns true if this node / body should be visited, false if no hit can be generated</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int stackTop) => true;

		/// <summary>Visit nodes, returns number of hits found and sorts ioChildNodeIDs so that they are at the beginning of the vector.</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int VisitNodes(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ, ref UVec4 childNodeIDs, int stackTop)
		{
			// Test if point overlaps with box
			UVec4 hitting = AABox4VsPoint(mPoint, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);
			return CountAndSortTrues(hitting, ref childNodeIDs);
		}

		/// <summary>Visit a body, returns false if the algorithm should terminate because no hits can be generated anymore</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitBody(in BodyID bodyID, int stackTop) =>
			// Store potential hit with body
			mCollector.AddHit(bodyID);

		/// <summary>Called when the stack is resized</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void OnStackResized(size_t newStackSize)
		{
			// Nothing to do
		}

		private Vec3 mPoint;
		private readonly CollideShapeBodyCollector mCollector;
	}

	/// <summary>Get bodies intersecting with a point and any hits to ioCollector</summary>
	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: the source's stacks are uninitialised
	public void CollidePoint(Vec3Arg point, CollideShapeBodyCollector collector, ObjectLayerFilter objectLayerFilter, List<Tracking> tracking)
	{
		var visitor = new CollidePoint_Visitor(point, collector);
		Span<NodeID> nodeStack = stackalloc NodeID[cStackSize];
		WalkTree(objectLayerFilter, tracking, ref visitor, nodeStack);
	}

	private struct CollideOrientedBox_Visitor : IQuadTreeVisitor
	{
		/// <summary>Constructor</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CollideOrientedBox_Visitor(in OrientedBox box, CollideShapeBodyCollector collector)
		{
			mBox = box;
			mCollector = collector;
		}

		/// <summary>Returns true if further processing of the tree should be aborted</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => mCollector.ShouldEarlyOut();

		/// <summary>Returns true if this node / body should be visited, false if no hit can be generated</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int stackTop) => true;

		/// <summary>Visit nodes, returns number of hits found and sorts ioChildNodeIDs so that they are at the beginning of the vector.</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int VisitNodes(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ, ref UVec4 childNodeIDs, int stackTop)
		{
			// Test if point overlaps with box
			UVec4 hitting = AABox4VsBox(mBox, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);
			return CountAndSortTrues(hitting, ref childNodeIDs);
		}

		/// <summary>Visit a body, returns false if the algorithm should terminate because no hits can be generated anymore</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitBody(in BodyID bodyID, int stackTop) =>
			// Store potential hit with body
			mCollector.AddHit(bodyID);

		/// <summary>Called when the stack is resized</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void OnStackResized(size_t newStackSize)
		{
			// Nothing to do
		}

		private OrientedBox mBox;
		private readonly CollideShapeBodyCollector mCollector;
	}

	/// <summary>Get bodies intersecting with an oriented box and any hits to ioCollector</summary>
	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: the source's stacks are uninitialised
	public void CollideOrientedBox(in OrientedBox box, CollideShapeBodyCollector collector, ObjectLayerFilter objectLayerFilter, List<Tracking> tracking)
	{
		var visitor = new CollideOrientedBox_Visitor(box, collector);
		Span<NodeID> nodeStack = stackalloc NodeID[cStackSize];
		WalkTree(objectLayerFilter, tracking, ref visitor, nodeStack);
	}

	private ref struct CastAABox_Visitor : IQuadTreeVisitor
	{
		/// <summary>Constructor</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CastAABox_Visitor(in AABoxCast box, CastShapeBodyCollector collector, Span<float> fractionBuffer)
		{
			mOrigin = box.mBox.GetCenter();
			mExtent = box.mBox.GetExtent();
			mInvDirection = new RayInvDirection(box.mDirection);
			mCollector = collector;
			// Port: the fraction stack lives on the caller's stackalloc (the source's fixed array) instead of ArrayPool, which costs a thread-static lookup per cast
			mFractionStack = new LocalList<float>(fractionBuffer);
			mFractionStack.ResizeUninitialized(cStackSize); // Perf: the source's resize of floats leaves them uninitialised; entries are written before they are read
			mFractionStack[0] = -1;
		}

		// Releases mFractionStack, which C++ does in the implicit destructor
		public void Dispose() => mFractionStack.Dispose();

		/// <summary>Returns true if further processing of the tree should be aborted</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => mCollector.ShouldEarlyOut();

		/// <summary>Returns true if this node / body should be visited, false if no hit can be generated</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int stackTop) => mFractionStack[stackTop] < mCollector.GetPositiveEarlyOutFraction();

		/// <summary>Visit nodes, returns number of hits found and sorts ioChildNodeIDs so that they are at the beginning of the vector.</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int VisitNodes(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ, ref UVec4 childNodeIDs, int stackTop)
		{
			// Enlarge them by the casted aabox extents
			Vec4 bounds_min_x = boundsMinX, bounds_min_y = boundsMinY, bounds_min_z = boundsMinZ, bounds_max_x = boundsMaxX, bounds_max_y = boundsMaxY, bounds_max_z = boundsMaxZ;
			AABox4EnlargeWithExtent(mExtent, ref bounds_min_x, ref bounds_min_y, ref bounds_min_z, ref bounds_max_x, ref bounds_max_y, ref bounds_max_z);

			// Test 4 children
			Vec4 fraction = RayAABox4(mOrigin, mInvDirection, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(fraction, mCollector.GetPositiveEarlyOutFraction(), ref childNodeIDs, mFractionStack.AsSpan().Slice(stackTop, 4));
		}

		/// <summary>Visit a body, returns false if the algorithm should terminate because no hits can be generated anymore</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitBody(in BodyID bodyID, int stackTop)
		{
			// Store potential hit with body
			BroadPhaseCastResult result = new() { mBodyID = bodyID, mFraction = mFractionStack[stackTop] };
			mCollector.AddHit(result);
		}

		/// <summary>Called when the stack is resized, this allows us to resize the fraction stack to match the new stack size</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void OnStackResized(size_t newStackSize) => mFractionStack.Resize((int)newStackSize);

		private Vec3 mOrigin;
		private Vec3 mExtent;
		private RayInvDirection mInvDirection;
		private readonly CastShapeBodyCollector mCollector;
		private LocalList<float> mFractionStack;
	}

	/// <summary>Cast a box and get intersecting bodies in ioCollector</summary>
	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: the source's stacks are uninitialised
	public void CastAABox(in AABoxCast box, CastShapeBodyCollector collector, ObjectLayerFilter objectLayerFilter, List<Tracking> tracking)
	{
		Span<float> fractionBuffer = stackalloc float[cStackSize];
		var visitor = new CastAABox_Visitor(box, collector, fractionBuffer);
		try
		{
			Span<NodeID> nodeStack = stackalloc NodeID[cStackSize];
			WalkTree(objectLayerFilter, tracking, ref visitor, nodeStack);
		}
		finally
		{
			visitor.Dispose();
		}
	}

	/// <summary>Find all colliding pairs between dynamic bodies, calls ioPairCollector for every pair found</summary>
	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: the source's node stack is uninitialised
	public void FindCollidingPairs(BodyVector bodies, ReadOnlySpan<BodyID> activeBodies, float speculativeContactDistance, BodyPairCollector pairCollector, ObjectLayerPairFilter objectLayerPairFilter)
	{
		// Note that we don't lock the tree at this point. We know that the tree is not going to be swapped or deleted while finding collision pairs due to the way the jobs are scheduled in the PhysicsSystem::Update.
		// We double check this at the end of the function.
		ref RootNode rootNode = ref GetCurrentRoot();
		JPH.Assert(Volatile.Read(ref rootNode.mIndex) != cInvalidNodeIndex);

		// Assert sane input
		JPH.Assert(!activeBodies.IsEmpty);
		JPH.Assert(activeBodies.Length > 0);

		using var nodeStackArray = new LocalList<NodeID>(stackalloc NodeID[cStackSize]);
		// Perf: the source's resize leaves the NodeIDs uninitialised; entries are written before they are read
		nodeStackArray.ResizeUninitialized(cStackSize);
		Span<NodeID> nodeStack = nodeStackArray.AsSpan();

		// Loop over all active bodies
		for (int b1 = 0; b1 < activeBodies.Length; ++b1)
		{
			BodyID b1Id = activeBodies[b1];
			Body body1 = bodies[(int)b1Id.GetIndex()];
			JPH.Assert(!body1.IsStatic());


			// Expand the bounding box by the speculative contact distance
			AABox bounds1 = body1.GetWorldSpaceBounds();
			bounds1.ExpandBy(Vec3.sReplicate(speculativeContactDistance));

			// Test each body with the tree
			nodeStack[0] = rootNode.GetNodeID();
			int top = 0;
			do
			{
				// Check if node is a body
				NodeID childNodeId = nodeStack[top];
				if (childNodeId.IsBody())
				{
					// Don't collide with self
					BodyID b2Id = childNodeId.GetBodyID();
					if (b1Id != b2Id)
					{
						// Collision between dynamic pairs need to be picked up only once
						Body body2 = bodies[(int)b2Id.GetIndex()];
						if (objectLayerPairFilter.ShouldCollide(body1.GetObjectLayer(), body2.GetObjectLayer())
							&& Body.sFindCollidingPairsCanCollide(body1, body2)
							&& bounds1.Overlaps(body2.GetWorldSpaceBounds())) // In the broadphase we widen the bounding box when a body moves, do a final check to see if the bounding boxes actually overlap
						{
							// Store potential hit between bodies
							pairCollector.AddHit(new BodyPair(b1Id, b2Id));
						}
					}
				}
				else if (childNodeId.IsValid())
				{
					// Process normal node
					ref readonly Node node = ref mAllocator.Get(childNodeId.GetNodeIndex());
					// JPH_ASSERT(IsAligned(&node, JPH_CACHE_LINE_SIZE)); (no C# form: managed references have no address to align)

					// Get bounds of 4 children
					Vec4 boundsMinx, boundsMiny, boundsMinz, boundsMaxx, boundsMaxy, boundsMaxz;
					node.LoadChildBounds(out boundsMinx, out boundsMiny, out boundsMinz, out boundsMaxx, out boundsMaxy, out boundsMaxz);

					// Test overlap
					UVec4 overlap = AABox4VsBox(bounds1, boundsMinx, boundsMiny, boundsMinz, boundsMaxx, boundsMaxy, boundsMaxz);
					int numResults = overlap.CountTrues();
					if (numResults > 0)
					{
						// Load ids for 4 children
						UVec4 childIds = node.LoadChildNodeIDs();

						// Sort so that overlaps are first
						childIds = UVec4.sSort4True(overlap, childIds);

						// Ensure there is space on the stack (falls back to heap if there isn't)
						if (top + 4 >= nodeStackArray.Count)
						{
							sQuadTreePerformanceWarning();
							nodeStackArray.Resize(nodeStackArray.Count << 1);
							nodeStack = nodeStackArray.AsSpan();
						}

						// Push them onto the stack
						childIds.StoreInt4(MemoryMarshal.Cast<NodeID, uint32>(nodeStack.Slice(top, 4)));
						top += numResults;
					}
				}
				--top;
			}
			while (top >= 0);

		}

		// Test that the root node was not swapped while finding collision pairs.
		// This would mean that UpdateFinalize/DiscardOldTree ran during collision detection which should not be possible due to the way the jobs are scheduled.
		JPH.Assert(Volatile.Read(ref rootNode.mIndex) != cInvalidNodeIndex);
		JPH.Assert(Unsafe.AreSame(ref rootNode, ref GetCurrentRoot()));
	}


	/// <summary>Constants</summary>
	private const uint32 cInvalidNodeIndex = 0xffffffff; // Value used to indicate node index is invalid
	/// <summary>Invalid bounding box using cLargeFloat</summary>
	private static readonly AABox cInvalidBounds = new(Vec3.sReplicate(cLargeFloat), Vec3.sReplicate(-cLargeFloat));

	/// <summary>We alternate between two trees in order to let collision queries complete in parallel to adding/removing objects to the tree</summary>
	private struct RootNode
	{
		public RootNode() { }

		/// <summary>Get the ID of the root node</summary>
		public readonly NodeID GetNodeID() => NodeID.sFromNodeIndex(Volatile.Read(in mIndex));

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
	private void GetBodyLocation(List<Tracking> tracking, BodyID bodyID, out uint32 nodeIdx, out uint32 childIdx)
	{
		uint32 bodyLocation = Volatile.Read(ref CollectionsMarshal.AsSpan(tracking)[(int)bodyID.GetIndex()].mBodyLocation);
		JPH.Assert(bodyLocation != Tracking.cInvalidBodyLocation);
		nodeIdx = bodyLocation & 0x3fffffff;
		childIdx = bodyLocation >> 30;
		JPH.Assert(mAllocator.Get(nodeIdx).mChildNodeID[(int)childIdx] == bodyID, "Make sure that the body is in the node where it should be");
	}

	private void SetBodyLocation(List<Tracking> tracking, BodyID bodyID, uint32 nodeIdx, uint32 childIdx)
	{
		JPH.Assert(nodeIdx <= 0x3fffffff);
		JPH.Assert(childIdx < 4);
		JPH.Assert(mAllocator.Get(nodeIdx).mChildNodeID[(int)childIdx] == bodyID, "Make sure that the body is in the node where it should be");
		Volatile.Write(ref CollectionsMarshal.AsSpan(tracking)[(int)bodyID.GetIndex()].mBodyLocation, nodeIdx + (childIdx << 30));

#if JPH_ENABLE_ASSERTS
		uint32 v1, v2;
		GetBodyLocation(tracking, bodyID, out v1, out v2);
		JPH.Assert(v1 == nodeIdx);
		JPH.Assert(v2 == childIdx);
#endif
	}

	private static void sInvalidateBodyLocation(List<Tracking> tracking, BodyID bodyID) => Volatile.Write(ref CollectionsMarshal.AsSpan(tracking)[(int)bodyID.GetIndex()].mBodyLocation, Tracking.cInvalidBodyLocation);

	/// <summary>Get the current root of the tree</summary>
	// JPH_INLINE const RootNode &	GetCurrentRoot() const				{ return mRootNode[mRootNodeIndex]; }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private ref RootNode GetCurrentRoot() => ref mRootNode[(int)Volatile.Read(ref mRootNodeIndex)];

	/// <summary>Depending on if inNodeID is a body or tree node return the bounding box</summary>
	private AABox GetNodeOrBodyBounds(BodyVector bodies, NodeID nodeID)
	{
		if (nodeID.IsNode())
		{
			// It is a node
			uint32 nodeIdx = nodeID.GetNodeIndex();
			ref readonly Node node = ref mAllocator.Get(nodeIdx);

			AABox bounds = new();
			node.GetNodeBounds(out bounds);
			return bounds;
		}
		else
		{
			// It is a body
			return bodies[(int)nodeID.GetBodyID().GetIndex()].GetWorldSpaceBounds();
		}
	}

	/// <summary>Mark node and all of its parents as changed</summary>
	private void MarkNodeAndParentsChanged(uint32 nodeIndex)
	{
		uint32 nodeIdx = nodeIndex;

		do
		{
			// If node has changed, parent will be too
			ref Node node = ref mAllocator.Get(nodeIdx);
			if (Volatile.Read(ref node.mIsChanged) != 0)
				break;

			// Mark node as changed
			Volatile.Write(ref node.mIsChanged, 1);

			// Get our parent
			nodeIdx = Volatile.Read(ref node.mParentNodeIndex);
		}
		while (nodeIdx != cInvalidNodeIndex);
	}

	/// <summary>Widen parent bounds of node inNodeIndex to encapsulate inNewBounds, also mark node and all of its parents as changed</summary>
	private void WidenAndMarkNodeAndParentsChanged(uint32 nodeIndex, in AABox newBounds)
	{
		uint32 nodeIdx = nodeIndex;

		for (;;)
		{
			// Mark node as changed
			ref Node node = ref mAllocator.Get(nodeIdx);
			Volatile.Write(ref node.mIsChanged, 1);

			// Get our parent
			uint32 parentIdx = Volatile.Read(ref node.mParentNodeIndex);
			if (parentIdx == cInvalidNodeIndex)
				break;

			// Find which child of the parent we're in
			ref Node parentNode = ref mAllocator.Get(parentIdx);
			NodeID nodeId = NodeID.sFromNodeIndex(nodeIdx);
			int childIdx = -1;
			for (int i = 0; i < 4; ++i)
				if (parentNode.mChildNodeID[i] == nodeId)
				{
					// Found one, set the node index and child index and update the bounding box too
					childIdx = i;
					break;
				}
			JPH.Assert(childIdx != -1, "Nodes don't get removed from the tree, we must have found it");

			// To avoid any race conditions with other threads we only enlarge bounding boxes
			if (!parentNode.EncapsulateChildBounds(childIdx, newBounds))
			{
				// No changes to bounding box, only marking as changed remains to be done
				if (Volatile.Read(ref parentNode.mIsChanged) == 0)
					MarkNodeAndParentsChanged(parentIdx);
				break;
			}

			// Update node index
			nodeIdx = parentIdx;
		}
	}

	/// <summary>Allocate a new node</summary>
	private uint32 AllocateNode(bool isChanged)
	{
		uint32 index = mAllocator.ConstructObject(new Node(isChanged));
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
	private bool TryInsertLeaf(List<Tracking> tracking, int nodeIndex, NodeID leafID, in AABox leafBounds, int leafNumBodies)
	{
		// Tentatively assign the node as parent
		bool leafIsNode = leafID.IsNode();
		if (leafIsNode)
		{
			uint32 leafIdx = leafID.GetNodeIndex();
			Volatile.Write(ref mAllocator.Get(leafIdx).mParentNodeIndex, (uint32)nodeIndex);
		}

		// Fetch node that we're adding to
		ref Node node = ref mAllocator.Get((uint32)nodeIndex);

		// Find an empty child
		for (uint32 childIdx = 0; childIdx < 4; ++childIdx)
			if (node.mChildNodeID[(int)childIdx].CompareExchange(NodeID.sInvalid(), leafID)) // Check if we can claim it
			{
				// We managed to add it to the node

				// If leaf was a body, we need to update its bookkeeping
				if (!leafIsNode)
					SetBodyLocation(tracking, leafID.GetBodyID(), (uint32)nodeIndex, childIdx);

				// Now set the bounding box making the child valid for queries
				node.SetChildBounds((int)childIdx, leafBounds);

				// Widen the bounds for our parents too
				WidenAndMarkNodeAndParentsChanged((uint32)nodeIndex, leafBounds);

				// Update body counter
				Interlocked.Add(ref mNumBodies, (uint32)leafNumBodies);

				// And we're done
				return true;
			}

		return false;
	}

	/// <summary>Try to replace the existing root with a new root that contains both the existing root and the new leaf</summary>
	private bool TryCreateNewRoot(List<Tracking> tracking, ref uint32 rootNodeIndex, NodeID leafID, in AABox leafBounds, int leafNumBodies)
	{
		// Fetch old root
		uint32 rootIdx = Volatile.Read(ref rootNodeIndex);
		ref Node root = ref mAllocator.Get(rootIdx);

		// Create new root, mark this new root as changed as we're not creating a very efficient tree at this point
		uint32 newRootIdx = AllocateNode(true);
		ref Node newRoot = ref mAllocator.Get(newRootIdx);

		// First child is current root, note that since the tree may be modified concurrently we cannot assume that the bounds of our child will be correct so we set a very large bounding box
		newRoot.mChildNodeID[0] = NodeID.sFromNodeIndex(rootIdx);
		newRoot.SetChildBounds(0, new AABox(Vec3.sReplicate(-cLargeFloat), Vec3.sReplicate(cLargeFloat)));

		// Second child is new leaf
		newRoot.mChildNodeID[1] = leafID;
		newRoot.SetChildBounds(1, leafBounds);

		// Tentatively assign new root as parent
		bool leafIsNode = leafID.IsNode();
		if (leafIsNode)
		{
			uint32 leafIdx = leafID.GetNodeIndex();
			Volatile.Write(ref mAllocator.Get(leafIdx).mParentNodeIndex, newRootIdx);
		}

		// Try to swap it
		if (PortAtomic.CompareExchange(ref rootNodeIndex, ref rootIdx, newRootIdx))
		{
			// We managed to set the new root

			// If leaf was a body, we need to update its bookkeeping
			if (!leafIsNode)
				SetBodyLocation(tracking, leafID.GetBodyID(), newRootIdx, 1);

			// Store parent node for old root
			Volatile.Write(ref root.mParentNodeIndex, newRootIdx);

			// Update body counter
			Interlocked.Add(ref mNumBodies, (uint32)leafNumBodies);

			// And we're done
			return true;
		}

		// Failed to swap, someone else must have created a new root, try again
		mAllocator.DestructObject(newRootIdx);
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

	private NodeID BuildTree(BodyVector bodies, List<Tracking> tracking, Span<NodeID> nodeIDs, uint maxDepthMarkChanged, out AABox outBounds)
	{
		// Trivial case: No bodies in tree
		if (nodeIDs.Length == 0)
		{
			outBounds = cInvalidBounds;
			return NodeID.sInvalid();
		}

		// Trivial case: When we have 1 body or node, return it
		if (nodeIDs.Length == 1)
		{
			if (nodeIDs[0].IsNode())
			{
				// When returning an existing node as root, ensure that no parent has been set
				ref Node node = ref mAllocator.Get(nodeIDs[0].GetNodeIndex());
				Volatile.Write(ref node.mParentNodeIndex, cInvalidNodeIndex);
			}
			outBounds = GetNodeOrBodyBounds(bodies, nodeIDs[0]);
			return nodeIDs[0];
		}

		// Calculate centers of all bodies that are to be inserted
		// Port: the source's centers buffer is uninitialised, every element is written by the loop below before it is read, so the array is not zeroed
		Vec3[] centers = GC.AllocateUninitializedArray<Vec3>(nodeIDs.Length);
		// JPH_ASSERT(IsAligned(centers, JPH_VECTOR_ALIGNMENT)); (no C# form: managed references have no address to align)
		int c = 0;
		for (int n = 0, nEnd = nodeIDs.Length; n < nEnd; ++n, ++c)
			centers[c] = GetNodeOrBodyBounds(bodies, nodeIDs[n]).GetCenter();

		// The algorithm is a recursive tree build, but to avoid the call overhead we keep track of a stack here
		// static_assert(sizeof(StackEntry) == 64);
		Span<BuildTree_StackEntry> stack = stackalloc BuildTree_StackEntry[cStackSize / 4]; // We don't process 4 at a time in this loop but 1, so the stack can be 4x as small
		int top = 0;

		// Create root node
		stack[0].mNodeIdx = AllocateNode(maxDepthMarkChanged > 0);
		stack[0].mChildIdx = -1;
		stack[0].mDepth = 0;
		stack[0].mNodeBoundsMin = Vec3.sReplicate(cLargeFloat);
		stack[0].mNodeBoundsMax = Vec3.sReplicate(-cLargeFloat);
		sPartition4(nodeIDs, centers, 0, nodeIDs.Length, stack[0].mSplit);

		for (;;)
		{
			ref BuildTree_StackEntry curStack = ref stack[top];

			// Next child
			curStack.mChildIdx++;

			// Check if all children processed
			if (curStack.mChildIdx >= 4)
			{
				// Terminate if there's nothing left to pop
				if (top <= 0)
					break;

				// Add our bounds to our parents bounds
				ref BuildTree_StackEntry prevStack = ref stack[top - 1];
				prevStack.mNodeBoundsMin = Vec3.sMin(prevStack.mNodeBoundsMin, curStack.mNodeBoundsMin);
				prevStack.mNodeBoundsMax = Vec3.sMax(prevStack.mNodeBoundsMax, curStack.mNodeBoundsMax);

				// Store parent node
				ref Node node = ref mAllocator.Get(curStack.mNodeIdx);
				Volatile.Write(ref node.mParentNodeIndex, prevStack.mNodeIdx);

				// Store this node's properties in the parent node
				ref Node parentNode = ref mAllocator.Get(prevStack.mNodeIdx);
				parentNode.mChildNodeID[prevStack.mChildIdx] = NodeID.sFromNodeIndex(curStack.mNodeIdx);
				parentNode.SetChildBounds(prevStack.mChildIdx, new AABox(curStack.mNodeBoundsMin, curStack.mNodeBoundsMax));

				// Pop entry from stack
				--top;
			}
			else
			{
				// Get low and high index to bodies to process
				int low = curStack.mSplit[curStack.mChildIdx];
				int high = curStack.mSplit[curStack.mChildIdx + 1];
				int numBodies = high - low;

				if (numBodies == 1)
				{
					// Get body info
					NodeID childNodeId = nodeIDs[low];
					AABox bounds = GetNodeOrBodyBounds(bodies, childNodeId);

					// Update node
					ref Node node = ref mAllocator.Get(curStack.mNodeIdx);
					node.mChildNodeID[curStack.mChildIdx] = childNodeId;
					node.SetChildBounds(curStack.mChildIdx, bounds);

					if (childNodeId.IsNode())
					{
						// Update parent for this node
						ref Node childNode = ref mAllocator.Get(childNodeId.GetNodeIndex());
						Volatile.Write(ref childNode.mParentNodeIndex, curStack.mNodeIdx);
					}
					else
					{
						// Set location in tracking
						SetBodyLocation(tracking, childNodeId.GetBodyID(), curStack.mNodeIdx, (uint32)curStack.mChildIdx);
					}

					// Encapsulate bounding box in parent
					curStack.mNodeBoundsMin = Vec3.sMin(curStack.mNodeBoundsMin, bounds.mMin);
					curStack.mNodeBoundsMax = Vec3.sMax(curStack.mNodeBoundsMax, bounds.mMax);
				}
				else if (numBodies > 1)
				{
					// Allocate new node
					ref BuildTree_StackEntry newStack = ref stack[++top];
					JPH.Assert(top < cStackSize / 4);
					uint32 nextDepth = curStack.mDepth + 1;
					newStack.mNodeIdx = AllocateNode(maxDepthMarkChanged > nextDepth);
					newStack.mChildIdx = -1;
					newStack.mDepth = nextDepth;
					newStack.mNodeBoundsMin = Vec3.sReplicate(cLargeFloat);
					newStack.mNodeBoundsMax = Vec3.sReplicate(-cLargeFloat);
					sPartition4(nodeIDs, centers, low, high, newStack.mSplit);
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
	private static void sPartition(Span<NodeID> nodeIDs, Span<Vec3> nodeCenters, int number, out int midPoint)
	{
		// Handle trivial case
		if (number <= 4)
		{
			midPoint = number / 2;
			return;
		}

		// Port: the source indexes raw pointers; the spans are walked through refs, with their lengths asserted, so there is no bounds check per element
		JPH.Assert(number <= nodeIDs.Length && number <= nodeCenters.Length);
		ref NodeID nodeIds = ref MemoryMarshal.GetReference(nodeIDs);
		ref Vec3 node_centers = ref MemoryMarshal.GetReference(nodeCenters);

		// Calculate bounding box of box centers
		Vec3 centerMin = Vec3.sReplicate(cLargeFloat);
		Vec3 centerMax = Vec3.sReplicate(-cLargeFloat);
		// Port: walked with a ref that advances, instead of an index scaled per element
		ref Vec3 cPtr = ref node_centers;
		for (int c = 0, cEnd = number; c < cEnd; ++c)
		{
			Vec3 center = cPtr;
			centerMin = Vec3.sMin(centerMin, center);
			centerMax = Vec3.sMax(centerMax, center);
			cPtr = ref Unsafe.Add(ref cPtr, 1);
		}

		// Calculate split plane
		int dimension = (centerMax - centerMin).GetHighestComponentIndex();
		float split = 0.5f * (centerMin + centerMax)[(uint)dimension];

		// Port: the loops below only read one component, so the base is offset by the dimension once (the source's compiler does the same) and walked with refs that move with the indices
		ref float left = ref Unsafe.Add(ref Unsafe.As<Vec3, float>(ref node_centers), dimension);
		ref float right = ref Unsafe.Add(ref left, (nint)number * 4 - 4); // Element end - 1

		// Divide bodies
		nint start = 0, end = number;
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
				ref NodeID idStart = ref Unsafe.Add(ref nodeIds, start);
				ref NodeID idEnd = ref Unsafe.Add(ref nodeIds, end - 1);
				(idStart, idEnd) = (idEnd, idStart);
				ref Vec3 centerStart = ref Unsafe.Add(ref node_centers, start);
				ref Vec3 centerEnd = ref Unsafe.Add(ref node_centers, end - 1);
				(centerStart, centerEnd) = (centerEnd, centerStart);
				++start;
				left = ref Unsafe.Add(ref left, 4);
				--end;
				right = ref Unsafe.Add(ref right, -4);
			}
		}
		JPH.Assert(start == end);

		if (start > 0 && start < number)
		{
			// Success!
			midPoint = (int)start;
		}
		else
		{
			// Failed to divide bodies
			midPoint = number / 2;
		}
	}

	/// <summary>
	/// Sorts ioNodeIDs from inBegin to (but excluding) inEnd spatially into 4 groups.
	/// outSplit needs to be 5 ints long, when the function returns each group runs from outSplit[i] to (but excluding) outSplit[i + 1]
	/// After the function returns ioNodeIDs and ioNodeCenters will be shuffled
	/// </summary>
	private static void sPartition4(Span<NodeID> nodeIDs, Span<Vec3> nodeCenters, int begin, int end, Span<int> split)
	{
		Span<NodeID> nodeIds = nodeIDs.Slice(begin);
		Span<Vec3> node_centers = nodeCenters.Slice(begin);
		int number = end - begin;

		// Partition entire range
		sPartition(nodeIds, node_centers, number, out split[2]);

		// Partition lower half
		sPartition(nodeIds, node_centers, split[2], out split[1]);

		// Partition upper half
		sPartition(nodeIds.Slice(split[2]), node_centers.Slice(split[2]), number - split[2], out split[3]);

		// Convert to proper range
		split[0] = begin;
		split[1] += begin;
		split[2] += begin;
		split[3] += split[2];
		split[4] = end;
	}

#if DEBUG
	private struct ValidateTree_StackEntry
	{
		public ValidateTree_StackEntry(uint32 nodeIndex, uint32 parentNodeIndex) { mNodeIndex = nodeIndex; mParentNodeIndex = parentNodeIndex; }

		public uint32 mNodeIndex;
		public uint32 mParentNodeIndex;
	}

	/// <summary>
	/// Validate that the tree is consistent.
	/// Note: This function only works if the tree is not modified while we're traversing it.
	/// </summary>
	private void ValidateTree(BodyVector bodies, List<Tracking> tracking, uint32 nodeIndex, uint32 numExpectedBodies)
	{
		// Root should be valid
		JPH.Assert(nodeIndex != cInvalidNodeIndex);

		// To avoid call overhead, create a stack in place
		using var stack = new LocalList<ValidateTree_StackEntry>(stackalloc ValidateTree_StackEntry[cStackSize]);
		stack.EnsureCapacity(cStackSize);
		stack.Add(new ValidateTree_StackEntry(nodeIndex, cInvalidNodeIndex));

		uint32 numBodies = 0;

		do
		{
			// Copy entry from the stack
			ValidateTree_StackEntry curStack = stack[^1];
			stack.RemoveAt(stack.Count - 1);

			// Validate parent
			ref readonly Node node = ref mAllocator.Get(curStack.mNodeIndex);
			JPH.Assert(Volatile.Read(in node.mParentNodeIndex) == curStack.mParentNodeIndex);

			// Validate that when a parent is not-changed that all of its children are also
			JPH.Assert(curStack.mParentNodeIndex == cInvalidNodeIndex || Volatile.Read(in mAllocator.Get(curStack.mParentNodeIndex).mIsChanged) != 0 || Volatile.Read(in node.mIsChanged) == 0);

			// Loop children
			for (uint32 i = 0; i < 4; ++i)
			{
				NodeID childNodeId = node.mChildNodeID[(int)i];
				if (childNodeId.IsValid())
				{
					if (childNodeId.IsNode())
					{
						// Child is a node, recurse
						uint32 childIdx = childNodeId.GetNodeIndex();
						stack.Add(new ValidateTree_StackEntry(childIdx, curStack.mNodeIndex));

						// Validate that the bounding box is bigger or equal to the bounds in the tree
						// Bounding box could also be invalid if all children of our child were removed
						AABox childBounds = new();
						node.GetChildBounds((int)i, out childBounds);
						AABox realChildBounds = new();
						mAllocator.Get(childIdx).GetNodeBounds(out realChildBounds);
						JPH.Assert(childBounds.Contains(realChildBounds) || !realChildBounds.IsValid());
					}
					else
					{
						// Increment number of bodies found
						++numBodies;

						// Check if tracker matches position of body
						uint32 nodeIdx, childIdx;
						GetBodyLocation(tracking, childNodeId.GetBodyID(), out nodeIdx, out childIdx);
						JPH.Assert(nodeIdx == curStack.mNodeIndex);
						JPH.Assert(childIdx == i);

						// Validate that the body cached bounds still match the actual bounds
						Body body = bodies[(int)childNodeId.GetBodyID().GetIndex()];
						body.ValidateCachedBounds();

						// Validate that the node bounds are bigger or equal to the body bounds
						AABox bodyBounds = new();
						node.GetChildBounds((int)i, out bodyBounds);
						JPH.Assert(bodyBounds.Contains(body.GetWorldSpaceBounds()));
					}
				}
			}
		}
		while (stack.Count != 0);

		// Check that the amount of bodies in the tree matches our counter
		JPH.Assert(numBodies == numExpectedBodies);
	}
#endif


	/// <summary>Allocator that controls adding / freeing nodes</summary>
	private FixedSizeFreeList<Node> mAllocator = null!;

	/// <summary>This is a list of nodes that must be deleted after the trees are swapped and the old tree is no longer in use</summary>
	private FixedSizeFreeList<Node>.Batch mFreeNodeBatch = new();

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
	private readonly RootNode[] mRootNode = [new RootNode(), new RootNode()];
	private uint32 mRootNodeIndex = 0; // atomic<uint32>

	/// <summary>Flag to keep track of changes to the broadphase, if false, we don't need to UpdatePrepare/Finalize()</summary>
	private bool mIsDirty = false; // atomic<bool>


	/// <summary>Debug function to get the depth of the tree from node inNodeID</summary>
	private uint GetMaxTreeDepth(in NodeID nodeID)
	{
		// Reached a leaf?
		if (!nodeID.IsValid() || nodeID.IsBody())
			return 0;

		// Recurse to children
		uint maxDepth = 0;
		ref readonly Node node = ref mAllocator.Get(nodeID.GetNodeIndex());
		foreach (NodeID childNodeId in node.mChildNodeID)
		{
			uint childDepth = GetMaxTreeDepth(childNodeId);
			maxDepth = (maxDepth < childDepth ? childDepth : maxDepth);
		}
		return maxDepth + 1;
	}

	/// <summary>Port: the source's resize of the node stack onto the heap, kept out of line so that WalkTree stays small enough to inline</summary>
	[MethodImpl(MethodImplOptions.NoInlining)]
	private static Span<NodeID> GrowStack<Visitor>(scoped Span<NodeID> stack, ref Visitor visitor)
		where Visitor : struct, IQuadTreeVisitor, allows ref struct
	{
		sQuadTreePerformanceWarning();
		NodeID[] newStack = new NodeID[stack.Length << 1];
		stack.CopyTo(newStack);
		visitor.OnStackResized((size_t)newStack.Length);
		return newStack;
	}

	/// <summary>Walk the node tree calling the Visitor::VisitNodes for each node encountered and Visitor::VisitBody for each body encountered</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: the source's node stack is uninitialised; entries are written before they are read
	private void WalkTree<Visitor>(ObjectLayerFilter objectLayerFilter, List<Tracking> tracking, ref Visitor visitor, scoped Span<NodeID> nodeStack)
		where Visitor : struct, IQuadTreeVisitor, allows ref struct
	{
		// Port: the stack is allocated by the caller (stackalloc, uninitialised as in the source, sized cStackSize) because a method with stackalloc is never inlined
		// Get the root
		ref RootNode rootNode = ref GetCurrentRoot();

		nodeStack[0] = rootNode.GetNodeID();
		int top = 0;
		do
		{
			// Check if node is a body
			NodeID childNodeId = nodeStack[top];
			if (childNodeId.IsBody())
			{
				// Track amount of bodies visited

				BodyID bodyId = childNodeId.GetBodyID();
				ObjectLayer objectLayer = Volatile.Read(ref CollectionsMarshal.AsSpan(tracking)[(int)bodyId.GetIndex()].mObjectLayer); // We're not taking a lock on the body, so it may be in the process of being removed so check if the object layer is invalid
				if (objectLayer != cObjectLayerInvalid && objectLayerFilter.ShouldCollide(objectLayer))
				{
					// Track amount of hits

					// Start track time the collector takes

					// We found a body we collide with, call our visitor
					visitor.VisitBody(bodyId, top);

					// End track time the collector takes

					// Check if we're done
					if (visitor.ShouldAbort())
						break;
				}
			}
			else if (childNodeId.IsValid())
			{

				// Ensure there is space on the stack (falls back to heap if there isn't)
				if (top + 4 >= nodeStack.Length)
					nodeStack = GrowStack(nodeStack, ref visitor);

				// Process normal node
				ref readonly Node node = ref mAllocator.Get(childNodeId.GetNodeIndex());
				// JPH_ASSERT(IsAligned(&node, JPH_CACHE_LINE_SIZE)); (no C# form: managed references have no address to align)

				// Load bounds of 4 children
				Vec4 boundsMinx, boundsMiny, boundsMinz, boundsMaxx, boundsMaxy, boundsMaxz;
				node.LoadChildBounds(out boundsMinx, out boundsMiny, out boundsMinz, out boundsMaxx, out boundsMaxy, out boundsMaxz);

				// Load ids for 4 children
				UVec4 childIds = node.LoadChildNodeIDs();

				// Check which sub nodes to visit
				int numResults = visitor.VisitNodes(boundsMinx, boundsMiny, boundsMinz, boundsMaxx, boundsMaxy, boundsMaxz, ref childIds, top);
				childIds.StoreInt4(MemoryMarshal.Cast<NodeID, uint32>(nodeStack.Slice(top, 4)));
				top += numResults;
			}

			// Fetch next node until we find one that the visitor wants to see
			do
				--top;
			while (top >= 0 && !visitor.ShouldVisitNode(top));
		}
		while (top >= 0);

	}

}
