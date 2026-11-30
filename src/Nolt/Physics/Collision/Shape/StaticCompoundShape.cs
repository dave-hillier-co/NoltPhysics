// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Class that constructs a StaticCompoundShape. Note that if you only want a compound of 1 shape, use a RotatedTranslatedShape instead.
/// </summary>
public class StaticCompoundShapeSettings : CompoundShapeSettings
{
	/// <summary>
	/// Create a shape according to the settings specified by this object.
	/// Note when there is only 1 sub shape, this will create a RotatedTranslatedShape, or when the sub shape has no rotation/translation, it will return the child shape itself.
	/// </summary>
	public override Result<Shape> Create()
	{
		TempAllocatorMalloc allocator = new();
		return Create(allocator);
	}

	/// <summary>
	/// Specialization of Create() function that allows specifying a temp allocator to avoid temporary memory allocations on the heap
	/// </summary>
	public Result<Shape> Create(TempAllocator tempAllocator)
	{
		if (mCachedResult.IsEmpty())
		{
			if (mSubShapes.Count == 0)
			{
				// It's an error to create a compound with no subshapes (the compound cannot encode this)
				mCachedResult.SetError("Compound needs a sub shape!");
			}
			else if (mSubShapes.Count == 1)
			{
				// If there's only 1 part we don't need a StaticCompoundShape
				ref readonly SubShapeSettings s = ref CollectionsMarshal.AsSpan(mSubShapes)[0];
				if (s.mPosition == Vec3.sZero()
					&& s.mRotation == Quat.sIdentity())
				{
					// No rotation or translation, we can use the shape directly
					if (s.mShapePtr != null)
						mCachedResult.Set(s.mShapePtr);
					else if (s.mShape != null)
						mCachedResult = s.mShape.Create();
					else
						mCachedResult.SetError("Sub shape is null!");
				}
				else
				{
					// We can use a RotatedTranslatedShape instead
					RotatedTranslatedShapeSettings settings = new();
					settings.mPosition = s.mPosition;
					settings.mRotation = s.mRotation;
					settings.mInnerShape = s.mShape;
					settings.mInnerShapePtr = s.mShapePtr;
					Shape shape = new RotatedTranslatedShape(settings, ref mCachedResult);
				}
			}
			else
			{
				// Build a regular compound shape
				Shape shape = new StaticCompoundShape(this, tempAllocator, ref mCachedResult);
			}
		}
		return mCachedResult;
	}
}

/// <summary>
/// A compound shape, sub shapes can be rotated and translated.
/// Sub shapes cannot be modified once the shape is constructed.
/// Shifts all child objects so that they're centered around the center of mass.
/// </summary>
public class StaticCompoundShape : CompoundShape
{
	/// <summary>
	/// Constructor
	/// </summary>
	public StaticCompoundShape() : base(EShapeSubType.StaticCompound) { }

	/// <summary>
	/// Hoisted local struct of the constructor: the algorithm is a recursive tree build, but to avoid the call overhead we keep track of a stack
	/// </summary>
	private struct StaticCompoundShape_StackEntry
	{
		public StaticCompoundShape_StackEntry() { }

		public uint32 mNodeIdx;					// Node index of node that is generated
		public int mChildIdx;					// Index of child that we're currently processing

		[System.Runtime.CompilerServices.InlineArray(5)]
		public struct mSplit_Array { private int mElement0; }
		public mSplit_Array mSplit;				// Indices where the node ID's have been split to form 4 partitions

		public AABox mBounds = new();					// Bounding box of this node
	}

	/// <summary>
	/// Constructor
	/// </summary>
	public unsafe StaticCompoundShape(StaticCompoundShapeSettings settings, TempAllocator tempAllocator, ref Result<Shape> result) :
		base(EShapeSubType.StaticCompound, settings, out result)
	{
		// Check that there's at least 1 shape
		uint num_subshapes = (uint)settings.mSubShapes.Count;
		if (num_subshapes < 2)
		{
			result.SetError("Compound needs at least 2 sub shapes, otherwise you should use a RotatedTranslatedShape!");
			return;
		}

		// Keep track of total mass to calculate center of mass
		float mass = 0.0f;

		mSubShapes.Resize((int)num_subshapes);
		for (uint i = 0; i < num_subshapes; ++i)
		{
			ref readonly CompoundShapeSettings.SubShapeSettings shape = ref CollectionsMarshal.AsSpan(settings.mSubShapes)[(int)i];

			// Start constructing the runtime sub shape
			ref SubShape out_shape = ref CollectionsMarshal.AsSpan(mSubShapes)[(int)i];
			if (!out_shape.FromSettings(shape, out result))
				return;

			// Calculate mass properties of child
			MassProperties child = out_shape.mShape.GetMassProperties();

			// Accumulate center of mass
			mass += child.mMass;
			mCenterOfMass += out_shape.GetPositionCOM() * child.mMass;
		}

		if (mass > 0.0f)
			mCenterOfMass /= mass;

		// Cache the inner radius as it can take a while to recursively iterate over all sub shapes
		CalculateInnerRadius();

		// Temporary storage for the bounding boxes of all shapes
		uint bounds_size = num_subshapes * (uint)Unsafe.SizeOf<AABox>();
		AABox* bounds = (AABox*)tempAllocator.Allocate(bounds_size);
		try
		{
			// Temporary storage for body indexes (we're shuffling them)
			uint body_idx_size = num_subshapes * 4;
			uint* body_idx = (uint*)tempAllocator.Allocate(body_idx_size);
			try
			{
				// Shift all shapes so that the center of mass is now at the origin and calculate bounds
				for (uint i = 0; i < num_subshapes; ++i)
				{
					ref SubShape shape = ref CollectionsMarshal.AsSpan(mSubShapes)[(int)i];

					// Shift the shape so it's centered around our center of mass
					shape.SetPositionCOM(shape.GetPositionCOM() - mCenterOfMass);

					// Transform the shape's bounds into our local space
					Mat44 transform = Mat44.sRotationTranslation(shape.GetRotation(), shape.GetPositionCOM());
					AABox shape_bounds = shape.mShape.GetWorldSpaceBounds(transform, Vec3.sOne());

					// Store bounds and body index for tree construction
					bounds[i] = shape_bounds;
					body_idx[i] = i;

					// Update our local bounds
					mLocalBounds.Encapsulate(shape_bounds);
				}

				// The algorithm is a recursive tree build, but to avoid the call overhead we keep track of a stack here
				uint stack_size = num_subshapes * (uint)Unsafe.SizeOf<StaticCompoundShape_StackEntry>();
				StaticCompoundShape_StackEntry* stack = (StaticCompoundShape_StackEntry*)tempAllocator.Allocate(stack_size);
				try
				{
					int top = 0;

					// Reserve enough space so that every sub shape gets its own leaf node
					uint next_node_idx = 0;
					mNodes.Resize((int)(num_subshapes + (num_subshapes + 2) / 3)); // = Sum(num_subshapes * 4^-i) with i = [0, Inf].

					// Create root node
					stack[0].mNodeIdx = next_node_idx++;
					stack[0].mChildIdx = -1;
					stack[0].mBounds = new AABox();
					sPartition4(new Span<uint>(body_idx, (int)num_subshapes), new Span<AABox>(bounds, (int)num_subshapes), 0, (int)num_subshapes, stack[0].mSplit);

					for (;;)
					{
						ref StaticCompoundShape_StackEntry cur_stack = ref stack[top];

						// Next child
						cur_stack.mChildIdx++;

						// Check if all children processed
						if (cur_stack.mChildIdx >= 4)
						{
							// Terminate if there's nothing left to pop
							if (top <= 0)
								break;

							// Add our bounds to our parents bounds
							ref StaticCompoundShape_StackEntry prev_stack = ref stack[top - 1];
							prev_stack.mBounds.Encapsulate(cur_stack.mBounds);

							// Store this node's properties in the parent node
							ref Node parent_node = ref CollectionsMarshal.AsSpan(mNodes)[(int)prev_stack.mNodeIdx];
							parent_node.mNodeProperties[prev_stack.mChildIdx] = cur_stack.mNodeIdx;
							parent_node.SetChildBounds((uint)prev_stack.mChildIdx, cur_stack.mBounds);

							// Pop entry from stack
							--top;
						}
						else
						{
							// Get low and high index to bodies to process
							int low = cur_stack.mSplit[cur_stack.mChildIdx];
							int high = cur_stack.mSplit[cur_stack.mChildIdx + 1];
							int num_bodies = high - low;

							if (num_bodies == 0)
							{
								// Mark invalid
								ref Node node = ref CollectionsMarshal.AsSpan(mNodes)[(int)cur_stack.mNodeIdx];
								node.SetChildInvalid((uint)cur_stack.mChildIdx);
							}
							else if (num_bodies == 1)
							{
								// Get body info
								uint child_node_idx = body_idx[low];
								ref readonly AABox child_bounds = ref bounds[low];

								// Update node
								ref Node node = ref CollectionsMarshal.AsSpan(mNodes)[(int)cur_stack.mNodeIdx];
								node.mNodeProperties[cur_stack.mChildIdx] = child_node_idx | IS_SUBSHAPE;
								node.SetChildBounds((uint)cur_stack.mChildIdx, child_bounds);

								// Encapsulate bounding box in parent
								cur_stack.mBounds.Encapsulate(child_bounds);
							}
							else
							{
								// Allocate new node
								ref StaticCompoundShape_StackEntry new_stack = ref stack[++top];
								JPH.Assert(top < (int)num_subshapes);
								new_stack.mNodeIdx = next_node_idx++;
								new_stack.mChildIdx = -1;
								new_stack.mBounds = new AABox();
								sPartition4(new Span<uint>(body_idx, (int)num_subshapes), new Span<AABox>(bounds, (int)num_subshapes), low, high, new_stack.mSplit);
							}
						}
					}

					// Resize nodes to actual size
					JPH.Assert(next_node_idx <= mNodes.Count);
					mNodes.Resize((int)next_node_idx);
					mNodes.TrimExcess();

					// Check if we ran out of bits for addressing a node
					if (next_node_idx > IS_SUBSHAPE)
					{
						result.SetError("Compound hierarchy has too many nodes");
						return;
					}

					// Check if we're not exceeding the amount of sub shape id bits
					if (GetSubShapeIDBitsRecursive() > SubShapeID.MaxBits)
					{
						result.SetError("Compound hierarchy is too deep and exceeds the amount of available sub shape ID bits");
						return;
					}

					result.Set(this);
				}
				finally
				{
					tempAllocator.Free(stack, stack_size);
				}
			}
			finally
			{
				tempAllocator.Free(body_idx, body_idx_size);
			}
		}
		finally
		{
			tempAllocator.Free(bounds, bounds_size);
		}
	}

	/// <summary>
	/// Hoisted visitor for CastRay (single hit)
	/// </summary>
	private ref struct CastRay_Visitor : IStaticCompoundVisitor
	{
		// Members of CompoundShape::CastRayVisitor

		/// <summary>
		/// Constructor
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CastRay_Visitor(in RayCast ray, StaticCompoundShape shape, in SubShapeIDCreator subShapeIDCreator, ref RayCastResult hit)
		{
			mRay = ref ray;
			mHit = ref hit;
			mSubShapeIDCreator = subShapeIDCreator;
			mSubShapeBits = shape.GetSubShapeIDBits();

			// Determine ray properties of cast
			mInvDirection.Set(ray.mDirection);
		}

		/// <summary>
		/// Returns true when collision detection should abort because it's not possible to find a better hit
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => mHit.mFraction <= 0.0f;

		/// <summary>
		/// Test ray against 4 bounding boxes and returns the distance where the ray enters the bounding box
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Vec4 TestBounds(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ) => RayAABox4(mRay.mOrigin, mInvDirection, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

		/// <summary>
		/// Test the ray against a single subshape
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitShape(in CompoundShape.SubShape subShape, uint32 subShapeIndex)
		{
			// Create ID for sub shape
			SubShapeIDCreator shape2_sub_shape_id = mSubShapeIDCreator.PushID(subShapeIndex, mSubShapeBits);

			// Transform the ray
			Mat44 transform = Mat44.sInverseRotationTranslation(subShape.GetRotation(), subShape.GetPositionCOM());
			RayCast ray = mRay.Transformed(transform);
			if (subShape.mShape.CastRay(ray, shape2_sub_shape_id, ref mHit))
				mReturnValue = true;
		}

		public RayInvDirection mInvDirection;
		public ref readonly RayCast mRay;
		public ref RayCastResult mHit;
		public SubShapeIDCreator mSubShapeIDCreator;
		public uint mSubShapeBits;
		public bool mReturnValue = false;

		// Members of CastRay_Visitor

		/// <summary>
		/// Returns true when the node should be visited
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int stackTop) => mDistanceStack[stackTop] < mHit.mFraction;

		/// <summary>
		/// Test bounds of 4 children and sort them
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public int VisitNodes(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ, ref UVec4 properties, int stackTop)
		{
			// Test bounds of 4 children
			Vec4 distance = TestBounds(boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(distance, mHit.mFraction, ref properties, MemoryMarshal.CreateSpan(ref mDistanceStack[stackTop], cStackSize - stackTop));
		}

		[System.Runtime.CompilerServices.InlineArray(cStackSize)]
		public struct mDistanceStack_Array { private float mElement0; }
		public mDistanceStack_Array mDistanceStack;
	}

	/// <summary>
	/// See Shape::CastRay
	/// </summary>
	[System.Runtime.CompilerServices.SkipLocalsInit]
	public override bool CastRay(in RayCast ray, in SubShapeIDCreator subShapeIDCreator, ref RayCastResult hit)
	{
		CastRay_Visitor visitor = new(ray, this, subShapeIDCreator, ref hit);
		Span<uint> node_stack = stackalloc uint[cStackSize];
		WalkTree(ref visitor, node_stack);
		return visitor.mReturnValue;
	}

	/// <summary>
	/// Hoisted visitor for CastRay (collector variant)
	/// </summary>
	private ref struct CastRay_Visitor_2 : IStaticCompoundVisitor
	{
		// Members of CompoundShape::CastRayVisitorCollector

		/// <summary>
		/// Constructor
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CastRay_Visitor_2(in RayCast ray, in RayCastSettings rayCastSettings, StaticCompoundShape shape, in SubShapeIDCreator subShapeIDCreator, CastRayCollector collector, ShapeFilter shapeFilter)
		{
			mRay = ref ray;
			mCollector = collector;
			mSubShapeIDCreator = subShapeIDCreator;
			mSubShapeBits = shape.GetSubShapeIDBits();
			mRayCastSettings = rayCastSettings;
			mShapeFilter = shapeFilter;

			// Determine ray properties of cast
			mInvDirection.Set(ray.mDirection);
		}

		/// <summary>
		/// Returns true when collision detection should abort because it's not possible to find a better hit
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => mCollector.ShouldEarlyOut();

		/// <summary>
		/// Test ray against 4 bounding boxes and returns the distance where the ray enters the bounding box
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Vec4 TestBounds(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ) => RayAABox4(mRay.mOrigin, mInvDirection, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

		/// <summary>
		/// Test the ray against a single subshape
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitShape(in CompoundShape.SubShape subShape, uint32 subShapeIndex)
		{
			// Create ID for sub shape
			SubShapeIDCreator shape2_sub_shape_id = mSubShapeIDCreator.PushID(subShapeIndex, mSubShapeBits);

			// Transform the ray
			Mat44 transform = Mat44.sInverseRotationTranslation(subShape.GetRotation(), subShape.GetPositionCOM());
			RayCast ray = mRay.Transformed(transform);
			subShape.mShape.CastRay(ray, mRayCastSettings, shape2_sub_shape_id, mCollector, mShapeFilter);
		}

		public RayInvDirection mInvDirection;
		public ref readonly RayCast mRay;
		public CastRayCollector mCollector;
		public SubShapeIDCreator mSubShapeIDCreator;
		public uint mSubShapeBits;
		public RayCastSettings mRayCastSettings;
		public ShapeFilter mShapeFilter;

		// Members of CastRay_Visitor_2

		/// <summary>
		/// Returns true when the node should be visited
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int stackTop) => mDistanceStack[stackTop] < mCollector.GetEarlyOutFraction();

		/// <summary>
		/// Test bounds of 4 children and sort them
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public int VisitNodes(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ, ref UVec4 properties, int stackTop)
		{
			// Test bounds of 4 children
			Vec4 distance = TestBounds(boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(distance, mCollector.GetEarlyOutFraction(), ref properties, MemoryMarshal.CreateSpan(ref mDistanceStack[stackTop], cStackSize - stackTop));
		}

		[System.Runtime.CompilerServices.InlineArray(cStackSize)]
		public struct mDistanceStack_Array { private float mElement0; }
		public mDistanceStack_Array mDistanceStack;
	}

	/// <summary>
	/// See Shape::CastRay
	/// </summary>
	[System.Runtime.CompilerServices.SkipLocalsInit]
	public override void CastRay(in RayCast ray, in RayCastSettings rayCastSettings, in SubShapeIDCreator subShapeIDCreator, CastRayCollector collector, ShapeFilter shapeFilter = null)
	{
		shapeFilter ??= new ShapeFilter();

		shapeFilter ??= new ShapeFilter();

		// Test shape filter
		if (!shapeFilter.ShouldCollide(this, subShapeIDCreator.GetID()))
			return;

		CastRay_Visitor_2 visitor = new(ray, rayCastSettings, this, subShapeIDCreator, collector, shapeFilter);
		Span<uint> node_stack = stackalloc uint[cStackSize];
		WalkTree(ref visitor, node_stack);
	}

	/// <summary>
	/// Hoisted visitor for CollidePoint
	/// </summary>
	private struct CollidePoint_Visitor : IStaticCompoundVisitor
	{
		// Members of CompoundShape::CollidePointVisitor

		/// <summary>
		/// Constructor
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CollidePoint_Visitor(Vec3Arg point, StaticCompoundShape shape, in SubShapeIDCreator subShapeIDCreator, CollidePointCollector collector, ShapeFilter shapeFilter)
		{
			mPoint = point;
			mSubShapeIDCreator = subShapeIDCreator;
			mCollector = collector;
			mSubShapeBits = shape.GetSubShapeIDBits();
			mShapeFilter = shapeFilter;
		}

		/// <summary>
		/// Returns true when collision detection should abort because it's not possible to find a better hit
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => mCollector.ShouldEarlyOut();

		/// <summary>
		/// Test if point overlaps with 4 boxes, returns true for the ones that do
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBounds(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ) => AABox4VsPoint(mPoint, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

		/// <summary>
		/// Test the point against a single subshape
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitShape(in CompoundShape.SubShape subShape, uint32 subShapeIndex)
		{
			// Create ID for sub shape
			SubShapeIDCreator shape2_sub_shape_id = mSubShapeIDCreator.PushID(subShapeIndex, mSubShapeBits);

			// Transform the point
			Mat44 transform = Mat44.sInverseRotationTranslation(subShape.GetRotation(), subShape.GetPositionCOM());
			subShape.mShape.CollidePoint(transform * mPoint, shape2_sub_shape_id, mCollector, mShapeFilter);
		}

		public Vec3 mPoint;
		public SubShapeIDCreator mSubShapeIDCreator;
		public CollidePointCollector mCollector;
		public uint mSubShapeBits;
		public ShapeFilter mShapeFilter;

		// Members of CollidePoint_Visitor

		/// <summary>
		/// Returns true when the node should be visited
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int stackTop) => true;

		/// <summary>
		/// Test which nodes collide and sort them
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int VisitNodes(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ, ref UVec4 properties, int stackTop)
		{
			// Test if point overlaps with box
			UVec4 collides = TestBounds(boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);
			return CountAndSortTrues(collides, ref properties);
		}
	}

	/// <summary>
	/// See Shape::CollidePoint
	/// </summary>
	[System.Runtime.CompilerServices.SkipLocalsInit]
	public override void CollidePoint(Vec3Arg point, in SubShapeIDCreator subShapeIDCreator, CollidePointCollector collector, ShapeFilter shapeFilter = null)
	{
		shapeFilter ??= new ShapeFilter();

		CollidePoint_Visitor visitor = new(point, this, subShapeIDCreator, collector, shapeFilter);
		Span<uint> node_stack = stackalloc uint[cStackSize];
		WalkTree(ref visitor, node_stack);
	}

	/// <summary>
	/// Hoisted visitor for CollectTransformedShapes
	/// </summary>
	private struct CollectTransformedShapes_Visitor : IStaticCompoundVisitor
	{
		// Members of CompoundShape::CollectTransformedShapesVisitor

		/// <summary>
		/// Constructor
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CollectTransformedShapes_Visitor(in AABox box, StaticCompoundShape shape, Vec3Arg positionCOM, QuatArg rotation, Vec3Arg scale, in SubShapeIDCreator subShapeIDCreator, ref TransformedShapeCollector collector, ShapeFilter shapeFilter)
		{
			mBox = box;
			mLocalBox = new OrientedBox(Mat44.sInverseRotationTranslation(rotation, positionCOM), box);
			mPositionCOM = positionCOM;
			mRotation = rotation;
			mScale = scale;
			mSubShapeIDCreator = subShapeIDCreator;
			mCollector = collector;
			mSubShapeBits = shape.GetSubShapeIDBits();
			mShapeFilter = shapeFilter;
		}

		/// <summary>
		/// Returns true when collision detection should abort because it's not possible to find a better hit
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => mCollector.ShouldEarlyOut();

		/// <summary>
		/// Tests 4 bounding boxes against the query box, returns true for the ones that collide
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBounds(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ)
		{
			// Scale the bounding boxes of this node
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mScale, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Test which nodes collide
			return AABox4VsBox(mLocalBox, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);
		}

		/// <summary>
		/// Collect the transformed sub shapes for a single subshape
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitShape(in CompoundShape.SubShape subShape, uint32 subShapeIndex)
		{
			JPH.Assert(subShape.IsValidScale(mScale));

			// Create ID for sub shape
			SubShapeIDCreator sub_shape_id = mSubShapeIDCreator.PushID(subShapeIndex, mSubShapeBits);

			// Calculate world transform for sub shape
			Vec3 position = mPositionCOM + mRotation * (mScale * subShape.GetPositionCOM());
			Quat rotation = mRotation * subShape.GetRotation();

			// Recurse to sub shape
			subShape.mShape.CollectTransformedShapes(mBox, position, rotation, subShape.TransformScale(mScale), sub_shape_id, mCollector, mShapeFilter);
		}

		public AABox mBox = new();
		public OrientedBox mLocalBox;
		public Vec3 mPositionCOM;
		public Quat mRotation;
		public Vec3 mScale;
		public SubShapeIDCreator mSubShapeIDCreator;
		public TransformedShapeCollector mCollector;
		public uint mSubShapeBits;
		public ShapeFilter mShapeFilter;

		// Members of CollectTransformedShapes_Visitor

		/// <summary>
		/// Returns true when the node should be visited
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int stackTop) => true;

		/// <summary>
		/// Test which nodes collide and sort them
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int VisitNodes(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ, ref UVec4 properties, int stackTop)
		{
			// Test which nodes collide
			UVec4 collides = TestBounds(boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);
			return CountAndSortTrues(collides, ref properties);
		}
	}

	/// <summary>
	/// See Shape::CollectTransformedShapes
	/// </summary>
	[System.Runtime.CompilerServices.SkipLocalsInit]
	public override void CollectTransformedShapes(in AABox box, Vec3Arg positionCOM, QuatArg rotation, Vec3Arg scale, in SubShapeIDCreator subShapeIDCreator, TransformedShapeCollector collector, ShapeFilter shapeFilter)
	{
		// Test shape filter
		if (!shapeFilter.ShouldCollide(this, subShapeIDCreator.GetID()))
			return;

		CollectTransformedShapes_Visitor visitor = new(box, this, positionCOM, rotation, scale, subShapeIDCreator, ref collector, shapeFilter);
		Span<uint> node_stack = stackalloc uint[cStackSize];
		WalkTree(ref visitor, node_stack);
	}

	/// <summary>
	/// See: CompoundShape::GetIntersectingSubShapes
	/// </summary>
	[System.Runtime.CompilerServices.SkipLocalsInit]
	public override int GetIntersectingSubShapes(in AABox box, Span<uint> subShapeIndices)
	{
		GetIntersectingSubShapesVisitorSC<AABox> visitor = new(box, subShapeIndices);
		Span<uint> node_stack = stackalloc uint[cStackSize];
		WalkTree(ref visitor, node_stack);
		return visitor.GetNumResults();
	}

	/// <summary>
	/// See: CompoundShape::GetIntersectingSubShapes
	/// </summary>
	[System.Runtime.CompilerServices.SkipLocalsInit]
	public override int GetIntersectingSubShapes(in OrientedBox box, Span<uint> subShapeIndices)
	{
		GetIntersectingSubShapesVisitorSC<OrientedBox> visitor = new(box, subShapeIndices);
		Span<uint> node_stack = stackalloc uint[cStackSize];
		WalkTree(ref visitor, node_stack);
		return visitor.GetNumResults();
	}

	/// <summary>
	/// See Shape
	/// </summary>
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(mNodes);
	}

	/// <summary>
	/// See Shape::GetStats
	/// </summary>
	public override Stats GetStats() => new Stats((size_t)(Unsafe.SizeOf<StaticCompoundShape>() + mSubShapes.Count * Unsafe.SizeOf<SubShape>() + mNodes.Count * Unsafe.SizeOf<Node>()), 0);

	/// <summary>
	/// Register shape functions with the registry
	/// </summary>
	public static unsafe void sRegister()
	{
		ref ShapeFunctions f = ref ShapeFunctions.sGet(EShapeSubType.StaticCompound);
		f.mConstruct = () => new StaticCompoundShape();
		f.mColor = Color.sOrange;

		foreach (EShapeSubType s in sAllSubShapeTypes)
		{
			CollisionDispatch.sRegisterCollideShape(EShapeSubType.StaticCompound, s, &sCollideCompoundVsShape);
			CollisionDispatch.sRegisterCollideShape(s, EShapeSubType.StaticCompound, &sCollideShapeVsCompound);
			CollisionDispatch.sRegisterCastShape(s, EShapeSubType.StaticCompound, &sCastShapeVsCompound);
		}
	}

	/// <summary>
	/// See: Shape::RestoreBinaryState
	/// </summary>
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref mNodes);
	}

	/// <summary>
	/// Visitor for GetIntersectingSubShapes
	/// </summary>
	private ref struct GetIntersectingSubShapesVisitorSC<BoxType> : IStaticCompoundVisitor
	{
		// Members of CompoundShape::GetIntersectingSubShapesVisitor

		/// <summary>
		/// Constructor
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public GetIntersectingSubShapesVisitorSC(in BoxType box, Span<uint> subShapeIndices)
		{
			mBox = box;
			mSubShapeIndices = subShapeIndices;
			mMaxSubShapeIndices = subShapeIndices.Length;
		}

		/// <summary>
		/// Returns true when collision detection should abort because the buffer is full
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => mNumResults >= mMaxSubShapeIndices;

		/// <summary>
		/// Tests the box vs 4 bounding boxes, returns true for the ones that intersect
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBounds(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ)
		{
			// Test which bounding boxes collide
			if (typeof(BoxType) == typeof(AABox))
				return AABox4VsBox(Unsafe.As<BoxType, AABox>(ref Unsafe.AsRef(in mBox)), boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);
			else
				return AABox4VsBox(Unsafe.As<BoxType, OrientedBox>(ref Unsafe.AsRef(in mBox)), boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);
		}

		/// <summary>
		/// Records a hit
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitShape(in CompoundShape.SubShape subShape, uint32 subShapeIndex)
		{
			JPH.Assert(mNumResults < mMaxSubShapeIndices);
			mSubShapeIndices[mNumResults] = subShapeIndex;
			mNumResults++;
		}

		/// <summary>
		/// Get the number of indices that were found
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int GetNumResults() => mNumResults;

		private readonly BoxType mBox;
		private Span<uint> mSubShapeIndices;
		private readonly int mMaxSubShapeIndices;
		private int mNumResults = 0;

		// Members of GetIntersectingSubShapesVisitorSC

		/// <summary>
		/// Returns true when the node should be visited
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int stackTop) => true;

		/// <summary>
		/// Test if point overlaps with box
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int VisitNodes(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ, ref UVec4 properties, int stackTop)
		{
			// Test if point overlaps with box
			UVec4 collides = TestBounds(boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);
			return CountAndSortTrues(collides, ref properties);
		}
	}

	/// <summary>
	/// Sorts ioBodyIdx spatially into 2 groups. Second groups starts at ioBodyIdx + outMidPoint.
	/// After the function returns ioBodyIdx and ioBounds will be shuffled
	/// </summary>
	private static void sPartition(Span<uint> bodyIdx, Span<AABox> bounds, out int midPoint)
	{
		// Handle trivial case
		if (bodyIdx.Length <= 4)
		{
			midPoint = bodyIdx.Length / 2;
			return;
		}

		// Calculate bounding box of box centers
		Vec3 center_min = Vec3.sReplicate(FLT_MAX);
		Vec3 center_max = Vec3.sReplicate(-FLT_MAX);
		for (int b = 0; b < bodyIdx.Length; ++b)
		{
			Vec3 center = bounds[b].GetCenter();
			center_min = Vec3.sMin(center_min, center);
			center_max = Vec3.sMax(center_max, center);
		}

		// Calculate split plane
		int dimension = (center_max - center_min).GetHighestComponentIndex();
		float split = 0.5f * (center_min + center_max)[(uint)dimension];

		// Divide bodies
		int start = 0, end = bodyIdx.Length;
		while (start < end)
		{
			// Search for first element that is on the right hand side of the split plane
			while (start < end && bounds[start].GetCenter()[(uint)dimension] < split)
				++start;

			// Search for the first element that is on the left hand side of the split plane
			while (start < end && bounds[end - 1].GetCenter()[(uint)dimension] >= split)
				--end;

			if (start < end)
			{
				// Swap the two elements
				(bodyIdx[start], bodyIdx[end - 1]) = (bodyIdx[end - 1], bodyIdx[start]);
				(bounds[start], bounds[end - 1]) = (bounds[end - 1], bounds[start]);
				++start;
				--end;
			}
		}
		JPH.Assert(start == end);

		if (start > 0 && start < bodyIdx.Length)
		{
			// Success!
			midPoint = start;
		}
		else
		{
			// Failed to divide bodies
			midPoint = bodyIdx.Length / 2;
		}
	}

	/// <summary>
	/// Sorts ioBodyIdx from inBegin to (but excluding) inEnd spatially into 4 groups.
	/// outSplit needs to be 5 ints long, when the function returns each group runs from outSplit[i] to (but excluding) outSplit[i + 1]
	/// After the function returns ioBodyIdx and ioBounds will be shuffled
	/// </summary>
	private static void sPartition4(Span<uint> bodyIdx, Span<AABox> bounds, int begin, int end, Span<int> split)
	{
		Span<uint> body_idx = bodyIdx[begin..end];
		Span<AABox> node_bounds = bounds[begin..end];
		int number = end - begin;

		// Partition entire range
		sPartition(body_idx, node_bounds, out split[2]);

		// Partition lower half
		sPartition(body_idx.Slice(0, split[2]), node_bounds.Slice(0, split[2]), out split[1]);

		// Partition upper half
		sPartition(body_idx.Slice(split[2]), node_bounds.Slice(split[2]), out split[3]);

		// Convert to proper range
		split[0] = begin;
		split[1] += begin;
		split[2] += begin;
		split[3] += split[2];
		split[4] = end;
	}

	/// <summary>
	/// Hoisted visitor for sCollideCompoundVsShape
	/// </summary>
	private ref struct sCollideCompoundVsShape_Visitor : IStaticCompoundVisitor
	{
		// Members of CompoundShape::CollideCompoundVsShapeVisitor

		/// <summary>
		/// Constructor
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void Init(StaticCompoundShape shape1, Shape shape2, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
		{
			mCollector = collector;
			mShape2 = shape2;
			mScale1 = scale1;
			mScale2 = scale2;
			mTransform1 = centerOfMassTransform1;
			mTransform2 = centerOfMassTransform2;
			mSubShapeIDCreator1 = subShapeIDCreator1;
			mSubShapeIDCreator2 = subShapeIDCreator2;
			mSubShapeBits = shape1.GetSubShapeIDBits();
			mShapeFilter = shapeFilter;

			// Get transform from shape 2 to shape 1
			Mat44 transform2_to_1 = centerOfMassTransform1.InversedRotationTranslation() * centerOfMassTransform2;

			// Convert bounding box of 2 into space of 1
			mBoundsOf2InSpaceOf1 = shape2.GetLocalBounds().Scaled(scale2).Transformed(transform2_to_1);
			mBoundsOf2InSpaceOf1.ExpandBy(Vec3.sReplicate(collideShapeSettings.mMaxSeparationDistance));
		}

		/// <summary>
		/// Returns true when collision detection should abort because it's not possible to find a better hit
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => mCollector.ShouldEarlyOut();

		/// <summary>
		/// Tests the bounds of shape 2 vs 4 bounding boxes, returns true for the ones that intersect
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBounds(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ)
		{
			// Scale the bounding boxes
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mScale1, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Test which boxes collide
			return AABox4VsBox(mBoundsOf2InSpaceOf1, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);
		}

		/// <summary>
		/// Test the shape against a single subshape
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitShape(in CompoundShape.SubShape subShape, uint32 subShapeIndex)
		{
			// Get world transform of 1
			Mat44 transform1 = mTransform1 * subShape.GetLocalTransformNoScale(mScale1);

			// Create ID for sub shape
			SubShapeIDCreator shape1_sub_shape_id = mSubShapeIDCreator1.PushID(subShapeIndex, mSubShapeBits);

			CollisionDispatch.sCollideShapeVsShape(subShape.mShape, mShape2, subShape.TransformScale(mScale1), mScale2, transform1, mTransform2, shape1_sub_shape_id, mSubShapeIDCreator2, mCollideShapeSettings, mCollector, mShapeFilter);
		}

		public ref readonly CollideShapeSettings mCollideShapeSettings;
		public CollideShapeCollector mCollector;
		public Shape mShape2;
		public Vec3 mScale1;
		public Vec3 mScale2;
		public Mat44 mTransform1;
		public Mat44 mTransform2;
		public AABox mBoundsOf2InSpaceOf1;
		public SubShapeIDCreator mSubShapeIDCreator1;
		public SubShapeIDCreator mSubShapeIDCreator2;
		public uint mSubShapeBits;
		public ShapeFilter mShapeFilter;

		// Members of sCollideCompoundVsShape_Visitor

		/// <summary>
		/// Returns true when the node should be visited
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int stackTop) => true;

		/// <summary>
		/// Test which nodes collide and sort them
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int VisitNodes(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ, ref UVec4 properties, int stackTop)
		{
			// Test which nodes collide
			UVec4 collides = TestBounds(boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);
			return CountAndSortTrues(collides, ref properties);
		}
	}

	/// <summary>
	/// Helper functions called by CollisionDispatch
	/// </summary>
	[System.Runtime.CompilerServices.SkipLocalsInit]
	private static void sCollideCompoundVsShape(Shape inShape1, Shape shape2, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
	{
		JPH.Assert(inShape1.GetSubType() == EShapeSubType.StaticCompound);
		StaticCompoundShape shape1 = JPH.sStaticCast<StaticCompoundShape>(inShape1);

		// Port: constructed in place with Init, a constructor call leaves a 256 byte copy of the visitor in the caller
		scoped sCollideCompoundVsShape_Visitor visitor = default;
		visitor.mCollideShapeSettings = ref collideShapeSettings;
		visitor.Init(shape1, shape2, scale1, scale2, centerOfMassTransform1, centerOfMassTransform2, subShapeIDCreator1, subShapeIDCreator2, collideShapeSettings, collector, shapeFilter);
		Span<uint> node_stack = stackalloc uint[cStackSize];
		shape1.WalkTree(ref visitor, node_stack);
	}

	/// <summary>
	/// Hoisted visitor for sCollideShapeVsCompound
	/// </summary>
	private ref struct sCollideShapeVsCompound_Visitor : IStaticCompoundVisitor
	{
		// Members of CompoundShape::CollideShapeVsCompoundVisitor

		/// <summary>
		/// Constructor
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void Init(Shape shape1, StaticCompoundShape shape2, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
		{
			mCollector = collector;
			mShape1 = shape1;
			mScale1 = scale1;
			mScale2 = scale2;
			mSubShapeIDCreator1 = subShapeIDCreator1;
			mSubShapeIDCreator2 = subShapeIDCreator2;
			mSubShapeBits = shape2.GetSubShapeIDBits();
			mShapeFilter = shapeFilter;

			// Get transform from shape 1 to shape 2
			Mat44 transform1_to_2 = centerOfMassTransform2.InversedRotationTranslation() * centerOfMassTransform1;

			// Convert bounding box of 1 into space of 2
			mBoundsOf1InSpaceOf2 = shape1.GetLocalBounds().Scaled(scale1).Transformed(transform1_to_2);
			mBoundsOf1InSpaceOf2.ExpandBy(Vec3.sReplicate(collideShapeSettings.mMaxSeparationDistance));
		}

		/// <summary>
		/// Returns true when collision detection should abort because it's not possible to find a better hit
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => mCollector.ShouldEarlyOut();

		/// <summary>
		/// Tests the bounds of shape 1 vs 4 bounding boxes, returns true for the ones that intersect
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBounds(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ)
		{
			// Scale the bounding boxes
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mScale2, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Test which bounding boxes collide
			return AABox4VsBox(mBoundsOf1InSpaceOf2, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);
		}

		/// <summary>
		/// Test the shape against a single subshape
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitShape(in CompoundShape.SubShape subShape, uint32 subShapeIndex)
		{
			// Create ID for sub shape
			SubShapeIDCreator shape2_sub_shape_id = mSubShapeIDCreator2.PushID(subShapeIndex, mSubShapeBits);

			// Get world transform of 2
			Mat44 transform2 = mTransform2 * subShape.GetLocalTransformNoScale(mScale2);

			CollisionDispatch.sCollideShapeVsShape(mShape1, subShape.mShape, mScale1, subShape.TransformScale(mScale2), mTransform1, transform2, mSubShapeIDCreator1, shape2_sub_shape_id, mCollideShapeSettings, mCollector, mShapeFilter);
		}

		public ref readonly CollideShapeSettings mCollideShapeSettings;
		public CollideShapeCollector mCollector;
		public Shape mShape1;
		public Vec3 mScale1;
		public Vec3 mScale2;
		// Port: referenced rather than copied, the caller assigns them (a by value Mat44 parameter cannot be captured by Init)
		public ref readonly Mat44 mTransform1;
		public ref readonly Mat44 mTransform2;
		public AABox mBoundsOf1InSpaceOf2;
		public SubShapeIDCreator mSubShapeIDCreator1;
		public SubShapeIDCreator mSubShapeIDCreator2;
		public uint mSubShapeBits;
		public ShapeFilter mShapeFilter;

		// Members of sCollideShapeVsCompound_Visitor

		/// <summary>
		/// Returns true when the node should be visited
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int stackTop) => true;

		/// <summary>
		/// Test which nodes collide and sort them
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int VisitNodes(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ, ref UVec4 properties, int stackTop)
		{
			// Test which nodes collide
			UVec4 collides = TestBounds(boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);
			return CountAndSortTrues(collides, ref properties);
		}
	}

	/// <summary>
	/// Helper functions called by CollisionDispatch
	/// </summary>
	[System.Runtime.CompilerServices.SkipLocalsInit]
	private static void sCollideShapeVsCompound(Shape shape1, Shape inShape2, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
	{
		JPH.Assert(inShape2.GetSubType() == EShapeSubType.StaticCompound);
		StaticCompoundShape shape2 = JPH.sStaticCast<StaticCompoundShape>(inShape2);

		// Port: constructed in place with Init, a constructor call leaves a 256 byte copy of the visitor in the caller
		scoped sCollideShapeVsCompound_Visitor visitor = default;
		visitor.mCollideShapeSettings = ref collideShapeSettings;
		visitor.mTransform1 = ref centerOfMassTransform1;
		visitor.mTransform2 = ref centerOfMassTransform2;
		visitor.Init(shape1, shape2, scale1, scale2, centerOfMassTransform1, centerOfMassTransform2, subShapeIDCreator1, subShapeIDCreator2, collideShapeSettings, collector, shapeFilter);
		Span<uint> node_stack = stackalloc uint[cStackSize];
		shape2.WalkTree(ref visitor, node_stack);
	}

	/// <summary>
	/// Hoisted visitor for sCastShapeVsCompound
	/// </summary>
	private ref struct sCastShapeVsCompound_Visitor : IStaticCompoundVisitor
	{
		// Members of CompoundShape::CastShapeVisitor

		/// <summary>
		/// Constructor
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void Init(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, StaticCompoundShape shape, Vec3Arg scale, ShapeFilter shapeFilter, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
		{
			mBoxCenter = shapeCast.mShapeWorldBounds.GetCenter();
			mBoxExtent = shapeCast.mShapeWorldBounds.GetExtent() + Vec3.sReplicate(shapeCastSettings.mExtraConvexRadius);
			mScale = scale;
			mShapeFilter = shapeFilter;
			mCollector = collector;
			mCenterOfMassTransform2 = centerOfMassTransform2;
			mSubShapeIDCreator1 = subShapeIDCreator1;
			mSubShapeIDCreator2 = subShapeIDCreator2;
			mSubShapeBits = shape.GetSubShapeIDBits();

			// Determine ray properties of cast
			mInvDirection.Set(shapeCast.mDirection);
		}

		/// <summary>
		/// Returns true when collision detection should abort because it's not possible to find a better hit
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => mCollector.ShouldEarlyOut();

		/// <summary>
		/// Tests the shape cast against 4 bounding boxes, returns the distance along the shape cast where the shape first enters the bounding box
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Vec4 TestBounds(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ)
		{
			// Scale the bounding boxes
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mScale, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Enlarge them by the casted shape's box extents
			AABox4EnlargeWithExtent(mBoxExtent, ref bounds_min_x, ref bounds_min_y, ref bounds_min_z, ref bounds_max_x, ref bounds_max_y, ref bounds_max_z);

			// Test ray against the bounding boxes
			return RayAABox4(mBoxCenter, mInvDirection, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);
		}

		/// <summary>
		/// Test the cast shape against a single subshape
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitShape(in CompoundShape.SubShape subShape, uint32 subShapeIndex)
		{
			JPH.Assert(subShape.IsValidScale(mScale));

			// Create ID for sub shape
			SubShapeIDCreator shape2_sub_shape_id = mSubShapeIDCreator2.PushID(subShapeIndex, mSubShapeBits);

			// Calculate the local transform for this sub shape
			Mat44 local_transform = Mat44.sRotationTranslation(subShape.GetRotation(), mScale * subShape.GetPositionCOM());

			// Transform the center of mass of 2
			Mat44 center_of_mass_transform2 = mCenterOfMassTransform2 * local_transform;

			// Transform the shape cast
			ShapeCast shape_cast = mShapeCast.PostTransformed(local_transform.InversedRotationTranslation());

			CollisionDispatch.sCastShapeVsShapeLocalSpace(shape_cast, mShapeCastSettings, subShape.mShape, subShape.TransformScale(mScale), mShapeFilter, center_of_mass_transform2, mSubShapeIDCreator1, shape2_sub_shape_id, mCollector);
		}

		public RayInvDirection mInvDirection;
		public Vec3 mBoxCenter;
		public Vec3 mBoxExtent;
		public Vec3 mScale;
		public ref readonly ShapeCast mShapeCast;
		public ref readonly ShapeCastSettings mShapeCastSettings;
		public ShapeFilter mShapeFilter;
		public CastShapeCollector mCollector;
		public Mat44 mCenterOfMassTransform2;
		public SubShapeIDCreator mSubShapeIDCreator1;
		public SubShapeIDCreator mSubShapeIDCreator2;
		public uint mSubShapeBits;

		// Members of sCastShapeVsCompound_Visitor

		/// <summary>
		/// Returns true when the node should be visited
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int stackTop) => mDistanceStack[stackTop] < mCollector.GetPositiveEarlyOutFraction();

		/// <summary>
		/// Test bounds of 4 children and sort them
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public int VisitNodes(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ, ref UVec4 properties, int stackTop)
		{
			// Test bounds of 4 children
			Vec4 distance = TestBounds(boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(distance, mCollector.GetPositiveEarlyOutFraction(), ref properties, MemoryMarshal.CreateSpan(ref mDistanceStack[stackTop], cStackSize - stackTop));
		}

		[System.Runtime.CompilerServices.InlineArray(cStackSize)]
		public struct mDistanceStack_Array { private float mElement0; }
		public mDistanceStack_Array mDistanceStack;
	}

	/// <summary>
	/// Helper functions called by CollisionDispatch
	/// </summary>
	[System.Runtime.CompilerServices.SkipLocalsInit]
	private static void sCastShapeVsCompound(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Shape inShape, Vec3Arg scale, ShapeFilter shapeFilter, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
	{
		JPH.Assert(inShape.GetSubType() == EShapeSubType.StaticCompound);
		StaticCompoundShape shape = JPH.sStaticCast<StaticCompoundShape>(inShape);

		// Port: constructed in place with Init, a constructor call leaves a copy of the visitor in the caller
		scoped sCastShapeVsCompound_Visitor visitor = default;
		visitor.mShapeCast = ref shapeCast;
		visitor.mShapeCastSettings = ref shapeCastSettings;
		visitor.Init(shapeCast, shapeCastSettings, shape, scale, shapeFilter, centerOfMassTransform2, subShapeIDCreator1, subShapeIDCreator2, collector);
		Span<uint> node_stack = stackalloc uint[cStackSize];
		shape.WalkTree(ref visitor, node_stack);
	}

	/// <summary>
	/// Maximum size of the stack during tree walk
	/// </summary>
	private const int cStackSize = 128;

	/// <summary>
	/// Walk the node tree calling the Visitor::VisitNodes for each node encountered and Visitor::VisitShape for each sub shape encountered
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private void WalkTree<Visitor>(ref Visitor visitor, scoped Span<uint> nodeStack) where Visitor : IStaticCompoundVisitor, allows ref struct
	{
		// Port: the stack is allocated by the caller (uninitialised, as in the source) because a method with stackalloc is never inlined
		// Port: the node stack, node and sub shape accesses below skip bounds checks (the source has none): the indices come from the tree built by this class and are asserted
		ref uint stack0 = ref MemoryMarshal.GetReference(nodeStack);
		stack0 = 0;
		int top = 0;

		// Port: the base of the node and sub shape arrays is read once. Inside the loop the compiler reloads the list, its array and the array length
		// (and checks them) after every store it cannot prove does not alias, which the source's pointer to the first element does not need
		ref Node nodes0 = ref MemoryMarshal.GetReference(CollectionsMarshal.AsSpan(mNodes));
		ref SubShape sub_shapes0 = ref MemoryMarshal.GetReference(CollectionsMarshal.AsSpan(mSubShapes));
		do
		{
			// Test if the node is valid, the node should rarely be invalid but it is possible when testing
			// a really large box against the tree that the invalid nodes will intersect with the box
			uint32 node_properties = Unsafe.Add(ref stack0, top);
			if (node_properties != INVALID_NODE)
			{
				// Test if node contains triangles
				bool is_node = (node_properties & IS_SUBSHAPE) == 0;
				if (is_node)
				{
					JPH.Assert(node_properties < (uint)mNodes.Count);
					ref readonly Node node = ref Unsafe.Add(ref nodes0, (int)node_properties);

					// Unpack bounds
					UVec4 bounds_minxy = UVec4.sLoadInt4(MemoryMarshal.Cast<Node, uint32>(MemoryMarshal.CreateReadOnlySpan(in node, 1)).Slice(0, 4));
					HalfFloatConversion.ToFloatLowerUpper(bounds_minxy, out Vec4 bounds_minx, out Vec4 bounds_miny);

					UVec4 bounds_minzmaxx = UVec4.sLoadInt4(MemoryMarshal.Cast<Node, uint32>(MemoryMarshal.CreateReadOnlySpan(in node, 1)).Slice(4, 4));
					HalfFloatConversion.ToFloatLowerUpper(bounds_minzmaxx, out Vec4 bounds_minz, out Vec4 bounds_maxx);

					UVec4 bounds_maxyz = UVec4.sLoadInt4(MemoryMarshal.Cast<Node, uint32>(MemoryMarshal.CreateReadOnlySpan(in node, 1)).Slice(8, 4));
					HalfFloatConversion.ToFloatLowerUpper(bounds_maxyz, out Vec4 bounds_maxy, out Vec4 bounds_maxz);

					// Load properties for 4 children
					UVec4 properties = new(Vector128.Create<uint>(node.mNodeProperties));

					// Check which sub nodes to visit
					int num_results = visitor.VisitNodes(bounds_minx, bounds_miny, bounds_minz, bounds_maxx, bounds_maxy, bounds_maxz, ref properties, top);

					// Push them onto the stack
					JPH.Assert(top + 4 < cStackSize);
					properties.StoreInt4(MemoryMarshal.CreateSpan(ref Unsafe.Add(ref stack0, top), 4));
					top += num_results;
				}
				else
				{
					// Points to a sub shape
					uint32 sub_shape_idx = node_properties ^ IS_SUBSHAPE;
					JPH.Assert(sub_shape_idx < (uint)mSubShapes.Count);
					ref readonly SubShape sub_shape = ref Unsafe.Add(ref sub_shapes0, (int)sub_shape_idx);

					visitor.VisitShape(sub_shape, sub_shape_idx);
				}

				// Check if we're done
				if (visitor.ShouldAbort())
					break;
			}

			// Fetch next node until we find one that the visitor wants to see
			do
				--top;
			while (top >= 0 && !visitor.ShouldVisitNode(top));
		}
		while (top >= 0);
	}

	/// <summary>
	/// Bits used in Node::mNodeProperties: if this bit is set, the other bits index in mSubShape, otherwise in mNodes
	/// </summary>
	private const uint IS_SUBSHAPE = 0x80000000;

	/// <summary>
	/// Signifies an invalid node
	/// </summary>
	private const uint INVALID_NODE = 0x7fffffff;

	/// <summary>
	/// Node structure
	/// </summary>
	private struct Node
	{
		/// <summary>
		/// Set bounding box for child inIndex to inBounds
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void SetChildBounds(uint index, in AABox bounds)
		{
			mBoundsMinX[(int)index] = HalfFloatConversion.FromFloat(bounds.mMin.GetX(), HalfFloatConversion.ROUND_TO_NEG_INF);
			mBoundsMinY[(int)index] = HalfFloatConversion.FromFloat(bounds.mMin.GetY(), HalfFloatConversion.ROUND_TO_NEG_INF);
			mBoundsMinZ[(int)index] = HalfFloatConversion.FromFloat(bounds.mMin.GetZ(), HalfFloatConversion.ROUND_TO_NEG_INF);
			mBoundsMaxX[(int)index] = HalfFloatConversion.FromFloat(bounds.mMax.GetX(), HalfFloatConversion.ROUND_TO_POS_INF);
			mBoundsMaxY[(int)index] = HalfFloatConversion.FromFloat(bounds.mMax.GetY(), HalfFloatConversion.ROUND_TO_POS_INF);
			mBoundsMaxZ[(int)index] = HalfFloatConversion.FromFloat(bounds.mMax.GetZ(), HalfFloatConversion.ROUND_TO_POS_INF);
		}

		/// <summary>
		/// Mark the child inIndex as invalid and set its bounding box to invalid
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void SetChildInvalid(uint index)
		{
			// Make this an invalid node
			mNodeProperties[(int)index] = INVALID_NODE;

			// Make bounding box invalid
			mBoundsMinX[(int)index] = HALF_FLT_MAX;
			mBoundsMinY[(int)index] = HALF_FLT_MAX;
			mBoundsMinZ[(int)index] = HALF_FLT_MAX;
			mBoundsMaxX[(int)index] = HALF_FLT_MAX;
			mBoundsMaxY[(int)index] = HALF_FLT_MAX;
			mBoundsMaxZ[(int)index] = HALF_FLT_MAX;
		}

		/// <summary>
		/// 4 child bounding boxes
		/// </summary>
		[System.Runtime.CompilerServices.InlineArray(4)]
		public struct mBoundsMinX_Array { private HalfFloat mElement0; }
		public mBoundsMinX_Array mBoundsMinX;

		[System.Runtime.CompilerServices.InlineArray(4)]
		public struct mBoundsMinY_Array { private HalfFloat mElement0; }
		public mBoundsMinY_Array mBoundsMinY;

		[System.Runtime.CompilerServices.InlineArray(4)]
		public struct mBoundsMinZ_Array { private HalfFloat mElement0; }
		public mBoundsMinZ_Array mBoundsMinZ;

		[System.Runtime.CompilerServices.InlineArray(4)]
		public struct mBoundsMaxX_Array { private HalfFloat mElement0; }
		public mBoundsMaxX_Array mBoundsMaxX;

		[System.Runtime.CompilerServices.InlineArray(4)]
		public struct mBoundsMaxY_Array { private HalfFloat mElement0; }
		public mBoundsMaxY_Array mBoundsMaxY;

		[System.Runtime.CompilerServices.InlineArray(4)]
		public struct mBoundsMaxZ_Array { private HalfFloat mElement0; }
		public mBoundsMaxZ_Array mBoundsMaxZ;

		/// <summary>
		/// 4 child node properties
		/// </summary>
		[System.Runtime.CompilerServices.InlineArray(4)]
		public struct mNodeProperties_Array { private uint32 mElement0; }
		public mNodeProperties_Array mNodeProperties;
	}

	// static_assert(sizeof(Node) == 64, "Node should be 64 bytes");

	// using Nodes = Array<Node>;

	/// <summary>
	/// Quad tree node structure
	/// </summary>
	private List<Node> mNodes = new();
}
