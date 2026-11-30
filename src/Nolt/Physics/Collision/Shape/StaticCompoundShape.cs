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
		if (CachedResult.IsEmpty())
		{
			if (SubShapes.Count == 0)
			{
				// It's an error to create a compound with no subshapes (the compound cannot encode this)
				CachedResult.SetError("Compound needs a sub shape!");
			}
			else if (SubShapes.Count == 1)
			{
				// If there's only 1 part we don't need a StaticCompoundShape
				ref readonly SubShapeSettings s = ref CollectionsMarshal.AsSpan(SubShapes)[0];
				if (s.Position == Vec3.Zero()
					&& s.Rotation == Quat.Identity())
				{
					// No rotation or translation, we can use the shape directly
					if (s.ShapePtr != null)
						CachedResult.Set(s.ShapePtr);
					else if (s.mShape != null)
						CachedResult = s.mShape.Create();
					else
						CachedResult.SetError("Sub shape is null!");
				}
				else
				{
					// We can use a RotatedTranslatedShape instead
					RotatedTranslatedShapeSettings settings = new();
					settings.Position = s.Position;
					settings.Rotation = s.Rotation;
					settings.InnerShape = s.mShape;
					settings.InnerShapePtr = s.ShapePtr;
					Shape shape = new RotatedTranslatedShape(settings, ref CachedResult);
				}
			}
			else
			{
				// Build a regular compound shape
				Shape shape = new StaticCompoundShape(this, tempAllocator, ref CachedResult);
			}
		}
		return CachedResult;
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
	public StaticCompoundShape() : base(ShapeSubType.StaticCompound) { }

	/// <summary>
	/// Hoisted local struct of the constructor: the algorithm is a recursive tree build, but to avoid the call overhead we keep track of a stack
	/// </summary>
	private struct StaticCompoundShape_StackEntry
	{
		public StaticCompoundShape_StackEntry() { }

		public uint NodeIdx;					// Node index of node that is generated
		public int ChildIdx;					// Index of child that we're currently processing

		[System.Runtime.CompilerServices.InlineArray(5)]
		public struct mSplit_Array { private int _element0; }
		public mSplit_Array Split;				// Indices where the node ID's have been split to form 4 partitions

		public AABox Bounds = new();					// Bounding box of this node
	}

	/// <summary>
	/// Constructor
	/// </summary>
	public unsafe StaticCompoundShape(StaticCompoundShapeSettings settings, TempAllocator tempAllocator, ref Result<Shape> result) :
		base(ShapeSubType.StaticCompound, settings, out result)
	{
		// Check that there's at least 1 shape
		uint numSubshapes = (uint)settings.SubShapes.Count;
		if (numSubshapes < 2)
		{
			result.SetError("Compound needs at least 2 sub shapes, otherwise you should use a RotatedTranslatedShape!");
			return;
		}

		// Keep track of total mass to calculate center of mass
		float mass = 0.0f;

		SubShapes.Resize((int)numSubshapes);
		for (uint i = 0; i < numSubshapes; ++i)
		{
			ref readonly CompoundShapeSettings.SubShapeSettings shape = ref CollectionsMarshal.AsSpan(settings.SubShapes)[(int)i];

			// Start constructing the runtime sub shape
			ref SubShape outShape = ref CollectionsMarshal.AsSpan(SubShapes)[(int)i];
			if (!outShape.FromSettings(shape, out result))
				return;

			// Calculate mass properties of child
			MassProperties child = outShape.Shape.GetMassProperties();

			// Accumulate center of mass
			mass += child.Mass;
			CenterOfMass += outShape.GetPositionCOM() * child.Mass;
		}

		if (mass > 0.0f)
			CenterOfMass /= mass;

		// Cache the inner radius as it can take a while to recursively iterate over all sub shapes
		CalculateInnerRadius();

		// Temporary storage for the bounding boxes of all shapes
		uint boundsSize = numSubshapes * (uint)Unsafe.SizeOf<AABox>();
		AABox* bounds = (AABox*)tempAllocator.Allocate(boundsSize);
		try
		{
			// Temporary storage for body indexes (we're shuffling them)
			uint bodyIdxSize = numSubshapes * 4;
			uint* bodyIdx = (uint*)tempAllocator.Allocate(bodyIdxSize);
			try
			{
				// Shift all shapes so that the center of mass is now at the origin and calculate bounds
				for (uint i = 0; i < numSubshapes; ++i)
				{
					ref SubShape shape = ref CollectionsMarshal.AsSpan(SubShapes)[(int)i];

					// Shift the shape so it's centered around our center of mass
					shape.SetPositionCOM(shape.GetPositionCOM() - CenterOfMass);

					// Transform the shape's bounds into our local space
					Mat44 transform = Mat44.RotationTranslation(shape.GetRotation(), shape.GetPositionCOM());
					AABox shapeBounds = shape.Shape.GetWorldSpaceBounds(transform, Vec3.One());

					// Store bounds and body index for tree construction
					bounds[i] = shapeBounds;
					bodyIdx[i] = i;

					// Update our local bounds
					LocalBounds.Encapsulate(shapeBounds);
				}

				// The algorithm is a recursive tree build, but to avoid the call overhead we keep track of a stack here
				uint stackSize = numSubshapes * (uint)Unsafe.SizeOf<StaticCompoundShape_StackEntry>();
				StaticCompoundShape_StackEntry* stack = (StaticCompoundShape_StackEntry*)tempAllocator.Allocate(stackSize);
				try
				{
					int top = 0;

					// Reserve enough space so that every sub shape gets its own leaf node
					uint nextNodeIdx = 0;
					_nodes.Resize((int)(numSubshapes + (numSubshapes + 2) / 3)); // = Sum(num_subshapes * 4^-i) with i = [0, Inf].

					// Create root node
					stack[0].NodeIdx = nextNodeIdx++;
					stack[0].ChildIdx = -1;
					stack[0].Bounds = new AABox();
					Partition4(new Span<uint>(bodyIdx, (int)numSubshapes), new Span<AABox>(bounds, (int)numSubshapes), 0, (int)numSubshapes, stack[0].Split);

					for (;;)
					{
						ref StaticCompoundShape_StackEntry curStack = ref stack[top];

						// Next child
						curStack.ChildIdx++;

						// Check if all children processed
						if (curStack.ChildIdx >= 4)
						{
							// Terminate if there's nothing left to pop
							if (top <= 0)
								break;

							// Add our bounds to our parents bounds
							ref StaticCompoundShape_StackEntry prevStack = ref stack[top - 1];
							prevStack.Bounds.Encapsulate(curStack.Bounds);

							// Store this node's properties in the parent node
							ref Node parentNode = ref CollectionsMarshal.AsSpan(_nodes)[(int)prevStack.NodeIdx];
							parentNode.NodeProperties[prevStack.ChildIdx] = curStack.NodeIdx;
							parentNode.SetChildBounds((uint)prevStack.ChildIdx, curStack.Bounds);

							// Pop entry from stack
							--top;
						}
						else
						{
							// Get low and high index to bodies to process
							int low = curStack.Split[curStack.ChildIdx];
							int high = curStack.Split[curStack.ChildIdx + 1];
							int numBodies = high - low;

							if (numBodies == 0)
							{
								// Mark invalid
								ref Node node = ref CollectionsMarshal.AsSpan(_nodes)[(int)curStack.NodeIdx];
								node.SetChildInvalid((uint)curStack.ChildIdx);
							}
							else if (numBodies == 1)
							{
								// Get body info
								uint childNodeIdx = bodyIdx[low];
								ref readonly AABox childBounds = ref bounds[low];

								// Update node
								ref Node node = ref CollectionsMarshal.AsSpan(_nodes)[(int)curStack.NodeIdx];
								node.NodeProperties[curStack.ChildIdx] = childNodeIdx | IS_SUBSHAPE;
								node.SetChildBounds((uint)curStack.ChildIdx, childBounds);

								// Encapsulate bounding box in parent
								curStack.Bounds.Encapsulate(childBounds);
							}
							else
							{
								// Allocate new node
								ref StaticCompoundShape_StackEntry newStack = ref stack[++top];
								JPH.Assert(top < (int)numSubshapes);
								newStack.NodeIdx = nextNodeIdx++;
								newStack.ChildIdx = -1;
								newStack.Bounds = new AABox();
								Partition4(new Span<uint>(bodyIdx, (int)numSubshapes), new Span<AABox>(bounds, (int)numSubshapes), low, high, newStack.Split);
							}
						}
					}

					// Resize nodes to actual size
					JPH.Assert(nextNodeIdx <= _nodes.Count);
					_nodes.Resize((int)nextNodeIdx);
					_nodes.TrimExcess();

					// Check if we ran out of bits for addressing a node
					if (nextNodeIdx > IS_SUBSHAPE)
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
					tempAllocator.Free(stack, stackSize);
				}
			}
			finally
			{
				tempAllocator.Free(bodyIdx, bodyIdxSize);
			}
		}
		finally
		{
			tempAllocator.Free(bounds, boundsSize);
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
			Ray = ref ray;
			Hit = ref hit;
			SubShapeIDCreator = subShapeIDCreator;
			SubShapeBits = shape.GetSubShapeIDBits();

			// Determine ray properties of cast
			InvDirection.Set(ray.Direction);
		}

		/// <summary>
		/// Returns true when collision detection should abort because it's not possible to find a better hit
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => Hit.Fraction <= 0.0f;

		/// <summary>
		/// Test ray against 4 bounding boxes and returns the distance where the ray enters the bounding box
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Vec4 TestBounds(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ) => RayAABox4(Ray.Origin, InvDirection, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

		/// <summary>
		/// Test the ray against a single subshape
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitShape(in CompoundShape.SubShape subShape, uint subShapeIndex)
		{
			// Create ID for sub shape
			SubShapeIDCreator shape2SubShapeId = SubShapeIDCreator.PushID(subShapeIndex, SubShapeBits);

			// Transform the ray
			Mat44 transform = Mat44.InverseRotationTranslation(subShape.GetRotation(), subShape.GetPositionCOM());
			RayCast ray = Ray.Transformed(transform);
			if (subShape.Shape.CastRay(ray, shape2SubShapeId, ref Hit))
				ReturnValue = true;
		}

		public RayInvDirection InvDirection;
		public ref readonly RayCast Ray;
		public ref RayCastResult Hit;
		public SubShapeIDCreator SubShapeIDCreator;
		public uint SubShapeBits;
		public bool ReturnValue = false;

		// Members of CastRay_Visitor

		/// <summary>
		/// Returns true when the node should be visited
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int stackTop) => DistanceStack[stackTop] < Hit.Fraction;

		/// <summary>
		/// Test bounds of 4 children and sort them
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public int VisitNodes(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ, ref UVec4 properties, int stackTop)
		{
			// Test bounds of 4 children
			Vec4 distance = TestBounds(boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(distance, Hit.Fraction, ref properties, MemoryMarshal.CreateSpan(ref DistanceStack[stackTop], StackSize - stackTop));
		}

		[System.Runtime.CompilerServices.InlineArray(StackSize)]
		public struct mDistanceStack_Array { private float _element0; }
		public mDistanceStack_Array DistanceStack;
	}

	/// <summary>
	/// See Shape::CastRay
	/// </summary>
	[System.Runtime.CompilerServices.SkipLocalsInit]
	public override bool CastRay(in RayCast ray, in SubShapeIDCreator subShapeIDCreator, ref RayCastResult hit)
	{
		CastRay_Visitor visitor = new(ray, this, subShapeIDCreator, ref hit);
		Span<uint> nodeStack = stackalloc uint[StackSize];
		WalkTree(ref visitor, nodeStack);
		return visitor.ReturnValue;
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
			Ray = ref ray;
			Collector = collector;
			SubShapeIDCreator = subShapeIDCreator;
			SubShapeBits = shape.GetSubShapeIDBits();
			RayCastSettings = rayCastSettings;
			ShapeFilter = shapeFilter;

			// Determine ray properties of cast
			InvDirection.Set(ray.Direction);
		}

		/// <summary>
		/// Returns true when collision detection should abort because it's not possible to find a better hit
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => Collector.ShouldEarlyOut();

		/// <summary>
		/// Test ray against 4 bounding boxes and returns the distance where the ray enters the bounding box
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Vec4 TestBounds(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ) => RayAABox4(Ray.Origin, InvDirection, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

		/// <summary>
		/// Test the ray against a single subshape
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitShape(in CompoundShape.SubShape subShape, uint subShapeIndex)
		{
			// Create ID for sub shape
			SubShapeIDCreator shape2SubShapeId = SubShapeIDCreator.PushID(subShapeIndex, SubShapeBits);

			// Transform the ray
			Mat44 transform = Mat44.InverseRotationTranslation(subShape.GetRotation(), subShape.GetPositionCOM());
			RayCast ray = Ray.Transformed(transform);
			subShape.Shape.CastRay(ray, RayCastSettings, shape2SubShapeId, Collector, ShapeFilter);
		}

		public RayInvDirection InvDirection;
		public ref readonly RayCast Ray;
		public CastRayCollector Collector;
		public SubShapeIDCreator SubShapeIDCreator;
		public uint SubShapeBits;
		public RayCastSettings RayCastSettings;
		public ShapeFilter ShapeFilter;

		// Members of CastRay_Visitor_2

		/// <summary>
		/// Returns true when the node should be visited
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int stackTop) => DistanceStack[stackTop] < Collector.GetEarlyOutFraction();

		/// <summary>
		/// Test bounds of 4 children and sort them
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public int VisitNodes(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ, ref UVec4 properties, int stackTop)
		{
			// Test bounds of 4 children
			Vec4 distance = TestBounds(boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(distance, Collector.GetEarlyOutFraction(), ref properties, MemoryMarshal.CreateSpan(ref DistanceStack[stackTop], StackSize - stackTop));
		}

		[System.Runtime.CompilerServices.InlineArray(StackSize)]
		public struct mDistanceStack_Array { private float _element0; }
		public mDistanceStack_Array DistanceStack;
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
		Span<uint> nodeStack = stackalloc uint[StackSize];
		WalkTree(ref visitor, nodeStack);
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
		public CollidePoint_Visitor(Vec3 point, StaticCompoundShape shape, in SubShapeIDCreator subShapeIDCreator, CollidePointCollector collector, ShapeFilter shapeFilter)
		{
			Point = point;
			SubShapeIDCreator = subShapeIDCreator;
			Collector = collector;
			SubShapeBits = shape.GetSubShapeIDBits();
			ShapeFilter = shapeFilter;
		}

		/// <summary>
		/// Returns true when collision detection should abort because it's not possible to find a better hit
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => Collector.ShouldEarlyOut();

		/// <summary>
		/// Test if point overlaps with 4 boxes, returns true for the ones that do
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBounds(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ) => AABox4VsPoint(Point, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

		/// <summary>
		/// Test the point against a single subshape
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitShape(in CompoundShape.SubShape subShape, uint subShapeIndex)
		{
			// Create ID for sub shape
			SubShapeIDCreator shape2SubShapeId = SubShapeIDCreator.PushID(subShapeIndex, SubShapeBits);

			// Transform the point
			Mat44 transform = Mat44.InverseRotationTranslation(subShape.GetRotation(), subShape.GetPositionCOM());
			subShape.Shape.CollidePoint(transform * Point, shape2SubShapeId, Collector, ShapeFilter);
		}

		public Vec3 Point;
		public SubShapeIDCreator SubShapeIDCreator;
		public CollidePointCollector Collector;
		public uint SubShapeBits;
		public ShapeFilter ShapeFilter;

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
		public readonly int VisitNodes(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ, ref UVec4 properties, int stackTop)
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
	public override void CollidePoint(Vec3 point, in SubShapeIDCreator subShapeIDCreator, CollidePointCollector collector, ShapeFilter shapeFilter = null)
	{
		shapeFilter ??= new ShapeFilter();

		CollidePoint_Visitor visitor = new(point, this, subShapeIDCreator, collector, shapeFilter);
		Span<uint> nodeStack = stackalloc uint[StackSize];
		WalkTree(ref visitor, nodeStack);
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
		public CollectTransformedShapes_Visitor(in AABox box, StaticCompoundShape shape, Vec3 positionCOM, Quat rotation, Vec3 scale, in SubShapeIDCreator subShapeIDCreator, ref TransformedShapeCollector collector, ShapeFilter shapeFilter)
		{
			Box = box;
			LocalBox = new OrientedBox(Mat44.InverseRotationTranslation(rotation, positionCOM), box);
			PositionCOM = positionCOM;
			Rotation = rotation;
			Scale = scale;
			SubShapeIDCreator = subShapeIDCreator;
			Collector = collector;
			SubShapeBits = shape.GetSubShapeIDBits();
			ShapeFilter = shapeFilter;
		}

		/// <summary>
		/// Returns true when collision detection should abort because it's not possible to find a better hit
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => Collector.ShouldEarlyOut();

		/// <summary>
		/// Tests 4 bounding boxes against the query box, returns true for the ones that collide
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBounds(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ)
		{
			// Scale the bounding boxes of this node
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(Scale, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Test which nodes collide
			return AABox4VsBox(LocalBox, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);
		}

		/// <summary>
		/// Collect the transformed sub shapes for a single subshape
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitShape(in CompoundShape.SubShape subShape, uint subShapeIndex)
		{
			JPH.Assert(subShape.IsValidScale(Scale));

			// Create ID for sub shape
			SubShapeIDCreator subShapeId = SubShapeIDCreator.PushID(subShapeIndex, SubShapeBits);

			// Calculate world transform for sub shape
			Vec3 position = PositionCOM + Rotation * (Scale * subShape.GetPositionCOM());
			Quat rotation = Rotation * subShape.GetRotation();

			// Recurse to sub shape
			subShape.Shape.CollectTransformedShapes(Box, position, rotation, subShape.TransformScale(Scale), subShapeId, Collector, ShapeFilter);
		}

		public AABox Box = new();
		public OrientedBox LocalBox;
		public Vec3 PositionCOM;
		public Quat Rotation;
		public Vec3 Scale;
		public SubShapeIDCreator SubShapeIDCreator;
		public TransformedShapeCollector Collector;
		public uint SubShapeBits;
		public ShapeFilter ShapeFilter;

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
		public readonly int VisitNodes(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ, ref UVec4 properties, int stackTop)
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
	public override void CollectTransformedShapes(in AABox box, Vec3 positionCOM, Quat rotation, Vec3 scale, in SubShapeIDCreator subShapeIDCreator, TransformedShapeCollector collector, ShapeFilter shapeFilter)
	{
		// Test shape filter
		if (!shapeFilter.ShouldCollide(this, subShapeIDCreator.GetID()))
			return;

		CollectTransformedShapes_Visitor visitor = new(box, this, positionCOM, rotation, scale, subShapeIDCreator, ref collector, shapeFilter);
		Span<uint> nodeStack = stackalloc uint[StackSize];
		WalkTree(ref visitor, nodeStack);
	}

	/// <summary>
	/// See: CompoundShape::GetIntersectingSubShapes
	/// </summary>
	[System.Runtime.CompilerServices.SkipLocalsInit]
	public override int GetIntersectingSubShapes(in AABox box, Span<uint> subShapeIndices)
	{
		GetIntersectingSubShapesVisitorSC<AABox> visitor = new(box, subShapeIndices);
		Span<uint> nodeStack = stackalloc uint[StackSize];
		WalkTree(ref visitor, nodeStack);
		return visitor.GetNumResults();
	}

	/// <summary>
	/// See: CompoundShape::GetIntersectingSubShapes
	/// </summary>
	[System.Runtime.CompilerServices.SkipLocalsInit]
	public override int GetIntersectingSubShapes(in OrientedBox box, Span<uint> subShapeIndices)
	{
		GetIntersectingSubShapesVisitorSC<OrientedBox> visitor = new(box, subShapeIndices);
		Span<uint> nodeStack = stackalloc uint[StackSize];
		WalkTree(ref visitor, nodeStack);
		return visitor.GetNumResults();
	}

	/// <summary>
	/// See Shape
	/// </summary>
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(_nodes);
	}

	/// <summary>
	/// See Shape::GetStats
	/// </summary>
	public override Stats GetStats() => new Stats((nuint)(Unsafe.SizeOf<StaticCompoundShape>() + SubShapes.Count * Unsafe.SizeOf<SubShape>() + _nodes.Count * Unsafe.SizeOf<Node>()), 0);

	/// <summary>
	/// Register shape functions with the registry
	/// </summary>
	public static unsafe void Register()
	{
		ref ShapeFunctions f = ref ShapeFunctions.Get(ShapeSubType.StaticCompound);
		f.Construct = () => new StaticCompoundShape();
		f.Color = Color.Orange;

		foreach (ShapeSubType s in AllSubShapeTypes)
		{
			CollisionDispatch.RegisterCollideShape(ShapeSubType.StaticCompound, s, &CollideCompoundVsShape);
			CollisionDispatch.RegisterCollideShape(s, ShapeSubType.StaticCompound, &CollideShapeVsCompound);
			CollisionDispatch.RegisterCastShape(s, ShapeSubType.StaticCompound, &CastShapeVsCompound);
		}
	}

	/// <summary>
	/// See: Shape::RestoreBinaryState
	/// </summary>
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref _nodes);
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
			_box = box;
			_subShapeIndices = subShapeIndices;
			_maxSubShapeIndices = subShapeIndices.Length;
		}

		/// <summary>
		/// Returns true when collision detection should abort because the buffer is full
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => _numResults >= _maxSubShapeIndices;

		/// <summary>
		/// Tests the box vs 4 bounding boxes, returns true for the ones that intersect
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBounds(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ)
		{
			// Test which bounding boxes collide
			if (typeof(BoxType) == typeof(AABox))
				return AABox4VsBox(Unsafe.As<BoxType, AABox>(ref Unsafe.AsRef(in _box)), boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);
			else
				return AABox4VsBox(Unsafe.As<BoxType, OrientedBox>(ref Unsafe.AsRef(in _box)), boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);
		}

		/// <summary>
		/// Records a hit
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitShape(in CompoundShape.SubShape subShape, uint subShapeIndex)
		{
			JPH.Assert(_numResults < _maxSubShapeIndices);
			_subShapeIndices[_numResults] = subShapeIndex;
			_numResults++;
		}

		/// <summary>
		/// Get the number of indices that were found
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int GetNumResults() => _numResults;

		private readonly BoxType _box;
		private Span<uint> _subShapeIndices;
		private readonly int _maxSubShapeIndices;
		private int _numResults = 0;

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
		public readonly int VisitNodes(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ, ref UVec4 properties, int stackTop)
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
	private static void Partition(Span<uint> bodyIdx, Span<AABox> bounds, out int midPoint)
	{
		// Handle trivial case
		if (bodyIdx.Length <= 4)
		{
			midPoint = bodyIdx.Length / 2;
			return;
		}

		// Calculate bounding box of box centers
		Vec3 centerMin = Vec3.Replicate(FLT_MAX);
		Vec3 centerMax = Vec3.Replicate(-FLT_MAX);
		for (int b = 0; b < bodyIdx.Length; ++b)
		{
			Vec3 center = bounds[b].GetCenter();
			centerMin = Vec3.Min(centerMin, center);
			centerMax = Vec3.Max(centerMax, center);
		}

		// Calculate split plane
		int dimension = (centerMax - centerMin).GetHighestComponentIndex();
		float split = 0.5f * (centerMin + centerMax)[(uint)dimension];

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
	private static void Partition4(Span<uint> bodyIdx, Span<AABox> bounds, int begin, int end, Span<int> split)
	{
		Span<uint> body_idx = bodyIdx[begin..end];
		Span<AABox> nodeBounds = bounds[begin..end];
		int number = end - begin;

		// Partition entire range
		Partition(body_idx, nodeBounds, out split[2]);

		// Partition lower half
		Partition(body_idx.Slice(0, split[2]), nodeBounds.Slice(0, split[2]), out split[1]);

		// Partition upper half
		Partition(body_idx.Slice(split[2]), nodeBounds.Slice(split[2]), out split[3]);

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
		public void Init(StaticCompoundShape shape1, Shape shape2, Vec3 scale1, Vec3 scale2, Mat44 centerOfMassTransform1, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
		{
			Collector = collector;
			Shape2 = shape2;
			Scale1 = scale1;
			Scale2 = scale2;
			Transform1 = centerOfMassTransform1;
			Transform2 = centerOfMassTransform2;
			SubShapeIDCreator1 = subShapeIDCreator1;
			SubShapeIDCreator2 = subShapeIDCreator2;
			SubShapeBits = shape1.GetSubShapeIDBits();
			ShapeFilter = shapeFilter;

			// Get transform from shape 2 to shape 1
			Mat44 transform2To1 = centerOfMassTransform1.InversedRotationTranslation() * centerOfMassTransform2;

			// Convert bounding box of 2 into space of 1
			BoundsOf2InSpaceOf1 = shape2.GetLocalBounds().Scaled(scale2).Transformed(transform2To1);
			BoundsOf2InSpaceOf1.ExpandBy(Vec3.Replicate(collideShapeSettings.MaxSeparationDistance));
		}

		/// <summary>
		/// Returns true when collision detection should abort because it's not possible to find a better hit
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => Collector.ShouldEarlyOut();

		/// <summary>
		/// Tests the bounds of shape 2 vs 4 bounding boxes, returns true for the ones that intersect
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBounds(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ)
		{
			// Scale the bounding boxes
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(Scale1, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Test which boxes collide
			return AABox4VsBox(BoundsOf2InSpaceOf1, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);
		}

		/// <summary>
		/// Test the shape against a single subshape
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitShape(in CompoundShape.SubShape subShape, uint subShapeIndex)
		{
			// Get world transform of 1
			Mat44 transform1 = Transform1 * subShape.GetLocalTransformNoScale(Scale1);

			// Create ID for sub shape
			SubShapeIDCreator shape1SubShapeId = SubShapeIDCreator1.PushID(subShapeIndex, SubShapeBits);

			CollisionDispatch.CollideShapeVsShape(subShape.Shape, Shape2, subShape.TransformScale(Scale1), Scale2, transform1, Transform2, shape1SubShapeId, SubShapeIDCreator2, CollideShapeSettings, Collector, ShapeFilter);
		}

		public ref readonly CollideShapeSettings CollideShapeSettings;
		public CollideShapeCollector Collector;
		public Shape Shape2;
		public Vec3 Scale1;
		public Vec3 Scale2;
		public Mat44 Transform1;
		public Mat44 Transform2;
		public AABox BoundsOf2InSpaceOf1;
		public SubShapeIDCreator SubShapeIDCreator1;
		public SubShapeIDCreator SubShapeIDCreator2;
		public uint SubShapeBits;
		public ShapeFilter ShapeFilter;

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
		public readonly int VisitNodes(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ, ref UVec4 properties, int stackTop)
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
	private static void CollideCompoundVsShape(Shape inShape1, Shape shape2, Vec3 scale1, Vec3 scale2, Mat44 centerOfMassTransform1, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
	{
		JPH.Assert(inShape1.GetSubType() == ShapeSubType.StaticCompound);
		StaticCompoundShape shape1 = JPH.StaticCast<StaticCompoundShape>(inShape1);

		// Port: constructed in place with Init, a constructor call leaves a 256 byte copy of the visitor in the caller
		scoped sCollideCompoundVsShape_Visitor visitor = default;
		visitor.CollideShapeSettings = ref collideShapeSettings;
		visitor.Init(shape1, shape2, scale1, scale2, centerOfMassTransform1, centerOfMassTransform2, subShapeIDCreator1, subShapeIDCreator2, collideShapeSettings, collector, shapeFilter);
		Span<uint> nodeStack = stackalloc uint[StackSize];
		shape1.WalkTree(ref visitor, nodeStack);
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
		public void Init(Shape shape1, StaticCompoundShape shape2, Vec3 scale1, Vec3 scale2, Mat44 centerOfMassTransform1, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
		{
			Collector = collector;
			Shape1 = shape1;
			Scale1 = scale1;
			Scale2 = scale2;
			SubShapeIDCreator1 = subShapeIDCreator1;
			SubShapeIDCreator2 = subShapeIDCreator2;
			SubShapeBits = shape2.GetSubShapeIDBits();
			ShapeFilter = shapeFilter;

			// Get transform from shape 1 to shape 2
			Mat44 transform1To2 = centerOfMassTransform2.InversedRotationTranslation() * centerOfMassTransform1;

			// Convert bounding box of 1 into space of 2
			BoundsOf1InSpaceOf2 = shape1.GetLocalBounds().Scaled(scale1).Transformed(transform1To2);
			BoundsOf1InSpaceOf2.ExpandBy(Vec3.Replicate(collideShapeSettings.MaxSeparationDistance));
		}

		/// <summary>
		/// Returns true when collision detection should abort because it's not possible to find a better hit
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => Collector.ShouldEarlyOut();

		/// <summary>
		/// Tests the bounds of shape 1 vs 4 bounding boxes, returns true for the ones that intersect
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBounds(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ)
		{
			// Scale the bounding boxes
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(Scale2, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Test which bounding boxes collide
			return AABox4VsBox(BoundsOf1InSpaceOf2, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);
		}

		/// <summary>
		/// Test the shape against a single subshape
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitShape(in CompoundShape.SubShape subShape, uint subShapeIndex)
		{
			// Create ID for sub shape
			SubShapeIDCreator shape2SubShapeId = SubShapeIDCreator2.PushID(subShapeIndex, SubShapeBits);

			// Get world transform of 2
			Mat44 transform2 = Transform2 * subShape.GetLocalTransformNoScale(Scale2);

			CollisionDispatch.CollideShapeVsShape(Shape1, subShape.Shape, Scale1, subShape.TransformScale(Scale2), Transform1, transform2, SubShapeIDCreator1, shape2SubShapeId, CollideShapeSettings, Collector, ShapeFilter);
		}

		public ref readonly CollideShapeSettings CollideShapeSettings;
		public CollideShapeCollector Collector;
		public Shape Shape1;
		public Vec3 Scale1;
		public Vec3 Scale2;
		// Port: referenced rather than copied, the caller assigns them (a by value Mat44 parameter cannot be captured by Init)
		public ref readonly Mat44 Transform1;
		public ref readonly Mat44 Transform2;
		public AABox BoundsOf1InSpaceOf2;
		public SubShapeIDCreator SubShapeIDCreator1;
		public SubShapeIDCreator SubShapeIDCreator2;
		public uint SubShapeBits;
		public ShapeFilter ShapeFilter;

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
		public readonly int VisitNodes(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ, ref UVec4 properties, int stackTop)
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
	private static void CollideShapeVsCompound(Shape shape1, Shape inShape2, Vec3 scale1, Vec3 scale2, Mat44 centerOfMassTransform1, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
	{
		JPH.Assert(inShape2.GetSubType() == ShapeSubType.StaticCompound);
		StaticCompoundShape shape2 = JPH.StaticCast<StaticCompoundShape>(inShape2);

		// Port: constructed in place with Init, a constructor call leaves a 256 byte copy of the visitor in the caller
		scoped sCollideShapeVsCompound_Visitor visitor = default;
		visitor.CollideShapeSettings = ref collideShapeSettings;
		visitor.Transform1 = ref centerOfMassTransform1;
		visitor.Transform2 = ref centerOfMassTransform2;
		visitor.Init(shape1, shape2, scale1, scale2, centerOfMassTransform1, centerOfMassTransform2, subShapeIDCreator1, subShapeIDCreator2, collideShapeSettings, collector, shapeFilter);
		Span<uint> nodeStack = stackalloc uint[StackSize];
		shape2.WalkTree(ref visitor, nodeStack);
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
		public void Init(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, StaticCompoundShape shape, Vec3 scale, ShapeFilter shapeFilter, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
		{
			BoxCenter = shapeCast.ShapeWorldBounds.GetCenter();
			BoxExtent = shapeCast.ShapeWorldBounds.GetExtent() + Vec3.Replicate(shapeCastSettings.ExtraConvexRadius);
			Scale = scale;
			ShapeFilter = shapeFilter;
			Collector = collector;
			CenterOfMassTransform2 = centerOfMassTransform2;
			SubShapeIDCreator1 = subShapeIDCreator1;
			SubShapeIDCreator2 = subShapeIDCreator2;
			SubShapeBits = shape.GetSubShapeIDBits();

			// Determine ray properties of cast
			InvDirection.Set(shapeCast.Direction);
		}

		/// <summary>
		/// Returns true when collision detection should abort because it's not possible to find a better hit
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => Collector.ShouldEarlyOut();

		/// <summary>
		/// Tests the shape cast against 4 bounding boxes, returns the distance along the shape cast where the shape first enters the bounding box
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Vec4 TestBounds(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ)
		{
			// Scale the bounding boxes
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(Scale, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Enlarge them by the casted shape's box extents
			AABox4EnlargeWithExtent(BoxExtent, ref bounds_min_x, ref bounds_min_y, ref bounds_min_z, ref bounds_max_x, ref bounds_max_y, ref bounds_max_z);

			// Test ray against the bounding boxes
			return RayAABox4(BoxCenter, InvDirection, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);
		}

		/// <summary>
		/// Test the cast shape against a single subshape
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitShape(in CompoundShape.SubShape subShape, uint subShapeIndex)
		{
			JPH.Assert(subShape.IsValidScale(Scale));

			// Create ID for sub shape
			SubShapeIDCreator shape2SubShapeId = SubShapeIDCreator2.PushID(subShapeIndex, SubShapeBits);

			// Calculate the local transform for this sub shape
			Mat44 localTransform = Mat44.RotationTranslation(subShape.GetRotation(), Scale * subShape.GetPositionCOM());

			// Transform the center of mass of 2
			Mat44 centerOfMassTransform2 = CenterOfMassTransform2 * localTransform;

			// Transform the shape cast
			ShapeCast shapeCast = ShapeCast.PostTransformed(localTransform.InversedRotationTranslation());

			CollisionDispatch.CastShapeVsShapeLocalSpace(shapeCast, ShapeCastSettings, subShape.Shape, subShape.TransformScale(Scale), ShapeFilter, centerOfMassTransform2, SubShapeIDCreator1, shape2SubShapeId, Collector);
		}

		public RayInvDirection InvDirection;
		public Vec3 BoxCenter;
		public Vec3 BoxExtent;
		public Vec3 Scale;
		public ref readonly ShapeCast ShapeCast;
		public ref readonly ShapeCastSettings ShapeCastSettings;
		public ShapeFilter ShapeFilter;
		public CastShapeCollector Collector;
		public Mat44 CenterOfMassTransform2;
		public SubShapeIDCreator SubShapeIDCreator1;
		public SubShapeIDCreator SubShapeIDCreator2;
		public uint SubShapeBits;

		// Members of sCastShapeVsCompound_Visitor

		/// <summary>
		/// Returns true when the node should be visited
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int stackTop) => DistanceStack[stackTop] < Collector.GetPositiveEarlyOutFraction();

		/// <summary>
		/// Test bounds of 4 children and sort them
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public int VisitNodes(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ, ref UVec4 properties, int stackTop)
		{
			// Test bounds of 4 children
			Vec4 distance = TestBounds(boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(distance, Collector.GetPositiveEarlyOutFraction(), ref properties, MemoryMarshal.CreateSpan(ref DistanceStack[stackTop], StackSize - stackTop));
		}

		[System.Runtime.CompilerServices.InlineArray(StackSize)]
		public struct mDistanceStack_Array { private float _element0; }
		public mDistanceStack_Array DistanceStack;
	}

	/// <summary>
	/// Helper functions called by CollisionDispatch
	/// </summary>
	[System.Runtime.CompilerServices.SkipLocalsInit]
	private static void CastShapeVsCompound(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Shape inShape, Vec3 scale, ShapeFilter shapeFilter, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
	{
		JPH.Assert(inShape.GetSubType() == ShapeSubType.StaticCompound);
		StaticCompoundShape shape = JPH.StaticCast<StaticCompoundShape>(inShape);

		// Port: constructed in place with Init, a constructor call leaves a copy of the visitor in the caller
		scoped sCastShapeVsCompound_Visitor visitor = default;
		visitor.ShapeCast = ref shapeCast;
		visitor.ShapeCastSettings = ref shapeCastSettings;
		visitor.Init(shapeCast, shapeCastSettings, shape, scale, shapeFilter, centerOfMassTransform2, subShapeIDCreator1, subShapeIDCreator2, collector);
		Span<uint> nodeStack = stackalloc uint[StackSize];
		shape.WalkTree(ref visitor, nodeStack);
	}

	/// <summary>
	/// Maximum size of the stack during tree walk
	/// </summary>
	private const int StackSize = 128;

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
		ref Node nodes0 = ref MemoryMarshal.GetReference(CollectionsMarshal.AsSpan(_nodes));
		ref SubShape subShapes0 = ref MemoryMarshal.GetReference(CollectionsMarshal.AsSpan(SubShapes));
		do
		{
			// Test if the node is valid, the node should rarely be invalid but it is possible when testing
			// a really large box against the tree that the invalid nodes will intersect with the box
			uint nodeProperties = Unsafe.Add(ref stack0, top);
			if (nodeProperties != INVALID_NODE)
			{
				// Test if node contains triangles
				bool isNode = (nodeProperties & IS_SUBSHAPE) == 0;
				if (isNode)
				{
					JPH.Assert(nodeProperties < (uint)_nodes.Count);
					ref readonly Node node = ref Unsafe.Add(ref nodes0, (int)nodeProperties);

					// Unpack bounds
					UVec4 boundsMinxy = UVec4.LoadInt4(MemoryMarshal.Cast<Node, uint>(MemoryMarshal.CreateReadOnlySpan(in node, 1)).Slice(0, 4));
					HalfFloatConversion.ToFloatLowerUpper(boundsMinxy, out Vec4 boundsMinx, out Vec4 boundsMiny);

					UVec4 boundsMinzmaxx = UVec4.LoadInt4(MemoryMarshal.Cast<Node, uint>(MemoryMarshal.CreateReadOnlySpan(in node, 1)).Slice(4, 4));
					HalfFloatConversion.ToFloatLowerUpper(boundsMinzmaxx, out Vec4 boundsMinz, out Vec4 boundsMaxx);

					UVec4 boundsMaxyz = UVec4.LoadInt4(MemoryMarshal.Cast<Node, uint>(MemoryMarshal.CreateReadOnlySpan(in node, 1)).Slice(8, 4));
					HalfFloatConversion.ToFloatLowerUpper(boundsMaxyz, out Vec4 boundsMaxy, out Vec4 boundsMaxz);

					// Load properties for 4 children
					UVec4 properties = new(Vector128.Create<uint>(node.NodeProperties));

					// Check which sub nodes to visit
					int numResults = visitor.VisitNodes(boundsMinx, boundsMiny, boundsMinz, boundsMaxx, boundsMaxy, boundsMaxz, ref properties, top);

					// Push them onto the stack
					JPH.Assert(top + 4 < StackSize);
					properties.StoreInt4(MemoryMarshal.CreateSpan(ref Unsafe.Add(ref stack0, top), 4));
					top += numResults;
				}
				else
				{
					// Points to a sub shape
					uint subShapeIdx = nodeProperties ^ IS_SUBSHAPE;
					JPH.Assert(subShapeIdx < (uint)SubShapes.Count);
					ref readonly SubShape subShape = ref Unsafe.Add(ref subShapes0, (int)subShapeIdx);

					visitor.VisitShape(subShape, subShapeIdx);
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
			BoundsMinX[(int)index] = HalfFloatConversion.FromFloat(bounds.Min.GetX(), HalfFloatConversion.ROUND_TO_NEG_INF);
			BoundsMinY[(int)index] = HalfFloatConversion.FromFloat(bounds.Min.GetY(), HalfFloatConversion.ROUND_TO_NEG_INF);
			BoundsMinZ[(int)index] = HalfFloatConversion.FromFloat(bounds.Min.GetZ(), HalfFloatConversion.ROUND_TO_NEG_INF);
			BoundsMaxX[(int)index] = HalfFloatConversion.FromFloat(bounds.Max.GetX(), HalfFloatConversion.ROUND_TO_POS_INF);
			BoundsMaxY[(int)index] = HalfFloatConversion.FromFloat(bounds.Max.GetY(), HalfFloatConversion.ROUND_TO_POS_INF);
			BoundsMaxZ[(int)index] = HalfFloatConversion.FromFloat(bounds.Max.GetZ(), HalfFloatConversion.ROUND_TO_POS_INF);
		}

		/// <summary>
		/// Mark the child inIndex as invalid and set its bounding box to invalid
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void SetChildInvalid(uint index)
		{
			// Make this an invalid node
			NodeProperties[(int)index] = INVALID_NODE;

			// Make bounding box invalid
			BoundsMinX[(int)index] = HALF_FLT_MAX;
			BoundsMinY[(int)index] = HALF_FLT_MAX;
			BoundsMinZ[(int)index] = HALF_FLT_MAX;
			BoundsMaxX[(int)index] = HALF_FLT_MAX;
			BoundsMaxY[(int)index] = HALF_FLT_MAX;
			BoundsMaxZ[(int)index] = HALF_FLT_MAX;
		}

		/// <summary>
		/// 4 child bounding boxes
		/// </summary>
		[System.Runtime.CompilerServices.InlineArray(4)]
		public struct mBoundsMinX_Array { private HalfFloat _element0; }
		public mBoundsMinX_Array BoundsMinX;

		[System.Runtime.CompilerServices.InlineArray(4)]
		public struct mBoundsMinY_Array { private HalfFloat _element0; }
		public mBoundsMinY_Array BoundsMinY;

		[System.Runtime.CompilerServices.InlineArray(4)]
		public struct mBoundsMinZ_Array { private HalfFloat _element0; }
		public mBoundsMinZ_Array BoundsMinZ;

		[System.Runtime.CompilerServices.InlineArray(4)]
		public struct mBoundsMaxX_Array { private HalfFloat _element0; }
		public mBoundsMaxX_Array BoundsMaxX;

		[System.Runtime.CompilerServices.InlineArray(4)]
		public struct mBoundsMaxY_Array { private HalfFloat _element0; }
		public mBoundsMaxY_Array BoundsMaxY;

		[System.Runtime.CompilerServices.InlineArray(4)]
		public struct mBoundsMaxZ_Array { private HalfFloat _element0; }
		public mBoundsMaxZ_Array BoundsMaxZ;

		/// <summary>
		/// 4 child node properties
		/// </summary>
		[System.Runtime.CompilerServices.InlineArray(4)]
		public struct mNodeProperties_Array { private uint _element0; }
		public mNodeProperties_Array NodeProperties;
	}

	// static_assert(sizeof(Node) == 64, "Node should be 64 bytes");

	// using Nodes = Array<Node>;

	/// <summary>
	/// Quad tree node structure
	/// </summary>
	private List<Node> _nodes = new();
}
