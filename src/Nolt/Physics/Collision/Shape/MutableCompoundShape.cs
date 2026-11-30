// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>Class that constructs a MutableCompoundShape.</summary>
public sealed class MutableCompoundShapeSettings : CompoundShapeSettings
{
	// See: ShapeSettings
	public override Result<Shape> Create()
	{
		// Build a mutable compound shape
		if (CachedResult.IsEmpty())
		{
			Shape shape = new MutableCompoundShape(this, out CachedResult);
		}
		return CachedResult;
	}
}

/// <summary>
/// A compound shape, sub shapes can be rotated and translated.
/// This shape is optimized for adding / removing and changing the rotation / translation of sub shapes but is less efficient in querying.
/// Shifts all child objects so that they're centered around the center of mass (which needs to be kept up to date by calling AdjustCenterOfMass).
///
/// Note: If you're using MutableCompoundShape and are querying data while modifying the shape you'll have a race condition.
/// In this case it is best to create a new MutableCompoundShape using the Clone function. You replace the shape on a body using BodyInterface::SetShape.
/// If a query is still working on the old shape, it will have taken a reference and keep the old shape alive until the query finishes.
///
/// When you modify a MutableCompoundShape, beware that the SubShapeIDs of all other shapes can change. So be careful when storing SubShapeIDs.
/// </summary>
public sealed class MutableCompoundShape : CompoundShape
{
	// JPH_OVERRIDE_NEW_DELETE: deleted

	/// <summary>Constructor</summary>
	public MutableCompoundShape() : base(ShapeSubType.MutableCompound) { }

	public MutableCompoundShape(MutableCompoundShapeSettings settings, out Result<Shape> result) : base(ShapeSubType.MutableCompound, settings, out result)
	{
		SubShapes.EnsureCapacity(settings.SubShapes.Count);
		foreach (CompoundShapeSettings.SubShapeSettings shape in settings.SubShapes)
		{
			// Start constructing the runtime sub shape
			SubShape outShape = new();
			if (!outShape.FromSettings(shape, out result))
				return;

			SubShapes.Add(outShape);
		}

		AdjustCenterOfMass();

		CalculateSubShapeBounds(0, (uint)SubShapes.Count);

		// Check if we're not exceeding the amount of sub shape id bits
		if (GetSubShapeIDBitsRecursive() > SubShapeID.MaxBits)
		{
			result.SetError("Compound hierarchy is too deep and exceeds the amount of available sub shape ID bits");
			return;
		}

		result.Set(this);
	}

	/// <summary>Clone this shape. Can be used to avoid race conditions. See the documentation of this class for more information.</summary>
	public MutableCompoundShape Clone()
	{
		MutableCompoundShape clone = new();
		clone.SetUserData(GetUserData());

		clone.CenterOfMass = CenterOfMass;
		clone.LocalBounds = LocalBounds;
		clone.SubShapes = new List<SubShape>(SubShapes);
		clone.InnerRadius = InnerRadius;
		clone._subShapeBounds = new List<Bounds>(_subShapeBounds);

		return clone;
	}

	// See Shape::CastRay
	/// <summary>Hoisted from CastRay: the visitor for the ray hit overload.</summary>
	private ref struct CastRay_Visitor : IMutableCompoundVisitor<Vec4>
	{
		// Members of CastRayVisitor
		public RayInvDirection InvDirection;
		public ref readonly RayCast Ray;
		public ref RayCastResult Hit;
		public SubShapeIDCreator SubShapeIDCreator;
		public uint SubShapeBits;
		public bool ReturnValue = false;

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CastRay_Visitor(in RayCast ray, MutableCompoundShape shape, in SubShapeIDCreator subShapeIDCreator, ref RayCastResult hit)
		{
			Ray = ref ray;
			Hit = ref hit;
			SubShapeIDCreator = subShapeIDCreator;
			SubShapeBits = shape.GetSubShapeIDBits();

			// Determine ray properties of cast
			InvDirection.Set(ray.Direction);
		}

		/// <summary>Returns true when collision detection should abort because it's not possible to find a better hit</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => Hit.Fraction <= 0.0f;

		/// <summary>Test ray against 4 bounding boxes and returns the distance where the ray enters the bounding box</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Vec4 TestBounds(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ) => RayAABox4(Ray.Origin, InvDirection, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

		/// <summary>Test the ray against a single subshape</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitShape(in SubShape subShape, uint subShapeIndex)
		{
			// Create ID for sub shape
			SubShapeIDCreator shape2SubShapeId = SubShapeIDCreator.PushID(subShapeIndex, SubShapeBits);

			// Transform the ray
			Mat44 transform = Mat44.InverseRotationTranslation(subShape.GetRotation(), subShape.GetPositionCOM());
			RayCast ray = Ray.Transformed(transform);
			if (subShape.Shape.CastRay(ray, shape2SubShapeId, ref Hit))
				ReturnValue = true;
		}

		public static implicit operator CompoundShape.CastRayVisitor(in CastRay_Visitor value)
		{
			CompoundShape.CastRayVisitor result = new();
			result.InvDirection = value.InvDirection;
			result.Ray = value.Ray;
			result.Hit = ref value.Hit;
			result.SubShapeIDCreator = value.SubShapeIDCreator;
			result.SubShapeBits = value.SubShapeBits;
			result.ReturnValue = value.ReturnValue;
			return result;
		}

		// Members of CastRay_Visitor
		// using Result = Vec4; (type alias inside a type has no C# form; Vec4 is written at each use)

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Vec4 TestBlock(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ) => TestBounds(boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitBlock(Vec4 result)
		{
			UVec4 closer = Vec4.Less(result, Vec4.Replicate(Hit.Fraction));
			return closer.TestAnyTrue();
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitSubShape(Vec4 result, uint indexInBlock) => result[indexInBlock] < Hit.Fraction;
	}

	/// <summary>Hoisted from CastRay: the visitor for the collector overload.</summary>
	private ref struct CastRay_Visitor_2 : IMutableCompoundVisitor<Vec4>
	{
		// Members of CastRayVisitorCollector
		public RayInvDirection InvDirection;
		public ref readonly RayCast Ray;
		public CastRayCollector Collector;
		public SubShapeIDCreator SubShapeIDCreator;
		public uint SubShapeBits;
		public RayCastSettings RayCastSettings;
		public ShapeFilter ShapeFilter;

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CastRay_Visitor_2(in RayCast ray, in RayCastSettings rayCastSettings, MutableCompoundShape shape, in SubShapeIDCreator subShapeIDCreator, CastRayCollector collector, ShapeFilter shapeFilter)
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

		/// <summary>Returns true when collision detection should abort because it's not possible to find a better hit</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => Collector.ShouldEarlyOut();

		/// <summary>Test ray against 4 bounding boxes and returns the distance where the ray enters the bounding box</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Vec4 TestBounds(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ) => RayAABox4(Ray.Origin, InvDirection, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

		/// <summary>Test the ray against a single subshape</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitShape(in SubShape subShape, uint subShapeIndex)
		{
			// Create ID for sub shape
			SubShapeIDCreator shape2SubShapeId = SubShapeIDCreator.PushID(subShapeIndex, SubShapeBits);

			// Transform the ray
			Mat44 transform = Mat44.InverseRotationTranslation(subShape.GetRotation(), subShape.GetPositionCOM());
			RayCast ray = Ray.Transformed(transform);
			subShape.Shape.CastRay(ray, RayCastSettings, shape2SubShapeId, Collector, ShapeFilter);
		}

		public static implicit operator CompoundShape.CastRayVisitorCollector(in CastRay_Visitor_2 value)
		{
			return new CompoundShape.CastRayVisitorCollector
			{
				InvDirection = value.InvDirection,
				Ray = value.Ray,
				Collector = value.Collector,
				SubShapeIDCreator = value.SubShapeIDCreator,
				SubShapeBits = value.SubShapeBits,
				RayCastSettings = value.RayCastSettings,
				ShapeFilter = value.ShapeFilter
			};
		}

		// Members of CastRay_Visitor_2
		// using Result = Vec4; (type alias inside a type has no C# form; Vec4 is written at each use)

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Vec4 TestBlock(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ) => TestBounds(boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitBlock(Vec4 result)
		{
			UVec4 closer = Vec4.Less(result, Vec4.Replicate(Collector.GetEarlyOutFraction()));
			return closer.TestAnyTrue();
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitSubShape(Vec4 result, uint indexInBlock) => result[indexInBlock] < Collector.GetEarlyOutFraction();
	}

	/// <summary>Cast a ray against the shape and return the closest hit.</summary>
	public override bool CastRay(in RayCast ray, in SubShapeIDCreator subShapeIDCreator, ref RayCastResult hit)
	{
		CastRay_Visitor visitor = new(ray, this, subShapeIDCreator, ref hit);
		WalkSubShapes<CastRay_Visitor, Vec4>(ref visitor);
		return visitor.ReturnValue;
	}

	/// <summary>Cast a ray against the shape and collect all hits.</summary>
	public override void CastRay(in RayCast ray, in RayCastSettings rayCastSettings, in SubShapeIDCreator subShapeIDCreator, CastRayCollector collector, ShapeFilter shapeFilter)
	{
		shapeFilter ??= new ShapeFilter();

		// Test shape filter
		if (!shapeFilter.ShouldCollide(this, subShapeIDCreator.GetID()))
			return;

		CastRay_Visitor_2 visitor = new(ray, rayCastSettings, this, subShapeIDCreator, collector, shapeFilter);
		WalkSubShapes<CastRay_Visitor_2, Vec4>(ref visitor);
	}

	// See: Shape::CollidePoint
	/// <summary>Hoisted from CollidePoint: the visitor for the point test.</summary>
	private struct CollidePoint_Visitor : IMutableCompoundVisitor<UVec4>
	{
		// Members of CollidePointVisitor
		public Vec3 Point;
		public SubShapeIDCreator SubShapeIDCreator;
		public CollidePointCollector Collector;
		public uint SubShapeBits;
		public ShapeFilter ShapeFilter;

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CollidePoint_Visitor(Vec3 point, MutableCompoundShape shape, in SubShapeIDCreator subShapeIDCreator, CollidePointCollector collector, ShapeFilter shapeFilter)
		{
			Point = point;
			SubShapeIDCreator = subShapeIDCreator;
			Collector = collector;
			SubShapeBits = shape.GetSubShapeIDBits();
			ShapeFilter = shapeFilter;
		}

		/// <summary>Returns true when collision detection should abort because it's not possible to find a better hit</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => Collector.ShouldEarlyOut();

		/// <summary>Test if point overlaps with 4 boxes, returns true for the ones that do</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBounds(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ) => AABox4VsPoint(Point, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

		/// <summary>Test the point against a single subshape</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitShape(in SubShape subShape, uint subShapeIndex)
		{
			// Create ID for sub shape
			SubShapeIDCreator shape2SubShapeId = SubShapeIDCreator.PushID(subShapeIndex, SubShapeBits);

			// Transform the point
			Mat44 transform = Mat44.InverseRotationTranslation(subShape.GetRotation(), subShape.GetPositionCOM());
			subShape.Shape.CollidePoint(transform * Point, shape2SubShapeId, Collector, ShapeFilter);
		}

		public static implicit operator CompoundShape.CollidePointVisitor(in CollidePoint_Visitor value)
		{
			return new CompoundShape.CollidePointVisitor
			{
				Point = value.Point,
				SubShapeIDCreator = value.SubShapeIDCreator,
				Collector = value.Collector,
				SubShapeBits = value.SubShapeBits,
				ShapeFilter = value.ShapeFilter
			};
		}

		// Members of CollidePoint_Visitor
		// using Result = UVec4; (type alias inside a type has no C# form; UVec4 is written at each use)

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBlock(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ) => TestBounds(boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitBlock(UVec4 result) => result.TestAnyTrue();

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitSubShape(UVec4 result, uint indexInBlock) => result[indexInBlock] != 0;
	}

	/// <summary>Test if a point is inside the shape and collect the sub shapes that contain it.</summary>
	public override void CollidePoint(Vec3 point, in SubShapeIDCreator subShapeIDCreator, CollidePointCollector collector, ShapeFilter shapeFilter = null)
	{
		shapeFilter ??= new ShapeFilter();

		// Test shape filter
		if (!shapeFilter.ShouldCollide(this, subShapeIDCreator.GetID()))
			return;

		CollidePoint_Visitor visitor = new(point, this, subShapeIDCreator, collector, shapeFilter);
		WalkSubShapes<CollidePoint_Visitor, UVec4>(ref visitor);
	}

	// See Shape::CollectTransformedShapes
	/// <summary>Hoisted from CollectTransformedShapes: the visitor that collects transformed sub shapes.</summary>
	private struct CollectTransformedShapes_Visitor : IMutableCompoundVisitor<UVec4>
	{
		// Members of CollectTransformedShapesVisitor
		public AABox Box = new();
		public OrientedBox LocalBox;
		public Vec3 PositionCOM;
		public Quat Rotation;
		public Vec3 Scale;
		public SubShapeIDCreator SubShapeIDCreator;
		public TransformedShapeCollector Collector;
		public uint SubShapeBits;
		public ShapeFilter ShapeFilter;

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CollectTransformedShapes_Visitor(in AABox box, MutableCompoundShape shape, Vec3 positionCOM, Quat rotation, Vec3 scale, in SubShapeIDCreator subShapeIDCreator, TransformedShapeCollector collector, ShapeFilter shapeFilter)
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

		/// <summary>Returns true when collision detection should abort because it's not possible to find a better hit</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => Collector.ShouldEarlyOut();

		/// <summary>Tests 4 bounding boxes against the query box, returns true for the ones that collide</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBounds(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ)
		{
			// Scale the bounding boxes of this node
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(Scale, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Test which nodes collide
			return AABox4VsBox(LocalBox, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);
		}

		/// <summary>Collect the transformed sub shapes for a single subshape</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitShape(in SubShape subShape, uint subShapeIndex)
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

		public static implicit operator CompoundShape.CollectTransformedShapesVisitor(in CollectTransformedShapes_Visitor value)
		{
			return new CompoundShape.CollectTransformedShapesVisitor
			{
				Box = value.Box,
				LocalBox = value.LocalBox,
				PositionCOM = value.PositionCOM,
				Rotation = value.Rotation,
				Scale = value.Scale,
				SubShapeIDCreator = value.SubShapeIDCreator,
				Collector = value.Collector,
				SubShapeBits = value.SubShapeBits,
				ShapeFilter = value.ShapeFilter
			};
		}

		// Members of CollectTransformedShapes_Visitor
		// using Result = UVec4; (type alias inside a type has no C# form; UVec4 is written at each use)

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBlock(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ) => TestBounds(boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitBlock(UVec4 result) => result.TestAnyTrue();

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitSubShape(UVec4 result, uint indexInBlock) => result[indexInBlock] != 0;
	}

	/// <summary>Collect the transformed sub shapes that collide with the box.</summary>
	public override void CollectTransformedShapes(in AABox box, Vec3 positionCOM, Quat rotation, Vec3 scale, in SubShapeIDCreator subShapeIDCreator, TransformedShapeCollector collector, ShapeFilter shapeFilter)
	{
		// Test shape filter
		if (!shapeFilter.ShouldCollide(this, subShapeIDCreator.GetID()))
			return;

		CollectTransformedShapes_Visitor visitor = new(box, this, positionCOM, rotation, scale, subShapeIDCreator, collector, shapeFilter);
		WalkSubShapes<CollectTransformedShapes_Visitor, UVec4>(ref visitor);
	}

	/// <summary>Get the sub shape indices that intersect with an axis aligned box. The number of results is returned.</summary>
	public override int GetIntersectingSubShapes(in AABox box, Span<uint> subShapeIndices)
	{
		GetIntersectingSubShapesVisitorMC<AABox> visitor = new(box, subShapeIndices);
		WalkSubShapes<GetIntersectingSubShapesVisitorMC<AABox>, UVec4>(ref visitor);
		return visitor.GetNumResults();
	}

	/// <summary>Get the sub shape indices that intersect with an oriented box. The number of results is returned.</summary>
	public override int GetIntersectingSubShapes(in OrientedBox box, Span<uint> subShapeIndices)
	{
		GetIntersectingSubShapesVisitorMC<OrientedBox> visitor = new(box, subShapeIndices);
		WalkSubShapes<GetIntersectingSubShapesVisitorMC<OrientedBox>, UVec4>(ref visitor);
		return visitor.GetNumResults();
	}

	/// <summary>See Shape</summary>
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		// Write bounds
		uint boundsSize = (((uint)SubShapes.Count + 3) >> 2) * (uint)Unsafe.SizeOf<Bounds>();
		stream.WriteBytes(MemoryMarshal.AsBytes(CollectionsMarshal.AsSpan(_subShapeBounds)).Slice(0, (int)boundsSize));
	}

	/// <summary>See Shape::GetStats</summary>
	public override Stats GetStats() => new Stats((nuint)(Unsafe.SizeOf<MutableCompoundShape>() + SubShapes.Count * Unsafe.SizeOf<SubShape>() + _subShapeBounds.Count * Unsafe.SizeOf<Bounds>()), 0);

	// @{
	// @name Mutating shapes. Note that this is not thread safe, so you need to ensure that any bodies that use this shape are locked at the time of modification using BodyLockWrite. After modification you need to call BodyInterface::NotifyShapeChanged to update the broadphase and collision caches.

	/// <summary>
	/// Adding a new shape.
	/// Beware this can create a race condition if you're running collision queries in parallel. See class documentation for more information.
	/// </summary>
	/// <param name="position">The position of the new shape</param>
	/// <param name="rotation">The orientation of the new shape</param>
	/// <param name="shape">The shape to add</param>
	/// <param name="userData">User data that will be stored with the shape and can be retrieved using GetCompoundUserData</param>
	/// <param name="index">Index where to insert the shape, UINT_MAX to add to the end</param>
	/// <returns>The index of the newly added shape</returns>
	public uint AddShape(Vec3 position, Quat rotation, Shape shape, uint userData = 0, uint index = UINT_MAX)
	{
		SubShape subShape = new();
		subShape.Shape = shape;
		subShape.UserData = userData;
		subShape.SetTransform(position, rotation, CenterOfMass);

		if (index >= SubShapes.Count)
		{
			uint shapeIdx = (uint)SubShapes.Count;
			SubShapes.Add(subShape);
			CalculateSubShapeBounds(shapeIdx, 1);
			return shapeIdx;
		}
		else
		{
			SubShapes.Insert((int)index, subShape);
			CalculateSubShapeBounds(index, (uint)SubShapes.Count - index);
			return index;
		}
	}

	/// <summary>Remove a shape by index.</summary>
	public void RemoveShape(uint index)
	{
		SubShapes.RemoveAt((int)index);

		// We always need to recalculate the bounds of the sub shapes as we test blocks
		// of 4 sub shapes at a time and removed shapes get their bounds updated
		// to repeat the bounds of the previous sub shape
		uint numBounds = (uint)SubShapes.Count - index;
		CalculateSubShapeBounds(index, numBounds);
	}

	/// <summary>Modify the position / orientation of a shape.</summary>
	public void ModifyShape(uint index, Vec3 position, Quat rotation)
	{
		ref SubShape subShape = ref CollectionsMarshal.AsSpan(SubShapes)[(int)index];
		subShape.SetTransform(position, rotation, CenterOfMass);

		CalculateSubShapeBounds(index, 1);
	}

	/// <summary>Modify the position / orientation and shape at the same time.</summary>
	public void ModifyShape(uint index, Vec3 position, Quat rotation, Shape shape)
	{
		ref SubShape subShape = ref CollectionsMarshal.AsSpan(SubShapes)[(int)index];
		subShape.Shape = shape;
		subShape.SetTransform(position, rotation, CenterOfMass);

		CalculateSubShapeBounds(index, 1);
	}

	/// <summary>
	/// Batch set positions / orientations, this avoids duplicate work due to bounding box calculation.
	/// </summary>
	/// <param name="startIndex">Index of first shape to update</param>
	/// <param name="number">Number of shapes to update</param>
	/// <param name="positions">A list of positions with arbitrary stride</param>
	/// <param name="rotations">A list of orientations with arbitrary stride</param>
	/// <param name="positionStride">The position stride (the number of bytes between the first and second element)</param>
	/// <param name="rotationStride">The orientation stride (the number of bytes between the first and second element)</param>
	public void ModifyShapes(uint startIndex, uint number, ReadOnlySpan<byte> positions, ReadOnlySpan<byte> rotations, uint positionStride = 16, uint rotationStride = 16)
	{
		JPH.Assert(startIndex + number <= SubShapes.Count);

		Span<SubShape> dests = CollectionsMarshal.AsSpan(SubShapes);
		int pos = 0;
		int rot = 0;
		for (int dest = (int)startIndex, destEnd = (int)(startIndex + number); dest < destEnd; ++dest)
		{
			// Update transform
			dests[dest].SetTransform(MemoryMarshal.Read<Vec3>(positions.Slice(pos)), MemoryMarshal.Read<Quat>(rotations.Slice(rot)), CenterOfMass);

			// Advance pointer in position / rotation buffer
			pos += (int)positionStride;
			rot += (int)rotationStride;
		}

		CalculateSubShapeBounds(startIndex, number);
	}

	/// <summary>
	/// Batch set positions / orientations / shapes, this avoids duplicate work due to bounding box calculation.
	/// </summary>
	/// <param name="startIndex">Index of first shape to update</param>
	/// <param name="number">Number of shapes to update</param>
	/// <param name="positions">A list of positions with arbitrary stride</param>
	/// <param name="rotations">A list of orientations with arbitrary stride</param>
	/// <param name="inShapes">A list of shapes with arbitrary stride</param>
	/// <param name="positionStride">The position stride (the number of bytes between the first and second element)</param>
	/// <param name="rotationStride">The orientation stride (the number of bytes between the first and second element)</param>
	/// <param name="shapeStride">The shape stride (the number of elements between the first and second shape; managed references cannot be byte-strided, so this one is counted in elements, default 1)</param>
	public void ModifyShapes(uint startIndex, uint number, ReadOnlySpan<byte> positions, ReadOnlySpan<byte> rotations, ReadOnlySpan<Shape> inShapes, uint positionStride = 16, uint rotationStride = 16, uint shapeStride = 1)
	{
		JPH.Assert(startIndex + number <= SubShapes.Count);

		Span<SubShape> dests = CollectionsMarshal.AsSpan(SubShapes);
		int pos = 0;
		int rot = 0;
		int shapes = 0;
		for (int dest = (int)startIndex, destEnd = (int)(startIndex + number); dest < destEnd; ++dest)
		{
			// Update shape and transform
			dests[dest].Shape = inShapes[shapes];
			dests[dest].SetTransform(MemoryMarshal.Read<Vec3>(positions.Slice(pos)), MemoryMarshal.Read<Quat>(rotations.Slice(rot)), CenterOfMass);

			// Advance pointer in position / rotation / shape buffer
			pos += (int)positionStride;
			rot += (int)rotationStride;
			shapes += (int)shapeStride;
		}

		CalculateSubShapeBounds(startIndex, number);
	}

	// @}

	/// <summary>
	/// Recalculate the center of mass and shift all objects so they're centered around it
	/// (this needs to be done of dynamic bodies and if the center of mass changes significantly due to adding / removing / repositioning sub shapes or else the simulation will look unnatural)
	/// Note that after adjusting the center of mass of an object you need to call BodyInterface::NotifyShapeChanged and Constraint::NotifyShapeChanged on the relevant bodies / constraints.
	/// Beware this can create a race condition if you're running collision queries in parallel. See class documentation for more information.
	/// </summary>
	public void AdjustCenterOfMass()
	{
		// First calculate the delta of the center of mass
		float mass = 0.0f;
		Vec3 centerOfMass = Vec3.Zero();
		foreach (CompoundShape.SubShape subShape in SubShapes)
		{
			MassProperties child = subShape.Shape.GetMassProperties();
			mass += child.Mass;
			centerOfMass += subShape.GetPositionCOM() * child.Mass;
		}
		if (mass > 0.0f)
			centerOfMass /= mass;

		// Now adjust all shapes to recenter around center of mass
		foreach (ref CompoundShape.SubShape subShape in CollectionsMarshal.AsSpan(SubShapes))
			subShape.SetPositionCOM(subShape.GetPositionCOM() - centerOfMass);

		// Update bounding boxes
		foreach (ref Bounds bounds in CollectionsMarshal.AsSpan(_subShapeBounds))
		{
			Vec4 xxxx = centerOfMass.SplatX();
			Vec4 yyyy = centerOfMass.SplatY();
			Vec4 zzzz = centerOfMass.SplatZ();
			bounds.MinX -= xxxx;
			bounds.MinY -= yyyy;
			bounds.MinZ -= zzzz;
			bounds.MaxX -= xxxx;
			bounds.MaxY -= yyyy;
			bounds.MaxZ -= zzzz;
		}
		LocalBounds.Translate(-centerOfMass);

		// And adjust the center of mass for this shape in the opposite direction
		CenterOfMass += centerOfMass;
	}

	// Register shape functions with the registry
	/// <summary>Register shape functions with the registry</summary>
	public static unsafe void Register()
	{
		ref ShapeFunctions f = ref ShapeFunctions.Get(ShapeSubType.MutableCompound);
		f.Construct = () => new MutableCompoundShape();
		f.Color = Color.DarkOrange;

		foreach (ShapeSubType s in AllSubShapeTypes)
		{
			CollisionDispatch.RegisterCollideShape(ShapeSubType.MutableCompound, s, &CollideCompoundVsShape);
			CollisionDispatch.RegisterCollideShape(s, ShapeSubType.MutableCompound, &CollideShapeVsCompound);
			CollisionDispatch.RegisterCastShape(s, ShapeSubType.MutableCompound, &CastShapeVsCompound);
		}
	}

	/// <summary>See: Shape::RestoreBinaryState</summary>
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		// Ensure that we have allocated the required space for mSubShapeBounds
		EnsureSubShapeBoundsCapacity();

		// Read bounds
		uint boundsSize = (((uint)SubShapes.Count + 3) >> 2) * (uint)Unsafe.SizeOf<Bounds>();
		stream.ReadBytes(MemoryMarshal.AsBytes(CollectionsMarshal.AsSpan(_subShapeBounds)).Slice(0, (int)boundsSize));
	}

	// Visitor for GetIntersectingSubShapes
	/// <summary>Visitor for GetIntersectingSubShapes; the base struct's members are repeated here because a C# struct has no base.</summary>
	private ref struct GetIntersectingSubShapesVisitorMC<BoxType> : IMutableCompoundVisitor<UVec4>
	{
		// Members of GetIntersectingSubShapesVisitor
		private readonly BoxType _box;
		private Span<uint> _subShapeIndices;
		private readonly int _maxSubShapeIndices;
		private int _numResults = 0;

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public GetIntersectingSubShapesVisitorMC(in BoxType box, Span<uint> subShapeIndices)
		{
			_box = box;
			_subShapeIndices = subShapeIndices;
			_maxSubShapeIndices = subShapeIndices.Length;
		}

		// The implicit operator to the base CompoundShape.GetIntersectingSubShapesVisitor<BoxType> is omitted: nothing in the port converts this visitor to its base (it is only passed to WalkSubShapes as its own type)

		/// <summary>Returns true when collision detection should abort because the buffer is full</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => _numResults >= _maxSubShapeIndices;

		/// <summary>Tests the box vs 4 bounding boxes, returns true for the ones that intersect</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBounds(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ)
		{
			// Test which bounding boxes collide
			if (typeof(BoxType) == typeof(AABox))
				return AABox4VsBox(Unsafe.As<BoxType, AABox>(ref Unsafe.AsRef(in _box)), boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);
			return AABox4VsBox(Unsafe.As<BoxType, OrientedBox>(ref Unsafe.AsRef(in _box)), boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);
		}

		/// <summary>Records a hit</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitShape(in SubShape subShape, uint subShapeIndex)
		{
			JPH.Assert(_numResults < _maxSubShapeIndices);
			_subShapeIndices[_numResults] = subShapeIndex;
			_numResults++;
		}

		/// <summary>Get the number of indices that were found</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int GetNumResults() => _numResults;

		// Members of GetIntersectingSubShapesVisitorMC
		// using Result = UVec4; (type alias inside a type has no C# form; UVec4 is written at each use)

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBlock(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ) => TestBounds(boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitBlock(UVec4 result) => result.TestAnyTrue();

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitSubShape(UVec4 result, uint indexInBlock) => result[indexInBlock] != 0;
	}

	/// <summary>Get the number of blocks of 4 bounding boxes</summary>
	private uint GetNumBlocks() => (((uint)SubShapes.Count) + 3) >> 2;

	/// <summary>Ensure that the mSubShapeBounds has enough space to store bounding boxes equivalent to the number of shapes in mSubShapes</summary>
	private void EnsureSubShapeBoundsCapacity()
	{
		// Check if we have enough space
		uint newCapacity = ((uint)SubShapes.Count + 3) >> 2;
		if (_subShapeBounds.Count < newCapacity)
			_subShapeBounds.Resize((int)newCapacity);
	}

	/// <summary>Update mSubShapeBounds</summary>
	/// <param name="startIdx">First sub shape to update</param>
	/// <param name="number">Number of shapes to update</param>
	private void CalculateSubShapeBounds(uint startIdx, uint number)
	{
		// Ensure that we have allocated the required space for mSubShapeBounds
		EnsureSubShapeBoundsCapacity();

		// Loop over blocks of 4 sub shapes
		for (uint subShapeIdxStart = startIdx & ~(uint)3, subShapeIdxEnd = startIdx + number; subShapeIdxStart < subShapeIdxEnd; subShapeIdxStart += 4)
		{
			Mat44 boundsMin = new();
			Mat44 boundsMax = new();

			AABox subShapeBounds = new();
			for (uint col = 0; col < 4; ++col)
			{
				uint subShapeIdx = subShapeIdxStart + col;
				if (subShapeIdx < SubShapes.Count) // else reuse sub_shape_bounds from previous iteration
				{
					ref readonly SubShape subShape = ref CollectionsMarshal.AsSpan(SubShapes)[(int)subShapeIdx];

					// Transform the shape's bounds into our local space
					Mat44 transform = Mat44.RotationTranslation(subShape.GetRotation(), subShape.GetPositionCOM());

					// Get the bounding box
					subShapeBounds = subShape.Shape.GetWorldSpaceBounds(transform, Vec3.One());
				}

				// Put the bounds as columns in a matrix
				boundsMin.SetColumn3(col, subShapeBounds.Min);
				boundsMax.SetColumn3(col, subShapeBounds.Max);
			}

			// Transpose to go to structure of arrays format
			Mat44 boundsMinT = boundsMin.Transposed();
			Mat44 boundsMaxT = boundsMax.Transposed();

			// Store in our bounds array
			ref Bounds bounds = ref CollectionsMarshal.AsSpan(_subShapeBounds)[(int)(subShapeIdxStart >> 2)];
			bounds.MinX = boundsMinT.GetColumn4(0);
			bounds.MinY = boundsMinT.GetColumn4(1);
			bounds.MinZ = boundsMinT.GetColumn4(2);
			bounds.MaxX = boundsMaxT.GetColumn4(0);
			bounds.MaxY = boundsMaxT.GetColumn4(1);
			bounds.MaxZ = boundsMaxT.GetColumn4(2);
		}

		CalculateLocalBounds();
	}

	/// <summary>Calculate mLocalBounds from mSubShapeBounds</summary>
	private void CalculateLocalBounds()
	{
		uint numBlocks = GetNumBlocks();
		if (numBlocks > 0)
		{
			Span<Bounds> boundsSpan = CollectionsMarshal.AsSpan(_subShapeBounds);

			// Initialize min/max for first block
			ref readonly Bounds bounds = ref boundsSpan[0];
			Vec4 minX = bounds.MinX;
			Vec4 minY = bounds.MinY;
			Vec4 minZ = bounds.MinZ;
			Vec4 maxX = bounds.MaxX;
			Vec4 maxY = bounds.MaxY;
			Vec4 maxZ = bounds.MaxZ;

			// Accumulate other blocks
			for (uint block = 1; block < numBlocks; ++block)
			{
				bounds = ref boundsSpan[(int)block];
				minX = Vec4.Min(minX, bounds.MinX);
				minY = Vec4.Min(minY, bounds.MinY);
				minZ = Vec4.Min(minZ, bounds.MinZ);
				maxX = Vec4.Max(maxX, bounds.MaxX);
				maxY = Vec4.Max(maxY, bounds.MaxY);
				maxZ = Vec4.Max(maxZ, bounds.MaxZ);
			}

			// Calculate resulting bounding box
			LocalBounds.Min.SetX(minX.ReduceMin());
			LocalBounds.Min.SetY(minY.ReduceMin());
			LocalBounds.Min.SetZ(minZ.ReduceMin());
			LocalBounds.Max.SetX(maxX.ReduceMax());
			LocalBounds.Max.SetY(maxY.ReduceMax());
			LocalBounds.Max.SetZ(maxZ.ReduceMax());
		}
		else
		{
			// There are no subshapes, make the bounding box empty
			LocalBounds.Min = LocalBounds.Max = Vec3.Zero();
		}

		// Cache the inner radius as it can take a while to recursively iterate over all sub shapes
		CalculateInnerRadius();
	}

	/// <summary>Walk the sub shapes and call Visitor::VisitShape for each sub shape encountered</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private void WalkSubShapes<Visitor, TResult>(ref Visitor visitor) where Visitor : IMutableCompoundVisitor<TResult>, allows ref struct
	{
		// Loop over all blocks of 4 bounding boxes
		for (uint block = 0, numBlocks = GetNumBlocks(); block < numBlocks; ++block)
		{
			// Test the bounding boxes
			ref readonly Bounds bounds = ref CollectionsMarshal.AsSpan(_subShapeBounds)[(int)block];
			TResult result = visitor.TestBlock(bounds.MinX, bounds.MinY, bounds.MinZ, bounds.MaxX, bounds.MaxY, bounds.MaxZ);

			// Check if any of the bounding boxes collided
			if (visitor.ShouldVisitBlock(result))
			{
				// Go through the individual boxes
				uint subShapeStartIdx = block << 2;
				for (uint col = 0, maxCol = ((uint)SubShapes.Count - subShapeStartIdx < 4 ? (uint)SubShapes.Count - subShapeStartIdx : 4); col < maxCol; ++col) // Don't read beyond the end of the subshapes array
					if (visitor.ShouldVisitSubShape(result, col)) // Because the early out fraction can change, we need to retest every shape
					{
						// Test sub shape
						uint subShapeIdx = subShapeStartIdx + col;
						ref readonly SubShape subShape = ref CollectionsMarshal.AsSpan(SubShapes)[(int)subShapeIdx];
						visitor.VisitShape(subShape, subShapeIdx);

						// If no better collision is available abort
						if (visitor.ShouldAbort())
							break;
					}
			}
		}
	}

	// Helper functions called by CollisionDispatch
	/// <summary>Hoisted from sCollideCompoundVsShape: the visitor for a compound shape against another shape.</summary>
	private ref struct sCollideCompoundVsShape_Visitor : IMutableCompoundVisitor<UVec4>
	{
		// Members of CollideCompoundVsShapeVisitor
		public ref readonly CollideShapeSettings CollideShapeSettings;
		public CollideShapeCollector Collector;
		public Shape Shape2;
		public Vec3 Scale1;
		public Vec3 Scale2;
		public Mat44 Transform1;
		public Mat44 Transform2;
		public AABox BoundsOf2InSpaceOf1 = new();
		public SubShapeIDCreator SubShapeIDCreator1;
		public SubShapeIDCreator SubShapeIDCreator2;
		public uint SubShapeBits;
		public ShapeFilter ShapeFilter;

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public sCollideCompoundVsShape_Visitor(MutableCompoundShape shape1, Shape shape2, Vec3 scale1, Vec3 scale2, Mat44 centerOfMassTransform1, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
		{
			CollideShapeSettings = ref collideShapeSettings;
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

		/// <summary>Returns true when collision detection should abort because it's not possible to find a better hit</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => Collector.ShouldEarlyOut();

		/// <summary>Tests the bounds of shape 2 vs 4 bounding boxes, returns true for the ones that intersect</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBounds(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ)
		{
			// Scale the bounding boxes
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(Scale1, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Test which boxes collide
			return AABox4VsBox(BoundsOf2InSpaceOf1, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);
		}

		/// <summary>Test the shape against a single subshape</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitShape(in SubShape subShape, uint subShapeIndex)
		{
			// Get world transform of 1
			Mat44 transform1 = Transform1 * subShape.GetLocalTransformNoScale(Scale1);

			// Create ID for sub shape
			SubShapeIDCreator shape1SubShapeId = SubShapeIDCreator1.PushID(subShapeIndex, SubShapeBits);

			CollisionDispatch.CollideShapeVsShape(subShape.Shape, Shape2, subShape.TransformScale(Scale1), Scale2, transform1, Transform2, shape1SubShapeId, SubShapeIDCreator2, CollideShapeSettings, Collector, ShapeFilter);
		}

		public static implicit operator CompoundShape.CollideCompoundVsShapeVisitor(in sCollideCompoundVsShape_Visitor value)
		{
			return new CompoundShape.CollideCompoundVsShapeVisitor
			{
				CollideShapeSettings = value.CollideShapeSettings,
				Collector = value.Collector,
				Shape2 = value.Shape2,
				Scale1 = value.Scale1,
				Scale2 = value.Scale2,
				Transform1 = value.Transform1,
				Transform2 = value.Transform2,
				BoundsOf2InSpaceOf1 = value.BoundsOf2InSpaceOf1,
				SubShapeIDCreator1 = value.SubShapeIDCreator1,
				SubShapeIDCreator2 = value.SubShapeIDCreator2,
				SubShapeBits = value.SubShapeBits,
				ShapeFilter = value.ShapeFilter
			};
		}

		// Members of sCollideCompoundVsShape_Visitor
		// using Result = UVec4; (type alias inside a type has no C# form; UVec4 is written at each use)

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBlock(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ) => TestBounds(boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitBlock(UVec4 result) => result.TestAnyTrue();

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitSubShape(UVec4 result, uint indexInBlock) => result[indexInBlock] != 0;
	}

	/// <summary>Hoisted from sCollideShapeVsCompound: the visitor for a shape against a compound shape.</summary>
	private ref struct sCollideShapeVsCompound_Visitor : IMutableCompoundVisitor<UVec4>
	{
		// Members of CollideShapeVsCompoundVisitor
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

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void Init(Shape shape1, MutableCompoundShape shape2, Vec3 scale1, Vec3 scale2, Mat44 centerOfMassTransform1, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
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

		/// <summary>Returns true when collision detection should abort because it's not possible to find a better hit</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => Collector.ShouldEarlyOut();

		/// <summary>Tests the bounds of shape 1 vs 4 bounding boxes, returns true for the ones that intersect</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBounds(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ)
		{
			// Scale the bounding boxes
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(Scale2, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Test which bounding boxes collide
			return AABox4VsBox(BoundsOf1InSpaceOf2, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);
		}

		/// <summary>Test the shape against a single subshape</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitShape(in SubShape subShape, uint subShapeIndex)
		{
			// Create ID for sub shape
			SubShapeIDCreator shape2SubShapeId = SubShapeIDCreator2.PushID(subShapeIndex, SubShapeBits);

			// Get world transform of 2
			Mat44 transform2 = Transform2 * subShape.GetLocalTransformNoScale(Scale2);

			CollisionDispatch.CollideShapeVsShape(Shape1, subShape.Shape, Scale1, subShape.TransformScale(Scale2), Transform1, transform2, SubShapeIDCreator1, shape2SubShapeId, CollideShapeSettings, Collector, ShapeFilter);
		}

		public static implicit operator CompoundShape.CollideShapeVsCompoundVisitor(in sCollideShapeVsCompound_Visitor value)
		{
			return new CompoundShape.CollideShapeVsCompoundVisitor
			{
				CollideShapeSettings = value.CollideShapeSettings,
				Collector = value.Collector,
				Shape1 = value.Shape1,
				Scale1 = value.Scale1,
				Scale2 = value.Scale2,
				Transform1 = value.Transform1,
				Transform2 = value.Transform2,
				BoundsOf1InSpaceOf2 = value.BoundsOf1InSpaceOf2,
				SubShapeIDCreator1 = value.SubShapeIDCreator1,
				SubShapeIDCreator2 = value.SubShapeIDCreator2,
				SubShapeBits = value.SubShapeBits,
				ShapeFilter = value.ShapeFilter
			};
		}

		// Members of sCollideShapeVsCompound_Visitor
		// using Result = UVec4; (type alias inside a type has no C# form; UVec4 is written at each use)

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBlock(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ) => TestBounds(boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitBlock(UVec4 result) => result.TestAnyTrue();

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitSubShape(UVec4 result, uint indexInBlock) => result[indexInBlock] != 0;
	}

	/// <summary>Hoisted from sCastShapeVsCompound: the visitor for a shape cast against a compound shape.</summary>
	private ref struct sCastShapeVsCompound_Visitor : IMutableCompoundVisitor<Vec4>
	{
		// Members of CastShapeVisitor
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

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public sCastShapeVsCompound_Visitor(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, MutableCompoundShape shape, Vec3 scale, ShapeFilter shapeFilter, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
		{
			BoxCenter = shapeCast.ShapeWorldBounds.GetCenter();
			BoxExtent = shapeCast.ShapeWorldBounds.GetExtent() + Vec3.Replicate(shapeCastSettings.ExtraConvexRadius);
			Scale = scale;
			ShapeCast = ref shapeCast;
			ShapeCastSettings = ref shapeCastSettings;
			ShapeFilter = shapeFilter;
			Collector = collector;
			CenterOfMassTransform2 = centerOfMassTransform2;
			SubShapeIDCreator1 = subShapeIDCreator1;
			SubShapeIDCreator2 = subShapeIDCreator2;
			SubShapeBits = shape.GetSubShapeIDBits();

			// Determine ray properties of cast
			InvDirection.Set(shapeCast.Direction);
		}

		/// <summary>Returns true when collision detection should abort because it's not possible to find a better hit</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => Collector.ShouldEarlyOut();

		/// <summary>Tests the shape cast against 4 bounding boxes, returns the distance along the shape cast where the shape first enters the bounding box</summary>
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

		/// <summary>Test the cast shape against a single subshape</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitShape(in SubShape subShape, uint subShapeIndex)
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

		public static implicit operator CompoundShape.CastShapeVisitor(in sCastShapeVsCompound_Visitor value)
		{
			return new CompoundShape.CastShapeVisitor
			{
				InvDirection = value.InvDirection,
				BoxCenter = value.BoxCenter,
				BoxExtent = value.BoxExtent,
				Scale = value.Scale,
				ShapeCast = value.ShapeCast,
				ShapeCastSettings = value.ShapeCastSettings,
				ShapeFilter = value.ShapeFilter,
				Collector = value.Collector,
				CenterOfMassTransform2 = value.CenterOfMassTransform2,
				SubShapeIDCreator1 = value.SubShapeIDCreator1,
				SubShapeIDCreator2 = value.SubShapeIDCreator2,
				SubShapeBits = value.SubShapeBits
			};
		}

		// Members of sCastShapeVsCompound_Visitor
		// using Result = Vec4; (type alias inside a type has no C# form; Vec4 is written at each use)

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Vec4 TestBlock(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ) => TestBounds(boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitBlock(Vec4 result)
		{
			UVec4 closer = Vec4.Less(result, Vec4.Replicate(Collector.GetPositiveEarlyOutFraction()));
			return closer.TestAnyTrue();
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitSubShape(Vec4 result, uint indexInBlock) => result[indexInBlock] < Collector.GetPositiveEarlyOutFraction();
	}

	/// <summary>Collide a compound shape (shape 1) with another shape (shape 2).</summary>
	private static void CollideCompoundVsShape(Shape inShape1, Shape shape2, Vec3 scale1, Vec3 scale2, Mat44 centerOfMassTransform1, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
	{
		JPH.Assert(inShape1.GetSubType() == ShapeSubType.MutableCompound);
		MutableCompoundShape shape1 = JPH.StaticCast<MutableCompoundShape>(inShape1);

		sCollideCompoundVsShape_Visitor visitor = new(shape1, shape2, scale1, scale2, centerOfMassTransform1, centerOfMassTransform2, subShapeIDCreator1, subShapeIDCreator2, collideShapeSettings, collector, shapeFilter);
		shape1.WalkSubShapes<sCollideCompoundVsShape_Visitor, UVec4>(ref visitor);
	}

	/// <summary>Collide a shape (shape 1) with a compound shape (shape 2).</summary>
	private static void CollideShapeVsCompound(Shape shape1, Shape inShape2, Vec3 scale1, Vec3 scale2, Mat44 centerOfMassTransform1, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
	{
		JPH.Assert(inShape2.GetSubType() == ShapeSubType.MutableCompound);
		MutableCompoundShape shape2 = JPH.StaticCast<MutableCompoundShape>(inShape2);

		// Port: constructed in place with Init, a constructor call leaves a copy of the visitor in the caller
		scoped sCollideShapeVsCompound_Visitor visitor = default;
		visitor.CollideShapeSettings = ref collideShapeSettings;
		visitor.Transform1 = ref centerOfMassTransform1;
		visitor.Transform2 = ref centerOfMassTransform2;
		visitor.Init(shape1, shape2, scale1, scale2, centerOfMassTransform1, centerOfMassTransform2, subShapeIDCreator1, subShapeIDCreator2, collideShapeSettings, collector, shapeFilter);
		shape2.WalkSubShapes<sCollideShapeVsCompound_Visitor, UVec4>(ref visitor);
	}

	/// <summary>Cast a shape (shape 1) against a compound shape (shape 2).</summary>
	private static void CastShapeVsCompound(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Shape inShape, Vec3 scale, ShapeFilter shapeFilter, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
	{
		JPH.Assert(inShape.GetSubType() == ShapeSubType.MutableCompound);
		MutableCompoundShape shape = JPH.StaticCast<MutableCompoundShape>(inShape);

		sCastShapeVsCompound_Visitor visitor = new(shapeCast, shapeCastSettings, shape, scale, shapeFilter, centerOfMassTransform2, subShapeIDCreator1, subShapeIDCreator2, collector);
		shape.WalkSubShapes<sCastShapeVsCompound_Visitor, Vec4>(ref visitor);
	}

	private struct Bounds
	{
		public Vec4 MinX;
		public Vec4 MinY;
		public Vec4 MinZ;
		public Vec4 MaxX;
		public Vec4 MaxY;
		public Vec4 MaxZ;
	}

	/// <summary>Bounding boxes of all sub shapes in SOA format (in blocks of 4 boxes), MinX 0..3, MinY 0..3, MinZ 0..3, MaxX 0..3, MaxY 0..3, MaxZ 0..3, MinX 4..7, MinY 4..7, ...</summary>
	private List<Bounds> _subShapeBounds = new();
}
