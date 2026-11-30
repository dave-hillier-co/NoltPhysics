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
		if (mCachedResult.IsEmpty())
		{
			Shape shape = new MutableCompoundShape(this, out mCachedResult);
		}
		return mCachedResult;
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
	public MutableCompoundShape() : base(EShapeSubType.MutableCompound) { }

	public MutableCompoundShape(MutableCompoundShapeSettings settings, out Result<Shape> result) : base(EShapeSubType.MutableCompound, settings, out result)
	{
		mSubShapes.EnsureCapacity(settings.mSubShapes.Count);
		foreach (CompoundShapeSettings.SubShapeSettings shape in settings.mSubShapes)
		{
			// Start constructing the runtime sub shape
			SubShape out_shape = new();
			if (!out_shape.FromSettings(shape, out result))
				return;

			mSubShapes.Add(out_shape);
		}

		AdjustCenterOfMass();

		CalculateSubShapeBounds(0, (uint)mSubShapes.Count);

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

		clone.mCenterOfMass = mCenterOfMass;
		clone.mLocalBounds = mLocalBounds;
		clone.mSubShapes = new List<SubShape>(mSubShapes);
		clone.mInnerRadius = mInnerRadius;
		clone.mSubShapeBounds = new List<Bounds>(mSubShapeBounds);

		return clone;
	}

	// See Shape::CastRay
	/// <summary>Hoisted from CastRay: the visitor for the ray hit overload.</summary>
	private ref struct CastRay_Visitor : IMutableCompoundVisitor<Vec4>
	{
		// Members of CastRayVisitor
		public RayInvDirection mInvDirection;
		public ref readonly RayCast mRay;
		public ref RayCastResult mHit;
		public SubShapeIDCreator mSubShapeIDCreator;
		public uint mSubShapeBits;
		public bool mReturnValue = false;

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CastRay_Visitor(in RayCast ray, MutableCompoundShape shape, in SubShapeIDCreator subShapeIDCreator, ref RayCastResult hit)
		{
			mRay = ref ray;
			mHit = ref hit;
			mSubShapeIDCreator = subShapeIDCreator;
			mSubShapeBits = shape.GetSubShapeIDBits();

			// Determine ray properties of cast
			mInvDirection.Set(ray.mDirection);
		}

		/// <summary>Returns true when collision detection should abort because it's not possible to find a better hit</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => mHit.mFraction <= 0.0f;

		/// <summary>Test ray against 4 bounding boxes and returns the distance where the ray enters the bounding box</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Vec4 TestBounds(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ) => RayAABox4(mRay.mOrigin, mInvDirection, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

		/// <summary>Test the ray against a single subshape</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitShape(in SubShape subShape, uint32 subShapeIndex)
		{
			// Create ID for sub shape
			SubShapeIDCreator shape2_sub_shape_id = mSubShapeIDCreator.PushID(subShapeIndex, mSubShapeBits);

			// Transform the ray
			Mat44 transform = Mat44.sInverseRotationTranslation(subShape.GetRotation(), subShape.GetPositionCOM());
			RayCast ray = mRay.Transformed(transform);
			if (subShape.mShape.CastRay(ray, shape2_sub_shape_id, ref mHit))
				mReturnValue = true;
		}

		public static implicit operator CompoundShape.CastRayVisitor(in CastRay_Visitor value)
		{
			CompoundShape.CastRayVisitor result = new();
			result.mInvDirection = value.mInvDirection;
			result.mRay = value.mRay;
			result.mHit = ref value.mHit;
			result.mSubShapeIDCreator = value.mSubShapeIDCreator;
			result.mSubShapeBits = value.mSubShapeBits;
			result.mReturnValue = value.mReturnValue;
			return result;
		}

		// Members of CastRay_Visitor
		// using Result = Vec4; (type alias inside a type has no C# form; Vec4 is written at each use)

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Vec4 TestBlock(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ) => TestBounds(boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitBlock(Vec4Arg result)
		{
			UVec4 closer = Vec4.sLess(result, Vec4.sReplicate(mHit.mFraction));
			return closer.TestAnyTrue();
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitSubShape(Vec4Arg result, uint indexInBlock) => result[indexInBlock] < mHit.mFraction;
	}

	/// <summary>Hoisted from CastRay: the visitor for the collector overload.</summary>
	private ref struct CastRay_Visitor_2 : IMutableCompoundVisitor<Vec4>
	{
		// Members of CastRayVisitorCollector
		public RayInvDirection mInvDirection;
		public ref readonly RayCast mRay;
		public CastRayCollector mCollector;
		public SubShapeIDCreator mSubShapeIDCreator;
		public uint mSubShapeBits;
		public RayCastSettings mRayCastSettings;
		public ShapeFilter mShapeFilter;

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CastRay_Visitor_2(in RayCast ray, in RayCastSettings rayCastSettings, MutableCompoundShape shape, in SubShapeIDCreator subShapeIDCreator, CastRayCollector collector, ShapeFilter shapeFilter)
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

		/// <summary>Returns true when collision detection should abort because it's not possible to find a better hit</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => mCollector.ShouldEarlyOut();

		/// <summary>Test ray against 4 bounding boxes and returns the distance where the ray enters the bounding box</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Vec4 TestBounds(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ) => RayAABox4(mRay.mOrigin, mInvDirection, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

		/// <summary>Test the ray against a single subshape</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitShape(in SubShape subShape, uint32 subShapeIndex)
		{
			// Create ID for sub shape
			SubShapeIDCreator shape2_sub_shape_id = mSubShapeIDCreator.PushID(subShapeIndex, mSubShapeBits);

			// Transform the ray
			Mat44 transform = Mat44.sInverseRotationTranslation(subShape.GetRotation(), subShape.GetPositionCOM());
			RayCast ray = mRay.Transformed(transform);
			subShape.mShape.CastRay(ray, mRayCastSettings, shape2_sub_shape_id, mCollector, mShapeFilter);
		}

		public static implicit operator CompoundShape.CastRayVisitorCollector(in CastRay_Visitor_2 value)
		{
			return new CompoundShape.CastRayVisitorCollector
			{
				mInvDirection = value.mInvDirection,
				mRay = value.mRay,
				mCollector = value.mCollector,
				mSubShapeIDCreator = value.mSubShapeIDCreator,
				mSubShapeBits = value.mSubShapeBits,
				mRayCastSettings = value.mRayCastSettings,
				mShapeFilter = value.mShapeFilter
			};
		}

		// Members of CastRay_Visitor_2
		// using Result = Vec4; (type alias inside a type has no C# form; Vec4 is written at each use)

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Vec4 TestBlock(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ) => TestBounds(boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitBlock(Vec4Arg result)
		{
			UVec4 closer = Vec4.sLess(result, Vec4.sReplicate(mCollector.GetEarlyOutFraction()));
			return closer.TestAnyTrue();
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitSubShape(Vec4Arg result, uint indexInBlock) => result[indexInBlock] < mCollector.GetEarlyOutFraction();
	}

	/// <summary>Cast a ray against the shape and return the closest hit.</summary>
	public override bool CastRay(in RayCast ray, in SubShapeIDCreator subShapeIDCreator, ref RayCastResult hit)
	{
		CastRay_Visitor visitor = new(ray, this, subShapeIDCreator, ref hit);
		WalkSubShapes<CastRay_Visitor, Vec4>(ref visitor);
		return visitor.mReturnValue;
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
		public Vec3 mPoint;
		public SubShapeIDCreator mSubShapeIDCreator;
		public CollidePointCollector mCollector;
		public uint mSubShapeBits;
		public ShapeFilter mShapeFilter;

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CollidePoint_Visitor(Vec3Arg point, MutableCompoundShape shape, in SubShapeIDCreator subShapeIDCreator, CollidePointCollector collector, ShapeFilter shapeFilter)
		{
			mPoint = point;
			mSubShapeIDCreator = subShapeIDCreator;
			mCollector = collector;
			mSubShapeBits = shape.GetSubShapeIDBits();
			mShapeFilter = shapeFilter;
		}

		/// <summary>Returns true when collision detection should abort because it's not possible to find a better hit</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => mCollector.ShouldEarlyOut();

		/// <summary>Test if point overlaps with 4 boxes, returns true for the ones that do</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBounds(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ) => AABox4VsPoint(mPoint, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

		/// <summary>Test the point against a single subshape</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitShape(in SubShape subShape, uint32 subShapeIndex)
		{
			// Create ID for sub shape
			SubShapeIDCreator shape2_sub_shape_id = mSubShapeIDCreator.PushID(subShapeIndex, mSubShapeBits);

			// Transform the point
			Mat44 transform = Mat44.sInverseRotationTranslation(subShape.GetRotation(), subShape.GetPositionCOM());
			subShape.mShape.CollidePoint(transform * mPoint, shape2_sub_shape_id, mCollector, mShapeFilter);
		}

		public static implicit operator CompoundShape.CollidePointVisitor(in CollidePoint_Visitor value)
		{
			return new CompoundShape.CollidePointVisitor
			{
				mPoint = value.mPoint,
				mSubShapeIDCreator = value.mSubShapeIDCreator,
				mCollector = value.mCollector,
				mSubShapeBits = value.mSubShapeBits,
				mShapeFilter = value.mShapeFilter
			};
		}

		// Members of CollidePoint_Visitor
		// using Result = UVec4; (type alias inside a type has no C# form; UVec4 is written at each use)

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBlock(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ) => TestBounds(boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitBlock(UVec4Arg result) => result.TestAnyTrue();

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitSubShape(UVec4Arg result, uint indexInBlock) => result[indexInBlock] != 0;
	}

	/// <summary>Test if a point is inside the shape and collect the sub shapes that contain it.</summary>
	public override void CollidePoint(Vec3Arg point, in SubShapeIDCreator subShapeIDCreator, CollidePointCollector collector, ShapeFilter shapeFilter = null)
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
		public AABox mBox = new();
		public OrientedBox mLocalBox;
		public Vec3 mPositionCOM;
		public Quat mRotation;
		public Vec3 mScale;
		public SubShapeIDCreator mSubShapeIDCreator;
		public TransformedShapeCollector mCollector;
		public uint mSubShapeBits;
		public ShapeFilter mShapeFilter;

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CollectTransformedShapes_Visitor(in AABox box, MutableCompoundShape shape, Vec3Arg positionCOM, QuatArg rotation, Vec3Arg scale, in SubShapeIDCreator subShapeIDCreator, TransformedShapeCollector collector, ShapeFilter shapeFilter)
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

		/// <summary>Returns true when collision detection should abort because it's not possible to find a better hit</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => mCollector.ShouldEarlyOut();

		/// <summary>Tests 4 bounding boxes against the query box, returns true for the ones that collide</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBounds(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ)
		{
			// Scale the bounding boxes of this node
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mScale, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Test which nodes collide
			return AABox4VsBox(mLocalBox, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);
		}

		/// <summary>Collect the transformed sub shapes for a single subshape</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitShape(in SubShape subShape, uint32 subShapeIndex)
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

		public static implicit operator CompoundShape.CollectTransformedShapesVisitor(in CollectTransformedShapes_Visitor value)
		{
			return new CompoundShape.CollectTransformedShapesVisitor
			{
				mBox = value.mBox,
				mLocalBox = value.mLocalBox,
				mPositionCOM = value.mPositionCOM,
				mRotation = value.mRotation,
				mScale = value.mScale,
				mSubShapeIDCreator = value.mSubShapeIDCreator,
				mCollector = value.mCollector,
				mSubShapeBits = value.mSubShapeBits,
				mShapeFilter = value.mShapeFilter
			};
		}

		// Members of CollectTransformedShapes_Visitor
		// using Result = UVec4; (type alias inside a type has no C# form; UVec4 is written at each use)

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBlock(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ) => TestBounds(boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitBlock(UVec4Arg result) => result.TestAnyTrue();

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitSubShape(UVec4Arg result, uint indexInBlock) => result[indexInBlock] != 0;
	}

	/// <summary>Collect the transformed sub shapes that collide with the box.</summary>
	public override void CollectTransformedShapes(in AABox box, Vec3Arg positionCOM, QuatArg rotation, Vec3Arg scale, in SubShapeIDCreator subShapeIDCreator, TransformedShapeCollector collector, ShapeFilter shapeFilter)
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
		uint bounds_size = (((uint)mSubShapes.Count + 3) >> 2) * (uint)Unsafe.SizeOf<Bounds>();
		stream.WriteBytes(MemoryMarshal.AsBytes(CollectionsMarshal.AsSpan(mSubShapeBounds)).Slice(0, (int)bounds_size));
	}

	/// <summary>See Shape::GetStats</summary>
	public override Stats GetStats() => new Stats((nuint)(Unsafe.SizeOf<MutableCompoundShape>() + mSubShapes.Count * Unsafe.SizeOf<SubShape>() + mSubShapeBounds.Count * Unsafe.SizeOf<Bounds>()), 0);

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
	public uint AddShape(Vec3Arg position, QuatArg rotation, Shape shape, uint32 userData = 0, uint index = UINT_MAX)
	{
		SubShape sub_shape = new();
		sub_shape.mShape = shape;
		sub_shape.mUserData = userData;
		sub_shape.SetTransform(position, rotation, mCenterOfMass);

		if (index >= mSubShapes.Count)
		{
			uint shape_idx = (uint)mSubShapes.Count;
			mSubShapes.Add(sub_shape);
			CalculateSubShapeBounds(shape_idx, 1);
			return shape_idx;
		}
		else
		{
			mSubShapes.Insert((int)index, sub_shape);
			CalculateSubShapeBounds(index, (uint)mSubShapes.Count - index);
			return index;
		}
	}

	/// <summary>Remove a shape by index.</summary>
	public void RemoveShape(uint index)
	{
		mSubShapes.RemoveAt((int)index);

		// We always need to recalculate the bounds of the sub shapes as we test blocks
		// of 4 sub shapes at a time and removed shapes get their bounds updated
		// to repeat the bounds of the previous sub shape
		uint num_bounds = (uint)mSubShapes.Count - index;
		CalculateSubShapeBounds(index, num_bounds);
	}

	/// <summary>Modify the position / orientation of a shape.</summary>
	public void ModifyShape(uint index, Vec3Arg position, QuatArg rotation)
	{
		ref SubShape sub_shape = ref CollectionsMarshal.AsSpan(mSubShapes)[(int)index];
		sub_shape.SetTransform(position, rotation, mCenterOfMass);

		CalculateSubShapeBounds(index, 1);
	}

	/// <summary>Modify the position / orientation and shape at the same time.</summary>
	public void ModifyShape(uint index, Vec3Arg position, QuatArg rotation, Shape shape)
	{
		ref SubShape sub_shape = ref CollectionsMarshal.AsSpan(mSubShapes)[(int)index];
		sub_shape.mShape = shape;
		sub_shape.SetTransform(position, rotation, mCenterOfMass);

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
		JPH.Assert(startIndex + number <= mSubShapes.Count);

		Span<SubShape> dests = CollectionsMarshal.AsSpan(mSubShapes);
		int pos = 0;
		int rot = 0;
		for (int dest = (int)startIndex, dest_end = (int)(startIndex + number); dest < dest_end; ++dest)
		{
			// Update transform
			dests[dest].SetTransform(MemoryMarshal.Read<Vec3>(positions.Slice(pos)), MemoryMarshal.Read<Quat>(rotations.Slice(rot)), mCenterOfMass);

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
		JPH.Assert(startIndex + number <= mSubShapes.Count);

		Span<SubShape> dests = CollectionsMarshal.AsSpan(mSubShapes);
		int pos = 0;
		int rot = 0;
		int shapes = 0;
		for (int dest = (int)startIndex, dest_end = (int)(startIndex + number); dest < dest_end; ++dest)
		{
			// Update shape and transform
			dests[dest].mShape = inShapes[shapes];
			dests[dest].SetTransform(MemoryMarshal.Read<Vec3>(positions.Slice(pos)), MemoryMarshal.Read<Quat>(rotations.Slice(rot)), mCenterOfMass);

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
		Vec3 center_of_mass = Vec3.sZero();
		foreach (CompoundShape.SubShape sub_shape in mSubShapes)
		{
			MassProperties child = sub_shape.mShape.GetMassProperties();
			mass += child.mMass;
			center_of_mass += sub_shape.GetPositionCOM() * child.mMass;
		}
		if (mass > 0.0f)
			center_of_mass /= mass;

		// Now adjust all shapes to recenter around center of mass
		foreach (ref CompoundShape.SubShape sub_shape in CollectionsMarshal.AsSpan(mSubShapes))
			sub_shape.SetPositionCOM(sub_shape.GetPositionCOM() - center_of_mass);

		// Update bounding boxes
		foreach (ref Bounds bounds in CollectionsMarshal.AsSpan(mSubShapeBounds))
		{
			Vec4 xxxx = center_of_mass.SplatX();
			Vec4 yyyy = center_of_mass.SplatY();
			Vec4 zzzz = center_of_mass.SplatZ();
			bounds.mMinX -= xxxx;
			bounds.mMinY -= yyyy;
			bounds.mMinZ -= zzzz;
			bounds.mMaxX -= xxxx;
			bounds.mMaxY -= yyyy;
			bounds.mMaxZ -= zzzz;
		}
		mLocalBounds.Translate(-center_of_mass);

		// And adjust the center of mass for this shape in the opposite direction
		mCenterOfMass += center_of_mass;
	}

	// Register shape functions with the registry
	/// <summary>Register shape functions with the registry</summary>
	public static unsafe void sRegister()
	{
		ref ShapeFunctions f = ref ShapeFunctions.sGet(EShapeSubType.MutableCompound);
		f.mConstruct = () => new MutableCompoundShape();
		f.mColor = Color.sDarkOrange;

		foreach (EShapeSubType s in sAllSubShapeTypes)
		{
			CollisionDispatch.sRegisterCollideShape(EShapeSubType.MutableCompound, s, &sCollideCompoundVsShape);
			CollisionDispatch.sRegisterCollideShape(s, EShapeSubType.MutableCompound, &sCollideShapeVsCompound);
			CollisionDispatch.sRegisterCastShape(s, EShapeSubType.MutableCompound, &sCastShapeVsCompound);
		}
	}

	/// <summary>See: Shape::RestoreBinaryState</summary>
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		// Ensure that we have allocated the required space for mSubShapeBounds
		EnsureSubShapeBoundsCapacity();

		// Read bounds
		uint bounds_size = (((uint)mSubShapes.Count + 3) >> 2) * (uint)Unsafe.SizeOf<Bounds>();
		stream.ReadBytes(MemoryMarshal.AsBytes(CollectionsMarshal.AsSpan(mSubShapeBounds)).Slice(0, (int)bounds_size));
	}

	// Visitor for GetIntersectingSubShapes
	/// <summary>Visitor for GetIntersectingSubShapes; the base struct's members are repeated here because a C# struct has no base.</summary>
	private ref struct GetIntersectingSubShapesVisitorMC<BoxType> : IMutableCompoundVisitor<UVec4>
	{
		// Members of GetIntersectingSubShapesVisitor
		private readonly BoxType mBox;
		private Span<uint> mSubShapeIndices;
		private readonly int mMaxSubShapeIndices;
		private int mNumResults = 0;

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public GetIntersectingSubShapesVisitorMC(in BoxType box, Span<uint> subShapeIndices)
		{
			mBox = box;
			mSubShapeIndices = subShapeIndices;
			mMaxSubShapeIndices = subShapeIndices.Length;
		}

		// The implicit operator to the base CompoundShape.GetIntersectingSubShapesVisitor<BoxType> is omitted: nothing in the port converts this visitor to its base (it is only passed to WalkSubShapes as its own type)

		/// <summary>Returns true when collision detection should abort because the buffer is full</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => mNumResults >= mMaxSubShapeIndices;

		/// <summary>Tests the box vs 4 bounding boxes, returns true for the ones that intersect</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBounds(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ)
		{
			// Test which bounding boxes collide
			if (typeof(BoxType) == typeof(AABox))
				return AABox4VsBox(Unsafe.As<BoxType, AABox>(ref Unsafe.AsRef(in mBox)), boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);
			return AABox4VsBox(Unsafe.As<BoxType, OrientedBox>(ref Unsafe.AsRef(in mBox)), boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);
		}

		/// <summary>Records a hit</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitShape(in SubShape subShape, uint32 subShapeIndex)
		{
			JPH.Assert(mNumResults < mMaxSubShapeIndices);
			mSubShapeIndices[mNumResults] = subShapeIndex;
			mNumResults++;
		}

		/// <summary>Get the number of indices that were found</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int GetNumResults() => mNumResults;

		// Members of GetIntersectingSubShapesVisitorMC
		// using Result = UVec4; (type alias inside a type has no C# form; UVec4 is written at each use)

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBlock(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ) => TestBounds(boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitBlock(UVec4Arg result) => result.TestAnyTrue();

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitSubShape(UVec4Arg result, uint indexInBlock) => result[indexInBlock] != 0;
	}

	/// <summary>Get the number of blocks of 4 bounding boxes</summary>
	private uint GetNumBlocks() => (((uint)mSubShapes.Count) + 3) >> 2;

	/// <summary>Ensure that the mSubShapeBounds has enough space to store bounding boxes equivalent to the number of shapes in mSubShapes</summary>
	private void EnsureSubShapeBoundsCapacity()
	{
		// Check if we have enough space
		uint new_capacity = ((uint)mSubShapes.Count + 3) >> 2;
		if (mSubShapeBounds.Count < new_capacity)
			mSubShapeBounds.Resize((int)new_capacity);
	}

	/// <summary>Update mSubShapeBounds</summary>
	/// <param name="startIdx">First sub shape to update</param>
	/// <param name="number">Number of shapes to update</param>
	private void CalculateSubShapeBounds(uint startIdx, uint number)
	{
		// Ensure that we have allocated the required space for mSubShapeBounds
		EnsureSubShapeBoundsCapacity();

		// Loop over blocks of 4 sub shapes
		for (uint sub_shape_idx_start = startIdx & ~(uint)3, sub_shape_idx_end = startIdx + number; sub_shape_idx_start < sub_shape_idx_end; sub_shape_idx_start += 4)
		{
			Mat44 bounds_min = new();
			Mat44 bounds_max = new();

			AABox sub_shape_bounds = new();
			for (uint col = 0; col < 4; ++col)
			{
				uint sub_shape_idx = sub_shape_idx_start + col;
				if (sub_shape_idx < mSubShapes.Count) // else reuse sub_shape_bounds from previous iteration
				{
					ref readonly SubShape sub_shape = ref CollectionsMarshal.AsSpan(mSubShapes)[(int)sub_shape_idx];

					// Transform the shape's bounds into our local space
					Mat44 transform = Mat44.sRotationTranslation(sub_shape.GetRotation(), sub_shape.GetPositionCOM());

					// Get the bounding box
					sub_shape_bounds = sub_shape.mShape.GetWorldSpaceBounds(transform, Vec3.sOne());
				}

				// Put the bounds as columns in a matrix
				bounds_min.SetColumn3(col, sub_shape_bounds.mMin);
				bounds_max.SetColumn3(col, sub_shape_bounds.mMax);
			}

			// Transpose to go to structure of arrays format
			Mat44 bounds_min_t = bounds_min.Transposed();
			Mat44 bounds_max_t = bounds_max.Transposed();

			// Store in our bounds array
			ref Bounds bounds = ref CollectionsMarshal.AsSpan(mSubShapeBounds)[(int)(sub_shape_idx_start >> 2)];
			bounds.mMinX = bounds_min_t.GetColumn4(0);
			bounds.mMinY = bounds_min_t.GetColumn4(1);
			bounds.mMinZ = bounds_min_t.GetColumn4(2);
			bounds.mMaxX = bounds_max_t.GetColumn4(0);
			bounds.mMaxY = bounds_max_t.GetColumn4(1);
			bounds.mMaxZ = bounds_max_t.GetColumn4(2);
		}

		CalculateLocalBounds();
	}

	/// <summary>Calculate mLocalBounds from mSubShapeBounds</summary>
	private void CalculateLocalBounds()
	{
		uint num_blocks = GetNumBlocks();
		if (num_blocks > 0)
		{
			Span<Bounds> bounds_span = CollectionsMarshal.AsSpan(mSubShapeBounds);

			// Initialize min/max for first block
			ref readonly Bounds bounds = ref bounds_span[0];
			Vec4 min_x = bounds.mMinX;
			Vec4 min_y = bounds.mMinY;
			Vec4 min_z = bounds.mMinZ;
			Vec4 max_x = bounds.mMaxX;
			Vec4 max_y = bounds.mMaxY;
			Vec4 max_z = bounds.mMaxZ;

			// Accumulate other blocks
			for (uint block = 1; block < num_blocks; ++block)
			{
				bounds = ref bounds_span[(int)block];
				min_x = Vec4.sMin(min_x, bounds.mMinX);
				min_y = Vec4.sMin(min_y, bounds.mMinY);
				min_z = Vec4.sMin(min_z, bounds.mMinZ);
				max_x = Vec4.sMax(max_x, bounds.mMaxX);
				max_y = Vec4.sMax(max_y, bounds.mMaxY);
				max_z = Vec4.sMax(max_z, bounds.mMaxZ);
			}

			// Calculate resulting bounding box
			mLocalBounds.mMin.SetX(min_x.ReduceMin());
			mLocalBounds.mMin.SetY(min_y.ReduceMin());
			mLocalBounds.mMin.SetZ(min_z.ReduceMin());
			mLocalBounds.mMax.SetX(max_x.ReduceMax());
			mLocalBounds.mMax.SetY(max_y.ReduceMax());
			mLocalBounds.mMax.SetZ(max_z.ReduceMax());
		}
		else
		{
			// There are no subshapes, make the bounding box empty
			mLocalBounds.mMin = mLocalBounds.mMax = Vec3.sZero();
		}

		// Cache the inner radius as it can take a while to recursively iterate over all sub shapes
		CalculateInnerRadius();
	}

	/// <summary>Walk the sub shapes and call Visitor::VisitShape for each sub shape encountered</summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private void WalkSubShapes<Visitor, TResult>(ref Visitor visitor) where Visitor : IMutableCompoundVisitor<TResult>, allows ref struct
	{
		// Loop over all blocks of 4 bounding boxes
		for (uint block = 0, num_blocks = GetNumBlocks(); block < num_blocks; ++block)
		{
			// Test the bounding boxes
			ref readonly Bounds bounds = ref CollectionsMarshal.AsSpan(mSubShapeBounds)[(int)block];
			TResult result = visitor.TestBlock(bounds.mMinX, bounds.mMinY, bounds.mMinZ, bounds.mMaxX, bounds.mMaxY, bounds.mMaxZ);

			// Check if any of the bounding boxes collided
			if (visitor.ShouldVisitBlock(result))
			{
				// Go through the individual boxes
				uint sub_shape_start_idx = block << 2;
				for (uint col = 0, max_col = ((uint)mSubShapes.Count - sub_shape_start_idx < 4 ? (uint)mSubShapes.Count - sub_shape_start_idx : 4); col < max_col; ++col) // Don't read beyond the end of the subshapes array
					if (visitor.ShouldVisitSubShape(result, col)) // Because the early out fraction can change, we need to retest every shape
					{
						// Test sub shape
						uint sub_shape_idx = sub_shape_start_idx + col;
						ref readonly SubShape sub_shape = ref CollectionsMarshal.AsSpan(mSubShapes)[(int)sub_shape_idx];
						visitor.VisitShape(sub_shape, sub_shape_idx);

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
		public ref readonly CollideShapeSettings mCollideShapeSettings;
		public CollideShapeCollector mCollector;
		public Shape mShape2;
		public Vec3 mScale1;
		public Vec3 mScale2;
		public Mat44 mTransform1;
		public Mat44 mTransform2;
		public AABox mBoundsOf2InSpaceOf1 = new();
		public SubShapeIDCreator mSubShapeIDCreator1;
		public SubShapeIDCreator mSubShapeIDCreator2;
		public uint mSubShapeBits;
		public ShapeFilter mShapeFilter;

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public sCollideCompoundVsShape_Visitor(MutableCompoundShape shape1, Shape shape2, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
		{
			mCollideShapeSettings = ref collideShapeSettings;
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

		/// <summary>Returns true when collision detection should abort because it's not possible to find a better hit</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => mCollector.ShouldEarlyOut();

		/// <summary>Tests the bounds of shape 2 vs 4 bounding boxes, returns true for the ones that intersect</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBounds(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ)
		{
			// Scale the bounding boxes
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mScale1, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Test which boxes collide
			return AABox4VsBox(mBoundsOf2InSpaceOf1, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);
		}

		/// <summary>Test the shape against a single subshape</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitShape(in SubShape subShape, uint32 subShapeIndex)
		{
			// Get world transform of 1
			Mat44 transform1 = mTransform1 * subShape.GetLocalTransformNoScale(mScale1);

			// Create ID for sub shape
			SubShapeIDCreator shape1_sub_shape_id = mSubShapeIDCreator1.PushID(subShapeIndex, mSubShapeBits);

			CollisionDispatch.sCollideShapeVsShape(subShape.mShape, mShape2, subShape.TransformScale(mScale1), mScale2, transform1, mTransform2, shape1_sub_shape_id, mSubShapeIDCreator2, mCollideShapeSettings, mCollector, mShapeFilter);
		}

		public static implicit operator CompoundShape.CollideCompoundVsShapeVisitor(in sCollideCompoundVsShape_Visitor value)
		{
			return new CompoundShape.CollideCompoundVsShapeVisitor
			{
				mCollideShapeSettings = value.mCollideShapeSettings,
				mCollector = value.mCollector,
				mShape2 = value.mShape2,
				mScale1 = value.mScale1,
				mScale2 = value.mScale2,
				mTransform1 = value.mTransform1,
				mTransform2 = value.mTransform2,
				mBoundsOf2InSpaceOf1 = value.mBoundsOf2InSpaceOf1,
				mSubShapeIDCreator1 = value.mSubShapeIDCreator1,
				mSubShapeIDCreator2 = value.mSubShapeIDCreator2,
				mSubShapeBits = value.mSubShapeBits,
				mShapeFilter = value.mShapeFilter
			};
		}

		// Members of sCollideCompoundVsShape_Visitor
		// using Result = UVec4; (type alias inside a type has no C# form; UVec4 is written at each use)

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBlock(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ) => TestBounds(boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitBlock(UVec4Arg result) => result.TestAnyTrue();

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitSubShape(UVec4Arg result, uint indexInBlock) => result[indexInBlock] != 0;
	}

	/// <summary>Hoisted from sCollideShapeVsCompound: the visitor for a shape against a compound shape.</summary>
	private ref struct sCollideShapeVsCompound_Visitor : IMutableCompoundVisitor<UVec4>
	{
		// Members of CollideShapeVsCompoundVisitor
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

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void Init(Shape shape1, MutableCompoundShape shape2, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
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

		/// <summary>Returns true when collision detection should abort because it's not possible to find a better hit</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => mCollector.ShouldEarlyOut();

		/// <summary>Tests the bounds of shape 1 vs 4 bounding boxes, returns true for the ones that intersect</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBounds(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ)
		{
			// Scale the bounding boxes
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mScale2, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Test which bounding boxes collide
			return AABox4VsBox(mBoundsOf1InSpaceOf2, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);
		}

		/// <summary>Test the shape against a single subshape</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitShape(in SubShape subShape, uint32 subShapeIndex)
		{
			// Create ID for sub shape
			SubShapeIDCreator shape2_sub_shape_id = mSubShapeIDCreator2.PushID(subShapeIndex, mSubShapeBits);

			// Get world transform of 2
			Mat44 transform2 = mTransform2 * subShape.GetLocalTransformNoScale(mScale2);

			CollisionDispatch.sCollideShapeVsShape(mShape1, subShape.mShape, mScale1, subShape.TransformScale(mScale2), mTransform1, transform2, mSubShapeIDCreator1, shape2_sub_shape_id, mCollideShapeSettings, mCollector, mShapeFilter);
		}

		public static implicit operator CompoundShape.CollideShapeVsCompoundVisitor(in sCollideShapeVsCompound_Visitor value)
		{
			return new CompoundShape.CollideShapeVsCompoundVisitor
			{
				mCollideShapeSettings = value.mCollideShapeSettings,
				mCollector = value.mCollector,
				mShape1 = value.mShape1,
				mScale1 = value.mScale1,
				mScale2 = value.mScale2,
				mTransform1 = value.mTransform1,
				mTransform2 = value.mTransform2,
				mBoundsOf1InSpaceOf2 = value.mBoundsOf1InSpaceOf2,
				mSubShapeIDCreator1 = value.mSubShapeIDCreator1,
				mSubShapeIDCreator2 = value.mSubShapeIDCreator2,
				mSubShapeBits = value.mSubShapeBits,
				mShapeFilter = value.mShapeFilter
			};
		}

		// Members of sCollideShapeVsCompound_Visitor
		// using Result = UVec4; (type alias inside a type has no C# form; UVec4 is written at each use)

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBlock(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ) => TestBounds(boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitBlock(UVec4Arg result) => result.TestAnyTrue();

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitSubShape(UVec4Arg result, uint indexInBlock) => result[indexInBlock] != 0;
	}

	/// <summary>Hoisted from sCastShapeVsCompound: the visitor for a shape cast against a compound shape.</summary>
	private ref struct sCastShapeVsCompound_Visitor : IMutableCompoundVisitor<Vec4>
	{
		// Members of CastShapeVisitor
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

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public sCastShapeVsCompound_Visitor(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, MutableCompoundShape shape, Vec3Arg scale, ShapeFilter shapeFilter, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
		{
			mBoxCenter = shapeCast.mShapeWorldBounds.GetCenter();
			mBoxExtent = shapeCast.mShapeWorldBounds.GetExtent() + Vec3.sReplicate(shapeCastSettings.mExtraConvexRadius);
			mScale = scale;
			mShapeCast = ref shapeCast;
			mShapeCastSettings = ref shapeCastSettings;
			mShapeFilter = shapeFilter;
			mCollector = collector;
			mCenterOfMassTransform2 = centerOfMassTransform2;
			mSubShapeIDCreator1 = subShapeIDCreator1;
			mSubShapeIDCreator2 = subShapeIDCreator2;
			mSubShapeBits = shape.GetSubShapeIDBits();

			// Determine ray properties of cast
			mInvDirection.Set(shapeCast.mDirection);
		}

		/// <summary>Returns true when collision detection should abort because it's not possible to find a better hit</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => mCollector.ShouldEarlyOut();

		/// <summary>Tests the shape cast against 4 bounding boxes, returns the distance along the shape cast where the shape first enters the bounding box</summary>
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

		/// <summary>Test the cast shape against a single subshape</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitShape(in SubShape subShape, uint32 subShapeIndex)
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

		public static implicit operator CompoundShape.CastShapeVisitor(in sCastShapeVsCompound_Visitor value)
		{
			return new CompoundShape.CastShapeVisitor
			{
				mInvDirection = value.mInvDirection,
				mBoxCenter = value.mBoxCenter,
				mBoxExtent = value.mBoxExtent,
				mScale = value.mScale,
				mShapeCast = value.mShapeCast,
				mShapeCastSettings = value.mShapeCastSettings,
				mShapeFilter = value.mShapeFilter,
				mCollector = value.mCollector,
				mCenterOfMassTransform2 = value.mCenterOfMassTransform2,
				mSubShapeIDCreator1 = value.mSubShapeIDCreator1,
				mSubShapeIDCreator2 = value.mSubShapeIDCreator2,
				mSubShapeBits = value.mSubShapeBits
			};
		}

		// Members of sCastShapeVsCompound_Visitor
		// using Result = Vec4; (type alias inside a type has no C# form; Vec4 is written at each use)

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Vec4 TestBlock(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ) => TestBounds(boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitBlock(Vec4Arg result)
		{
			UVec4 closer = Vec4.sLess(result, Vec4.sReplicate(mCollector.GetPositiveEarlyOutFraction()));
			return closer.TestAnyTrue();
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitSubShape(Vec4Arg result, uint indexInBlock) => result[indexInBlock] < mCollector.GetPositiveEarlyOutFraction();
	}

	/// <summary>Collide a compound shape (shape 1) with another shape (shape 2).</summary>
	private static void sCollideCompoundVsShape(Shape inShape1, Shape shape2, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
	{
		JPH.Assert(inShape1.GetSubType() == EShapeSubType.MutableCompound);
		MutableCompoundShape shape1 = JPH.sStaticCast<MutableCompoundShape>(inShape1);

		sCollideCompoundVsShape_Visitor visitor = new(shape1, shape2, scale1, scale2, centerOfMassTransform1, centerOfMassTransform2, subShapeIDCreator1, subShapeIDCreator2, collideShapeSettings, collector, shapeFilter);
		shape1.WalkSubShapes<sCollideCompoundVsShape_Visitor, UVec4>(ref visitor);
	}

	/// <summary>Collide a shape (shape 1) with a compound shape (shape 2).</summary>
	private static void sCollideShapeVsCompound(Shape shape1, Shape inShape2, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
	{
		JPH.Assert(inShape2.GetSubType() == EShapeSubType.MutableCompound);
		MutableCompoundShape shape2 = JPH.sStaticCast<MutableCompoundShape>(inShape2);

		// Port: constructed in place with Init, a constructor call leaves a copy of the visitor in the caller
		scoped sCollideShapeVsCompound_Visitor visitor = default;
		visitor.mCollideShapeSettings = ref collideShapeSettings;
		visitor.mTransform1 = ref centerOfMassTransform1;
		visitor.mTransform2 = ref centerOfMassTransform2;
		visitor.Init(shape1, shape2, scale1, scale2, centerOfMassTransform1, centerOfMassTransform2, subShapeIDCreator1, subShapeIDCreator2, collideShapeSettings, collector, shapeFilter);
		shape2.WalkSubShapes<sCollideShapeVsCompound_Visitor, UVec4>(ref visitor);
	}

	/// <summary>Cast a shape (shape 1) against a compound shape (shape 2).</summary>
	private static void sCastShapeVsCompound(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Shape inShape, Vec3Arg scale, ShapeFilter shapeFilter, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
	{
		JPH.Assert(inShape.GetSubType() == EShapeSubType.MutableCompound);
		MutableCompoundShape shape = JPH.sStaticCast<MutableCompoundShape>(inShape);

		sCastShapeVsCompound_Visitor visitor = new(shapeCast, shapeCastSettings, shape, scale, shapeFilter, centerOfMassTransform2, subShapeIDCreator1, subShapeIDCreator2, collector);
		shape.WalkSubShapes<sCastShapeVsCompound_Visitor, Vec4>(ref visitor);
	}

	private struct Bounds
	{
		public Vec4 mMinX;
		public Vec4 mMinY;
		public Vec4 mMinZ;
		public Vec4 mMaxX;
		public Vec4 mMaxY;
		public Vec4 mMaxZ;
	}

	/// <summary>Bounding boxes of all sub shapes in SOA format (in blocks of 4 boxes), MinX 0..3, MinY 0..3, MinZ 0..3, MaxX 0..3, MaxY 0..3, MaxZ 0..3, MinX 4..7, MinY 4..7, ...</summary>
	private List<Bounds> mSubShapeBounds = new();
}
