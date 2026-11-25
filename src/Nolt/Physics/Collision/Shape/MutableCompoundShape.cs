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

	public MutableCompoundShape(MutableCompoundShapeSettings inSettings, out Result<Shape> outResult) : base(EShapeSubType.MutableCompound, inSettings, out outResult)
	{
		mSubShapes.EnsureCapacity(inSettings.mSubShapes.Count);
		foreach (CompoundShapeSettings.SubShapeSettings shape in inSettings.mSubShapes)
		{
			// Start constructing the runtime sub shape
			SubShape out_shape = new SubShape();
			if (!out_shape.FromSettings(shape, out outResult))
				return;

			mSubShapes.Add(out_shape);
		}

		AdjustCenterOfMass();

		CalculateSubShapeBounds(0, (uint)mSubShapes.Count);

		// Check if we're not exceeding the amount of sub shape id bits
		if (GetSubShapeIDBitsRecursive() > SubShapeID.MaxBits)
		{
			outResult.SetError("Compound hierarchy is too deep and exceeds the amount of available sub shape ID bits");
			return;
		}

		outResult.Set(this);
	}

	/// <summary>Clone this shape. Can be used to avoid race conditions. See the documentation of this class for more information.</summary>
	public MutableCompoundShape Clone()
	{
		MutableCompoundShape clone = new MutableCompoundShape();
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
		public CastRay_Visitor(in RayCast inRay, MutableCompoundShape inShape, in SubShapeIDCreator inSubShapeIDCreator, ref RayCastResult ioHit)
		{
			mRay = ref inRay;
			mHit = ref ioHit;
			mSubShapeIDCreator = inSubShapeIDCreator;
			mSubShapeBits = inShape.GetSubShapeIDBits();

			// Determine ray properties of cast
			mInvDirection.Set(inRay.mDirection);
		}

		/// <summary>Returns true when collision detection should abort because it's not possible to find a better hit</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mHit.mFraction <= 0.0f;
		}

		/// <summary>Test ray against 4 bounding boxes and returns the distance where the ray enters the bounding box</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Vec4 TestBounds(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ)
		{
			return RayAABox4(mRay.mOrigin, mInvDirection, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ);
		}

		/// <summary>Test the ray against a single subshape</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitShape(in SubShape inSubShape, uint32 inSubShapeIndex)
		{
			// Create ID for sub shape
			SubShapeIDCreator shape2_sub_shape_id = mSubShapeIDCreator.PushID(inSubShapeIndex, mSubShapeBits);

			// Transform the ray
			Mat44 transform = Mat44.sInverseRotationTranslation(inSubShape.GetRotation(), inSubShape.GetPositionCOM());
			RayCast ray = mRay.Transformed(transform);
			if (inSubShape.mShape.CastRay(ray, shape2_sub_shape_id, ref mHit))
				mReturnValue = true;
		}

		public static implicit operator CompoundShape.CastRayVisitor(in CastRay_Visitor inValue)
		{
			CompoundShape.CastRayVisitor result = new CompoundShape.CastRayVisitor();
			result.mInvDirection = inValue.mInvDirection;
			result.mRay = inValue.mRay;
			result.mHit = ref inValue.mHit;
			result.mSubShapeIDCreator = inValue.mSubShapeIDCreator;
			result.mSubShapeBits = inValue.mSubShapeBits;
			result.mReturnValue = inValue.mReturnValue;
			return result;
		}

		// Members of CastRay_Visitor
		// using Result = Vec4; (type alias inside a type has no C# form; Vec4 is written at each use)

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Vec4 TestBlock(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ)
		{
			return TestBounds(inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitBlock(Vec4Arg inResult)
		{
			UVec4 closer = Vec4.sLess(inResult, Vec4.sReplicate(mHit.mFraction));
			return closer.TestAnyTrue();
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitSubShape(Vec4Arg inResult, uint inIndexInBlock)
		{
			return inResult[inIndexInBlock] < mHit.mFraction;
		}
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
		public CastRay_Visitor_2(in RayCast inRay, in RayCastSettings inRayCastSettings, MutableCompoundShape inShape, in SubShapeIDCreator inSubShapeIDCreator, CastRayCollector ioCollector, ShapeFilter inShapeFilter)
		{
			mRay = ref inRay;
			mCollector = ioCollector;
			mSubShapeIDCreator = inSubShapeIDCreator;
			mSubShapeBits = inShape.GetSubShapeIDBits();
			mRayCastSettings = inRayCastSettings;
			mShapeFilter = inShapeFilter;

			// Determine ray properties of cast
			mInvDirection.Set(inRay.mDirection);
		}

		/// <summary>Returns true when collision detection should abort because it's not possible to find a better hit</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mCollector.ShouldEarlyOut();
		}

		/// <summary>Test ray against 4 bounding boxes and returns the distance where the ray enters the bounding box</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Vec4 TestBounds(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ)
		{
			return RayAABox4(mRay.mOrigin, mInvDirection, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ);
		}

		/// <summary>Test the ray against a single subshape</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitShape(in SubShape inSubShape, uint32 inSubShapeIndex)
		{
			// Create ID for sub shape
			SubShapeIDCreator shape2_sub_shape_id = mSubShapeIDCreator.PushID(inSubShapeIndex, mSubShapeBits);

			// Transform the ray
			Mat44 transform = Mat44.sInverseRotationTranslation(inSubShape.GetRotation(), inSubShape.GetPositionCOM());
			RayCast ray = mRay.Transformed(transform);
			inSubShape.mShape.CastRay(ray, mRayCastSettings, shape2_sub_shape_id, mCollector, mShapeFilter);
		}

		public static implicit operator CompoundShape.CastRayVisitorCollector(in CastRay_Visitor_2 inValue)
		{
			return new CompoundShape.CastRayVisitorCollector
			{
				mInvDirection = inValue.mInvDirection,
				mRay = inValue.mRay,
				mCollector = inValue.mCollector,
				mSubShapeIDCreator = inValue.mSubShapeIDCreator,
				mSubShapeBits = inValue.mSubShapeBits,
				mRayCastSettings = inValue.mRayCastSettings,
				mShapeFilter = inValue.mShapeFilter
			};
		}

		// Members of CastRay_Visitor_2
		// using Result = Vec4; (type alias inside a type has no C# form; Vec4 is written at each use)

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Vec4 TestBlock(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ)
		{
			return TestBounds(inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitBlock(Vec4Arg inResult)
		{
			UVec4 closer = Vec4.sLess(inResult, Vec4.sReplicate(mCollector.GetEarlyOutFraction()));
			return closer.TestAnyTrue();
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitSubShape(Vec4Arg inResult, uint inIndexInBlock)
		{
			return inResult[inIndexInBlock] < mCollector.GetEarlyOutFraction();
		}
	}

	/// <summary>Cast a ray against the shape and return the closest hit.</summary>
	public override bool CastRay(in RayCast inRay, in SubShapeIDCreator inSubShapeIDCreator, ref RayCastResult ioHit)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("CastRay");
#endif

		CastRay_Visitor visitor = new CastRay_Visitor(inRay, this, inSubShapeIDCreator, ref ioHit);
		WalkSubShapes<CastRay_Visitor, Vec4>(ref visitor);
		return visitor.mReturnValue;
	}

	/// <summary>Cast a ray against the shape and collect all hits.</summary>
	public override void CastRay(in RayCast inRay, in RayCastSettings inRayCastSettings, in SubShapeIDCreator inSubShapeIDCreator, CastRayCollector ioCollector, ShapeFilter inShapeFilter)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("CastRay");
#endif

		inShapeFilter ??= new ShapeFilter();

		// Test shape filter
		if (!inShapeFilter.ShouldCollide(this, inSubShapeIDCreator.GetID()))
			return;

		CastRay_Visitor_2 visitor = new CastRay_Visitor_2(inRay, inRayCastSettings, this, inSubShapeIDCreator, ioCollector, inShapeFilter);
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
		public CollidePoint_Visitor(Vec3Arg inPoint, MutableCompoundShape inShape, in SubShapeIDCreator inSubShapeIDCreator, CollidePointCollector ioCollector, ShapeFilter inShapeFilter)
		{
			mPoint = inPoint;
			mSubShapeIDCreator = inSubShapeIDCreator;
			mCollector = ioCollector;
			mSubShapeBits = inShape.GetSubShapeIDBits();
			mShapeFilter = inShapeFilter;
		}

		/// <summary>Returns true when collision detection should abort because it's not possible to find a better hit</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mCollector.ShouldEarlyOut();
		}

		/// <summary>Test if point overlaps with 4 boxes, returns true for the ones that do</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBounds(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ)
		{
			return AABox4VsPoint(mPoint, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ);
		}

		/// <summary>Test the point against a single subshape</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitShape(in SubShape inSubShape, uint32 inSubShapeIndex)
		{
			// Create ID for sub shape
			SubShapeIDCreator shape2_sub_shape_id = mSubShapeIDCreator.PushID(inSubShapeIndex, mSubShapeBits);

			// Transform the point
			Mat44 transform = Mat44.sInverseRotationTranslation(inSubShape.GetRotation(), inSubShape.GetPositionCOM());
			inSubShape.mShape.CollidePoint(transform * mPoint, shape2_sub_shape_id, mCollector, mShapeFilter);
		}

		public static implicit operator CompoundShape.CollidePointVisitor(in CollidePoint_Visitor inValue)
		{
			return new CompoundShape.CollidePointVisitor
			{
				mPoint = inValue.mPoint,
				mSubShapeIDCreator = inValue.mSubShapeIDCreator,
				mCollector = inValue.mCollector,
				mSubShapeBits = inValue.mSubShapeBits,
				mShapeFilter = inValue.mShapeFilter
			};
		}

		// Members of CollidePoint_Visitor
		// using Result = UVec4; (type alias inside a type has no C# form; UVec4 is written at each use)

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBlock(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ)
		{
			return TestBounds(inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitBlock(UVec4Arg inResult)
		{
			return inResult.TestAnyTrue();
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitSubShape(UVec4Arg inResult, uint inIndexInBlock)
		{
			return inResult[inIndexInBlock] != 0;
		}
	}

	/// <summary>Test if a point is inside the shape and collect the sub shapes that contain it.</summary>
	public override void CollidePoint(Vec3Arg inPoint, in SubShapeIDCreator inSubShapeIDCreator, CollidePointCollector ioCollector, ShapeFilter inShapeFilter = null)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("CollidePoint");
#endif

		inShapeFilter ??= new ShapeFilter();

		// Test shape filter
		if (!inShapeFilter.ShouldCollide(this, inSubShapeIDCreator.GetID()))
			return;

		CollidePoint_Visitor visitor = new CollidePoint_Visitor(inPoint, this, inSubShapeIDCreator, ioCollector, inShapeFilter);
		WalkSubShapes<CollidePoint_Visitor, UVec4>(ref visitor);
	}

	// See Shape::CollectTransformedShapes
	/// <summary>Hoisted from CollectTransformedShapes: the visitor that collects transformed sub shapes.</summary>
	private struct CollectTransformedShapes_Visitor : IMutableCompoundVisitor<UVec4>
	{
		// Members of CollectTransformedShapesVisitor
		public AABox mBox;
		public OrientedBox mLocalBox;
		public Vec3 mPositionCOM;
		public Quat mRotation;
		public Vec3 mScale;
		public SubShapeIDCreator mSubShapeIDCreator;
		public TransformedShapeCollector mCollector;
		public uint mSubShapeBits;
		public ShapeFilter mShapeFilter;

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CollectTransformedShapes_Visitor(in AABox inBox, MutableCompoundShape inShape, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale, in SubShapeIDCreator inSubShapeIDCreator, TransformedShapeCollector ioCollector, ShapeFilter inShapeFilter)
		{
			mBox = inBox;
			mLocalBox = new OrientedBox(Mat44.sInverseRotationTranslation(inRotation, inPositionCOM), inBox);
			mPositionCOM = inPositionCOM;
			mRotation = inRotation;
			mScale = inScale;
			mSubShapeIDCreator = inSubShapeIDCreator;
			mCollector = ioCollector;
			mSubShapeBits = inShape.GetSubShapeIDBits();
			mShapeFilter = inShapeFilter;
		}

		/// <summary>Returns true when collision detection should abort because it's not possible to find a better hit</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mCollector.ShouldEarlyOut();
		}

		/// <summary>Tests 4 bounding boxes against the query box, returns true for the ones that collide</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBounds(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ)
		{
			// Scale the bounding boxes of this node
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mScale, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Test which nodes collide
			return AABox4VsBox(mLocalBox, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);
		}

		/// <summary>Collect the transformed sub shapes for a single subshape</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitShape(in SubShape inSubShape, uint32 inSubShapeIndex)
		{
			JPH.Assert(inSubShape.IsValidScale(mScale));

			// Create ID for sub shape
			SubShapeIDCreator sub_shape_id = mSubShapeIDCreator.PushID(inSubShapeIndex, mSubShapeBits);

			// Calculate world transform for sub shape
			Vec3 position = mPositionCOM + mRotation * (mScale * inSubShape.GetPositionCOM());
			Quat rotation = mRotation * inSubShape.GetRotation();

			// Recurse to sub shape
			inSubShape.mShape.CollectTransformedShapes(mBox, position, rotation, inSubShape.TransformScale(mScale), sub_shape_id, mCollector, mShapeFilter);
		}

		public static implicit operator CompoundShape.CollectTransformedShapesVisitor(in CollectTransformedShapes_Visitor inValue)
		{
			return new CompoundShape.CollectTransformedShapesVisitor
			{
				mBox = inValue.mBox,
				mLocalBox = inValue.mLocalBox,
				mPositionCOM = inValue.mPositionCOM,
				mRotation = inValue.mRotation,
				mScale = inValue.mScale,
				mSubShapeIDCreator = inValue.mSubShapeIDCreator,
				mCollector = inValue.mCollector,
				mSubShapeBits = inValue.mSubShapeBits,
				mShapeFilter = inValue.mShapeFilter
			};
		}

		// Members of CollectTransformedShapes_Visitor
		// using Result = UVec4; (type alias inside a type has no C# form; UVec4 is written at each use)

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBlock(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ)
		{
			return TestBounds(inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitBlock(UVec4Arg inResult)
		{
			return inResult.TestAnyTrue();
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitSubShape(UVec4Arg inResult, uint inIndexInBlock)
		{
			return inResult[inIndexInBlock] != 0;
		}
	}

	/// <summary>Collect the transformed sub shapes that collide with the box.</summary>
	public override void CollectTransformedShapes(in AABox inBox, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale, in SubShapeIDCreator inSubShapeIDCreator, TransformedShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("CollectTransformedShapes");
#endif

		// Test shape filter
		if (!inShapeFilter.ShouldCollide(this, inSubShapeIDCreator.GetID()))
			return;

		CollectTransformedShapes_Visitor visitor = new CollectTransformedShapes_Visitor(inBox, this, inPositionCOM, inRotation, inScale, inSubShapeIDCreator, ioCollector, inShapeFilter);
		WalkSubShapes<CollectTransformedShapes_Visitor, UVec4>(ref visitor);
	}

	/// <summary>Get the sub shape indices that intersect with an axis aligned box. The number of results is returned.</summary>
	public override int GetIntersectingSubShapes(in AABox inBox, Span<uint> outSubShapeIndices)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("GetIntersectingSubShapes");
#endif

		GetIntersectingSubShapesVisitorMC<AABox> visitor = new GetIntersectingSubShapesVisitorMC<AABox>(inBox, outSubShapeIndices);
		WalkSubShapes<GetIntersectingSubShapesVisitorMC<AABox>, UVec4>(ref visitor);
		return visitor.GetNumResults();
	}

	/// <summary>Get the sub shape indices that intersect with an oriented box. The number of results is returned.</summary>
	public override int GetIntersectingSubShapes(in OrientedBox inBox, Span<uint> outSubShapeIndices)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("GetIntersectingSubShapes");
#endif

		GetIntersectingSubShapesVisitorMC<OrientedBox> visitor = new GetIntersectingSubShapesVisitorMC<OrientedBox>(inBox, outSubShapeIndices);
		WalkSubShapes<GetIntersectingSubShapesVisitorMC<OrientedBox>, UVec4>(ref visitor);
		return visitor.GetNumResults();
	}

	/// <summary>See Shape</summary>
	public override void SaveBinaryState(StreamOut inStream)
	{
		base.SaveBinaryState(inStream);

		// Write bounds
		uint bounds_size = (((uint)mSubShapes.Count + 3) >> 2) * (uint)Unsafe.SizeOf<Bounds>();
		inStream.WriteBytes(MemoryMarshal.AsBytes(CollectionsMarshal.AsSpan(mSubShapeBounds)).Slice(0, (int)bounds_size));
	}

	/// <summary>See Shape::GetStats</summary>
	public override Stats GetStats()
	{
		return new Stats((nuint)(Unsafe.SizeOf<MutableCompoundShape>() + mSubShapes.Count * Unsafe.SizeOf<SubShape>() + mSubShapeBounds.Count * Unsafe.SizeOf<Bounds>()), 0);
	}

	// @{
	// @name Mutating shapes. Note that this is not thread safe, so you need to ensure that any bodies that use this shape are locked at the time of modification using BodyLockWrite. After modification you need to call BodyInterface::NotifyShapeChanged to update the broadphase and collision caches.

	/// <summary>
	/// Adding a new shape.
	/// Beware this can create a race condition if you're running collision queries in parallel. See class documentation for more information.
	/// </summary>
	/// <param name="inPosition">The position of the new shape</param>
	/// <param name="inRotation">The orientation of the new shape</param>
	/// <param name="inShape">The shape to add</param>
	/// <param name="inUserData">User data that will be stored with the shape and can be retrieved using GetCompoundUserData</param>
	/// <param name="inIndex">Index where to insert the shape, UINT_MAX to add to the end</param>
	/// <returns>The index of the newly added shape</returns>
	public uint AddShape(Vec3Arg inPosition, QuatArg inRotation, Shape inShape, uint32 inUserData = 0, uint inIndex = UINT_MAX)
	{
		SubShape sub_shape = new SubShape();
		sub_shape.mShape = inShape;
		sub_shape.mUserData = inUserData;
		sub_shape.SetTransform(inPosition, inRotation, mCenterOfMass);

		if (inIndex >= mSubShapes.Count)
		{
			uint shape_idx = (uint)mSubShapes.Count;
			mSubShapes.Add(sub_shape);
			CalculateSubShapeBounds(shape_idx, 1);
			return shape_idx;
		}
		else
		{
			mSubShapes.Insert((int)inIndex, sub_shape);
			CalculateSubShapeBounds(inIndex, (uint)mSubShapes.Count - inIndex);
			return inIndex;
		}
	}

	/// <summary>Remove a shape by index.</summary>
	public void RemoveShape(uint inIndex)
	{
		mSubShapes.RemoveAt((int)inIndex);

		// We always need to recalculate the bounds of the sub shapes as we test blocks
		// of 4 sub shapes at a time and removed shapes get their bounds updated
		// to repeat the bounds of the previous sub shape
		uint num_bounds = (uint)mSubShapes.Count - inIndex;
		CalculateSubShapeBounds(inIndex, num_bounds);
	}

	/// <summary>Modify the position / orientation of a shape.</summary>
	public void ModifyShape(uint inIndex, Vec3Arg inPosition, QuatArg inRotation)
	{
		ref SubShape sub_shape = ref CollectionsMarshal.AsSpan(mSubShapes)[(int)inIndex];
		sub_shape.SetTransform(inPosition, inRotation, mCenterOfMass);

		CalculateSubShapeBounds(inIndex, 1);
	}

	/// <summary>Modify the position / orientation and shape at the same time.</summary>
	public void ModifyShape(uint inIndex, Vec3Arg inPosition, QuatArg inRotation, Shape inShape)
	{
		ref SubShape sub_shape = ref CollectionsMarshal.AsSpan(mSubShapes)[(int)inIndex];
		sub_shape.mShape = inShape;
		sub_shape.SetTransform(inPosition, inRotation, mCenterOfMass);

		CalculateSubShapeBounds(inIndex, 1);
	}

	/// <summary>
	/// Batch set positions / orientations, this avoids duplicate work due to bounding box calculation.
	/// </summary>
	/// <param name="inStartIndex">Index of first shape to update</param>
	/// <param name="inNumber">Number of shapes to update</param>
	/// <param name="inPositions">A list of positions with arbitrary stride</param>
	/// <param name="inRotations">A list of orientations with arbitrary stride</param>
	/// <param name="inPositionStride">The position stride (the number of bytes between the first and second element)</param>
	/// <param name="inRotationStride">The orientation stride (the number of bytes between the first and second element)</param>
	public void ModifyShapes(uint inStartIndex, uint inNumber, ReadOnlySpan<byte> inPositions, ReadOnlySpan<byte> inRotations, uint inPositionStride = 16, uint inRotationStride = 16)
	{
		JPH.Assert(inStartIndex + inNumber <= mSubShapes.Count);

		Span<SubShape> dests = CollectionsMarshal.AsSpan(mSubShapes);
		int pos = 0;
		int rot = 0;
		for (int dest = (int)inStartIndex, dest_end = (int)(inStartIndex + inNumber); dest < dest_end; ++dest)
		{
			// Update transform
			dests[dest].SetTransform(MemoryMarshal.Read<Vec3>(inPositions.Slice(pos)), MemoryMarshal.Read<Quat>(inRotations.Slice(rot)), mCenterOfMass);

			// Advance pointer in position / rotation buffer
			pos += (int)inPositionStride;
			rot += (int)inRotationStride;
		}

		CalculateSubShapeBounds(inStartIndex, inNumber);
	}

	/// <summary>
	/// Batch set positions / orientations / shapes, this avoids duplicate work due to bounding box calculation.
	/// </summary>
	/// <param name="inStartIndex">Index of first shape to update</param>
	/// <param name="inNumber">Number of shapes to update</param>
	/// <param name="inPositions">A list of positions with arbitrary stride</param>
	/// <param name="inRotations">A list of orientations with arbitrary stride</param>
	/// <param name="inShapes">A list of shapes with arbitrary stride</param>
	/// <param name="inPositionStride">The position stride (the number of bytes between the first and second element)</param>
	/// <param name="inRotationStride">The orientation stride (the number of bytes between the first and second element)</param>
	/// <param name="inShapeStride">The shape stride (the number of elements between the first and second shape; managed references cannot be byte-strided, so this one is counted in elements, default 1)</param>
	public void ModifyShapes(uint inStartIndex, uint inNumber, ReadOnlySpan<byte> inPositions, ReadOnlySpan<byte> inRotations, ReadOnlySpan<Shape> inShapes, uint inPositionStride = 16, uint inRotationStride = 16, uint inShapeStride = 1)
	{
		JPH.Assert(inStartIndex + inNumber <= mSubShapes.Count);

		Span<SubShape> dests = CollectionsMarshal.AsSpan(mSubShapes);
		int pos = 0;
		int rot = 0;
		int shapes = 0;
		for (int dest = (int)inStartIndex, dest_end = (int)(inStartIndex + inNumber); dest < dest_end; ++dest)
		{
			// Update shape and transform
			dests[dest].mShape = inShapes[shapes];
			dests[dest].SetTransform(MemoryMarshal.Read<Vec3>(inPositions.Slice(pos)), MemoryMarshal.Read<Quat>(inRotations.Slice(rot)), mCenterOfMass);

			// Advance pointer in position / rotation / shape buffer
			pos += (int)inPositionStride;
			rot += (int)inRotationStride;
			shapes += (int)inShapeStride;
		}

		CalculateSubShapeBounds(inStartIndex, inNumber);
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
	protected override void RestoreBinaryState(StreamIn inStream)
	{
		base.RestoreBinaryState(inStream);

		// Ensure that we have allocated the required space for mSubShapeBounds
		EnsureSubShapeBoundsCapacity();

		// Read bounds
		uint bounds_size = (((uint)mSubShapes.Count + 3) >> 2) * (uint)Unsafe.SizeOf<Bounds>();
		inStream.ReadBytes(MemoryMarshal.AsBytes(CollectionsMarshal.AsSpan(mSubShapeBounds)).Slice(0, (int)bounds_size));
	}

	// Visitor for GetIntersectingSubShapes
	/// <summary>Visitor for GetIntersectingSubShapes; the base struct's members are repeated here because a C# struct has no base.</summary>
	private ref struct GetIntersectingSubShapesVisitorMC<BoxType> : IMutableCompoundVisitor<UVec4>
	{
		// Members of GetIntersectingSubShapesVisitor
		private BoxType mBox;
		private Span<uint> mSubShapeIndices;
		private int mMaxSubShapeIndices;
		private int mNumResults = 0;

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public GetIntersectingSubShapesVisitorMC(in BoxType inBox, Span<uint> outSubShapeIndices)
		{
			mBox = inBox;
			mSubShapeIndices = outSubShapeIndices;
			mMaxSubShapeIndices = outSubShapeIndices.Length;
		}

		// The implicit operator to the base CompoundShape.GetIntersectingSubShapesVisitor<BoxType> is omitted: nothing in the port converts this visitor to its base (it is only passed to WalkSubShapes as its own type)

		/// <summary>Returns true when collision detection should abort because the buffer is full</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mNumResults >= mMaxSubShapeIndices;
		}

		/// <summary>Tests the box vs 4 bounding boxes, returns true for the ones that intersect</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBounds(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ)
		{
			// Test which bounding boxes collide
			if (typeof(BoxType) == typeof(AABox))
				return AABox4VsBox(Unsafe.As<BoxType, AABox>(ref Unsafe.AsRef(in mBox)), inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ);
			return AABox4VsBox(Unsafe.As<BoxType, OrientedBox>(ref Unsafe.AsRef(in mBox)), inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ);
		}

		/// <summary>Records a hit</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitShape(in SubShape inSubShape, uint32 inSubShapeIndex)
		{
			JPH.Assert(mNumResults < mMaxSubShapeIndices);
			mSubShapeIndices[mNumResults] = inSubShapeIndex;
			mNumResults++;
		}

		/// <summary>Get the number of indices that were found</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int GetNumResults()
		{
			return mNumResults;
		}

		// Members of GetIntersectingSubShapesVisitorMC
		// using Result = UVec4; (type alias inside a type has no C# form; UVec4 is written at each use)

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBlock(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ)
		{
			return TestBounds(inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitBlock(UVec4Arg inResult)
		{
			return inResult.TestAnyTrue();
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitSubShape(UVec4Arg inResult, uint inIndexInBlock)
		{
			return inResult[inIndexInBlock] != 0;
		}
	}

	/// <summary>Get the number of blocks of 4 bounding boxes</summary>
	private uint GetNumBlocks()
	{
		return (((uint)mSubShapes.Count) + 3) >> 2;
	}

	/// <summary>Ensure that the mSubShapeBounds has enough space to store bounding boxes equivalent to the number of shapes in mSubShapes</summary>
	private void EnsureSubShapeBoundsCapacity()
	{
		// Check if we have enough space
		uint new_capacity = ((uint)mSubShapes.Count + 3) >> 2;
		if (mSubShapeBounds.Count < new_capacity)
			mSubShapeBounds.Resize((int)new_capacity);
	}

	/// <summary>Update mSubShapeBounds</summary>
	/// <param name="inStartIdx">First sub shape to update</param>
	/// <param name="inNumber">Number of shapes to update</param>
	private void CalculateSubShapeBounds(uint inStartIdx, uint inNumber)
	{
		// Ensure that we have allocated the required space for mSubShapeBounds
		EnsureSubShapeBoundsCapacity();

		// Loop over blocks of 4 sub shapes
		for (uint sub_shape_idx_start = inStartIdx & ~(uint)3, sub_shape_idx_end = inStartIdx + inNumber; sub_shape_idx_start < sub_shape_idx_end; sub_shape_idx_start += 4)
		{
			Mat44 bounds_min = new Mat44();
			Mat44 bounds_max = new Mat44();

			AABox sub_shape_bounds = new AABox();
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
	private void WalkSubShapes<Visitor, TResult>(ref Visitor ioVisitor) where Visitor : IMutableCompoundVisitor<TResult>, allows ref struct
	{
		// Loop over all blocks of 4 bounding boxes
		for (uint block = 0, num_blocks = GetNumBlocks(); block < num_blocks; ++block)
		{
			// Test the bounding boxes
			ref readonly Bounds bounds = ref CollectionsMarshal.AsSpan(mSubShapeBounds)[(int)block];
			TResult result = ioVisitor.TestBlock(bounds.mMinX, bounds.mMinY, bounds.mMinZ, bounds.mMaxX, bounds.mMaxY, bounds.mMaxZ);

			// Check if any of the bounding boxes collided
			if (ioVisitor.ShouldVisitBlock(result))
			{
				// Go through the individual boxes
				uint sub_shape_start_idx = block << 2;
				for (uint col = 0, max_col = ((uint)mSubShapes.Count - sub_shape_start_idx < 4 ? (uint)mSubShapes.Count - sub_shape_start_idx : 4); col < max_col; ++col) // Don't read beyond the end of the subshapes array
					if (ioVisitor.ShouldVisitSubShape(result, col)) // Because the early out fraction can change, we need to retest every shape
					{
						// Test sub shape
						uint sub_shape_idx = sub_shape_start_idx + col;
						ref readonly SubShape sub_shape = ref CollectionsMarshal.AsSpan(mSubShapes)[(int)sub_shape_idx];
						ioVisitor.VisitShape(sub_shape, sub_shape_idx);

						// If no better collision is available abort
						if (ioVisitor.ShouldAbort())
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
		public AABox mBoundsOf2InSpaceOf1;
		public SubShapeIDCreator mSubShapeIDCreator1;
		public SubShapeIDCreator mSubShapeIDCreator2;
		public uint mSubShapeBits;
		public ShapeFilter mShapeFilter;

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public sCollideCompoundVsShape_Visitor(MutableCompoundShape inShape1, Shape inShape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, in CollideShapeSettings inCollideShapeSettings, CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
		{
			mCollideShapeSettings = ref inCollideShapeSettings;
			mCollector = ioCollector;
			mShape2 = inShape2;
			mScale1 = inScale1;
			mScale2 = inScale2;
			mTransform1 = inCenterOfMassTransform1;
			mTransform2 = inCenterOfMassTransform2;
			mSubShapeIDCreator1 = inSubShapeIDCreator1;
			mSubShapeIDCreator2 = inSubShapeIDCreator2;
			mSubShapeBits = inShape1.GetSubShapeIDBits();
			mShapeFilter = inShapeFilter;

			// Get transform from shape 2 to shape 1
			Mat44 transform2_to_1 = inCenterOfMassTransform1.InversedRotationTranslation() * inCenterOfMassTransform2;

			// Convert bounding box of 2 into space of 1
			mBoundsOf2InSpaceOf1 = inShape2.GetLocalBounds().Scaled(inScale2).Transformed(transform2_to_1);
			mBoundsOf2InSpaceOf1.ExpandBy(Vec3.sReplicate(inCollideShapeSettings.mMaxSeparationDistance));
		}

		/// <summary>Returns true when collision detection should abort because it's not possible to find a better hit</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mCollector.ShouldEarlyOut();
		}

		/// <summary>Tests the bounds of shape 2 vs 4 bounding boxes, returns true for the ones that intersect</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBounds(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ)
		{
			// Scale the bounding boxes
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mScale1, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Test which boxes collide
			return AABox4VsBox(mBoundsOf2InSpaceOf1, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);
		}

		/// <summary>Test the shape against a single subshape</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitShape(in SubShape inSubShape, uint32 inSubShapeIndex)
		{
			// Get world transform of 1
			Mat44 transform1 = mTransform1 * inSubShape.GetLocalTransformNoScale(mScale1);

			// Create ID for sub shape
			SubShapeIDCreator shape1_sub_shape_id = mSubShapeIDCreator1.PushID(inSubShapeIndex, mSubShapeBits);

			CollisionDispatch.sCollideShapeVsShape(inSubShape.mShape, mShape2, inSubShape.TransformScale(mScale1), mScale2, transform1, mTransform2, shape1_sub_shape_id, mSubShapeIDCreator2, mCollideShapeSettings, mCollector, mShapeFilter);
		}

		public static implicit operator CompoundShape.CollideCompoundVsShapeVisitor(in sCollideCompoundVsShape_Visitor inValue)
		{
			return new CompoundShape.CollideCompoundVsShapeVisitor
			{
				mCollideShapeSettings = inValue.mCollideShapeSettings,
				mCollector = inValue.mCollector,
				mShape2 = inValue.mShape2,
				mScale1 = inValue.mScale1,
				mScale2 = inValue.mScale2,
				mTransform1 = inValue.mTransform1,
				mTransform2 = inValue.mTransform2,
				mBoundsOf2InSpaceOf1 = inValue.mBoundsOf2InSpaceOf1,
				mSubShapeIDCreator1 = inValue.mSubShapeIDCreator1,
				mSubShapeIDCreator2 = inValue.mSubShapeIDCreator2,
				mSubShapeBits = inValue.mSubShapeBits,
				mShapeFilter = inValue.mShapeFilter
			};
		}

		// Members of sCollideCompoundVsShape_Visitor
		// using Result = UVec4; (type alias inside a type has no C# form; UVec4 is written at each use)

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBlock(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ)
		{
			return TestBounds(inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitBlock(UVec4Arg inResult)
		{
			return inResult.TestAnyTrue();
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitSubShape(UVec4Arg inResult, uint inIndexInBlock)
		{
			return inResult[inIndexInBlock] != 0;
		}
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
		public Mat44 mTransform1;
		public Mat44 mTransform2;
		public AABox mBoundsOf1InSpaceOf2;
		public SubShapeIDCreator mSubShapeIDCreator1;
		public SubShapeIDCreator mSubShapeIDCreator2;
		public uint mSubShapeBits;
		public ShapeFilter mShapeFilter;

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public sCollideShapeVsCompound_Visitor(Shape inShape1, MutableCompoundShape inShape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, in CollideShapeSettings inCollideShapeSettings, CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
		{
			mCollideShapeSettings = ref inCollideShapeSettings;
			mCollector = ioCollector;
			mShape1 = inShape1;
			mScale1 = inScale1;
			mScale2 = inScale2;
			mTransform1 = inCenterOfMassTransform1;
			mTransform2 = inCenterOfMassTransform2;
			mSubShapeIDCreator1 = inSubShapeIDCreator1;
			mSubShapeIDCreator2 = inSubShapeIDCreator2;
			mSubShapeBits = inShape2.GetSubShapeIDBits();
			mShapeFilter = inShapeFilter;

			// Get transform from shape 1 to shape 2
			Mat44 transform1_to_2 = inCenterOfMassTransform2.InversedRotationTranslation() * inCenterOfMassTransform1;

			// Convert bounding box of 1 into space of 2
			mBoundsOf1InSpaceOf2 = inShape1.GetLocalBounds().Scaled(inScale1).Transformed(transform1_to_2);
			mBoundsOf1InSpaceOf2.ExpandBy(Vec3.sReplicate(inCollideShapeSettings.mMaxSeparationDistance));
		}

		/// <summary>Returns true when collision detection should abort because it's not possible to find a better hit</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mCollector.ShouldEarlyOut();
		}

		/// <summary>Tests the bounds of shape 1 vs 4 bounding boxes, returns true for the ones that intersect</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBounds(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ)
		{
			// Scale the bounding boxes
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mScale2, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Test which bounding boxes collide
			return AABox4VsBox(mBoundsOf1InSpaceOf2, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);
		}

		/// <summary>Test the shape against a single subshape</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitShape(in SubShape inSubShape, uint32 inSubShapeIndex)
		{
			// Create ID for sub shape
			SubShapeIDCreator shape2_sub_shape_id = mSubShapeIDCreator2.PushID(inSubShapeIndex, mSubShapeBits);

			// Get world transform of 2
			Mat44 transform2 = mTransform2 * inSubShape.GetLocalTransformNoScale(mScale2);

			CollisionDispatch.sCollideShapeVsShape(mShape1, inSubShape.mShape, mScale1, inSubShape.TransformScale(mScale2), mTransform1, transform2, mSubShapeIDCreator1, shape2_sub_shape_id, mCollideShapeSettings, mCollector, mShapeFilter);
		}

		public static implicit operator CompoundShape.CollideShapeVsCompoundVisitor(in sCollideShapeVsCompound_Visitor inValue)
		{
			return new CompoundShape.CollideShapeVsCompoundVisitor
			{
				mCollideShapeSettings = inValue.mCollideShapeSettings,
				mCollector = inValue.mCollector,
				mShape1 = inValue.mShape1,
				mScale1 = inValue.mScale1,
				mScale2 = inValue.mScale2,
				mTransform1 = inValue.mTransform1,
				mTransform2 = inValue.mTransform2,
				mBoundsOf1InSpaceOf2 = inValue.mBoundsOf1InSpaceOf2,
				mSubShapeIDCreator1 = inValue.mSubShapeIDCreator1,
				mSubShapeIDCreator2 = inValue.mSubShapeIDCreator2,
				mSubShapeBits = inValue.mSubShapeBits,
				mShapeFilter = inValue.mShapeFilter
			};
		}

		// Members of sCollideShapeVsCompound_Visitor
		// using Result = UVec4; (type alias inside a type has no C# form; UVec4 is written at each use)

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBlock(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ)
		{
			return TestBounds(inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitBlock(UVec4Arg inResult)
		{
			return inResult.TestAnyTrue();
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitSubShape(UVec4Arg inResult, uint inIndexInBlock)
		{
			return inResult[inIndexInBlock] != 0;
		}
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
		public sCastShapeVsCompound_Visitor(in ShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, MutableCompoundShape inShape, Vec3Arg inScale, ShapeFilter inShapeFilter, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, CastShapeCollector ioCollector)
		{
			mBoxCenter = inShapeCast.mShapeWorldBounds.GetCenter();
			mBoxExtent = inShapeCast.mShapeWorldBounds.GetExtent() + Vec3.sReplicate(inShapeCastSettings.mExtraConvexRadius);
			mScale = inScale;
			mShapeCast = ref inShapeCast;
			mShapeCastSettings = ref inShapeCastSettings;
			mShapeFilter = inShapeFilter;
			mCollector = ioCollector;
			mCenterOfMassTransform2 = inCenterOfMassTransform2;
			mSubShapeIDCreator1 = inSubShapeIDCreator1;
			mSubShapeIDCreator2 = inSubShapeIDCreator2;
			mSubShapeBits = inShape.GetSubShapeIDBits();

			// Determine ray properties of cast
			mInvDirection.Set(inShapeCast.mDirection);
		}

		/// <summary>Returns true when collision detection should abort because it's not possible to find a better hit</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mCollector.ShouldEarlyOut();
		}

		/// <summary>Tests the shape cast against 4 bounding boxes, returns the distance along the shape cast where the shape first enters the bounding box</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Vec4 TestBounds(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ)
		{
			// Scale the bounding boxes
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mScale, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Enlarge them by the casted shape's box extents
			AABox4EnlargeWithExtent(mBoxExtent, ref bounds_min_x, ref bounds_min_y, ref bounds_min_z, ref bounds_max_x, ref bounds_max_y, ref bounds_max_z);

			// Test ray against the bounding boxes
			return RayAABox4(mBoxCenter, mInvDirection, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);
		}

		/// <summary>Test the cast shape against a single subshape</summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitShape(in SubShape inSubShape, uint32 inSubShapeIndex)
		{
			JPH.Assert(inSubShape.IsValidScale(mScale));

			// Create ID for sub shape
			SubShapeIDCreator shape2_sub_shape_id = mSubShapeIDCreator2.PushID(inSubShapeIndex, mSubShapeBits);

			// Calculate the local transform for this sub shape
			Mat44 local_transform = Mat44.sRotationTranslation(inSubShape.GetRotation(), mScale * inSubShape.GetPositionCOM());

			// Transform the center of mass of 2
			Mat44 center_of_mass_transform2 = mCenterOfMassTransform2 * local_transform;

			// Transform the shape cast
			ShapeCast shape_cast = mShapeCast.PostTransformed(local_transform.InversedRotationTranslation());

			CollisionDispatch.sCastShapeVsShapeLocalSpace(shape_cast, mShapeCastSettings, inSubShape.mShape, inSubShape.TransformScale(mScale), mShapeFilter, center_of_mass_transform2, mSubShapeIDCreator1, shape2_sub_shape_id, mCollector);
		}

		public static implicit operator CompoundShape.CastShapeVisitor(in sCastShapeVsCompound_Visitor inValue)
		{
			return new CompoundShape.CastShapeVisitor
			{
				mInvDirection = inValue.mInvDirection,
				mBoxCenter = inValue.mBoxCenter,
				mBoxExtent = inValue.mBoxExtent,
				mScale = inValue.mScale,
				mShapeCast = inValue.mShapeCast,
				mShapeCastSettings = inValue.mShapeCastSettings,
				mShapeFilter = inValue.mShapeFilter,
				mCollector = inValue.mCollector,
				mCenterOfMassTransform2 = inValue.mCenterOfMassTransform2,
				mSubShapeIDCreator1 = inValue.mSubShapeIDCreator1,
				mSubShapeIDCreator2 = inValue.mSubShapeIDCreator2,
				mSubShapeBits = inValue.mSubShapeBits
			};
		}

		// Members of sCastShapeVsCompound_Visitor
		// using Result = Vec4; (type alias inside a type has no C# form; Vec4 is written at each use)

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Vec4 TestBlock(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ)
		{
			return TestBounds(inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitBlock(Vec4Arg inResult)
		{
			UVec4 closer = Vec4.sLess(inResult, Vec4.sReplicate(mCollector.GetPositiveEarlyOutFraction()));
			return closer.TestAnyTrue();
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitSubShape(Vec4Arg inResult, uint inIndexInBlock)
		{
			return inResult[inIndexInBlock] < mCollector.GetPositiveEarlyOutFraction();
		}
	}

	/// <summary>Collide a compound shape (shape 1) with another shape (shape 2).</summary>
	private static void sCollideCompoundVsShape(Shape inShape1, Shape inShape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, in CollideShapeSettings inCollideShapeSettings, CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("sCollideCompoundVsShape");
#endif

		JPH.Assert(inShape1.GetSubType() == EShapeSubType.MutableCompound);
		MutableCompoundShape shape1 = (MutableCompoundShape)inShape1;

		sCollideCompoundVsShape_Visitor visitor = new sCollideCompoundVsShape_Visitor(shape1, inShape2, inScale1, inScale2, inCenterOfMassTransform1, inCenterOfMassTransform2, inSubShapeIDCreator1, inSubShapeIDCreator2, inCollideShapeSettings, ioCollector, inShapeFilter);
		shape1.WalkSubShapes<sCollideCompoundVsShape_Visitor, UVec4>(ref visitor);
	}

	/// <summary>Collide a shape (shape 1) with a compound shape (shape 2).</summary>
	private static void sCollideShapeVsCompound(Shape inShape1, Shape inShape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, in CollideShapeSettings inCollideShapeSettings, CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("sCollideShapeVsCompound");
#endif

		JPH.Assert(inShape2.GetSubType() == EShapeSubType.MutableCompound);
		MutableCompoundShape shape2 = (MutableCompoundShape)inShape2;

		sCollideShapeVsCompound_Visitor visitor = new sCollideShapeVsCompound_Visitor(inShape1, shape2, inScale1, inScale2, inCenterOfMassTransform1, inCenterOfMassTransform2, inSubShapeIDCreator1, inSubShapeIDCreator2, inCollideShapeSettings, ioCollector, inShapeFilter);
		shape2.WalkSubShapes<sCollideShapeVsCompound_Visitor, UVec4>(ref visitor);
	}

	/// <summary>Cast a shape (shape 1) against a compound shape (shape 2).</summary>
	private static void sCastShapeVsCompound(in ShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, Shape inShape, Vec3Arg inScale, ShapeFilter inShapeFilter, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, CastShapeCollector ioCollector)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("sCastShapeVsCompound");
#endif

		JPH.Assert(inShape.GetSubType() == EShapeSubType.MutableCompound);
		MutableCompoundShape shape = (MutableCompoundShape)inShape;

		sCastShapeVsCompound_Visitor visitor = new sCastShapeVsCompound_Visitor(inShapeCast, inShapeCastSettings, shape, inScale, inShapeFilter, inCenterOfMassTransform2, inSubShapeIDCreator1, inSubShapeIDCreator2, ioCollector);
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
