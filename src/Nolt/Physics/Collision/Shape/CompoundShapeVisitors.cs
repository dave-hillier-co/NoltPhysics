// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public partial class CompoundShape
{
	/// <summary>
	/// Visitor that casts a ray against the sub shapes of a compound shape
	/// </summary>
	public ref struct CastRayVisitor
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CastRayVisitor(in RayCast ray, CompoundShape shape, in SubShapeIDCreator subShapeIDCreator, ref RayCastResult hit)
		{
			mRay = ray;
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

		public RayInvDirection		mInvDirection;
		public RayCast				mRay;
		public ref RayCastResult	mHit;
		public SubShapeIDCreator	mSubShapeIDCreator;
		public uint					mSubShapeBits;
		public bool					mReturnValue = false;
	}

	/// <summary>
	/// Visitor that casts a ray against the sub shapes of a compound shape and forwards hits to a collector
	/// </summary>
	public struct CastRayVisitorCollector
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CastRayVisitorCollector(in RayCast ray, in RayCastSettings rayCastSettings, CompoundShape shape, in SubShapeIDCreator subShapeIDCreator, CastRayCollector collector, ShapeFilter shapeFilter)
		{
			mRay = ray;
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
		public readonly void VisitShape(in SubShape subShape, uint32 subShapeIndex)
		{
			// Create ID for sub shape
			SubShapeIDCreator shape2_sub_shape_id = mSubShapeIDCreator.PushID(subShapeIndex, mSubShapeBits);

			// Transform the ray
			Mat44 transform = Mat44.sInverseRotationTranslation(subShape.GetRotation(), subShape.GetPositionCOM());
			RayCast ray = mRay.Transformed(transform);
			subShape.mShape.CastRay(ray, mRayCastSettings, shape2_sub_shape_id, mCollector, mShapeFilter);
		}

		public RayInvDirection		mInvDirection;
		public RayCast				mRay;
		public CastRayCollector		mCollector;
		public SubShapeIDCreator	mSubShapeIDCreator;
		public uint					mSubShapeBits;
		public RayCastSettings		mRayCastSettings;
		public ShapeFilter			mShapeFilter;
	}

	/// <summary>
	/// Visitor that collides a point against the sub shapes of a compound shape
	/// </summary>
	public struct CollidePointVisitor
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CollidePointVisitor(Vec3Arg point, CompoundShape shape, in SubShapeIDCreator subShapeIDCreator, CollidePointCollector collector, ShapeFilter shapeFilter)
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
		public readonly void VisitShape(in SubShape subShape, uint32 subShapeIndex)
		{
			// Create ID for sub shape
			SubShapeIDCreator shape2_sub_shape_id = mSubShapeIDCreator.PushID(subShapeIndex, mSubShapeBits);

			// Transform the point
			Mat44 transform = Mat44.sInverseRotationTranslation(subShape.GetRotation(), subShape.GetPositionCOM());
			subShape.mShape.CollidePoint(transform * mPoint, shape2_sub_shape_id, mCollector, mShapeFilter);
		}

		public Vec3					mPoint;
		public SubShapeIDCreator	mSubShapeIDCreator;
		public CollidePointCollector mCollector;
		public uint					mSubShapeBits;
		public ShapeFilter			mShapeFilter;
	}

	/// <summary>
	/// Visitor that casts a shape against the sub shapes of a compound shape
	/// </summary>
	public struct CastShapeVisitor
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CastShapeVisitor(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, CompoundShape shape, Vec3Arg scale, ShapeFilter shapeFilter, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
		{
			mBoxCenter = shapeCast.mShapeWorldBounds.GetCenter();
			mBoxExtent = shapeCast.mShapeWorldBounds.GetExtent() + Vec3.sReplicate(shapeCastSettings.mExtraConvexRadius);
			mScale = scale;
			mShapeCast = shapeCast;
			mShapeCastSettings = shapeCastSettings;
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

		public RayInvDirection				mInvDirection;
		public Vec3							mBoxCenter;
		public Vec3							mBoxExtent;
		public Vec3							mScale;
		public ShapeCast					mShapeCast;
		public ShapeCastSettings			mShapeCastSettings;
		public ShapeFilter					mShapeFilter;
		public CastShapeCollector			mCollector;
		public Mat44						mCenterOfMassTransform2;
		public SubShapeIDCreator			mSubShapeIDCreator1;
		public SubShapeIDCreator			mSubShapeIDCreator2;
		public uint							mSubShapeBits;
	}

	/// <summary>
	/// Visitor that collects the transformed shapes of a compound shape that overlap a box
	/// </summary>
	public struct CollectTransformedShapesVisitor
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CollectTransformedShapesVisitor(in AABox box, CompoundShape shape, Vec3Arg positionCOM, QuatArg rotation, Vec3Arg scale, in SubShapeIDCreator subShapeIDCreator, TransformedShapeCollector collector, ShapeFilter shapeFilter)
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

		public AABox						mBox = new();
		public OrientedBox					mLocalBox;
		public Vec3							mPositionCOM;
		public Quat							mRotation;
		public Vec3							mScale;
		public SubShapeIDCreator			mSubShapeIDCreator;
		public TransformedShapeCollector	mCollector;
		public uint							mSubShapeBits;
		public ShapeFilter					mShapeFilter;
	}

	/// <summary>
	/// Visitor that collides a compound shape (shape 1) against a single shape (shape 2)
	/// </summary>
	public struct CollideCompoundVsShapeVisitor
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CollideCompoundVsShapeVisitor(CompoundShape shape1, Shape shape2, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
		{
			mCollideShapeSettings = collideShapeSettings;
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
		public readonly void VisitShape(in SubShape subShape, uint32 subShapeIndex)
		{
			// Get world transform of 1
			Mat44 transform1 = mTransform1 * subShape.GetLocalTransformNoScale(mScale1);

			// Create ID for sub shape
			SubShapeIDCreator shape1_sub_shape_id = mSubShapeIDCreator1.PushID(subShapeIndex, mSubShapeBits);

			CollisionDispatch.sCollideShapeVsShape(subShape.mShape, mShape2, subShape.TransformScale(mScale1), mScale2, transform1, mTransform2, shape1_sub_shape_id, mSubShapeIDCreator2, mCollideShapeSettings, mCollector, mShapeFilter);
		}

		public CollideShapeSettings			mCollideShapeSettings;
		public CollideShapeCollector		mCollector;
		public Shape						mShape2;
		public Vec3							mScale1;
		public Vec3							mScale2;
		public Mat44						mTransform1;
		public Mat44						mTransform2;
		public AABox						mBoundsOf2InSpaceOf1 = new();
		public SubShapeIDCreator			mSubShapeIDCreator1;
		public SubShapeIDCreator			mSubShapeIDCreator2;
		public uint							mSubShapeBits;
		public ShapeFilter					mShapeFilter;
	}

	/// <summary>
	/// Visitor that collides a shape (shape 1) against a compound shape (shape 2)
	/// </summary>
	public struct CollideShapeVsCompoundVisitor
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CollideShapeVsCompoundVisitor(Shape shape1, CompoundShape shape2, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
		{
			mCollideShapeSettings = collideShapeSettings;
			mCollector = collector;
			mShape1 = shape1;
			mScale1 = scale1;
			mScale2 = scale2;
			mTransform1 = centerOfMassTransform1;
			mTransform2 = centerOfMassTransform2;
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
		public readonly void VisitShape(in SubShape subShape, uint32 subShapeIndex)
		{
			// Create ID for sub shape
			SubShapeIDCreator shape2_sub_shape_id = mSubShapeIDCreator2.PushID(subShapeIndex, mSubShapeBits);

			// Get world transform of 2
			Mat44 transform2 = mTransform2 * subShape.GetLocalTransformNoScale(mScale2);

			CollisionDispatch.sCollideShapeVsShape(mShape1, subShape.mShape, mScale1, subShape.TransformScale(mScale2), mTransform1, transform2, mSubShapeIDCreator1, shape2_sub_shape_id, mCollideShapeSettings, mCollector, mShapeFilter);
		}

		public CollideShapeSettings			mCollideShapeSettings;
		public CollideShapeCollector		mCollector;
		public Shape						mShape1;
		public Vec3							mScale1;
		public Vec3							mScale2;
		public Mat44						mTransform1;
		public Mat44						mTransform2;
		public AABox						mBoundsOf1InSpaceOf2 = new();
		public SubShapeIDCreator			mSubShapeIDCreator1;
		public SubShapeIDCreator			mSubShapeIDCreator2;
		public uint							mSubShapeBits;
		public ShapeFilter					mShapeFilter;
	}

	/// <summary>
	/// Visitor that records the indices of the sub shapes whose bounds intersect a box
	/// </summary>
	public struct GetIntersectingSubShapesVisitor<BoxType>
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public GetIntersectingSubShapesVisitor(in BoxType box, uint[] subShapeIndices, int maxSubShapeIndices)
		{
			mBox = box;
			mSubShapeIndices = subShapeIndices;
			mMaxSubShapeIndices = maxSubShapeIndices;
		}

		public GetIntersectingSubShapesVisitor()
		{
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
			return AABox4VsBox(Unsafe.As<BoxType, OrientedBox>(ref Unsafe.AsRef(in mBox)), boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);
		}

		/// <summary>
		/// Records a hit
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitShape(in SubShape subShape, uint32 subShapeIndex)
		{
			JPH.Assert(mNumResults < mMaxSubShapeIndices);
			mSubShapeIndices[mSubShapeIndexOffset++] = subShapeIndex;
			mNumResults++;
		}

		/// <summary>
		/// Get the number of indices that were found
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int GetNumResults() => mNumResults;

		private readonly BoxType				mBox;
		private readonly uint[]				mSubShapeIndices;
		private int					mSubShapeIndexOffset;
		private readonly int					mMaxSubShapeIndices;
		private int					mNumResults = 0;
	}
}
