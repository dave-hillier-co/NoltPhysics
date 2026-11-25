// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public partial class CompoundShape
{
	/// <summary>
	/// Visitor that casts a ray against the sub shapes of a compound shape
	/// </summary>
	public struct CastRayVisitor
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CastRayVisitor(in RayCast inRay, CompoundShape inShape, in SubShapeIDCreator inSubShapeIDCreator, ref RayCastResult ioHit)
		{
			mRay = inRay;
			mHit = ioHit;
			mSubShapeIDCreator = inSubShapeIDCreator;
			mSubShapeBits = inShape.GetSubShapeIDBits();

			// Determine ray properties of cast
			mInvDirection.Set(inRay.mDirection);
		}

		public CastRayVisitor()
		{
		}

		/// <summary>
		/// Returns true when collision detection should abort because it's not possible to find a better hit
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mHit.mFraction <= 0.0f;
		}

		/// <summary>
		/// Test ray against 4 bounding boxes and returns the distance where the ray enters the bounding box
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Vec4 TestBounds(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ)
		{
			return RayAABox4(mRay.mOrigin, mInvDirection, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ);
		}

		/// <summary>
		/// Test the ray against a single subshape
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitShape(in SubShape inSubShape, uint32 inSubShapeIndex)
		{
			// Create ID for sub shape
			SubShapeIDCreator shape2_sub_shape_id = mSubShapeIDCreator.PushID(inSubShapeIndex, mSubShapeBits);

			// Transform the ray
			Mat44 transform = Mat44.sInverseRotationTranslation(inSubShape.GetRotation(), inSubShape.GetPositionCOM());
			RayCast ray = mRay.Transformed(transform);
			if (inSubShape.mShape.CastRay(ray, shape2_sub_shape_id, mHit))
				mReturnValue = true;
		}

		// PORT-TODO(type): C++ reference to a struct kind; a C# struct cannot hold a reference, so this is a copy and hits written through it are lost
		public RayInvDirection		mInvDirection;
		// PORT-TODO(type): C++ reference to a struct kind; a C# struct cannot hold a reference, so this is a copy
		public RayCast				mRay;
		// PORT-TODO(type): C++ reference to a struct kind; a C# struct cannot hold a reference, so this is a copy and hits written through it are lost
		public RayCastResult		mHit;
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
		public CastRayVisitorCollector(in RayCast inRay, in RayCastSettings inRayCastSettings, CompoundShape inShape, in SubShapeIDCreator inSubShapeIDCreator, CastRayCollector ioCollector, ShapeFilter inShapeFilter)
		{
			mRay = inRay;
			mCollector = ioCollector;
			mSubShapeIDCreator = inSubShapeIDCreator;
			mSubShapeBits = inShape.GetSubShapeIDBits();
			mRayCastSettings = inRayCastSettings;
			mShapeFilter = inShapeFilter;

			// Determine ray properties of cast
			mInvDirection.Set(inRay.mDirection);
		}

		/// <summary>
		/// Returns true when collision detection should abort because it's not possible to find a better hit
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mCollector.ShouldEarlyOut();
		}

		/// <summary>
		/// Test ray against 4 bounding boxes and returns the distance where the ray enters the bounding box
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Vec4 TestBounds(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ)
		{
			return RayAABox4(mRay.mOrigin, mInvDirection, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ);
		}

		/// <summary>
		/// Test the ray against a single subshape
		/// </summary>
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

		// PORT-TODO(type): C++ reference to a struct kind; a C# struct cannot hold a reference, so this is a copy
		public RayInvDirection		mInvDirection;
		// PORT-TODO(type): C++ reference to a struct kind; a C# struct cannot hold a reference, so this is a copy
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
		public CollidePointVisitor(Vec3Arg inPoint, CompoundShape inShape, in SubShapeIDCreator inSubShapeIDCreator, CollidePointCollector ioCollector, ShapeFilter inShapeFilter)
		{
			mPoint = inPoint;
			mSubShapeIDCreator = inSubShapeIDCreator;
			mCollector = ioCollector;
			mSubShapeBits = inShape.GetSubShapeIDBits();
			mShapeFilter = inShapeFilter;
		}

		/// <summary>
		/// Returns true when collision detection should abort because it's not possible to find a better hit
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mCollector.ShouldEarlyOut();
		}

		/// <summary>
		/// Test if point overlaps with 4 boxes, returns true for the ones that do
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBounds(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ)
		{
			return AABox4VsPoint(mPoint, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ);
		}

		/// <summary>
		/// Test the point against a single subshape
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitShape(in SubShape inSubShape, uint32 inSubShapeIndex)
		{
			// Create ID for sub shape
			SubShapeIDCreator shape2_sub_shape_id = mSubShapeIDCreator.PushID(inSubShapeIndex, mSubShapeBits);

			// Transform the point
			Mat44 transform = Mat44.sInverseRotationTranslation(inSubShape.GetRotation(), inSubShape.GetPositionCOM());
			inSubShape.mShape.CollidePoint(transform * mPoint, shape2_sub_shape_id, mCollector, mShapeFilter);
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
		public CastShapeVisitor(in ShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, CompoundShape inShape, Vec3Arg inScale, ShapeFilter inShapeFilter, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, CastShapeCollector ioCollector)
		{
			mBoxCenter = inShapeCast.mShapeWorldBounds.GetCenter();
			mBoxExtent = inShapeCast.mShapeWorldBounds.GetExtent() + Vec3.sReplicate(inShapeCastSettings.mExtraConvexRadius);
			mScale = inScale;
			mShapeCast = inShapeCast;
			mShapeCastSettings = inShapeCastSettings;
			mShapeFilter = inShapeFilter;
			mCollector = ioCollector;
			mCenterOfMassTransform2 = inCenterOfMassTransform2;
			mSubShapeIDCreator1 = inSubShapeIDCreator1;
			mSubShapeIDCreator2 = inSubShapeIDCreator2;
			mSubShapeBits = inShape.GetSubShapeIDBits();

			// Determine ray properties of cast
			mInvDirection.Set(inShapeCast.mDirection);
		}

		/// <summary>
		/// Returns true when collision detection should abort because it's not possible to find a better hit
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mCollector.ShouldEarlyOut();
		}

		/// <summary>
		/// Tests the shape cast against 4 bounding boxes, returns the distance along the shape cast where the shape first enters the bounding box
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly Vec4 TestBounds(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ)
		{
			// Scale the bounding boxes
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mScale, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Enlarge them by the casted shape's box extents
			AABox4EnlargeWithExtent(mBoxExtent, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Test ray against the bounding boxes
			return RayAABox4(mBoxCenter, mInvDirection, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);
		}

		/// <summary>
		/// Test the cast shape against a single subshape
		/// </summary>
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

		// PORT-TODO(type): C++ reference to a struct kind; a C# struct cannot hold a reference, so this is a copy
		public RayInvDirection				mInvDirection;
		public Vec3							mBoxCenter;
		public Vec3							mBoxExtent;
		public Vec3							mScale;
		// PORT-TODO(type): C++ reference to a struct kind; a C# struct cannot hold a reference, so this is a copy
		public ShapeCast					mShapeCast;
		// PORT-TODO(type): C++ reference to a struct kind; a C# struct cannot hold a reference, so this is a copy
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
		public CollectTransformedShapesVisitor(in AABox inBox, CompoundShape inShape, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale, in SubShapeIDCreator inSubShapeIDCreator, TransformedShapeCollector ioCollector, ShapeFilter inShapeFilter)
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

		/// <summary>
		/// Returns true when collision detection should abort because it's not possible to find a better hit
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mCollector.ShouldEarlyOut();
		}

		/// <summary>
		/// Tests 4 bounding boxes against the query box, returns true for the ones that collide
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBounds(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ)
		{
			// Scale the bounding boxes of this node
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mScale, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Test which nodes collide
			return AABox4VsBox(mLocalBox, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);
		}

		/// <summary>
		/// Collect the transformed sub shapes for a single subshape
		/// </summary>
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

		public AABox						mBox;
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
		public CollideCompoundVsShapeVisitor(CompoundShape inShape1, Shape inShape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, in CollideShapeSettings inCollideShapeSettings, CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
		{
			mCollideShapeSettings = inCollideShapeSettings;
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

		/// <summary>
		/// Returns true when collision detection should abort because it's not possible to find a better hit
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mCollector.ShouldEarlyOut();
		}

		/// <summary>
		/// Tests the bounds of shape 2 vs 4 bounding boxes, returns true for the ones that intersect
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBounds(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ)
		{
			// Scale the bounding boxes
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mScale1, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Test which boxes collide
			return AABox4VsBox(mBoundsOf2InSpaceOf1, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);
		}

		/// <summary>
		/// Test the shape against a single subshape
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitShape(in SubShape inSubShape, uint32 inSubShapeIndex)
		{
			// Get world transform of 1
			Mat44 transform1 = mTransform1 * inSubShape.GetLocalTransformNoScale(mScale1);

			// Create ID for sub shape
			SubShapeIDCreator shape1_sub_shape_id = mSubShapeIDCreator1.PushID(inSubShapeIndex, mSubShapeBits);

			CollisionDispatch.sCollideShapeVsShape(inSubShape.mShape, mShape2, inSubShape.TransformScale(mScale1), mScale2, transform1, mTransform2, shape1_sub_shape_id, mSubShapeIDCreator2, mCollideShapeSettings, mCollector, mShapeFilter);
		}

		// PORT-TODO(type): C++ reference to a struct kind; a C# struct cannot hold a reference, so this is a copy
		public CollideShapeSettings			mCollideShapeSettings;
		public CollideShapeCollector		mCollector;
		public Shape						mShape2;
		public Vec3							mScale1;
		public Vec3							mScale2;
		public Mat44						mTransform1;
		public Mat44						mTransform2;
		public AABox						mBoundsOf2InSpaceOf1;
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
		public CollideShapeVsCompoundVisitor(Shape inShape1, CompoundShape inShape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, in CollideShapeSettings inCollideShapeSettings, CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
		{
			mCollideShapeSettings = inCollideShapeSettings;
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

		/// <summary>
		/// Returns true when collision detection should abort because it's not possible to find a better hit
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mCollector.ShouldEarlyOut();
		}

		/// <summary>
		/// Tests the bounds of shape 1 vs 4 bounding boxes, returns true for the ones that intersect
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBounds(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ)
		{
			// Scale the bounding boxes
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mScale2, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Test which bounding boxes collide
			return AABox4VsBox(mBoundsOf1InSpaceOf2, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);
		}

		/// <summary>
		/// Test the shape against a single subshape
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitShape(in SubShape inSubShape, uint32 inSubShapeIndex)
		{
			// Create ID for sub shape
			SubShapeIDCreator shape2_sub_shape_id = mSubShapeIDCreator2.PushID(inSubShapeIndex, mSubShapeBits);

			// Get world transform of 2
			Mat44 transform2 = mTransform2 * inSubShape.GetLocalTransformNoScale(mScale2);

			CollisionDispatch.sCollideShapeVsShape(mShape1, inSubShape.mShape, mScale1, inSubShape.TransformScale(mScale2), mTransform1, transform2, mSubShapeIDCreator1, shape2_sub_shape_id, mCollideShapeSettings, mCollector, mShapeFilter);
		}

		// PORT-TODO(type): C++ reference to a struct kind; a C# struct cannot hold a reference, so this is a copy
		public CollideShapeSettings			mCollideShapeSettings;
		public CollideShapeCollector		mCollector;
		public Shape						mShape1;
		public Vec3							mScale1;
		public Vec3							mScale2;
		public Mat44						mTransform1;
		public Mat44						mTransform2;
		public AABox						mBoundsOf1InSpaceOf2;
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
		public GetIntersectingSubShapesVisitor(in BoxType inBox, uint[] outSubShapeIndices, int inMaxSubShapeIndices)
		{
			mBox = inBox;
			mSubShapeIndices = outSubShapeIndices;
			mMaxSubShapeIndices = inMaxSubShapeIndices;
		}

		public GetIntersectingSubShapesVisitor()
		{
		}

		/// <summary>
		/// Returns true when collision detection should abort because the buffer is full
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mNumResults >= mMaxSubShapeIndices;
		}

		/// <summary>
		/// Tests the box vs 4 bounding boxes, returns true for the ones that intersect
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly UVec4 TestBounds(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ)
		{
			// Test which bounding boxes collide
			return AABox4VsBox(mBox, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ);
		}

		/// <summary>
		/// Records a hit
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitShape(in SubShape inSubShape, uint32 inSubShapeIndex)
		{
			JPH.Assert(mNumResults < mMaxSubShapeIndices);
			mSubShapeIndices[mSubShapeIndexOffset++] = inSubShapeIndex;
			mNumResults++;
		}

		/// <summary>
		/// Get the number of indices that were found
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int GetNumResults()
		{
			return mNumResults;
		}

		private BoxType				mBox;
		// PORT-TODO(memory): C++ pointer advanced by each write; the struct keeps the owning array plus an offset, as the type map gives for an escaping pointer
		private uint[]				mSubShapeIndices;
		private int					mSubShapeIndexOffset;
		private int					mMaxSubShapeIndices;
		private int					mNumResults = 0;
	}
}
