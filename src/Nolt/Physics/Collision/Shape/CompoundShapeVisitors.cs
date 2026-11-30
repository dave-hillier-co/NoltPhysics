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
			Ray = ray;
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

		public RayInvDirection		InvDirection;
		public RayCast				Ray;
		public ref RayCastResult	Hit;
		public SubShapeIDCreator	SubShapeIDCreator;
		public uint					SubShapeBits;
		public bool					ReturnValue = false;
	}

	/// <summary>
	/// Visitor that casts a ray against the sub shapes of a compound shape and forwards hits to a collector
	/// </summary>
	public struct CastRayVisitorCollector
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CastRayVisitorCollector(in RayCast ray, in RayCastSettings rayCastSettings, CompoundShape shape, in SubShapeIDCreator subShapeIDCreator, CastRayCollector collector, ShapeFilter shapeFilter)
		{
			Ray = ray;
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
		public readonly void VisitShape(in SubShape subShape, uint subShapeIndex)
		{
			// Create ID for sub shape
			SubShapeIDCreator shape2SubShapeId = SubShapeIDCreator.PushID(subShapeIndex, SubShapeBits);

			// Transform the ray
			Mat44 transform = Mat44.InverseRotationTranslation(subShape.GetRotation(), subShape.GetPositionCOM());
			RayCast ray = Ray.Transformed(transform);
			subShape.Shape.CastRay(ray, RayCastSettings, shape2SubShapeId, Collector, ShapeFilter);
		}

		public RayInvDirection		InvDirection;
		public RayCast				Ray;
		public CastRayCollector		Collector;
		public SubShapeIDCreator	SubShapeIDCreator;
		public uint					SubShapeBits;
		public RayCastSettings		RayCastSettings;
		public ShapeFilter			ShapeFilter;
	}

	/// <summary>
	/// Visitor that collides a point against the sub shapes of a compound shape
	/// </summary>
	public struct CollidePointVisitor
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CollidePointVisitor(Vec3 point, CompoundShape shape, in SubShapeIDCreator subShapeIDCreator, CollidePointCollector collector, ShapeFilter shapeFilter)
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
		public readonly void VisitShape(in SubShape subShape, uint subShapeIndex)
		{
			// Create ID for sub shape
			SubShapeIDCreator shape2SubShapeId = SubShapeIDCreator.PushID(subShapeIndex, SubShapeBits);

			// Transform the point
			Mat44 transform = Mat44.InverseRotationTranslation(subShape.GetRotation(), subShape.GetPositionCOM());
			subShape.Shape.CollidePoint(transform * Point, shape2SubShapeId, Collector, ShapeFilter);
		}

		public Vec3					Point;
		public SubShapeIDCreator	SubShapeIDCreator;
		public CollidePointCollector Collector;
		public uint					SubShapeBits;
		public ShapeFilter			ShapeFilter;
	}

	/// <summary>
	/// Visitor that casts a shape against the sub shapes of a compound shape
	/// </summary>
	public struct CastShapeVisitor
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CastShapeVisitor(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, CompoundShape shape, Vec3 scale, ShapeFilter shapeFilter, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
		{
			BoxCenter = shapeCast.ShapeWorldBounds.GetCenter();
			BoxExtent = shapeCast.ShapeWorldBounds.GetExtent() + Vec3.Replicate(shapeCastSettings.ExtraConvexRadius);
			Scale = scale;
			ShapeCast = shapeCast;
			ShapeCastSettings = shapeCastSettings;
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

		public RayInvDirection				InvDirection;
		public Vec3							BoxCenter;
		public Vec3							BoxExtent;
		public Vec3							Scale;
		public ShapeCast					ShapeCast;
		public ShapeCastSettings			ShapeCastSettings;
		public ShapeFilter					ShapeFilter;
		public CastShapeCollector			Collector;
		public Mat44						CenterOfMassTransform2;
		public SubShapeIDCreator			SubShapeIDCreator1;
		public SubShapeIDCreator			SubShapeIDCreator2;
		public uint							SubShapeBits;
	}

	/// <summary>
	/// Visitor that collects the transformed shapes of a compound shape that overlap a box
	/// </summary>
	public struct CollectTransformedShapesVisitor
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CollectTransformedShapesVisitor(in AABox box, CompoundShape shape, Vec3 positionCOM, Quat rotation, Vec3 scale, in SubShapeIDCreator subShapeIDCreator, TransformedShapeCollector collector, ShapeFilter shapeFilter)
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

		public AABox						Box = new();
		public OrientedBox					LocalBox;
		public Vec3							PositionCOM;
		public Quat							Rotation;
		public Vec3							Scale;
		public SubShapeIDCreator			SubShapeIDCreator;
		public TransformedShapeCollector	Collector;
		public uint							SubShapeBits;
		public ShapeFilter					ShapeFilter;
	}

	/// <summary>
	/// Visitor that collides a compound shape (shape 1) against a single shape (shape 2)
	/// </summary>
	public struct CollideCompoundVsShapeVisitor
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CollideCompoundVsShapeVisitor(CompoundShape shape1, Shape shape2, Vec3 scale1, Vec3 scale2, Mat44 centerOfMassTransform1, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
		{
			CollideShapeSettings = collideShapeSettings;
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
		public readonly void VisitShape(in SubShape subShape, uint subShapeIndex)
		{
			// Get world transform of 1
			Mat44 transform1 = Transform1 * subShape.GetLocalTransformNoScale(Scale1);

			// Create ID for sub shape
			SubShapeIDCreator shape1SubShapeId = SubShapeIDCreator1.PushID(subShapeIndex, SubShapeBits);

			CollisionDispatch.CollideShapeVsShape(subShape.Shape, Shape2, subShape.TransformScale(Scale1), Scale2, transform1, Transform2, shape1SubShapeId, SubShapeIDCreator2, CollideShapeSettings, Collector, ShapeFilter);
		}

		public CollideShapeSettings			CollideShapeSettings;
		public CollideShapeCollector		Collector;
		public Shape						Shape2;
		public Vec3							Scale1;
		public Vec3							Scale2;
		public Mat44						Transform1;
		public Mat44						Transform2;
		public AABox						BoundsOf2InSpaceOf1 = new();
		public SubShapeIDCreator			SubShapeIDCreator1;
		public SubShapeIDCreator			SubShapeIDCreator2;
		public uint							SubShapeBits;
		public ShapeFilter					ShapeFilter;
	}

	/// <summary>
	/// Visitor that collides a shape (shape 1) against a compound shape (shape 2)
	/// </summary>
	public struct CollideShapeVsCompoundVisitor
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CollideShapeVsCompoundVisitor(Shape shape1, CompoundShape shape2, Vec3 scale1, Vec3 scale2, Mat44 centerOfMassTransform1, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
		{
			CollideShapeSettings = collideShapeSettings;
			Collector = collector;
			Shape1 = shape1;
			Scale1 = scale1;
			Scale2 = scale2;
			Transform1 = centerOfMassTransform1;
			Transform2 = centerOfMassTransform2;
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
		public readonly void VisitShape(in SubShape subShape, uint subShapeIndex)
		{
			// Create ID for sub shape
			SubShapeIDCreator shape2SubShapeId = SubShapeIDCreator2.PushID(subShapeIndex, SubShapeBits);

			// Get world transform of 2
			Mat44 transform2 = Transform2 * subShape.GetLocalTransformNoScale(Scale2);

			CollisionDispatch.CollideShapeVsShape(Shape1, subShape.Shape, Scale1, subShape.TransformScale(Scale2), Transform1, transform2, SubShapeIDCreator1, shape2SubShapeId, CollideShapeSettings, Collector, ShapeFilter);
		}

		public CollideShapeSettings			CollideShapeSettings;
		public CollideShapeCollector		Collector;
		public Shape						Shape1;
		public Vec3							Scale1;
		public Vec3							Scale2;
		public Mat44						Transform1;
		public Mat44						Transform2;
		public AABox						BoundsOf1InSpaceOf2 = new();
		public SubShapeIDCreator			SubShapeIDCreator1;
		public SubShapeIDCreator			SubShapeIDCreator2;
		public uint							SubShapeBits;
		public ShapeFilter					ShapeFilter;
	}

	/// <summary>
	/// Visitor that records the indices of the sub shapes whose bounds intersect a box
	/// </summary>
	public struct GetIntersectingSubShapesVisitor<BoxType>
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public GetIntersectingSubShapesVisitor(in BoxType box, uint[] subShapeIndices, int maxSubShapeIndices)
		{
			_box = box;
			_subShapeIndices = subShapeIndices;
			_maxSubShapeIndices = maxSubShapeIndices;
		}

		public GetIntersectingSubShapesVisitor()
		{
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
			return AABox4VsBox(Unsafe.As<BoxType, OrientedBox>(ref Unsafe.AsRef(in _box)), boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);
		}

		/// <summary>
		/// Records a hit
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitShape(in SubShape subShape, uint subShapeIndex)
		{
			JPH.Assert(_numResults < _maxSubShapeIndices);
			_subShapeIndices[_subShapeIndexOffset++] = subShapeIndex;
			_numResults++;
		}

		/// <summary>
		/// Get the number of indices that were found
		/// </summary>
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int GetNumResults() => _numResults;

		private readonly BoxType				_box;
		private readonly uint[]				_subShapeIndices;
		private int					_subShapeIndexOffset;
		private readonly int					_maxSubShapeIndices;
		private int					_numResults = 0;
	}
}
