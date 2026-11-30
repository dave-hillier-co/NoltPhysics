// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2025 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public static partial class JPH
{
	// Shared by CollideShapeVsShapePerLeaf_MyCollector and CollideShapeVsShapePerLeaf, which both read it
	private const uint cMaxLocalLeafShapes = 32;

	// Tracks information we need about a leaf shape
	private struct CollideShapeVsShapePerLeaf_LeafShape
	{
		public AABox mBounds = new();
		public Mat44 mCenterOfMassTransform;
		public Vec3 mScale;
		public Shape mShape;
		public SubShapeIDCreator mSubShapeIDCreator;

		public CollideShapeVsShapePerLeaf_LeafShape(in AABox bounds, Mat44Arg centerOfMassTransform, Vec3Arg scale, Shape shape, in SubShapeIDCreator subShapeIDCreator)
		{
			mBounds = bounds;
			mCenterOfMassTransform = centerOfMassTransform;
			mScale = scale;
			mShape = shape;
			mSubShapeIDCreator = subShapeIDCreator;
		}
	}

	// A collector that stores the information we need from a leaf shape in an array that is usually on the stack but can fall back to the heap if needed
	private class CollideShapeVsShapePerLeaf_MyCollector : TransformedShapeCollector
	{
		public CollideShapeVsShapePerLeaf_MyCollector()
		{
			mHits.EnsureCapacity((int)cMaxLocalLeafShapes);
		}

		public override void AddHit(in TransformedShape shape) => mHits.Add(new CollideShapeVsShapePerLeaf_LeafShape(shape.GetWorldSpaceBounds(), shape.GetCenterOfMassTransform().ToMat44(), shape.GetShapeScale(), shape.mShape, shape.mSubShapeIDCreator));

		public List<CollideShapeVsShapePerLeaf_LeafShape> mHits = new();
	}

	/// <summary>
	/// Collide 2 shapes and returns at most 1 hit per leaf shape pairs that overlapping. This can be used when not all contacts between the shapes are needed.
	/// E.g. when testing a compound with 2 MeshShapes A and B against a compound with 2 SphereShapes C and D, then at most you'll get 4 collisions: AC, AD, BC, BD.
	/// The default CollisionDispatch::sCollideShapeVsShape function would return all intersecting triangles in A against C, all in B against C etc.
	/// @param inShape1 The first shape
	/// @param inShape2 The second shape
	/// @param inScale1 Local space scale of shape 1 (scales relative to its center of mass)
	/// @param inScale2 Local space scale of shape 2 (scales relative to its center of mass)
	/// @param inCenterOfMassTransform1 Transform to transform center of mass of shape 1 into world space
	/// @param inCenterOfMassTransform2 Transform to transform center of mass of shape 2 into world space
	/// @param inSubShapeIDCreator1 Class that tracks the current sub shape ID for shape 1
	/// @param inSubShapeIDCreator2 Class that tracks the current sub shape ID for shape 2
	/// @param inCollideShapeSettings Options for the CollideShape test
	/// @param ioCollector The collector that receives the results.
	/// @param inShapeFilter allows selectively disabling collisions between pairs of (sub) shapes.
	/// @tparam LeafCollector The type of the collector that will be used to collect hits between leaf pairs. Must be either AnyHitCollisionCollector&lt;CollideShapeCollector&gt; to get any hit (cheapest) or ClosestHitCollisionCollector&lt;CollideShapeCollector&gt; to get the deepest hit (more expensive).
	/// </summary>
	public static void CollideShapeVsShapePerLeaf<LeafCollector>(Shape shape1, Shape shape2, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector ioCollector, ShapeFilter shapeFilter = null) where LeafCollector : CollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>, new()
	{
		shapeFilter ??= new ShapeFilter();

		// Get bounds of both shapes
		AABox bounds1 = shape1.GetWorldSpaceBounds(centerOfMassTransform1, scale1);
		AABox bounds2 = shape2.GetWorldSpaceBounds(centerOfMassTransform2, scale2);

		// Get leaf shapes that overlap with the bounds of the other shape
		CollideShapeVsShapePerLeaf_MyCollector leaf_shapes1 = new();
		CollideShapeVsShapePerLeaf_MyCollector leaf_shapes2 = new();
		shape1.CollectTransformedShapes(bounds2, centerOfMassTransform1.GetTranslation(), centerOfMassTransform1.GetQuaternion(), scale1, subShapeIDCreator1, leaf_shapes1, shapeFilter);
		shape2.CollectTransformedShapes(bounds1, centerOfMassTransform2.GetTranslation(), centerOfMassTransform2.GetQuaternion(), scale2, subShapeIDCreator2, leaf_shapes2, shapeFilter);

		// Now test each leaf shape against each other leaf
		foreach (CollideShapeVsShapePerLeaf_LeafShape leaf1 in leaf_shapes1.mHits)
			foreach (CollideShapeVsShapePerLeaf_LeafShape leaf2 in leaf_shapes2.mHits)
				if (leaf1.mBounds.Overlaps(leaf2.mBounds))
				{
					// Use the leaf collector to collect max 1 hit for this pair and pass it on to ioCollector
					LeafCollector collector = new();
					CollisionDispatch.sCollideShapeVsShape(leaf1.mShape, leaf2.mShape, leaf1.mScale, leaf2.mScale, leaf1.mCenterOfMassTransform, leaf2.mCenterOfMassTransform, leaf1.mSubShapeIDCreator, leaf2.mSubShapeIDCreator, collideShapeSettings, collector, shapeFilter);
					// HadHit and mHit are declared separately on AnyHitCollisionCollector and ClosestHitCollisionCollector, which share no base declaring them
					if (collector is AnyHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> any_hit)
					{
						if (any_hit.HadHit())
							ioCollector.AddHit(any_hit.mHit);
					}
					else if (collector is ClosestHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> closest_hit)
					{
						if (closest_hit.HadHit())
							ioCollector.AddHit(closest_hit.mHit);
					}
				}
	}
}
