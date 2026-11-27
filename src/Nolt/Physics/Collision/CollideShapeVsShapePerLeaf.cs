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
		public AABox mBounds = new AABox();
		public Mat44 mCenterOfMassTransform;
		public Vec3 mScale;
		public Shape mShape;
		public SubShapeIDCreator mSubShapeIDCreator;

		public CollideShapeVsShapePerLeaf_LeafShape(in AABox inBounds, Mat44Arg inCenterOfMassTransform, Vec3Arg inScale, Shape inShape, in SubShapeIDCreator inSubShapeIDCreator)
		{
			mBounds = inBounds;
			mCenterOfMassTransform = inCenterOfMassTransform;
			mScale = inScale;
			mShape = inShape;
			mSubShapeIDCreator = inSubShapeIDCreator;
		}
	}

	// A collector that stores the information we need from a leaf shape in an array that is usually on the stack but can fall back to the heap if needed
	private class CollideShapeVsShapePerLeaf_MyCollector : TransformedShapeCollector
	{
		public CollideShapeVsShapePerLeaf_MyCollector()
		{
			mHits.EnsureCapacity((int)cMaxLocalLeafShapes);
		}

		public override void AddHit(in TransformedShape inShape)
		{
			mHits.Add(new CollideShapeVsShapePerLeaf_LeafShape(inShape.GetWorldSpaceBounds(), inShape.GetCenterOfMassTransform().ToMat44(), inShape.GetShapeScale(), inShape.mShape, inShape.mSubShapeIDCreator));
		}

		public List<CollideShapeVsShapePerLeaf_LeafShape> mHits = new List<CollideShapeVsShapePerLeaf_LeafShape>();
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
	public static void CollideShapeVsShapePerLeaf<LeafCollector>(Shape inShape1, Shape inShape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, in CollideShapeSettings inCollideShapeSettings, CollideShapeCollector ioCollector, ShapeFilter inShapeFilter = null) where LeafCollector : CollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>, new()
	{
		inShapeFilter ??= new ShapeFilter();

		// Get bounds of both shapes
		AABox bounds1 = inShape1.GetWorldSpaceBounds(inCenterOfMassTransform1, inScale1);
		AABox bounds2 = inShape2.GetWorldSpaceBounds(inCenterOfMassTransform2, inScale2);

		// Get leaf shapes that overlap with the bounds of the other shape
		CollideShapeVsShapePerLeaf_MyCollector leaf_shapes1 = new CollideShapeVsShapePerLeaf_MyCollector();
		CollideShapeVsShapePerLeaf_MyCollector leaf_shapes2 = new CollideShapeVsShapePerLeaf_MyCollector();
		inShape1.CollectTransformedShapes(bounds2, inCenterOfMassTransform1.GetTranslation(), inCenterOfMassTransform1.GetQuaternion(), inScale1, inSubShapeIDCreator1, leaf_shapes1, inShapeFilter);
		inShape2.CollectTransformedShapes(bounds1, inCenterOfMassTransform2.GetTranslation(), inCenterOfMassTransform2.GetQuaternion(), inScale2, inSubShapeIDCreator2, leaf_shapes2, inShapeFilter);

		// Now test each leaf shape against each other leaf
		foreach (CollideShapeVsShapePerLeaf_LeafShape leaf1 in leaf_shapes1.mHits)
			foreach (CollideShapeVsShapePerLeaf_LeafShape leaf2 in leaf_shapes2.mHits)
				if (leaf1.mBounds.Overlaps(leaf2.mBounds))
				{
					// Use the leaf collector to collect max 1 hit for this pair and pass it on to ioCollector
					LeafCollector collector = new LeafCollector();
					CollisionDispatch.sCollideShapeVsShape(leaf1.mShape, leaf2.mShape, leaf1.mScale, leaf2.mScale, leaf1.mCenterOfMassTransform, leaf2.mCenterOfMassTransform, leaf1.mSubShapeIDCreator, leaf2.mSubShapeIDCreator, inCollideShapeSettings, collector, inShapeFilter);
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
