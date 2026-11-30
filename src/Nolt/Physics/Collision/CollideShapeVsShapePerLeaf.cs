// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2025 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public static partial class JPH
{
	// Shared by CollideShapeVsShapePerLeaf_MyCollector and CollideShapeVsShapePerLeaf, which both read it
	private const uint MaxLocalLeafShapes = 32;

	// Tracks information we need about a leaf shape
	private struct CollideShapeVsShapePerLeaf_LeafShape
	{
		public AABox Bounds = new();
		public Mat44 CenterOfMassTransform;
		public Vec3 Scale;
		public Shape Shape;
		public SubShapeIDCreator SubShapeIDCreator;

		public CollideShapeVsShapePerLeaf_LeafShape(in AABox bounds, Mat44 centerOfMassTransform, Vec3 scale, Shape shape, in SubShapeIDCreator subShapeIDCreator)
		{
			Bounds = bounds;
			CenterOfMassTransform = centerOfMassTransform;
			Scale = scale;
			Shape = shape;
			SubShapeIDCreator = subShapeIDCreator;
		}
	}

	// A collector that stores the information we need from a leaf shape in an array that is usually on the stack but can fall back to the heap if needed
	private class CollideShapeVsShapePerLeaf_MyCollector : TransformedShapeCollector
	{
		public CollideShapeVsShapePerLeaf_MyCollector()
		{
			Hits.EnsureCapacity((int)MaxLocalLeafShapes);
		}

		public override void AddHit(in TransformedShape shape) => Hits.Add(new CollideShapeVsShapePerLeaf_LeafShape(shape.GetWorldSpaceBounds(), shape.GetCenterOfMassTransform().ToMat44(), shape.GetShapeScale(), shape.Shape, shape.SubShapeIDCreator));

		public List<CollideShapeVsShapePerLeaf_LeafShape> Hits = new();
	}

	/// <summary>
	/// Collide 2 shapes and returns at most 1 hit per leaf shape pairs that overlapping. This can be used when not all contacts between the shapes are needed.
	/// E.g. when testing a compound with 2 MeshShapes A and B against a compound with 2 SphereShapes C and D, then at most you'll get 4 collisions: AC, AD, BC, BD.
	/// The default CollisionDispatch.CollideShapeVsShape function would return all intersecting triangles in A against C, all in B against C etc.
	/// @tparam LeafCollector The type of the collector that will be used to collect hits between leaf pairs. Must be either AnyHitCollisionCollector&lt;CollideShapeCollector&gt; to get any hit (cheapest) or ClosestHitCollisionCollector&lt;CollideShapeCollector&gt; to get the deepest hit (more expensive).
	/// </summary>
	/// <param name="shape1">The first shape</param>
	/// <param name="shape2">The second shape</param>
	/// <param name="scale1">Local space scale of shape 1 (scales relative to its center of mass)</param>
	/// <param name="scale2">Local space scale of shape 2 (scales relative to its center of mass)</param>
	/// <param name="centerOfMassTransform1">Transform to transform center of mass of shape 1 into world space</param>
	/// <param name="centerOfMassTransform2">Transform to transform center of mass of shape 2 into world space</param>
	/// <param name="subShapeIDCreator1">Class that tracks the current sub shape ID for shape 1</param>
	/// <param name="subShapeIDCreator2">Class that tracks the current sub shape ID for shape 2</param>
	/// <param name="collideShapeSettings">Options for the CollideShape test</param>
	/// <param name="ioCollector">The collector that receives the results.</param>
	/// <param name="shapeFilter">allows selectively disabling collisions between pairs of (sub) shapes.</param>
	public static void CollideShapeVsShapePerLeaf<LeafCollector>(Shape shape1, Shape shape2, Vec3 scale1, Vec3 scale2, Mat44 centerOfMassTransform1, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector ioCollector, ShapeFilter shapeFilter = null) where LeafCollector : CollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>, new()
	{
		shapeFilter ??= new ShapeFilter();

		// Get bounds of both shapes
		AABox bounds1 = shape1.GetWorldSpaceBounds(centerOfMassTransform1, scale1);
		AABox bounds2 = shape2.GetWorldSpaceBounds(centerOfMassTransform2, scale2);

		// Get leaf shapes that overlap with the bounds of the other shape
		CollideShapeVsShapePerLeaf_MyCollector leafShapes1 = new();
		CollideShapeVsShapePerLeaf_MyCollector leafShapes2 = new();
		shape1.CollectTransformedShapes(bounds2, centerOfMassTransform1.GetTranslation(), centerOfMassTransform1.GetQuaternion(), scale1, subShapeIDCreator1, leafShapes1, shapeFilter);
		shape2.CollectTransformedShapes(bounds1, centerOfMassTransform2.GetTranslation(), centerOfMassTransform2.GetQuaternion(), scale2, subShapeIDCreator2, leafShapes2, shapeFilter);

		// Now test each leaf shape against each other leaf
		foreach (CollideShapeVsShapePerLeaf_LeafShape leaf1 in leafShapes1.Hits)
			foreach (CollideShapeVsShapePerLeaf_LeafShape leaf2 in leafShapes2.Hits)
				if (leaf1.Bounds.Overlaps(leaf2.Bounds))
				{
					// Use the leaf collector to collect max 1 hit for this pair and pass it on to ioCollector
					LeafCollector collector = new();
					CollisionDispatch.CollideShapeVsShape(leaf1.Shape, leaf2.Shape, leaf1.Scale, leaf2.Scale, leaf1.CenterOfMassTransform, leaf2.CenterOfMassTransform, leaf1.SubShapeIDCreator, leaf2.SubShapeIDCreator, collideShapeSettings, collector, shapeFilter);
					// HadHit and Hit are declared separately on AnyHitCollisionCollector and ClosestHitCollisionCollector, which share no base declaring them
					if (collector is AnyHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> anyHit)
					{
						if (anyHit.HadHit())
							ioCollector.AddHit(anyHit.Hit);
					}
					else if (collector is ClosestHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> closestHit)
					{
						if (closestHit.HadHit())
							ioCollector.AddHit(closestHit.Hit);
					}
				}
	}
}
