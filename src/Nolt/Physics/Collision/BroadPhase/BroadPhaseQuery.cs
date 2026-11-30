// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Various collector configurations
// using RayCastBodyCollector = CollisionCollector<BroadPhaseCastResult, CollisionCollectorTraitsCastRay>;
// using CastShapeBodyCollector = CollisionCollector<BroadPhaseCastResult, CollisionCollectorTraitsCastShape>;
// using CollideShapeBodyCollector = CollisionCollector<BodyID, CollisionCollectorTraitsCollideShape>;

/// <summary>
/// Interface to the broadphase that can perform collision queries. These queries will only test the bounding box of the body to quickly determine a potential set of colliding bodies.
/// The shapes of the bodies are not tested, if you want this then you should use the NarrowPhaseQuery interface.
/// </summary>
public abstract class BroadPhaseQuery
{
	// Virtual destructor

	/// <summary>
	/// Cast a ray and add any hits to ioCollector
	/// </summary>
	public abstract void CastRay(in RayCast ray, RayCastBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter = null, ObjectLayerFilter objectLayerFilter = null);

	/// <summary>
	/// Get bodies intersecting with inBox and any hits to ioCollector
	/// </summary>
	public abstract void CollideAABox(in AABox box, CollideShapeBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter = null, ObjectLayerFilter objectLayerFilter = null);

	/// <summary>
	/// Get bodies intersecting with a sphere and any hits to ioCollector
	/// </summary>
	public abstract void CollideSphere(Vec3Arg center, float radius, CollideShapeBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter = null, ObjectLayerFilter objectLayerFilter = null);

	/// <summary>
	/// Get bodies intersecting with a point and any hits to ioCollector
	/// </summary>
	public abstract void CollidePoint(Vec3Arg point, CollideShapeBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter = null, ObjectLayerFilter objectLayerFilter = null);

	/// <summary>
	/// Get bodies intersecting with an oriented box and any hits to ioCollector
	/// </summary>
	public abstract void CollideOrientedBox(in OrientedBox box, CollideShapeBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter = null, ObjectLayerFilter objectLayerFilter = null);

	/// <summary>
	/// Cast a box and add any hits to ioCollector
	/// </summary>
	public abstract void CastAABox(in AABoxCast box, CastShapeBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter = null, ObjectLayerFilter objectLayerFilter = null);

	/// <summary>
	/// Get the bounding box of all objects in the broadphase
	/// </summary>
	public abstract AABox GetBounds();
}
