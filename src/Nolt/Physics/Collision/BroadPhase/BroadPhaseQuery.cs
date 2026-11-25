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
	public abstract void CastRay(in RayCast inRay, RayCastBodyCollector ioCollector, BroadPhaseLayerFilter inBroadPhaseLayerFilter = null, ObjectLayerFilter inObjectLayerFilter = null);

	/// <summary>
	/// Get bodies intersecting with inBox and any hits to ioCollector
	/// </summary>
	public abstract void CollideAABox(in AABox inBox, CollideShapeBodyCollector ioCollector, BroadPhaseLayerFilter inBroadPhaseLayerFilter = null, ObjectLayerFilter inObjectLayerFilter = null);

	/// <summary>
	/// Get bodies intersecting with a sphere and any hits to ioCollector
	/// </summary>
	public abstract void CollideSphere(Vec3Arg inCenter, float inRadius, CollideShapeBodyCollector ioCollector, BroadPhaseLayerFilter inBroadPhaseLayerFilter = null, ObjectLayerFilter inObjectLayerFilter = null);

	/// <summary>
	/// Get bodies intersecting with a point and any hits to ioCollector
	/// </summary>
	public abstract void CollidePoint(Vec3Arg inPoint, CollideShapeBodyCollector ioCollector, BroadPhaseLayerFilter inBroadPhaseLayerFilter = null, ObjectLayerFilter inObjectLayerFilter = null);

	/// <summary>
	/// Get bodies intersecting with an oriented box and any hits to ioCollector
	/// </summary>
	public abstract void CollideOrientedBox(in OrientedBox inBox, CollideShapeBodyCollector ioCollector, BroadPhaseLayerFilter inBroadPhaseLayerFilter = null, ObjectLayerFilter inObjectLayerFilter = null);

	/// <summary>
	/// Cast a box and add any hits to ioCollector
	/// </summary>
	public abstract void CastAABox(in AABoxCast inBox, CastShapeBodyCollector ioCollector, BroadPhaseLayerFilter inBroadPhaseLayerFilter = null, ObjectLayerFilter inObjectLayerFilter = null);

	/// <summary>
	/// Get the bounding box of all objects in the broadphase
	/// </summary>
	public abstract AABox GetBounds();
}
