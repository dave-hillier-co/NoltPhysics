// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Various collector configurations

/// <summary>
/// Interface to the broadphase that can perform collision queries. These queries will only test the bounding box of the body to quickly determine a potential set of colliding bodies.
/// The shapes of the bodies are not tested, if you want this then you should use the NarrowPhaseQuery interface.
/// </summary>
public abstract class BroadPhaseQuery
{
	// Virtual destructor

	/// <summary>
	/// Cast a ray and add any hits to collector
	/// </summary>
	public abstract void CastRay(in RayCast ray, RayCastBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter);

	/// <summary>
	/// Get bodies intersecting with box and any hits to collector
	/// </summary>
	public abstract void CollideAABox(in AABox box, CollideShapeBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter);

	/// <summary>
	/// Get bodies intersecting with a sphere and any hits to collector
	/// </summary>
	public abstract void CollideSphere(Vec3 center, float radius, CollideShapeBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter);

	/// <summary>
	/// Get bodies intersecting with a point and any hits to collector
	/// </summary>
	public abstract void CollidePoint(Vec3 point, CollideShapeBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter);

	/// <summary>
	/// Get bodies intersecting with an oriented box and any hits to collector
	/// </summary>
	public abstract void CollideOrientedBox(in OrientedBox box, CollideShapeBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter);

	/// <summary>
	/// Cast a box and add any hits to collector
	/// </summary>
	public abstract void CastAABox(in AABoxCast box, CastShapeBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter, ObjectLayerFilter objectLayerFilter);

	/// <summary>
	/// Get the bounding box of all objects in the broadphase
	/// </summary>
	public abstract AABox GetBounds();

	// Port: the source's filter arguments default to filters that accept everything ({ }), a C# default can only be null
	public void CastRay(in RayCast ray, RayCastBodyCollector collector) => CastRay(ray, collector, sDefaultBroadPhaseLayerFilter, sDefaultObjectLayerFilter);
	public void CastRay(in RayCast ray, RayCastBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter) => CastRay(ray, collector, broadPhaseLayerFilter, sDefaultObjectLayerFilter);
	public void CollideAABox(in AABox box, CollideShapeBodyCollector collector) => CollideAABox(box, collector, sDefaultBroadPhaseLayerFilter, sDefaultObjectLayerFilter);
	public void CollideAABox(in AABox box, CollideShapeBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter) => CollideAABox(box, collector, broadPhaseLayerFilter, sDefaultObjectLayerFilter);
	public void CollideSphere(Vec3 center, float radius, CollideShapeBodyCollector collector) => CollideSphere(center, radius, collector, sDefaultBroadPhaseLayerFilter, sDefaultObjectLayerFilter);
	public void CollideSphere(Vec3 center, float radius, CollideShapeBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter) => CollideSphere(center, radius, collector, broadPhaseLayerFilter, sDefaultObjectLayerFilter);
	public void CollidePoint(Vec3 point, CollideShapeBodyCollector collector) => CollidePoint(point, collector, sDefaultBroadPhaseLayerFilter, sDefaultObjectLayerFilter);
	public void CollidePoint(Vec3 point, CollideShapeBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter) => CollidePoint(point, collector, broadPhaseLayerFilter, sDefaultObjectLayerFilter);
	public void CollideOrientedBox(in OrientedBox box, CollideShapeBodyCollector collector) => CollideOrientedBox(box, collector, sDefaultBroadPhaseLayerFilter, sDefaultObjectLayerFilter);
	public void CollideOrientedBox(in OrientedBox box, CollideShapeBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter) => CollideOrientedBox(box, collector, broadPhaseLayerFilter, sDefaultObjectLayerFilter);
	public void CastAABox(in AABoxCast box, CastShapeBodyCollector collector) => CastAABox(box, collector, sDefaultBroadPhaseLayerFilter, sDefaultObjectLayerFilter);
	public void CastAABox(in AABoxCast box, CastShapeBodyCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter) => CastAABox(box, collector, broadPhaseLayerFilter, sDefaultObjectLayerFilter);

	private static readonly BroadPhaseLayerFilter sDefaultBroadPhaseLayerFilter = new();
	private static readonly ObjectLayerFilter sDefaultObjectLayerFilter = new();
}
