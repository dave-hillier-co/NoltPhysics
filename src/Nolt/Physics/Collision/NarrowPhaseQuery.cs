// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Class that provides an interface for doing precise collision detection against the broad and then the narrow phase.
/// Unlike a BroadPhaseQuery, the NarrowPhaseQuery will test against shapes and will return collision information against triangles, spheres etc.
/// </summary>
public class NarrowPhaseQuery
{
	/// <summary>
	/// Initialize the interface (should only be called by PhysicsSystem)
	/// </summary>
	public void Init(BodyLockInterface bodyLockInterface, BroadPhaseQuery broadPhaseQuery)
	{
		_bodyLockInterface = bodyLockInterface;
		_broadPhaseQuery = broadPhaseQuery;
	}

	// Perf: the source passes default filters as temporaries on the stack; a new object per query was garbage on every call. The broad phase,
	// object layer and body defaults have no state and are shared; the shape filter's BodyID2 is written during a query, so it is per thread
	private static readonly BroadPhaseLayerFilter s_defaultBroadPhaseLayerFilter = new();
	private static readonly ObjectLayerFilter s_defaultObjectLayerFilter = new();
	private static readonly BodyFilter s_defaultBodyFilter = new();
	[ThreadStatic] private static ShapeFilter? t_defaultShapeFilter;
	[ThreadStatic] private static CollideShape_MyCollector? t_collideShapeCollector;
	[ThreadStatic] private static CastShape_MyCollector? t_castShapeCollector;

	private class CastRay_MyCollector : RayCastBodyCollector
	{
		public CastRay_MyCollector(in RRayCast ray, ref RayCastResult hit, BodyLockInterface bodyLockInterface, BodyFilter bodyFilter)
		{
			_ray = ray;
			Hit = hit;
			_bodyLockInterface = bodyLockInterface;
			_bodyFilter = bodyFilter;
			ResetEarlyOutFraction(hit.Fraction);
		}

		public override void AddHit(in BroadPhaseCastResult result)
		{
			JPH.Assert(result.Fraction < Hit.Fraction, "This hit should not have been passed on to the collector");

			// Only test shape if it passes the body filter
			if (_bodyFilter.ShouldCollide(result.BodyID))
			{
				// Lock the body
				using var @lock = new BodyLockRead(_bodyLockInterface, result.BodyID);
				if (@lock.SucceededAndIsInBroadPhase()) // Race condition: body could have been removed since it has been found in the broadphase, ensures body is in the broadphase while we call the callbacks
				{
					Body body = @lock.GetBody();

					// Check body filter again now that we've locked the body
					if (_bodyFilter.ShouldCollideLocked(body))
					{
						// Collect the transformed shape
						TransformedShape ts = body.GetTransformedShape();

						// Release the lock now, we have all the info we need in the transformed shape
						@lock.ReleaseLock();

						// Do narrow phase collision check
						if (ts.CastRay(_ray, ref Hit))
						{
							// Test that we didn't find a further hit by accident
							JPH.Assert(Hit.Fraction >= 0.0f && Hit.Fraction < GetEarlyOutFraction());

							// Update early out fraction based on narrow phase collector
							UpdateEarlyOutFraction(Hit.Fraction);
						}
					}
				}
			}
		}

		RRayCast _ray;
		public RayCastResult Hit;
		readonly BodyLockInterface _bodyLockInterface;
		readonly BodyFilter _bodyFilter;
	}

	/// <summary>
	/// Cast a ray and find the closest hit. Returns true if it finds a hit. Hits further than hit.Fraction will not be considered and in this case hit will remain unmodified (and the function will return false).
	/// Convex objects will be treated as solid (meaning if the ray starts inside, you'll get a hit fraction of 0) and back face hits against triangles are returned.
	/// If you want the surface normal of the hit use Body.GetWorldSpaceSurfaceNormal(hit.SubShapeID2, ray.GetPointOnRay(hit.Fraction)) on body with ID hit.BodyID.
	/// </summary>
	public bool CastRay(in RRayCast ray, ref RayCastResult hit, BroadPhaseLayerFilter broadPhaseLayerFilter = null, ObjectLayerFilter objectLayerFilter = null, BodyFilter bodyFilter = null)
	{
		broadPhaseLayerFilter ??= s_defaultBroadPhaseLayerFilter;
		objectLayerFilter ??= s_defaultObjectLayerFilter;
		bodyFilter ??= s_defaultBodyFilter;

		// Do broadphase test, note that the broadphase uses floats so we drop precision here
		CastRay_MyCollector collector = new(ray, ref hit, _bodyLockInterface, bodyFilter);
		_broadPhaseQuery.CastRay((RayCast)ray, collector, broadPhaseLayerFilter, objectLayerFilter);
		hit = collector.Hit;
		return hit.Fraction <= 1.0f;
	}

	private class CastRay_MyCollector_2 : RayCastBodyCollector
	{
		public CastRay_MyCollector_2(in RRayCast ray, in RayCastSettings rayCastSettings, CastRayCollector collector, BodyLockInterface bodyLockInterface, BodyFilter bodyFilter, ShapeFilter shapeFilter) : base(collector)
		{
			_ray = ray;
			_rayCastSettings = rayCastSettings;
			_collector = collector;
			_bodyLockInterface = bodyLockInterface;
			_bodyFilter = bodyFilter;
			_shapeFilter = shapeFilter;
		}

		public override void AddHit(in BroadPhaseCastResult result)
		{
			JPH.Assert(result.Fraction < _collector.GetEarlyOutFraction(), "This hit should not have been passed on to the collector");

			// Only test shape if it passes the body filter
			if (_bodyFilter.ShouldCollide(result.BodyID))
			{
				// Lock the body
				using var @lock = new BodyLockRead(_bodyLockInterface, result.BodyID);
				if (@lock.SucceededAndIsInBroadPhase()) // Race condition: body could have been removed since it has been found in the broadphase, ensures body is in the broadphase while we call the callbacks
				{
					Body body = @lock.GetBody();

					// Check body filter again now that we've locked the body
					if (_bodyFilter.ShouldCollideLocked(body))
					{
						// Collect the transformed shape
						TransformedShape ts = body.GetTransformedShape();

						// Notify collector of new body
						_collector.OnBody(body);

						// Release the lock now, we have all the info we need in the transformed shape
						@lock.ReleaseLock();

						// Do narrow phase collision check
						ts.CastRay(_ray, _rayCastSettings, _collector, _shapeFilter);

						// Notify collector of the end of this body
						// We do this before updating the early out fraction so that the collector can still modify it
						_collector.OnBodyEnd();

						// Update early out fraction based on narrow phase collector
						UpdateEarlyOutFraction(_collector.GetEarlyOutFraction());
					}
				}
			}
		}

		RRayCast _ray;
		RayCastSettings _rayCastSettings;
		readonly CastRayCollector _collector;
		readonly BodyLockInterface _bodyLockInterface;
		readonly BodyFilter _bodyFilter;
		readonly ShapeFilter _shapeFilter;
	}

	/// <summary>
	/// Cast a ray, allows collecting multiple hits. Note that this version is more flexible but also slightly slower than the CastRay function that returns only a single hit.
	/// If you want the surface normal of the hit use Body.GetWorldSpaceSurfaceNormal(collected sub shape ID, ray.GetPointOnRay(collected fraction)) on body with collected body ID.
	/// </summary>
	public void CastRay(in RRayCast ray, in RayCastSettings rayCastSettings, CastRayCollector ioCollector, BroadPhaseLayerFilter broadPhaseLayerFilter = null, ObjectLayerFilter objectLayerFilter = null, BodyFilter bodyFilter = null, ShapeFilter shapeFilter = null)
	{
		broadPhaseLayerFilter ??= s_defaultBroadPhaseLayerFilter;
		objectLayerFilter ??= s_defaultObjectLayerFilter;
		bodyFilter ??= s_defaultBodyFilter;
		shapeFilter ??= t_defaultShapeFilter ??= new ShapeFilter();

		// Do broadphase test, note that the broadphase uses floats so we drop precision here
		CastRay_MyCollector_2 collector = new(ray, rayCastSettings, ioCollector, _bodyLockInterface, bodyFilter, shapeFilter);
		_broadPhaseQuery.CastRay((RayCast)ray, collector, broadPhaseLayerFilter, objectLayerFilter);
	}

	private class CollidePoint_MyCollector : CollideShapeBodyCollector
	{
		public CollidePoint_MyCollector(RVec3Arg point, CollidePointCollector collector, BodyLockInterface bodyLockInterface, BodyFilter bodyFilter, ShapeFilter shapeFilter) : base(collector)
		{
			_point = point;
			_collector = collector;
			_bodyLockInterface = bodyLockInterface;
			_bodyFilter = bodyFilter;
			_shapeFilter = shapeFilter;
		}

		public override void AddHit(in BodyID result)
		{
			// Only test shape if it passes the body filter
			if (_bodyFilter.ShouldCollide(result))
			{
				// Lock the body
				using var @lock = new BodyLockRead(_bodyLockInterface, result);
				if (@lock.SucceededAndIsInBroadPhase()) // Race condition: body could have been removed since it has been found in the broadphase, ensures body is in the broadphase while we call the callbacks
				{
					Body body = @lock.GetBody();

					// Check body filter again now that we've locked the body
					if (_bodyFilter.ShouldCollideLocked(body))
					{
						// Collect the transformed shape
						TransformedShape ts = body.GetTransformedShape();

						// Notify collector of new body
						_collector.OnBody(body);

						// Release the lock now, we have all the info we need in the transformed shape
						@lock.ReleaseLock();

						// Do narrow phase collision check
						ts.CollidePoint(_point, _collector, _shapeFilter);

						// Notify collector of the end of this body
						// We do this before updating the early out fraction so that the collector can still modify it
						_collector.OnBodyEnd();

						// Update early out fraction based on narrow phase collector
						UpdateEarlyOutFraction(_collector.GetEarlyOutFraction());
					}
				}
			}
		}

		RVec3 _point;
		readonly CollidePointCollector _collector;
		readonly BodyLockInterface _bodyLockInterface;
		readonly BodyFilter _bodyFilter;
		readonly ShapeFilter _shapeFilter;
	}

	/// <summary>
	/// Check if point is inside any shapes. For this tests all shapes are treated as if they were solid.
	/// For a mesh shape, this test will only provide sensible information if the mesh is a closed manifold.
	/// For each shape that collides, ioCollector will receive a hit
	/// </summary>
	public void CollidePoint(RVec3Arg point, CollidePointCollector ioCollector, BroadPhaseLayerFilter broadPhaseLayerFilter = null, ObjectLayerFilter objectLayerFilter = null, BodyFilter bodyFilter = null, ShapeFilter shapeFilter = null)
	{
		broadPhaseLayerFilter ??= s_defaultBroadPhaseLayerFilter;
		objectLayerFilter ??= s_defaultObjectLayerFilter;
		bodyFilter ??= s_defaultBodyFilter;
		shapeFilter ??= t_defaultShapeFilter ??= new ShapeFilter();

		// Do broadphase test (note: truncates double to single precision since the broadphase uses single precision)
		CollidePoint_MyCollector collector = new(point, ioCollector, _bodyLockInterface, bodyFilter, shapeFilter);
		_broadPhaseQuery.CollidePoint(point,collector, broadPhaseLayerFilter, objectLayerFilter);
	}

	private class CollideShape_MyCollector : CollideShapeBodyCollector
	{
		public CollideShape_MyCollector(Shape shape, Vec3 shapeScale, RMat44Arg centerOfMassTransform, in CollideShapeSettings collideShapeSettings, RVec3Arg baseOffset, CollideShapeCollector collector, BodyLockInterface bodyLockInterface, BodyFilter bodyFilter, ShapeFilter shapeFilter) : base(collector)
		{
			_shape = shape;
			_shapeScale = shapeScale;
			_centerOfMassTransform = centerOfMassTransform;
			_collideShapeSettings = collideShapeSettings;
			_baseOffset = baseOffset;
			_collector = collector;
			_bodyLockInterface = bodyLockInterface;
			_bodyFilter = bodyFilter;
			_shapeFilter = shapeFilter;
		}

		public override void AddHit(in BodyID result)
		{
			// Only test shape if it passes the body filter
			if (_bodyFilter.ShouldCollide(result))
			{
				// Lock the body
				using var @lock = new BodyLockRead(_bodyLockInterface, result);
				if (@lock.SucceededAndIsInBroadPhase()) // Race condition: body could have been removed since it has been found in the broadphase, ensures body is in the broadphase while we call the callbacks
				{
					Body body = @lock.GetBody();

					// Check body filter again now that we've locked the body
					if (_bodyFilter.ShouldCollideLocked(body))
					{
						// Collect the transformed shape
						TransformedShape ts = body.GetTransformedShape();

						// Notify collector of new body
						_collector.OnBody(body);

						// Release the lock now, we have all the info we need in the transformed shape
						@lock.ReleaseLock();

						// Do narrow phase collision check
						ts.CollideShape(_shape, _shapeScale, _centerOfMassTransform, _collideShapeSettings, _baseOffset, _collector, _shapeFilter);

						// Notify collector of the end of this body
						// We do this before updating the early out fraction so that the collector can still modify it
						_collector.OnBodyEnd();

						// Update early out fraction based on narrow phase collector
						UpdateEarlyOutFraction(_collector.GetEarlyOutFraction());
					}
				}
			}
		}

		// Perf: the source's collector is a stack object; this one is kept per thread (see CollideShape) and set up again for each query
		public void Reinitialize(Shape shape, Vec3 shapeScale, RMat44Arg centerOfMassTransform, in CollideShapeSettings collideShapeSettings, RVec3Arg baseOffset, CollideShapeCollector collector, BodyLockInterface bodyLockInterface, BodyFilter bodyFilter, ShapeFilter shapeFilter)
		{
			ResetEarlyOutFraction(collector.GetEarlyOutFraction());
			SetContext(collector.GetContext());
			_shape = shape;
			_shapeScale = shapeScale;
			_centerOfMassTransform = centerOfMassTransform;
			_collideShapeSettings = collideShapeSettings;
			_baseOffset = baseOffset;
			_collector = collector;
			_bodyLockInterface = bodyLockInterface;
			_bodyFilter = bodyFilter;
			_shapeFilter = shapeFilter;
		}

		// Drops the references so the collector kept by the thread keeps nothing alive
		public void ClearReferences()
		{
			SetContext(default);
			_shape = null!;
			_collector = null!;
			_bodyLockInterface = null!;
			_bodyFilter = null!;
			_shapeFilter = null!;
		}

		Shape _shape;
		Vec3 _shapeScale;
		RMat44 _centerOfMassTransform;
		CollideShapeSettings _collideShapeSettings;
		RVec3 _baseOffset;
		CollideShapeCollector _collector;
		BodyLockInterface _bodyLockInterface;
		BodyFilter _bodyFilter;
		ShapeFilter _shapeFilter;
	}

	/// <summary>
	/// Collide a shape with the system
	/// </summary>
	/// <param name="shape">Shape to test</param>
	/// <param name="shapeScale">Scale in local space of shape</param>
	/// <param name="centerOfMassTransform">Center of mass transform for the shape</param>
	/// <param name="collideShapeSettings">Settings</param>
	/// <param name="baseOffset">All hit results will be returned relative to this offset, can be zero to get results in world position, but when you're testing far from the origin you get better precision by picking a position that's closer e.g. centerOfMassTransform.GetTranslation() since floats are most accurate near the origin</param>
	/// <param name="ioCollector">Collector that receives the hits</param>
	/// <param name="broadPhaseLayerFilter">Filter that filters at broadphase level</param>
	/// <param name="objectLayerFilter">Filter that filters at layer level</param>
	/// <param name="bodyFilter">Filter that filters at body level</param>
	/// <param name="shapeFilter">Filter that filters at shape level</param>
	public void CollideShape(Shape shape, Vec3 shapeScale, RMat44Arg centerOfMassTransform, in CollideShapeSettings collideShapeSettings, RVec3Arg baseOffset, CollideShapeCollector ioCollector, BroadPhaseLayerFilter broadPhaseLayerFilter = null, ObjectLayerFilter objectLayerFilter = null, BodyFilter bodyFilter = null, ShapeFilter shapeFilter = null)
	{
		broadPhaseLayerFilter ??= s_defaultBroadPhaseLayerFilter;
		objectLayerFilter ??= s_defaultObjectLayerFilter;
		bodyFilter ??= s_defaultBodyFilter;
		shapeFilter ??= t_defaultShapeFilter ??= new ShapeFilter();

		// Calculate bounds for shape and expand by max separation distance
		AABox bounds = shape.GetWorldSpaceBounds(centerOfMassTransform, shapeScale);
		bounds.ExpandBy(Vec3.Replicate(collideShapeSettings.MaxSeparationDistance));

		// Do broadphase test
		// Perf: the collector is kept per thread; a nested query (from a callback) finds it in use and makes its own
		CollideShape_MyCollector? collector = t_collideShapeCollector;
		t_collideShapeCollector = null;
		if (collector == null)
			collector = new(shape, shapeScale, centerOfMassTransform, collideShapeSettings, baseOffset, ioCollector, _bodyLockInterface, bodyFilter, shapeFilter);
		else
			collector.Reinitialize(shape, shapeScale, centerOfMassTransform, collideShapeSettings, baseOffset, ioCollector, _bodyLockInterface, bodyFilter, shapeFilter);
		_broadPhaseQuery.CollideAABox(bounds, collector, broadPhaseLayerFilter, objectLayerFilter);
		collector.ClearReferences();
		t_collideShapeCollector = collector;
	}

	/// <summary>
	/// Same as CollideShape, but uses InternalEdgeRemovingCollector to remove internal edges from the collision results (a.k.a. ghost collisions)
	/// </summary>
	public void CollideShapeWithInternalEdgeRemoval(Shape shape, Vec3 shapeScale, RMat44Arg centerOfMassTransform, in CollideShapeSettings collideShapeSettings, RVec3Arg baseOffset, CollideShapeCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter = null, ObjectLayerFilter objectLayerFilter = null, BodyFilter bodyFilter = null, ShapeFilter shapeFilter = null)
	{
		// We require these settings for internal edge removal to work
		CollideShapeSettings settings = collideShapeSettings;
		settings.ActiveEdgeMode = ActiveEdgeMode.CollideWithAll;
		settings.CollectFacesMode = CollectFacesMode.CollectFaces;

		InternalEdgeRemovingCollector wrapper = new(collector, settings.InternalEdgeRemovalVertexToleranceSq);
		CollideShape(shape, shapeScale, centerOfMassTransform, settings, baseOffset, wrapper, broadPhaseLayerFilter, objectLayerFilter, bodyFilter, shapeFilter);
	}

	private class CastShape_MyCollector : CastShapeBodyCollector
	{
		public CastShape_MyCollector(in RShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, RVec3Arg baseOffset, CastShapeCollector collector, BodyLockInterface bodyLockInterface, BodyFilter bodyFilter, ShapeFilter shapeFilter) : base(collector)
		{
			_shapeCast = shapeCast;
			_shapeCastSettings = shapeCastSettings;
			_baseOffset = baseOffset;
			_collector = collector;
			_bodyLockInterface = bodyLockInterface;
			_bodyFilter = bodyFilter;
			_shapeFilter = shapeFilter;
		}

		public override void AddHit(in BroadPhaseCastResult result)
		{
			JPH.Assert(result.Fraction <= (0.0f < _collector.GetEarlyOutFraction() ? _collector.GetEarlyOutFraction() : 0.0f), "This hit should not have been passed on to the collector");

			// Only test shape if it passes the body filter
			if (_bodyFilter.ShouldCollide(result.BodyID))
			{
				// Lock the body
				using var @lock = new BodyLockRead(_bodyLockInterface, result.BodyID);
				if (@lock.SucceededAndIsInBroadPhase()) // Race condition: body could have been removed since it has been found in the broadphase, ensures body is in the broadphase while we call the callbacks
				{
					Body body = @lock.GetBody();

					// Check body filter again now that we've locked the body
					if (_bodyFilter.ShouldCollideLocked(body))
					{
						// Collect the transformed shape
						TransformedShape ts = body.GetTransformedShape();

						// Notify collector of new body
						_collector.OnBody(body);

						// Release the lock now, we have all the info we need in the transformed shape
						@lock.ReleaseLock();

						// Do narrow phase collision check
						ts.CastShape(_shapeCast, _shapeCastSettings, _baseOffset, _collector, _shapeFilter);

						// Notify collector of the end of this body
						// We do this before updating the early out fraction so that the collector can still modify it
						_collector.OnBodyEnd();

						// Update early out fraction based on narrow phase collector
						UpdateEarlyOutFraction(_collector.GetEarlyOutFraction());
					}
				}
			}
		}

		// Perf: the source's collector is a stack object; this one is kept per thread (see CastShape) and set up again for each query
		public void Reinitialize(in RShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, RVec3Arg baseOffset, CastShapeCollector collector, BodyLockInterface bodyLockInterface, BodyFilter bodyFilter, ShapeFilter shapeFilter)
		{
			ResetEarlyOutFraction(collector.GetEarlyOutFraction());
			SetContext(collector.GetContext());
			_shapeCast = shapeCast;
			_shapeCastSettings = shapeCastSettings;
			_baseOffset = baseOffset;
			_collector = collector;
			_bodyLockInterface = bodyLockInterface;
			_bodyFilter = bodyFilter;
			_shapeFilter = shapeFilter;
		}

		// Drops the references so the collector kept by the thread keeps nothing alive
		public void ClearReferences()
		{
			SetContext(default);
			_shapeCast = default;
			_collector = null!;
			_bodyLockInterface = null!;
			_bodyFilter = null!;
			_shapeFilter = null!;
		}

		RShapeCast _shapeCast;
		ShapeCastSettings _shapeCastSettings;
		RVec3 _baseOffset;
		CastShapeCollector _collector;
		BodyLockInterface _bodyLockInterface;
		BodyFilter _bodyFilter;
		ShapeFilter _shapeFilter;
	}

	/// <summary>
	/// Cast a shape and report any hits to ioCollector
	/// </summary>
	/// <param name="shapeCast">The shape cast and its position and direction</param>
	/// <param name="shapeCastSettings">Settings for the shape cast</param>
	/// <param name="baseOffset">All hit results will be returned relative to this offset, can be zero to get results in world position, but when you're testing far from the origin you get better precision by picking a position that's closer e.g. inShapeCast.mCenterOfMassStart.GetTranslation() since floats are most accurate near the origin</param>
	/// <param name="ioCollector">Collector that receives the hits</param>
	/// <param name="broadPhaseLayerFilter">Filter that filters at broadphase level</param>
	/// <param name="objectLayerFilter">Filter that filters at layer level</param>
	/// <param name="bodyFilter">Filter that filters at body level</param>
	/// <param name="shapeFilter">Filter that filters at shape level</param>
	public void CastShape(in RShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, RVec3Arg baseOffset, CastShapeCollector ioCollector, BroadPhaseLayerFilter broadPhaseLayerFilter = null, ObjectLayerFilter objectLayerFilter = null, BodyFilter bodyFilter = null, ShapeFilter shapeFilter = null)
	{
		broadPhaseLayerFilter ??= s_defaultBroadPhaseLayerFilter;
		objectLayerFilter ??= s_defaultObjectLayerFilter;
		bodyFilter ??= s_defaultBodyFilter;
		shapeFilter ??= t_defaultShapeFilter ??= new ShapeFilter();

		// Calculate bounds for shape and expand by extra convex radius
		AABox bounds = shapeCast.ShapeWorldBounds;
		bounds.ExpandBy(Vec3.Replicate(shapeCastSettings.ExtraConvexRadius));

		// Do broadphase test
		// Perf: the collector is kept per thread; a nested query (from a callback) finds it in use and makes its own
		CastShape_MyCollector? collector = t_castShapeCollector;
		t_castShapeCollector = null;
		if (collector == null)
			collector = new(shapeCast, shapeCastSettings, baseOffset, ioCollector, _bodyLockInterface, bodyFilter, shapeFilter);
		else
			collector.Reinitialize(shapeCast, shapeCastSettings, baseOffset, ioCollector, _bodyLockInterface, bodyFilter, shapeFilter);
		_broadPhaseQuery.CastAABox(new AABoxCast { Box = bounds, Direction = shapeCast.Direction }, collector, broadPhaseLayerFilter, objectLayerFilter);
		collector.ClearReferences();
		t_castShapeCollector = collector;
	}

	private class CollectTransformedShapes_MyCollector : CollideShapeBodyCollector
	{
		public CollectTransformedShapes_MyCollector(in AABox box, TransformedShapeCollector collector, BodyLockInterface bodyLockInterface, BodyFilter bodyFilter, ShapeFilter shapeFilter) : base(collector)
		{
			_box = box;
			_collector = collector;
			_bodyLockInterface = bodyLockInterface;
			_bodyFilter = bodyFilter;
			_shapeFilter = shapeFilter;
		}

		public override void AddHit(in BodyID result)
		{
			// Only test shape if it passes the body filter
			if (_bodyFilter.ShouldCollide(result))
			{
				// Lock the body
				using var @lock = new BodyLockRead(_bodyLockInterface, result);
				if (@lock.SucceededAndIsInBroadPhase()) // Race condition: body could have been removed since it has been found in the broadphase, ensures body is in the broadphase while we call the callbacks
				{
					Body body = @lock.GetBody();

					// Check body filter again now that we've locked the body
					if (_bodyFilter.ShouldCollideLocked(body))
					{
						// Collect the transformed shape
						TransformedShape ts = body.GetTransformedShape();

						// Notify collector of new body
						_collector.OnBody(body);

						// Release the lock now, we have all the info we need in the transformed shape
						@lock.ReleaseLock();

						// Do narrow phase collision check
						ts.CollectTransformedShapes(_box, _collector, _shapeFilter);

						// Notify collector of the end of this body
						// We do this before updating the early out fraction so that the collector can still modify it
						_collector.OnBodyEnd();

						// Update early out fraction based on narrow phase collector
						UpdateEarlyOutFraction(_collector.GetEarlyOutFraction());
					}
				}
			}
		}

		AABox _box;
		readonly TransformedShapeCollector _collector;
		readonly BodyLockInterface _bodyLockInterface;
		readonly BodyFilter _bodyFilter;
		readonly ShapeFilter _shapeFilter;
	}

	/// <summary>
	/// Collect all leaf transformed shapes that fall inside world space box box
	/// </summary>
	public void CollectTransformedShapes(in AABox box, TransformedShapeCollector ioCollector, BroadPhaseLayerFilter broadPhaseLayerFilter = null, ObjectLayerFilter objectLayerFilter = null, BodyFilter bodyFilter = null, ShapeFilter shapeFilter = null)
	{
		broadPhaseLayerFilter ??= s_defaultBroadPhaseLayerFilter;
		objectLayerFilter ??= s_defaultObjectLayerFilter;
		bodyFilter ??= s_defaultBodyFilter;
		shapeFilter ??= t_defaultShapeFilter ??= new ShapeFilter();

		// Do broadphase test
		CollectTransformedShapes_MyCollector collector = new(box, ioCollector, _bodyLockInterface, bodyFilter, shapeFilter);
		_broadPhaseQuery.CollideAABox(box, collector, broadPhaseLayerFilter, objectLayerFilter);
	}

	private BodyLockInterface? _bodyLockInterface = null;
	private BroadPhaseQuery? _broadPhaseQuery = null;
}
