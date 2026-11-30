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

	private class CastRay_MyCollector : RayCastBodyCollector
	{
		public CastRay_MyCollector(in RRayCast ray, ref RayCastResult hit, BodyLockInterface bodyLockInterface, BodyFilter bodyFilter)
		{
			_ray = ray;
			mHit = hit;
			_bodyLockInterface = bodyLockInterface;
			_bodyFilter = bodyFilter;
			ResetEarlyOutFraction(hit.mFraction);
		}

		public override void AddHit(in BroadPhaseCastResult result)
		{
			JPH.Assert(result.mFraction < mHit.mFraction, "This hit should not have been passed on to the collector");

			// Only test shape if it passes the body filter
			if (_bodyFilter.ShouldCollide(result.mBodyID))
			{
				// Lock the body
				using var @lock = new BodyLockRead(_bodyLockInterface, result.mBodyID);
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
						if (ts.CastRay(_ray, ref mHit))
						{
							// Test that we didn't find a further hit by accident
							JPH.Assert(mHit.mFraction >= 0.0f && mHit.mFraction < GetEarlyOutFraction());

							// Update early out fraction based on narrow phase collector
							UpdateEarlyOutFraction(mHit.mFraction);
						}
					}
				}
			}
		}

		RRayCast _ray;
		public RayCastResult mHit;
		readonly BodyLockInterface _bodyLockInterface;
		readonly BodyFilter _bodyFilter;
	}

	/// <summary>
	/// Cast a ray and find the closest hit. Returns true if it finds a hit. Hits further than ioHit.mFraction will not be considered and in this case ioHit will remain unmodified (and the function will return false).
	/// Convex objects will be treated as solid (meaning if the ray starts inside, you'll get a hit fraction of 0) and back face hits against triangles are returned.
	/// If you want the surface normal of the hit use Body::GetWorldSpaceSurfaceNormal(ioHit.mSubShapeID2, inRay.GetPointOnRay(ioHit.mFraction)) on body with ID ioHit.mBodyID.
	/// </summary>
	public bool CastRay(in RRayCast ray, ref RayCastResult hit, BroadPhaseLayerFilter broadPhaseLayerFilter = null, ObjectLayerFilter objectLayerFilter = null, BodyFilter bodyFilter = null)
	{
		broadPhaseLayerFilter ??= new BroadPhaseLayerFilter();
		objectLayerFilter ??= new ObjectLayerFilter();
		bodyFilter ??= new BodyFilter();

		// Do broadphase test, note that the broadphase uses floats so we drop precision here
		CastRay_MyCollector collector = new(ray, ref hit, _bodyLockInterface, bodyFilter);
		_broadPhaseQuery.CastRay((RayCast)ray, collector, broadPhaseLayerFilter, objectLayerFilter);
		hit = collector.mHit;
		return hit.mFraction <= 1.0f;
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
			JPH.Assert(result.mFraction < _collector.GetEarlyOutFraction(), "This hit should not have been passed on to the collector");

			// Only test shape if it passes the body filter
			if (_bodyFilter.ShouldCollide(result.mBodyID))
			{
				// Lock the body
				using var @lock = new BodyLockRead(_bodyLockInterface, result.mBodyID);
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
	/// If you want the surface normal of the hit use Body::GetWorldSpaceSurfaceNormal(collected sub shape ID, inRay.GetPointOnRay(collected fraction)) on body with collected body ID.
	/// </summary>
	public void CastRay(in RRayCast ray, in RayCastSettings rayCastSettings, CastRayCollector ioCollector, BroadPhaseLayerFilter broadPhaseLayerFilter = null, ObjectLayerFilter objectLayerFilter = null, BodyFilter bodyFilter = null, ShapeFilter shapeFilter = null)
	{
		broadPhaseLayerFilter ??= new BroadPhaseLayerFilter();
		objectLayerFilter ??= new ObjectLayerFilter();
		bodyFilter ??= new BodyFilter();
		shapeFilter ??= new ShapeFilter();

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
	/// Check if inPoint is inside any shapes. For this tests all shapes are treated as if they were solid.
	/// For a mesh shape, this test will only provide sensible information if the mesh is a closed manifold.
	/// For each shape that collides, ioCollector will receive a hit
	/// </summary>
	public void CollidePoint(RVec3Arg point, CollidePointCollector ioCollector, BroadPhaseLayerFilter broadPhaseLayerFilter = null, ObjectLayerFilter objectLayerFilter = null, BodyFilter bodyFilter = null, ShapeFilter shapeFilter = null)
	{
		broadPhaseLayerFilter ??= new BroadPhaseLayerFilter();
		objectLayerFilter ??= new ObjectLayerFilter();
		bodyFilter ??= new BodyFilter();
		shapeFilter ??= new ShapeFilter();

		// Do broadphase test (note: truncates double to single precision since the broadphase uses single precision)
		CollidePoint_MyCollector collector = new(point, ioCollector, _bodyLockInterface, bodyFilter, shapeFilter);
		_broadPhaseQuery.CollidePoint(point,collector, broadPhaseLayerFilter, objectLayerFilter);
	}

	private class CollideShape_MyCollector : CollideShapeBodyCollector
	{
		public CollideShape_MyCollector(Shape shape, Vec3Arg shapeScale, RMat44Arg centerOfMassTransform, in CollideShapeSettings collideShapeSettings, RVec3Arg baseOffset, CollideShapeCollector collector, BodyLockInterface bodyLockInterface, BodyFilter bodyFilter, ShapeFilter shapeFilter) : base(collector)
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

		readonly Shape _shape;
		Vec3 _shapeScale;
		RMat44 _centerOfMassTransform;
		CollideShapeSettings _collideShapeSettings;
		RVec3 _baseOffset;
		readonly CollideShapeCollector _collector;
		readonly BodyLockInterface _bodyLockInterface;
		readonly BodyFilter _bodyFilter;
		readonly ShapeFilter _shapeFilter;
	}

	/// <summary>
	/// Collide a shape with the system
	/// @param inShape Shape to test
	/// @param inShapeScale Scale in local space of shape
	/// @param inCenterOfMassTransform Center of mass transform for the shape
	/// @param inCollideShapeSettings Settings
	/// @param inBaseOffset All hit results will be returned relative to this offset, can be zero to get results in world position, but when you're testing far from the origin you get better precision by picking a position that's closer e.g. inCenterOfMassTransform.GetTranslation() since floats are most accurate near the origin
	/// @param ioCollector Collector that receives the hits
	/// @param inBroadPhaseLayerFilter Filter that filters at broadphase level
	/// @param inObjectLayerFilter Filter that filters at layer level
	/// @param inBodyFilter Filter that filters at body level
	/// @param inShapeFilter Filter that filters at shape level
	/// </summary>
	public void CollideShape(Shape shape, Vec3Arg shapeScale, RMat44Arg centerOfMassTransform, in CollideShapeSettings collideShapeSettings, RVec3Arg baseOffset, CollideShapeCollector ioCollector, BroadPhaseLayerFilter broadPhaseLayerFilter = null, ObjectLayerFilter objectLayerFilter = null, BodyFilter bodyFilter = null, ShapeFilter shapeFilter = null)
	{
		broadPhaseLayerFilter ??= new BroadPhaseLayerFilter();
		objectLayerFilter ??= new ObjectLayerFilter();
		bodyFilter ??= new BodyFilter();
		shapeFilter ??= new ShapeFilter();

		// Calculate bounds for shape and expand by max separation distance
		AABox bounds = shape.GetWorldSpaceBounds(centerOfMassTransform, shapeScale);
		bounds.ExpandBy(Vec3.sReplicate(collideShapeSettings.mMaxSeparationDistance));

		// Do broadphase test
		CollideShape_MyCollector collector = new(shape, shapeScale, centerOfMassTransform, collideShapeSettings, baseOffset, ioCollector, _bodyLockInterface, bodyFilter, shapeFilter);
		_broadPhaseQuery.CollideAABox(bounds, collector, broadPhaseLayerFilter, objectLayerFilter);
	}

	/// <summary>
	/// Same as CollideShape, but uses InternalEdgeRemovingCollector to remove internal edges from the collision results (a.k.a. ghost collisions)
	/// </summary>
	public void CollideShapeWithInternalEdgeRemoval(Shape shape, Vec3Arg shapeScale, RMat44Arg centerOfMassTransform, in CollideShapeSettings collideShapeSettings, RVec3Arg baseOffset, CollideShapeCollector collector, BroadPhaseLayerFilter broadPhaseLayerFilter = null, ObjectLayerFilter objectLayerFilter = null, BodyFilter bodyFilter = null, ShapeFilter shapeFilter = null)
	{
		// We require these settings for internal edge removal to work
		CollideShapeSettings settings = collideShapeSettings;
		settings.mActiveEdgeMode = EActiveEdgeMode.CollideWithAll;
		settings.mCollectFacesMode = ECollectFacesMode.CollectFaces;

		InternalEdgeRemovingCollector wrapper = new(collector, settings.mInternalEdgeRemovalVertexToleranceSq);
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
			JPH.Assert(result.mFraction <= (0.0f < _collector.GetEarlyOutFraction() ? _collector.GetEarlyOutFraction() : 0.0f), "This hit should not have been passed on to the collector");

			// Only test shape if it passes the body filter
			if (_bodyFilter.ShouldCollide(result.mBodyID))
			{
				// Lock the body
				using var @lock = new BodyLockRead(_bodyLockInterface, result.mBodyID);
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

		readonly RShapeCast _shapeCast;
		ShapeCastSettings _shapeCastSettings;
		RVec3 _baseOffset;
		readonly CastShapeCollector _collector;
		readonly BodyLockInterface _bodyLockInterface;
		readonly BodyFilter _bodyFilter;
		readonly ShapeFilter _shapeFilter;
	}

	/// <summary>
	/// Cast a shape and report any hits to ioCollector
	/// @param inShapeCast The shape cast and its position and direction
	/// @param inShapeCastSettings Settings for the shape cast
	/// @param inBaseOffset All hit results will be returned relative to this offset, can be zero to get results in world position, but when you're testing far from the origin you get better precision by picking a position that's closer e.g. inShapeCast.mCenterOfMassStart.GetTranslation() since floats are most accurate near the origin
	/// @param ioCollector Collector that receives the hits
	/// @param inBroadPhaseLayerFilter Filter that filters at broadphase level
	/// @param inObjectLayerFilter Filter that filters at layer level
	/// @param inBodyFilter Filter that filters at body level
	/// @param inShapeFilter Filter that filters at shape level
	/// </summary>
	public void CastShape(in RShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, RVec3Arg baseOffset, CastShapeCollector ioCollector, BroadPhaseLayerFilter broadPhaseLayerFilter = null, ObjectLayerFilter objectLayerFilter = null, BodyFilter bodyFilter = null, ShapeFilter shapeFilter = null)
	{
		broadPhaseLayerFilter ??= new BroadPhaseLayerFilter();
		objectLayerFilter ??= new ObjectLayerFilter();
		bodyFilter ??= new BodyFilter();
		shapeFilter ??= new ShapeFilter();

		// Calculate bounds for shape and expand by extra convex radius
		AABox bounds = shapeCast.mShapeWorldBounds;
		bounds.ExpandBy(Vec3.sReplicate(shapeCastSettings.mExtraConvexRadius));

		// Do broadphase test
		CastShape_MyCollector collector = new(shapeCast, shapeCastSettings, baseOffset, ioCollector, _bodyLockInterface, bodyFilter, shapeFilter);
		_broadPhaseQuery.CastAABox(new AABoxCast { mBox = bounds, mDirection = shapeCast.mDirection }, collector, broadPhaseLayerFilter, objectLayerFilter);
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
	/// Collect all leaf transformed shapes that fall inside world space box inBox
	/// </summary>
	public void CollectTransformedShapes(in AABox box, TransformedShapeCollector ioCollector, BroadPhaseLayerFilter broadPhaseLayerFilter = null, ObjectLayerFilter objectLayerFilter = null, BodyFilter bodyFilter = null, ShapeFilter shapeFilter = null)
	{
		broadPhaseLayerFilter ??= new BroadPhaseLayerFilter();
		objectLayerFilter ??= new ObjectLayerFilter();
		bodyFilter ??= new BodyFilter();
		shapeFilter ??= new ShapeFilter();

		// Do broadphase test
		CollectTransformedShapes_MyCollector collector = new(box, ioCollector, _bodyLockInterface, bodyFilter, shapeFilter);
		_broadPhaseQuery.CollideAABox(box, collector, broadPhaseLayerFilter, objectLayerFilter);
	}

	private BodyLockInterface? _bodyLockInterface = null;
	private BroadPhaseQuery? _broadPhaseQuery = null;
}
