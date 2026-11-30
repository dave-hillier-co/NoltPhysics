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
		mBodyLockInterface = bodyLockInterface;
		mBroadPhaseQuery = broadPhaseQuery;
	}

	private class CastRay_MyCollector : RayCastBodyCollector
	{
		public CastRay_MyCollector(in RRayCast ray, ref RayCastResult hit, BodyLockInterface bodyLockInterface, BodyFilter bodyFilter)
		{
			mRay = ray;
			mHit = hit;
			mBodyLockInterface = bodyLockInterface;
			mBodyFilter = bodyFilter;
			ResetEarlyOutFraction(hit.mFraction);
		}

		public override void AddHit(in BroadPhaseCastResult result)
		{
			JPH.Assert(result.mFraction < mHit.mFraction, "This hit should not have been passed on to the collector");

			// Only test shape if it passes the body filter
			if (mBodyFilter.ShouldCollide(result.mBodyID))
			{
				// Lock the body
				using var @lock = new BodyLockRead(mBodyLockInterface, result.mBodyID);
				if (@lock.SucceededAndIsInBroadPhase()) // Race condition: body could have been removed since it has been found in the broadphase, ensures body is in the broadphase while we call the callbacks
				{
					Body body = @lock.GetBody();

					// Check body filter again now that we've locked the body
					if (mBodyFilter.ShouldCollideLocked(body))
					{
						// Collect the transformed shape
						TransformedShape ts = body.GetTransformedShape();

						// Release the lock now, we have all the info we need in the transformed shape
						@lock.ReleaseLock();

						// Do narrow phase collision check
						if (ts.CastRay(mRay, ref mHit))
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

		RRayCast mRay;
		public RayCastResult mHit;
		readonly BodyLockInterface mBodyLockInterface;
		readonly BodyFilter mBodyFilter;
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
		CastRay_MyCollector collector = new(ray, ref hit, mBodyLockInterface, bodyFilter);
		mBroadPhaseQuery.CastRay((RayCast)ray, collector, broadPhaseLayerFilter, objectLayerFilter);
		hit = collector.mHit;
		return hit.mFraction <= 1.0f;
	}

	private class CastRay_MyCollector_2 : RayCastBodyCollector
	{
		public CastRay_MyCollector_2(in RRayCast ray, in RayCastSettings rayCastSettings, CastRayCollector collector, BodyLockInterface bodyLockInterface, BodyFilter bodyFilter, ShapeFilter shapeFilter) : base(collector)
		{
			mRay = ray;
			mRayCastSettings = rayCastSettings;
			mCollector = collector;
			mBodyLockInterface = bodyLockInterface;
			mBodyFilter = bodyFilter;
			mShapeFilter = shapeFilter;
		}

		public override void AddHit(in BroadPhaseCastResult result)
		{
			JPH.Assert(result.mFraction < mCollector.GetEarlyOutFraction(), "This hit should not have been passed on to the collector");

			// Only test shape if it passes the body filter
			if (mBodyFilter.ShouldCollide(result.mBodyID))
			{
				// Lock the body
				using var @lock = new BodyLockRead(mBodyLockInterface, result.mBodyID);
				if (@lock.SucceededAndIsInBroadPhase()) // Race condition: body could have been removed since it has been found in the broadphase, ensures body is in the broadphase while we call the callbacks
				{
					Body body = @lock.GetBody();

					// Check body filter again now that we've locked the body
					if (mBodyFilter.ShouldCollideLocked(body))
					{
						// Collect the transformed shape
						TransformedShape ts = body.GetTransformedShape();

						// Notify collector of new body
						mCollector.OnBody(body);

						// Release the lock now, we have all the info we need in the transformed shape
						@lock.ReleaseLock();

						// Do narrow phase collision check
						ts.CastRay(mRay, mRayCastSettings, mCollector, mShapeFilter);

						// Notify collector of the end of this body
						// We do this before updating the early out fraction so that the collector can still modify it
						mCollector.OnBodyEnd();

						// Update early out fraction based on narrow phase collector
						UpdateEarlyOutFraction(mCollector.GetEarlyOutFraction());
					}
				}
			}
		}

		RRayCast mRay;
		RayCastSettings mRayCastSettings;
		readonly CastRayCollector mCollector;
		readonly BodyLockInterface mBodyLockInterface;
		readonly BodyFilter mBodyFilter;
		readonly ShapeFilter mShapeFilter;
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
		CastRay_MyCollector_2 collector = new(ray, rayCastSettings, ioCollector, mBodyLockInterface, bodyFilter, shapeFilter);
		mBroadPhaseQuery.CastRay((RayCast)ray, collector, broadPhaseLayerFilter, objectLayerFilter);
	}

	private class CollidePoint_MyCollector : CollideShapeBodyCollector
	{
		public CollidePoint_MyCollector(RVec3Arg point, CollidePointCollector collector, BodyLockInterface bodyLockInterface, BodyFilter bodyFilter, ShapeFilter shapeFilter) : base(collector)
		{
			mPoint = point;
			mCollector = collector;
			mBodyLockInterface = bodyLockInterface;
			mBodyFilter = bodyFilter;
			mShapeFilter = shapeFilter;
		}

		public override void AddHit(in BodyID result)
		{
			// Only test shape if it passes the body filter
			if (mBodyFilter.ShouldCollide(result))
			{
				// Lock the body
				using var @lock = new BodyLockRead(mBodyLockInterface, result);
				if (@lock.SucceededAndIsInBroadPhase()) // Race condition: body could have been removed since it has been found in the broadphase, ensures body is in the broadphase while we call the callbacks
				{
					Body body = @lock.GetBody();

					// Check body filter again now that we've locked the body
					if (mBodyFilter.ShouldCollideLocked(body))
					{
						// Collect the transformed shape
						TransformedShape ts = body.GetTransformedShape();

						// Notify collector of new body
						mCollector.OnBody(body);

						// Release the lock now, we have all the info we need in the transformed shape
						@lock.ReleaseLock();

						// Do narrow phase collision check
						ts.CollidePoint(mPoint, mCollector, mShapeFilter);

						// Notify collector of the end of this body
						// We do this before updating the early out fraction so that the collector can still modify it
						mCollector.OnBodyEnd();

						// Update early out fraction based on narrow phase collector
						UpdateEarlyOutFraction(mCollector.GetEarlyOutFraction());
					}
				}
			}
		}

		RVec3 mPoint;
		readonly CollidePointCollector mCollector;
		readonly BodyLockInterface mBodyLockInterface;
		readonly BodyFilter mBodyFilter;
		readonly ShapeFilter mShapeFilter;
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
		CollidePoint_MyCollector collector = new(point, ioCollector, mBodyLockInterface, bodyFilter, shapeFilter);
		mBroadPhaseQuery.CollidePoint(point,collector, broadPhaseLayerFilter, objectLayerFilter);
	}

	private class CollideShape_MyCollector : CollideShapeBodyCollector
	{
		public CollideShape_MyCollector(Shape shape, Vec3Arg shapeScale, RMat44Arg centerOfMassTransform, in CollideShapeSettings collideShapeSettings, RVec3Arg baseOffset, CollideShapeCollector collector, BodyLockInterface bodyLockInterface, BodyFilter bodyFilter, ShapeFilter shapeFilter) : base(collector)
		{
			mShape = shape;
			mShapeScale = shapeScale;
			mCenterOfMassTransform = centerOfMassTransform;
			mCollideShapeSettings = collideShapeSettings;
			mBaseOffset = baseOffset;
			mCollector = collector;
			mBodyLockInterface = bodyLockInterface;
			mBodyFilter = bodyFilter;
			mShapeFilter = shapeFilter;
		}

		public override void AddHit(in BodyID result)
		{
			// Only test shape if it passes the body filter
			if (mBodyFilter.ShouldCollide(result))
			{
				// Lock the body
				using var @lock = new BodyLockRead(mBodyLockInterface, result);
				if (@lock.SucceededAndIsInBroadPhase()) // Race condition: body could have been removed since it has been found in the broadphase, ensures body is in the broadphase while we call the callbacks
				{
					Body body = @lock.GetBody();

					// Check body filter again now that we've locked the body
					if (mBodyFilter.ShouldCollideLocked(body))
					{
						// Collect the transformed shape
						TransformedShape ts = body.GetTransformedShape();

						// Notify collector of new body
						mCollector.OnBody(body);

						// Release the lock now, we have all the info we need in the transformed shape
						@lock.ReleaseLock();

						// Do narrow phase collision check
						ts.CollideShape(mShape, mShapeScale, mCenterOfMassTransform, mCollideShapeSettings, mBaseOffset, mCollector, mShapeFilter);

						// Notify collector of the end of this body
						// We do this before updating the early out fraction so that the collector can still modify it
						mCollector.OnBodyEnd();

						// Update early out fraction based on narrow phase collector
						UpdateEarlyOutFraction(mCollector.GetEarlyOutFraction());
					}
				}
			}
		}

		readonly Shape mShape;
		Vec3 mShapeScale;
		RMat44 mCenterOfMassTransform;
		CollideShapeSettings mCollideShapeSettings;
		RVec3 mBaseOffset;
		readonly CollideShapeCollector mCollector;
		readonly BodyLockInterface mBodyLockInterface;
		readonly BodyFilter mBodyFilter;
		readonly ShapeFilter mShapeFilter;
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
		CollideShape_MyCollector collector = new(shape, shapeScale, centerOfMassTransform, collideShapeSettings, baseOffset, ioCollector, mBodyLockInterface, bodyFilter, shapeFilter);
		mBroadPhaseQuery.CollideAABox(bounds, collector, broadPhaseLayerFilter, objectLayerFilter);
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
			mShapeCast = shapeCast;
			mShapeCastSettings = shapeCastSettings;
			mBaseOffset = baseOffset;
			mCollector = collector;
			mBodyLockInterface = bodyLockInterface;
			mBodyFilter = bodyFilter;
			mShapeFilter = shapeFilter;
		}

		public override void AddHit(in BroadPhaseCastResult result)
		{
			JPH.Assert(result.mFraction <= (0.0f < mCollector.GetEarlyOutFraction() ? mCollector.GetEarlyOutFraction() : 0.0f), "This hit should not have been passed on to the collector");

			// Only test shape if it passes the body filter
			if (mBodyFilter.ShouldCollide(result.mBodyID))
			{
				// Lock the body
				using var @lock = new BodyLockRead(mBodyLockInterface, result.mBodyID);
				if (@lock.SucceededAndIsInBroadPhase()) // Race condition: body could have been removed since it has been found in the broadphase, ensures body is in the broadphase while we call the callbacks
				{
					Body body = @lock.GetBody();

					// Check body filter again now that we've locked the body
					if (mBodyFilter.ShouldCollideLocked(body))
					{
						// Collect the transformed shape
						TransformedShape ts = body.GetTransformedShape();

						// Notify collector of new body
						mCollector.OnBody(body);

						// Release the lock now, we have all the info we need in the transformed shape
						@lock.ReleaseLock();

						// Do narrow phase collision check
						ts.CastShape(mShapeCast, mShapeCastSettings, mBaseOffset, mCollector, mShapeFilter);

						// Notify collector of the end of this body
						// We do this before updating the early out fraction so that the collector can still modify it
						mCollector.OnBodyEnd();

						// Update early out fraction based on narrow phase collector
						UpdateEarlyOutFraction(mCollector.GetEarlyOutFraction());
					}
				}
			}
		}

		readonly RShapeCast mShapeCast;
		ShapeCastSettings mShapeCastSettings;
		RVec3 mBaseOffset;
		readonly CastShapeCollector mCollector;
		readonly BodyLockInterface mBodyLockInterface;
		readonly BodyFilter mBodyFilter;
		readonly ShapeFilter mShapeFilter;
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
		CastShape_MyCollector collector = new(shapeCast, shapeCastSettings, baseOffset, ioCollector, mBodyLockInterface, bodyFilter, shapeFilter);
		mBroadPhaseQuery.CastAABox(new AABoxCast { mBox = bounds, mDirection = shapeCast.mDirection }, collector, broadPhaseLayerFilter, objectLayerFilter);
	}

	private class CollectTransformedShapes_MyCollector : CollideShapeBodyCollector
	{
		public CollectTransformedShapes_MyCollector(in AABox box, TransformedShapeCollector collector, BodyLockInterface bodyLockInterface, BodyFilter bodyFilter, ShapeFilter shapeFilter) : base(collector)
		{
			mBox = box;
			mCollector = collector;
			mBodyLockInterface = bodyLockInterface;
			mBodyFilter = bodyFilter;
			mShapeFilter = shapeFilter;
		}

		public override void AddHit(in BodyID result)
		{
			// Only test shape if it passes the body filter
			if (mBodyFilter.ShouldCollide(result))
			{
				// Lock the body
				using var @lock = new BodyLockRead(mBodyLockInterface, result);
				if (@lock.SucceededAndIsInBroadPhase()) // Race condition: body could have been removed since it has been found in the broadphase, ensures body is in the broadphase while we call the callbacks
				{
					Body body = @lock.GetBody();

					// Check body filter again now that we've locked the body
					if (mBodyFilter.ShouldCollideLocked(body))
					{
						// Collect the transformed shape
						TransformedShape ts = body.GetTransformedShape();

						// Notify collector of new body
						mCollector.OnBody(body);

						// Release the lock now, we have all the info we need in the transformed shape
						@lock.ReleaseLock();

						// Do narrow phase collision check
						ts.CollectTransformedShapes(mBox, mCollector, mShapeFilter);

						// Notify collector of the end of this body
						// We do this before updating the early out fraction so that the collector can still modify it
						mCollector.OnBodyEnd();

						// Update early out fraction based on narrow phase collector
						UpdateEarlyOutFraction(mCollector.GetEarlyOutFraction());
					}
				}
			}
		}

		AABox mBox;
		readonly TransformedShapeCollector mCollector;
		readonly BodyLockInterface mBodyLockInterface;
		readonly BodyFilter mBodyFilter;
		readonly ShapeFilter mShapeFilter;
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
		CollectTransformedShapes_MyCollector collector = new(box, ioCollector, mBodyLockInterface, bodyFilter, shapeFilter);
		mBroadPhaseQuery.CollideAABox(box, collector, broadPhaseLayerFilter, objectLayerFilter);
	}

	private BodyLockInterface? mBodyLockInterface = null;
	private BroadPhaseQuery? mBroadPhaseQuery = null;
}
