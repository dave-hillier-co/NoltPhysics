// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// PORT-TODO(other): C++ default arguments are empty filter objects; C# defaults must be constants, so null stands in and must be read as an empty filter
/// <summary>
/// Class that provides an interface for doing precise collision detection against the broad and then the narrow phase.
/// Unlike a BroadPhaseQuery, the NarrowPhaseQuery will test against shapes and will return collision information against triangles, spheres etc.
/// </summary>
public class NarrowPhaseQuery
{
	/// <summary>
	/// Initialize the interface (should only be called by PhysicsSystem)
	/// </summary>
	public void Init(BodyLockInterface inBodyLockInterface, BroadPhaseQuery inBroadPhaseQuery)
	{
		mBodyLockInterface = inBodyLockInterface;
		mBroadPhaseQuery = inBroadPhaseQuery;
	}

	// PORT-TODO(type): BroadPhaseCastResult is not in the brief's struct-or-class table; written as a struct (in)
	// PORT-TODO(type): mHit is a reference to a struct held by a class; C# class fields cannot be ref
	private class CastRay_MyCollector : RayCastBodyCollector
	{
		public CastRay_MyCollector(in RRayCast inRay, ref RayCastResult ioHit, BodyLockInterface inBodyLockInterface, BodyFilter inBodyFilter)
		{
			mRay = inRay;
			mHit = ref ioHit;
			mBodyLockInterface = inBodyLockInterface;
			mBodyFilter = inBodyFilter;
			ResetEarlyOutFraction(ioHit.mFraction);
		}

		public override void AddHit(in BroadPhaseCastResult inResult)
		{
			JPH.Assert(inResult.mFraction < mHit.mFraction, "This hit should not have been passed on to the collector");

			// Only test shape if it passes the body filter
			if (mBodyFilter.ShouldCollide(inResult.mBodyID))
			{
				// Lock the body
				using var @lock = new BodyLockRead(mBodyLockInterface, inResult.mBodyID);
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
						if (ts.CastRay(mRay, mHit))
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
		// PORT-TODO(type): mHit is a reference to a struct held by a class; C# class fields cannot be ref
		ref RayCastResult mHit;
		BodyLockInterface mBodyLockInterface;
		BodyFilter mBodyFilter;
	}

	// PORT-TODO(other): C++ default arguments are empty filter objects; C# defaults must be constants, so null stands in and must be read as an empty filter
	/// <summary>
	/// Cast a ray and find the closest hit. Returns true if it finds a hit. Hits further than ioHit.mFraction will not be considered and in this case ioHit will remain unmodified (and the function will return false).
	/// Convex objects will be treated as solid (meaning if the ray starts inside, you'll get a hit fraction of 0) and back face hits against triangles are returned.
	/// If you want the surface normal of the hit use Body::GetWorldSpaceSurfaceNormal(ioHit.mSubShapeID2, inRay.GetPointOnRay(ioHit.mFraction)) on body with ID ioHit.mBodyID.
	/// </summary>
	public bool CastRay(in RRayCast inRay, ref RayCastResult ioHit, BroadPhaseLayerFilter inBroadPhaseLayerFilter = null, ObjectLayerFilter inObjectLayerFilter = null, BodyFilter inBodyFilter = null)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("CastRay");
#endif

		// Do broadphase test, note that the broadphase uses floats so we drop precision here
		CastRay_MyCollector collector = new CastRay_MyCollector(inRay, ref ioHit, mBodyLockInterface, inBodyFilter);
		mBroadPhaseQuery.CastRay(new RayCast(inRay), collector, inBroadPhaseLayerFilter, inObjectLayerFilter);
		return ioHit.mFraction <= 1.0f;
	}

	// PORT-TODO(type): BodyID and BroadPhaseCastResult are not in the brief's struct-or-class table; the collector base is a class and the override is written as in (struct)
	// PORT-TODO(other): the second CastRay declares a second MyCollector; the hoisted name is suffixed _2 to keep both
	private class CastRay_MyCollector_2 : RayCastBodyCollector
	{
		public CastRay_MyCollector_2(in RRayCast inRay, in RayCastSettings inRayCastSettings, CastRayCollector ioCollector, BodyLockInterface inBodyLockInterface, BodyFilter inBodyFilter, ShapeFilter inShapeFilter) : base(ioCollector)
		{
			mRay = inRay;
			mRayCastSettings = inRayCastSettings;
			mCollector = ioCollector;
			mBodyLockInterface = inBodyLockInterface;
			mBodyFilter = inBodyFilter;
			mShapeFilter = inShapeFilter;
		}

		// PORT-TODO(type): BroadPhaseCastResult is not in the brief's struct-or-class table; written as a struct (in)
		public override void AddHit(in BroadPhaseCastResult inResult)
		{
			JPH.Assert(inResult.mFraction < mCollector.GetEarlyOutFraction(), "This hit should not have been passed on to the collector");

			// Only test shape if it passes the body filter
			if (mBodyFilter.ShouldCollide(inResult.mBodyID))
			{
				// Lock the body
				using var @lock = new BodyLockRead(mBodyLockInterface, inResult.mBodyID);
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
		CastRayCollector mCollector;
		BodyLockInterface mBodyLockInterface;
		BodyFilter mBodyFilter;
		ShapeFilter mShapeFilter;
	}

	// PORT-TODO(other): C++ default arguments are empty filter objects; C# defaults must be constants, so null stands in and must be read as an empty filter
	/// <summary>
	/// Cast a ray, allows collecting multiple hits. Note that this version is more flexible but also slightly slower than the CastRay function that returns only a single hit.
	/// If you want the surface normal of the hit use Body::GetWorldSpaceSurfaceNormal(collected sub shape ID, inRay.GetPointOnRay(collected fraction)) on body with collected body ID.
	/// </summary>
	public void CastRay(in RRayCast inRay, in RayCastSettings inRayCastSettings, CastRayCollector ioCollector, BroadPhaseLayerFilter inBroadPhaseLayerFilter = null, ObjectLayerFilter inObjectLayerFilter = null, BodyFilter inBodyFilter = null, ShapeFilter inShapeFilter = null)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("CastRay");
#endif

		// Do broadphase test, note that the broadphase uses floats so we drop precision here
		CastRay_MyCollector_2 collector = new CastRay_MyCollector_2(inRay, inRayCastSettings, ioCollector, mBodyLockInterface, inBodyFilter, inShapeFilter);
		mBroadPhaseQuery.CastRay(new RayCast(inRay), collector, inBroadPhaseLayerFilter, inObjectLayerFilter);
	}

	// PORT-TODO(type): BodyID is not in the brief's struct-or-class table; written as a struct (in)
	private class CollidePoint_MyCollector : CollideShapeBodyCollector
	{
		public CollidePoint_MyCollector(RVec3Arg inPoint, CollidePointCollector ioCollector, BodyLockInterface inBodyLockInterface, BodyFilter inBodyFilter, ShapeFilter inShapeFilter) : base(ioCollector)
		{
			mPoint = inPoint;
			mCollector = ioCollector;
			mBodyLockInterface = inBodyLockInterface;
			mBodyFilter = inBodyFilter;
			mShapeFilter = inShapeFilter;
		}

		// PORT-TODO(type): BodyID is not in the brief's struct-or-class table; written as a struct (in)
		public override void AddHit(in BodyID inResult)
		{
			// Only test shape if it passes the body filter
			if (mBodyFilter.ShouldCollide(inResult))
			{
				// Lock the body
				using var @lock = new BodyLockRead(mBodyLockInterface, inResult);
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
		CollidePointCollector mCollector;
		BodyLockInterface mBodyLockInterface;
		BodyFilter mBodyFilter;
		ShapeFilter mShapeFilter;
	}

	// PORT-TODO(other): C++ default arguments are empty filter objects; C# defaults must be constants, so null stands in and must be read as an empty filter
	/// <summary>
	/// Check if inPoint is inside any shapes. For this tests all shapes are treated as if they were solid.
	/// For a mesh shape, this test will only provide sensible information if the mesh is a closed manifold.
	/// For each shape that collides, ioCollector will receive a hit
	/// </summary>
	public void CollidePoint(RVec3Arg inPoint, CollidePointCollector ioCollector, BroadPhaseLayerFilter inBroadPhaseLayerFilter = null, ObjectLayerFilter inObjectLayerFilter = null, BodyFilter inBodyFilter = null, ShapeFilter inShapeFilter = null)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("CollidePoint");
#endif

		// Do broadphase test (note: truncates double to single precision since the broadphase uses single precision)
		CollidePoint_MyCollector collector = new CollidePoint_MyCollector(inPoint, ioCollector, mBodyLockInterface, inBodyFilter, inShapeFilter);
		mBroadPhaseQuery.CollidePoint(new Vec3(inPoint), collector, inBroadPhaseLayerFilter, inObjectLayerFilter);
	}

	// PORT-TODO(type): BodyID is not in the brief's struct-or-class table; written as a struct (in)
	// PORT-TODO(type): mCollideShapeSettings is a const reference to a struct held by a class; C# class fields cannot be ref, so it is held by copy (the source is const)
	private class CollideShape_MyCollector : CollideShapeBodyCollector
	{
		public CollideShape_MyCollector(Shape inShape, Vec3Arg inShapeScale, RMat44Arg inCenterOfMassTransform, in CollideShapeSettings inCollideShapeSettings, RVec3Arg inBaseOffset, CollideShapeCollector ioCollector, BodyLockInterface inBodyLockInterface, BodyFilter inBodyFilter, ShapeFilter inShapeFilter) : base(ioCollector)
		{
			mShape = inShape;
			mShapeScale = inShapeScale;
			mCenterOfMassTransform = inCenterOfMassTransform;
			mCollideShapeSettings = inCollideShapeSettings;
			mBaseOffset = inBaseOffset;
			mCollector = ioCollector;
			mBodyLockInterface = inBodyLockInterface;
			mBodyFilter = inBodyFilter;
			mShapeFilter = inShapeFilter;
		}

		// PORT-TODO(type): BodyID is not in the brief's struct-or-class table; written as a struct (in)
		public override void AddHit(in BodyID inResult)
		{
			// Only test shape if it passes the body filter
			if (mBodyFilter.ShouldCollide(inResult))
			{
				// Lock the body
				using var @lock = new BodyLockRead(mBodyLockInterface, inResult);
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

		Shape mShape;
		Vec3 mShapeScale;
		RMat44 mCenterOfMassTransform;
		// PORT-TODO(type): mCollideShapeSettings is a const reference to a struct held by a class; C# class fields cannot be ref, so it is held by copy (the source is const)
		CollideShapeSettings mCollideShapeSettings;
		RVec3 mBaseOffset;
		CollideShapeCollector mCollector;
		BodyLockInterface mBodyLockInterface;
		BodyFilter mBodyFilter;
		ShapeFilter mShapeFilter;
	}

	// PORT-TODO(other): C++ default arguments are empty filter objects; C# defaults must be constants, so null stands in and must be read as an empty filter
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
	public void CollideShape(Shape inShape, Vec3Arg inShapeScale, RMat44Arg inCenterOfMassTransform, in CollideShapeSettings inCollideShapeSettings, RVec3Arg inBaseOffset, CollideShapeCollector ioCollector, BroadPhaseLayerFilter inBroadPhaseLayerFilter = null, ObjectLayerFilter inObjectLayerFilter = null, BodyFilter inBodyFilter = null, ShapeFilter inShapeFilter = null)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("CollideShape");
#endif

		// Calculate bounds for shape and expand by max separation distance
		AABox bounds = inShape.GetWorldSpaceBounds(inCenterOfMassTransform, inShapeScale);
		bounds.ExpandBy(Vec3.sReplicate(inCollideShapeSettings.mMaxSeparationDistance));

		// Do broadphase test
		CollideShape_MyCollector collector = new CollideShape_MyCollector(inShape, inShapeScale, inCenterOfMassTransform, inCollideShapeSettings, inBaseOffset, ioCollector, mBodyLockInterface, inBodyFilter, inShapeFilter);
		mBroadPhaseQuery.CollideAABox(bounds, collector, inBroadPhaseLayerFilter, inObjectLayerFilter);
	}

	// PORT-TODO(other): C++ default arguments are empty filter objects; C# defaults must be constants, so null stands in and must be read as an empty filter
	/// <summary>
	/// Same as CollideShape, but uses InternalEdgeRemovingCollector to remove internal edges from the collision results (a.k.a. ghost collisions)
	/// </summary>
	public void CollideShapeWithInternalEdgeRemoval(Shape inShape, Vec3Arg inShapeScale, RMat44Arg inCenterOfMassTransform, in CollideShapeSettings inCollideShapeSettings, RVec3Arg inBaseOffset, CollideShapeCollector ioCollector, BroadPhaseLayerFilter inBroadPhaseLayerFilter = null, ObjectLayerFilter inObjectLayerFilter = null, BodyFilter inBodyFilter = null, ShapeFilter inShapeFilter = null)
	{
		// We require these settings for internal edge removal to work
		CollideShapeSettings settings = inCollideShapeSettings;
		settings.mActiveEdgeMode = EActiveEdgeMode.CollideWithAll;
		settings.mCollectFacesMode = ECollectFacesMode.CollectFaces;

		InternalEdgeRemovingCollector wrapper = new InternalEdgeRemovingCollector(ioCollector, settings.mInternalEdgeRemovalVertexToleranceSq);
		CollideShape(inShape, inShapeScale, inCenterOfMassTransform, settings, inBaseOffset, wrapper, inBroadPhaseLayerFilter, inObjectLayerFilter, inBodyFilter, inShapeFilter);
	}

	// PORT-TODO(type): BroadPhaseCastResult is not in the brief's struct-or-class table; written as a struct (in)
	// PORT-TODO(type): mShapeCastSettings is a const reference to a struct held by a class; C# class fields cannot be ref, so it is held by copy (the source is const)
	private class CastShape_MyCollector : CastShapeBodyCollector
	{
		public CastShape_MyCollector(in RShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, RVec3Arg inBaseOffset, CastShapeCollector ioCollector, BodyLockInterface inBodyLockInterface, BodyFilter inBodyFilter, ShapeFilter inShapeFilter) : base(ioCollector)
		{
			mShapeCast = inShapeCast;
			mShapeCastSettings = inShapeCastSettings;
			mBaseOffset = inBaseOffset;
			mCollector = ioCollector;
			mBodyLockInterface = inBodyLockInterface;
			mBodyFilter = inBodyFilter;
			mShapeFilter = inShapeFilter;
		}

		public override void AddHit(in BroadPhaseCastResult inResult)
		{
			JPH.Assert(inResult.mFraction <= (0.0f < mCollector.GetEarlyOutFraction() ? mCollector.GetEarlyOutFraction() : 0.0f), "This hit should not have been passed on to the collector");

			// Only test shape if it passes the body filter
			if (mBodyFilter.ShouldCollide(inResult.mBodyID))
			{
				// Lock the body
				using var @lock = new BodyLockRead(mBodyLockInterface, inResult.mBodyID);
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

		RShapeCast mShapeCast;
		// PORT-TODO(type): mShapeCastSettings is a const reference to a struct held by a class; C# class fields cannot be ref, so it is held by copy (the source is const)
		ShapeCastSettings mShapeCastSettings;
		RVec3 mBaseOffset;
		CastShapeCollector mCollector;
		BodyLockInterface mBodyLockInterface;
		BodyFilter mBodyFilter;
		ShapeFilter mShapeFilter;
	}

	// PORT-TODO(other): C++ default arguments are empty filter objects; C# defaults must be constants, so null stands in and must be read as an empty filter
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
	public void CastShape(in RShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, RVec3Arg inBaseOffset, CastShapeCollector ioCollector, BroadPhaseLayerFilter inBroadPhaseLayerFilter = null, ObjectLayerFilter inObjectLayerFilter = null, BodyFilter inBodyFilter = null, ShapeFilter inShapeFilter = null)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("CastShape");
#endif

		// Calculate bounds for shape and expand by extra convex radius
		AABox bounds = inShapeCast.mShapeWorldBounds;
		bounds.ExpandBy(Vec3.sReplicate(inShapeCastSettings.mExtraConvexRadius));

		// Do broadphase test
		CastShape_MyCollector collector = new CastShape_MyCollector(inShapeCast, inShapeCastSettings, inBaseOffset, ioCollector, mBodyLockInterface, inBodyFilter, inShapeFilter);
		mBroadPhaseQuery.CastAABox(new AABoxCast(bounds, inShapeCast.mDirection), collector, inBroadPhaseLayerFilter, inObjectLayerFilter);
	}

	// PORT-TODO(type): BodyID is not in the brief's struct-or-class table; written as a struct (in)
	// PORT-TODO(type): mBox is a const reference to a struct held by a class; C# class fields cannot be ref, so it is held by copy (the source is const)
	private class CollectTransformedShapes_MyCollector : CollideShapeBodyCollector
	{
		public CollectTransformedShapes_MyCollector(in AABox inBox, TransformedShapeCollector ioCollector, BodyLockInterface inBodyLockInterface, BodyFilter inBodyFilter, ShapeFilter inShapeFilter) : base(ioCollector)
		{
			mBox = inBox;
			mCollector = ioCollector;
			mBodyLockInterface = inBodyLockInterface;
			mBodyFilter = inBodyFilter;
			mShapeFilter = inShapeFilter;
		}

		// PORT-TODO(type): BodyID is not in the brief's struct-or-class table; written as a struct (in)
		public override void AddHit(in BodyID inResult)
		{
			// Only test shape if it passes the body filter
			if (mBodyFilter.ShouldCollide(inResult))
			{
				// Lock the body
				using var @lock = new BodyLockRead(mBodyLockInterface, inResult);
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

		// PORT-TODO(type): mBox is a const reference to a struct held by a class; C# class fields cannot be ref, so it is held by copy (the source is const)
		AABox mBox;
		TransformedShapeCollector mCollector;
		BodyLockInterface mBodyLockInterface;
		BodyFilter mBodyFilter;
		ShapeFilter mShapeFilter;
	}

	// PORT-TODO(other): C++ default arguments are empty filter objects; C# defaults must be constants, so null stands in and must be read as an empty filter
	/// <summary>
	/// Collect all leaf transformed shapes that fall inside world space box inBox
	/// </summary>
	public void CollectTransformedShapes(in AABox inBox, TransformedShapeCollector ioCollector, BroadPhaseLayerFilter inBroadPhaseLayerFilter = null, ObjectLayerFilter inObjectLayerFilter = null, BodyFilter inBodyFilter = null, ShapeFilter inShapeFilter = null)
	{
		// Do broadphase test
		CollectTransformedShapes_MyCollector collector = new CollectTransformedShapes_MyCollector(inBox, ioCollector, mBodyLockInterface, inBodyFilter, inShapeFilter);
		mBroadPhaseQuery.CollideAABox(inBox, collector, inBroadPhaseLayerFilter, inObjectLayerFilter);
	}

	private BodyLockInterface? mBodyLockInterface = null;
	private BroadPhaseQuery? mBroadPhaseQuery = null;
}
