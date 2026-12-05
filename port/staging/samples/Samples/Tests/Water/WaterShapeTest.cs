// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class WaterShapeTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Shows buoyancy of various shapes.";
	}

	// Initialize the test
	public override void Initialize()
	{
		CreateFloor();

		// Create scaled box
		BodyID body_id = mBodyInterface.CreateBody(new BodyCreationSettings(new ScaledShape(new BoxShape(new Vec3(1.0f, 2.0f, 2.5f)), new Vec3(0.5f, 0.6f, -0.7f)), new RVec3(-10, 20, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING)).GetID();
		mBodyInterface.AddBody(body_id, EActivation.Activate);

		// Create box
		body_id = mBodyInterface.CreateBody(new BodyCreationSettings(new BoxShape(new Vec3(1.0f, 2.0f, 2.5f)), new RVec3(-7, 20, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING)).GetID();
		mBodyInterface.AddBody(body_id, EActivation.Activate);

		// Create sphere
		body_id = mBodyInterface.CreateBody(new BodyCreationSettings(new SphereShape(2.0f), new RVec3(-3, 20, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING)).GetID();
		mBodyInterface.AddBody(body_id, EActivation.Activate);

		// Create static compound
		StaticCompoundShapeSettings static_compound = new StaticCompoundShapeSettings();
		static_compound.AddShape(new Vec3(2.0f, 0, 0), Quat.sIdentity(), new SphereShape(2.0f));
		static_compound.AddShape(new Vec3(-1.0f, 0, 0), Quat.sIdentity(), new SphereShape(1.0f));

		body_id = mBodyInterface.CreateBody(new BodyCreationSettings(static_compound, new RVec3(3, 20, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING)).GetID();
		mBodyInterface.AddBody(body_id, EActivation.Activate);

		// Create tetrahedron
		List<Vec3> tetrahedron = new List<Vec3>();
		tetrahedron.Add(new Vec3(-2, 0, -2));
		tetrahedron.Add(new Vec3(0, 0, 2));
		tetrahedron.Add(new Vec3(2, 0, -2));
		tetrahedron.Add(new Vec3(0, -2, 0));
		ConvexHullShapeSettings tetrahedron_shape = new ConvexHullShapeSettings(tetrahedron);
		body_id = mBodyInterface.CreateBody(new BodyCreationSettings(tetrahedron_shape, new RVec3(10, 20, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING)).GetID();
		mBodyInterface.AddBody(body_id, EActivation.Activate);

		// Non-uniform scaled tetrahedron
		body_id = mBodyInterface.CreateBody(new BodyCreationSettings(new ScaledShapeSettings(tetrahedron_shape, new Vec3(1, -1.5f, 2.0f)), new RVec3(15, 20, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING)).GetID();
		mBodyInterface.AddBody(body_id, EActivation.Activate);

		// Create convex hull box
		List<Vec3> box = new List<Vec3>();
		box.Add(new Vec3(1.5f, 1.0f, 0.5f));
		box.Add(new Vec3(-1.5f, 1.0f, 0.5f));
		box.Add(new Vec3(1.5f, -1.0f, 0.5f));
		box.Add(new Vec3(-1.5f, -1.0f, 0.5f));
		box.Add(new Vec3(1.5f, 1.0f, -0.5f));
		box.Add(new Vec3(-1.5f, 1.0f, -0.5f));
		box.Add(new Vec3(1.5f, -1.0f, -0.5f));
		box.Add(new Vec3(-1.5f, -1.0f, -0.5f));
		body_id = mBodyInterface.CreateBody(new BodyCreationSettings(new ConvexHullShapeSettings(box), new RVec3(18, 20, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING)).GetID();
		mBodyInterface.AddBody(body_id, EActivation.Activate);

		// Create random convex shape
		var random = new Mt19937();
		var hull_size = new UniformRealDistribution<float>(0.1f, 1.9f);
		List<Vec3> points = new List<Vec3>();
		for (int j = 0; j < 20; ++j)
			points.Add(hull_size.Invoke(random) * Vec3.sRandom(random));
		body_id = mBodyInterface.CreateBody(new BodyCreationSettings(new ConvexHullShapeSettings(points), new RVec3(21, 20, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING)).GetID();
		mBodyInterface.AddBody(body_id, EActivation.Activate);

		// Create mutable compound
		MutableCompoundShapeSettings mutable_compound = new MutableCompoundShapeSettings();
		mutable_compound.AddShape(new Vec3(1.0f, 0, 0), Quat.sIdentity(), new BoxShape(new Vec3(0.5f, 0.75f, 1.0f)));
		mutable_compound.AddShape(new Vec3(-1.0f, 0, 0), Quat.sIdentity(), new SphereShape(1.0f));

		body_id = mBodyInterface.CreateBody(new BodyCreationSettings(mutable_compound, new RVec3(25, 20, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING)).GetID();
		mBodyInterface.AddBody(body_id, EActivation.Activate);

		// Create box with center of mass offset
		body_id = mBodyInterface.CreateBody(new BodyCreationSettings(new OffsetCenterOfMassShapeSettings(new Vec3(-1.0f, 0.0f, 0.0f), new BoxShape(new Vec3(2.0f, 0.25f, 0.25f))), new RVec3(30, 20, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING)).GetID();
		mBodyInterface.AddBody(body_id, EActivation.Activate);
	}

	private class PrePhysicsUpdate_MyCollector : CollideShapeBodyCollector
	{
		public PrePhysicsUpdate_MyCollector(PhysicsSystem inSystem, RVec3Arg inSurfacePosition, Vec3Arg inSurfaceNormal, float inDeltaTime)
		{
			mSystem = inSystem;
			mSurfacePosition = inSurfacePosition;
			mSurfaceNormal = inSurfaceNormal;
			mDeltaTime = inDeltaTime;
		}

		public override void AddHit(in BodyID inBodyID)
		{
			using var @lock = new BodyLockWrite(mSystem.GetBodyLockInterface(), inBodyID);
			Body body = @lock.GetBody();
			if (body.IsActive())
				body.ApplyBuoyancyImpulse(mSurfacePosition, mSurfaceNormal, 1.1f, 0.3f, 0.05f, Vec3.sZero(), mSystem.GetGravity(), mDeltaTime);
		}

		private PhysicsSystem mSystem;
		private RVec3 mSurfacePosition;
		private Vec3 mSurfaceNormal;
		private float mDeltaTime;
	}

	// Update the test, called before the physics update
	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		// Draw the water surface 5mm below actual surface to avoid z fighting with intersection shapes
		RVec3 surface_point = new RVec3(0, 10, 0);
		for (int i = -20; i <= 20; ++i)
		{
			mDebugRenderer.DrawLine(surface_point + new Vec3(5.0f * i, 0, -100), surface_point + new Vec3(5.0f * i, 0, 100), Color.sBlue);
			mDebugRenderer.DrawLine(surface_point + new Vec3(-100, 0, 5.0f * i), surface_point + new Vec3(100, 0, 5.0f * i), Color.sBlue);
		}

		// Broadphase results, will apply buoyancy to any body that intersects with the water volume
		PrePhysicsUpdate_MyCollector collector = new PrePhysicsUpdate_MyCollector(mPhysicsSystem, surface_point, Vec3.sAxisY(), inParams.mDeltaTime);

		// Apply buoyancy to all bodies that intersect with the water
		AABox water_box = new AABox(-new Vec3(100, 100, 100), new Vec3(100, 0, 100));
		water_box.Translate(new Vec3(surface_point));
		mPhysicsSystem.GetBroadPhaseQuery().CollideAABox(water_box, collector, new SpecifiedBroadPhaseLayerFilter(BroadPhaseLayers.MOVING), new SpecifiedObjectLayerFilter(Layers.MOVING));
	}
}
