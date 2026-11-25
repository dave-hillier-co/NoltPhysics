// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class ObjectLayerPairFilterMaskTests
{
	[Fact]
	public void ObjectLayerPairFilterMaskTest()
	{
		// Some example layers
		uint32 FilterDefault = 1; // Test the lowest bit
		uint32 FilterStatic = 2;
		uint32 FilterDebris = (uint32)1 << (16 / 2 - 1); // Test the highest bit
		uint32 FilterSensor = (uint32)1 << (16 / 2 - 2);
		uint32 FilterAll = FilterDefault | FilterStatic | FilterDebris | FilterSensor;

		ObjectLayerPairFilterMask pair_filter = new ObjectLayerPairFilterMask();

		ObjectLayer layer1 = ObjectLayerPairFilterMask.sGetObjectLayer(FilterDefault, FilterAll);
		ObjectLayer layer2 = ObjectLayerPairFilterMask.sGetObjectLayer(FilterStatic, FilterAll);
		CHECK(pair_filter.ShouldCollide(layer1, layer2));
		CHECK(pair_filter.ShouldCollide(layer2, layer1));

		layer1 = ObjectLayerPairFilterMask.sGetObjectLayer(FilterDefault, FilterStatic);
		layer2 = ObjectLayerPairFilterMask.sGetObjectLayer(FilterStatic, FilterDefault);
		CHECK(pair_filter.ShouldCollide(layer1, layer2));
		CHECK(pair_filter.ShouldCollide(layer2, layer1));

		layer1 = ObjectLayerPairFilterMask.sGetObjectLayer(FilterDefault, FilterDefault);
		layer2 = ObjectLayerPairFilterMask.sGetObjectLayer(FilterStatic, FilterDefault);
		CHECK(!pair_filter.ShouldCollide(layer1, layer2));
		CHECK(!pair_filter.ShouldCollide(layer2, layer1));

		layer1 = ObjectLayerPairFilterMask.sGetObjectLayer(FilterDefault, FilterStatic);
		layer2 = ObjectLayerPairFilterMask.sGetObjectLayer(FilterStatic, FilterStatic);
		CHECK(!pair_filter.ShouldCollide(layer1, layer2));
		CHECK(!pair_filter.ShouldCollide(layer2, layer1));

		layer1 = ObjectLayerPairFilterMask.sGetObjectLayer(FilterDefault | FilterDebris, FilterAll);
		layer2 = ObjectLayerPairFilterMask.sGetObjectLayer(FilterStatic, FilterStatic);
		CHECK(!pair_filter.ShouldCollide(layer1, layer2));
		CHECK(!pair_filter.ShouldCollide(layer2, layer1));

		BroadPhaseLayerInterfaceMask bp_interface = new BroadPhaseLayerInterfaceMask(4);
		bp_interface.ConfigureLayer(new BroadPhaseLayer(0), FilterDefault, 0); // Default goes to 0
		bp_interface.ConfigureLayer(new BroadPhaseLayer(1), FilterStatic, FilterSensor); // Static but not sensor goes to 1
		bp_interface.ConfigureLayer(new BroadPhaseLayer(2), FilterStatic, 0); // Everything else static goes to 2
		// Last layer is for everything else

		CHECK(bp_interface.GetBroadPhaseLayer(ObjectLayerPairFilterMask.sGetObjectLayer(FilterDefault)) == new BroadPhaseLayer(0));
		CHECK(bp_interface.GetBroadPhaseLayer(ObjectLayerPairFilterMask.sGetObjectLayer(FilterAll)) == new BroadPhaseLayer(0));
		CHECK(bp_interface.GetBroadPhaseLayer(ObjectLayerPairFilterMask.sGetObjectLayer(FilterStatic)) == new BroadPhaseLayer(1));
		CHECK(bp_interface.GetBroadPhaseLayer(ObjectLayerPairFilterMask.sGetObjectLayer(FilterStatic | FilterSensor)) == new BroadPhaseLayer(2));
		CHECK(bp_interface.GetBroadPhaseLayer(ObjectLayerPairFilterMask.sGetObjectLayer(FilterDebris)) == new BroadPhaseLayer(3));

		ObjectVsBroadPhaseLayerFilterMask bp_filter = new ObjectVsBroadPhaseLayerFilterMask(bp_interface);

		CHECK(bp_filter.ShouldCollide(ObjectLayerPairFilterMask.sGetObjectLayer(FilterAll, FilterDefault), new BroadPhaseLayer(0)));
		CHECK(!bp_filter.ShouldCollide(ObjectLayerPairFilterMask.sGetObjectLayer(FilterAll, FilterDefault), new BroadPhaseLayer(1)));
		CHECK(!bp_filter.ShouldCollide(ObjectLayerPairFilterMask.sGetObjectLayer(FilterAll, FilterDefault), new BroadPhaseLayer(2)));
		CHECK(bp_filter.ShouldCollide(ObjectLayerPairFilterMask.sGetObjectLayer(FilterAll, FilterDefault), new BroadPhaseLayer(3)));

		CHECK(!bp_filter.ShouldCollide(ObjectLayerPairFilterMask.sGetObjectLayer(FilterAll, FilterStatic), new BroadPhaseLayer(0)));
		CHECK(bp_filter.ShouldCollide(ObjectLayerPairFilterMask.sGetObjectLayer(FilterAll, FilterStatic), new BroadPhaseLayer(1)));
		CHECK(bp_filter.ShouldCollide(ObjectLayerPairFilterMask.sGetObjectLayer(FilterAll, FilterStatic), new BroadPhaseLayer(2)));
		CHECK(bp_filter.ShouldCollide(ObjectLayerPairFilterMask.sGetObjectLayer(FilterAll, FilterStatic), new BroadPhaseLayer(3)));

		CHECK(!bp_filter.ShouldCollide(ObjectLayerPairFilterMask.sGetObjectLayer(FilterAll, FilterSensor), new BroadPhaseLayer(0)));
		CHECK(!bp_filter.ShouldCollide(ObjectLayerPairFilterMask.sGetObjectLayer(FilterAll, FilterSensor), new BroadPhaseLayer(1)));
		CHECK(!bp_filter.ShouldCollide(ObjectLayerPairFilterMask.sGetObjectLayer(FilterAll, FilterSensor), new BroadPhaseLayer(2)));
		CHECK(bp_filter.ShouldCollide(ObjectLayerPairFilterMask.sGetObjectLayer(FilterAll, FilterSensor), new BroadPhaseLayer(3)));
	}

	[Fact]
	public void ThreeFloorTest()
	{
		// Define the group bits
		uint32 GROUP_STATIC = 1;
		uint32 GROUP_FLOOR1 = 2;
		uint32 GROUP_FLOOR2 = 4;
		uint32 GROUP_FLOOR3 = 8;
		uint32 GROUP_ALL = GROUP_STATIC | GROUP_FLOOR1 | GROUP_FLOOR2 | GROUP_FLOOR3;

		ObjectLayerPairFilterMask pair_filter = new ObjectLayerPairFilterMask();

		uint NUM_BROAD_PHASE_LAYERS = 2;
		BroadPhaseLayer BP_LAYER_STATIC = new BroadPhaseLayer(0);
		BroadPhaseLayer BP_LAYER_DYNAMIC = new BroadPhaseLayer(1);
		BroadPhaseLayerInterfaceMask bp_interface = new BroadPhaseLayerInterfaceMask(NUM_BROAD_PHASE_LAYERS);
		bp_interface.ConfigureLayer(BP_LAYER_STATIC, GROUP_STATIC, 0); // Anything that has the static bit set goes into the static broadphase layer
		bp_interface.ConfigureLayer(BP_LAYER_DYNAMIC, GROUP_FLOOR1 | GROUP_FLOOR2 | GROUP_FLOOR3, 0); // Anything that has one of the floor bits set goes into the dynamic broadphase layer

		ObjectVsBroadPhaseLayerFilterMask bp_filter = new ObjectVsBroadPhaseLayerFilterMask(bp_interface);

		PhysicsSystem system = new PhysicsSystem();
		system.Init(1024, 0, 1024, 1024, bp_interface, bp_filter, pair_filter);
		BodyInterface body_interface = system.GetBodyInterface();

		// Create 3 floors, each colliding with a different group
		Shape floor_shape = new BoxShape(new Vec3(10, 0.1f, 10));
		BodyID ground = body_interface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(20, 0.1f, 20)), RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, ObjectLayerPairFilterMask.sGetObjectLayer(GROUP_STATIC, GROUP_FLOOR1)), EActivation.DontActivate);
		BodyID floor1 = body_interface.CreateAndAddBody(new BodyCreationSettings(floor_shape, new RVec3(0, 2, 0), Quat.sIdentity(), EMotionType.Static, ObjectLayerPairFilterMask.sGetObjectLayer(GROUP_STATIC, GROUP_FLOOR1)), EActivation.DontActivate);
		BodyID floor2 = body_interface.CreateAndAddBody(new BodyCreationSettings(floor_shape, new RVec3(0, 4, 0), Quat.sIdentity(), EMotionType.Static, ObjectLayerPairFilterMask.sGetObjectLayer(GROUP_STATIC, GROUP_FLOOR2)), EActivation.DontActivate);
		BodyID floor3 = body_interface.CreateAndAddBody(new BodyCreationSettings(floor_shape, new RVec3(0, 6, 0), Quat.sIdentity(), EMotionType.Static, ObjectLayerPairFilterMask.sGetObjectLayer(GROUP_STATIC, GROUP_FLOOR3)), EActivation.DontActivate);

		// Create dynamic bodies, each colliding with a different floor
		Shape box_shape = new BoxShape(Vec3.sReplicate(0.5f));
		BodyID dynamic_floor1 = body_interface.CreateAndAddBody(new BodyCreationSettings(box_shape, new RVec3(0, 8, 0), Quat.sIdentity(), EMotionType.Dynamic, ObjectLayerPairFilterMask.sGetObjectLayer(GROUP_FLOOR1, GROUP_ALL)), EActivation.Activate);
		BodyID dynamic_floor2 = body_interface.CreateAndAddBody(new BodyCreationSettings(box_shape, new RVec3(0, 9, 0), Quat.sIdentity(), EMotionType.Dynamic, ObjectLayerPairFilterMask.sGetObjectLayer(GROUP_FLOOR2, GROUP_ALL)), EActivation.Activate);
		BodyID dynamic_floor3 = body_interface.CreateAndAddBody(new BodyCreationSettings(box_shape, new RVec3(0, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, ObjectLayerPairFilterMask.sGetObjectLayer(GROUP_FLOOR3, GROUP_ALL)), EActivation.Activate);
		BodyID dynamic_ground = body_interface.CreateAndAddBody(new BodyCreationSettings(box_shape, new RVec3(15, 8, 0), Quat.sIdentity(), EMotionType.Dynamic, ObjectLayerPairFilterMask.sGetObjectLayer(GROUP_FLOOR1, GROUP_ALL)), EActivation.Activate);

		// Start listening to collision events
		LoggingContactListener listener = new LoggingContactListener();
		system.SetContactListener(listener);

		// Simulate long enough for all objects to fall on the ground
		TempAllocatorImpl allocator = new TempAllocatorImpl(4 * 1024 * 1024);
		JobSystemSingleThreaded job_system = new JobSystemSingleThreaded(cMaxPhysicsJobs);
		for (int i = 0; i < 100; ++i)
			system.Update(1.0f / 60.0f, 1, allocator, job_system);

		// Dynamic 1 should rest on floor 1
		CHECK(listener.Contains(LoggingContactListener.EType.Add, dynamic_floor1, floor1));
		CHECK(!listener.Contains(LoggingContactListener.EType.Add, dynamic_floor1, floor2));
		CHECK(!listener.Contains(LoggingContactListener.EType.Add, dynamic_floor1, floor3));
		CHECK(!listener.Contains(LoggingContactListener.EType.Add, dynamic_floor1, ground));
		float tolerance = 1.1f * system.GetPhysicsSettings().mPenetrationSlop;
		// PORT-TODO(other): the _r real literal suffix has no rule; written as the float literal 2.6f
		CHECK_APPROX_EQUAL(body_interface.GetPosition(dynamic_floor1), new RVec3(0, 2.6f, 0), tolerance);

		// Dynamic 2 should rest on floor 2
		CHECK(!listener.Contains(LoggingContactListener.EType.Add, dynamic_floor2, floor1));
		CHECK(listener.Contains(LoggingContactListener.EType.Add, dynamic_floor2, floor2));
		CHECK(!listener.Contains(LoggingContactListener.EType.Add, dynamic_floor2, floor3));
		CHECK(!listener.Contains(LoggingContactListener.EType.Add, dynamic_floor2, ground));
		// PORT-TODO(other): the _r real literal suffix has no rule; written as the float literal 4.6f
		CHECK_APPROX_EQUAL(body_interface.GetPosition(dynamic_floor2), new RVec3(0, 4.6f, 0), tolerance);

		// Dynamic 3 should rest on floor 3
		CHECK(!listener.Contains(LoggingContactListener.EType.Add, dynamic_floor3, floor1));
		CHECK(!listener.Contains(LoggingContactListener.EType.Add, dynamic_floor3, floor2));
		CHECK(listener.Contains(LoggingContactListener.EType.Add, dynamic_floor3, floor3));
		CHECK(!listener.Contains(LoggingContactListener.EType.Add, dynamic_floor3, ground));
		// PORT-TODO(other): the _r real literal suffix has no rule; written as the float literal 6.6f
		CHECK_APPROX_EQUAL(body_interface.GetPosition(dynamic_floor3), new RVec3(0, 6.6f, 0), tolerance);

		// Dynamic 4 should rest on the ground floor
		CHECK(!listener.Contains(LoggingContactListener.EType.Add, dynamic_ground, floor1));
		CHECK(!listener.Contains(LoggingContactListener.EType.Add, dynamic_ground, floor2));
		CHECK(!listener.Contains(LoggingContactListener.EType.Add, dynamic_ground, floor3));
		CHECK(listener.Contains(LoggingContactListener.EType.Add, dynamic_ground, ground));
		// PORT-TODO(other): the _r real literal suffix has no rule; written as the float literal 0.6f
		CHECK_APPROX_EQUAL(body_interface.GetPosition(dynamic_ground), new RVec3(15, 0.6f, 0), tolerance);
	}
}
