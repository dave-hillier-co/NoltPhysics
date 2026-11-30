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

		ObjectLayerPairFilterMask pairFilter = new();

		ObjectLayer layer1 = ObjectLayerPairFilterMask.sGetObjectLayer(FilterDefault, FilterAll);
		ObjectLayer layer2 = ObjectLayerPairFilterMask.sGetObjectLayer(FilterStatic, FilterAll);
		CHECK(pairFilter.ShouldCollide(layer1, layer2));
		CHECK(pairFilter.ShouldCollide(layer2, layer1));

		layer1 = ObjectLayerPairFilterMask.sGetObjectLayer(FilterDefault, FilterStatic);
		layer2 = ObjectLayerPairFilterMask.sGetObjectLayer(FilterStatic, FilterDefault);
		CHECK(pairFilter.ShouldCollide(layer1, layer2));
		CHECK(pairFilter.ShouldCollide(layer2, layer1));

		layer1 = ObjectLayerPairFilterMask.sGetObjectLayer(FilterDefault, FilterDefault);
		layer2 = ObjectLayerPairFilterMask.sGetObjectLayer(FilterStatic, FilterDefault);
		CHECK(!pairFilter.ShouldCollide(layer1, layer2));
		CHECK(!pairFilter.ShouldCollide(layer2, layer1));

		layer1 = ObjectLayerPairFilterMask.sGetObjectLayer(FilterDefault, FilterStatic);
		layer2 = ObjectLayerPairFilterMask.sGetObjectLayer(FilterStatic, FilterStatic);
		CHECK(!pairFilter.ShouldCollide(layer1, layer2));
		CHECK(!pairFilter.ShouldCollide(layer2, layer1));

		layer1 = ObjectLayerPairFilterMask.sGetObjectLayer(FilterDefault | FilterDebris, FilterAll);
		layer2 = ObjectLayerPairFilterMask.sGetObjectLayer(FilterStatic, FilterStatic);
		CHECK(!pairFilter.ShouldCollide(layer1, layer2));
		CHECK(!pairFilter.ShouldCollide(layer2, layer1));

		BroadPhaseLayerInterfaceMask bpInterface = new(4);
		bpInterface.ConfigureLayer(new BroadPhaseLayer(0), FilterDefault, 0); // Default goes to 0
		bpInterface.ConfigureLayer(new BroadPhaseLayer(1), FilterStatic, FilterSensor); // Static but not sensor goes to 1
		bpInterface.ConfigureLayer(new BroadPhaseLayer(2), FilterStatic, 0); // Everything else static goes to 2
		// Last layer is for everything else

		CHECK(bpInterface.GetBroadPhaseLayer(ObjectLayerPairFilterMask.sGetObjectLayer(FilterDefault)) == new BroadPhaseLayer(0));
		CHECK(bpInterface.GetBroadPhaseLayer(ObjectLayerPairFilterMask.sGetObjectLayer(FilterAll)) == new BroadPhaseLayer(0));
		CHECK(bpInterface.GetBroadPhaseLayer(ObjectLayerPairFilterMask.sGetObjectLayer(FilterStatic)) == new BroadPhaseLayer(1));
		CHECK(bpInterface.GetBroadPhaseLayer(ObjectLayerPairFilterMask.sGetObjectLayer(FilterStatic | FilterSensor)) == new BroadPhaseLayer(2));
		CHECK(bpInterface.GetBroadPhaseLayer(ObjectLayerPairFilterMask.sGetObjectLayer(FilterDebris)) == new BroadPhaseLayer(3));

		ObjectVsBroadPhaseLayerFilterMask bpFilter = new(bpInterface);

		CHECK(bpFilter.ShouldCollide(ObjectLayerPairFilterMask.sGetObjectLayer(FilterAll, FilterDefault), new BroadPhaseLayer(0)));
		CHECK(!bpFilter.ShouldCollide(ObjectLayerPairFilterMask.sGetObjectLayer(FilterAll, FilterDefault), new BroadPhaseLayer(1)));
		CHECK(!bpFilter.ShouldCollide(ObjectLayerPairFilterMask.sGetObjectLayer(FilterAll, FilterDefault), new BroadPhaseLayer(2)));
		CHECK(bpFilter.ShouldCollide(ObjectLayerPairFilterMask.sGetObjectLayer(FilterAll, FilterDefault), new BroadPhaseLayer(3)));

		CHECK(!bpFilter.ShouldCollide(ObjectLayerPairFilterMask.sGetObjectLayer(FilterAll, FilterStatic), new BroadPhaseLayer(0)));
		CHECK(bpFilter.ShouldCollide(ObjectLayerPairFilterMask.sGetObjectLayer(FilterAll, FilterStatic), new BroadPhaseLayer(1)));
		CHECK(bpFilter.ShouldCollide(ObjectLayerPairFilterMask.sGetObjectLayer(FilterAll, FilterStatic), new BroadPhaseLayer(2)));
		CHECK(bpFilter.ShouldCollide(ObjectLayerPairFilterMask.sGetObjectLayer(FilterAll, FilterStatic), new BroadPhaseLayer(3)));

		CHECK(!bpFilter.ShouldCollide(ObjectLayerPairFilterMask.sGetObjectLayer(FilterAll, FilterSensor), new BroadPhaseLayer(0)));
		CHECK(!bpFilter.ShouldCollide(ObjectLayerPairFilterMask.sGetObjectLayer(FilterAll, FilterSensor), new BroadPhaseLayer(1)));
		CHECK(!bpFilter.ShouldCollide(ObjectLayerPairFilterMask.sGetObjectLayer(FilterAll, FilterSensor), new BroadPhaseLayer(2)));
		CHECK(bpFilter.ShouldCollide(ObjectLayerPairFilterMask.sGetObjectLayer(FilterAll, FilterSensor), new BroadPhaseLayer(3)));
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

		ObjectLayerPairFilterMask pairFilter = new();

		uint NUM_BROAD_PHASE_LAYERS = 2;
		BroadPhaseLayer BP_LAYER_STATIC = new(0);
		BroadPhaseLayer BP_LAYER_DYNAMIC = new(1);
		BroadPhaseLayerInterfaceMask bpInterface = new(NUM_BROAD_PHASE_LAYERS);
		bpInterface.ConfigureLayer(BP_LAYER_STATIC, GROUP_STATIC, 0); // Anything that has the static bit set goes into the static broadphase layer
		bpInterface.ConfigureLayer(BP_LAYER_DYNAMIC, GROUP_FLOOR1 | GROUP_FLOOR2 | GROUP_FLOOR3, 0); // Anything that has one of the floor bits set goes into the dynamic broadphase layer

		ObjectVsBroadPhaseLayerFilterMask bpFilter = new(bpInterface);

		PhysicsSystem system = new();
		system.Init(1024, 0, 1024, 1024, bpInterface, bpFilter, pairFilter);
		BodyInterface bodyInterface = system.GetBodyInterface();

		// Create 3 floors, each colliding with a different group
		Shape floorShape = new BoxShape(new Vec3(10, 0.1f, 10));
		BodyID ground = bodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(20, 0.1f, 20)), RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, ObjectLayerPairFilterMask.sGetObjectLayer(GROUP_STATIC, GROUP_FLOOR1)), EActivation.DontActivate);
		BodyID floor1 = bodyInterface.CreateAndAddBody(new BodyCreationSettings(floorShape, new RVec3(0, 2, 0), Quat.sIdentity(), EMotionType.Static, ObjectLayerPairFilterMask.sGetObjectLayer(GROUP_STATIC, GROUP_FLOOR1)), EActivation.DontActivate);
		BodyID floor2 = bodyInterface.CreateAndAddBody(new BodyCreationSettings(floorShape, new RVec3(0, 4, 0), Quat.sIdentity(), EMotionType.Static, ObjectLayerPairFilterMask.sGetObjectLayer(GROUP_STATIC, GROUP_FLOOR2)), EActivation.DontActivate);
		BodyID floor3 = bodyInterface.CreateAndAddBody(new BodyCreationSettings(floorShape, new RVec3(0, 6, 0), Quat.sIdentity(), EMotionType.Static, ObjectLayerPairFilterMask.sGetObjectLayer(GROUP_STATIC, GROUP_FLOOR3)), EActivation.DontActivate);

		// Create dynamic bodies, each colliding with a different floor
		Shape boxShape = new BoxShape(Vec3.sReplicate(0.5f));
		BodyID dynamicFloor1 = bodyInterface.CreateAndAddBody(new BodyCreationSettings(boxShape, new RVec3(0, 8, 0), Quat.sIdentity(), EMotionType.Dynamic, ObjectLayerPairFilterMask.sGetObjectLayer(GROUP_FLOOR1, GROUP_ALL)), EActivation.Activate);
		BodyID dynamicFloor2 = bodyInterface.CreateAndAddBody(new BodyCreationSettings(boxShape, new RVec3(0, 9, 0), Quat.sIdentity(), EMotionType.Dynamic, ObjectLayerPairFilterMask.sGetObjectLayer(GROUP_FLOOR2, GROUP_ALL)), EActivation.Activate);
		BodyID dynamicFloor3 = bodyInterface.CreateAndAddBody(new BodyCreationSettings(boxShape, new RVec3(0, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, ObjectLayerPairFilterMask.sGetObjectLayer(GROUP_FLOOR3, GROUP_ALL)), EActivation.Activate);
		BodyID dynamicGround = bodyInterface.CreateAndAddBody(new BodyCreationSettings(boxShape, new RVec3(15, 8, 0), Quat.sIdentity(), EMotionType.Dynamic, ObjectLayerPairFilterMask.sGetObjectLayer(GROUP_FLOOR1, GROUP_ALL)), EActivation.Activate);

		// Start listening to collision events
		LoggingContactListener listener = new();
		system.SetContactListener(listener);

		// Simulate long enough for all objects to fall on the ground
		TempAllocatorImpl allocator = new(4 * 1024 * 1024);
		JobSystemSingleThreaded jobSystem = new(cMaxPhysicsJobs);
		for (int i = 0; i < 100; ++i)
			system.Update(1.0f / 60.0f, 1, allocator, jobSystem);

		// Dynamic 1 should rest on floor 1
		CHECK(listener.Contains(LoggingContactListener.EType.Add, dynamicFloor1, floor1));
		CHECK(!listener.Contains(LoggingContactListener.EType.Add, dynamicFloor1, floor2));
		CHECK(!listener.Contains(LoggingContactListener.EType.Add, dynamicFloor1, floor3));
		CHECK(!listener.Contains(LoggingContactListener.EType.Add, dynamicFloor1, ground));
		float tolerance = 1.1f * system.GetPhysicsSettings().mPenetrationSlop;
		CHECK_APPROX_EQUAL(bodyInterface.GetPosition(dynamicFloor1), new RVec3(0, (Real)2.6, 0), tolerance);

		// Dynamic 2 should rest on floor 2
		CHECK(!listener.Contains(LoggingContactListener.EType.Add, dynamicFloor2, floor1));
		CHECK(listener.Contains(LoggingContactListener.EType.Add, dynamicFloor2, floor2));
		CHECK(!listener.Contains(LoggingContactListener.EType.Add, dynamicFloor2, floor3));
		CHECK(!listener.Contains(LoggingContactListener.EType.Add, dynamicFloor2, ground));
		CHECK_APPROX_EQUAL(bodyInterface.GetPosition(dynamicFloor2), new RVec3(0, (Real)4.6, 0), tolerance);

		// Dynamic 3 should rest on floor 3
		CHECK(!listener.Contains(LoggingContactListener.EType.Add, dynamicFloor3, floor1));
		CHECK(!listener.Contains(LoggingContactListener.EType.Add, dynamicFloor3, floor2));
		CHECK(listener.Contains(LoggingContactListener.EType.Add, dynamicFloor3, floor3));
		CHECK(!listener.Contains(LoggingContactListener.EType.Add, dynamicFloor3, ground));
		CHECK_APPROX_EQUAL(bodyInterface.GetPosition(dynamicFloor3), new RVec3(0, (Real)6.6, 0), tolerance);

		// Dynamic 4 should rest on the ground floor
		CHECK(!listener.Contains(LoggingContactListener.EType.Add, dynamicGround, floor1));
		CHECK(!listener.Contains(LoggingContactListener.EType.Add, dynamicGround, floor2));
		CHECK(!listener.Contains(LoggingContactListener.EType.Add, dynamicGround, floor3));
		CHECK(listener.Contains(LoggingContactListener.EType.Add, dynamicGround, ground));
		CHECK_APPROX_EQUAL(bodyInterface.GetPosition(dynamicGround), new RVec3(15, (Real)0.6, 0), tolerance);
	}
}
