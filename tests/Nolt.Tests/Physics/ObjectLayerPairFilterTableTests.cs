// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class ObjectLayerPairFilterTableTests
{
	[Fact]
	public void ObjectLayerPairFilterTableTest()
	{
		// Init object layers
		ObjectLayerPairFilterTable objVsObjFilter = new(Layers.NUM_LAYERS);
		objVsObjFilter.EnableCollision(Layers.MOVING, Layers.NON_MOVING);
		objVsObjFilter.EnableCollision(Layers.MOVING, Layers.MOVING);
		objVsObjFilter.EnableCollision(Layers.MOVING, Layers.SENSOR);
		objVsObjFilter.EnableCollision(Layers.LQ_DEBRIS, Layers.NON_MOVING);
		objVsObjFilter.EnableCollision(Layers.HQ_DEBRIS, Layers.NON_MOVING);
		objVsObjFilter.EnableCollision(Layers.HQ_DEBRIS, Layers.MOVING);

		// Check collision pairs
		CHECK(!objVsObjFilter.ShouldCollide(Layers.NON_MOVING, Layers.NON_MOVING));
		CHECK(objVsObjFilter.ShouldCollide(Layers.NON_MOVING, Layers.MOVING));
		CHECK(objVsObjFilter.ShouldCollide(Layers.NON_MOVING, Layers.HQ_DEBRIS));
		CHECK(objVsObjFilter.ShouldCollide(Layers.NON_MOVING, Layers.LQ_DEBRIS));
		CHECK(!objVsObjFilter.ShouldCollide(Layers.NON_MOVING, Layers.SENSOR));

		CHECK(objVsObjFilter.ShouldCollide(Layers.MOVING, Layers.NON_MOVING));
		CHECK(objVsObjFilter.ShouldCollide(Layers.MOVING, Layers.MOVING));
		CHECK(objVsObjFilter.ShouldCollide(Layers.MOVING, Layers.HQ_DEBRIS));
		CHECK(!objVsObjFilter.ShouldCollide(Layers.MOVING, Layers.LQ_DEBRIS));
		CHECK(objVsObjFilter.ShouldCollide(Layers.MOVING, Layers.SENSOR));

		CHECK(objVsObjFilter.ShouldCollide(Layers.HQ_DEBRIS, Layers.NON_MOVING));
		CHECK(objVsObjFilter.ShouldCollide(Layers.HQ_DEBRIS, Layers.MOVING));
		CHECK(!objVsObjFilter.ShouldCollide(Layers.HQ_DEBRIS, Layers.HQ_DEBRIS));
		CHECK(!objVsObjFilter.ShouldCollide(Layers.HQ_DEBRIS, Layers.LQ_DEBRIS));
		CHECK(!objVsObjFilter.ShouldCollide(Layers.HQ_DEBRIS, Layers.SENSOR));

		CHECK(objVsObjFilter.ShouldCollide(Layers.LQ_DEBRIS, Layers.NON_MOVING));
		CHECK(!objVsObjFilter.ShouldCollide(Layers.LQ_DEBRIS, Layers.MOVING));
		CHECK(!objVsObjFilter.ShouldCollide(Layers.LQ_DEBRIS, Layers.HQ_DEBRIS));
		CHECK(!objVsObjFilter.ShouldCollide(Layers.LQ_DEBRIS, Layers.LQ_DEBRIS));
		CHECK(!objVsObjFilter.ShouldCollide(Layers.LQ_DEBRIS, Layers.SENSOR));

		CHECK(!objVsObjFilter.ShouldCollide(Layers.SENSOR, Layers.NON_MOVING));
		CHECK(objVsObjFilter.ShouldCollide(Layers.SENSOR, Layers.MOVING));
		CHECK(!objVsObjFilter.ShouldCollide(Layers.SENSOR, Layers.HQ_DEBRIS));
		CHECK(!objVsObjFilter.ShouldCollide(Layers.SENSOR, Layers.LQ_DEBRIS));
		CHECK(!objVsObjFilter.ShouldCollide(Layers.SENSOR, Layers.SENSOR));

		// Init broad phase layers
		BroadPhaseLayerInterfaceTable bpLayerInterface = new(Layers.NUM_LAYERS, BroadPhaseLayers.NUM_LAYERS);
		bpLayerInterface.MapObjectToBroadPhaseLayer(Layers.NON_MOVING, BroadPhaseLayers.NON_MOVING);
		bpLayerInterface.MapObjectToBroadPhaseLayer(Layers.MOVING, BroadPhaseLayers.MOVING);
		bpLayerInterface.MapObjectToBroadPhaseLayer(Layers.HQ_DEBRIS, BroadPhaseLayers.MOVING);
		bpLayerInterface.MapObjectToBroadPhaseLayer(Layers.LQ_DEBRIS, BroadPhaseLayers.LQ_DEBRIS);
		bpLayerInterface.MapObjectToBroadPhaseLayer(Layers.SENSOR, BroadPhaseLayers.SENSOR);

		// Init object vs broad phase layer filter
		ObjectVsBroadPhaseLayerFilterTable objVsBpFilter = new(bpLayerInterface, BroadPhaseLayers.NUM_LAYERS, objVsObjFilter, Layers.NUM_LAYERS);

		// Check collision pairs
		CHECK(!objVsBpFilter.ShouldCollide(Layers.NON_MOVING, BroadPhaseLayers.NON_MOVING));
		CHECK(objVsBpFilter.ShouldCollide(Layers.NON_MOVING, BroadPhaseLayers.MOVING));
		CHECK(objVsBpFilter.ShouldCollide(Layers.NON_MOVING, BroadPhaseLayers.LQ_DEBRIS));
		CHECK(!objVsBpFilter.ShouldCollide(Layers.NON_MOVING, BroadPhaseLayers.SENSOR));

		CHECK(objVsBpFilter.ShouldCollide(Layers.MOVING, BroadPhaseLayers.NON_MOVING));
		CHECK(objVsBpFilter.ShouldCollide(Layers.MOVING, BroadPhaseLayers.MOVING));
		CHECK(!objVsBpFilter.ShouldCollide(Layers.MOVING, BroadPhaseLayers.LQ_DEBRIS));
		CHECK(objVsBpFilter.ShouldCollide(Layers.MOVING, BroadPhaseLayers.SENSOR));

		CHECK(objVsBpFilter.ShouldCollide(Layers.HQ_DEBRIS, BroadPhaseLayers.NON_MOVING));
		CHECK(objVsBpFilter.ShouldCollide(Layers.HQ_DEBRIS, BroadPhaseLayers.MOVING));
		CHECK(!objVsBpFilter.ShouldCollide(Layers.HQ_DEBRIS, BroadPhaseLayers.LQ_DEBRIS));
		CHECK(!objVsBpFilter.ShouldCollide(Layers.HQ_DEBRIS, BroadPhaseLayers.SENSOR));

		CHECK(objVsBpFilter.ShouldCollide(Layers.LQ_DEBRIS, BroadPhaseLayers.NON_MOVING));
		CHECK(!objVsBpFilter.ShouldCollide(Layers.LQ_DEBRIS, BroadPhaseLayers.MOVING));
		CHECK(!objVsBpFilter.ShouldCollide(Layers.LQ_DEBRIS, BroadPhaseLayers.LQ_DEBRIS));
		CHECK(!objVsBpFilter.ShouldCollide(Layers.LQ_DEBRIS, BroadPhaseLayers.SENSOR));

		CHECK(!objVsBpFilter.ShouldCollide(Layers.SENSOR, BroadPhaseLayers.NON_MOVING));
		CHECK(objVsBpFilter.ShouldCollide(Layers.SENSOR, BroadPhaseLayers.MOVING));
		CHECK(!objVsBpFilter.ShouldCollide(Layers.SENSOR, BroadPhaseLayers.LQ_DEBRIS));
		CHECK(!objVsBpFilter.ShouldCollide(Layers.SENSOR, BroadPhaseLayers.SENSOR));
	}

	[Fact]
	public void ObjectLayerPairFilterTableTest2()
	{
		const int n = 10;

		System.ValueTuple<ObjectLayer, ObjectLayer>[] pairs = {
			((ObjectLayer)0, (ObjectLayer)0),
			((ObjectLayer)9, (ObjectLayer)9),
			((ObjectLayer)1, (ObjectLayer)3),
			((ObjectLayer)3, (ObjectLayer)1),
			((ObjectLayer)5, (ObjectLayer)7),
			((ObjectLayer)7, (ObjectLayer)5)
		};

		foreach (var p in pairs)
		{
			ObjectLayerPairFilterTable objVsObjFilter = new(n);
			objVsObjFilter.EnableCollision(p.Item1, p.Item2);

			for (ObjectLayer i = 0; i < n; ++i)
				for (ObjectLayer j = 0; j < n; ++j)
				{
					bool shouldCollide = (i == p.Item1 && j == p.Item2) || (i == p.Item2 && j == p.Item1);
					CHECK(objVsObjFilter.ShouldCollide(i, j) == shouldCollide);
				}
		}
	}
}
