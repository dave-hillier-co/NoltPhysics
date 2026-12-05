// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class LoadSaveBinaryTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Tests the binary serialization system by creating a number of shapes, storing them, loading them and then simulating them.";
	}

	// See: Test
	public override void Initialize()
	{
		// Create scene
		PhysicsScene scene = LoadSaveSceneTest.sCreateScene();

		{
			// Create a new scene by instantiating the scene in a physics system and then converting it back to a scene
			PhysicsSystem system = new PhysicsSystem();
			BPLayerInterfaceImpl layer_interface = new BPLayerInterfaceImpl();
			ObjectVsBroadPhaseLayerFilterImpl object_vs_broadphase_layer_filter = new ObjectVsBroadPhaseLayerFilterImpl();
			ObjectLayerPairFilterImpl object_vs_object_layer_filter = new ObjectLayerPairFilterImpl();
			system.Init(mPhysicsSystem.GetMaxBodies(), 0, 1024, 1024, layer_interface, object_vs_broadphase_layer_filter, object_vs_object_layer_filter);
			scene.CreateBodies(system);
			PhysicsScene scene_copy = new PhysicsScene();
			scene_copy.FromPhysicsSystem(system);

			// Replace the original scene
			scene = scene_copy;
		}

		System.IO.MemoryStream data = new System.IO.MemoryStream();

		// Write scene
		{
			StreamOutWrapper stream_out = new StreamOutWrapper(data);
			scene.SaveBinaryState(stream_out, true, true);
		}

		// Clear scene
		scene = null;

		// Read scene back in
		{
			data.Position = 0; // stringstream keeps separate put and get positions
			StreamInWrapper stream_in = new StreamInWrapper(data);
			Result<PhysicsScene> result = PhysicsScene.RestoreFromBinaryState(stream_in);
			if (result.HasError)
				FatalError(result.GetError());
			scene = result.Get();
		}

		// Instantiate scene
		scene.CreateBodies(mPhysicsSystem);
	}
}
