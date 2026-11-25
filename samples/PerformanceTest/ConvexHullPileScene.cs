// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Jolt includes

// Local includes

// A scene that drops a number of complex convex hulls on a flat floor
public class ConvexHullPileScene : PerformanceTestScene
{
	public override string GetName()
	{
		return "ConvexHullPile";
	}

	public override bool Load(string inAssetPath)
	{
		var random = new Mt19937();
		var random_float = () => { return (float)random.Invoke() / (float)(random.max() - random.min()) * 2.0f - 1.0f; };

		List<Vec3> points = new List<Vec3>();
		int cNumPoints = 40;
		points.EnsureCapacity(cNumPoints);
		for (int i = 0; i < 100; ++i)
		{
			points.Clear();
			for (int j = 0; j < cNumPoints; ++j)
				points.Add(new Vec3(1.5f * random_float(), 0.5f * random_float(), 0.75f * random_float()));
			mShapes.Add(new ConvexHullShapeSettings(points).Create().Get());
		}

		return true;
	}

	public override void StartTest(PhysicsSystem inPhysicsSystem, EMotionQuality inMotionQuality)
	{
		BodyInterface bi = inPhysicsSystem.GetBodyInterface();

		// Create floor
		BodyCreationSettings floor = new BodyCreationSettings(new BoxShape(new Vec3(50.0f, 1.0f, 50.0f)), new RVec3(0, -(Real)0.5, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING);
		floor.mFriction = 1.0f;
		bi.CreateAndAddBody(floor, EActivation.DontActivate);

		// Construct bodies
		var random = new Mt19937();
		int next_shape = 0;
		for (int x = 0; x < 10; ++x)
			for (int y = 0; y < 40; ++y)
				for (int z = 0; z < 10; ++z)
				{
					BodyCreationSettings bcs = new BodyCreationSettings(mShapes[next_shape], new RVec3(x * (Real)2.0 - (Real)10.0, y * (Real)2.0 + (Real)1.0, z * (Real)2.0 - (Real)10.0), Quat.sRandom(random), EMotionType.Dynamic, Layers.MOVING);
					bcs.mFriction = 1.0f;
					bi.CreateAndAddBody(bcs, EActivation.Activate);
					next_shape = (next_shape + 1) % (int)mShapes.Count;
				}
	}

	private List<Shape> mShapes = new List<Shape>();
}
