// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Jolt includes

// Local includes

// A scene that drops a number of complex convex hulls on a flat floor
public class ConvexHullPileScene : PerformanceTestScene
{
	public override string GetName() => "ConvexHullPile";

	public override bool Load(string assetPath)
	{
		var random = new Mt19937();
		var randomFloat = () => (float)random.Invoke() / (float)(random.max() - random.min()) * 2.0f - 1.0f;

		List<Vec3> points = new();
		int numPoints = 40;
		points.EnsureCapacity(numPoints);
		for (int i = 0; i < 100; ++i)
		{
			points.Clear();
			for (int j = 0; j < numPoints; ++j)
				points.Add(new Vec3(1.5f * randomFloat(), 0.5f * randomFloat(), 0.75f * randomFloat()));
			_shapes.Add(new ConvexHullShapeSettings(points).Create().Get());
		}

		return true;
	}

	public override void StartTest(PhysicsSystem physicsSystem, EMotionQuality motionQuality)
	{
		BodyInterface bi = physicsSystem.GetBodyInterface();

		// Create floor
		BodyCreationSettings floor = new(new BoxShape(new Vec3(50.0f, 1.0f, 50.0f)), new RVec3(0, -(Real)0.5, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING);
		floor.mFriction = 1.0f;
		bi.CreateAndAddBody(floor, EActivation.DontActivate);

		// Construct bodies
		var random = new Mt19937();
		int nextShape = 0;
		for (int x = 0; x < 10; ++x)
			for (int y = 0; y < 40; ++y)
				for (int z = 0; z < 10; ++z)
				{
					BodyCreationSettings bcs = new(_shapes[nextShape], new RVec3(x * (Real)2.0 - (Real)10.0, y * (Real)2.0 + (Real)1.0, z * (Real)2.0 - (Real)10.0), Quat.sRandom(random), EMotionType.Dynamic, Layers.MOVING);
					bcs.mFriction = 1.0f;
					bi.CreateAndAddBody(bcs, EActivation.Activate);
					nextShape = (nextShape + 1) % (int)_shapes.Count;
				}
	}

	private readonly List<Shape> _shapes = new();
}
