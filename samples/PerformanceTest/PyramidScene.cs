// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

// Jolt includes

// Local includes

namespace Nolt;

// A scene that creates a pyramid of boxes to create a very large island
public class PyramidScene : PerformanceTestScene
{
	public override string GetName() => "Pyramid";

	public override void StartTest(PhysicsSystem physicsSystem, EMotionQuality motionQuality)
	{
		BodyInterface bi = physicsSystem.GetBodyInterface();

		// Floor
		bi.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(50.0f, 1.0f, 50.0f), 0.0f), new RVec3(0.0f, -1.0f, 0.0f), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		const float BoxSize = 2.0f;
		const float BoxSeparation = 0.5f;
		const float HalfBoxSize = 0.5f * BoxSize;
		const int PyramidHeight = 15;

		Shape boxShape = new BoxShape(Vec3.sReplicate(HalfBoxSize), 0.0f); // No convex radius to force more collisions

		// Pyramid
		for (int i = 0; i < PyramidHeight; ++i)
			for (int j = i / 2; j < PyramidHeight - (i + 1) / 2; ++j)
				for (int k = i / 2; k < PyramidHeight - (i + 1) / 2; ++k)
				{
					RVec3 position = new((Real)(-PyramidHeight + BoxSize * j + ((i & 1) != 0 ? HalfBoxSize : 0.0f)), (Real)(1.0f + (BoxSize + BoxSeparation) * i), (Real)(-PyramidHeight + BoxSize * k + ((i & 1) != 0 ? HalfBoxSize : 0.0f)));
					BodyCreationSettings settings = new(boxShape, position, Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
					settings.mAllowSleeping = false; // No sleeping to force the large island to stay awake
					bi.CreateAndAddBody(settings, EActivation.Activate);
				}
	}
}
