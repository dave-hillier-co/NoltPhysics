// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

// Jolt includes

// Local includes

namespace Nolt;

// A scene that creates a pyramid of boxes to create a very large island
public class PyramidScene : PerformanceTestScene
{
	public override string GetName()
	{
		return "Pyramid";
	}

	public override void StartTest(PhysicsSystem inPhysicsSystem, EMotionQuality inMotionQuality)
	{
		BodyInterface bi = inPhysicsSystem.GetBodyInterface();

		// Floor
		bi.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(50.0f, 1.0f, 50.0f), 0.0f), new RVec3(new Vec3(0.0f, -1.0f, 0.0f)), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		const float cBoxSize = 2.0f;
		const float cBoxSeparation = 0.5f;
		const float cHalfBoxSize = 0.5f * cBoxSize;
		const int cPyramidHeight = 15;

		Shape box_shape = new BoxShape(Vec3.sReplicate(cHalfBoxSize), 0.0f); // No convex radius to force more collisions

		// Pyramid
		for (int i = 0; i < cPyramidHeight; ++i)
			for (int j = i / 2; j < cPyramidHeight - (i + 1) / 2; ++j)
				for (int k = i / 2; k < cPyramidHeight - (i + 1) / 2; ++k)
				{
					RVec3 position = new RVec3((Real)(-cPyramidHeight + cBoxSize * j + ((i & 1) != 0 ? cHalfBoxSize : 0.0f)), (Real)(1.0f + (cBoxSize + cBoxSeparation) * i), (Real)(-cPyramidHeight + cBoxSize * k + ((i & 1) != 0 ? cHalfBoxSize : 0.0f)));
					BodyCreationSettings settings = new BodyCreationSettings(box_shape, position, Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
					settings.mAllowSleeping = false; // No sleeping to force the large island to stay awake
					bi.CreateAndAddBody(settings, EActivation.Activate);
				}
	}
}
