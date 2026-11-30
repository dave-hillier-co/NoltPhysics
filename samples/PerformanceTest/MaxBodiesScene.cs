// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2025 Jorrit Rouwe
// SPDX-License-Identifier: MIT

// Jolt includes
// Local includes

namespace Nolt;

// A scene that creates the max number of bodies that Jolt supports and simulates them
public class MaxBodiesScene : PerformanceTestScene
{
	public override string GetName() => "MaxBodies";

	public override size_t GetTempAllocatorSizeMB() => 8192;

	public override uint GetMaxBodies() => PhysicsSystem.cMaxBodiesLimit;

	public override uint GetMaxBodyPairs() => PhysicsSystem.cMaxBodyPairsLimit;

	public override uint GetMaxContactConstraints() => PhysicsSystem.cMaxContactConstraintsLimit;

	public override void StartTest(PhysicsSystem physicsSystem, EMotionQuality motionQuality)
	{
		BodyInterface bi = physicsSystem.GetBodyInterface();

		// Reduce the solver iteration count in the interest of performance
		PhysicsSettings settings = physicsSystem.GetPhysicsSettings();
		settings.mNumVelocitySteps = 4;
		settings.mNumPositionSteps = 1;
		physicsSystem.SetPhysicsSettings(settings);

		// Create the bodies
		uint numBodies = physicsSystem.GetMaxBodies();
		uint numConstraints = 0;
		BodyIDVector bodyIds = new();
		bodyIds.EnsureCapacity((int)numBodies);
		uint numPerAxis = (uint)MathF.Pow((float)numBodies, 1.0f / 3.0f) + 1;
		Vec3 halfExtent = Vec3.sReplicate(0.5f);
		BodyCreationSettings bcs = new(new BoxShape(halfExtent), RVec3.sZero(), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
		bcs.mOverrideMassProperties = EOverrideMassProperties.MassAndInertiaProvided;
		bcs.mMassPropertiesOverride.SetMassAndInertiaOfSolidBox(2.0f * halfExtent, 1000.0f);
		for (uint z = 0; z < numPerAxis && bodyIds.Count < numBodies; ++z)
			for (uint y = 0; y < numPerAxis && bodyIds.Count < numBodies; ++y)
				for (uint x = 0; x < numPerAxis && bodyIds.Count < numBodies; ++x)
				{
					// When we reach the limit of contact constraints, start placing the boxes further apart so they don't collide
					bcs.mPosition = new RVec3(numConstraints < PhysicsSystem.cMaxContactConstraintsLimit ? (Real)x : (Real)2.0 * x, (Real)2.0 * y, (Real)2.0 * z);
					bodyIds.Add(bi.CreateBody(bcs).GetID());

					// From the 2nd box onwards in a row, we will get a contact constraint
					if (x > 0)
						++numConstraints;
				}

		// Add the bodies to the simulation
		object state = bi.AddBodiesPrepare(CollectionsMarshal.AsSpan(bodyIds));
		bi.AddBodiesFinalize(CollectionsMarshal.AsSpan(bodyIds), state, EActivation.Activate);
	}
}
