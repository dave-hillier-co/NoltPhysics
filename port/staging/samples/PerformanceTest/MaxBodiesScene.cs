// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2025 Jorrit Rouwe
// SPDX-License-Identifier: MIT

// Jolt includes
// Local includes

namespace Nolt;

// A scene that creates the max number of bodies that Jolt supports and simulates them
public class MaxBodiesScene : PerformanceTestScene
{
	public override string GetName()
	{
		return "MaxBodies";
	}

	public override size_t GetTempAllocatorSizeMB()
	{
		return 8192;
	}

	public override uint GetMaxBodies()
	{
		return PhysicsSystem.cMaxBodiesLimit;
	}

	public override uint GetMaxBodyPairs()
	{
		return PhysicsSystem.cMaxBodyPairsLimit;
	}

	public override uint GetMaxContactConstraints()
	{
		return PhysicsSystem.cMaxContactConstraintsLimit;
	}

	public override void StartTest(PhysicsSystem inPhysicsSystem, EMotionQuality inMotionQuality)
	{
		BodyInterface bi = inPhysicsSystem.GetBodyInterface();

		// Reduce the solver iteration count in the interest of performance
		PhysicsSettings settings = inPhysicsSystem.GetPhysicsSettings();
		settings.mNumVelocitySteps = 4;
		settings.mNumPositionSteps = 1;
		inPhysicsSystem.SetPhysicsSettings(settings);

		// Create the bodies
		uint num_bodies = inPhysicsSystem.GetMaxBodies();
		uint num_constraints = 0;
		// PORT-TODO(type): Array<BodyID> (project alias BodyIDVector) has no entry in this unit's type map; its member calls are kept as written
		BodyIDVector body_ids = new BodyIDVector();
		body_ids.reserve(num_bodies);
		uint num_per_axis = (uint)MathF.Pow((float)num_bodies, 1.0f / 3.0f) + 1;
		Vec3 half_extent = Vec3.sReplicate(0.5f);
		BodyCreationSettings bcs = new BodyCreationSettings(new BoxShape(half_extent), RVec3.sZero(), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
		bcs.mOverrideMassProperties = EOverrideMassProperties.MassAndInertiaProvided;
		bcs.mMassPropertiesOverride.SetMassAndInertiaOfSolidBox(2.0f * half_extent, 1000.0f);
		for (uint z = 0; z < num_per_axis && body_ids.size() < num_bodies; ++z)
			for (uint y = 0; y < num_per_axis && body_ids.size() < num_bodies; ++y)
				for (uint x = 0; x < num_per_axis && body_ids.size() < num_bodies; ++x)
				{
					// When we reach the limit of contact constraints, start placing the boxes further apart so they don't collide
					bcs.mPosition = new RVec3(num_constraints < PhysicsSystem.cMaxContactConstraintsLimit ? (Real)x : (Real)2.0 * x, (Real)2.0 * y, (Real)2.0 * z);
					body_ids.push_back(bi.CreateBody(bcs).GetID());

					// From the 2nd box onwards in a row, we will get a contact constraint
					if (x > 0)
						++num_constraints;
				}

		// Add the bodies to the simulation
		// PORT-TODO(type): BodyInterface::AddState is aliased to void * but the struct table lists AddState as a struct; the brief does not say which
		object state = bi.AddBodiesPrepare(CollectionsMarshal.AsSpan(body_ids));
		bi.AddBodiesFinalize(CollectionsMarshal.AsSpan(body_ids), state, EActivation.Activate);
	}
}
