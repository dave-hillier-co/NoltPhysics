// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2025 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

internal class SoftBodyCosseratRodConstraintTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Shows the effect of Cosserat rod constraints in a soft body that control bend, twist and shear between particles.";
	}

	private struct Initialize_Branch
	{
		public uint32 mPreviousVertex;
		public uint32 mPreviousRod;
		public Vec3 mDirection;
		public uint32 mDepth;
	}

	// See: Test
	public override void Initialize()
	{
		CreateFloor();

		// Create a hanging helix
		{
			float cRadius = 0.5f;
			int cNumVertices = 128;
			float cHeight = 5.0f;
			float cNumCycles = 10;

			SoftBodySharedSettings helix_settings = new SoftBodySharedSettings();
			for (int i = 0; i < cNumVertices; ++i)
			{
				float fraction = (float)i / (cNumVertices - 1);

				SoftBodySharedSettings.Vertex v = new SoftBodySharedSettings.Vertex();
				float alpha = cNumCycles * 2.0f * JPH_PI * fraction;
				v.mPosition = new Float3(cRadius * Sin(alpha), 0.5f * (1.0f - fraction * cHeight), cRadius * Cos(alpha));
				v.mInvMass = i == 0 ? 0.0f : 1.0e-2f;
				helix_settings.mVertices.Add(v);

				if (i > 0)
					helix_settings.mRodStretchShearConstraints.Add(new SoftBodySharedSettings.RodStretchShear((uint32)(i - 1), (uint32)i));

				if (i > 1)
					helix_settings.mRodBendTwistConstraints.Add(new SoftBodySharedSettings.RodBendTwist((uint32)(i - 2), (uint32)(i - 1)));
			}

			helix_settings.CalculateRodProperties();
			helix_settings.Optimize();

			SoftBodyCreationSettings helix = new SoftBodyCreationSettings(helix_settings, new RVec3(0, 10, 0), Quat.sIdentity(), Layers.MOVING);
			mSoftBodies.Add(mBodyInterface.CreateAndAddSoftBody(helix, EActivation.Activate));
		}

		// Create a tree with a static root
		{
			// Root particle
			SoftBodySharedSettings tree_settings = new SoftBodySharedSettings();
			SoftBodySharedSettings.Vertex v = new SoftBodySharedSettings.Vertex();
			v.mPosition = new Float3(0, 0, 0);
			v.mInvMass = 0.0f;
			tree_settings.mVertices.Add(v);

			// Create branches
			List<Initialize_Branch> branches = new List<Initialize_Branch>();
			branches.Add(new Initialize_Branch { mPreviousVertex = 0, mPreviousRod = unchecked((uint32)(-1)), mDirection = Vec3.sAxisY(), mDepth = 0 });
			while (!(branches.Count == 0))
			{
				// Take the next branch
				Initialize_Branch branch = branches[0];
				branches.RemoveAt(0);

				// Create vertex
				ref SoftBodySharedSettings.Vertex previous_vertex = ref CollectionsMarshal.AsSpan(tree_settings.mVertices)[(int)branch.mPreviousVertex];
				(new Vec3(previous_vertex.mPosition) + branch.mDirection).StoreFloat3(v.mPosition);
				v.mInvMass = branch.mDepth > 0 ? 2.0f * previous_vertex.mInvMass : 1.0e-3f;
				uint32 new_vertex = (uint32)tree_settings.mVertices.Count;
				tree_settings.mVertices.Add(v);

				// Create rod
				uint32 new_rod = (uint32)tree_settings.mRodStretchShearConstraints.Count;
				tree_settings.mRodStretchShearConstraints.Add(new SoftBodySharedSettings.RodStretchShear(branch.mPreviousVertex, new_vertex));
				if (branch.mPreviousRod != unchecked((uint32)(-1)))
					tree_settings.mRodBendTwistConstraints.Add(new SoftBodySharedSettings.RodBendTwist(branch.mPreviousRod, new_rod));

				// Create sub branches
				if (branch.mDepth < 10)
					for (uint32 i = 0; i < 2; ++i)
					{
						// Determine new child direction
						float angle = DegreesToRadians(-15.0f + i * 30.0f);
						Vec3 new_direction = Quat.sRotation((branch.mDepth & 1) != 0 ? Vec3.sAxisZ() : Vec3.sAxisX(), angle) * branch.mDirection;

						// Create new branch
						branches.Add(new Initialize_Branch { mPreviousVertex = new_vertex, mPreviousRod = new_rod, mDirection = new_direction, mDepth = branch.mDepth + 1 });
					}
			}

			tree_settings.CalculateRodProperties();
			tree_settings.Optimize();

			SoftBodyCreationSettings tree = new SoftBodyCreationSettings(tree_settings, new RVec3(10, 0, 0), Quat.sIdentity(), Layers.MOVING);
			mSoftBodies.Add(mBodyInterface.CreateAndAddSoftBody(tree, EActivation.Activate));
		}

		// Create a weed like structure
		{
			// Root particle
			SoftBodySharedSettings weed_settings = new SoftBodySharedSettings();

			int cNumVertices = 64;
			int cNumStrands = 50;

			var random = new Mt19937();
			var radius_distribution = new UniformRealDistribution<float>(0, 1.0f);
			var phase_distribution = new UniformRealDistribution<float>(0, 2.0f * JPH_PI);

			for (int strand = 0; strand < cNumStrands; ++strand)
			{
				// Place at a random location
				float radius = radius_distribution.Invoke(random);
				float theta = phase_distribution.Invoke(random);
				Vec3 root_pos = new Vec3(radius * Sin(theta), 0, radius * Cos(theta));

				// Randomize the phase of the wave
				float phase1 = phase_distribution.Invoke(random);
				float phase2 = phase_distribution.Invoke(random);

				uint32 first_vertex = (uint32)weed_settings.mVertices.Count;
				for (int i = 0; i < cNumVertices; ++i)
				{
					// Generate a wavy pattern
					float amplitude = 0.1f * Sin(phase1 + i * 2.0f * JPH_PI / 8);
					Vec3 pos = root_pos + new Vec3(Sin(phase2) * amplitude, 0.1f * i, Cos(phase2) * amplitude);

					SoftBodySharedSettings.Vertex v = new SoftBodySharedSettings.Vertex();
					pos.StoreFloat3(v.mPosition);
					v.mInvMass = i == 0 ? 0.0f : 0.1f;
					weed_settings.mVertices.Add(v);
				}

				uint32 first_rod = (uint32)weed_settings.mRodStretchShearConstraints.Count;
				for (int i = 0; i < cNumVertices - 1; ++i)
					weed_settings.mRodStretchShearConstraints.Add(new SoftBodySharedSettings.RodStretchShear(first_vertex + (uint32)i, first_vertex + (uint32)i + 1));

				for (int i = 0; i < cNumVertices - 2; ++i)
					weed_settings.mRodBendTwistConstraints.Add(new SoftBodySharedSettings.RodBendTwist(first_rod + (uint32)i, first_rod + (uint32)i + 1));
			}

			weed_settings.CalculateRodProperties();
			weed_settings.Optimize();

			SoftBodyCreationSettings weed = new SoftBodyCreationSettings(weed_settings, new RVec3(20, 0, 0), Quat.sIdentity(), Layers.MOVING);
			weed.mGravityFactor = 0.8f;
			mSoftBodies.Add(mBodyInterface.CreateAndAddSoftBody(weed, EActivation.Activate));
		}
	}

	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		// Draw the soft body rods
		foreach (BodyID id in mSoftBodies)
		{
			using var @lock = new BodyLockRead(mPhysicsSystem.GetBodyLockInterface(), id);
			if (@lock.Succeeded())
			{
				Body body = @lock.GetBody();
				SoftBodyMotionProperties mp = (SoftBodyMotionProperties)body.GetMotionProperties();
				RMat44 com = body.GetCenterOfMassTransform();

				foreach (SoftBodySharedSettings.RodStretchShear r in mp.GetSettings().mRodStretchShearConstraints)
				{
					RVec3 x0 = com * mp.GetVertex(r.mVertex[0]).mPosition;
					RVec3 x1 = com * mp.GetVertex(r.mVertex[1]).mPosition;
					mDebugRenderer.DrawLine(x0, x1, Color.sWhite);
				}
			}
		}
	}

	private BodyIDVector mSoftBodies = new BodyIDVector();
}
