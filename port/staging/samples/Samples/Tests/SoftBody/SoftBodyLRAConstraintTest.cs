// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class SoftBodyLRAConstraintTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Shows the effect of Long Range Attachment (LRA) constraints in a soft body which can help reduce cloth stretching.";
	}

	// See: Test
	public override void Initialize()
	{
		CreateFloor();

		for (int i = 0; i < 2; ++i)
		{
			// PORT-TODO(type): the delegate types are the parameter types of SoftBodyCreator.CreateCloth, which this unit cannot see; confirm them against that unit
			Func<uint, uint, float> inv_mass = (uint _, uint inZ) => inZ == 0? 0.0f : 1.0f;
			Func<uint, uint, Vec3> perturbation = (uint _, uint _) => Vec3.sZero();

			SoftBodySharedSettings.VertexAttributes va = new SoftBodySharedSettings.VertexAttributes();
			va.mShearCompliance = va.mCompliance = 1.0e-3f; // Soften the edges a bit so that the effect of the LRA constraints is more visible
			va.mLRAType = i == 0? SoftBodySharedSettings.ELRAType.None : SoftBodySharedSettings.ELRAType.EuclideanDistance;

			SoftBodySharedSettings cloth_settings = SoftBodyCreator.CreateCloth(cNumVerticesX, cNumVerticesZ, cVertexSpacing, inv_mass, perturbation, SoftBodySharedSettings.EBendType.None, va);

			SoftBodyCreationSettings cloth = new SoftBodyCreationSettings(cloth_settings, new RVec3(-10.0f + i * 20.0f, 25.0f, 0), Quat.sIdentity(), Layers.MOVING);
			mBodyInterface.CreateAndAddSoftBody(cloth, EActivation.Activate);
		}
	}

	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		mDebugRenderer.DrawText3D(new RVec3(-10, 26, -0.5f * cNumVerticesZ * cVertexSpacing), "Without LRA constraints", Color.sWhite);
		mDebugRenderer.DrawText3D(new RVec3(10, 26, -0.5f * cNumVerticesZ * cVertexSpacing), "With LRA constraints", Color.sWhite);
	}

	// Size and spacing of the cloth
	private const int cNumVerticesX = 10;
	private const int cNumVerticesZ = 50;
	private const float cVertexSpacing = 0.5f;
}
