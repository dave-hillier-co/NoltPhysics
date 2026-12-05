// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class SoftBodyVertexRadiusTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Shows how you can use the vertex radius of a soft body to prevent z-fighting while rendering it.";
	}

	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// Create sphere
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new SphereShape(2.0f), new RVec3(0, 0, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Create cloth with specified vertex radius
		mSharedSettings = SoftBodyCreator.CreateCloth(30, 30, 0.5f);
		SoftBodyCreationSettings cloth = new SoftBodyCreationSettings(mSharedSettings, new RVec3(0, 5, 0), Quat.sRotation(Vec3.sAxisY(), 0.25f * JPH_PI), Layers.MOVING);
		cloth.mVertexRadius = sVertexRadius;
		mBodyInterface.CreateAndAddSoftBody(cloth, EActivation.Activate);
	}

	// Optional settings menu
	public override bool HasSettingsMenu()
	{
		return true;
	}

	public override void CreateSettingsMenu(ref DebugUI inUI, UIElement inSubMenu)
	{
		inUI.CreateSlider(inSubMenu, "Vertex Radius", sVertexRadius, 0.0f, 0.5f, 0.01f, (float inValue) => { sVertexRadius = inValue; });
	}

	private SoftBodySharedSettings mSharedSettings;

	private static float sVertexRadius = 0.01f;
}
