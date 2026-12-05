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
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new SphereShape(2.0f), new RVec3(0, 0, 0), Quat.Identity(), MotionType.Static, Layers.NON_MOVING), Activation.DontActivate);

		// Create cloth with specified vertex radius
		mSharedSettings = SoftBodyCreator.CreateCloth(30, 30, 0.5f, (uint inX, uint inZ) => 1.0f, (uint inX, uint inZ) => Vec3.Zero(), SoftBodySharedSettings.BendType.None, new SoftBodySharedSettings.VertexAttributes(1.0e-5f, 1.0e-5f, 1.0e-5f));
		SoftBodyCreationSettings cloth = new SoftBodyCreationSettings(mSharedSettings, new RVec3(0, 5, 0), Quat.Rotation(Vec3.AxisY(), 0.25f * JPH_PI), Layers.MOVING);
		cloth.VertexRadius = sVertexRadius;
		mBodyInterface.CreateAndAddSoftBody(cloth, Activation.Activate);
	}

	// Optional settings menu
	public override bool HasSettingsMenu()
	{
		return true;
	}

	public override void CreateSettingsMenu(DebugUI inUI, UIElement inSubMenu)
	{
		inUI.CreateSlider(inSubMenu, "Vertex Radius", sVertexRadius, 0.0f, 0.5f, 0.01f, (float inValue) => { sVertexRadius = inValue; });
	}

	private SoftBodySharedSettings mSharedSettings;

	private static float sVertexRadius = 0.01f;
}
