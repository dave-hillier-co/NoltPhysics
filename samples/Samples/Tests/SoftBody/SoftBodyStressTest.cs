// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

internal class SoftBodyStressTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Stresses the soft body system by creating a large number of soft bodies / a soft body with many vertices.";
	}

	// See: Test
	public override void Initialize()
	{
		if (string.CompareOrdinal(sSceneName, "SpheresVsBoxes") == 0)
		{
			// Floor
			CreateMeshTerrain();

			// Pressurized sphere settings
			SoftBodyCreationSettings sphere = new SoftBodyCreationSettings(SoftBodyCreator.CreateSphere(), RVec3.Zero(), Quat.Identity(), Layers.MOVING);
			sphere.Pressure = 2000.0f;

			// Box settings
			BodyCreationSettings box = new BodyCreationSettings(new BoxShape(Vec3.One()), RVec3.Zero(), Quat.Identity(), MotionType.Dynamic, Layers.MOVING);
			box.OverrideMassProperties = OverrideMassProperties.CalculateInertia;
			box.MassPropertiesOverride.Mass = 100.0f;

			for (int x = 0; x <= 10; ++x)
				for (int z = 0; z <= 10; ++z)
				{
					sphere.Position = new RVec3(-(Real)20.0 + (Real)4.0 * x, (Real)5.0, -(Real)20.0 + (Real)4.0 * z);
					mBodyInterface.CreateAndAddSoftBody(sphere, Activation.Activate);

					box.Position = sphere.Position + new RVec3(0, 4, 0);
					mBodyInterface.CreateAndAddBody(box, Activation.Activate);
				}
		}
		else if (string.CompareOrdinal(sSceneName, "LargeCloth") == 0)
		{
			// Floor
			CreateFloor();

			// Create cloth that's fixated at the corners
			SoftBodyCreationSettings cloth = new SoftBodyCreationSettings(SoftBodyCreator.CreateClothWithFixatedCorners(100, 100, 0.25f), new RVec3(0, 15.0f, 0), Quat.Identity(), Layers.MOVING);
			cloth.UpdatePosition = false; // Don't update the position of the cloth as it is fixed to the world
			mBodyInterface.CreateAndAddSoftBody(cloth, Activation.Activate);

			// Box settings
			BodyCreationSettings box = new BodyCreationSettings(new BoxShape(Vec3.Replicate(0.5f)), RVec3.Zero(), Quat.Identity(), MotionType.Dynamic, Layers.MOVING);
			box.OverrideMassProperties = OverrideMassProperties.CalculateInertia;
			box.MassPropertiesOverride.Mass = 10.0f;

			// Create a number of boxes that fall on the cloth
			for (int x = 0; x <= 10; ++x)
				for (int z = 0; z <= 10; ++z)
				{
					box.Position = cloth.Position + new RVec3(-(Real)10.0 + (Real)2.0 * x, (Real)2.0, -(Real)10.0 + (Real)2.0 * z);
					mBodyInterface.CreateAndAddBody(box, Activation.Activate);
				}
		}
	}

	// Optional settings menu
	public override bool HasSettingsMenu()
	{
		return true;
	}

	public override void CreateSettingsMenu(DebugUI inUI, UIElement inSubMenu)
	{
		inUI.CreateTextButton(inSubMenu, "Select Scene", () => {
			UIElement scene_name = inUI.CreateMenu();
			for (uint i = 0; i < (uint)sScenes.Length; ++i)
			{
				uint captured_i = i;
				inUI.CreateTextButton(scene_name, sScenes[i], () => { sSceneName = sScenes[captured_i]; RestartTest(); });
			}
			inUI.ShowMenu(scene_name);
		});
	}

	// List of possible scene names
	private static readonly string[] sScenes =
	{
		"SpheresVsBoxes",
		"LargeCloth"
	};

	// Filename of animation to load for this test
	private static string sSceneName = "SpheresVsBoxes";
}
