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
			SoftBodyCreationSettings sphere = new SoftBodyCreationSettings(SoftBodyCreator.CreateSphere(), RVec3.sZero(), Quat.sIdentity(), Layers.MOVING);
			sphere.mPressure = 2000.0f;

			// Box settings
			BodyCreationSettings box = new BodyCreationSettings(new BoxShape(Vec3.sOne()), RVec3.sZero(), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
			box.mOverrideMassProperties = EOverrideMassProperties.CalculateInertia;
			box.mMassPropertiesOverride.mMass = 100.0f;

			for (int x = 0; x <= 10; ++x)
				for (int z = 0; z <= 10; ++z)
				{
					sphere.mPosition = new RVec3(-(Real)20.0 + (Real)4.0 * x, (Real)5.0, -(Real)20.0 + (Real)4.0 * z);
					mBodyInterface.CreateAndAddSoftBody(sphere, EActivation.Activate);

					box.mPosition = sphere.mPosition + new RVec3(0, 4, 0);
					mBodyInterface.CreateAndAddBody(box, EActivation.Activate);
				}
		}
		else if (string.CompareOrdinal(sSceneName, "LargeCloth") == 0)
		{
			// Floor
			CreateFloor();

			// Create cloth that's fixated at the corners
			SoftBodyCreationSettings cloth = new SoftBodyCreationSettings(SoftBodyCreator.CreateClothWithFixatedCorners(100, 100, 0.25f), new RVec3(0, 15.0f, 0), Quat.sIdentity(), Layers.MOVING);
			cloth.mUpdatePosition = false; // Don't update the position of the cloth as it is fixed to the world
			mBodyInterface.CreateAndAddSoftBody(cloth, EActivation.Activate);

			// Box settings
			BodyCreationSettings box = new BodyCreationSettings(new BoxShape(Vec3.sReplicate(0.5f)), RVec3.sZero(), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
			box.mOverrideMassProperties = EOverrideMassProperties.CalculateInertia;
			box.mMassPropertiesOverride.mMass = 10.0f;

			// Create a number of boxes that fall on the cloth
			for (int x = 0; x <= 10; ++x)
				for (int z = 0; z <= 10; ++z)
				{
					box.mPosition = cloth.mPosition + new RVec3(-(Real)10.0 + (Real)2.0 * x, (Real)2.0, -(Real)10.0 + (Real)2.0 * z);
					mBodyInterface.CreateAndAddBody(box, EActivation.Activate);
				}
		}
	}

	// Optional settings menu
	public override bool HasSettingsMenu()
	{
		return true;
	}

	public override void CreateSettingsMenu(ref DebugUI inUI, UIElement inSubMenu)
	{
		// PORT-TODO(type): inUI is a struct passed by ref, and C# does not allow a lambda to capture a ref parameter; the C++ lambda captures the pointer by value
		inUI.CreateTextButton(inSubMenu, "Select Scene", () => {
			UIElement scene_name = inUI.CreateMenu();
			// PORT-TODO(other): the C++ lambda captures i by value; the C# lambda captures the for loop variable, which every iteration shares
			for (uint i = 0; i < (uint)sScenes.Length; ++i)
				inUI.CreateTextButton(scene_name, sScenes[i], () => { sSceneName = sScenes[i]; RestartTest(); });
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
