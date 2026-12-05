// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// This test loads a physics scene from 'snapshot.bin' and runs it
public class LoadSnapshotTest : Test
{
	// See: Test
	[SkipLocalsInit]
	public override void Initialize()
	{
		// Can't browse for a file, use the default name
		string file_name = "snapshot.bin";

		// PORT-TODO(other): File.Open throws on a missing file; the source's failed open leaves the stream unopened
		Stream stream = File.Open(file_name, FileMode.Open, FileAccess.Read);
		if (!(stream != null))
			FatalError("Unable to open file");

		StreamInWrapper wrapper = new StreamInWrapper(stream);
		Result<PhysicsScene> result = PhysicsScene.sRestoreFromBinaryState(wrapper);
		if (result.HasError())
			FatalError(result.GetError());
		PhysicsScene scene = result.Get();

		// Determine quaternion that rotates the world so that up is Y
		Quat up_rotation;
		Unsafe.SkipInit(out up_rotation);
		switch (sUpAxis)
		{
		case 0:		up_rotation = Quat.sRotation(Vec3.sAxisZ(), 0.5f * JPH_PI);	break;
		case 2:		up_rotation = Quat.sRotation(Vec3.sAxisX(), -0.5f * JPH_PI);	break;
		default:	up_rotation = Quat.sIdentity();								break;
		}

		// Determine if we are forced to override the object layers because one of the bodies has a layer number that is invalid in the context of this application
		bool override_layers = sOverrideLayers;
		if (!override_layers)
		{
			foreach (BodyCreationSettings settings in scene.GetBodies())
				if (settings.mObjectLayer >= Layers.NUM_LAYERS)
				{
					override_layers = true;
					break;
				}
			foreach (SoftBodyCreationSettings settings in scene.GetSoftBodies())
				if (settings.mObjectLayer >= Layers.NUM_LAYERS)
				{
					override_layers = true;
					break;
				}
		}

		foreach (BodyCreationSettings settings in scene.GetBodies())
		{
			if (override_layers)
			{
				// Override the layer so that all static objects are in the non-moving layer and everything else is in the moving layer
				if (settings.mMotionType == EMotionType.Static)
					settings.mObjectLayer = Layers.NON_MOVING;
				else
					settings.mObjectLayer = Layers.MOVING;
			}

			// Rotate the body so that it matches Y is up
			settings.mPosition = RMat44.sRotation(up_rotation) * settings.mPosition;
			settings.mRotation = up_rotation * settings.mRotation;
		}

		// PORT-TODO(other): the source iterates soft bodies by reference; a C# foreach over a struct element copies it, so the writes below would be lost
		foreach (SoftBodyCreationSettings settings in scene.GetSoftBodies())
		{
			if (override_layers)
				settings.mObjectLayer = Layers.MOVING;

			// Rotate the body so that it matches Y is up
			settings.mPosition = RMat44.sRotation(up_rotation) * settings.mPosition;
			settings.mRotation = up_rotation * settings.mRotation;
		}

		scene.CreateBodies(mPhysicsSystem);
	}

	// Optional settings menu
	public override bool HasSettingsMenu() { return true; }
	public override void CreateSettingsMenu(ref DebugUI inUI, UIElement inSubMenu)
	{
		inUI.CreateComboBox(inSubMenu, "Up Axis", ["X", "Y", "Z"], sUpAxis, (int inItem) => { sUpAxis = inItem; });
		inUI.CreateCheckBox(inSubMenu, "Override Object Layers", sOverrideLayers, (UICheckBox.EState inState) => { sOverrideLayers = inState == UICheckBox.STATE_CHECKED; });
		inUI.CreateTextButton(inSubMenu, "Accept Changes", () => { RestartTest(); });
	}

	private static bool sOverrideLayers = false;
	private static int sUpAxis = 1;				// 0 = x, 1 = y, 2 = z
}
