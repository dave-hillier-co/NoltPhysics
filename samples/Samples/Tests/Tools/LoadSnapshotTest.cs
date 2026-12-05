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

		Stream stream = File.Exists(file_name) ? File.Open(file_name, FileMode.Open, FileAccess.Read) : null;
		if (!(stream != null))
			FatalError("Unable to open file");

		StreamInWrapper wrapper = new StreamInWrapper(stream);
		Result<PhysicsScene> result = PhysicsScene.RestoreFromBinaryState(wrapper);
		if (result.HasError)
			FatalError(result.GetError());
		PhysicsScene scene = result.Get();

		// Determine quaternion that rotates the world so that up is Y
		Quat up_rotation;
		Unsafe.SkipInit(out up_rotation);
		switch (sUpAxis)
		{
		case 0:		up_rotation = Quat.Rotation(Vec3.AxisZ(), 0.5f * JPH_PI);	break;
		case 2:		up_rotation = Quat.Rotation(Vec3.AxisX(), -0.5f * JPH_PI);	break;
		default:	up_rotation = Quat.Identity();								break;
		}

		// Determine if we are forced to override the object layers because one of the bodies has a layer number that is invalid in the context of this application
		bool override_layers = sOverrideLayers;
		if (!override_layers)
		{
			foreach (BodyCreationSettings settings in scene.Bodies)
				if (settings.mObjectLayer >= Layers.NUM_LAYERS)
				{
					override_layers = true;
					break;
				}
			foreach (SoftBodyCreationSettings settings in scene.SoftBodies)
				if (settings.mObjectLayer >= Layers.NUM_LAYERS)
				{
					override_layers = true;
					break;
				}
		}

		foreach (BodyCreationSettings settings in scene.Bodies)
		{
			if (override_layers)
			{
				// Override the layer so that all static objects are in the non-moving layer and everything else is in the moving layer
				if (settings.MotionType == MotionType.Static)
					settings.mObjectLayer = Layers.NON_MOVING;
				else
					settings.mObjectLayer = Layers.MOVING;
			}

			// Rotate the body so that it matches Y is up
			settings.Position = RMat44.Rotation(up_rotation) * settings.Position;
			settings.Rotation = up_rotation * settings.Rotation;
		}

		foreach (ref SoftBodyCreationSettings settings in System.Runtime.InteropServices.CollectionsMarshal.AsSpan(scene.SoftBodies))
		{
			if (override_layers)
				settings.mObjectLayer = Layers.MOVING;

			// Rotate the body so that it matches Y is up
			settings.Position = RMat44.Rotation(up_rotation) * settings.Position;
			settings.Rotation = up_rotation * settings.Rotation;
		}

		scene.CreateBodies(mPhysicsSystem);
	}

	// Optional settings menu
	public override bool HasSettingsMenu() { return true; }
	public override void CreateSettingsMenu(DebugUI inUI, UIElement inSubMenu)
	{
		inUI.CreateComboBox(inSubMenu, "Up Axis", ["X", "Y", "Z"], sUpAxis, (int inItem) => { sUpAxis = inItem; });
		inUI.CreateCheckBox(inSubMenu, "Override Object Layers", sOverrideLayers, (UICheckBox.EState inState) => { sOverrideLayers = inState == UICheckBox.STATE_CHECKED; });
		inUI.CreateTextButton(inSubMenu, "Accept Changes", () => { RestartTest(); });
	}

	private static bool sOverrideLayers = false;
	private static int sUpAxis = 1;				// 0 = x, 1 = y, 2 = z
}
