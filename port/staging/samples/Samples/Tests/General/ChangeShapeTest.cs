// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class ChangeShapeTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Demonstrates how to dynamically update the shape of a body.";
	}

	// Initialize the test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// Shapes
		mShapes.Add(new BoxShape(new Vec3(0.5f, 1.5f, 0.5f)));
		mShapes.Add(new SphereShape(0.5f));
		mShapes.Add(new CapsuleShape(1.0f, 0.5f));
		mShapes.Add(new TaperedCapsuleShapeSettings(1.0f, 0.5f, 0.3f).Create().Get());

		// Compound with center of mass shifted (this requires a correction of the position in the body)
		StaticCompoundShapeSettings compound_settings = new StaticCompoundShapeSettings();
		compound_settings.AddShape(new Vec3(0, 1.5f, 0), Quat.sIdentity(), new CapsuleShape(1.5f, 0.5f));
		compound_settings.AddShape(new Vec3(0, 3, 0), Quat.sIdentity(), new SphereShape(1));
		Shape compound = compound_settings.Create().Get();
		mShapes.Add(compound);

		// Create dynamic body that changes shape
		BodyCreationSettings settings = new BodyCreationSettings();
		settings.SetShape(mShapes[mShapeIdx]);
		settings.mPosition = new RVec3(0, 10, 0);
		settings.mMotionType = EMotionType.Dynamic;
		settings.mObjectLayer = Layers.MOVING;
		mBodyID = mBodyInterface.CreateBody(settings).GetID();
		mBodyInterface.AddBody(mBodyID, EActivation.Activate);
	}

	// Update the test, called before the physics update
	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		const float cSwitchTime = 3.0f;

		// Increment time
		mTime += inParams.mDeltaTime;

		// Get new shape
		int shape_idx = (int)(mTime / cSwitchTime) % mShapes.Count;

		// Change shape
		if (mShapeIdx != shape_idx)
		{
			mShapeIdx = shape_idx;
			mBodyInterface.SetShape(mBodyID, mShapes[mShapeIdx], true, mActivateAfterSwitch ? EActivation.Activate : EActivation.DontActivate);
		}
	}

	// Saving / restoring state for replay
	public override void SaveState(StateRecorder inStream)
	{
		inStream.Write(mTime);
		inStream.Write(mShapeIdx);
	}

	public override void RestoreState(StateRecorder inStream)
	{
		inStream.Read(ref mTime);
		inStream.Read(ref mShapeIdx);

		// Reset the shape to what was stored
		mBodyInterface.SetShape(mBodyID, mShapes[mShapeIdx], true, EActivation.DontActivate);
	}

	// Optional settings menu
	public override bool HasSettingsMenu() { return true; }

	public override void CreateSettingsMenu(ref DebugUI inUI, UIElement inSubMenu)
	{
		inUI.CreateCheckBox(inSubMenu, "Activate Body After Switch", mActivateAfterSwitch, (UICheckBox.EState inState) => { mActivateAfterSwitch = inState == UICheckBox.STATE_CHECKED; });
	}

	private bool mActivateAfterSwitch = true;
	private BodyID mBodyID = new BodyID();
	private List<Shape> mShapes = new List<Shape>();
	private float mTime = 0.0f;
	private int mShapeIdx = 0;
}
