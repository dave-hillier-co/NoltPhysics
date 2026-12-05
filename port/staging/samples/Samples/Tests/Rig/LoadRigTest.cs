// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class LoadRigTest : Test, IDisposable
{
	// Description of the test
	public override string GetDescription()
	{
		return "Loads a ragdoll from disc and simulates it.";
	}

	// Destructor
	// PORT-TODO(destructor): the source destructor removes the ragdoll from the physics system; Dispose must run at a known point
	public void Dispose()
	{
		mRagdoll.RemoveFromPhysicsSystem();
	}

	// Number used to scale the terrain and camera movement to the scene
	public override float GetWorldScale()
	{
		return 0.2f;
	}

	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// Load ragdoll
		mRagdollSettings = RagdollLoader.sLoad("Human.tof", EMotionType.Dynamic, sConstraintType);

		// Create ragdoll
		mRagdoll = mRagdollSettings.CreateRagdoll(0, 0, mPhysicsSystem);
		mRagdoll.AddToPhysicsSystem(EActivation.Activate);
	}

	// Optional settings menu
	public override bool HasSettingsMenu()
	{
		return true;
	}

	// PORT-TODO(type): DebugUI is a struct, so the pointer parameter is a ref, but the lambdas below capture inUI, which C# does not allow for a ref parameter
	public override void CreateSettingsMenu(ref DebugUI inUI, UIElement inSubMenu)
	{
		inUI.CreateTextButton(inSubMenu, "Constraint Type", () => {
			UIElement constraint_type = inUI.CreateMenu();
			for (uint i = 0; i < size(sTypes); ++i)
				// PORT-TODO(other): the source lambda captures i by value per iteration; C# captures the loop variable, so every button would see the last value of i
				inUI.CreateTextButton(constraint_type, sTypes[i].mName, () => { sConstraintType = sTypes[i].mType; RestartTest(); });
			inUI.ShowMenu(constraint_type);
		});
	}

	// Our ragdoll
	private RagdollSettings mRagdollSettings;
	private Ragdoll mRagdoll;

	private struct ConstraintNameAndType
	{
		public string mName;
		public EConstraintOverride mType;
	}

	// List of possible constraint types and their names
	private static ConstraintNameAndType[] sTypes = new ConstraintNameAndType[]
	{
		new ConstraintNameAndType { mName = "Fixed",	mType = EConstraintOverride.TypeFixed },
		new ConstraintNameAndType { mName = "Point",	mType = EConstraintOverride.TypePoint },
		new ConstraintNameAndType { mName = "Hinge",	mType = EConstraintOverride.TypeHinge },
		new ConstraintNameAndType { mName = "Slider",	mType = EConstraintOverride.TypeSlider },
		new ConstraintNameAndType { mName = "Cone",		mType = EConstraintOverride.TypeCone },
		new ConstraintNameAndType { mName = "Ragdoll",	mType = EConstraintOverride.TypeRagdoll },
	};

	// Type of constraints to create for this test
	private static EConstraintOverride sConstraintType = EConstraintOverride.TypeRagdoll;
}
