// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class LoadSaveRigTest : Test, IDisposable
{
	// Description of the test
	public override string GetDescription()
	{
		return "Loads a ragdoll from disc, writes it to an object stream, loads it again and simulates it.";
	}

	// Destructor
	// PORT-TODO(destructor): the destructor removes mRagdoll from the physics system; it no longer runs at a known point, so the owner must call Dispose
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

		StringBuilder data = new StringBuilder();

		{
			// Load ragdoll
			// PORT-TODO(other): settings is declared in this block and again in the enclosing block below; C# forbids the same local name in both scopes
			RagdollSettings settings = RagdollLoader.sLoad("Human.tof", EMotionType.Dynamic);

			// Add an additional constraint between the left and right arm to test loading/saving of additional constraints
			Skeleton skeleton = settings.GetSkeleton();
			int left_arm = skeleton.GetJointIndex("L_Wrist_sjnt_0");
			int right_arm = skeleton.GetJointIndex("R_Wrist_sjnt_0");
			DistanceConstraintSettings constraint = new DistanceConstraintSettings();
			constraint.mSpace = EConstraintSpace.LocalToBodyCOM;
			constraint.mMaxDistance = 0.1f;
			constraint.mMinDistance = 0.1f;
			settings.mAdditionalConstraints.Add(new RagdollSettings.AdditionalConstraint(left_arm, right_arm, constraint));

			// Write ragdoll
			if (!ObjectStreamOut.sWriteObject(data, ObjectStream.EStreamType.Text, settings))
				FatalError("Failed to save ragdoll");
		}

		// Read ragdoll back in
		RagdollSettings settings = default;
		if (!ObjectStreamIn.sReadObject(data, settings))
			FatalError("Failed to load ragdoll");

		// Parent joint indices are not stored so need to be calculated again
		settings.GetSkeleton().CalculateParentJointIndices();

		// Create ragdoll
		mRagdoll = settings.CreateRagdoll(0, 0, mPhysicsSystem);
		mRagdoll.AddToPhysicsSystem(EActivation.Activate);
	}

	// Our ragdoll
	private Ragdoll mRagdoll;
}
