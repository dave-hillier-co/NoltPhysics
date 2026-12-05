// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Text;

namespace Nolt;

public class LoadSaveRigTest : Test, IDisposable
{
	// Description of the test
	public override string GetDescription()
	{
		return "Loads a ragdoll from disc, writes it to an object stream, loads it again and simulates it.";
	}

	// Destructor
	public override void Dispose()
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
			RagdollSettings settings_out = RagdollLoader.sLoad("Human.tof", MotionType.Dynamic);

			// Add an additional constraint between the left and right arm to test loading/saving of additional constraints
			Skeleton skeleton = settings_out.GetSkeleton();
			int left_arm = skeleton.GetJointIndex("L_Wrist_sjnt_0");
			int right_arm = skeleton.GetJointIndex("R_Wrist_sjnt_0");
			DistanceConstraintSettings constraint = new DistanceConstraintSettings();
			constraint.Space = ConstraintSpace.LocalToBodyCOM;
			constraint.MaxDistance = 0.1f;
			constraint.MinDistance = 0.1f;
			settings_out.AdditionalConstraints.Add(new RagdollSettings.AdditionalConstraint(left_arm, right_arm, constraint));

			// Write ragdoll
			if (!ObjectStreamOut.sWriteObject(data, ObjectStream.StreamType.Text, settings_out))
				FatalError("Failed to save ragdoll");
		}

		// Read ragdoll back in
		RagdollSettings settings = default;
		if (!ObjectStreamIn.sReadObject(data, out settings))
			FatalError("Failed to load ragdoll");

		// Parent joint indices are not stored so need to be calculated again
		settings.GetSkeleton().CalculateParentJointIndices();

		// Create ragdoll
		mRagdoll = settings.CreateRagdoll(0, 0, mPhysicsSystem);
		mRagdoll.AddToPhysicsSystem(Activation.Activate);
	}

	// Our ragdoll
	private Ragdoll mRagdoll;
}
