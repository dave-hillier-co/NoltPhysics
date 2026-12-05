// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Text;

namespace Nolt;

public class LoadSaveBinaryRigTest : Test, IDisposable
{
	// Description of the test
	public override string GetDescription()
	{
		return "Loads a ragdoll from disc, writes it to a binary stream, loads it again and simulates it.";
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

		MemoryStream data = new MemoryStream();

		{
			// Load ragdoll
			RagdollSettings settings = RagdollLoader.sLoad("Human.tof", MotionType.Dynamic);

			// Add an additional constraint between the left and right arm to test loading/saving of additional constraints
			Skeleton skeleton = settings.GetSkeleton();
			int left_arm = skeleton.GetJointIndex("L_Wrist_sjnt_0");
			int right_arm = skeleton.GetJointIndex("R_Wrist_sjnt_0");
			DistanceConstraintSettings constraint = new DistanceConstraintSettings();
			constraint.Space = ConstraintSpace.LocalToBodyCOM;
			constraint.MaxDistance = 0.1f;
			constraint.MinDistance = 0.1f;
			settings.AdditionalConstraints.Add(new RagdollSettings.AdditionalConstraint(left_arm, right_arm, constraint));

			// Save it to a binary stream
			StreamOutWrapper stream_out = new StreamOutWrapper(data);
			settings.SaveBinaryState(stream_out, true /* Save shape */, true /* Save group filter */);
		}

		data.Position = 0;
		StreamInWrapper stream_in = new StreamInWrapper(data);
		Result<RagdollSettings> result = RagdollSettings.RestoreFromBinaryState(stream_in);
		if (result.HasError)
			FatalError(result.GetError());

		// Create ragdoll
		mRagdoll = result.Get().CreateRagdoll(0, 0, mPhysicsSystem);
		mRagdoll.AddToPhysicsSystem(Activation.Activate);
	}

	// Our ragdoll
	private Ragdoll mRagdoll;
}
