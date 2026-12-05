// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

public class PoweredRigTest : Test, IDisposable
{
	// Description of the test
	public override string GetDescription()
	{
		return "Demonstrates how to use motors to drive a ragdoll to a pose.";
	}

	// Destructor
	// PORT-TODO(destructor): the destructor body becomes Dispose on IDisposable; Test's destructor contract is not in the brief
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
		mRagdollSettings = RagdollLoader.sLoad("Human.tof", EMotionType.Dynamic);

		// Create ragdoll
		mRagdoll = mRagdollSettings.CreateRagdoll(0, 0, mPhysicsSystem);
		mRagdoll.AddToPhysicsSystem(EActivation.Activate);

		// Load animation
		using var stream = new AssetStream("Human/" + sAnimationName + ".tof");
		if (!ObjectStreamIn.sReadObject(stream.Get(), ref mAnimation))
			FatalError("Could not open animation");

		// Initialize pose
		mPose.SetSkeleton(mRagdollSettings.GetSkeleton());
		mPrevPose.SetSkeleton(mRagdollSettings.GetSkeleton());

		// Position ragdoll
		mAnimation.Sample(0.0f, mPose);
		mPose.CalculateJointMatrices();
		mRagdoll.SetPose(mPose);
	}

	[SkipLocalsInit]
	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		float prev_time = mTime;

		// Update time
		mTime += inParams.mDeltaTime;

		// Sample new pose
		mAnimation.Sample(mTime, mPose);

		// Place the root joint on the first body so that we draw the pose in the right place
		Unsafe.SkipInit(out RVec3 root_offset);
		ref SkeletalAnimation.JointState joint = ref mPose.GetJoint(0);
		joint.mTranslation = Vec3.sZero(); // All the translation goes into the root offset
		mRagdoll.GetRootTransform(root_offset, joint.mRotation);
		mPose.SetRootOffset(root_offset);
		mPose.CalculateJointMatrices();
#if JPH_DEBUG_RENDERER
		mPose.Draw(inParams.mPoseDrawSettings, mDebugRenderer);
#endif // JPH_DEBUG_RENDERER

		// Sample previous pose (you can also store this, but since we can scrub back in time we need to resample)
		mAnimation.Sample(prev_time, mPrevPose);
		mPrevPose.GetJoint(0) = joint;
		mPrevPose.SetRootOffset(root_offset);
		mPrevPose.CalculateJointMatrices();

		// Measure max error to previous target pose (we drove to that last frame so that's what we should have reached now)
		double avg_error = 0.0, max_error = 0.0;
		for (int j = 0; j < mPose.GetSkeleton().GetJointCount(); ++j)
		{
			int constraint_index = mRagdollSettings.GetConstraintIndexForBodyIndex(j);
			if (constraint_index < 0)
				continue;
			TwoBodyConstraint constraint = mRagdoll.GetConstraint(constraint_index);

			RMat44 target = RMat44.sTranslation(root_offset) * mPrevPose.GetJointMatrix(j);
			RMat44 actual = constraint.GetBody2().GetCenterOfMassTransform() * constraint.GetConstraintToBody2Matrix();
			double error = (double)(target.GetTranslation() - actual.GetTranslation()).Length();
			max_error = (max_error < error ? error : max_error);
			avg_error += error;
		}
		avg_error /= mPose.GetSkeleton().GetJointCount();
		mDebugRenderer.DrawText3D(root_offset, $"AvgErr: {FormatG(avg_error, 3)}, MaxErr: {FormatG(max_error, 3)}", Color.sWhite, 0.1f);

		if (sMotorMode == 0)
			mRagdoll.DriveToPoseUsingMotors(mPose);
		else
			mRagdoll.DriveToPoseUsingMotors(mPrevPose, mPose, inParams.mDeltaTime);
	}

	// Optional settings menu
	public override bool HasSettingsMenu()
	{
		return true;
	}

	// PORT-TODO(type): inUI is a pointer to a struct that the lambdas below capture; a ref parameter cannot be captured by a lambda
	public override void CreateSettingsMenu(ref DebugUI inUI, UIElement inSubMenu)
	{
		inUI.CreateTextButton(inSubMenu, "Select Animation", () =>
		{
			UIElement animation_name = inUI.CreateMenu();
			for (uint i = 0; i < size(sAnimations); ++i)
			{
				uint animation_index = i; // the source captures i by value, and a C# for variable is shared by every lambda
				inUI.CreateTextButton(animation_name, sAnimations[i], () => { sAnimationName = sAnimations[animation_index]; RestartTest(); });
			}
			inUI.ShowMenu(animation_name);
		});

		inUI.CreateComboBox(inSubMenu, "Motor", new List<string> { "Position", "PositionAndVelocity" }, (int)sMotorMode, (int inItem) => { sMotorMode = inItem; });
	}

	// Saving / restoring state for replay
	public override void SaveState(StateRecorder inStream)
	{
		inStream.Write(mTime);
	}

	public override void RestoreState(StateRecorder inStream)
	{
		inStream.Read(mTime);
	}

	// List of possible animation names
	private static string[] sAnimations = { "neutral", "walk", "sprint", "dead_pose1", "dead_pose2", "dead_pose3", "dead_pose4" };

	// Filename of animation to load for this test
	private static string sAnimationName = "sprint";

	// Drive to pose using position motors (0) or position and velocity motors (1)
	private static int sMotorMode = 0;

	private float mTime = 0.0f;
	private RagdollSettings mRagdollSettings;
	private Ragdoll mRagdoll;
	private SkeletalAnimation mAnimation;
	private SkeletonPose mPrevPose = new SkeletonPose();
	private SkeletonPose mPose = new SkeletonPose();
}
