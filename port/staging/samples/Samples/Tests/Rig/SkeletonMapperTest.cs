// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2022 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class SkeletonMapperTest : Test, IDisposable
{
	public override string GetDescription()
	{
		return "Shows how you can map a high detail animation skeleton on a low detail physics skeleton and back.";
	}

	// Destructor
	// PORT-TODO(destructor): the ragdoll must be removed from the physics system when this test is disposed
	public void Dispose()
	{
		mRagdoll.RemoveFromPhysicsSystem();
	}

	// Number used to scale the terrain and camera movement to the scene
	public override float GetWorldScale() { return 0.2f; }

	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// Load ragdoll
		mRagdollSettings = RagdollLoader.sLoad("Human.tof", EMotionType.Dynamic);

		// Create ragdoll
		mRagdoll = mRagdollSettings.CreateRagdoll(0, 0, mPhysicsSystem);
		mRagdoll.AddToPhysicsSystem(EActivation.Activate);

		// Load neutral animation for ragdoll
		SkeletalAnimation neutral_ragdoll = null;
		{
			using var stream = new AssetStream("Human/neutral.tof");
			if (!ObjectStreamIn.sReadObject(stream.Get(), neutral_ragdoll))
				FatalError("Could not open neutral animation");
		}

		// Load animation skeleton
		Skeleton animation_skeleton = null;
		{
			using var stream = new AssetStream("Human/skeleton_hd.tof");
			if (!ObjectStreamIn.sReadObject(stream.Get(), animation_skeleton))
				FatalError("Could not open skeleton_hd");
			animation_skeleton.CalculateParentJointIndices();
		}

		// Load neutral animation
		SkeletalAnimation neutral_animation = null;
		{
			using var stream = new AssetStream("Human/neutral_hd.tof");
			if (!ObjectStreamIn.sReadObject(stream.Get(), neutral_animation))
				FatalError("Could not open neutral_hd animation");
		}

		// Load test animation
		{
			using var stream = new AssetStream("Human/jog_hd.tof");
			if (!ObjectStreamIn.sReadObject(stream.Get(), mAnimation))
				FatalError("Could not open jog_hd animation");
		}

		// Initialize pose
		mAnimatedPose.SetSkeleton(animation_skeleton);
		mRagdollPose.SetSkeleton(mRagdollSettings.GetSkeleton());

		// Calculate neutral poses and initialize skeleton mapper
		neutral_ragdoll.Sample(0.0f, mRagdollPose);
		mRagdollPose.CalculateJointMatrices();
		neutral_animation.Sample(0.0f, mAnimatedPose);
		mAnimatedPose.CalculateJointMatrices();
		mRagdollToAnimated.Initialize(mRagdollPose.GetSkeleton(), CollectionsMarshal.AsSpan(mRagdollPose.GetJointMatrices()), mAnimatedPose.GetSkeleton(), CollectionsMarshal.AsSpan(mAnimatedPose.GetJointMatrices()));

		// Optionally lock translations (this can be used to prevent ragdolls from stretching)
		// Try wildly dragging the ragdoll by the head (using spacebar) to see how the ragdoll stretches under stress
		if (sLockTranslations)
			mRagdollToAnimated.LockAllTranslations(mAnimatedPose.GetSkeleton(), CollectionsMarshal.AsSpan(mAnimatedPose.GetJointMatrices()));

		// Calculate initial pose and set it
		CalculateRagdollPose();
		mRagdoll.SetPose(mRagdollPose);
	}

	private void CalculateRagdollPose()
	{
		// Sample new animated pose
		mAnimation.Sample(mTime, mAnimatedPose);
		mAnimatedPose.CalculateJointMatrices();

		// Map to ragdoll pose
		mRagdollToAnimated.MapReverse(CollectionsMarshal.AsSpan(mAnimatedPose.GetJointMatrices()), CollectionsMarshal.AsSpan(mRagdollPose.GetJointMatrices()));
		mRagdollPose.CalculateJointStates();
	}

	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		// Update time
		mTime += inParams.mDeltaTime;

		// Drive the ragdoll pose and drive motors to reach it
		CalculateRagdollPose();
		mRagdoll.DriveToPoseUsingMotors(mRagdollPose);

#if JPH_DEBUG_RENDERER
		// Draw animated skeleton
		// PORT-TODO(type): the kind of PoseDrawSettings is not in the brief; the dereference of mPoseDrawSettings is kept as the object reference
		mAnimatedPose.Draw(inParams.mPoseDrawSettings, mDebugRenderer);
		mDebugRenderer.DrawText3D(mAnimatedPose.GetRootOffset() + mAnimatedPose.GetJointMatrix(0).GetTranslation(), "Animated", Color.sWhite, 0.2f);

		// Draw mapped skeleton
		RMat44 offset = RMat44.sTranslation(RVec3(1.0f, 0, 0));
		mRagdollPose.Draw(inParams.mPoseDrawSettings, mDebugRenderer, offset);
		mDebugRenderer.DrawText3D(offset * (mAnimatedPose.GetRootOffset() + mAnimatedPose.GetJointMatrix(0).GetTranslation()), "Reverse Mapped", Color.sWhite, 0.2f);
#endif // JPH_DEBUG_RENDERER

		// Get ragdoll pose in model space
		RVec3 root_offset = default;
		List<Mat44> pose1_model = new List<Mat44>();
		pose1_model.Resize(mRagdollPose.GetJointCount());
		mRagdoll.GetPose(root_offset, CollectionsMarshal.AsSpan(pose1_model));

		// Get animated pose in local space
		List<Mat44> pose2_local = new List<Mat44>();
		pose2_local.Resize(mAnimatedPose.GetJointCount());
		mAnimatedPose.CalculateLocalSpaceJointMatrices(CollectionsMarshal.AsSpan(pose2_local));

		// Map ragdoll to animated pose, filling in the extra joints using the local space animated pose
		SkeletonPose pose2_world = default;
		pose2_world.SetSkeleton(mAnimatedPose.GetSkeleton());
		pose2_world.SetRootOffset(root_offset);
		mRagdollToAnimated.Map(CollectionsMarshal.AsSpan(pose1_model), CollectionsMarshal.AsSpan(pose2_local), CollectionsMarshal.AsSpan(pose2_world.GetJointMatrices()));

#if JPH_DEBUG_RENDERER
		// Draw mapped pose
		pose2_world.Draw(inParams.mPoseDrawSettings, mDebugRenderer, offset);
		mDebugRenderer.DrawText3D(offset * pose2_world.GetJointMatrix(1).GetTranslation(), "Mapped", Color.sWhite, 0.2f);
#endif // JPH_DEBUG_RENDERER
	}

	// Optional settings menu
	public override bool HasSettingsMenu() { return true; }

	public override void CreateSettingsMenu(ref DebugUI inUI, UIElement inSubMenu)
	{
		inUI.CreateCheckBox(inSubMenu, "Lock Translations", sLockTranslations, (UICheckBox.EState inState) => { sLockTranslations = inState == UICheckBox.STATE_CHECKED; RestartTest(); });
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

	private static bool sLockTranslations = false;

	private float mTime = 0.0f;
	private RagdollSettings mRagdollSettings;
	private Ragdoll mRagdoll;
	private SkeletalAnimation mAnimation;
	private SkeletonMapper mRagdollToAnimated = new SkeletonMapper();
	private SkeletonPose mAnimatedPose = new SkeletonPose();
	private SkeletonPose mRagdollPose = new SkeletonPose();
}
