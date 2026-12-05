// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

internal class KinematicRigTest : Test, IDisposable
{
	// Description of the test
	public override string GetDescription()
	{
		return "Tests a kinematic ragdoll moving towards a wall of boxes.\n" +
			"Also demonstrates that kinematic bodies don't get influenced by static bodies.";
	}

	// Destructor
	// PORT-TODO(destructor): the source destructor removes the ragdoll from the physics system; Dispose must be called by the owner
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

		// Wall
		Shape box_shape = new BoxShape(new Vec3(0.2f, 0.2f, 0.2f), 0.01f);
		for (int i = 0; i < 3; ++i)
			for (int j = i / 2; j < 10 - (i + 1) / 2; ++j)
			{
				RVec3 position = new RVec3(-2.0f + j * 0.4f + ((i & 1) != 0 ? 0.2f : 0.0f), 0.2f + i * 0.4f, -2.0f);
				mBodyInterface.CreateAndAddBody(new BodyCreationSettings(box_shape, position, Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.DontActivate);
			}

		// Bar to hit head against
		// (this should not affect the kinematic ragdoll)
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(2.0f, 0.1f, 0.1f), 0.01f), new RVec3(0, 1.5f, -2.0f), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Load ragdoll
		mRagdollSettings = RagdollLoader.sLoad("Human.tof", EMotionType.Kinematic);

		// Create ragdoll
		mRagdoll = mRagdollSettings.CreateRagdoll(0, 0, mPhysicsSystem);
		mRagdoll.AddToPhysicsSystem(EActivation.Activate);

		// Load animation
		using var stream = new AssetStream("Human/walk.tof");
		if (!ObjectStreamIn.sReadObject(stream.Get(), mAnimation))
			FatalError("Could not open animation");

		// Initialize pose
		mPose.SetSkeleton(mRagdollSettings.GetSkeleton());

		// Position ragdoll
		mAnimation.Sample(0.0f, mPose);
		mPose.CalculateJointMatrices();
		mRagdoll.SetPose(mPose);
	}

	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		// Sample previous pose and draw it (ragdoll should have achieved this position)
		mAnimation.Sample(mTime, mPose);
		mPose.CalculateJointMatrices();
#if JPH_DEBUG_RENDERER
		// PORT-TODO(type): the kind of PoseDrawSettings is not in this unit's table; the source dereferences the pointer, written here as the object itself
		mPose.Draw(inParams.mPoseDrawSettings, mDebugRenderer);
#endif // JPH_DEBUG_RENDERER

		// Update time
		mTime += inParams.mDeltaTime;

		// Sample new pose
		mAnimation.Sample(mTime, mPose);
		mPose.CalculateJointMatrices();

		mRagdoll.DriveToPoseUsingKinematics(mPose, inParams.mDeltaTime);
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

	private float mTime = 0.0f;
	private RagdollSettings mRagdollSettings;
	private Ragdoll mRagdoll;
	private SkeletalAnimation mAnimation;
	private SkeletonPose mPose = new SkeletonPose();
}
