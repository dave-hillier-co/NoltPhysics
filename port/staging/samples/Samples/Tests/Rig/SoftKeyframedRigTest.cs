// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2025 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class SoftKeyframedRigTest : Test, IDisposable
{
	// Description of the test
	public override string GetDescription()
	{
		return "Tests a soft keyframed ragdoll moving towards a wall of boxes.\n" +
			"This applies velocities to dynamic bodies to force the ragdoll to follow an animation.\n" +
			"Since the bodies are dynamic, they will collide with static objects.";
	}

	// Destructor
	// PORT-TODO(destructor): the destructor removes mRagdoll from the physics system; Dispose replaces it and must be called by the owner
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
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(2.0f, 0.1f, 0.1f), 0.01f), new RVec3(0, 1.5f, -2.0f), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Load ragdoll
		mRagdollSettings = RagdollLoader.sLoad("Human.tof", EMotionType.Dynamic);

		// Limit max velocity of the bodies to avoid excessive jittering when the head hits the bar
		// Note that this also limits how fast an animation can be and as a result you can see
		// the ragdolls lag behind when the animation loops.
		// Note that the velocity doesn't need to be limited at body level, it can also be done
		// by calculating the needed velocities and clamping them instead of calling DriveToPoseUsingKinematics.
		foreach (BodyCreationSettings bcs in mRagdollSettings.mParts)
			bcs.mMaxLinearVelocity = 10.0f;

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
		mPose.Draw(inParams.mPoseDrawSettings, mDebugRenderer);
#endif // JPH_DEBUG_RENDERER

		// Update time
		mTime += inParams.mDeltaTime;

		// Sample new pose
		mAnimation.Sample(mTime, mPose);
		mPose.CalculateJointMatrices();

		// Drive the ragdoll by setting velocities
		mRagdoll.DriveToPoseUsingKinematics(mPose, inParams.mDeltaTime);

		// Cancel gravity that will be applied in the next step
		mRagdoll.AddLinearVelocity(mPhysicsSystem.GetGravity() * inParams.mDeltaTime);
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
