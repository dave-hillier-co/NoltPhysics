// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

// Jolt includes
// Local includes

namespace Nolt;

// A scene that loads a part of a Horizon Zero Dawn level and drops many ragdolls on the terrain (motors enabled)
public class RagdollScene : PerformanceTestScene
{
	public RagdollScene(int inNumPilesPerAxis, int inPileSize, float inVerticalSeparation)
	{
		mNumPilesPerAxis = inNumPilesPerAxis;
		mPileSize = inPileSize;
		mVerticalSeparation = inVerticalSeparation;
	}

	public override string GetName()
	{
		return mNumPilesPerAxis == 1? "RagdollSinglePile" : "Ragdoll";
	}

	public override bool Load(string inAssetPath)
	{
		// Load ragdoll
		if (!ObjectStreamIn.sReadObject((inAssetPath + "Human.tof"), mRagdollSettings))
		{
			// PORT-TODO(other): cerr output has no mapping in the conventions; Console.Error.WriteLine assumed
			Console.Error.WriteLine("Unable to load ragdoll");
			return false;
		}
		foreach (BodyCreationSettings body in mRagdollSettings.mParts)
			body.mObjectLayer = Layers.MOVING;

		// Init ragdoll
		mRagdollSettings.GetSkeleton().CalculateParentJointIndices();
		mRagdollSettings.Stabilize();
		mRagdollSettings.CalculateBodyIndexToConstraintIndex();
		mRagdollSettings.CalculateConstraintIndexToBodyIdxPair();

		// Load animation
		if (!ObjectStreamIn.sReadObject((inAssetPath + "Human/dead_pose1.tof"), mAnimation))
		{
			// PORT-TODO(other): cerr output has no mapping in the conventions; Console.Error.WriteLine assumed
			Console.Error.WriteLine("Unable to load animation");
			return false;
		}

		// Sample pose
		mPose.SetSkeleton(mRagdollSettings.GetSkeleton());
		mAnimation.Sample(0.0f, mPose);

		// Read the background scene
		if (!ObjectStreamIn.sReadObject((inAssetPath + "terrain2.bof"), mBackground))
		{
			// PORT-TODO(other): cerr output has no mapping in the conventions; Console.Error.WriteLine assumed
			Console.Error.WriteLine("Unable to load terrain");
			return false;
		}
		foreach (BodyCreationSettings body in mBackground.GetBodies())
			body.mObjectLayer = Layers.NON_MOVING;
		mBackground.FixInvalidScales();

		return true;
	}

	public override void StartTest(PhysicsSystem inPhysicsSystem, EMotionQuality inMotionQuality)
	{
		// Test configuration
		const Real cHorizontalSeparation = (Real)4.0;

		// Set motion quality on ragdoll
		foreach (BodyCreationSettings body in mRagdollSettings.mParts)
			body.mMotionQuality = inMotionQuality;

		// Add background geometry
		mBackground.CreateBodies(inPhysicsSystem);

		// Create ragdoll piles
		uint32 group_id = 1;
		for (int row = 0; row < mNumPilesPerAxis; ++row)
			for (int col = 0; col < mNumPilesPerAxis; ++col)
			{
				// Determine start location of ray
				RVec3 start = new RVec3(cHorizontalSeparation * (col - (mNumPilesPerAxis - 1) / (Real)2.0), 100, cHorizontalSeparation * (row - (mNumPilesPerAxis - 1) / (Real)2.0));

				// Cast ray down to terrain
				RayCastResult hit = new RayCastResult();
				Vec3 ray_direction = new Vec3(0, -200, 0);
				RRayCast ray = new RRayCast(start, ray_direction);
				if (inPhysicsSystem.GetNarrowPhaseQuery().CastRay(ray, hit, new SpecifiedBroadPhaseLayerFilter(BroadPhaseLayers.NON_MOVING), new SpecifiedObjectLayerFilter(Layers.NON_MOVING)))
					start = ray.GetPointOnRay(hit.mFraction);

				for (int i = 0; i < mPileSize; ++i)
				{
					// Create ragdoll
					Ragdoll ragdoll = mRagdollSettings.CreateRagdoll(group_id++, 0, inPhysicsSystem);

					// Override root
					SkeletonPose pose_copy = mPose;
					pose_copy.SetRootOffset(start);
					ref SkeletalAnimation.JointState root = ref pose_copy.GetJoint(0);
					root.mTranslation = new Vec3(0, mVerticalSeparation * (i + 1), 0);
					float angle = 2.0f * JPH_PI * (float)i / (float)mPileSize;
					root.mRotation = Quat.sRotation(Vec3.sAxisY(), angle) * root.mRotation;
					pose_copy.CalculateJointMatrices();

					// Drive to pose
					ragdoll.SetPose(pose_copy);
					ragdoll.DriveToPoseUsingMotors(pose_copy);
					ragdoll.AddToPhysicsSystem(EActivation.Activate);

					// Keep reference
					mRagdolls.Add(ragdoll);
				}
			}
	}

	public override void StopTest(PhysicsSystem inPhysicsSystem)
	{
		// Remove ragdolls
		foreach (Ragdoll ragdoll in mRagdolls)
			ragdoll.RemoveFromPhysicsSystem();
		mRagdolls.Clear();
	}

	private int mNumPilesPerAxis;
	private int mPileSize;
	private float mVerticalSeparation;
	private RagdollSettings mRagdollSettings;
	private SkeletalAnimation mAnimation;
	private SkeletonPose mPose = new SkeletonPose();
	private PhysicsScene mBackground;
	private List<Ragdoll> mRagdolls = new List<Ragdoll>();
}
