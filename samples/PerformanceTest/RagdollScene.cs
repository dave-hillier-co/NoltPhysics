// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

// Jolt includes
// Local includes

namespace Nolt;

// A scene that loads a part of a Horizon Zero Dawn level and drops many ragdolls on the terrain (motors enabled)
public class RagdollScene : PerformanceTestScene
{
	public RagdollScene(int numPilesPerAxis, int pileSize, float verticalSeparation)
	{
		_numPilesPerAxis = numPilesPerAxis;
		_pileSize = pileSize;
		_verticalSeparation = verticalSeparation;
	}

	public override string GetName() => _numPilesPerAxis == 1 ? "RagdollSinglePile" : "Ragdoll";

	public override bool Load(string assetPath)
	{
		// Load ragdoll
		if (!ObjectStreamIn.sReadObject((assetPath + "Human.tof"), out _ragdollSettings))
		{
			Console.Error.WriteLine("Unable to load ragdoll");
			return false;
		}
		foreach (BodyCreationSettings body in _ragdollSettings.mParts)
			body.mObjectLayer = Layers.MOVING;

		// Init ragdoll
		_ragdollSettings.GetSkeleton().CalculateParentJointIndices();
		_ragdollSettings.Stabilize();
		_ragdollSettings.CalculateBodyIndexToConstraintIndex();
		_ragdollSettings.CalculateConstraintIndexToBodyIdxPair();

		// Load animation
		if (!ObjectStreamIn.sReadObject((assetPath + "Human/dead_pose1.tof"), out _animation))
		{
			Console.Error.WriteLine("Unable to load animation");
			return false;
		}

		// Sample pose
		_pose.SetSkeleton(_ragdollSettings.GetSkeleton());
		_animation.Sample(0.0f, ref _pose);

		// Read the background scene
		if (!ObjectStreamIn.sReadObject((assetPath + "terrain2.bof"), out _background))
		{
			Console.Error.WriteLine("Unable to load terrain");
			return false;
		}
		foreach (BodyCreationSettings body in _background.GetBodies())
			body.mObjectLayer = Layers.NON_MOVING;
		_background.FixInvalidScales();

		return true;
	}

	public override void StartTest(PhysicsSystem physicsSystem, EMotionQuality motionQuality)
	{
		// Test configuration
		const Real HorizontalSeparation = (Real)4.0;

		// Set motion quality on ragdoll
		foreach (BodyCreationSettings body in _ragdollSettings.mParts)
			body.mMotionQuality = motionQuality;

		// Add background geometry
		_background.CreateBodies(physicsSystem);

		// Create ragdoll piles
		uint32 groupId = 1;
		for (int row = 0; row < _numPilesPerAxis; ++row)
			for (int col = 0; col < _numPilesPerAxis; ++col)
			{
				// Determine start location of ray
				RVec3 start = new(HorizontalSeparation * (col - (_numPilesPerAxis - 1) / (Real)2.0), 100, HorizontalSeparation * (row - (_numPilesPerAxis - 1) / (Real)2.0));

				// Cast ray down to terrain
				RayCastResult hit = new();
				Vec3 rayDirection = new(0, -200, 0);
				RRayCast ray = new(start, rayDirection);
				if (physicsSystem.GetNarrowPhaseQuery().CastRay(ray, ref hit, new SpecifiedBroadPhaseLayerFilter(BroadPhaseLayers.NON_MOVING), new SpecifiedObjectLayerFilter(Layers.NON_MOVING)))
					start = ray.GetPointOnRay(hit.mFraction);

				for (int i = 0; i < _pileSize; ++i)
				{
					// Create ragdoll
					Ragdoll ragdoll = _ragdollSettings.CreateRagdoll(groupId++, 0, physicsSystem);

					// Override root
					SkeletonPose poseCopy = new(_pose);
					poseCopy.SetRootOffset(start);
					ref SkeletalAnimation.JointState root = ref poseCopy.GetJoint(0);
					root.mTranslation = new Vec3(0, _verticalSeparation * (i + 1), 0);
					float angle = 2.0f * JPH_PI * (float)i / (float)_pileSize;
					root.mRotation = Quat.sRotation(Vec3.sAxisY(), angle) * root.mRotation;
					poseCopy.CalculateJointMatrices();

					// Drive to pose
					ragdoll.SetPose(poseCopy);
					ragdoll.DriveToPoseUsingMotors(poseCopy);
					ragdoll.AddToPhysicsSystem(EActivation.Activate);

					// Keep reference
					_ragdolls.Add(ragdoll);
				}
			}
	}

	public override void StopTest(PhysicsSystem physicsSystem)
	{
		// Remove ragdolls
		foreach (Ragdoll ragdoll in _ragdolls)
			ragdoll.RemoveFromPhysicsSystem();
		_ragdolls.Clear();
	}

	private readonly int _numPilesPerAxis;
	private readonly int _pileSize;
	private readonly float _verticalSeparation;
	private RagdollSettings _ragdollSettings;
	private SkeletalAnimation _animation;
	private SkeletonPose _pose = new();
	private PhysicsScene _background;
	private readonly List<Ragdoll> _ragdolls = new();
}
