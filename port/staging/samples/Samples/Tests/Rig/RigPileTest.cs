// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

public class RigPileTest : Test, IDisposable
{
	// Description of the test
	public override string GetDescription()
	{
		return "Tests the performance of a pile of ragdolls on a terrain.";
	}

	// Destructor
	// PORT-TODO(destructor): destructor with a body; the ragdolls are removed from the physics system here and the owner must call Dispose
	public void Dispose()
	{
		foreach (Ragdoll r in mRagdolls)
			r.RemoveFromPhysicsSystem();
	}

	// Number used to scale the terrain and camera movement to the scene
	public override float GetWorldScale()
	{
		return 0.2f;
	}

	[SkipLocalsInit]
	public override void Initialize()
	{
		if (string.CompareOrdinal(sSceneName, "PerlinMesh") == 0)
		{
			// Default terrain
			CreateMeshTerrain();
		}
		else if (string.CompareOrdinal(sSceneName, "PerlinHeightField") == 0)
		{
			// Default terrain
			CreateHeightFieldTerrain();
		}
		else
		{
			// Load scene
			PhysicsScene scene = default;
			using var stream = new AssetStream(ToLower((string)sSceneName) + ".bof");
			if (!ObjectStreamIn.sReadObject(stream.Get(), scene))
				FatalError("Failed to load scene");
			foreach (BodyCreationSettings body in scene.GetBodies())
				body.mObjectLayer = Layers.NON_MOVING;
			scene.FixInvalidScales();
			scene.CreateBodies(mPhysicsSystem);
		}

		// Load ragdoll
		RagdollSettings settings = RagdollLoader.sLoad("Human.tof", EMotionType.Dynamic);

		// Load animation
		const int cAnimationCount = 4;
		SkeletalAnimation[] animation = new SkeletalAnimation[cAnimationCount];
		for (int i = 0; i < cAnimationCount; ++i)
		{
			using var stream = new AssetStream(StringFormat(string.Create(CultureInfo.InvariantCulture, $"Human/dead_pose{i + 1}.tof")));
			if (!ObjectStreamIn.sReadObject(stream.Get(), animation[i]))
				FatalError("Could not open animation");
		}

		const float cHorizontalSeparation = 4.0f;
		const float cVerticalSeparation = 0.6f;

		// Limit the size of the piles so we don't go over 160 ragdolls
		int pile_size = (160 / Square(sNumPilesPerAxis) < sPileSize ? 160 / Square(sNumPilesPerAxis) : sPileSize);

		// Create piles
		var random = new Mt19937();
		var angle = new UniformRealDistribution<float>(0.0f, JPH_PI);
		uint32 group_id = 1;
		for (int row = 0; row < sNumPilesPerAxis; ++row)
			for (int col = 0; col < sNumPilesPerAxis; ++col)
			{
				// Determine start location of ray
				RVec3 start = new RVec3(cHorizontalSeparation * (col - (sNumPilesPerAxis - 1) / 2.0f), 100, cHorizontalSeparation * (row - (sNumPilesPerAxis - 1) / 2.0f));

				// Cast ray down to terrain
				RayCastResult hit;
				Unsafe.SkipInit(out hit);
				Vec3 ray_direction = new Vec3(0, -200, 0);
				RRayCast ray = new RRayCast(start, ray_direction);
				if (mPhysicsSystem.GetNarrowPhaseQuery().CastRay(ray, hit, new SpecifiedBroadPhaseLayerFilter(BroadPhaseLayers.NON_MOVING), new SpecifiedObjectLayerFilter(Layers.NON_MOVING)))
					start = ray.GetPointOnRay(hit.mFraction);

				for (int i = 0; i < pile_size; ++i)
				{
					// Create ragdoll
					Ragdoll ragdoll = settings.CreateRagdoll(group_id++, 0, mPhysicsSystem);

					// Sample pose
					SkeletonPose pose = new SkeletonPose();
					pose.SetSkeleton(settings.GetSkeleton());
					animation[random.Invoke() % cAnimationCount].Sample(0.0f, pose);

					// Override root
					pose.SetRootOffset(start);
					ref SkeletalAnimation.JointState root = ref pose.GetJoint(0);
					root.mTranslation = new Vec3(0, cVerticalSeparation * (i + 1), 0);
					root.mRotation = Quat.sRotation(Vec3.sAxisY(), angle.Invoke(random)) * root.mRotation;
					pose.CalculateJointMatrices();

					// Drive to pose
					ragdoll.SetPose(pose);
					ragdoll.DriveToPoseUsingMotors(pose);
					ragdoll.AddToPhysicsSystem(EActivation.Activate);

					mRagdolls.Add(ragdoll);
				}
			}
	}

	// Optional settings menu
	public override bool HasSettingsMenu()
	{
		return true;
	}

	// PORT-TODO(type): inUI is a pointer to the struct DebugUI captured by lambdas; a ref parameter cannot be captured, and a by-value copy would not share the object
	public override void CreateSettingsMenu(ref DebugUI inUI, UIElement inSubMenu)
	{
		inUI.CreateTextButton(inSubMenu, "Select Scene", () =>
		{
			UIElement scene_name = inUI.CreateMenu();
			for (uint i = 0; i < (uint)sScenes.Length; ++i)
				// PORT-TODO(flow): the C++ lambda captures i by value on each pass; a C# for-loop variable is shared by the lambda, so every button selects the last scene
				inUI.CreateTextButton(scene_name, sScenes[i], () => { sSceneName = sScenes[i]; RestartTest(); });
			inUI.ShowMenu(scene_name);
		});

		inUI.CreateSlider(inSubMenu, "Num Ragdolls Per Pile", (float)sPileSize, 1, 160, 1, (float inValue) => { sPileSize = (int)inValue; });
		inUI.CreateSlider(inSubMenu, "Num Piles Per Axis", (float)sNumPilesPerAxis, 1, 4, 1, (float inValue) => { sNumPilesPerAxis = (int)inValue; });
	}

	// List of possible scene names
	private static string[] sScenes =
	[
		"PerlinMesh",
		"PerlinHeightField",
		"Terrain1",
		"Terrain2",
	];

	// Filename of animation to load for this test
	private static string sSceneName =
#if DEBUG
		"PerlinMesh";
#else
		"Terrain1";
#endif

	// Number of ragdolls per pile
	private static int sPileSize =
#if DEBUG
		5;
#else
		10;
#endif

	// Number of piles per axis
	private static int sNumPilesPerAxis =
#if DEBUG
		2;
#else
		4;
#endif

	// All active ragdolls
	private List<Ragdoll> mRagdolls = new List<Ragdoll>();
}
