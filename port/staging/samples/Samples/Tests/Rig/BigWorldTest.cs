// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2022 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

public class BigWorldTest : Test, IDisposable
{
	public override string GetDescription()
	{
		return	"Tests the stability of a pile of ragdolls on a terrain at various distances from the origin.\n" +
				"Renders far away ragdoll piles at the origin in wireframe.";
	}

	// Destructor
	// PORT-TODO(destructor): destructor body is Dispose(); callers must dispose the test
	public void Dispose()
	{
		foreach (Pile pile in mPiles)
			foreach (Ragdoll r in pile.mRagdolls)
				r.RemoveFromPhysicsSystem();
	}

	// Number used to scale the terrain and camera movement to the scene
	public override float GetWorldScale()
	{
		return 0.2f;
	}

	public override void Initialize()
	{
		int cPileSize = 5;

		// Default terrain
		Body floor = CreateMeshTerrain();
		Shape shape = floor.GetShape();

		// Load ragdoll
		RagdollSettings settings = RagdollLoader.sLoad("Human.tof", EMotionType.Dynamic);

		// Load animation
		SkeletalAnimation animation = null;
		using var stream = new AssetStream("Human/dead_pose1.tof");
		if (!ObjectStreamIn.sReadObject(stream.Get(), animation))
			FatalError("Could not open animation");
		SkeletonPose pose = new SkeletonPose();
		pose.SetSkeleton(settings.GetSkeleton());
		animation.Sample(0.0f, pose);

		// Determine rotation for each ragdoll in the pile
		var random = new Mt19937();
		var angle = new UniformRealDistribution<float>(0.0f, JPH_PI);
		List<Quat> rotation = new List<Quat>();
		for (int i = 0; i < cPileSize; ++i)
			rotation.Add(Quat.sRotation(Vec3.sAxisY(), angle.Invoke(random)) * pose.GetJoint(0).mRotation);

		// Create piles at various distances
		Real[] distances = { (Real)0.0, (Real)1.0e3, (Real)5.0e3, (Real)1.0e4, (Real)5.0e4, (Real)1.0e5, (Real)1.0e6, (Real)1.0e7, (Real)1.0e8 };
		foreach (Real distance in distances)
		{
			// Calculate origin for this simulation assuming we want to be 'distance' away and the same distance along each coordinate axis
			RVec3 origin = RVec3.sReplicate(distance) / Sqrt((Real)3.0);

			// Create floor (floor at 0 was already created)
			if (distance != 0.0f)
				mBodyInterface.CreateAndAddBody(new BodyCreationSettings(shape, origin, Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

			// Create pile of ragdolls
			Pile pile = new Pile();
			pile.mOrigin = origin;
			for (int i = 0; i < cPileSize; ++i)
			{
				// Create ragdoll
				Ragdoll ragdoll = settings.CreateRagdoll(0, 0, mPhysicsSystem);

				// Override root
				ref SkeletalAnimation.JointState root = ref pose.GetJoint(0);
				root.mTranslation = Vec3.sZero();
				root.mRotation = rotation[i];
				pose.SetRootOffset(origin + new Vec3(0, 2.0f + 0.6f * i, 0));
				pose.CalculateJointMatrices();

				// Drive to pose
				ragdoll.SetPose(pose);
				ragdoll.DriveToPoseUsingMotors(pose);
				ragdoll.AddToPhysicsSystem(EActivation.Activate);

				pile.mRagdolls.Add(ragdoll);
			}

			mPiles.Add(new Pile(pile));
		}
	}

	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		int pile_idx = 0;

		foreach (Pile pile in mPiles)
			if (!pile.mOrigin.IsNearZero()) // Pile at 0 is drawn normally
			{
				// Check if we need to draw this pile
				if ((sDrawPileMask & (uint32)(1 << pile_idx)) != 0)
				{
					Color color = Color.sGetDistinctColor(pile_idx);
					bool first = true;

					foreach (Ragdoll r in pile.mRagdolls)
					{
						foreach (BodyID id in r.GetBodyIDs())
						{
							using var @lock = new BodyLockRead(mPhysicsSystem.GetBodyLockInterface(), id);
							if (@lock.Succeeded())
							{
								Body body = @lock.GetBody();

								// Shift the transform back to the origin
								RMat44 transform = body.GetCenterOfMassTransform();
								transform.SetTranslation(transform.GetTranslation() - pile.mOrigin);

								// Draw distance label for the first body
								if (first)
								{
									mDebugRenderer.DrawText3D(transform.GetTranslation(), pile.GetLabel(), color, 0.2f);
									first = false;
								}

							#if JPH_DEBUG_RENDERER
								// Draw the shape
								body.GetShape().Draw(mDebugRenderer, transform, Vec3.sOne(), color, false, sDrawWireframe);
							#endif // JPH_DEBUG_RENDERER
							}
						}
					}
				}

				pile_idx++;
			}
	}

	// Optional settings menu
	public override bool HasSettingsMenu()
	{
		return true;
	}

	public override void CreateSettingsMenu(ref DebugUI inUI, UIElement inSubMenu)
	{
		// Draw in wireframe?
		inUI.CreateCheckBox(inSubMenu, "Draw distant scenes in wireframe", sDrawWireframe, (UICheckBox.EState inState) => { sDrawWireframe = inState == UICheckBox.EState.STATE_CHECKED; });

		// Enable / disable drawing of a particular distance
		int pile_idx = 0;
		foreach (Pile pile in mPiles)
			if (!pile.mOrigin.IsNearZero())
			{
				uint32 mask = (uint32)(1 << pile_idx);
				inUI.CreateCheckBox(inSubMenu, "Draw pile at " + pile.GetLabel(), (sDrawPileMask & mask) != 0, (UICheckBox.EState inState) => { if (inState == UICheckBox.EState.STATE_CHECKED) sDrawPileMask |= mask; else sDrawPileMask &= ~mask; });
				pile_idx++;
			}

		// Goto pile at a particular distance
		foreach (Pile pile in mPiles)
			inUI.CreateTextButton(inSubMenu, "Goto pile at " + pile.GetLabel(), () => { sPivot = pile.mOrigin; RestartTest(); });
	}

	public override RMat44 GetCameraPivot(float inCameraHeading, float inCameraPitch)
	{
		return RMat44.sTranslation(sPivot);
	}

	public override RVec3 GetDrawOffset()
	{
		return sPivot;
	}

#if !JPH_DOUBLE_PRECISION
	public override string GetStatusString()
	{
		return "Define JPH_DOUBLE_PRECISION for an accurate simulation!";
	}
#endif // JPH_DOUBLE_PRECISION

	// If we want to draw the further scenes in wireframe
	private static bool sDrawWireframe = true;

	// A bitfield that determines which piles to draw
	private static uint32 sDrawPileMask = ~(uint32)0;

	// Pivot for the camera
	private static RVec3 sPivot = RVec3.sZero();

	// Bookkeeping for a pile
	private class Pile
	{
		// Distance label for this test
		public string GetLabel()
		{
			return StringFormat(string.Create(CultureInfo.InvariantCulture, $"{1.0e-3 * (double)mOrigin.Length():F0} km"));
		}

		/// <summary>
		/// Origin for this pile
		/// </summary>
		public RVec3 mOrigin;

		/// <summary>
		/// Ragdolls in the pile
		/// </summary>
		public List<Ragdoll> mRagdolls = new List<Ragdoll>();

		public Pile()
		{
		}

		public Pile(Pile inRHS)
		{
			mOrigin = inRHS.mOrigin;
			mRagdolls = new List<Ragdoll>(inRHS.mRagdolls);
		}
	}

	private List<Pile> mPiles = new List<Pile>();
}
