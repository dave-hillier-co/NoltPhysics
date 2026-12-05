// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class SoftBodySkinnedConstraintTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Shows how to attach a soft body to a skinned mesh and control the animation.";
	}

	// See: Test
	public override void Initialize()
	{
		CreateFloor();

		// Where we'll place the body
		RVec3 body_translation = new RVec3(0.0f, cBodyPosY, 0);

		// Make first and last row kinematic
		var inv_mass = (uint _, uint inZ) => { return inZ == 0 || inZ == cNumVerticesZ - 1 ? 0.0f : 1.0f; };
		SoftBodySharedSettings settings = SoftBodyCreator.CreateCloth(cNumVerticesX, cNumVerticesZ, cVertexSpacing, inv_mass, (uint _, uint __) => Vec3.Zero(), SoftBodySharedSettings.BendType.None, new SoftBodySharedSettings.VertexAttributes(1.0e-5f, 1.0e-5f, 1.0e-5f));

		// Make edges soft
		foreach (ref SoftBodySharedSettings.Edge e in CollectionsMarshal.AsSpan(settings.EdgeConstraints))
			e.Compliance = 1.0e-3f;

		// Create inverse bind matrices by moving the bind pose to the center of mass space for the body
		List<Mat44> bind_pose = GetWorldSpacePose(0.0f);
		Mat44 offset = Mat44.Translation(-body_translation);
		foreach (ref Mat44 m in CollectionsMarshal.AsSpan(bind_pose))
			m = offset * m;
		for (int i = 0; i < cNumJoints; ++i)
			settings.InvBindMatrices.Add(new SoftBodySharedSettings.InvBind((uint)i, bind_pose[i].Inversed()));

		// Create skinned vertices
		var get_vertex = (uint inX, uint inZ) => { return inX + inZ * cNumVerticesX; };
		for (int z = 0; z < cNumVerticesZ; ++z)
			for (int x = 0; x < cNumVerticesX; ++x)
			{
				uint vertex_idx = get_vertex((uint)x, (uint)z);
				SoftBodySharedSettings.Skinned skinned = new SoftBodySharedSettings.Skinned(vertex_idx, settings.Vertices[(int)vertex_idx].InvMass > 0.0f ? 2.0f : 0.0f, 0.1f, 40.0f);

				// Find closest joints
				int closest_joint = -1, prev_closest_joint = -1;
				float closest_joint_dist = FLT_MAX, prev_closest_joint_dist = FLT_MAX;
				for (int i = 0; i < cNumJoints; ++i)
				{
					float dist = MathF.Abs(settings.Vertices[(int)vertex_idx].Position.z - bind_pose[i].GetTranslation().GetZ());
					if (dist < closest_joint_dist)
					{
						prev_closest_joint = closest_joint;
						prev_closest_joint_dist = closest_joint_dist;
						closest_joint = i;
						closest_joint_dist = dist;
					}
					else if (dist < prev_closest_joint_dist)
					{
						prev_closest_joint = i;
						prev_closest_joint_dist = dist;
					}
				}
				if (closest_joint_dist == 0.0f)
				{
					// Hard skin to closest joint
					skinned.Weights[0] = new SoftBodySharedSettings.SkinWeight((uint)closest_joint, 1.0f);
				}
				else
				{
					// Skin to two closest joints
					skinned.Weights[0] = new SoftBodySharedSettings.SkinWeight((uint)closest_joint, 1.0f / closest_joint_dist);
					skinned.Weights[1] = new SoftBodySharedSettings.SkinWeight((uint)prev_closest_joint, 1.0f / prev_closest_joint_dist);
					skinned.NormalizeWeights();
				}

				settings.SkinnedConstraints.Add(skinned);
			}

		// Calculate the information needed for skinned constraints
		settings.CalculateSkinnedConstraintNormals();

		// Optimize the settings (note that this is the second time we call this, the first time was in SoftBodyCreator::CreateCloth,
		// this is a bit wasteful but we must do it because we added more constraints)
		settings.Optimize();

		// Create the body
		SoftBodyCreationSettings cloth = new SoftBodyCreationSettings(settings, body_translation, Quat.Identity(), Layers.MOVING);
		mBody = mBodyInterface.CreateSoftBody(cloth);
		mBodyInterface.AddBody(mBody.ID, Activation.Activate);

		// Initially hard skin all vertices to the pose
		SkinVertices(true);
	}

	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		// Draw the pose pre step
		List<Mat44> pose = GetWorldSpacePose(mTime);
		for (int i = 1; i < cNumJoints; ++i)
		{
			mDebugRenderer.DrawArrow(pose[i - 1].GetTranslation(), pose[i].GetTranslation(), Color.Green, 0.1f);
			mDebugRenderer.DrawCoordinateSystem(pose[i], 0.5f);
		}

		// Update time
		mTime += sTimeScale * inParams.mDeltaTime;

		// Calculate skinned vertices but do not hard skin them
		SkinVertices(false);
	}

	public override void GetInitialCamera(ref CameraState ioState)
	{
		ioState.mPos = new RVec3(15, 30, 15);
	}

	public override void SaveState(StateRecorder inStream)
	{
		inStream.Write(mTime);
	}

	public override void RestoreState(StateRecorder inStream)
	{
		inStream.Read(ref mTime);
	}

	public override bool HasSettingsMenu()
	{
		return true;
	}

	public override void CreateSettingsMenu(DebugUI inUI, UIElement inSubMenu)
	{
		inUI.CreateSlider(inSubMenu, "Time Scale", sTimeScale, 0.0f, 10.0f, 0.1f, (float inValue) => { sTimeScale = inValue; });
		inUI.CreateCheckBox(inSubMenu, "Update Skinning", sUpdateSkinning, (UICheckBox.EState inState) => { sUpdateSkinning = inState == UICheckBox.STATE_CHECKED; });
		inUI.CreateCheckBox(inSubMenu, "Enable Skin Constraints", sEnableSkinConstraints, (UICheckBox.EState inState) => { sEnableSkinConstraints = inState == UICheckBox.STATE_CHECKED; });
		inUI.CreateSlider(inSubMenu, "Max Distance Multiplier", sMaxDistanceMultiplier, 0.0f, 10.0f, 0.1f, (float inValue) => { sMaxDistanceMultiplier = inValue; });
	}

	// Size and spacing of the cloth
	private const int cNumVerticesX = 10;
	private const int cNumVerticesZ = 50;
	private const float cVertexSpacing = 0.5f;

	// Number of joints that drive the cloth
	private const int cNumJoints = 11;

	// Position of the body
	private const float cBodyPosY = 20.0f;

	// Get a procedurally generated pose
	private List<Mat44> GetWorldSpacePose(float inTime)
	{
		List<Mat44> pose = new List<Mat44>();
		pose.Resize(cNumJoints);

		// Create local space pose
		pose[0] = Mat44.Translation(new Vec3(0.0f, cBodyPosY, -0.5f * (cNumVerticesZ - 1) * cVertexSpacing));
		for (int i = 1; i < cNumJoints; ++i)
		{
			float amplitude = 0.25f * (2.0f < inTime ? 2.0f : inTime); // Fade effect in over time
			Mat44 rotation = Mat44.RotationX(amplitude * Sin(0.25f * JPH_PI * i + 2.0f * inTime));
			Mat44 translation = Mat44.Translation(new Vec3(0, 0, (cNumVerticesZ - 1) * cVertexSpacing / (cNumJoints - 1)));
			pose[i] = rotation * translation;
		}

		// Convert to world space
		for (int i = 1; i < cNumJoints; ++i)
			pose[i] = pose[i - 1] * pose[i];

		return pose;
	}

	// Skin the vertices of the soft body to the pose
	private void SkinVertices(bool inHardSkinAll)
	{
		RMat44 com = mBody.GetCenterOfMassTransform();

		// Make pose relative to the center of mass of the body
		List<Mat44> pose = GetWorldSpacePose(mTime);
		Mat44 offset = com.InversedRotationTranslation().ToMat44();
		foreach (ref Mat44 m in CollectionsMarshal.AsSpan(pose))
			m = offset * m;

		SoftBodyMotionProperties mp = (SoftBodyMotionProperties)mBody.GetMotionProperties();
		mp.EnableSkinConstraints = sEnableSkinConstraints;
		mp.SkinnedMaxDistanceMultiplier = sMaxDistanceMultiplier;
		if (sUpdateSkinning || inHardSkinAll)
			mp.SkinVertices(com, CollectionsMarshal.AsSpan(pose), inHardSkinAll, mTempAllocator);
	}

	// The soft body
	private Body mBody;

	// Current time
	private float mTime = 0.0f;

	// Settings
	private static float sTimeScale = 1.0f;
	private static bool sUpdateSkinning = true;
	private static bool sEnableSkinConstraints = true;
	private static float sMaxDistanceMultiplier = 1.0f;
}
