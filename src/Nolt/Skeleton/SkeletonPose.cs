// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// using JointState = SkeletalAnimation::JointState;
// using JointStateVector = Array<JointState>;
// using Mat44Vector = Array<Mat44>;

/// <summary>Instance of a skeleton, contains the pose the current skeleton is in</summary>
public struct SkeletonPose
{
	public SkeletonPose() { }

	// C#: the implicit C++ copy constructor copies the Array members; a C# struct copy would share the Lists, so copies are made through this constructor
	public SkeletonPose(in SkeletonPose inRHS)
	{
		mSkeleton = inRHS.mSkeleton;
		mRootOffset = inRHS.mRootOffset;
		mJoints = new List<SkeletalAnimation.JointState>(inRHS.mJoints);
		mJointMatrices = new List<Mat44>(inRHS.mJointMatrices);
	}

	// @name Skeleton
	// @{
	public void SetSkeleton(Skeleton inSkeleton)
	{
		mSkeleton = inSkeleton;

		mJoints.Resize((int)mSkeleton.GetJointCount(), new SkeletalAnimation.JointState());
		mJointMatrices.Resize(mSkeleton.GetJointCount());
	}

	public readonly Skeleton GetSkeleton() { return mSkeleton; }
	// @}

	/// <summary>Extra offset applied to the root (and therefore also to all of its children)</summary>
	public void SetRootOffset(RVec3Arg inOffset) { mRootOffset = inOffset; }

	public readonly RVec3 GetRootOffset() { return mRootOffset; }

	// @name Properties of the joints
	// @{
	public readonly uint GetJointCount() { return (uint)mJoints.Count; }

	// public readonly List<JointState> GetJoints() { return mJoints; }
	public readonly List<SkeletalAnimation.JointState> GetJoints() { return mJoints; }

	// public readonly JointState GetJoint(int inJoint) { return mJoints[inJoint]; }
	[UnscopedRef]
	public readonly ref SkeletalAnimation.JointState GetJoint(int inJoint) { return ref CollectionsMarshal.AsSpan(mJoints)[inJoint]; }
	// @}

	// @name Joint matrices
	// @{
	// public readonly List<Mat44> GetJointMatrices() { return mJointMatrices; }
	public readonly List<Mat44> GetJointMatrices() { return mJointMatrices; }

	// public readonly Mat44 GetJointMatrix(int inJoint) { return mJointMatrices[inJoint]; }
	[UnscopedRef]
	public readonly ref Mat44 GetJointMatrix(int inJoint) { return ref CollectionsMarshal.AsSpan(mJointMatrices)[inJoint]; }
	// @}

	/// <summary>Convert the joint states to joint matrices</summary>
	public readonly void CalculateJointMatrices()
	{
		for (int i = 0; i < (int)mJoints.Count; ++i)
		{
			mJointMatrices[i] = mJoints[i].ToMatrix();

			int parent = mSkeleton.GetJoint(i).mParentJointIndex;
			if (parent >= 0)
			{
				JPH.Assert(parent < i, "Joints must be ordered: parents first");
				mJointMatrices[i] = mJointMatrices[parent] * mJointMatrices[i];
			}
		}
	}

	/// <summary>Convert joint matrices to joint states</summary>
	public readonly void CalculateJointStates()
	{
		for (int i = 0; i < (int)mJoints.Count; ++i)
		{
			Mat44 local_transform;
			int parent = mSkeleton.GetJoint(i).mParentJointIndex;
			if (parent >= 0)
				local_transform = mJointMatrices[parent].Inversed() * mJointMatrices[i];
			else
				local_transform = mJointMatrices[i];

			ref SkeletalAnimation.JointState joint = ref CollectionsMarshal.AsSpan(mJoints)[i];
			joint.mTranslation = local_transform.GetTranslation();
			joint.mRotation = local_transform.GetQuaternion();
		}
	}

	/// <summary>Outputs the joint matrices in local space (ensure that outMatrices has GetJointCount() elements, assumes that values in GetJoints() is up to date)</summary>
	public readonly void CalculateLocalSpaceJointMatrices(Span<Mat44> outMatrices)
	{
		for (int i = 0; i < (int)mJoints.Count; ++i)
			outMatrices[i] = mJoints[i].ToMatrix();
	}

#if JPH_DEBUG_RENDERER
	/// <summary>Draw settings</summary>
	public struct DrawSettings
	{
		public bool mDrawJoints = true;
		public bool mDrawJointOrientations = true;
		public bool mDrawJointNames = false;

		public DrawSettings() { }
	}

	/// <summary>Draw current pose, with the default offset of RMat44::sIdentity()</summary>
	public readonly void Draw(in DrawSettings inDrawSettings, DebugRenderer inRenderer)
	{
		Draw(inDrawSettings, inRenderer, RMat44.sIdentity());
	}

	/// <summary>Draw current pose</summary>
	public readonly void Draw(in DrawSettings inDrawSettings, DebugRenderer inRenderer, RMat44Arg inOffset)
	{
		RMat44 offset = inOffset * RMat44.sTranslation(mRootOffset);

		List<Skeleton.Joint> joints = mSkeleton.GetJoints();

		for (int b = 0; b < mSkeleton.GetJointCount(); ++b)
		{
			RMat44 joint_transform = offset * mJointMatrices[b];

			if (inDrawSettings.mDrawJoints)
			{
				int parent = joints[b].mParentJointIndex;
				if (parent >= 0)
					inRenderer.DrawLine(offset * mJointMatrices[parent].GetTranslation(), joint_transform.GetTranslation(), Color.sGreen);
			}

			if (inDrawSettings.mDrawJointOrientations)
				inRenderer.DrawCoordinateSystem(joint_transform, 0.05f);

			if (inDrawSettings.mDrawJointNames)
				inRenderer.DrawText3D(joint_transform.GetTranslation(), joints[b].mName, Color.sWhite, 0.05f);
		}
	}
#endif // JPH_DEBUG_RENDERER

	/// <summary>Skeleton definition</summary>
	private Skeleton mSkeleton;

	/// <summary>Extra offset applied to the root (and therefore also to all of its children)</summary>
	private RVec3 mRootOffset = RVec3.sZero();

	/// <summary>Local joint orientations (local to parent Joint)</summary>
	private readonly List<SkeletalAnimation.JointState> mJoints = new();

	/// <summary>Local joint matrices (local to world matrix)</summary>
	private readonly List<Mat44> mJointMatrices = new();
}
