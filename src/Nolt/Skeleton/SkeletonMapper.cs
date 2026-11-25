// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2022 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Class that is able to map a low detail (ragdoll) skeleton to a high detail (animation) skeleton and vice versa
/// </summary>
public class SkeletonMapper
{
	/// <summary>
	/// A joint that maps 1-on-1 to a joint in the other skeleton
	/// </summary>
	public struct Mapping
	{
		public Mapping(int inJointIdx1, int inJointIdx2, Mat44Arg inJoint1To2)
		{
			mJointIdx1 = inJointIdx1;
			mJointIdx2 = inJointIdx2;
			mJoint1To2 = inJoint1To2;
			mJoint2To1 = inJoint1To2.Inversed();
			// Ensure bottom right element is 1 (numerical imprecision in the inverse can make this not so)
			mJoint2To1[3, 3] = 1.0f;
		}

		/// <summary>
		/// Index of joint from skeleton 1
		/// </summary>
		public int mJointIdx1;

		/// <summary>
		/// Corresponding index of joint from skeleton 2
		/// </summary>
		public int mJointIdx2;

		/// <summary>
		/// Transforms this joint from skeleton 1 to 2
		/// </summary>
		public Mat44 mJoint1To2;

		/// <summary>
		/// Inverse of the transform above
		/// </summary>
		public Mat44 mJoint2To1;
	}

	/// <summary>
	/// A joint chain that starts with a 1-on-1 mapped joint and ends with a 1-on-1 mapped joint with intermediate joints that cannot be mapped
	/// </summary>
	public class Chain
	{
		public Chain(List<int> inJointIndices1, List<int> inJointIndices2)
		{
			mJointIndices1 = inJointIndices1;
			mJointIndices2 = inJointIndices2;
		}

		public Chain(Chain inRHS)
		{
			mJointIndices1 = new List<int>(inRHS.mJointIndices1);
			mJointIndices2 = new List<int>(inRHS.mJointIndices2);
		}

		/// <summary>
		/// Joint chain from skeleton 1
		/// </summary>
		public List<int> mJointIndices1 = new List<int>();

		/// <summary>
		/// Corresponding joint chain from skeleton 2
		/// </summary>
		public List<int> mJointIndices2 = new List<int>();
	}

	/// <summary>
	/// Joints that could not be mapped from skeleton 1 to 2
	/// </summary>
	public struct Unmapped
	{
		public Unmapped(int inJointIdx, int inParentJointIdx)
		{
			mJointIdx = inJointIdx;
			mParentJointIdx = inParentJointIdx;
		}

		/// <summary>
		/// Joint index of unmappable joint
		/// </summary>
		public int mJointIdx;

		/// <summary>
		/// Parent joint index of unmappable joint
		/// </summary>
		public int mParentJointIdx;
	}

	/// <summary>
	/// Joints that should have their translation locked (fixed)
	/// </summary>
	public struct Locked
	{
		/// <summary>
		/// Joint index of joint with locked translation (in skeleton 2)
		/// </summary>
		public int mJointIdx;

		/// <summary>
		/// Parent joint index of joint with locked translation (in skeleton 2)
		/// </summary>
		public int mParentJointIdx;

		/// <summary>
		/// Translation of neutral pose
		/// </summary>
		public Vec3 mTranslation;
	}

	// using CanMapJoint = function<bool (const Skeleton *, int, const Skeleton *, int)>;

	/// <summary>
	/// Default function that checks if the names of the joints are equal
	/// </summary>
	public static bool sDefaultCanMapJoint(Skeleton inSkeleton1, int inIndex1, Skeleton inSkeleton2, int inIndex2)
	{
		return inSkeleton1.GetJoint(inIndex1).mName == inSkeleton2.GetJoint(inIndex2).mName;
	}

	/// <summary>
	/// Initialize the skeleton mapper. Skeleton 1 should be the (low detail) ragdoll skeleton and skeleton 2 the (high detail) animation skeleton.
	/// We assume that each joint in skeleton 1 can be mapped to a joint in skeleton 2 (if not mapping from animation skeleton to ragdoll skeleton will be undefined).
	/// Skeleton 2 should have the same hierarchy as skeleton 1 but can contain extra joints between those in skeleton 1 and it can have extra joints at the root and leaves of the skeleton.
	/// @param inSkeleton1 Source skeleton to map from.
	/// @param inNeutralPose1 Neutral pose of the source skeleton (model space)
	/// @param inSkeleton2 Target skeleton to map to.
	/// @param inNeutralPose2 Neutral pose of the target skeleton (model space), inNeutralPose1 and inNeutralPose2 must match as closely as possible, preferably the position of the mappable joints should be identical.
	/// @param inCanMapJoint Function that checks if joints in skeleton 1 and skeleton 2 are equal.
	/// </summary>
	public void Initialize(Skeleton inSkeleton1, ReadOnlySpan<Mat44> inNeutralPose1, Skeleton inSkeleton2, ReadOnlySpan<Mat44> inNeutralPose2, Func<Skeleton, int, Skeleton, int, bool> inCanMapJoint)
	{
		JPH.Assert(mMappings.Count == 0 && mChains.Count == 0 && mUnmapped.Count == 0); // Should not be initialized yet

		// Count joints
		int n1 = inSkeleton1.GetJointCount();
		int n2 = inSkeleton2.GetJointCount();
		JPH.Assert(n1 <= n2, "Skeleton 1 should be the low detail skeleton!");

		// Keep track of mapped joints (initialize to false)
		List<bool> mapped1 = new List<bool>();
		mapped1.Resize(n1, false);
		List<bool> mapped2 = new List<bool>();
		mapped2.Resize(n2, false);

		// Find joints that can be mapped directly
		for (int j1 = 0; j1 < n1; ++j1)
			for (int j2 = 0; j2 < n2; ++j2)
				if (inCanMapJoint(inSkeleton1, j1, inSkeleton2, j2))
				{
					// Calculate the transform that takes this joint from skeleton 1 to 2
					Mat44 joint_1_to_2 = inNeutralPose1[j1].Inversed() * inNeutralPose2[j2];

					// Ensure bottom right element is 1 (numerical imprecision in the inverse can make this not so)
					joint_1_to_2[3, 3] = 1.0f;

					mMappings.Add(new Mapping(j1, j2, joint_1_to_2));
					mapped1[j1] = true;
					mapped2[j2] = true;
					break;
				}

		List<int> cur_chain = new List<int>(); // Taken out of the loop to minimize amount of allocations

		// Find joint chains
		for (int m1 = 0; m1 < (int)mMappings.Count; ++m1)
		{
			List<int> chain2 = new List<int>();
			int chain2_m = -1;

			for (int m2 = m1 + 1; m2 < (int)mMappings.Count; ++m2)
			{
				// Find the chain from back from m2 to m1
				int start = mMappings[m1].mJointIdx2;
				int end = mMappings[m2].mJointIdx2;
				int cur = end;
				cur_chain.Clear(); // Should preserve memory
				do
				{
					cur_chain.Add(cur);
					cur = inSkeleton2.GetJoint(cur).mParentJointIndex;
				}
				while (cur >= 0 && cur != start && !mapped2[cur]);
				cur_chain.Add(start);

				if (cur == start // This should be the correct chain
					&& cur_chain.Count > 2 // It should have joints between the mapped joints
					&& cur_chain.Count > chain2.Count) // And it should be the longest so far
				{
					(chain2, cur_chain) = (cur_chain, chain2);
					chain2_m = m2;
				}
			}

			if (chain2.Count != 0)
			{
				// Get the chain for 1
				List<int> chain1 = new List<int>();
				int start = mMappings[m1].mJointIdx1;
				int cur = mMappings[chain2_m].mJointIdx1;
				do
				{
					chain1.Add(cur);
					cur = inSkeleton1.GetJoint(cur).mParentJointIndex;
				}
				while (cur >= 0 && cur != start && !mapped1[cur]);
				chain1.Add(start);

				// If the chain exists in 1 too
				if (cur == start)
				{
					// Reverse the chains
					chain1.Reverse();
					chain2.Reverse();

					// Mark elements mapped
					foreach (int j1 in chain1)
						mapped1[j1] = true;
					foreach (int j2 in chain2)
						mapped2[j2] = true;

					// Insert the chain
					mChains.Add(new Chain(chain1, chain2));
				}
			}
		}

		// Collect unmapped joints from 2
		for (int j2 = 0; j2 < n2; ++j2)
			if (!mapped2[j2])
				mUnmapped.Add(new Unmapped(j2, inSkeleton2.GetJoint(j2).mParentJointIndex));
	}

	/// <summary>
	/// Initialize with the default joint comparison, which is the default argument of the source
	/// </summary>
	public void Initialize(Skeleton inSkeleton1, ReadOnlySpan<Mat44> inNeutralPose1, Skeleton inSkeleton2, ReadOnlySpan<Mat44> inNeutralPose2)
	{
		Initialize(inSkeleton1, inNeutralPose1, inSkeleton2, inNeutralPose2, sDefaultCanMapJoint);
	}

	/// <summary>
	/// After Initialize(), this can be called to lock the translation of all joints in skeleton 2 below the first mapped joint to those of the neutral pose.
	/// Because constraints are never 100% rigid, there's always a little bit of stretch in the ragdoll when the ragdoll is under stress.
	/// Locking the translations of the pose will remove the visual stretch from the ragdoll but will introduce a difference between the
	/// physical simulation and the visual representation.
	/// </summary>
	public void LockTranslations(Skeleton inSkeleton2, ReadOnlySpan<bool> inLockedTranslations, ReadOnlySpan<Mat44> inNeutralPose2)
	{
		JPH.Assert(inSkeleton2.AreJointsCorrectlyOrdered());

		int n = inSkeleton2.GetJointCount();

		// Copy locked joints to array but don't actually include the first joint (this is physics driven)
		for (int i = 0; i < n; ++i)
			if (inLockedTranslations[i])
			{
				Locked l = new Locked();
				l.mJointIdx = i;
				l.mParentJointIdx = inSkeleton2.GetJoint(i).mParentJointIndex;
				if (l.mParentJointIdx >= 0)
					l.mTranslation = inNeutralPose2[l.mParentJointIdx].Inversed() * inNeutralPose2[i].GetTranslation();
				else
					l.mTranslation = inNeutralPose2[i].GetTranslation();
				mLockedTranslations.Add(l);
			}
	}

	/// <summary>
	/// After Initialize(), this can be called to lock the translation of all joints in skeleton 2 below the first mapped joint to those of the neutral pose.
	/// Because constraints are never 100% rigid, there's always a little bit of stretch in the ragdoll when the ragdoll is under stress.
	/// Locking the translations of the pose will remove the visual stretch from the ragdoll but will introduce a difference between the
	/// physical simulation and the visual representation.
	/// @param inSkeleton2 Target skeleton to map to.
	/// @param inNeutralPose2 Neutral pose to take reference translations from
	/// </summary>
	public void LockAllTranslations(Skeleton inSkeleton2, ReadOnlySpan<Mat44> inNeutralPose2)
	{
		JPH.Assert(mMappings.Count != 0, "Call Initialize first!");
		JPH.Assert(inSkeleton2.AreJointsCorrectlyOrdered());

		// The first mapping is the top most one (remember that joints should be ordered so that parents go before children).
		// Because we created the mappings from the lowest joint first, this should contain the first mappable joint.
		int root_idx = mMappings[0].mJointIdx2;

		// Create temp array to hold locked joints
		int n = inSkeleton2.GetJointCount();
		Span<bool> locked_translations = stackalloc bool[n];
		locked_translations.Clear();

		// Mark root as locked
		locked_translations[root_idx] = true;

		// Loop over all joints and propagate the locked flag to all children
		for (int i = root_idx + 1; i < n; ++i)
		{
			int parent_idx = inSkeleton2.GetJoint(i).mParentJointIndex;
			if (parent_idx >= 0)
				locked_translations[i] = locked_translations[parent_idx];
		}

		// Unmark root because we don't actually want to include this (this determines the position of the entire ragdoll)
		locked_translations[root_idx] = false;

		// Call the generic function
		LockTranslations(inSkeleton2, locked_translations, inNeutralPose2);
	}

	/// <summary>
	/// Map a pose. Joints that were directly mappable will be copied in model space from pose 1 to pose 2. Any joints that are only present in skeleton 2
	/// will get their model space transform calculated through the local space transforms of pose 2. Joints that are part of a joint chain between two
	/// mapped joints will be reoriented towards the next joint in skeleton 1. This means that it is possible for unmapped joints to have some animation,
	/// but very extreme animation poses will show artifacts.
	/// @param inPose1ModelSpace Pose on skeleton 1 in model space
	/// @param inPose2LocalSpace Pose on skeleton 2 in local space (used for the joints that cannot be mapped)
	/// @param outPose2ModelSpace Model space pose on skeleton 2 (the output of the mapping)
	/// </summary>
	public void Map(ReadOnlySpan<Mat44> inPose1ModelSpace, ReadOnlySpan<Mat44> inPose2LocalSpace, Span<Mat44> outPose2ModelSpace)
	{
		// Apply direct mappings
		foreach (Mapping m in mMappings)
			outPose2ModelSpace[m.mJointIdx2] = inPose1ModelSpace[m.mJointIdx1] * m.mJoint1To2;

		// Apply chain mappings
		foreach (Chain c in mChains)
		{
			// Calculate end of chain given local space transforms of the joints of the chain
			ref Mat44 chain_start = ref outPose2ModelSpace[c.mJointIndices2[0]];
			Mat44 chain_end = chain_start;
			for (int j = 1; j < (int)c.mJointIndices2.Count; ++j)
				chain_end = chain_end * inPose2LocalSpace[c.mJointIndices2[j]];

			// Calculate the direction in world space for skeleton 1 and skeleton 2 and the rotation between them
			Vec3 actual = chain_end.GetTranslation() - chain_start.GetTranslation();
			Vec3 desired = inPose1ModelSpace[c.mJointIndices1[^1]].GetTranslation() - inPose1ModelSpace[c.mJointIndices1[0]].GetTranslation();
			Quat rotation = Quat.sFromTo(actual, desired);

			// Rotate the start of the chain
			chain_start.SetRotation(Mat44.sRotation(rotation) * chain_start.GetRotation());

			// Update all joints but the first and the last joint using their local space transforms
			for (int j = 1; j < (int)c.mJointIndices2.Count - 1; ++j)
			{
				int parent = c.mJointIndices2[j - 1];
				int child = c.mJointIndices2[j];
				outPose2ModelSpace[child] = outPose2ModelSpace[parent] * inPose2LocalSpace[child];
			}
		}

		// All unmapped joints take the local pose and convert it to model space
		foreach (Unmapped u in mUnmapped)
			if (u.mParentJointIdx >= 0)
			{
				JPH.Assert(u.mParentJointIdx < u.mJointIdx, "Joints must be ordered: parents first");
				outPose2ModelSpace[u.mJointIdx] = outPose2ModelSpace[u.mParentJointIdx] * inPose2LocalSpace[u.mJointIdx];
			}
			else
				outPose2ModelSpace[u.mJointIdx] = inPose2LocalSpace[u.mJointIdx];

		// Update all locked joint translations
		foreach (Locked l in mLockedTranslations)
			outPose2ModelSpace[l.mJointIdx].SetTranslation(outPose2ModelSpace[l.mParentJointIdx] * l.mTranslation);
	}

	/// <summary>
	/// Reverse map a pose, this will only use the mappings and not the chains (it assumes that all joints in skeleton 1 are mapped)
	/// @param inPose2ModelSpace Model space pose on skeleton 2
	/// @param outPose1ModelSpace When the function returns this will contain the model space pose for skeleton 1
	/// </summary>
	public void MapReverse(ReadOnlySpan<Mat44> inPose2ModelSpace, Span<Mat44> outPose1ModelSpace)
	{
		// Normally each joint in skeleton 1 should be present in the mapping, so we only need to apply the direct mappings
		foreach (Mapping m in mMappings)
			outPose1ModelSpace[m.mJointIdx1] = inPose2ModelSpace[m.mJointIdx2] * m.mJoint2To1;
	}

	/// <summary>
	/// Search through the directly mapped joints (mMappings) and find inJoint1Idx, returns the corresponding Joint2Idx or -1 if not found.
	/// </summary>
	public int GetMappedJointIdx(int inJoint1Idx)
	{
		foreach (Mapping m in mMappings)
			if (m.mJointIdx1 == inJoint1Idx)
				return m.mJointIdx2;

		return -1;
	}

	/// <summary>
	/// Search through the locked translations (mLockedTranslations) and find if joint inJoint2Idx is locked.
	/// </summary>
	public bool IsJointTranslationLocked(int inJoint2Idx)
	{
		foreach (Locked l in mLockedTranslations)
			if (l.mJointIdx == inJoint2Idx)
				return true;

		return false;
	}

	// using MappingVector = Array<Mapping>;
	// using ChainVector = Array<Chain>;
	// using UnmappedVector = Array<Unmapped>;
	// using LockedVector = Array<Locked>;

	/// <summary>
	/// @name Access to the mapped joints
	/// @{
	/// </summary>
	public List<Mapping> GetMappings() { return mMappings; }
	// const MappingVector &GetMappings() const { return mMappings; } // Same as above in C#
	public List<Chain> GetChains() { return mChains; }
	// const ChainVector &GetChains() const { return mChains; } // Same as above in C#
	public List<Unmapped> GetUnmapped() { return mUnmapped; }
	// const UnmappedVector &GetUnmapped() const { return mUnmapped; } // Same as above in C#
	public List<Locked> GetLockedTranslations() { return mLockedTranslations; }
	// const LockedVector &GetLockedTranslations() const { return mLockedTranslations; } // Same as above in C#
	/// <summary>
	/// @}
	/// </summary>

	public SkeletonMapper(SkeletonMapper inRHS)
	{
		mMappings = new List<Mapping>(inRHS.mMappings);
		mChains = new List<Chain>(inRHS.mChains.Count);
		foreach (Chain c in inRHS.mChains)
			mChains.Add(new Chain(c));
		mUnmapped = new List<Unmapped>(inRHS.mUnmapped);
		mLockedTranslations = new List<Locked>(inRHS.mLockedTranslations);
	}

	/// <summary>
	/// Joint mappings
	/// </summary>
	private List<Mapping> mMappings = new List<Mapping>();

	private List<Chain> mChains = new List<Chain>();

	/// <summary>
	/// Joint indices that could not be mapped from 1 to 2 (these are indices in 2)
	/// </summary>
	private List<Unmapped> mUnmapped = new List<Unmapped>();

	private List<Locked> mLockedTranslations = new List<Locked>();
}
