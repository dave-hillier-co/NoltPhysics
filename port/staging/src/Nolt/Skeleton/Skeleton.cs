// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// class StreamIn;
// class StreamOut;

/// <summary>
/// Resource that contains the joint hierarchy for a skeleton
/// </summary>
public class Skeleton
{
	// using SkeletonResult = Result<Ref<Skeleton>>;

	/// <summary>
	/// Declare internal structure for a joint
	/// </summary>
	// PORT-TODO(other): C++ private nested type appears in public signatures (GetJoints, GetJoint); C# requires the accessibility to match
	private struct Joint
	{
		public Joint() { }

		public Joint(string inName, string inParentName, int inParentJointIndex)
		{
			mName = inName;
			mParentName = inParentName;
			mParentJointIndex = inParentJointIndex;
		}

		/// <summary>
		/// Name of the joint
		/// </summary>
		[Serialize(0)]
		public string mName;

		/// <summary>
		/// Name of parent joint
		/// </summary>
		[Serialize(1)]
		public string mParentName;

		/// <summary>
		/// Index of parent joint (in mJoints) or -1 if it has no parent
		/// </summary>
		public int mParentJointIndex = -1;
	}

	// using JointVector = Array<Joint>;

	/// <summary>
	/// @name Access to the joints
	/// @{
	/// </summary>
	// const JointVector & GetJoints() const { return mJoints; }
	public List<Joint> GetJoints() { return mJoints; }
	public int GetJointCount() { return (int)mJoints.Count; }
	// const Joint & GetJoint(int inJoint) const { return mJoints[inJoint]; }
	public ref Joint GetJoint(int inJoint) { return ref CollectionsMarshal.AsSpan(mJoints)[inJoint]; }
	public uint AddJoint(string inName, string inParentName = "") { mJoints.Add(new Joint(inName, inParentName, -1)); return (uint)mJoints.Count - 1; }
	public uint AddJoint(string inName, int inParentIndex) { mJoints.Add(new Joint(inName, inParentIndex >= 0 ? mJoints[inParentIndex].mName : "", inParentIndex)); return (uint)mJoints.Count - 1; }
	/// <summary>
	/// @}
	/// </summary>

	/// <summary>
	/// Find joint by name
	/// </summary>
	public int GetJointIndex(string inName)
	{
		for (int i = 0; i < (int)mJoints.Count; ++i)
			if (mJoints[i].mName == inName)
				return i;

		return -1;
	}

	/// <summary>
	/// Fill in parent joint indices based on name
	/// </summary>
	public void CalculateParentJointIndices()
	{
		foreach (ref Joint j in CollectionsMarshal.AsSpan(mJoints))
			j.mParentJointIndex = GetJointIndex(j.mParentName);
	}

	/// <summary>
	/// Many of the algorithms that use the Skeleton class require that parent joints are in the mJoints array before their children.
	/// This function returns true if this is the case, false if not.
	/// </summary>
	public bool AreJointsCorrectlyOrdered()
	{
		for (int i = 0; i < (int)mJoints.Count; ++i)
			if (mJoints[i].mParentJointIndex >= i)
				return false;

		return true;
	}

	/// <summary>
	/// Saves the state of this object in binary form to inStream.
	/// </summary>
	public void SaveBinaryState(StreamOut inStream)
	{
		inStream.Write((uint32)mJoints.Count);
		foreach (Joint j in mJoints)
		{
			inStream.Write(j.mName);
			inStream.Write(j.mParentJointIndex);
			inStream.Write(j.mParentName);
		}
	}

	/// <summary>
	/// Restore the state of this object from inStream.
	/// </summary>
	public static Result<Skeleton> sRestoreFromBinaryState(StreamIn inStream)
	{
		Skeleton skeleton = new Skeleton();

		uint32 len = 0;
		inStream.Read(len);
		skeleton.mJoints.Resize((int)len);
		foreach (ref Joint j in CollectionsMarshal.AsSpan(skeleton.mJoints))
		{
			inStream.Read(j.mName);
			inStream.Read(j.mParentJointIndex);
			inStream.Read(j.mParentName);
		}

		Result<Skeleton> result = new Result<Skeleton>();
		if (inStream.IsEOF() || inStream.IsFailed())
			result.SetError("Failed to read skeleton from stream");
		else
			result.Set(skeleton);
		return result;
	}

	/// <summary>
	/// Joints
	/// </summary>
	[Serialize(0)]
	private List<Joint> mJoints = new List<Joint>();
}
