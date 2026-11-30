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
	public struct Joint
	{
		public Joint() { }

		public Joint(string name, string parentName, int parentJointIndex)
		{
			mName = name;
			mParentName = parentName;
			mParentJointIndex = parentJointIndex;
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
	public List<Joint> GetJoints() => _joints;
	public int GetJointCount() => (int)_joints.Count;
	// const Joint & GetJoint(int inJoint) const { return mJoints[inJoint]; }
	public ref Joint GetJoint(int joint) => ref CollectionsMarshal.AsSpan(_joints)[joint];
	public uint AddJoint(string name, string parentName = "") { _joints.Add(new Joint(name, parentName, -1)); return (uint)_joints.Count - 1; }
	public uint AddJoint(string name, int parentIndex) { _joints.Add(new Joint(name, parentIndex >= 0 ? _joints[parentIndex].mName : "", parentIndex)); return (uint)_joints.Count - 1; }
	/// <summary>
	/// @}
	/// </summary>

	/// <summary>
	/// Find joint by name
	/// </summary>
	public int GetJointIndex(string name)
	{
		for (int i = 0; i < (int)_joints.Count; ++i)
			if (_joints[i].mName == name)
				return i;

		return -1;
	}

	/// <summary>
	/// Fill in parent joint indices based on name
	/// </summary>
	public void CalculateParentJointIndices()
	{
		foreach (ref Joint j in CollectionsMarshal.AsSpan(_joints))
			j.mParentJointIndex = GetJointIndex(j.mParentName);
	}

	/// <summary>
	/// Many of the algorithms that use the Skeleton class require that parent joints are in the mJoints array before their children.
	/// This function returns true if this is the case, false if not.
	/// </summary>
	public bool AreJointsCorrectlyOrdered()
	{
		for (int i = 0; i < (int)_joints.Count; ++i)
			if (_joints[i].mParentJointIndex >= i)
				return false;

		return true;
	}

	/// <summary>
	/// Saves the state of this object in binary form to inStream.
	/// </summary>
	public void SaveBinaryState(StreamOut stream)
	{
		stream.Write((uint32)_joints.Count);
		foreach (Joint j in _joints)
		{
			stream.Write(j.mName);
			stream.Write(j.mParentJointIndex);
			stream.Write(j.mParentName);
		}
	}

	/// <summary>
	/// Restore the state of this object from inStream.
	/// </summary>
	public static Result<Skeleton> sRestoreFromBinaryState(StreamIn stream)
	{
		Skeleton skeleton = new();

		uint32 len = 0;
		stream.Read(ref len);
		skeleton._joints.Resize((int)len);
		foreach (ref Joint j in CollectionsMarshal.AsSpan(skeleton._joints))
		{
			stream.Read(ref j.mName);
			stream.Read(ref j.mParentJointIndex);
			stream.Read(ref j.mParentName);
		}

		Result<Skeleton> result = new();
		if (stream.IsEOF() || stream.IsFailed())
			result.SetError("Failed to read skeleton from stream");
		else
			result.Set(skeleton);
		return result;
	}

	/// <summary>
	/// Joints
	/// </summary>
	[Serialize(0, "mJoints")]
	private readonly List<Joint> _joints = new();
}
