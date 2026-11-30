// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Resource for a skinned animation
/// </summary>
public class SkeletalAnimation
{
	/// <summary>
	/// Contains the current state of a joint, a local space transformation relative to its parent joint
	/// </summary>
	public struct JointState
	{
		/// <summary>
		/// Convert from a local space matrix
		/// </summary>
		public void FromMatrix(Mat44Arg matrix)
		{
			mRotation = matrix.GetQuaternion();
			mTranslation = matrix.GetTranslation();
		}

		/// <summary>
		/// Convert to matrix representation
		/// </summary>
		public readonly Mat44 ToMatrix() => Mat44.sRotationTranslation(mRotation, mTranslation);

		/// <summary>
		/// Local space rotation of the joint
		/// </summary>
		[Serialize(0)]
		public Quat mRotation = Quat.sIdentity();

		/// <summary>
		/// Local space translation of the joint
		/// </summary>
		[Serialize(1)]
		public Vec3 mTranslation = Vec3.sZero();

		public JointState()
		{
		}
	}

	/// <summary>
	/// Contains the state of a single joint at a particular time
	/// </summary>
	public struct Keyframe
	{
		// Members of JointState

		/// <summary>
		/// Convert from a local space matrix
		/// </summary>
		public void FromMatrix(Mat44Arg matrix)
		{
			mRotation = matrix.GetQuaternion();
			mTranslation = matrix.GetTranslation();
		}

		/// <summary>
		/// Convert to matrix representation
		/// </summary>
		public readonly Mat44 ToMatrix() => Mat44.sRotationTranslation(mRotation, mTranslation);

		/// <summary>
		/// Local space rotation of the joint
		/// </summary>
		[Serialize(0)]
		public Quat mRotation = Quat.sIdentity();

		/// <summary>
		/// Local space translation of the joint
		/// </summary>
		[Serialize(1)]
		public Vec3 mTranslation = Vec3.sZero();

		// Members of Keyframe

		/// <summary>
		/// Time of keyframe in seconds
		/// </summary>
		[Serialize(2)]
		public float mTime = 0.0f;

		// Slicing copy to the base, as in the source
		public static implicit operator JointState(in Keyframe value) => new JointState { mRotation = value.mRotation, mTranslation = value.mTranslation };

		public Keyframe()
		{
		}
	}

	// using KeyframeVector = Array<Keyframe>;

	/// <summary>
	/// Contains the animation for a single joint
	/// </summary>
	public struct AnimatedJoint
	{
		/// <summary>
		/// Name of the joint
		/// </summary>
		[Serialize(0)]
		public string mJointName = "";

		/// <summary>
		/// List of keyframes over time
		/// </summary>
		[Serialize(1)]
		public List<Keyframe> mKeyframes = new();

		public AnimatedJoint()
		{
		}
	}

	// using AnimatedJointVector = Array<AnimatedJoint>;

	/// <summary>
	/// Get the length (in seconds) of this animation
	/// </summary>
	public float GetDuration()
	{
		if (_animatedJoints.Count != 0 && _animatedJoints[0].mKeyframes.Count != 0)
			return _animatedJoints[0].mKeyframes[^1].mTime;
		else
			return 0.0f;
	}

	/// <summary>
	/// Scale the size of all joints by inScale
	/// </summary>
	public void ScaleJoints(float scale)
	{
		foreach (ref AnimatedJoint j in CollectionsMarshal.AsSpan(_animatedJoints))
			foreach (ref Keyframe k in CollectionsMarshal.AsSpan(j.mKeyframes))
				k.mTranslation *= scale;
	}

	/// <summary>
	/// If the animation is looping or not. If an animation is looping, the animation will continue playing after completion
	/// </summary>
	public void SetIsLooping(bool isLooping) => _isLooping = isLooping;

	public bool IsLooping() => _isLooping;

	/// <summary>
	/// Get the (interpolated) joint transforms at time inTime
	/// </summary>
	public void Sample(float inTime, ref SkeletonPose pose)
	{
		// Correct time when animation is looping
		JPH.Assert(inTime >= 0.0f);
		float duration = GetDuration();
		float time = duration > 0.0f && _isLooping ? inTime % duration : inTime;

		foreach (AnimatedJoint aj in _animatedJoints)
		{
			// Do binary search for keyframe
			int high = (int)aj.mKeyframes.Count, low = -1;
			while (high - low > 1)
			{
				int probe = (high + low) / 2;
				if (aj.mKeyframes[probe].mTime < time)
					low = probe;
				else
					high = probe;
			}

			ref JointState state = ref pose.GetJoint(pose.GetSkeleton().GetJointIndex(aj.mJointName));

			if (low == -1)
			{
				// Before first key, return first key
				state = (JointState)aj.mKeyframes[0];
			}
			else if (high == (int)aj.mKeyframes.Count)
			{
				// Beyond last key, return last key
				state = (JointState)aj.mKeyframes[^1];
			}
			else
			{
				// Interpolate
				Keyframe s1 = aj.mKeyframes[low];
				Keyframe s2 = aj.mKeyframes[low + 1];

				float fraction = (time - s1.mTime) / (s2.mTime - s1.mTime);
				JPH.Assert(fraction >= 0.0f && fraction <= 1.0f);

				state.mTranslation = (1.0f - fraction) * s1.mTranslation + fraction * s2.mTranslation;
				JPH.Assert(s1.mRotation.IsNormalized());
				JPH.Assert(s2.mRotation.IsNormalized());
				state.mRotation = s1.mRotation.SLERP(s2.mRotation, fraction);
				JPH.Assert(state.mRotation.IsNormalized());
			}
		}
	}

	/// <summary>
	/// Get joint samples
	/// </summary>
	// const AnimatedJointVector & GetAnimatedJoints() const { return mAnimatedJoints; }
	public List<AnimatedJoint> GetAnimatedJoints() => _animatedJoints;

	/// <summary>
	/// Saves the state of this animation in binary form to inStream.
	/// </summary>
	public void SaveBinaryState(StreamOut stream)
	{
		stream.Write((uint32)_animatedJoints.Count);
		foreach (AnimatedJoint j in _animatedJoints)
		{
			// Write Joint name and number of keyframes
			stream.Write(j.mJointName);
			stream.Write((uint32)j.mKeyframes.Count);
			foreach (Keyframe k in j.mKeyframes)
			{
				stream.Write(k.mTime);
				stream.Write(k.mRotation);
				stream.Write(k.mTranslation);
			}
		}

		// Save additional parameters
		stream.Write(_isLooping);
	}

	// using AnimationResult = Result<Ref<SkeletalAnimation>>;

	/// <summary>
	/// Restore a saved ragdoll from inStream
	/// </summary>
	public static Result<SkeletalAnimation> sRestoreFromBinaryState(StreamIn stream)
	{
		Result<SkeletalAnimation> result = new();

		SkeletalAnimation animation = new();

		// Restore animated joints
		uint32 len = 0;
		stream.Read(ref len);
		animation._animatedJoints.Resize((int)len);
		foreach (ref AnimatedJoint j in CollectionsMarshal.AsSpan(animation._animatedJoints))
		{
			// Read joint name
			stream.Read(ref j.mJointName);

			// Read keyframes
			len = 0;
			stream.Read(ref len);
			j.mKeyframes.Resize((int)len);
			foreach (ref Keyframe k in CollectionsMarshal.AsSpan(j.mKeyframes))
			{
				stream.Read(ref k.mTime);
				stream.Read(ref k.mRotation);
				stream.Read(ref k.mTranslation);
			}
		}

		// Read additional parameters
		stream.Read(ref animation._isLooping);
		result.Set(animation);
		return result;
	}

	/// <summary>
	/// List of joints and keyframes
	/// </summary>
	[Serialize(0, "mAnimatedJoints")]
	private readonly List<AnimatedJoint> _animatedJoints = new();

	/// <summary>
	/// If this animation loops back to start
	/// </summary>
	[Serialize(1, "mIsLooping")]
	private bool _isLooping = true;
}
