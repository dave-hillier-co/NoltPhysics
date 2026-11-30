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
		public void FromMatrix(Mat44 matrix)
		{
			Rotation = matrix.GetQuaternion();
			Translation = matrix.GetTranslation();
		}

		/// <summary>
		/// Convert to matrix representation
		/// </summary>
		public readonly Mat44 ToMatrix() => Mat44.RotationTranslation(Rotation, Translation);

		/// <summary>
		/// Local space rotation of the joint
		/// </summary>
		[Serialize(0, "mRotation")]
		public Quat Rotation = Quat.Identity();

		/// <summary>
		/// Local space translation of the joint
		/// </summary>
		[Serialize(1, "mTranslation")]
		public Vec3 Translation = Vec3.Zero();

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
		public void FromMatrix(Mat44 matrix)
		{
			Rotation = matrix.GetQuaternion();
			Translation = matrix.GetTranslation();
		}

		/// <summary>
		/// Convert to matrix representation
		/// </summary>
		public readonly Mat44 ToMatrix() => Mat44.RotationTranslation(Rotation, Translation);

		/// <summary>
		/// Local space rotation of the joint
		/// </summary>
		[Serialize(0, "mRotation")]
		public Quat Rotation = Quat.Identity();

		/// <summary>
		/// Local space translation of the joint
		/// </summary>
		[Serialize(1, "mTranslation")]
		public Vec3 Translation = Vec3.Zero();

		// Members of Keyframe

		/// <summary>
		/// Time of keyframe in seconds
		/// </summary>
		[Serialize(2, "mTime")]
		public float Time = 0.0f;

		// Slicing copy to the base, as in the source
		public static implicit operator JointState(in Keyframe value) => new JointState { Rotation = value.Rotation, Translation = value.Translation };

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
		[Serialize(0, "mJointName")]
		public string JointName = "";

		/// <summary>
		/// List of keyframes over time
		/// </summary>
		[Serialize(1, "mKeyframes")]
		public List<Keyframe> Keyframes = new();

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
		if (_animatedJoints.Count != 0 && _animatedJoints[0].Keyframes.Count != 0)
			return _animatedJoints[0].Keyframes[^1].Time;
		else
			return 0.0f;
	}

	/// <summary>
	/// Scale the size of all joints by inScale
	/// </summary>
	public void ScaleJoints(float scale)
	{
		foreach (ref AnimatedJoint j in CollectionsMarshal.AsSpan(_animatedJoints))
			foreach (ref Keyframe k in CollectionsMarshal.AsSpan(j.Keyframes))
				k.Translation *= scale;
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
			int high = (int)aj.Keyframes.Count, low = -1;
			while (high - low > 1)
			{
				int probe = (high + low) / 2;
				if (aj.Keyframes[probe].Time < time)
					low = probe;
				else
					high = probe;
			}

			ref JointState state = ref pose.GetJoint(pose.GetSkeleton().GetJointIndex(aj.JointName));

			if (low == -1)
			{
				// Before first key, return first key
				state = (JointState)aj.Keyframes[0];
			}
			else if (high == (int)aj.Keyframes.Count)
			{
				// Beyond last key, return last key
				state = (JointState)aj.Keyframes[^1];
			}
			else
			{
				// Interpolate
				Keyframe s1 = aj.Keyframes[low];
				Keyframe s2 = aj.Keyframes[low + 1];

				float fraction = (time - s1.Time) / (s2.Time - s1.Time);
				JPH.Assert(fraction >= 0.0f && fraction <= 1.0f);

				state.Translation = (1.0f - fraction) * s1.Translation + fraction * s2.Translation;
				JPH.Assert(s1.Rotation.IsNormalized());
				JPH.Assert(s2.Rotation.IsNormalized());
				state.Rotation = s1.Rotation.SLERP(s2.Rotation, fraction);
				JPH.Assert(state.Rotation.IsNormalized());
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
		stream.Write((uint)_animatedJoints.Count);
		foreach (AnimatedJoint j in _animatedJoints)
		{
			// Write Joint name and number of keyframes
			stream.Write(j.JointName);
			stream.Write((uint)j.Keyframes.Count);
			foreach (Keyframe k in j.Keyframes)
			{
				stream.Write(k.Time);
				stream.Write(k.Rotation);
				stream.Write(k.Translation);
			}
		}

		// Save additional parameters
		stream.Write(_isLooping);
	}

	// using AnimationResult = Result<Ref<SkeletalAnimation>>;

	/// <summary>
	/// Restore a saved ragdoll from inStream
	/// </summary>
	public static Result<SkeletalAnimation> RestoreFromBinaryState(StreamIn stream)
	{
		Result<SkeletalAnimation> result = new();

		SkeletalAnimation animation = new();

		// Restore animated joints
		uint len = 0;
		stream.Read(ref len);
		animation._animatedJoints.Resize((int)len);
		foreach (ref AnimatedJoint j in CollectionsMarshal.AsSpan(animation._animatedJoints))
		{
			// Read joint name
			stream.Read(ref j.JointName);

			// Read keyframes
			len = 0;
			stream.Read(ref len);
			j.Keyframes.Resize((int)len);
			foreach (ref Keyframe k in CollectionsMarshal.AsSpan(j.Keyframes))
			{
				stream.Read(ref k.Time);
				stream.Read(ref k.Rotation);
				stream.Read(ref k.Translation);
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
