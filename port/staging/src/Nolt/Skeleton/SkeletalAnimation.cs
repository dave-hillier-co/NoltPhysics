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
	private struct JointState
	{
		/// <summary>
		/// Convert from a local space matrix
		/// </summary>
		public void FromMatrix(Mat44Arg inMatrix)
		{
			mRotation = inMatrix.GetQuaternion();
			mTranslation = inMatrix.GetTranslation();
		}

		/// <summary>
		/// Convert to matrix representation
		/// </summary>
		public readonly Mat44 ToMatrix()
		{
			return Mat44.sRotationTranslation(mRotation, mTranslation);
		}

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
	private struct Keyframe
	{
		// Members of JointState

		/// <summary>
		/// Convert from a local space matrix
		/// </summary>
		public void FromMatrix(Mat44Arg inMatrix)
		{
			mRotation = inMatrix.GetQuaternion();
			mTranslation = inMatrix.GetTranslation();
		}

		/// <summary>
		/// Convert to matrix representation
		/// </summary>
		public readonly Mat44 ToMatrix()
		{
			return Mat44.sRotationTranslation(mRotation, mTranslation);
		}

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
		// PORT-TODO(other): Serialize index 0 repeats the JointState index 0 on mRotation; the base order (mRotation, mTranslation, mTime) needs reconciling
		[Serialize(0)]
		public float mTime = 0.0f;

		// Slicing copy to the base, as in the source
		public static implicit operator JointState(in Keyframe inValue)
		{
			return new JointState { mRotation = inValue.mRotation, mTranslation = inValue.mTranslation };
		}

		public Keyframe()
		{
		}
	}

	// using KeyframeVector = Array<Keyframe>;

	/// <summary>
	/// Contains the animation for a single joint
	/// </summary>
	private struct AnimatedJoint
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
		public List<Keyframe> mKeyframes = new List<Keyframe>();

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
		if (mAnimatedJoints.Count != 0 && mAnimatedJoints[0].mKeyframes.Count != 0)
			return mAnimatedJoints[0].mKeyframes[^1].mTime;
		else
			return 0.0f;
	}

	/// <summary>
	/// Scale the size of all joints by inScale
	/// </summary>
	public void ScaleJoints(float inScale)
	{
		foreach (ref AnimatedJoint j in CollectionsMarshal.AsSpan(mAnimatedJoints))
			foreach (ref Keyframe k in CollectionsMarshal.AsSpan(j.mKeyframes))
				k.mTranslation *= inScale;
	}

	/// <summary>
	/// If the animation is looping or not. If an animation is looping, the animation will continue playing after completion
	/// </summary>
	public void SetIsLooping(bool inIsLooping)
	{
		mIsLooping = inIsLooping;
	}

	public bool IsLooping()
	{
		return mIsLooping;
	}

	/// <summary>
	/// Get the (interpolated) joint transforms at time inTime
	/// </summary>
	public void Sample(float inTime, ref SkeletonPose ioPose)
	{
		// Correct time when animation is looping
		JPH.Assert(inTime >= 0.0f);
		float duration = GetDuration();
		float time = duration > 0.0f && mIsLooping ? inTime % duration : inTime;

		foreach (AnimatedJoint aj in mAnimatedJoints)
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

			ref JointState state = ref ioPose.GetJoint(ioPose.GetSkeleton().GetJointIndex(aj.mJointName));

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
	// PORT-TODO(type): AnimatedJoint is private nested, so this public member cannot return it until the access of the nested types is settled
	public List<AnimatedJoint> GetAnimatedJoints()
	{
		return mAnimatedJoints;
	}

	/// <summary>
	/// Saves the state of this animation in binary form to inStream.
	/// </summary>
	public void SaveBinaryState(StreamOut inStream)
	{
		inStream.Write((uint32)mAnimatedJoints.Count);
		foreach (AnimatedJoint j in mAnimatedJoints)
		{
			// Write Joint name and number of keyframes
			inStream.Write(j.mJointName);
			inStream.Write((uint32)j.mKeyframes.Count);
			foreach (Keyframe k in j.mKeyframes)
			{
				inStream.Write(k.mTime);
				inStream.Write(k.mRotation);
				inStream.Write(k.mTranslation);
			}
		}

		// Save additional parameters
		inStream.Write(mIsLooping);
	}

	// using AnimationResult = Result<Ref<SkeletalAnimation>>;

	/// <summary>
	/// Restore a saved ragdoll from inStream
	/// </summary>
	public static Result<SkeletalAnimation> sRestoreFromBinaryState(StreamIn inStream)
	{
		Result<SkeletalAnimation> result = new Result<SkeletalAnimation>();

		SkeletalAnimation animation = new SkeletalAnimation();

		// Restore animated joints
		uint32 len = 0;
		inStream.Read(len);
		animation.mAnimatedJoints.Resize((int)len);
		foreach (ref AnimatedJoint j in CollectionsMarshal.AsSpan(animation.mAnimatedJoints))
		{
			// Read joint name
			inStream.Read(j.mJointName);

			// Read keyframes
			len = 0;
			inStream.Read(len);
			j.mKeyframes.Resize((int)len);
			foreach (ref Keyframe k in CollectionsMarshal.AsSpan(j.mKeyframes))
			{
				inStream.Read(k.mTime);
				inStream.Read(k.mRotation);
				inStream.Read(k.mTranslation);
			}
		}

		// Read additional parameters
		inStream.Read(animation.mIsLooping);
		result.Set(animation);
		return result;
	}

	/// <summary>
	/// List of joints and keyframes
	/// </summary>
	[Serialize(0)]
	private List<AnimatedJoint> mAnimatedJoints = new List<AnimatedJoint>();

	/// <summary>
	/// If this animation loops back to start
	/// </summary>
	[Serialize(1)]
	private bool mIsLooping = true;
}
