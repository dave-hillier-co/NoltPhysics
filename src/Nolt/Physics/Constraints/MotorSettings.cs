// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public enum EMotorState
{
	/// <summary>
	/// Motor is off
	/// </summary>
	Off,
	/// <summary>
	/// Motor will drive to target velocity limited only by max force/torque that the motor can apply
	/// </summary>
	Velocity,
	/// <summary>
	/// Motor will drive to target position using: force = stiffness * (target_position - current_position) - damping * current_velocity
	/// </summary>
	Position,
	/// <summary>
	/// Motor will drive both to target position and velocity using: force = stiffness * (target_position - current_position) + damping * (target_velocity - current_velocity)
	/// </summary>
	PositionAndVelocity,
}

public static partial class JPH
{
	// Ability to check if position/velocity is enabled for a motor state
	public static bool IsVelocityMotor(EMotorState inMotorState) { return ((int)inMotorState & (int)EMotorState.Velocity) != 0; }
	public static bool IsPositionMotor(EMotorState inMotorState) { return ((int)inMotorState & (int)EMotorState.Position) != 0; }
}

// static_assert(!IsVelocityMotor(EMotorState::Off));
// static_assert(IsVelocityMotor(EMotorState::Velocity));
// static_assert(!IsVelocityMotor(EMotorState::Position));
// static_assert(IsVelocityMotor(EMotorState::PositionAndVelocity));
// static_assert(!IsPositionMotor(EMotorState::Off));
// static_assert(!IsPositionMotor(EMotorState::Velocity));
// static_assert(IsPositionMotor(EMotorState::Position));
// static_assert(IsPositionMotor(EMotorState::PositionAndVelocity));

/// <summary>
/// Class that contains the settings for a constraint motor.
/// See the main page of the API documentation for more information on how to configure a motor.
/// </summary>
public struct MotorSettings
{
	/// <summary>
	/// Constructor
	/// </summary>
	public MotorSettings() { }

	// MotorSettings(const MotorSettings &) = default;
	// MotorSettings &operator = (const MotorSettings &) = default;

	public MotorSettings(ESpringMode inMode, float inFrequency, float inDamping)
	{
		mSpringSettings = new SpringSettings(inMode, inFrequency, inDamping);
		JPH.Assert(IsValid());
	}

	public MotorSettings(float inFrequency, float inDamping)
	{
		mSpringSettings = new SpringSettings(ESpringMode.FrequencyAndDamping, inFrequency, inDamping);
		JPH.Assert(IsValid());
	}

	public MotorSettings(ESpringMode inMode, float inFrequency, float inDamping, float inForceLimit, float inTorqueLimit)
	{
		mSpringSettings = new SpringSettings(inMode, inFrequency, inDamping);
		mMinForceLimit = -inForceLimit;
		mMaxForceLimit = inForceLimit;
		mMinTorqueLimit = -inTorqueLimit;
		mMaxTorqueLimit = inTorqueLimit;
		JPH.Assert(IsValid());
	}

	public MotorSettings(float inFrequency, float inDamping, float inForceLimit, float inTorqueLimit)
	{
		mSpringSettings = new SpringSettings(ESpringMode.FrequencyAndDamping, inFrequency, inDamping);
		mMinForceLimit = -inForceLimit;
		mMaxForceLimit = inForceLimit;
		mMinTorqueLimit = -inTorqueLimit;
		mMaxTorqueLimit = inTorqueLimit;
		JPH.Assert(IsValid());
	}

	/// <summary>
	/// Set asymmetric force limits
	/// </summary>
	public void SetForceLimits(float inMin, float inMax)
	{
		JPH.Assert(inMin <= inMax);
		mMinForceLimit = inMin;
		mMaxForceLimit = inMax;
	}

	/// <summary>
	/// Set asymmetric torque limits
	/// </summary>
	public void SetTorqueLimits(float inMin, float inMax)
	{
		JPH.Assert(inMin <= inMax);
		mMinTorqueLimit = inMin;
		mMaxTorqueLimit = inMax;
	}

	/// <summary>
	/// Set symmetric force limits
	/// </summary>
	public void SetForceLimit(float inLimit)
	{
		mMinForceLimit = -inLimit;
		mMaxForceLimit = inLimit;
	}

	/// <summary>
	/// Set symmetric torque limits
	/// </summary>
	public void SetTorqueLimit(float inLimit)
	{
		mMinTorqueLimit = -inLimit;
		mMaxTorqueLimit = inLimit;
	}

	/// <summary>
	/// Check if settings are valid
	/// </summary>
	public readonly bool IsValid()
	{
		return mSpringSettings.mFrequency >= 0.0f && mSpringSettings.mDamping >= 0.0f && mMinForceLimit <= mMaxForceLimit && mMinTorqueLimit <= mMaxTorqueLimit;
	}

	/// <summary>
	/// Saves the contents of the motor settings in binary form to inStream.
	/// </summary>
	public readonly void SaveBinaryState(StreamOut inStream)
	{
		mSpringSettings.SaveBinaryState(inStream);
		inStream.Write(mMinForceLimit);
		inStream.Write(mMaxForceLimit);
		inStream.Write(mMinTorqueLimit);
		inStream.Write(mMaxTorqueLimit);
	}

	/// <summary>
	/// Restores contents from the binary stream inStream.
	/// </summary>
	public void RestoreBinaryState(StreamIn inStream)
	{
		mSpringSettings.RestoreBinaryState(inStream);
		inStream.Read(ref mMinForceLimit);
		inStream.Read(ref mMaxForceLimit);
		inStream.Read(ref mMinTorqueLimit);
		inStream.Read(ref mMaxTorqueLimit);
	}

	// Settings
	/// <summary>
	/// Settings for the spring that is used to drive to the position target (not used when motor is a velocity motor).
	/// </summary>
	// Renaming attributes to stay compatible with old versions of the library
	[SerializeMember(0, nameof(SpringSettings.mMode), "mSpringMode"), SerializeMember(1, nameof(SpringSettings.mFrequency), "mFrequency"), SerializeMember(2, nameof(SpringSettings.mDamping), "mDamping")]
	public SpringSettings mSpringSettings = new SpringSettings(ESpringMode.FrequencyAndDamping, 2.0f, 1.0f);

	/// <summary>
	/// Minimum force to apply in case of a linear constraint (N). Usually this is -mMaxForceLimit unless you want a motor that can e.g. push but not pull. Not used when motor is an angular motor.
	/// </summary>
	[Serialize(3)]
	public float mMinForceLimit = -FLT_MAX;

	/// <summary>
	/// Maximum force to apply in case of a linear constraint (N). Not used when motor is an angular motor.
	/// </summary>
	[Serialize(4)]
	public float mMaxForceLimit = FLT_MAX;

	/// <summary>
	/// Minimum torque to apply in case of a angular constraint (N m). Usually this is -mMaxTorqueLimit unless you want a motor that can e.g. push but not pull. Not used when motor is a linear motor.
	/// </summary>
	[Serialize(5)]
	public float mMinTorqueLimit = -FLT_MAX;

	/// <summary>
	/// Maximum torque to apply in case of a angular constraint (N m). Not used when motor is a linear motor.
	/// </summary>
	[Serialize(6)]
	public float mMaxTorqueLimit = FLT_MAX;
}
