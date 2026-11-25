// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public struct VehicleDifferentialSettings
{
	public VehicleDifferentialSettings()
	{
	}

	/// <summary>
	/// Saves the contents in binary form to inStream.
	/// </summary>
	public readonly void SaveBinaryState(StreamOut inStream)
	{
		inStream.Write(mLeftWheel);
		inStream.Write(mRightWheel);
		inStream.Write(mDifferentialRatio);
		inStream.Write(mLeftRightSplit);
		inStream.Write(mLimitedSlipRatio);
		inStream.Write(mEngineTorqueRatio);
	}

	/// <summary>
	/// Restores the contents in binary form to inStream.
	/// </summary>
	public void RestoreBinaryState(StreamIn inStream)
	{
		inStream.Read(ref mLeftWheel);
		inStream.Read(ref mRightWheel);
		inStream.Read(ref mDifferentialRatio);
		inStream.Read(ref mLeftRightSplit);
		inStream.Read(ref mLimitedSlipRatio);
		inStream.Read(ref mEngineTorqueRatio);
	}

	/// <summary>
	/// Calculate the torque ratio between left and right wheel
	/// @param inLeftAngularVelocity Angular velocity of left wheel (rad / s)
	/// @param inRightAngularVelocity Angular velocity of right wheel (rad / s)
	/// @param outLeftTorqueFraction Fraction of torque that should go to the left wheel
	/// @param outRightTorqueFraction Fraction of torque that should go to the right wheel
	/// </summary>
	public readonly void CalculateTorqueRatio(float inLeftAngularVelocity, float inRightAngularVelocity, out float outLeftTorqueFraction, out float outRightTorqueFraction)
	{
		// Start with the default torque ratio
		outLeftTorqueFraction = 1.0f - mLeftRightSplit;
		outRightTorqueFraction = mLeftRightSplit;

		if (mLimitedSlipRatio < FLT_MAX)
		{
			JPH.Assert(mLimitedSlipRatio > 1.0f);

			// This is a limited slip differential, adjust torque ratios according to wheel speeds
			float omega_l = (1.0e-3f < MathF.Abs(inLeftAngularVelocity) ? MathF.Abs(inLeftAngularVelocity) : 1.0e-3f); // prevent div by zero by setting a minimum velocity and ignoring that the wheels may be rotating in different directions
			float omega_r = (1.0e-3f < MathF.Abs(inRightAngularVelocity) ? MathF.Abs(inRightAngularVelocity) : 1.0e-3f);
			float omega_min = (omega_r < omega_l ? omega_r : omega_l);
			float omega_max = (omega_l < omega_r ? omega_r : omega_l);

			// Map into a value that is 0 when the wheels are turning at an equal rate and 1 when the wheels are turning at mLimitedSlipRotationRatio
			float alpha = (1.0f < (omega_max / omega_min - 1.0f) / (mLimitedSlipRatio - 1.0f) ? 1.0f : (omega_max / omega_min - 1.0f) / (mLimitedSlipRatio - 1.0f));
			JPH.Assert(alpha >= 0.0f);
			float one_min_alpha = 1.0f - alpha;

			if (omega_l < omega_r)
			{
				// Redirect more power to the left wheel
				outLeftTorqueFraction = outLeftTorqueFraction * one_min_alpha + alpha;
				outRightTorqueFraction = outRightTorqueFraction * one_min_alpha;
			}
			else
			{
				// Redirect more power to the right wheel
				outLeftTorqueFraction = outLeftTorqueFraction * one_min_alpha;
				outRightTorqueFraction = outRightTorqueFraction * one_min_alpha + alpha;
			}
		}

		// Assert the values add up to 1
		JPH.Assert(MathF.Abs(outLeftTorqueFraction + outRightTorqueFraction - 1.0f) < 1.0e-6f);
	}

	/// <summary>
	/// Index (in mWheels) that represents the left wheel of this differential (can be -1 to indicate no wheel)
	/// </summary>
	[Serialize(0)]
	public int mLeftWheel = -1;

	/// <summary>
	/// Index (in mWheels) that represents the right wheel of this differential (can be -1 to indicate no wheel)
	/// </summary>
	[Serialize(1)]
	public int mRightWheel = -1;

	/// <summary>
	/// Ratio between rotation speed of gear box and wheels
	/// </summary>
	[Serialize(2)]
	public float mDifferentialRatio = 3.42f;

	/// <summary>
	/// Defines how the engine torque is split across the left and right wheel (0 = left, 0.5 = center, 1 = right)
	/// </summary>
	[Serialize(3)]
	public float mLeftRightSplit = 0.5f;

	/// <summary>
	/// Ratio max / min wheel speed. When this ratio is exceeded, all torque gets distributed to the slowest moving wheel. This allows implementing a limited slip differential. Set to FLT_MAX for an open differential. Value should be &gt; 1.
	/// </summary>
	[Serialize(4)]
	public float mLimitedSlipRatio = 1.4f;

	/// <summary>
	/// How much of the engines torque is applied to this differential (0 = none, 1 = full), make sure the sum of all differentials is 1.
	/// </summary>
	[Serialize(5)]
	public float mEngineTorqueRatio = 1.0f;
}
