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
	/// Saves the contents in binary form to stream.
	/// </summary>
	public readonly void SaveBinaryState(StreamOut stream)
	{
		stream.Write(LeftWheel);
		stream.Write(RightWheel);
		stream.Write(DifferentialRatio);
		stream.Write(LeftRightSplit);
		stream.Write(LimitedSlipRatio);
		stream.Write(EngineTorqueRatio);
	}

	/// <summary>
	/// Restores the contents in binary form to stream.
	/// </summary>
	public void RestoreBinaryState(StreamIn stream)
	{
		stream.Read(ref LeftWheel);
		stream.Read(ref RightWheel);
		stream.Read(ref DifferentialRatio);
		stream.Read(ref LeftRightSplit);
		stream.Read(ref LimitedSlipRatio);
		stream.Read(ref EngineTorqueRatio);
	}

	/// <summary>
	/// Calculate the torque ratio between left and right wheel
	/// </summary>
	/// <param name="leftAngularVelocity">Angular velocity of left wheel (rad / s)</param>
	/// <param name="rightAngularVelocity">Angular velocity of right wheel (rad / s)</param>
	/// <param name="leftTorqueFraction">Fraction of torque that should go to the left wheel</param>
	/// <param name="rightTorqueFraction">Fraction of torque that should go to the right wheel</param>
	public readonly void CalculateTorqueRatio(float leftAngularVelocity, float rightAngularVelocity, out float leftTorqueFraction, out float rightTorqueFraction)
	{
		// Start with the default torque ratio
		leftTorqueFraction = 1.0f - LeftRightSplit;
		rightTorqueFraction = LeftRightSplit;

		if (LimitedSlipRatio < FLT_MAX)
		{
			JPH.Assert(LimitedSlipRatio > 1.0f);

			// This is a limited slip differential, adjust torque ratios according to wheel speeds
			float omegaL = (1.0e-3f < MathF.Abs(leftAngularVelocity) ? MathF.Abs(leftAngularVelocity) : 1.0e-3f); // prevent div by zero by setting a minimum velocity and ignoring that the wheels may be rotating in different directions
			float omegaR = (1.0e-3f < MathF.Abs(rightAngularVelocity) ? MathF.Abs(rightAngularVelocity) : 1.0e-3f);
			float omegaMin = (omegaR < omegaL ? omegaR : omegaL);
			float omegaMax = (omegaL < omegaR ? omegaR : omegaL);

			// Map into a value that is 0 when the wheels are turning at an equal rate and 1 when the wheels are turning at mLimitedSlipRotationRatio
			float alpha = (1.0f < (omegaMax / omegaMin - 1.0f) / (LimitedSlipRatio - 1.0f) ? 1.0f : (omegaMax / omegaMin - 1.0f) / (LimitedSlipRatio - 1.0f));
			JPH.Assert(alpha >= 0.0f);
			float oneMinAlpha = 1.0f - alpha;

			if (omegaL < omegaR)
			{
				// Redirect more power to the left wheel
				leftTorqueFraction = leftTorqueFraction * oneMinAlpha + alpha;
				rightTorqueFraction *= oneMinAlpha;
			}
			else
			{
				// Redirect more power to the right wheel
				leftTorqueFraction *= oneMinAlpha;
				rightTorqueFraction = rightTorqueFraction * oneMinAlpha + alpha;
			}
		}

		// Assert the values add up to 1
		JPH.Assert(MathF.Abs(leftTorqueFraction + rightTorqueFraction - 1.0f) < 1.0e-6f);
	}

	/// <summary>
	/// Index (in mWheels) that represents the left wheel of this differential (can be -1 to indicate no wheel)
	/// </summary>
	[Serialize(0, "mLeftWheel")]
	public int LeftWheel = -1;

	/// <summary>
	/// Index (in mWheels) that represents the right wheel of this differential (can be -1 to indicate no wheel)
	/// </summary>
	[Serialize(1, "mRightWheel")]
	public int RightWheel = -1;

	/// <summary>
	/// Ratio between rotation speed of gear box and wheels
	/// </summary>
	[Serialize(2, "mDifferentialRatio")]
	public float DifferentialRatio = 3.42f;

	/// <summary>
	/// Defines how the engine torque is split across the left and right wheel (0 = left, 0.5 = center, 1 = right)
	/// </summary>
	[Serialize(3, "mLeftRightSplit")]
	public float LeftRightSplit = 0.5f;

	/// <summary>
	/// Ratio max / min wheel speed. When this ratio is exceeded, all torque gets distributed to the slowest moving wheel. This allows implementing a limited slip differential. Set to FLT_MAX for an open differential. Value should be &gt; 1.
	/// </summary>
	[Serialize(4, "mLimitedSlipRatio")]
	public float LimitedSlipRatio = 1.4f;

	/// <summary>
	/// How much of the engines torque is applied to this differential (0 = none, 1 = full), make sure the sum of all differentials is 1.
	/// </summary>
	[Serialize(5, "mEngineTorqueRatio")]
	public float EngineTorqueRatio = 1.0f;
}
