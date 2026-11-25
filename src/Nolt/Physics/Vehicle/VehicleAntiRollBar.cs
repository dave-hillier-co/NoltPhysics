// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// An anti rollbar is a stiff spring that connects two wheels to reduce the amount of roll the vehicle makes in sharp corners
/// See: https://en.wikipedia.org/wiki/Anti-roll_bar
/// </summary>
public struct VehicleAntiRollBar
{
	/// <summary>
	/// Saves the contents in binary form to inStream.
	/// </summary>
	public readonly void SaveBinaryState(StreamOut inStream)
	{
		inStream.Write(mLeftWheel);
		inStream.Write(mRightWheel);
		inStream.Write(mStiffness);
	}

	/// <summary>
	/// Restores the contents in binary form to inStream.
	/// </summary>
	public void RestoreBinaryState(StreamIn inStream)
	{
		inStream.Read(ref mLeftWheel);
		inStream.Read(ref mRightWheel);
		inStream.Read(ref mStiffness);
	}

	/// <summary>
	/// Index (in mWheels) that represents the left wheel of this anti-rollbar
	/// </summary>
	[Serialize(0)]
	public int mLeftWheel;

	/// <summary>
	/// Index (in mWheels) that represents the right wheel of this anti-rollbar
	/// </summary>
	[Serialize(1)]
	public int mRightWheel;

	/// <summary>
	/// Stiffness (spring constant in N/m) of anti rollbar, can be 0 to disable the anti-rollbar
	/// </summary>
	[Serialize(2)]
	public float mStiffness;

	public VehicleAntiRollBar()
	{
		mLeftWheel = 0;
		mRightWheel = 1;
		mStiffness = 1000.0f;
	}
}

// using VehicleAntiRollBars = Array<VehicleAntiRollBar>;
