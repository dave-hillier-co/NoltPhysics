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
	public readonly void SaveBinaryState(StreamOut stream)
	{
		stream.Write(LeftWheel);
		stream.Write(RightWheel);
		stream.Write(Stiffness);
	}

	/// <summary>
	/// Restores the contents in binary form to inStream.
	/// </summary>
	public void RestoreBinaryState(StreamIn stream)
	{
		stream.Read(ref LeftWheel);
		stream.Read(ref RightWheel);
		stream.Read(ref Stiffness);
	}

	/// <summary>
	/// Index (in mWheels) that represents the left wheel of this anti-rollbar
	/// </summary>
	[Serialize(0, "mLeftWheel")]
	public int LeftWheel;

	/// <summary>
	/// Index (in mWheels) that represents the right wheel of this anti-rollbar
	/// </summary>
	[Serialize(1, "mRightWheel")]
	public int RightWheel;

	/// <summary>
	/// Stiffness (spring constant in N/m) of anti rollbar, can be 0 to disable the anti-rollbar
	/// </summary>
	[Serialize(2, "mStiffness")]
	public float Stiffness;

	public VehicleAntiRollBar()
	{
		LeftWheel = 0;
		RightWheel = 1;
		Stiffness = 1000.0f;
	}
}

// using VehicleAntiRollBars = Array<VehicleAntiRollBar>;
