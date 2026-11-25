// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// On which side of the vehicle the track is located (for steering)
/// </summary>
public enum ETrackSide : uint
{
	Left = 0,
	Right = 1,
	Num = 2
}

/// <summary>
/// Generic properties for tank tracks
/// </summary>
public class VehicleTrackSettings
{
	public VehicleTrackSettings()
	{
	}

	public VehicleTrackSettings(VehicleTrackSettings inRHS)
	{
		mDrivenWheel = inRHS.mDrivenWheel;
		mWheels = new List<uint>(inRHS.mWheels);
		mInertia = inRHS.mInertia;
		mAngularDamping = inRHS.mAngularDamping;
		mMaxBrakeTorque = inRHS.mMaxBrakeTorque;
		mDifferentialRatio = inRHS.mDifferentialRatio;
	}

	/// <summary>
	/// Which wheel on the track is connected to the engine
	/// </summary>
	[Serialize(0)]
	public uint mDrivenWheel;

	/// <summary>
	/// Indices of wheels that are inside this track, should include the driven wheel too
	/// </summary>
	[Serialize(1)]
	public List<uint> mWheels = new List<uint>();

	/// <summary>
	/// Moment of inertia (kg m^2) of the track and its wheels as seen on the driven wheel
	/// </summary>
	[Serialize(2)]
	public float mInertia = 10.0f;

	/// <summary>
	/// Damping factor of track and its wheels: dw/dt = -c * w as seen on the driven wheel
	/// </summary>
	[Serialize(3)]
	public float mAngularDamping = 0.5f;

	/// <summary>
	/// How much torque (Nm) the brakes can apply on the driven wheel
	/// </summary>
	[Serialize(4)]
	public float mMaxBrakeTorque = 15000.0f;

	/// <summary>
	/// Ratio between rotation speed of gear box and driven wheel of track
	/// </summary>
	[Serialize(5)]
	public float mDifferentialRatio = 6.0f;

	/// <summary>
	/// Saves the contents in binary form to inStream.
	/// </summary>
	public void SaveBinaryState(StreamOut inStream)
	{
		inStream.Write(mDrivenWheel);
		inStream.Write(mWheels);
		inStream.Write(mInertia);
		inStream.Write(mAngularDamping);
		inStream.Write(mMaxBrakeTorque);
		inStream.Write(mDifferentialRatio);
	}

	/// <summary>
	/// Restores the contents in binary form to inStream.
	/// </summary>
	public void RestoreBinaryState(StreamIn inStream)
	{
		inStream.Read(ref mDrivenWheel);
		inStream.Read(ref mWheels);
		inStream.Read(ref mInertia);
		inStream.Read(ref mAngularDamping);
		inStream.Read(ref mMaxBrakeTorque);
		inStream.Read(ref mDifferentialRatio);
	}
}

/// <summary>
/// Runtime data for tank tracks
/// </summary>
public class VehicleTrack : VehicleTrackSettings
{
	public VehicleTrack()
	{
	}

	public VehicleTrack(VehicleTrack inRHS) : base(inRHS)
	{
		mAngularVelocity = inRHS.mAngularVelocity;
	}

	/// <summary>
	/// Saving state for replay
	/// </summary>
	public void SaveState(StateRecorder inStream)
	{
		inStream.Write(mAngularVelocity);
	}

	public void RestoreState(StateRecorder inStream)
	{
		inStream.Read(ref mAngularVelocity);
	}

	/// <summary>
	/// Angular velocity of the driven wheel, will determine the speed of the entire track
	/// </summary>
	public float mAngularVelocity = 0.0f;
}

// using VehicleTracks = VehicleTrack[(int)ETrackSide::Num];
