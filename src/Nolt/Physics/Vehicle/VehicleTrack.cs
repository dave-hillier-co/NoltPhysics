// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// On which side of the vehicle the track is located (for steering)
/// </summary>
public enum TrackSide : uint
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

	public VehicleTrackSettings(VehicleTrackSettings rhs)
	{
		DrivenWheel = rhs.DrivenWheel;
		Wheels = new List<uint>(rhs.Wheels);
		Inertia = rhs.Inertia;
		AngularDamping = rhs.AngularDamping;
		MaxBrakeTorque = rhs.MaxBrakeTorque;
		DifferentialRatio = rhs.DifferentialRatio;
	}

	/// <summary>
	/// Which wheel on the track is connected to the engine
	/// </summary>
	[Serialize(0, "mDrivenWheel")]
	public uint DrivenWheel;

	/// <summary>
	/// Indices of wheels that are inside this track, should include the driven wheel too
	/// </summary>
	[Serialize(1, "mWheels")]
	public List<uint> Wheels = new();

	/// <summary>
	/// Moment of inertia (kg m^2) of the track and its wheels as seen on the driven wheel
	/// </summary>
	[Serialize(2, "mInertia")]
	public float Inertia = 10.0f;

	/// <summary>
	/// Damping factor of track and its wheels: dw/dt = -c * w as seen on the driven wheel
	/// </summary>
	[Serialize(3, "mAngularDamping")]
	public float AngularDamping = 0.5f;

	/// <summary>
	/// How much torque (Nm) the brakes can apply on the driven wheel
	/// </summary>
	[Serialize(4, "mMaxBrakeTorque")]
	public float MaxBrakeTorque = 15000.0f;

	/// <summary>
	/// Ratio between rotation speed of gear box and driven wheel of track
	/// </summary>
	[Serialize(5, "mDifferentialRatio")]
	public float DifferentialRatio = 6.0f;

	/// <summary>
	/// Saves the contents in binary form to inStream.
	/// </summary>
	public void SaveBinaryState(StreamOut stream)
	{
		stream.Write(DrivenWheel);
		stream.Write(Wheels);
		stream.Write(Inertia);
		stream.Write(AngularDamping);
		stream.Write(MaxBrakeTorque);
		stream.Write(DifferentialRatio);
	}

	/// <summary>
	/// Restores the contents in binary form to inStream.
	/// </summary>
	public void RestoreBinaryState(StreamIn stream)
	{
		stream.Read(ref DrivenWheel);
		stream.Read(ref Wheels);
		stream.Read(ref Inertia);
		stream.Read(ref AngularDamping);
		stream.Read(ref MaxBrakeTorque);
		stream.Read(ref DifferentialRatio);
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

	public VehicleTrack(VehicleTrack rhs) : base(rhs)
	{
		AngularVelocity = rhs.AngularVelocity;
	}

	/// <summary>
	/// Saving state for replay
	/// </summary>
	public void SaveState(StateRecorder stream) => stream.Write(AngularVelocity);

	public void RestoreState(StateRecorder stream) => stream.Read(ref AngularVelocity);

	/// <summary>
	/// Angular velocity of the driven wheel, will determine the speed of the entire track
	/// </summary>
	public float AngularVelocity = 0.0f;
}

// using VehicleTracks = VehicleTrack[(int)ETrackSide::Num];
