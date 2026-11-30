// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Generic properties for a vehicle engine
/// </summary>
public class VehicleEngineSettings
{
	/// <summary>
	/// Constructor
	/// </summary>
	public VehicleEngineSettings()
	{
		NormalizedTorque.Reserve(3);
		NormalizedTorque.AddPoint(0.0f, 0.8f);
		NormalizedTorque.AddPoint(0.66f, 1.0f);
		NormalizedTorque.AddPoint(1.0f, 0.8f);
	}

	public VehicleEngineSettings(VehicleEngineSettings rhs)
	{
		MaxTorque = rhs.MaxTorque;
		MinRPM = rhs.MinRPM;
		MaxRPM = rhs.MaxRPM;
		NormalizedTorque = new LinearCurve { Points = new List<LinearCurve.Point>(rhs.NormalizedTorque.Points) };
		Inertia = rhs.Inertia;
		AngularDamping = rhs.AngularDamping;
	}

	/// <summary>
	/// Saves the contents in binary form to stream.
	/// </summary>
	public void SaveBinaryState(StreamOut stream)
	{
		stream.Write(MaxTorque);
		stream.Write(MinRPM);
		stream.Write(MaxRPM);
		NormalizedTorque.SaveBinaryState(stream);
		stream.Write(Inertia);
		stream.Write(AngularDamping);
	}

	/// <summary>
	/// Restores the contents in binary form to stream.
	/// </summary>
	public void RestoreBinaryState(StreamIn stream)
	{
		stream.Read(ref MaxTorque);
		stream.Read(ref MinRPM);
		stream.Read(ref MaxRPM);
		NormalizedTorque.RestoreBinaryState(stream);
		stream.Read(ref Inertia);
		stream.Read(ref AngularDamping);
	}

	/// <summary>
	/// Max amount of torque (Nm) that the engine can deliver
	/// </summary>
	[Serialize(0, "mMaxTorque")]
	public float MaxTorque = 500.0f;

	/// <summary>
	/// Min amount of revolutions per minute (rpm) the engine can produce without stalling
	/// </summary>
	[Serialize(1, "mMinRPM")]
	public float MinRPM = 1000.0f;

	/// <summary>
	/// Max amount of revolutions per minute (rpm) the engine can generate
	/// </summary>
	[Serialize(2, "mMaxRPM")]
	public float MaxRPM = 6000.0f;

	/// <summary>
	/// Y-axis: Curve that describes a ratio of the max torque the engine can produce (0 = 0, 1 = MaxTorque). X-axis: the fraction of the RPM of the engine (0 = MinRPM, 1 = MaxRPM)
	/// </summary>
	[Serialize(3, "mNormalizedTorque")]
	public LinearCurve NormalizedTorque = new();

	/// <summary>
	/// Moment of inertia (kg m^2) of the engine
	/// </summary>
	[Serialize(4, "mInertia")]
	public float Inertia = 0.5f;

	/// <summary>
	/// Angular damping factor of the wheel: dw/dt = -c * w. Value should be zero or positive and is usually close to 0.
	/// </summary>
	[Serialize(5, "mAngularDamping")]
	public float AngularDamping = 0.2f;
}

/// <summary>
/// Runtime data for engine
/// </summary>
public class VehicleEngine : VehicleEngineSettings
{
	public VehicleEngine()
	{
		_currentRPM = MinRPM;
	}

	public VehicleEngine(VehicleEngine rhs) : base(rhs)
	{
		_currentRPM = rhs._currentRPM;
	}

	/// <summary>
	/// Multiply an angular velocity (rad/s) with this value to get rounds per minute (RPM)
	/// </summary>
	public const float AngularVelocityToRPM = 60.0f / (2.0f * JPH_PI);

	/// <summary>
	/// Clamp the RPM between min and max RPM
	/// </summary>
	public void ClampRPM() => _currentRPM = Clamp(_currentRPM, MinRPM, MaxRPM);

	/// <summary>
	/// Current rotation speed of engine in rounds per minute
	/// </summary>
	public float CurrentRPM => _currentRPM;

	/// <summary>
	/// Update rotation speed of engine in rounds per minute
	/// </summary>
	public void SetCurrentRPM(float rpm)
	{
		_currentRPM = rpm;
		ClampRPM();
	}

	/// <summary>
	/// Get current angular velocity of the engine in radians / second
	/// </summary>
	public float AngularVelocity => _currentRPM / AngularVelocityToRPM;

	/// <summary>
	/// Get the amount of torque (N m) that the engine can supply
	/// </summary>
	/// <param name="acceleration">How much the gas pedal is pressed [0, 1]</param>
	public float GetTorque(float acceleration) => acceleration * MaxTorque * NormalizedTorque.GetValue(_currentRPM / MaxRPM);

	/// <summary>
	/// Apply a torque to the engine rotation speed
	/// </summary>
	/// <param name="torque">Torque in N m</param>
	/// <param name="deltaTime">Delta time in seconds</param>
	public void ApplyTorque(float torque, float deltaTime)
	{
		// Accelerate engine using torque
		_currentRPM += AngularVelocityToRPM * torque * deltaTime / Inertia;
		ClampRPM();
	}

	/// <summary>
	/// Update the engine RPM for damping
	/// </summary>
	/// <param name="deltaTime">Delta time in seconds</param>
	public void ApplyDamping(float deltaTime)
	{
		// Angular damping: dw/dt = -c * w
		// Solution: w(t) = w(0) * e^(-c * t) or w2 = w1 * e^(-c * dt)
		// Taylor expansion of e^(-c * dt) = 1 - c * dt + ...
		// Since dt is usually in the order of 1/60 and c is a low number too this approximation is good enough
		_currentRPM *= (0.0f < (1.0f - AngularDamping * deltaTime) ? (1.0f - AngularDamping * deltaTime) : 0.0f);
		ClampRPM();
	}

#if JPH_DEBUG_RENDERER
	// Function that converts RPM to an angle in radians for debugging purposes
	public float ConvertRPMToAngle(float rpm)
	{
		return (-0.75f + 1.5f * rpm / MaxRPM) * JPH_PI;
	}

	/// <summary>
	/// Debug draw a RPM meter
	/// </summary>
	public void DrawRPM(DebugRenderer renderer, RVec3Arg position, Vec3 forward, Vec3 up, float size, float shiftDownRPM, float shiftUpRPM)
	{
		// Function to draw part of a pie
		void DrawPie(float minRPM, float maxRPM, Color color)
		{
			renderer.DrawPie(position, size, forward, up, ConvertRPMToAngle(minRPM), ConvertRPMToAngle(maxRPM), color, DebugRenderer.CastShadow.Off);
		}

		// Draw segment under min RPM
		DrawPie(0, MinRPM, Color.Grey);

		// Draw segment until shiftDownRPM
		if (_currentRPM < shiftDownRPM)
		{
			DrawPie(MinRPM, _currentRPM, Color.Red);
			DrawPie(_currentRPM, shiftDownRPM, Color.DarkRed);
		}
		else
		{
			DrawPie(MinRPM, shiftDownRPM, Color.Red);
		}

		// Draw segment between shiftDownRPM and shiftUpRPM
		if (_currentRPM > shiftDownRPM && _currentRPM < shiftUpRPM)
		{
			DrawPie(shiftDownRPM, _currentRPM, Color.Orange);
			DrawPie(_currentRPM, shiftUpRPM, Color.DarkOrange);
		}
		else
		{
			DrawPie(shiftDownRPM, shiftUpRPM, _currentRPM <= shiftDownRPM ? Color.DarkOrange : Color.Orange);
		}

		// Draw segment above shiftUpRPM
		if (_currentRPM > shiftUpRPM)
		{
			DrawPie(shiftUpRPM, _currentRPM, Color.Green);
			DrawPie(_currentRPM, MaxRPM, Color.DarkGreen);
		}
		else
		{
			DrawPie(shiftUpRPM, MaxRPM, Color.DarkGreen);
		}
	}
#endif // JPH_DEBUG_RENDERER

	/// <summary>
	/// If the engine is idle we allow the vehicle to sleep
	/// </summary>
	public bool AllowSleep() => _currentRPM <= 1.01f * MinRPM;

	/// <summary>
	/// Saving state for replay
	/// </summary>
	public void SaveState(StateRecorder stream) => stream.Write(_currentRPM);

	public void RestoreState(StateRecorder stream) => stream.Read(ref _currentRPM);

	/// <summary>
	/// Current rotation speed of engine in rounds per minute
	/// </summary>
	private float _currentRPM;
}
