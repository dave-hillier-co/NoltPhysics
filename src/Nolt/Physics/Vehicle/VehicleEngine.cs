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
		mNormalizedTorque.Reserve(3);
		mNormalizedTorque.AddPoint(0.0f, 0.8f);
		mNormalizedTorque.AddPoint(0.66f, 1.0f);
		mNormalizedTorque.AddPoint(1.0f, 0.8f);
	}

	public VehicleEngineSettings(VehicleEngineSettings rhs)
	{
		mMaxTorque = rhs.mMaxTorque;
		mMinRPM = rhs.mMinRPM;
		mMaxRPM = rhs.mMaxRPM;
		mNormalizedTorque = new LinearCurve { mPoints = new List<LinearCurve.Point>(rhs.mNormalizedTorque.mPoints) };
		mInertia = rhs.mInertia;
		mAngularDamping = rhs.mAngularDamping;
	}

	/// <summary>
	/// Saves the contents in binary form to inStream.
	/// </summary>
	public void SaveBinaryState(StreamOut stream)
	{
		stream.Write(mMaxTorque);
		stream.Write(mMinRPM);
		stream.Write(mMaxRPM);
		mNormalizedTorque.SaveBinaryState(stream);
		stream.Write(mInertia);
		stream.Write(mAngularDamping);
	}

	/// <summary>
	/// Restores the contents in binary form to inStream.
	/// </summary>
	public void RestoreBinaryState(StreamIn stream)
	{
		stream.Read(ref mMaxTorque);
		stream.Read(ref mMinRPM);
		stream.Read(ref mMaxRPM);
		mNormalizedTorque.RestoreBinaryState(stream);
		stream.Read(ref mInertia);
		stream.Read(ref mAngularDamping);
	}

	/// <summary>
	/// Max amount of torque (Nm) that the engine can deliver
	/// </summary>
	[Serialize(0)]
	public float mMaxTorque = 500.0f;

	/// <summary>
	/// Min amount of revolutions per minute (rpm) the engine can produce without stalling
	/// </summary>
	[Serialize(1)]
	public float mMinRPM = 1000.0f;

	/// <summary>
	/// Max amount of revolutions per minute (rpm) the engine can generate
	/// </summary>
	[Serialize(2)]
	public float mMaxRPM = 6000.0f;

	/// <summary>
	/// Y-axis: Curve that describes a ratio of the max torque the engine can produce (0 = 0, 1 = mMaxTorque). X-axis: the fraction of the RPM of the engine (0 = mMinRPM, 1 = mMaxRPM)
	/// </summary>
	[Serialize(3)]
	public LinearCurve mNormalizedTorque = new();

	/// <summary>
	/// Moment of inertia (kg m^2) of the engine
	/// </summary>
	[Serialize(4)]
	public float mInertia = 0.5f;

	/// <summary>
	/// Angular damping factor of the wheel: dw/dt = -c * w. Value should be zero or positive and is usually close to 0.
	/// </summary>
	[Serialize(5)]
	public float mAngularDamping = 0.2f;
}

/// <summary>
/// Runtime data for engine
/// </summary>
public class VehicleEngine : VehicleEngineSettings
{
	public VehicleEngine()
	{
		mCurrentRPM = mMinRPM;
	}

	public VehicleEngine(VehicleEngine rhs) : base(rhs)
	{
		mCurrentRPM = rhs.mCurrentRPM;
	}

	/// <summary>
	/// Multiply an angular velocity (rad/s) with this value to get rounds per minute (RPM)
	/// </summary>
	public const float cAngularVelocityToRPM = 60.0f / (2.0f * JPH_PI);

	/// <summary>
	/// Clamp the RPM between min and max RPM
	/// </summary>
	public void ClampRPM() => mCurrentRPM = Clamp(mCurrentRPM, mMinRPM, mMaxRPM);

	/// <summary>
	/// Current rotation speed of engine in rounds per minute
	/// </summary>
	public float GetCurrentRPM() => mCurrentRPM;

	/// <summary>
	/// Update rotation speed of engine in rounds per minute
	/// </summary>
	public void SetCurrentRPM(float rpm)
	{
		mCurrentRPM = rpm;
		ClampRPM();
	}

	/// <summary>
	/// Get current angular velocity of the engine in radians / second
	/// </summary>
	public float GetAngularVelocity() => mCurrentRPM / cAngularVelocityToRPM;

	/// <summary>
	/// Get the amount of torque (N m) that the engine can supply
	/// @param inAcceleration How much the gas pedal is pressed [0, 1]
	/// </summary>
	public float GetTorque(float acceleration) => acceleration * mMaxTorque * mNormalizedTorque.GetValue(mCurrentRPM / mMaxRPM);

	/// <summary>
	/// Apply a torque to the engine rotation speed
	/// @param inTorque Torque in N m
	/// @param inDeltaTime Delta time in seconds
	/// </summary>
	public void ApplyTorque(float torque, float deltaTime)
	{
		// Accelerate engine using torque
		mCurrentRPM += cAngularVelocityToRPM * torque * deltaTime / mInertia;
		ClampRPM();
	}

	/// <summary>
	/// Update the engine RPM for damping
	/// @param inDeltaTime Delta time in seconds
	/// </summary>
	public void ApplyDamping(float deltaTime)
	{
		// Angular damping: dw/dt = -c * w
		// Solution: w(t) = w(0) * e^(-c * t) or w2 = w1 * e^(-c * dt)
		// Taylor expansion of e^(-c * dt) = 1 - c * dt + ...
		// Since dt is usually in the order of 1/60 and c is a low number too this approximation is good enough
		mCurrentRPM *= (0.0f < (1.0f - mAngularDamping * deltaTime) ? (1.0f - mAngularDamping * deltaTime) : 0.0f);
		ClampRPM();
	}

#if JPH_DEBUG_RENDERER
	// Function that converts RPM to an angle in radians for debugging purposes
	public float ConvertRPMToAngle(float rpm)
	{
		return (-0.75f + 1.5f * rpm / mMaxRPM) * JPH_PI;
	}

	/// <summary>
	/// Debug draw a RPM meter
	/// </summary>
	public void DrawRPM(DebugRenderer renderer, RVec3Arg position, Vec3Arg forward, Vec3Arg up, float size, float shiftDownRPM, float shiftUpRPM)
	{
		// Function to draw part of a pie
		void draw_pie(float minRPM, float maxRPM, Color color)
		{
			renderer.DrawPie(position, size, forward, up, ConvertRPMToAngle(minRPM), ConvertRPMToAngle(maxRPM), color, DebugRenderer.ECastShadow.Off);
		}

		// Draw segment under min RPM
		draw_pie(0, mMinRPM, Color.sGrey);

		// Draw segment until inShiftDownRPM
		if (mCurrentRPM < shiftDownRPM)
		{
			draw_pie(mMinRPM, mCurrentRPM, Color.sRed);
			draw_pie(mCurrentRPM, shiftDownRPM, Color.sDarkRed);
		}
		else
		{
			draw_pie(mMinRPM, shiftDownRPM, Color.sRed);
		}

		// Draw segment between inShiftDownRPM and inShiftUpRPM
		if (mCurrentRPM > shiftDownRPM && mCurrentRPM < shiftUpRPM)
		{
			draw_pie(shiftDownRPM, mCurrentRPM, Color.sOrange);
			draw_pie(mCurrentRPM, shiftUpRPM, Color.sDarkOrange);
		}
		else
		{
			draw_pie(shiftDownRPM, shiftUpRPM, mCurrentRPM <= shiftDownRPM ? Color.sDarkOrange : Color.sOrange);
		}

		// Draw segment above inShiftUpRPM
		if (mCurrentRPM > shiftUpRPM)
		{
			draw_pie(shiftUpRPM, mCurrentRPM, Color.sGreen);
			draw_pie(mCurrentRPM, mMaxRPM, Color.sDarkGreen);
		}
		else
		{
			draw_pie(shiftUpRPM, mMaxRPM, Color.sDarkGreen);
		}
	}
#endif // JPH_DEBUG_RENDERER

	/// <summary>
	/// If the engine is idle we allow the vehicle to sleep
	/// </summary>
	public bool AllowSleep() => mCurrentRPM <= 1.01f * mMinRPM;

	/// <summary>
	/// Saving state for replay
	/// </summary>
	public void SaveState(StateRecorder stream) => stream.Write(mCurrentRPM);

	public void RestoreState(StateRecorder stream) => stream.Read(ref mCurrentRPM);

	/// <summary>
	/// Current rotation speed of engine in rounds per minute
	/// </summary>
	private float mCurrentRPM;
}
