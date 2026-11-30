// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// How gears are shifted
/// </summary>
public enum TransmissionMode : byte
{
	/// <summary>Automatically shift gear up and down</summary>
	Auto,
	/// <summary>Manual gear shift (call SetTransmissionInput)</summary>
	Manual,
}

/// <summary>
/// Configuration for the transmission of a vehicle (gear box)
/// </summary>
public class VehicleTransmissionSettings
{
	public VehicleTransmissionSettings()
	{
	}

	public VehicleTransmissionSettings(VehicleTransmissionSettings rhs)
	{
		Mode = rhs.Mode;
		GearRatios = new List<float>(rhs.GearRatios);
		ReverseGearRatios = new List<float>(rhs.ReverseGearRatios);
		SwitchTime = rhs.SwitchTime;
		ClutchReleaseTime = rhs.ClutchReleaseTime;
		SwitchLatency = rhs.SwitchLatency;
		ShiftUpRPM = rhs.ShiftUpRPM;
		ShiftDownRPM = rhs.ShiftDownRPM;
		ClutchStrength = rhs.ClutchStrength;
	}

	/// <summary>
	/// Saves the contents in binary form to stream.
	/// </summary>
	public void SaveBinaryState(StreamOut stream)
	{
		stream.Write(Mode);
		stream.Write(GearRatios);
		stream.Write(ReverseGearRatios);
		stream.Write(SwitchTime);
		stream.Write(ClutchReleaseTime);
		stream.Write(SwitchLatency);
		stream.Write(ShiftUpRPM);
		stream.Write(ShiftDownRPM);
		stream.Write(ClutchStrength);
	}

	/// <summary>
	/// Restores the contents in binary form to stream.
	/// </summary>
	public void RestoreBinaryState(StreamIn stream)
	{
		stream.Read(ref Mode);
		stream.Read(ref GearRatios);
		stream.Read(ref ReverseGearRatios);
		stream.Read(ref SwitchTime);
		stream.Read(ref ClutchReleaseTime);
		stream.Read(ref SwitchLatency);
		stream.Read(ref ShiftUpRPM);
		stream.Read(ref ShiftDownRPM);
		stream.Read(ref ClutchStrength);
	}

	/// <summary>How to switch gears</summary>
	[Serialize(0, "mMode")]
	public TransmissionMode Mode = TransmissionMode.Auto;

	/// <summary>Ratio in rotation rate between engine and gear box, first element is 1st gear, 2nd element 2nd gear etc.</summary>
	[Serialize(1, "mGearRatios")]
	public List<float> GearRatios = [2.66f, 1.78f, 1.3f, 1.0f, 0.74f];

	/// <summary>Ratio in rotation rate between engine and gear box when driving in reverse</summary>
	[Serialize(2, "mReverseGearRatios")]
	public List<float> ReverseGearRatios = [-2.90f];

	/// <summary>How long it takes to switch gears (s), only used in auto mode</summary>
	[Serialize(3, "mSwitchTime")]
	public float SwitchTime = 0.5f;

	/// <summary>How long it takes to release the clutch (go to full friction), only used in auto mode</summary>
	[Serialize(4, "mClutchReleaseTime")]
	public float ClutchReleaseTime = 0.3f;

	/// <summary>How long to wait after releasing the clutch before another switch is attempted (s), only used in auto mode</summary>
	[Serialize(5, "mSwitchLatency")]
	public float SwitchLatency = 0.5f;

	/// <summary>If RPM of engine is bigger then this we will shift a gear up, only used in auto mode</summary>
	[Serialize(6, "mShiftUpRPM")]
	public float ShiftUpRPM = 4000.0f;

	/// <summary>If RPM of engine is smaller then this we will shift a gear down, only used in auto mode</summary>
	[Serialize(7, "mShiftDownRPM")]
	public float ShiftDownRPM = 2000.0f;

	/// <summary>Strength of the clutch when fully engaged. Total torque a clutch applies is Torque = ClutchStrength * (Velocity Engine - Avg Velocity Wheels At Clutch) (units: k m^2 s^-1)</summary>
	[Serialize(8, "mClutchStrength")]
	public float ClutchStrength = 10.0f;
}

/// <summary>
/// Runtime data for transmission
/// </summary>
public class VehicleTransmission : VehicleTransmissionSettings
{
	/// <summary>
	/// Set input from driver regarding the transmission (only relevant when transmission is set to manual mode)
	/// </summary>
	/// <param name="currentGear">Current gear, -1 = reverse, 0 = neutral, 1 = 1st gear etc.</param>
	/// <param name="clutchFriction">Value between 0 and 1 indicating how much friction the clutch gives (0 = no friction, 1 = full friction)</param>
	public void Set(int currentGear, float clutchFriction)
	{
		_currentGear = currentGear;
		_clutchFriction = clutchFriction;
	}

	/// <summary>
	/// Update the current gear and clutch friction if the transmission is in auto mode
	/// </summary>
	/// <param name="deltaTime">Time step delta time in s</param>
	/// <param name="currentRPM">Current RPM for engine</param>
	/// <param name="forwardInput">Hint if the user wants to drive forward (&gt; 0) or backwards (&lt; 0)</param>
	/// <param name="canShiftUp">Indicates if we want to allow the transmission to shift up (e.g. pass false if wheels are slipping)</param>
	public void Update(float deltaTime, float currentRPM, float forwardInput, bool canShiftUp)
	{
		// Update current gear and calculate clutch friction
		if (Mode == TransmissionMode.Auto)
		{
			// Switch gears based on rpm
			int oldGear = _currentGear;
			if (_currentGear == 0 // In neutral
				|| forwardInput * (float)_currentGear < 0.0f) // Changing between forward / reverse
			{
				// Switch to first gear or reverse depending on input
				_currentGear = forwardInput > 0.0f ? 1 : (forwardInput < 0.0f ? -1 : 0);
			}
			else if (_gearSwitchLatencyTimeLeft == 0.0f) // If not in the timout after switching gears
			{
				if (canShiftUp && currentRPM > ShiftUpRPM)
				{
					if (_currentGear < 0)
					{
						// Shift up, reverse
						if (_currentGear > -(int)ReverseGearRatios.Count)
							_currentGear--;
					}
					else
					{
						// Shift up, forward
						if (_currentGear < (int)GearRatios.Count)
							_currentGear++;
					}
				}
				else if (currentRPM < ShiftDownRPM)
				{
					if (_currentGear < 0)
					{
						// Shift down, reverse
						int maxGear = forwardInput != 0.0f ? -1 : 0;
						if (_currentGear < maxGear)
							_currentGear++;
					}
					else
					{
						// Shift down, forward
						int minGear = forwardInput != 0.0f ? 1 : 0;
						if (_currentGear > minGear)
							_currentGear--;
					}
				}
			}

			if (oldGear != _currentGear)
			{
				// We've shifted gear, start switch countdown
				_gearSwitchTimeLeft = oldGear != 0 ? SwitchTime : 0.0f;
				_clutchReleaseTimeLeft = ClutchReleaseTime;
				_gearSwitchLatencyTimeLeft = SwitchLatency;
				_clutchFriction = 0.0f;
			}
			else if (_gearSwitchTimeLeft > 0.0f)
			{
				// If still switching gears, count down
				_gearSwitchTimeLeft = (0.0f < (_gearSwitchTimeLeft - deltaTime) ? (_gearSwitchTimeLeft - deltaTime) : 0.0f);
				_clutchFriction = 0.0f;
			}
			else if (_clutchReleaseTimeLeft > 0.0f)
			{
				// After switching the gears we slowly release the clutch
				_clutchReleaseTimeLeft = (0.0f < (_clutchReleaseTimeLeft - deltaTime) ? (_clutchReleaseTimeLeft - deltaTime) : 0.0f);
				_clutchFriction = 1.0f - _clutchReleaseTimeLeft / ClutchReleaseTime;
			}
			else
			{
				// Clutch has full friction
				_clutchFriction = 1.0f;

				// Count down switch latency
				_gearSwitchLatencyTimeLeft = (0.0f < (_gearSwitchLatencyTimeLeft - deltaTime) ? (_gearSwitchLatencyTimeLeft - deltaTime) : 0.0f);
			}
		}
	}

	/// <summary>Current gear, -1 = reverse, 0 = neutral, 1 = 1st gear etc.</summary>
	public int CurrentGear => _currentGear;

	/// <summary>Value between 0 and 1 indicating how much friction the clutch gives (0 = no friction, 1 = full friction)</summary>
	public float ClutchFriction => _clutchFriction;

	/// <summary>If the auto box is currently switching gears</summary>
	public bool IsSwitchingGear => _gearSwitchTimeLeft > 0.0f;

	/// <summary>Return the transmission ratio based on the current gear (ratio between engine and differential)</summary>
	public float GetCurrentRatio()
	{
		if (_currentGear < 0)
			return ReverseGearRatios[-_currentGear - 1];
		else if (_currentGear == 0)
			return 0.0f;
		else
			return GearRatios[_currentGear - 1];
	}

	/// <summary>Only allow sleeping when the transmission is idle</summary>
	public bool AllowSleep() => _gearSwitchTimeLeft <= 0.0f && _clutchReleaseTimeLeft <= 0.0f && _gearSwitchLatencyTimeLeft <= 0.0f;

	/// <summary>Saving state for replay</summary>
	public void SaveState(StateRecorder stream)
	{
		stream.Write(_currentGear);
		stream.Write(_clutchFriction);
		stream.Write(_gearSwitchTimeLeft);
		stream.Write(_clutchReleaseTimeLeft);
		stream.Write(_gearSwitchLatencyTimeLeft);
	}

	public void RestoreState(StateRecorder stream)
	{
		stream.Read(ref _currentGear);
		stream.Read(ref _clutchFriction);
		stream.Read(ref _gearSwitchTimeLeft);
		stream.Read(ref _clutchReleaseTimeLeft);
		stream.Read(ref _gearSwitchLatencyTimeLeft);
	}

	/// <summary>Current gear, -1 = reverse, 0 = neutral, 1 = 1st gear etc.</summary>
	private int _currentGear = 0;

	/// <summary>Value between 0 and 1 indicating how much friction the clutch gives (0 = no friction, 1 = full friction)</summary>
	private float _clutchFriction = 1.0f;

	/// <summary>When switching gears this will be &gt; 0 and will cause the engine to not provide any torque to the wheels for a short time (used for automatic gear switching only)</summary>
	private float _gearSwitchTimeLeft = 0.0f;

	/// <summary>After switching gears this will be &gt; 0 and will cause the clutch friction to go from 0 to 1 (used for automatic gear switching only)</summary>
	private float _clutchReleaseTimeLeft = 0.0f;

	/// <summary>After releasing the clutch this will be &gt; 0 and will prevent another gear switch (used for automatic gear switching only)</summary>
	private float _gearSwitchLatencyTimeLeft = 0.0f;
}
