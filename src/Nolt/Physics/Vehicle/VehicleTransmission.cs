// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// How gears are shifted
/// </summary>
public enum ETransmissionMode : uint8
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

	public VehicleTransmissionSettings(VehicleTransmissionSettings inRHS)
	{
		mMode = inRHS.mMode;
		mGearRatios = new List<float>(inRHS.mGearRatios);
		mReverseGearRatios = new List<float>(inRHS.mReverseGearRatios);
		mSwitchTime = inRHS.mSwitchTime;
		mClutchReleaseTime = inRHS.mClutchReleaseTime;
		mSwitchLatency = inRHS.mSwitchLatency;
		mShiftUpRPM = inRHS.mShiftUpRPM;
		mShiftDownRPM = inRHS.mShiftDownRPM;
		mClutchStrength = inRHS.mClutchStrength;
	}

	/// <summary>
	/// Saves the contents in binary form to inStream.
	/// </summary>
	public void SaveBinaryState(StreamOut inStream)
	{
		inStream.Write(mMode);
		inStream.Write(mGearRatios);
		inStream.Write(mReverseGearRatios);
		inStream.Write(mSwitchTime);
		inStream.Write(mClutchReleaseTime);
		inStream.Write(mSwitchLatency);
		inStream.Write(mShiftUpRPM);
		inStream.Write(mShiftDownRPM);
		inStream.Write(mClutchStrength);
	}

	/// <summary>
	/// Restores the contents in binary form to inStream.
	/// </summary>
	public void RestoreBinaryState(StreamIn inStream)
	{
		inStream.Read(ref mMode);
		inStream.Read(ref mGearRatios);
		inStream.Read(ref mReverseGearRatios);
		inStream.Read(ref mSwitchTime);
		inStream.Read(ref mClutchReleaseTime);
		inStream.Read(ref mSwitchLatency);
		inStream.Read(ref mShiftUpRPM);
		inStream.Read(ref mShiftDownRPM);
		inStream.Read(ref mClutchStrength);
	}

	/// <summary>How to switch gears</summary>
	[Serialize(0)]
	public ETransmissionMode mMode = ETransmissionMode.Auto;

	/// <summary>Ratio in rotation rate between engine and gear box, first element is 1st gear, 2nd element 2nd gear etc.</summary>
	[Serialize(1)]
	public List<float> mGearRatios = [2.66f, 1.78f, 1.3f, 1.0f, 0.74f];

	/// <summary>Ratio in rotation rate between engine and gear box when driving in reverse</summary>
	[Serialize(2)]
	public List<float> mReverseGearRatios = [-2.90f];

	/// <summary>How long it takes to switch gears (s), only used in auto mode</summary>
	[Serialize(3)]
	public float mSwitchTime = 0.5f;

	/// <summary>How long it takes to release the clutch (go to full friction), only used in auto mode</summary>
	[Serialize(4)]
	public float mClutchReleaseTime = 0.3f;

	/// <summary>How long to wait after releasing the clutch before another switch is attempted (s), only used in auto mode</summary>
	[Serialize(5)]
	public float mSwitchLatency = 0.5f;

	/// <summary>If RPM of engine is bigger then this we will shift a gear up, only used in auto mode</summary>
	[Serialize(6)]
	public float mShiftUpRPM = 4000.0f;

	/// <summary>If RPM of engine is smaller then this we will shift a gear down, only used in auto mode</summary>
	[Serialize(7)]
	public float mShiftDownRPM = 2000.0f;

	/// <summary>Strength of the clutch when fully engaged. Total torque a clutch applies is Torque = ClutchStrength * (Velocity Engine - Avg Velocity Wheels At Clutch) (units: k m^2 s^-1)</summary>
	[Serialize(8)]
	public float mClutchStrength = 10.0f;
}

/// <summary>
/// Runtime data for transmission
/// </summary>
public class VehicleTransmission : VehicleTransmissionSettings
{
	/// <summary>
	/// Set input from driver regarding the transmission (only relevant when transmission is set to manual mode)
	/// @param inCurrentGear Current gear, -1 = reverse, 0 = neutral, 1 = 1st gear etc.
	/// @param inClutchFriction Value between 0 and 1 indicating how much friction the clutch gives (0 = no friction, 1 = full friction)
	/// </summary>
	public void Set(int inCurrentGear, float inClutchFriction)
	{
		mCurrentGear = inCurrentGear;
		mClutchFriction = inClutchFriction;
	}

	/// <summary>
	/// Update the current gear and clutch friction if the transmission is in auto mode
	/// @param inDeltaTime Time step delta time in s
	/// @param inCurrentRPM Current RPM for engine
	/// @param inForwardInput Hint if the user wants to drive forward (&gt; 0) or backwards (&lt; 0)
	/// @param inCanShiftUp Indicates if we want to allow the transmission to shift up (e.g. pass false if wheels are slipping)
	/// </summary>
	public void Update(float inDeltaTime, float inCurrentRPM, float inForwardInput, bool inCanShiftUp)
	{
		// Update current gear and calculate clutch friction
		if (mMode == ETransmissionMode.Auto)
		{
			// Switch gears based on rpm
			int old_gear = mCurrentGear;
			if (mCurrentGear == 0 // In neutral
				|| inForwardInput * (float)mCurrentGear < 0.0f) // Changing between forward / reverse
			{
				// Switch to first gear or reverse depending on input
				mCurrentGear = inForwardInput > 0.0f ? 1 : (inForwardInput < 0.0f ? -1 : 0);
			}
			else if (mGearSwitchLatencyTimeLeft == 0.0f) // If not in the timout after switching gears
			{
				if (inCanShiftUp && inCurrentRPM > mShiftUpRPM)
				{
					if (mCurrentGear < 0)
					{
						// Shift up, reverse
						if (mCurrentGear > -(int)mReverseGearRatios.Count)
							mCurrentGear--;
					}
					else
					{
						// Shift up, forward
						if (mCurrentGear < (int)mGearRatios.Count)
							mCurrentGear++;
					}
				}
				else if (inCurrentRPM < mShiftDownRPM)
				{
					if (mCurrentGear < 0)
					{
						// Shift down, reverse
						int max_gear = inForwardInput != 0.0f ? -1 : 0;
						if (mCurrentGear < max_gear)
							mCurrentGear++;
					}
					else
					{
						// Shift down, forward
						int min_gear = inForwardInput != 0.0f ? 1 : 0;
						if (mCurrentGear > min_gear)
							mCurrentGear--;
					}
				}
			}

			if (old_gear != mCurrentGear)
			{
				// We've shifted gear, start switch countdown
				mGearSwitchTimeLeft = old_gear != 0 ? mSwitchTime : 0.0f;
				mClutchReleaseTimeLeft = mClutchReleaseTime;
				mGearSwitchLatencyTimeLeft = mSwitchLatency;
				mClutchFriction = 0.0f;
			}
			else if (mGearSwitchTimeLeft > 0.0f)
			{
				// If still switching gears, count down
				mGearSwitchTimeLeft = (0.0f < (mGearSwitchTimeLeft - inDeltaTime) ? (mGearSwitchTimeLeft - inDeltaTime) : 0.0f);
				mClutchFriction = 0.0f;
			}
			else if (mClutchReleaseTimeLeft > 0.0f)
			{
				// After switching the gears we slowly release the clutch
				mClutchReleaseTimeLeft = (0.0f < (mClutchReleaseTimeLeft - inDeltaTime) ? (mClutchReleaseTimeLeft - inDeltaTime) : 0.0f);
				mClutchFriction = 1.0f - mClutchReleaseTimeLeft / mClutchReleaseTime;
			}
			else
			{
				// Clutch has full friction
				mClutchFriction = 1.0f;

				// Count down switch latency
				mGearSwitchLatencyTimeLeft = (0.0f < (mGearSwitchLatencyTimeLeft - inDeltaTime) ? (mGearSwitchLatencyTimeLeft - inDeltaTime) : 0.0f);
			}
		}
	}

	/// <summary>Current gear, -1 = reverse, 0 = neutral, 1 = 1st gear etc.</summary>
	public int GetCurrentGear()
	{
		return mCurrentGear;
	}

	/// <summary>Value between 0 and 1 indicating how much friction the clutch gives (0 = no friction, 1 = full friction)</summary>
	public float GetClutchFriction()
	{
		return mClutchFriction;
	}

	/// <summary>If the auto box is currently switching gears</summary>
	public bool IsSwitchingGear()
	{
		return mGearSwitchTimeLeft > 0.0f;
	}

	/// <summary>Return the transmission ratio based on the current gear (ratio between engine and differential)</summary>
	public float GetCurrentRatio()
	{
		if (mCurrentGear < 0)
			return mReverseGearRatios[-mCurrentGear - 1];
		else if (mCurrentGear == 0)
			return 0.0f;
		else
			return mGearRatios[mCurrentGear - 1];
	}

	/// <summary>Only allow sleeping when the transmission is idle</summary>
	public bool AllowSleep()
	{
		return mGearSwitchTimeLeft <= 0.0f && mClutchReleaseTimeLeft <= 0.0f && mGearSwitchLatencyTimeLeft <= 0.0f;
	}

	/// <summary>Saving state for replay</summary>
	public void SaveState(StateRecorder inStream)
	{
		inStream.Write(mCurrentGear);
		inStream.Write(mClutchFriction);
		inStream.Write(mGearSwitchTimeLeft);
		inStream.Write(mClutchReleaseTimeLeft);
		inStream.Write(mGearSwitchLatencyTimeLeft);
	}

	public void RestoreState(StateRecorder inStream)
	{
		inStream.Read(ref mCurrentGear);
		inStream.Read(ref mClutchFriction);
		inStream.Read(ref mGearSwitchTimeLeft);
		inStream.Read(ref mClutchReleaseTimeLeft);
		inStream.Read(ref mGearSwitchLatencyTimeLeft);
	}

	/// <summary>Current gear, -1 = reverse, 0 = neutral, 1 = 1st gear etc.</summary>
	private int mCurrentGear = 0;

	/// <summary>Value between 0 and 1 indicating how much friction the clutch gives (0 = no friction, 1 = full friction)</summary>
	private float mClutchFriction = 1.0f;

	/// <summary>When switching gears this will be &gt; 0 and will cause the engine to not provide any torque to the wheels for a short time (used for automatic gear switching only)</summary>
	private float mGearSwitchTimeLeft = 0.0f;

	/// <summary>After switching gears this will be &gt; 0 and will cause the clutch friction to go from 0 to 1 (used for automatic gear switching only)</summary>
	private float mClutchReleaseTimeLeft = 0.0f;

	/// <summary>After releasing the clutch this will be &gt; 0 and will prevent another gear switch (used for automatic gear switching only)</summary>
	private float mGearSwitchLatencyTimeLeft = 0.0f;
}
