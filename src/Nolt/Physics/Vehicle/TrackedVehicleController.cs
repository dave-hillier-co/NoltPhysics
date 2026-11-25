// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// class PhysicsSystem;

/// <summary>
/// WheelSettings object specifically for TrackedVehicleController
/// </summary>
public class WheelSettingsTV : WheelSettings
{
	// See: WheelSettings
	public override void SaveBinaryState(StreamOut inStream)
	{
		base.SaveBinaryState(inStream);

		inStream.Write(mLongitudinalFriction);
		inStream.Write(mLateralFriction);
	}

	public override void RestoreBinaryState(StreamIn inStream)
	{
		base.RestoreBinaryState(inStream);

		inStream.Read(ref mLongitudinalFriction);
		inStream.Read(ref mLateralFriction);
	}

	/// <summary>
	/// Friction in forward direction of tire
	/// </summary>
	[Serialize(0)]
	public float mLongitudinalFriction = 4.0f;

	/// <summary>
	/// Friction in sideways direction of tire
	/// </summary>
	[Serialize(1)]
	public float mLateralFriction = 2.0f;
}

/// <summary>
/// Wheel object specifically for TrackedVehicleController
/// </summary>
public class WheelTV : Wheel
{
	/// <summary>
	/// Constructor
	/// </summary>
	public WheelTV(WheelSettingsTV inSettings) : base(inSettings)
	{
	}

	/// <summary>
	/// Override GetSettings and cast to the correct class
	/// </summary>
	public WheelSettingsTV GetSettings()
	{
		return (WheelSettingsTV)mSettings;
	}

	/// <summary>
	/// Update the angular velocity of the wheel based on the angular velocity of the track
	/// </summary>
	public void CalculateAngularVelocity(VehicleConstraint inConstraint)
	{
		WheelSettingsTV settings = GetSettings();
		Wheels wheels = inConstraint.GetWheels();
		VehicleTrack track = ((TrackedVehicleController)inConstraint.GetController()).GetTracks()[mTrackIndex];

		// Calculate angular velocity of this wheel
		mAngularVelocity = track.mAngularVelocity * wheels[(int)track.mDrivenWheel].GetSettings().mRadius / settings.mRadius;
	}

	/// <summary>
	/// Update the wheel rotation based on the current angular velocity
	/// </summary>
	public void Update(uint inWheelIndex, float inDeltaTime, VehicleConstraint inConstraint)
	{
		CalculateAngularVelocity(inConstraint);

		// Update rotation of wheel
		mAngle = (mAngle + mAngularVelocity * inDeltaTime) % (2.0f * JPH_PI);

		// Reset brake impulse, will be set during post collision again
		mBrakeImpulse = 0.0f;

		if (mContactBody != null)
		{
			// Friction at the point of this wheel between track and floor
			WheelSettingsTV settings = GetSettings();
			var combine_friction = inConstraint.GetCombineFriction();
			mCombinedLongitudinalFriction = settings.mLongitudinalFriction;
			mCombinedLateralFriction = settings.mLateralFriction;
			combine_friction(inWheelIndex, ref mCombinedLongitudinalFriction, ref mCombinedLateralFriction, mContactBody, in mContactSubShapeID);
		}
		else
		{
			// No collision
			mCombinedLongitudinalFriction = mCombinedLateralFriction = 0.0f;
		}
	}

	/// <summary>
	/// Index in mTracks to which this wheel is attached (calculated on initialization)
	/// </summary>
	public int mTrackIndex = -1;

	/// <summary>
	/// Combined friction coefficient in longitudinal direction (combines terrain and track)
	/// </summary>
	public float mCombinedLongitudinalFriction = 0.0f;

	/// <summary>
	/// Combined friction coefficient in lateral direction (combines terrain and track)
	/// </summary>
	public float mCombinedLateralFriction = 0.0f;

	/// <summary>
	/// Amount of impulse that the brakes can apply to the floor (excluding friction), spread out from brake impulse applied on track
	/// </summary>
	public float mBrakeImpulse = 0.0f;
}

/// <summary>
/// Settings of a vehicle with tank tracks
///
/// Default settings are based around what I could find about the M1 Abrams tank.
/// Note to avoid issues with very heavy objects vs very light objects the mass of the tank should be a lot lower (say 10x) than that of a real tank. That means that the engine/brake torque is also 10x less.
/// </summary>
public class TrackedVehicleControllerSettings : VehicleControllerSettings
{
	// Constructor
	public TrackedVehicleControllerSettings()
	{
		// Numbers guestimated from: https://en.wikipedia.org/wiki/M1_Abrams
		mEngine.mMinRPM = 500.0f;
		mEngine.mMaxRPM = 4000.0f;
		mEngine.mMaxTorque = 500.0f; // Note actual torque for M1 is around 5000 but we need a reduced mass in order to keep the simulation sane

		mTransmission.mShiftDownRPM = 1000.0f;
		mTransmission.mShiftUpRPM = 3500.0f;
		mTransmission.mGearRatios = [4.0f, 3.0f, 2.0f, 1.0f];
		mTransmission.mReverseGearRatios = [-4.0f, -3.0f];

		for (int i = 0; i < mTracks.Length; ++i)
			mTracks[i] = new VehicleTrackSettings();
	}

	// See: VehicleControllerSettings
	public override VehicleController ConstructController(VehicleConstraint inConstraint)
	{
		return new TrackedVehicleController(this, inConstraint);
	}

	public override void SaveBinaryState(StreamOut inStream)
	{
		mEngine.SaveBinaryState(inStream);

		mTransmission.SaveBinaryState(inStream);

		foreach (VehicleTrackSettings t in mTracks)
			t.SaveBinaryState(inStream);
	}

	public override void RestoreBinaryState(StreamIn inStream)
	{
		mEngine.RestoreBinaryState(inStream);

		mTransmission.RestoreBinaryState(inStream);

		foreach (VehicleTrackSettings t in mTracks)
			t.RestoreBinaryState(inStream);
	}

	/// <summary>
	/// The properties of the engine
	/// </summary>
	[SerializeInstance]
	[Serialize(0)]
	public VehicleEngineSettings mEngine = new VehicleEngineSettings();

	/// <summary>
	/// The properties of the transmission (aka gear box)
	/// </summary>
	[SerializeInstance]
	[Serialize(1)]
	public VehicleTransmissionSettings mTransmission = new VehicleTransmissionSettings();

	/// <summary>
	/// List of tracks and their properties
	/// </summary>
	[SerializeInstance]
	[Serialize(2)]
	public VehicleTrackSettings[] mTracks = new VehicleTrackSettings[(int)ETrackSide.Num];
}

/// <summary>
/// Runtime controller class for vehicle with tank tracks
/// </summary>
public class TrackedVehicleController : VehicleController
{
	/// <summary>
	/// Constructor
	/// </summary>
	public TrackedVehicleController(TrackedVehicleControllerSettings inSettings, VehicleConstraint inConstraint) : base(inConstraint)
	{
		mTracks = new VehicleTrack[(int)ETrackSide.Num];
		for (int i = 0; i < mTracks.Length; ++i)
			mTracks[i] = new VehicleTrack();

		// Copy engine settings
		// static_cast<VehicleEngineSettings &>(mEngine) = inSettings.mEngine;
		mEngine.mMaxTorque = inSettings.mEngine.mMaxTorque;
		mEngine.mMinRPM = inSettings.mEngine.mMinRPM;
		mEngine.mMaxRPM = inSettings.mEngine.mMaxRPM;
		mEngine.mNormalizedTorque = new LinearCurve { mPoints = new List<LinearCurve.Point>(inSettings.mEngine.mNormalizedTorque.mPoints) };
		mEngine.mInertia = inSettings.mEngine.mInertia;
		mEngine.mAngularDamping = inSettings.mEngine.mAngularDamping;
		JPH.Assert(inSettings.mEngine.mMinRPM >= 0.0f);
		JPH.Assert(inSettings.mEngine.mMinRPM <= inSettings.mEngine.mMaxRPM);
		mEngine.SetCurrentRPM(mEngine.mMinRPM);

		// Copy transmission settings
		// static_cast<VehicleTransmissionSettings &>(mTransmission) = inSettings.mTransmission;
		mTransmission.mMode = inSettings.mTransmission.mMode;
		mTransmission.mGearRatios = new List<float>(inSettings.mTransmission.mGearRatios);
		mTransmission.mReverseGearRatios = new List<float>(inSettings.mTransmission.mReverseGearRatios);
		mTransmission.mSwitchTime = inSettings.mTransmission.mSwitchTime;
		mTransmission.mClutchReleaseTime = inSettings.mTransmission.mClutchReleaseTime;
		mTransmission.mSwitchLatency = inSettings.mTransmission.mSwitchLatency;
		mTransmission.mShiftUpRPM = inSettings.mTransmission.mShiftUpRPM;
		mTransmission.mShiftDownRPM = inSettings.mTransmission.mShiftDownRPM;
		mTransmission.mClutchStrength = inSettings.mTransmission.mClutchStrength;
#if JPH_ENABLE_ASSERTS
		foreach (float r in inSettings.mTransmission.mGearRatios)
			JPH.Assert(r > 0.0f);
		foreach (float r in inSettings.mTransmission.mReverseGearRatios)
			JPH.Assert(r < 0.0f);
#endif // JPH_ENABLE_ASSERTS
		JPH.Assert(inSettings.mTransmission.mSwitchTime >= 0.0f);
		JPH.Assert(inSettings.mTransmission.mShiftDownRPM > 0.0f);
		JPH.Assert(inSettings.mTransmission.mMode != ETransmissionMode.Auto || inSettings.mTransmission.mShiftUpRPM < inSettings.mEngine.mMaxRPM);
		JPH.Assert(inSettings.mTransmission.mShiftUpRPM > inSettings.mTransmission.mShiftDownRPM);

		// Copy track settings
		for (uint i = 0; i < mTracks.Length; ++i)
		{
			VehicleTrackSettings d = inSettings.mTracks[i];
			// static_cast<VehicleTrackSettings &>(mTracks[i]) = d;
			mTracks[i].mDrivenWheel = d.mDrivenWheel;
			mTracks[i].mWheels = new List<uint>(d.mWheels);
			mTracks[i].mInertia = d.mInertia;
			mTracks[i].mAngularDamping = d.mAngularDamping;
			mTracks[i].mMaxBrakeTorque = d.mMaxBrakeTorque;
			mTracks[i].mDifferentialRatio = d.mDifferentialRatio;
			JPH.Assert(d.mInertia >= 0.0f);
			JPH.Assert(d.mAngularDamping >= 0.0f);
			JPH.Assert(d.mMaxBrakeTorque >= 0.0f);
			JPH.Assert(d.mDifferentialRatio > 0.0f);
		}
	}

	/// <summary>
	/// Set input from driver
	/// @param inForward Value between -1 and 1 for auto transmission and value between 0 and 1 indicating desired driving direction and amount the gas pedal is pressed
	/// @param inLeftRatio Value between -1 and 1 indicating an extra multiplier to the rotation rate of the left track (used for steering)
	/// @param inRightRatio Value between -1 and 1 indicating an extra multiplier to the rotation rate of the right track (used for steering)
	/// @param inBrake Value between 0 and 1 indicating how strong the brake pedal is pressed
	/// </summary>
	public void SetDriverInput(float inForward, float inLeftRatio, float inRightRatio, float inBrake)
	{
		JPH.Assert(inLeftRatio != 0.0f && inRightRatio != 0.0f);
		mForwardInput = inForward;
		mLeftRatio = inLeftRatio;
		mRightRatio = inRightRatio;
		mBrakeInput = inBrake;
	}

	/// <summary>
	/// Value between -1 and 1 for auto transmission and value between 0 and 1 indicating desired driving direction and amount the gas pedal is pressed
	/// </summary>
	public void SetForwardInput(float inForward)
	{
		mForwardInput = inForward;
	}

	public float GetForwardInput()
	{
		return mForwardInput;
	}

	/// <summary>
	/// Value between -1 and 1 indicating an extra multiplier to the rotation rate of the left track (used for steering)
	/// </summary>
	public void SetLeftRatio(float inLeftRatio)
	{
		JPH.Assert(inLeftRatio != 0.0f);
		mLeftRatio = inLeftRatio;
	}

	public float GetLeftRatio()
	{
		return mLeftRatio;
	}

	/// <summary>
	/// Value between -1 and 1 indicating an extra multiplier to the rotation rate of the right track (used for steering)
	/// </summary>
	public void SetRightRatio(float inRightRatio)
	{
		JPH.Assert(inRightRatio != 0.0f);
		mRightRatio = inRightRatio;
	}

	public float GetRightRatio()
	{
		return mRightRatio;
	}

	/// <summary>
	/// Value between 0 and 1 indicating how strong the brake pedal is pressed
	/// </summary>
	public void SetBrakeInput(float inBrake)
	{
		mBrakeInput = inBrake;
	}

	public float GetBrakeInput()
	{
		return mBrakeInput;
	}

	// Get current engine state
	// const VehicleEngine GetEngine() const { return mEngine; }

	/// <summary>
	/// Get current engine state (writable interface, allows you to make changes to the configuration which will take effect the next time step)
	/// </summary>
	public VehicleEngine GetEngine()
	{
		return mEngine;
	}

	// Get current transmission state
	// const VehicleTransmission GetTransmission() const { return mTransmission; }

	/// <summary>
	/// Get current transmission state (writable interface, allows you to make changes to the configuration which will take effect the next time step)
	/// </summary>
	public VehicleTransmission GetTransmission()
	{
		return mTransmission;
	}

	// Get the tracks this vehicle has
	// const VehicleTracks GetTracks() const { return mTracks; }

	/// <summary>
	/// Get the tracks this vehicle has (writable interface, allows you to make changes to the configuration which will take effect the next time step)
	/// </summary>
	public VehicleTracks GetTracks()
	{
		return mTracks;
	}

#if JPH_DEBUG_RENDERER
	/// <summary>
	/// Debug drawing of RPM meter
	/// </summary>
	public void SetRPMMeter(Vec3Arg inPosition, float inSize)
	{
		mRPMMeterPosition = inPosition;
		mRPMMeterSize = inSize;
	}
#endif // JPH_DEBUG_RENDERER

	// See: VehicleController
	public override VehicleControllerSettings GetSettings()
	{
		TrackedVehicleControllerSettings settings = new TrackedVehicleControllerSettings();
		settings.mEngine = new VehicleEngineSettings(mEngine);
		settings.mTransmission = new VehicleTransmissionSettings(mTransmission);
		for (int i = 0; i < mTracks.Length; ++i)
			settings.mTracks[i] = new VehicleTrackSettings(mTracks[i]);
		return settings;
	}

	/// <summary>
	/// Synchronize angular velocities of left and right tracks according to their ratios
	/// </summary>
	protected void SyncLeftRightTracks()
	{
		// Apply left to right ratio according to track inertias
		VehicleTrack tl = mTracks[(int)ETrackSide.Left];
		VehicleTrack tr = mTracks[(int)ETrackSide.Right];

		if (mLeftRatio * mRightRatio > 0.0f)
		{
			// Solve: (tl.mAngularVelocity + dl) / (tr.mAngularVelocity + dr) = mLeftRatio / mRightRatio and dl * tr.mInertia = -dr * tl.mInertia, where dl/dr are the delta angular velocities for left and right tracks
			float impulse = (mLeftRatio * tr.mAngularVelocity - mRightRatio * tl.mAngularVelocity) / (mLeftRatio * tr.mInertia + mRightRatio * tl.mInertia);
			tl.mAngularVelocity += impulse * tl.mInertia;
			tr.mAngularVelocity -= impulse * tr.mInertia;
		}
		else
		{
			// Solve: (tl.mAngularVelocity + dl) / (tr.mAngularVelocity + dr) = mLeftRatio / mRightRatio and dl * tr.mInertia = dr * tl.mInertia, where dl/dr are the delta angular velocities for left and right tracks
			float impulse = (mLeftRatio * tr.mAngularVelocity - mRightRatio * tl.mAngularVelocity) / (mRightRatio * tl.mInertia - mLeftRatio * tr.mInertia);
			tl.mAngularVelocity += impulse * tl.mInertia;
			tr.mAngularVelocity += impulse * tr.mInertia;
		}
	}

	// See: VehicleController
	internal override Wheel ConstructWheel(WheelSettings inSettings)
	{
		JPH.Assert(inSettings is WheelSettingsTV);
		return new WheelTV((WheelSettingsTV)inSettings);
	}

	// See: VehicleController
	internal override bool AllowSleep()
	{
		return mForwardInput == 0.0f                                // No user input
			&& mTransmission.AllowSleep()                           // Transmission is not shifting
			&& mEngine.AllowSleep();                                // Engine is idling
	}

	// See: VehicleController
	internal override void PreCollide(float inDeltaTime, PhysicsSystem inPhysicsSystem)
	{
		Wheels wheels = mConstraint.GetWheels();

		// Fill in track index
		for (size_t t = 0; t < (nuint)mTracks.Length; ++t)
			foreach (uint w in mTracks[t].mWheels)
				((WheelTV)wheels[(int)w]).mTrackIndex = (int)(uint)t;

		// Angular damping: dw/dt = -c * w
		// Solution: w(t) = w(0) * e^(-c * t) or w2 = w1 * e^(-c * dt)
		// Taylor expansion of e^(-c * dt) = 1 - c * dt + ...
		// Since dt is usually in the order of 1/60 and c is a low number too this approximation is good enough
		foreach (VehicleTrack t in mTracks)
			t.mAngularVelocity *= (0.0f < (1.0f - t.mAngularDamping * inDeltaTime) ? (1.0f - t.mAngularDamping * inDeltaTime) : 0.0f);
	}

	// See: VehicleController
	internal override void PostCollide(float inDeltaTime, PhysicsSystem inPhysicsSystem)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("PostCollide");
#endif

		Wheels wheels = mConstraint.GetWheels();

		// Update wheel angle, do this before applying torque to the wheels (as friction will slow them down again)
		for (uint wheel_index = 0, num_wheels = (uint)wheels.Count; wheel_index < num_wheels; ++wheel_index)
		{
			WheelTV w = (WheelTV)wheels[(int)wheel_index];
			w.Update(wheel_index, inDeltaTime, mConstraint);
		}

		// First calculate engine speed based on speed of all wheels
		bool can_engine_apply_torque = false;
		if (mTransmission.GetCurrentGear() != 0 && mTransmission.GetClutchFriction() > 1.0e-3f)
		{
			float current_transmission_ratio = mTransmission.GetCurrentRatio();
			bool forward = current_transmission_ratio >= 0.0f;
			float fastest_wheel_speed = forward? -FLT_MAX : FLT_MAX;
			foreach (VehicleTrack t in mTracks)
			{
				if (forward)
					fastest_wheel_speed = (fastest_wheel_speed < t.mAngularVelocity * t.mDifferentialRatio ? t.mAngularVelocity * t.mDifferentialRatio : fastest_wheel_speed);
				else
					fastest_wheel_speed = (t.mAngularVelocity * t.mDifferentialRatio < fastest_wheel_speed ? t.mAngularVelocity * t.mDifferentialRatio : fastest_wheel_speed);
				foreach (uint w in t.mWheels)
					if (wheels[(int)w].HasContact())
					{
						can_engine_apply_torque = true;
						break;
					}
			}

			// Update RPM only if the tracks are connected to the engine
			if (fastest_wheel_speed > -FLT_MAX && fastest_wheel_speed < FLT_MAX)
				mEngine.SetCurrentRPM(fastest_wheel_speed * mTransmission.GetCurrentRatio() * VehicleEngine.cAngularVelocityToRPM);
		}
		else
		{
			// Update engine with damping
			mEngine.ApplyDamping(inDeltaTime);

			// In auto transmission mode, don't accelerate the engine when switching gears
			float forward_input = mTransmission.mMode == ETransmissionMode.Manual? MathF.Abs(mForwardInput) : 0.0f;

			// Engine not connected to wheels, update RPM based on engine inertia alone
			mEngine.ApplyTorque(mEngine.GetTorque(forward_input), inDeltaTime);
		}

		// Update transmission
		// Note: only allow switching gears up when the tracks are rolling in the same direction
		mTransmission.Update(inDeltaTime, mEngine.GetCurrentRPM(), mForwardInput, mLeftRatio * mRightRatio > 0.0f && can_engine_apply_torque);

		// Calculate the amount of torque the transmission gives to the differentials
		float transmission_ratio = mTransmission.GetCurrentRatio();
		float transmission_torque = mTransmission.GetClutchFriction() * transmission_ratio * mEngine.GetTorque(MathF.Abs(mForwardInput));
		if (transmission_torque != 0.0f)
		{
			// Apply the transmission torque to the wheels
			for (uint i = 0; i < mTracks.Length; ++i)
			{
				VehicleTrack t = mTracks[i];

				// Get wheel rotation ratio for this track
				float ratio = i == 0? mLeftRatio : mRightRatio;

				// Calculate the max angular velocity of the driven wheel of the track given current engine RPM
				// Note this adds 0.1% slop to avoid numerical accuracy issues
				float track_max_angular_velocity = mEngine.GetCurrentRPM() / (transmission_ratio * t.mDifferentialRatio * ratio * VehicleEngine.cAngularVelocityToRPM) * 1.001f;

				// Calculate torque on the driven wheel
				float differential_torque = t.mDifferentialRatio * ratio * transmission_torque;

				// Apply torque to driven wheel
				if (t.mAngularVelocity * track_max_angular_velocity < 0.0f || MathF.Abs(t.mAngularVelocity) < MathF.Abs(track_max_angular_velocity))
					t.mAngularVelocity += differential_torque * inDeltaTime / t.mInertia;
			}
		}

		// Ensure that we have the correct ratio between the two tracks
		SyncLeftRightTracks();

		// Braking
		foreach (VehicleTrack t in mTracks)
		{
			// Calculate brake torque
			float brake_torque = mBrakeInput * t.mMaxBrakeTorque;
			if (brake_torque > 0.0f)
			{
				// Calculate how much torque is needed to stop the track from rotating in this time step
				float brake_torque_to_lock_track = MathF.Abs(t.mAngularVelocity) * t.mInertia / inDeltaTime;
				if (brake_torque > brake_torque_to_lock_track)
				{
					// Wheels are locked
					t.mAngularVelocity = 0.0f;
					brake_torque -= brake_torque_to_lock_track;
				}
				else
				{
					// Slow down the track
					t.mAngularVelocity -= Sign(t.mAngularVelocity) * brake_torque * inDeltaTime / t.mInertia;
				}
			}

			if (brake_torque > 0.0f)
			{
				// Sum the radius of all wheels touching the floor
				float total_radius = 0.0f;
				foreach (uint wheel_index in t.mWheels)
				{
					WheelTV w = (WheelTV)wheels[(int)wheel_index];

					if (w.HasContact())
						total_radius += w.GetSettings().mRadius;
				}

				if (total_radius > 0.0f)
				{
					brake_torque /= total_radius;
					foreach (uint wheel_index in t.mWheels)
					{
						WheelTV w = (WheelTV)wheels[(int)wheel_index];
						if (w.HasContact())
						{
							// Impulse: p = F * dt = Torque / Wheel_Radius * dt, Torque = Total_Torque * Wheel_Radius / Summed_Radius => p = Total_Torque * dt / Summed_Radius
							w.mBrakeImpulse = brake_torque * inDeltaTime;
						}
					}
				}
			}
		}

		// Update wheel angular velocity based on that of the track
		foreach (Wheel w_base in wheels)
		{
			WheelTV w = (WheelTV)w_base;
			w.CalculateAngularVelocity(mConstraint);
		}
	}

	// See: VehicleController
	internal override bool SolveLongitudinalAndLateralConstraints(float inDeltaTime)
	{
		bool impulse = false;

		foreach (Wheel w_base in mConstraint.GetWheels())
			if (w_base.HasContact())
			{
				WheelTV w = (WheelTV)w_base;
				WheelSettingsTV settings = w.GetSettings();
				VehicleTrack track = mTracks[w.mTrackIndex];

				// Calculate max impulse that we can apply on the ground
				float max_longitudinal_friction_impulse = w.mCombinedLongitudinalFriction * w.GetSuspensionLambda();

				// Calculate relative velocity between wheel contact point and floor in longitudinal direction
				Vec3 relative_velocity = mConstraint.GetVehicleBody().GetPointVelocity(w.GetContactPosition()) - w.GetContactPointVelocity();
				float relative_longitudinal_velocity = relative_velocity.Dot(w.GetContactLongitudinal());

				// Calculate brake force to apply
				float min_longitudinal_impulse, max_longitudinal_impulse;
				if (w.mBrakeImpulse != 0.0f)
				{
					// Limit brake force by max tire friction
					float brake_impulse = (max_longitudinal_friction_impulse < w.mBrakeImpulse ? max_longitudinal_friction_impulse : w.mBrakeImpulse);

					// Check which direction the brakes should be applied (we don't want to apply an impulse that would accelerate the vehicle)
					if (relative_longitudinal_velocity >= 0.0f)
					{
						min_longitudinal_impulse = -brake_impulse;
						max_longitudinal_impulse = 0.0f;
					}
					else
					{
						min_longitudinal_impulse = 0.0f;
						max_longitudinal_impulse = brake_impulse;
					}

					// Longitudinal impulse, note that we assume that once the wheels are locked that the brakes have more than enough torque to keep the wheels locked so we exclude any rotation deltas
					impulse |= w.SolveLongitudinalConstraintPart(mConstraint, min_longitudinal_impulse, max_longitudinal_impulse);
				}
				else
				{
					// Assume we want to apply an angular impulse that makes the delta velocity between track and ground zero in one time step, calculate the amount of linear impulse needed to do that
					float desired_angular_velocity = relative_longitudinal_velocity / settings.mRadius;
					float linear_impulse = (track.mAngularVelocity - desired_angular_velocity) * track.mInertia / settings.mRadius;

					// Limit the impulse by max track friction
					float prev_lambda = w.GetLongitudinalLambda();
					min_longitudinal_impulse = max_longitudinal_impulse = Clamp(prev_lambda + linear_impulse, -max_longitudinal_friction_impulse, max_longitudinal_friction_impulse);

					// Longitudinal impulse
					impulse |= w.SolveLongitudinalConstraintPart(mConstraint, min_longitudinal_impulse, max_longitudinal_impulse);

					// Update the angular velocity of the track according to the lambda that was applied
					track.mAngularVelocity -= (w.GetLongitudinalLambda() - prev_lambda) * settings.mRadius / track.mInertia;
					SyncLeftRightTracks();
				}
			}

		foreach (Wheel w_base in mConstraint.GetWheels())
			if (w_base.HasContact())
			{
				WheelTV w = (WheelTV)w_base;

				// Update angular velocity of wheel for the next iteration
				w.CalculateAngularVelocity(mConstraint);

				// Lateral friction
				float max_lateral_friction_impulse = w.mCombinedLateralFriction * w.GetSuspensionLambda();
				impulse |= w.SolveLateralConstraintPart(mConstraint, -max_lateral_friction_impulse, max_lateral_friction_impulse);
			}

		return impulse;
	}

	// See: VehicleController
	internal override void SaveState(StateRecorder inStream)
	{
		inStream.Write(mForwardInput);
		inStream.Write(mLeftRatio);
		inStream.Write(mRightRatio);
		inStream.Write(mBrakeInput);

		mEngine.SaveState(inStream);
		mTransmission.SaveState(inStream);

		foreach (VehicleTrack t in mTracks)
			t.SaveState(inStream);
	}

	// See: VehicleController
	internal override void RestoreState(StateRecorder inStream)
	{
		inStream.Read(ref mForwardInput);
		inStream.Read(ref mLeftRatio);
		inStream.Read(ref mRightRatio);
		inStream.Read(ref mBrakeInput);

		mEngine.RestoreState(inStream);
		mTransmission.RestoreState(inStream);

		foreach (VehicleTrack t in mTracks)
			t.RestoreState(inStream);
	}

#if JPH_DEBUG_RENDERER
	// See: VehicleController
	internal override void Draw(DebugRenderer inRenderer)
	{
		float constraint_size = mConstraint.GetDrawConstraintSize();

		// Draw RPM
		Body body = mConstraint.GetVehicleBody();
		Vec3 rpm_meter_up = body.GetRotation() * mConstraint.GetLocalUp();
		RVec3 rpm_meter_pos = body.GetPosition() + body.GetRotation() * mRPMMeterPosition;
		Vec3 rpm_meter_fwd = body.GetRotation() * mConstraint.GetLocalForward();
		mEngine.DrawRPM(inRenderer, rpm_meter_pos, rpm_meter_fwd, rpm_meter_up, mRPMMeterSize, mTransmission.mShiftDownRPM, mTransmission.mShiftUpRPM);

		// Draw current vehicle state
		string status = StringFormat("Forward: %.1f, LRatio: %.1f, RRatio: %.1f, Brake: %.1f\n" +
									 "Gear: %d, Clutch: %.1f, EngineRPM: %.0f, V: %.1f km/h",
									 (double)mForwardInput, (double)mLeftRatio, (double)mRightRatio, (double)mBrakeInput,
									 mTransmission.GetCurrentGear(), (double)mTransmission.GetClutchFriction(), (double)mEngine.GetCurrentRPM(), (double)body.GetLinearVelocity().Length() * 3.6);
		inRenderer.DrawText3D(body.GetPosition(), status, Color.sWhite, constraint_size);

		foreach (VehicleTrack t in mTracks)
		{
			WheelTV w = (WheelTV)mConstraint.GetWheels()[(int)t.mDrivenWheel];
			WheelSettings settings = w.GetSettings();

			// Calculate where the suspension attaches to the body in world space
			RVec3 ws_position = body.GetCenterOfMassPosition() + body.GetRotation() * (settings.mPosition - body.GetShape().GetCenterOfMass());

			DebugRenderer.sInstance.DrawText3D(ws_position, StringFormat("W: %.1f", (double)t.mAngularVelocity), Color.sWhite, constraint_size);
		}

		RMat44 body_transform = body.GetWorldTransform();

		foreach (Wheel w_base in mConstraint.GetWheels())
		{
			WheelTV w = (WheelTV)w_base;
			WheelSettings settings = w.GetSettings();

			// Calculate where the suspension attaches to the body in world space
			RVec3 ws_position = body_transform * settings.mPosition;
			Vec3 ws_direction = body_transform.Multiply3x3(settings.mSuspensionDirection);

			// Draw suspension
			RVec3 min_suspension_pos = ws_position + ws_direction * settings.mSuspensionMinLength;
			RVec3 max_suspension_pos = ws_position + ws_direction * settings.mSuspensionMaxLength;
			inRenderer.DrawLine(ws_position, min_suspension_pos, Color.sRed);
			inRenderer.DrawLine(min_suspension_pos, max_suspension_pos, Color.sGreen);

			// Draw current length
			RVec3 wheel_pos = ws_position + ws_direction * w.GetSuspensionLength();
			inRenderer.DrawMarker(wheel_pos, w.GetSuspensionLength() < settings.mSuspensionMinLength ? Color.sRed : Color.sGreen, constraint_size);

			// Draw wheel basis
			Vec3 wheel_forward, wheel_up, wheel_right;
			mConstraint.GetWheelLocalBasis(w, out wheel_forward, out wheel_up, out wheel_right);
			wheel_forward = body_transform.Multiply3x3(wheel_forward);
			wheel_up = body_transform.Multiply3x3(wheel_up);
			wheel_right = body_transform.Multiply3x3(wheel_right);
			Vec3 steering_axis = body_transform.Multiply3x3(settings.mSteeringAxis);
			inRenderer.DrawLine(wheel_pos, wheel_pos + wheel_forward, Color.sRed);
			inRenderer.DrawLine(wheel_pos, wheel_pos + wheel_up, Color.sGreen);
			inRenderer.DrawLine(wheel_pos, wheel_pos + wheel_right, Color.sBlue);
			inRenderer.DrawLine(wheel_pos, wheel_pos + steering_axis, Color.sYellow);

			// Draw wheel
			RMat44 wheel_transform = new RMat44(new Vec4(wheel_up, 0.0f), new Vec4(wheel_right, 0.0f), new Vec4(wheel_forward, 0.0f), wheel_pos);
			wheel_transform.SetRotation(wheel_transform.GetRotation() * Mat44.sRotationY(-w.GetRotationAngle()));
			inRenderer.DrawCylinder(wheel_transform, settings.mWidth * 0.5f, settings.mRadius, w.GetSuspensionLength() <= settings.mSuspensionMinLength ? Color.sRed : Color.sGreen, DebugRenderer.ECastShadow.Off, DebugRenderer.EDrawMode.Wireframe);

			if (w.HasContact())
			{
				// Draw contact
				inRenderer.DrawLine(w.GetContactPosition(), w.GetContactPosition() + w.GetContactNormal(), Color.sYellow);
				inRenderer.DrawLine(w.GetContactPosition(), w.GetContactPosition() + w.GetContactLongitudinal(), Color.sRed);
				inRenderer.DrawLine(w.GetContactPosition(), w.GetContactPosition() + w.GetContactLateral(), Color.sBlue);

				DebugRenderer.sInstance.DrawText3D(w.GetContactPosition(), StringFormat("S: %.2f", (double)w.GetSuspensionLength()), Color.sWhite, constraint_size);
			}
		}
	}
#endif // JPH_DEBUG_RENDERER

	/// <summary>
	/// Engine state of the vehicle
	/// </summary>
	protected VehicleEngine mEngine = new VehicleEngine();

	/// <summary>
	/// Transmission state of the vehicle
	/// </summary>
	protected VehicleTransmission mTransmission = new VehicleTransmission();

	/// <summary>
	/// Tracks of the vehicle
	/// </summary>
	protected VehicleTracks mTracks;

	/// <summary>
	/// Value between -1 and 1 for auto transmission and value between 0 and 1 indicating desired driving direction and amount the gas pedal is pressed
	/// </summary>
	protected float mForwardInput = 0.0f;

	/// <summary>
	/// Value between -1 and 1 indicating an extra multiplier to the rotation rate of the left track (used for steering)
	/// </summary>
	protected float mLeftRatio = 1.0f;

	/// <summary>
	/// Value between -1 and 1 indicating an extra multiplier to the rotation rate of the right track (used for steering)
	/// </summary>
	protected float mRightRatio = 1.0f;

	/// <summary>
	/// Value between 0 and 1 indicating how strong the brake pedal is pressed
	/// </summary>
	protected float mBrakeInput = 0.0f;

#if JPH_DEBUG_RENDERER
	// Debug settings

	/// <summary>
	/// Position (in local space of the body) of the RPM meter when drawing the constraint
	/// </summary>
	protected Vec3 mRPMMeterPosition = new Vec3(0, 1, 0);

	/// <summary>
	/// Size of the RPM meter when drawing the constraint
	/// </summary>
	protected float mRPMMeterSize = 0.5f;
#endif // JPH_DEBUG_RENDERER
}
