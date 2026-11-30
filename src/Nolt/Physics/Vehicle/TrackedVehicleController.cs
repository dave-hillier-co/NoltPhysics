// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

// class PhysicsSystem;

/// <summary>
/// WheelSettings object specifically for TrackedVehicleController
/// </summary>
public class WheelSettingsTV : WheelSettings
{
	// See: WheelSettings
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(mLongitudinalFriction);
		stream.Write(mLateralFriction);
	}

	public override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref mLongitudinalFriction);
		stream.Read(ref mLateralFriction);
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
	public WheelTV(WheelSettingsTV settings) : base(settings)
	{
	}

	/// <summary>
	/// Override GetSettings and cast to the correct class
	/// </summary>
	public WheelSettingsTV GetSettings() => (WheelSettingsTV)mSettings;

	/// <summary>
	/// Update the angular velocity of the wheel based on the angular velocity of the track
	/// </summary>
	public void CalculateAngularVelocity(VehicleConstraint constraint)
	{
		WheelSettingsTV settings = GetSettings();
		Wheels wheels = constraint.GetWheels();
		VehicleTrack track = ((TrackedVehicleController)constraint.GetController()).GetTracks()[mTrackIndex];

		// Calculate angular velocity of this wheel
		mAngularVelocity = track.mAngularVelocity * wheels[(int)track.mDrivenWheel].GetSettings().mRadius / settings.mRadius;
	}

	/// <summary>
	/// Update the wheel rotation based on the current angular velocity
	/// </summary>
	public void Update(uint wheelIndex, float deltaTime, VehicleConstraint constraint)
	{
		CalculateAngularVelocity(constraint);

		// Update rotation of wheel
		mAngle = (mAngle + mAngularVelocity * deltaTime) % (2.0f * JPH_PI);

		// Reset brake impulse, will be set during post collision again
		mBrakeImpulse = 0.0f;

		if (mContactBody != null)
		{
			// Friction at the point of this wheel between track and floor
			WheelSettingsTV settings = GetSettings();
			var combineFriction = constraint.GetCombineFriction();
			mCombinedLongitudinalFriction = settings.mLongitudinalFriction;
			mCombinedLateralFriction = settings.mLateralFriction;
			combineFriction(wheelIndex, ref mCombinedLongitudinalFriction, ref mCombinedLateralFriction, mContactBody, in mContactSubShapeID);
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
	public override VehicleController ConstructController(VehicleConstraint constraint) => new TrackedVehicleController(this, constraint);

	public override void SaveBinaryState(StreamOut stream)
	{
		mEngine.SaveBinaryState(stream);

		mTransmission.SaveBinaryState(stream);

		foreach (VehicleTrackSettings t in mTracks)
			t.SaveBinaryState(stream);
	}

	public override void RestoreBinaryState(StreamIn stream)
	{
		mEngine.RestoreBinaryState(stream);

		mTransmission.RestoreBinaryState(stream);

		foreach (VehicleTrackSettings t in mTracks)
			t.RestoreBinaryState(stream);
	}

	/// <summary>
	/// The properties of the engine
	/// </summary>
	[SerializeInstance]
	[Serialize(0)]
	public VehicleEngineSettings mEngine = new();

	/// <summary>
	/// The properties of the transmission (aka gear box)
	/// </summary>
	[SerializeInstance]
	[Serialize(1)]
	public VehicleTransmissionSettings mTransmission = new();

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
	public TrackedVehicleController(TrackedVehicleControllerSettings settings, VehicleConstraint constraint) : base(constraint)
	{
		mTracks = new VehicleTrack[(int)ETrackSide.Num];
		for (int i = 0; i < mTracks.Length; ++i)
			mTracks[i] = new VehicleTrack();

		// Copy engine settings
		// static_cast<VehicleEngineSettings &>(mEngine) = inSettings.mEngine;
		mEngine.mMaxTorque = settings.mEngine.mMaxTorque;
		mEngine.mMinRPM = settings.mEngine.mMinRPM;
		mEngine.mMaxRPM = settings.mEngine.mMaxRPM;
		mEngine.mNormalizedTorque = new LinearCurve { mPoints = new List<LinearCurve.Point>(settings.mEngine.mNormalizedTorque.mPoints) };
		mEngine.mInertia = settings.mEngine.mInertia;
		mEngine.mAngularDamping = settings.mEngine.mAngularDamping;
		JPH.Assert(settings.mEngine.mMinRPM >= 0.0f);
		JPH.Assert(settings.mEngine.mMinRPM <= settings.mEngine.mMaxRPM);
		mEngine.SetCurrentRPM(mEngine.mMinRPM);

		// Copy transmission settings
		// static_cast<VehicleTransmissionSettings &>(mTransmission) = inSettings.mTransmission;
		mTransmission.mMode = settings.mTransmission.mMode;
		mTransmission.mGearRatios = new List<float>(settings.mTransmission.mGearRatios);
		mTransmission.mReverseGearRatios = new List<float>(settings.mTransmission.mReverseGearRatios);
		mTransmission.mSwitchTime = settings.mTransmission.mSwitchTime;
		mTransmission.mClutchReleaseTime = settings.mTransmission.mClutchReleaseTime;
		mTransmission.mSwitchLatency = settings.mTransmission.mSwitchLatency;
		mTransmission.mShiftUpRPM = settings.mTransmission.mShiftUpRPM;
		mTransmission.mShiftDownRPM = settings.mTransmission.mShiftDownRPM;
		mTransmission.mClutchStrength = settings.mTransmission.mClutchStrength;
#if JPH_ENABLE_ASSERTS
		foreach (float r in settings.mTransmission.mGearRatios)
			JPH.Assert(r > 0.0f);
		foreach (float r in settings.mTransmission.mReverseGearRatios)
			JPH.Assert(r < 0.0f);
#endif // JPH_ENABLE_ASSERTS
		JPH.Assert(settings.mTransmission.mSwitchTime >= 0.0f);
		JPH.Assert(settings.mTransmission.mShiftDownRPM > 0.0f);
		JPH.Assert(settings.mTransmission.mMode != ETransmissionMode.Auto || settings.mTransmission.mShiftUpRPM < settings.mEngine.mMaxRPM);
		JPH.Assert(settings.mTransmission.mShiftUpRPM > settings.mTransmission.mShiftDownRPM);

		// Copy track settings
		for (uint i = 0; i < mTracks.Length; ++i)
		{
			VehicleTrackSettings d = settings.mTracks[i];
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
	public void SetDriverInput(float forward, float leftRatio, float rightRatio, float brake)
	{
		JPH.Assert(leftRatio != 0.0f && rightRatio != 0.0f);
		mForwardInput = forward;
		mLeftRatio = leftRatio;
		mRightRatio = rightRatio;
		mBrakeInput = brake;
	}

	/// <summary>
	/// Value between -1 and 1 for auto transmission and value between 0 and 1 indicating desired driving direction and amount the gas pedal is pressed
	/// </summary>
	public void SetForwardInput(float forward) => mForwardInput = forward;

	public float GetForwardInput() => mForwardInput;

	/// <summary>
	/// Value between -1 and 1 indicating an extra multiplier to the rotation rate of the left track (used for steering)
	/// </summary>
	public void SetLeftRatio(float leftRatio)
	{
		JPH.Assert(leftRatio != 0.0f);
		mLeftRatio = leftRatio;
	}

	public float GetLeftRatio() => mLeftRatio;

	/// <summary>
	/// Value between -1 and 1 indicating an extra multiplier to the rotation rate of the right track (used for steering)
	/// </summary>
	public void SetRightRatio(float rightRatio)
	{
		JPH.Assert(rightRatio != 0.0f);
		mRightRatio = rightRatio;
	}

	public float GetRightRatio() => mRightRatio;

	/// <summary>
	/// Value between 0 and 1 indicating how strong the brake pedal is pressed
	/// </summary>
	public void SetBrakeInput(float brake) => mBrakeInput = brake;

	public float GetBrakeInput() => mBrakeInput;

	// Get current engine state
	// const VehicleEngine GetEngine() const { return mEngine; }

	/// <summary>
	/// Get current engine state (writable interface, allows you to make changes to the configuration which will take effect the next time step)
	/// </summary>
	public VehicleEngine GetEngine() => mEngine;

	// Get current transmission state
	// const VehicleTransmission GetTransmission() const { return mTransmission; }

	/// <summary>
	/// Get current transmission state (writable interface, allows you to make changes to the configuration which will take effect the next time step)
	/// </summary>
	public VehicleTransmission GetTransmission() => mTransmission;

	// Get the tracks this vehicle has
	// const VehicleTracks GetTracks() const { return mTracks; }

	/// <summary>
	/// Get the tracks this vehicle has (writable interface, allows you to make changes to the configuration which will take effect the next time step)
	/// </summary>
	public VehicleTracks GetTracks() => mTracks;

#if JPH_DEBUG_RENDERER
	/// <summary>
	/// Debug drawing of RPM meter
	/// </summary>
	public void SetRPMMeter(Vec3Arg position, float size)
	{
		mRPMMeterPosition = position;
		mRPMMeterSize = size;
	}
#endif // JPH_DEBUG_RENDERER

	// See: VehicleController
	public override VehicleControllerSettings GetSettings()
	{
		TrackedVehicleControllerSettings settings = new();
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
	internal override Wheel ConstructWheel(WheelSettings settings)
	{
		JPH.Assert(settings is WheelSettingsTV);
		return new WheelTV((WheelSettingsTV)settings);
	}

	// See: VehicleController
	internal override bool AllowSleep()
	{
		return mForwardInput == 0.0f                                // No user input
			&& mTransmission.AllowSleep()                           // Transmission is not shifting
			&& mEngine.AllowSleep();                                // Engine is idling
	}

	// See: VehicleController
	internal override void PreCollide(float deltaTime, PhysicsSystem physicsSystem)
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
			t.mAngularVelocity *= (0.0f < (1.0f - t.mAngularDamping * deltaTime) ? (1.0f - t.mAngularDamping * deltaTime) : 0.0f);
	}

	// See: VehicleController
	internal override void PostCollide(float deltaTime, PhysicsSystem physicsSystem)
	{
		Wheels wheels = mConstraint.GetWheels();

		// Update wheel angle, do this before applying torque to the wheels (as friction will slow them down again)
		for (uint wheelIndex = 0, numWheels = (uint)wheels.Count; wheelIndex < numWheels; ++wheelIndex)
		{
			WheelTV w = (WheelTV)wheels[(int)wheelIndex];
			w.Update(wheelIndex, deltaTime, mConstraint);
		}

		// First calculate engine speed based on speed of all wheels
		bool canEngineApplyTorque = false;
		if (mTransmission.GetCurrentGear() != 0 && mTransmission.GetClutchFriction() > 1.0e-3f)
		{
			float currentTransmissionRatio = mTransmission.GetCurrentRatio();
			bool forward = currentTransmissionRatio >= 0.0f;
			float fastestWheelSpeed = forward? -FLT_MAX : FLT_MAX;
			foreach (VehicleTrack t in mTracks)
			{
				if (forward)
					fastestWheelSpeed = (fastestWheelSpeed < t.mAngularVelocity * t.mDifferentialRatio ? t.mAngularVelocity * t.mDifferentialRatio : fastestWheelSpeed);
				else
					fastestWheelSpeed = (t.mAngularVelocity * t.mDifferentialRatio < fastestWheelSpeed ? t.mAngularVelocity * t.mDifferentialRatio : fastestWheelSpeed);
				foreach (uint w in t.mWheels)
					if (wheels[(int)w].HasContact())
					{
						canEngineApplyTorque = true;
						break;
					}
			}

			// Update RPM only if the tracks are connected to the engine
			if (fastestWheelSpeed > -FLT_MAX && fastestWheelSpeed < FLT_MAX)
				mEngine.SetCurrentRPM(fastestWheelSpeed * mTransmission.GetCurrentRatio() * VehicleEngine.cAngularVelocityToRPM);
		}
		else
		{
			// Update engine with damping
			mEngine.ApplyDamping(deltaTime);

			// In auto transmission mode, don't accelerate the engine when switching gears
			float forwardInput = mTransmission.mMode == ETransmissionMode.Manual? MathF.Abs(mForwardInput) : 0.0f;

			// Engine not connected to wheels, update RPM based on engine inertia alone
			mEngine.ApplyTorque(mEngine.GetTorque(forwardInput), deltaTime);
		}

		// Update transmission
		// Note: only allow switching gears up when the tracks are rolling in the same direction
		mTransmission.Update(deltaTime, mEngine.GetCurrentRPM(), mForwardInput, mLeftRatio * mRightRatio > 0.0f && canEngineApplyTorque);

		// Calculate the amount of torque the transmission gives to the differentials
		float transmissionRatio = mTransmission.GetCurrentRatio();
		float transmissionTorque = mTransmission.GetClutchFriction() * transmissionRatio * mEngine.GetTorque(MathF.Abs(mForwardInput));
		if (transmissionTorque != 0.0f)
		{
			// Apply the transmission torque to the wheels
			for (uint i = 0; i < mTracks.Length; ++i)
			{
				VehicleTrack t = mTracks[i];

				// Get wheel rotation ratio for this track
				float ratio = i == 0? mLeftRatio : mRightRatio;

				// Calculate the max angular velocity of the driven wheel of the track given current engine RPM
				// Note this adds 0.1% slop to avoid numerical accuracy issues
				float trackMaxAngularVelocity = mEngine.GetCurrentRPM() / (transmissionRatio * t.mDifferentialRatio * ratio * VehicleEngine.cAngularVelocityToRPM) * 1.001f;

				// Calculate torque on the driven wheel
				float differentialTorque = t.mDifferentialRatio * ratio * transmissionTorque;

				// Apply torque to driven wheel
				if (t.mAngularVelocity * trackMaxAngularVelocity < 0.0f || MathF.Abs(t.mAngularVelocity) < MathF.Abs(trackMaxAngularVelocity))
					t.mAngularVelocity += differentialTorque * deltaTime / t.mInertia;
			}
		}

		// Ensure that we have the correct ratio between the two tracks
		SyncLeftRightTracks();

		// Braking
		foreach (VehicleTrack t in mTracks)
		{
			// Calculate brake torque
			float brakeTorque = mBrakeInput * t.mMaxBrakeTorque;
			if (brakeTorque > 0.0f)
			{
				// Calculate how much torque is needed to stop the track from rotating in this time step
				float brakeTorqueToLockTrack = MathF.Abs(t.mAngularVelocity) * t.mInertia / deltaTime;
				if (brakeTorque > brakeTorqueToLockTrack)
				{
					// Wheels are locked
					t.mAngularVelocity = 0.0f;
					brakeTorque -= brakeTorqueToLockTrack;
				}
				else
				{
					// Slow down the track
					t.mAngularVelocity -= Sign(t.mAngularVelocity) * brakeTorque * deltaTime / t.mInertia;
				}
			}

			if (brakeTorque > 0.0f)
			{
				// Sum the radius of all wheels touching the floor
				float totalRadius = 0.0f;
				foreach (uint wheelIndex in t.mWheels)
				{
					WheelTV w = (WheelTV)wheels[(int)wheelIndex];

					if (w.HasContact())
						totalRadius += w.GetSettings().mRadius;
				}

				if (totalRadius > 0.0f)
				{
					brakeTorque /= totalRadius;
					foreach (uint wheelIndex in t.mWheels)
					{
						WheelTV w = (WheelTV)wheels[(int)wheelIndex];
						if (w.HasContact())
						{
							// Impulse: p = F * dt = Torque / Wheel_Radius * dt, Torque = Total_Torque * Wheel_Radius / Summed_Radius => p = Total_Torque * dt / Summed_Radius
							w.mBrakeImpulse = brakeTorque * deltaTime;
						}
					}
				}
			}
		}

		// Update wheel angular velocity based on that of the track
		foreach (Wheel wBase in wheels)
		{
			WheelTV w = (WheelTV)wBase;
			w.CalculateAngularVelocity(mConstraint);
		}
	}

	// See: VehicleController
	internal override bool SolveLongitudinalAndLateralConstraints(float deltaTime)
	{
		bool impulse = false;

		foreach (Wheel wBase in mConstraint.GetWheels())
			if (wBase.HasContact())
			{
				WheelTV w = (WheelTV)wBase;
				WheelSettingsTV settings = w.GetSettings();
				VehicleTrack track = mTracks[w.mTrackIndex];

				// Calculate max impulse that we can apply on the ground
				float maxLongitudinalFrictionImpulse = w.mCombinedLongitudinalFriction * w.GetSuspensionLambda();

				// Calculate relative velocity between wheel contact point and floor in longitudinal direction
				Vec3 relativeVelocity = mConstraint.GetVehicleBody().GetPointVelocity(w.GetContactPosition()) - w.GetContactPointVelocity();
				float relativeLongitudinalVelocity = relativeVelocity.Dot(w.GetContactLongitudinal());

				// Calculate brake force to apply
				float minLongitudinalImpulse, maxLongitudinalImpulse;
				if (w.mBrakeImpulse != 0.0f)
				{
					// Limit brake force by max tire friction
					float brakeImpulse = (maxLongitudinalFrictionImpulse < w.mBrakeImpulse ? maxLongitudinalFrictionImpulse : w.mBrakeImpulse);

					// Check which direction the brakes should be applied (we don't want to apply an impulse that would accelerate the vehicle)
					if (relativeLongitudinalVelocity >= 0.0f)
					{
						minLongitudinalImpulse = -brakeImpulse;
						maxLongitudinalImpulse = 0.0f;
					}
					else
					{
						minLongitudinalImpulse = 0.0f;
						maxLongitudinalImpulse = brakeImpulse;
					}

					// Longitudinal impulse, note that we assume that once the wheels are locked that the brakes have more than enough torque to keep the wheels locked so we exclude any rotation deltas
					impulse |= w.SolveLongitudinalConstraintPart(mConstraint, minLongitudinalImpulse, maxLongitudinalImpulse);
				}
				else
				{
					// Assume we want to apply an angular impulse that makes the delta velocity between track and ground zero in one time step, calculate the amount of linear impulse needed to do that
					float desiredAngularVelocity = relativeLongitudinalVelocity / settings.mRadius;
					float linearImpulse = (track.mAngularVelocity - desiredAngularVelocity) * track.mInertia / settings.mRadius;

					// Limit the impulse by max track friction
					float prevLambda = w.GetLongitudinalLambda();
					minLongitudinalImpulse = maxLongitudinalImpulse = Clamp(prevLambda + linearImpulse, -maxLongitudinalFrictionImpulse, maxLongitudinalFrictionImpulse);

					// Longitudinal impulse
					impulse |= w.SolveLongitudinalConstraintPart(mConstraint, minLongitudinalImpulse, maxLongitudinalImpulse);

					// Update the angular velocity of the track according to the lambda that was applied
					track.mAngularVelocity -= (w.GetLongitudinalLambda() - prevLambda) * settings.mRadius / track.mInertia;
					SyncLeftRightTracks();
				}
			}

		foreach (Wheel wBase in mConstraint.GetWheels())
			if (wBase.HasContact())
			{
				WheelTV w = (WheelTV)wBase;

				// Update angular velocity of wheel for the next iteration
				w.CalculateAngularVelocity(mConstraint);

				// Lateral friction
				float maxLateralFrictionImpulse = w.mCombinedLateralFriction * w.GetSuspensionLambda();
				impulse |= w.SolveLateralConstraintPart(mConstraint, -maxLateralFrictionImpulse, maxLateralFrictionImpulse);
			}

		return impulse;
	}

	// See: VehicleController
	internal override void SaveState(StateRecorder stream)
	{
		stream.Write(mForwardInput);
		stream.Write(mLeftRatio);
		stream.Write(mRightRatio);
		stream.Write(mBrakeInput);

		mEngine.SaveState(stream);
		mTransmission.SaveState(stream);

		foreach (VehicleTrack t in mTracks)
			t.SaveState(stream);
	}

	// See: VehicleController
	internal override void RestoreState(StateRecorder stream)
	{
		stream.Read(ref mForwardInput);
		stream.Read(ref mLeftRatio);
		stream.Read(ref mRightRatio);
		stream.Read(ref mBrakeInput);

		mEngine.RestoreState(stream);
		mTransmission.RestoreState(stream);

		foreach (VehicleTrack t in mTracks)
			t.RestoreState(stream);
	}

#if JPH_DEBUG_RENDERER
	// See: VehicleController
	internal override void Draw(DebugRenderer renderer)
	{
		float constraintSize = mConstraint.GetDrawConstraintSize();

		// Draw RPM
		Body body = mConstraint.GetVehicleBody();
		Vec3 rpmMeterUp = body.GetRotation() * mConstraint.GetLocalUp();
		RVec3 rpmMeterPos = body.GetPosition() + body.GetRotation() * mRPMMeterPosition;
		Vec3 rpmMeterFwd = body.GetRotation() * mConstraint.GetLocalForward();
		mEngine.DrawRPM(renderer, rpmMeterPos, rpmMeterFwd, rpmMeterUp, mRPMMeterSize, mTransmission.mShiftDownRPM, mTransmission.mShiftUpRPM);

		// Draw current vehicle state
		string status = string.Create(CultureInfo.InvariantCulture, $"Forward: {(double)mForwardInput:F1}, LRatio: {(double)mLeftRatio:F1}, RRatio: {(double)mRightRatio:F1}, Brake: {(double)mBrakeInput:F1}\nGear: {mTransmission.GetCurrentGear()}, Clutch: {(double)mTransmission.GetClutchFriction():F1}, EngineRPM: {(double)mEngine.GetCurrentRPM():F0}, V: {(double)body.GetLinearVelocity().Length() * 3.6:F1} km/h");
		renderer.DrawText3D(body.GetPosition(), status, Color.sWhite, constraintSize);

		foreach (VehicleTrack t in mTracks)
		{
			WheelTV w = (WheelTV)mConstraint.GetWheels()[(int)t.mDrivenWheel];
			WheelSettings settings = w.GetSettings();

			// Calculate where the suspension attaches to the body in world space
			RVec3 wsPosition = body.GetCenterOfMassPosition() + body.GetRotation() * (settings.mPosition - body.GetShape().GetCenterOfMass());

			DebugRenderer.sInstance.DrawText3D(wsPosition, string.Create(CultureInfo.InvariantCulture, $"W: {(double)t.mAngularVelocity:F1}"), Color.sWhite, constraintSize);
		}

		RMat44 bodyTransform = body.GetWorldTransform();

		foreach (Wheel wBase in mConstraint.GetWheels())
		{
			WheelTV w = (WheelTV)wBase;
			WheelSettings settings = w.GetSettings();

			// Calculate where the suspension attaches to the body in world space
			RVec3 wsPosition = bodyTransform * settings.mPosition;
			Vec3 wsDirection = bodyTransform.Multiply3x3(settings.mSuspensionDirection);

			// Draw suspension
			RVec3 minSuspensionPos = wsPosition + wsDirection * settings.mSuspensionMinLength;
			RVec3 maxSuspensionPos = wsPosition + wsDirection * settings.mSuspensionMaxLength;
			renderer.DrawLine(wsPosition, minSuspensionPos, Color.sRed);
			renderer.DrawLine(minSuspensionPos, maxSuspensionPos, Color.sGreen);

			// Draw current length
			RVec3 wheelPos = wsPosition + wsDirection * w.GetSuspensionLength();
			renderer.DrawMarker(wheelPos, w.GetSuspensionLength() < settings.mSuspensionMinLength ? Color.sRed : Color.sGreen, constraintSize);

			// Draw wheel basis
			Vec3 wheelForward, wheelUp, wheelRight;
			mConstraint.GetWheelLocalBasis(w, out wheelForward, out wheelUp, out wheelRight);
			wheelForward = bodyTransform.Multiply3x3(wheelForward);
			wheelUp = bodyTransform.Multiply3x3(wheelUp);
			wheelRight = bodyTransform.Multiply3x3(wheelRight);
			Vec3 steeringAxis = bodyTransform.Multiply3x3(settings.mSteeringAxis);
			renderer.DrawLine(wheelPos, wheelPos + wheelForward, Color.sRed);
			renderer.DrawLine(wheelPos, wheelPos + wheelUp, Color.sGreen);
			renderer.DrawLine(wheelPos, wheelPos + wheelRight, Color.sBlue);
			renderer.DrawLine(wheelPos, wheelPos + steeringAxis, Color.sYellow);

			// Draw wheel
			RMat44 wheelTransform = new RMat44(new Vec4(wheelUp, 0.0f), new Vec4(wheelRight, 0.0f), new Vec4(wheelForward, 0.0f), wheelPos);
			wheelTransform.SetRotation(wheelTransform.GetRotation() * Mat44.sRotationY(-w.GetRotationAngle()));
			renderer.DrawCylinder(wheelTransform, settings.mWidth * 0.5f, settings.mRadius, w.GetSuspensionLength() <= settings.mSuspensionMinLength ? Color.sRed : Color.sGreen, DebugRenderer.ECastShadow.Off, DebugRenderer.EDrawMode.Wireframe);

			if (w.HasContact())
			{
				// Draw contact
				renderer.DrawLine(w.GetContactPosition(), w.GetContactPosition() + w.GetContactNormal(), Color.sYellow);
				renderer.DrawLine(w.GetContactPosition(), w.GetContactPosition() + w.GetContactLongitudinal(), Color.sRed);
				renderer.DrawLine(w.GetContactPosition(), w.GetContactPosition() + w.GetContactLateral(), Color.sBlue);

				DebugRenderer.sInstance.DrawText3D(w.GetContactPosition(), string.Create(CultureInfo.InvariantCulture, $"S: {(double)w.GetSuspensionLength():F2}"), Color.sWhite, constraintSize);
			}
		}
	}
#endif // JPH_DEBUG_RENDERER

	/// <summary>
	/// Engine state of the vehicle
	/// </summary>
	protected VehicleEngine mEngine = new();

	/// <summary>
	/// Transmission state of the vehicle
	/// </summary>
	protected VehicleTransmission mTransmission = new();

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
