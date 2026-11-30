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

		stream.Write(LongitudinalFriction);
		stream.Write(LateralFriction);
	}

	public override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref LongitudinalFriction);
		stream.Read(ref LateralFriction);
	}

	/// <summary>
	/// Friction in forward direction of tire
	/// </summary>
	[Serialize(0, "mLongitudinalFriction")]
	public float LongitudinalFriction = 4.0f;

	/// <summary>
	/// Friction in sideways direction of tire
	/// </summary>
	[Serialize(1, "mLateralFriction")]
	public float LateralFriction = 2.0f;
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
	public WheelSettingsTV GetSettings() => (WheelSettingsTV)_settings;

	/// <summary>
	/// Update the angular velocity of the wheel based on the angular velocity of the track
	/// </summary>
	public void CalculateAngularVelocity(VehicleConstraint constraint)
	{
		WheelSettingsTV settings = GetSettings();
		Wheels wheels = constraint.GetWheels();
		VehicleTrack track = ((TrackedVehicleController)constraint.GetController()).GetTracks()[TrackIndex];

		// Calculate angular velocity of this wheel
		_angularVelocity = track.AngularVelocity * wheels[(int)track.DrivenWheel].GetSettings().Radius / settings.Radius;
	}

	/// <summary>
	/// Update the wheel rotation based on the current angular velocity
	/// </summary>
	public void Update(uint wheelIndex, float deltaTime, VehicleConstraint constraint)
	{
		CalculateAngularVelocity(constraint);

		// Update rotation of wheel
		_angle = (_angle + _angularVelocity * deltaTime) % (2.0f * JPH_PI);

		// Reset brake impulse, will be set during post collision again
		BrakeImpulse = 0.0f;

		if (_contactBody != null)
		{
			// Friction at the point of this wheel between track and floor
			WheelSettingsTV settings = GetSettings();
			var combineFriction = constraint.GetCombineFriction();
			CombinedLongitudinalFriction = settings.LongitudinalFriction;
			CombinedLateralFriction = settings.LateralFriction;
			combineFriction(wheelIndex, ref CombinedLongitudinalFriction, ref CombinedLateralFriction, _contactBody, in _contactSubShapeID);
		}
		else
		{
			// No collision
			CombinedLongitudinalFriction = CombinedLateralFriction = 0.0f;
		}
	}

	/// <summary>
	/// Index in mTracks to which this wheel is attached (calculated on initialization)
	/// </summary>
	public int TrackIndex = -1;

	/// <summary>
	/// Combined friction coefficient in longitudinal direction (combines terrain and track)
	/// </summary>
	public float CombinedLongitudinalFriction = 0.0f;

	/// <summary>
	/// Combined friction coefficient in lateral direction (combines terrain and track)
	/// </summary>
	public float CombinedLateralFriction = 0.0f;

	/// <summary>
	/// Amount of impulse that the brakes can apply to the floor (excluding friction), spread out from brake impulse applied on track
	/// </summary>
	public float BrakeImpulse = 0.0f;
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
		Engine.MinRPM = 500.0f;
		Engine.MaxRPM = 4000.0f;
		Engine.MaxTorque = 500.0f; // Note actual torque for M1 is around 5000 but we need a reduced mass in order to keep the simulation sane

		Transmission.ShiftDownRPM = 1000.0f;
		Transmission.ShiftUpRPM = 3500.0f;
		Transmission.GearRatios = [4.0f, 3.0f, 2.0f, 1.0f];
		Transmission.ReverseGearRatios = [-4.0f, -3.0f];

		for (int i = 0; i < Tracks.Length; ++i)
			Tracks[i] = new VehicleTrackSettings();
	}

	// See: VehicleControllerSettings
	public override VehicleController ConstructController(VehicleConstraint constraint) => new TrackedVehicleController(this, constraint);

	public override void SaveBinaryState(StreamOut stream)
	{
		Engine.SaveBinaryState(stream);

		Transmission.SaveBinaryState(stream);

		foreach (VehicleTrackSettings t in Tracks)
			t.SaveBinaryState(stream);
	}

	public override void RestoreBinaryState(StreamIn stream)
	{
		Engine.RestoreBinaryState(stream);

		Transmission.RestoreBinaryState(stream);

		foreach (VehicleTrackSettings t in Tracks)
			t.RestoreBinaryState(stream);
	}

	/// <summary>
	/// The properties of the engine
	/// </summary>
	[SerializeInstance]
	[Serialize(0, "mEngine")]
	public VehicleEngineSettings Engine = new();

	/// <summary>
	/// The properties of the transmission (aka gear box)
	/// </summary>
	[SerializeInstance]
	[Serialize(1, "mTransmission")]
	public VehicleTransmissionSettings Transmission = new();

	/// <summary>
	/// List of tracks and their properties
	/// </summary>
	[SerializeInstance]
	[Serialize(2, "mTracks")]
	public VehicleTrackSettings[] Tracks = new VehicleTrackSettings[(int)TrackSide.Num];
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
		Tracks = new VehicleTrack[(int)TrackSide.Num];
		for (int i = 0; i < Tracks.Length; ++i)
			Tracks[i] = new VehicleTrack();

		// Copy engine settings
		// static_cast<VehicleEngineSettings &>(mEngine) = inSettings.mEngine;
		Engine.MaxTorque = settings.Engine.MaxTorque;
		Engine.MinRPM = settings.Engine.MinRPM;
		Engine.MaxRPM = settings.Engine.MaxRPM;
		Engine.NormalizedTorque = new LinearCurve { Points = new List<LinearCurve.Point>(settings.Engine.NormalizedTorque.Points) };
		Engine.Inertia = settings.Engine.Inertia;
		Engine.AngularDamping = settings.Engine.AngularDamping;
		JPH.Assert(settings.Engine.MinRPM >= 0.0f);
		JPH.Assert(settings.Engine.MinRPM <= settings.Engine.MaxRPM);
		Engine.SetCurrentRPM(Engine.MinRPM);

		// Copy transmission settings
		// static_cast<VehicleTransmissionSettings &>(mTransmission) = inSettings.mTransmission;
		Transmission.Mode = settings.Transmission.Mode;
		Transmission.GearRatios = new List<float>(settings.Transmission.GearRatios);
		Transmission.ReverseGearRatios = new List<float>(settings.Transmission.ReverseGearRatios);
		Transmission.SwitchTime = settings.Transmission.SwitchTime;
		Transmission.ClutchReleaseTime = settings.Transmission.ClutchReleaseTime;
		Transmission.SwitchLatency = settings.Transmission.SwitchLatency;
		Transmission.ShiftUpRPM = settings.Transmission.ShiftUpRPM;
		Transmission.ShiftDownRPM = settings.Transmission.ShiftDownRPM;
		Transmission.ClutchStrength = settings.Transmission.ClutchStrength;
#if JPH_ENABLE_ASSERTS
		foreach (float r in settings.Transmission.GearRatios)
			JPH.Assert(r > 0.0f);
		foreach (float r in settings.Transmission.ReverseGearRatios)
			JPH.Assert(r < 0.0f);
#endif // JPH_ENABLE_ASSERTS
		JPH.Assert(settings.Transmission.SwitchTime >= 0.0f);
		JPH.Assert(settings.Transmission.ShiftDownRPM > 0.0f);
		JPH.Assert(settings.Transmission.Mode != TransmissionMode.Auto || settings.Transmission.ShiftUpRPM < settings.Engine.MaxRPM);
		JPH.Assert(settings.Transmission.ShiftUpRPM > settings.Transmission.ShiftDownRPM);

		// Copy track settings
		for (uint i = 0; i < Tracks.Length; ++i)
		{
			VehicleTrackSettings d = settings.Tracks[i];
			// static_cast<VehicleTrackSettings &>(mTracks[i]) = d;
			Tracks[i].DrivenWheel = d.DrivenWheel;
			Tracks[i].Wheels = new List<uint>(d.Wheels);
			Tracks[i].Inertia = d.Inertia;
			Tracks[i].AngularDamping = d.AngularDamping;
			Tracks[i].MaxBrakeTorque = d.MaxBrakeTorque;
			Tracks[i].DifferentialRatio = d.DifferentialRatio;
			JPH.Assert(d.Inertia >= 0.0f);
			JPH.Assert(d.AngularDamping >= 0.0f);
			JPH.Assert(d.MaxBrakeTorque >= 0.0f);
			JPH.Assert(d.DifferentialRatio > 0.0f);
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
		ForwardInput = forward;
		LeftRatio = leftRatio;
		RightRatio = rightRatio;
		BrakeInput = brake;
	}

	/// <summary>
	/// Value between -1 and 1 for auto transmission and value between 0 and 1 indicating desired driving direction and amount the gas pedal is pressed
	/// </summary>
	public void SetForwardInput(float forward) => ForwardInput = forward;

	public float GetForwardInput() => ForwardInput;

	/// <summary>
	/// Value between -1 and 1 indicating an extra multiplier to the rotation rate of the left track (used for steering)
	/// </summary>
	public void SetLeftRatio(float leftRatio)
	{
		JPH.Assert(leftRatio != 0.0f);
		LeftRatio = leftRatio;
	}

	public float GetLeftRatio() => LeftRatio;

	/// <summary>
	/// Value between -1 and 1 indicating an extra multiplier to the rotation rate of the right track (used for steering)
	/// </summary>
	public void SetRightRatio(float rightRatio)
	{
		JPH.Assert(rightRatio != 0.0f);
		RightRatio = rightRatio;
	}

	public float GetRightRatio() => RightRatio;

	/// <summary>
	/// Value between 0 and 1 indicating how strong the brake pedal is pressed
	/// </summary>
	public void SetBrakeInput(float brake) => BrakeInput = brake;

	public float GetBrakeInput() => BrakeInput;

	// Get current engine state
	// const VehicleEngine GetEngine() const { return mEngine; }

	/// <summary>
	/// Get current engine state (writable interface, allows you to make changes to the configuration which will take effect the next time step)
	/// </summary>
	public VehicleEngine GetEngine() => Engine;

	// Get current transmission state
	// const VehicleTransmission GetTransmission() const { return mTransmission; }

	/// <summary>
	/// Get current transmission state (writable interface, allows you to make changes to the configuration which will take effect the next time step)
	/// </summary>
	public VehicleTransmission GetTransmission() => Transmission;

	// Get the tracks this vehicle has
	// const VehicleTracks GetTracks() const { return mTracks; }

	/// <summary>
	/// Get the tracks this vehicle has (writable interface, allows you to make changes to the configuration which will take effect the next time step)
	/// </summary>
	public VehicleTracks GetTracks() => Tracks;

#if JPH_DEBUG_RENDERER
	/// <summary>
	/// Debug drawing of RPM meter
	/// </summary>
	public void SetRPMMeter(Vec3 position, float size)
	{
		RPMMeterPosition = position;
		RPMMeterSize = size;
	}
#endif // JPH_DEBUG_RENDERER

	// See: VehicleController
	public override VehicleControllerSettings GetSettings()
	{
		TrackedVehicleControllerSettings settings = new();
		settings.Engine = new VehicleEngineSettings(Engine);
		settings.Transmission = new VehicleTransmissionSettings(Transmission);
		for (int i = 0; i < Tracks.Length; ++i)
			settings.Tracks[i] = new VehicleTrackSettings(Tracks[i]);
		return settings;
	}

	/// <summary>
	/// Synchronize angular velocities of left and right tracks according to their ratios
	/// </summary>
	protected void SyncLeftRightTracks()
	{
		// Apply left to right ratio according to track inertias
		VehicleTrack tl = Tracks[(int)TrackSide.Left];
		VehicleTrack tr = Tracks[(int)TrackSide.Right];

		if (LeftRatio * RightRatio > 0.0f)
		{
			// Solve: (tl.mAngularVelocity + dl) / (tr.mAngularVelocity + dr) = mLeftRatio / mRightRatio and dl * tr.mInertia = -dr * tl.mInertia, where dl/dr are the delta angular velocities for left and right tracks
			float impulse = (LeftRatio * tr.AngularVelocity - RightRatio * tl.AngularVelocity) / (LeftRatio * tr.Inertia + RightRatio * tl.Inertia);
			tl.AngularVelocity += impulse * tl.Inertia;
			tr.AngularVelocity -= impulse * tr.Inertia;
		}
		else
		{
			// Solve: (tl.mAngularVelocity + dl) / (tr.mAngularVelocity + dr) = mLeftRatio / mRightRatio and dl * tr.mInertia = dr * tl.mInertia, where dl/dr are the delta angular velocities for left and right tracks
			float impulse = (LeftRatio * tr.AngularVelocity - RightRatio * tl.AngularVelocity) / (RightRatio * tl.Inertia - LeftRatio * tr.Inertia);
			tl.AngularVelocity += impulse * tl.Inertia;
			tr.AngularVelocity += impulse * tr.Inertia;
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
		return ForwardInput == 0.0f                                // No user input
			&& Transmission.AllowSleep()                           // Transmission is not shifting
			&& Engine.AllowSleep();                                // Engine is idling
	}

	// See: VehicleController
	internal override void PreCollide(float deltaTime, PhysicsSystem physicsSystem)
	{
		Wheels wheels = _constraint.GetWheels();

		// Fill in track index
		for (nuint t = 0; t < (nuint)Tracks.Length; ++t)
			foreach (uint w in Tracks[t].Wheels)
				((WheelTV)wheels[(int)w]).TrackIndex = (int)(uint)t;

		// Angular damping: dw/dt = -c * w
		// Solution: w(t) = w(0) * e^(-c * t) or w2 = w1 * e^(-c * dt)
		// Taylor expansion of e^(-c * dt) = 1 - c * dt + ...
		// Since dt is usually in the order of 1/60 and c is a low number too this approximation is good enough
		foreach (VehicleTrack t in Tracks)
			t.AngularVelocity *= (0.0f < (1.0f - t.AngularDamping * deltaTime) ? (1.0f - t.AngularDamping * deltaTime) : 0.0f);
	}

	// See: VehicleController
	internal override void PostCollide(float deltaTime, PhysicsSystem physicsSystem)
	{
		Wheels wheels = _constraint.GetWheels();

		// Update wheel angle, do this before applying torque to the wheels (as friction will slow them down again)
		for (uint wheelIndex = 0, numWheels = (uint)wheels.Count; wheelIndex < numWheels; ++wheelIndex)
		{
			WheelTV w = (WheelTV)wheels[(int)wheelIndex];
			w.Update(wheelIndex, deltaTime, _constraint);
		}

		// First calculate engine speed based on speed of all wheels
		bool canEngineApplyTorque = false;
		if (Transmission.GetCurrentGear() != 0 && Transmission.GetClutchFriction() > 1.0e-3f)
		{
			float currentTransmissionRatio = Transmission.GetCurrentRatio();
			bool forward = currentTransmissionRatio >= 0.0f;
			float fastestWheelSpeed = forward? -FLT_MAX : FLT_MAX;
			foreach (VehicleTrack t in Tracks)
			{
				if (forward)
					fastestWheelSpeed = (fastestWheelSpeed < t.AngularVelocity * t.DifferentialRatio ? t.AngularVelocity * t.DifferentialRatio : fastestWheelSpeed);
				else
					fastestWheelSpeed = (t.AngularVelocity * t.DifferentialRatio < fastestWheelSpeed ? t.AngularVelocity * t.DifferentialRatio : fastestWheelSpeed);
				foreach (uint w in t.Wheels)
					if (wheels[(int)w].HasContact())
					{
						canEngineApplyTorque = true;
						break;
					}
			}

			// Update RPM only if the tracks are connected to the engine
			if (fastestWheelSpeed > -FLT_MAX && fastestWheelSpeed < FLT_MAX)
				Engine.SetCurrentRPM(fastestWheelSpeed * Transmission.GetCurrentRatio() * VehicleEngine.AngularVelocityToRPM);
		}
		else
		{
			// Update engine with damping
			Engine.ApplyDamping(deltaTime);

			// In auto transmission mode, don't accelerate the engine when switching gears
			float forwardInput = Transmission.Mode == TransmissionMode.Manual? MathF.Abs(ForwardInput) : 0.0f;

			// Engine not connected to wheels, update RPM based on engine inertia alone
			Engine.ApplyTorque(Engine.GetTorque(forwardInput), deltaTime);
		}

		// Update transmission
		// Note: only allow switching gears up when the tracks are rolling in the same direction
		Transmission.Update(deltaTime, Engine.GetCurrentRPM(), ForwardInput, LeftRatio * RightRatio > 0.0f && canEngineApplyTorque);

		// Calculate the amount of torque the transmission gives to the differentials
		float transmissionRatio = Transmission.GetCurrentRatio();
		float transmissionTorque = Transmission.GetClutchFriction() * transmissionRatio * Engine.GetTorque(MathF.Abs(ForwardInput));
		if (transmissionTorque != 0.0f)
		{
			// Apply the transmission torque to the wheels
			for (uint i = 0; i < Tracks.Length; ++i)
			{
				VehicleTrack t = Tracks[i];

				// Get wheel rotation ratio for this track
				float ratio = i == 0? LeftRatio : RightRatio;

				// Calculate the max angular velocity of the driven wheel of the track given current engine RPM
				// Note this adds 0.1% slop to avoid numerical accuracy issues
				float trackMaxAngularVelocity = Engine.GetCurrentRPM() / (transmissionRatio * t.DifferentialRatio * ratio * VehicleEngine.AngularVelocityToRPM) * 1.001f;

				// Calculate torque on the driven wheel
				float differentialTorque = t.DifferentialRatio * ratio * transmissionTorque;

				// Apply torque to driven wheel
				if (t.AngularVelocity * trackMaxAngularVelocity < 0.0f || MathF.Abs(t.AngularVelocity) < MathF.Abs(trackMaxAngularVelocity))
					t.AngularVelocity += differentialTorque * deltaTime / t.Inertia;
			}
		}

		// Ensure that we have the correct ratio between the two tracks
		SyncLeftRightTracks();

		// Braking
		foreach (VehicleTrack t in Tracks)
		{
			// Calculate brake torque
			float brakeTorque = BrakeInput * t.MaxBrakeTorque;
			if (brakeTorque > 0.0f)
			{
				// Calculate how much torque is needed to stop the track from rotating in this time step
				float brakeTorqueToLockTrack = MathF.Abs(t.AngularVelocity) * t.Inertia / deltaTime;
				if (brakeTorque > brakeTorqueToLockTrack)
				{
					// Wheels are locked
					t.AngularVelocity = 0.0f;
					brakeTorque -= brakeTorqueToLockTrack;
				}
				else
				{
					// Slow down the track
					t.AngularVelocity -= Sign(t.AngularVelocity) * brakeTorque * deltaTime / t.Inertia;
				}
			}

			if (brakeTorque > 0.0f)
			{
				// Sum the radius of all wheels touching the floor
				float totalRadius = 0.0f;
				foreach (uint wheelIndex in t.Wheels)
				{
					WheelTV w = (WheelTV)wheels[(int)wheelIndex];

					if (w.HasContact())
						totalRadius += w.GetSettings().Radius;
				}

				if (totalRadius > 0.0f)
				{
					brakeTorque /= totalRadius;
					foreach (uint wheelIndex in t.Wheels)
					{
						WheelTV w = (WheelTV)wheels[(int)wheelIndex];
						if (w.HasContact())
						{
							// Impulse: p = F * dt = Torque / Wheel_Radius * dt, Torque = Total_Torque * Wheel_Radius / Summed_Radius => p = Total_Torque * dt / Summed_Radius
							w.BrakeImpulse = brakeTorque * deltaTime;
						}
					}
				}
			}
		}

		// Update wheel angular velocity based on that of the track
		foreach (Wheel wBase in wheels)
		{
			WheelTV w = (WheelTV)wBase;
			w.CalculateAngularVelocity(_constraint);
		}
	}

	// See: VehicleController
	internal override bool SolveLongitudinalAndLateralConstraints(float deltaTime)
	{
		bool impulse = false;

		foreach (Wheel wBase in _constraint.GetWheels())
			if (wBase.HasContact())
			{
				WheelTV w = (WheelTV)wBase;
				WheelSettingsTV settings = w.GetSettings();
				VehicleTrack track = Tracks[w.TrackIndex];

				// Calculate max impulse that we can apply on the ground
				float maxLongitudinalFrictionImpulse = w.CombinedLongitudinalFriction * w.GetSuspensionLambda();

				// Calculate relative velocity between wheel contact point and floor in longitudinal direction
				Vec3 relativeVelocity = _constraint.GetVehicleBody().GetPointVelocity(w.GetContactPosition()) - w.GetContactPointVelocity();
				float relativeLongitudinalVelocity = relativeVelocity.Dot(w.GetContactLongitudinal());

				// Calculate brake force to apply
				float minLongitudinalImpulse, maxLongitudinalImpulse;
				if (w.BrakeImpulse != 0.0f)
				{
					// Limit brake force by max tire friction
					float brakeImpulse = (maxLongitudinalFrictionImpulse < w.BrakeImpulse ? maxLongitudinalFrictionImpulse : w.BrakeImpulse);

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
					impulse |= w.SolveLongitudinalConstraintPart(_constraint, minLongitudinalImpulse, maxLongitudinalImpulse);
				}
				else
				{
					// Assume we want to apply an angular impulse that makes the delta velocity between track and ground zero in one time step, calculate the amount of linear impulse needed to do that
					float desiredAngularVelocity = relativeLongitudinalVelocity / settings.Radius;
					float linearImpulse = (track.AngularVelocity - desiredAngularVelocity) * track.Inertia / settings.Radius;

					// Limit the impulse by max track friction
					float prevLambda = w.GetLongitudinalLambda();
					minLongitudinalImpulse = maxLongitudinalImpulse = Clamp(prevLambda + linearImpulse, -maxLongitudinalFrictionImpulse, maxLongitudinalFrictionImpulse);

					// Longitudinal impulse
					impulse |= w.SolveLongitudinalConstraintPart(_constraint, minLongitudinalImpulse, maxLongitudinalImpulse);

					// Update the angular velocity of the track according to the lambda that was applied
					track.AngularVelocity -= (w.GetLongitudinalLambda() - prevLambda) * settings.Radius / track.Inertia;
					SyncLeftRightTracks();
				}
			}

		foreach (Wheel wBase in _constraint.GetWheels())
			if (wBase.HasContact())
			{
				WheelTV w = (WheelTV)wBase;

				// Update angular velocity of wheel for the next iteration
				w.CalculateAngularVelocity(_constraint);

				// Lateral friction
				float maxLateralFrictionImpulse = w.CombinedLateralFriction * w.GetSuspensionLambda();
				impulse |= w.SolveLateralConstraintPart(_constraint, -maxLateralFrictionImpulse, maxLateralFrictionImpulse);
			}

		return impulse;
	}

	// See: VehicleController
	internal override void SaveState(StateRecorder stream)
	{
		stream.Write(ForwardInput);
		stream.Write(LeftRatio);
		stream.Write(RightRatio);
		stream.Write(BrakeInput);

		Engine.SaveState(stream);
		Transmission.SaveState(stream);

		foreach (VehicleTrack t in Tracks)
			t.SaveState(stream);
	}

	// See: VehicleController
	internal override void RestoreState(StateRecorder stream)
	{
		stream.Read(ref ForwardInput);
		stream.Read(ref LeftRatio);
		stream.Read(ref RightRatio);
		stream.Read(ref BrakeInput);

		Engine.RestoreState(stream);
		Transmission.RestoreState(stream);

		foreach (VehicleTrack t in Tracks)
			t.RestoreState(stream);
	}

#if JPH_DEBUG_RENDERER
	// See: VehicleController
	internal override void Draw(DebugRenderer renderer)
	{
		float constraintSize = _constraint.GetDrawConstraintSize();

		// Draw RPM
		Body body = _constraint.GetVehicleBody();
		Vec3 rpmMeterUp = body.GetRotation() * _constraint.GetLocalUp();
		RVec3 rpmMeterPos = body.GetPosition() + body.GetRotation() * RPMMeterPosition;
		Vec3 rpmMeterFwd = body.GetRotation() * _constraint.GetLocalForward();
		Engine.DrawRPM(renderer, rpmMeterPos, rpmMeterFwd, rpmMeterUp, RPMMeterSize, Transmission.ShiftDownRPM, Transmission.ShiftUpRPM);

		// Draw current vehicle state
		string status = string.Create(CultureInfo.InvariantCulture, $"Forward: {(double)ForwardInput:F1}, LRatio: {(double)LeftRatio:F1}, RRatio: {(double)RightRatio:F1}, Brake: {(double)BrakeInput:F1}\nGear: {Transmission.GetCurrentGear()}, Clutch: {(double)Transmission.GetClutchFriction():F1}, EngineRPM: {(double)Engine.GetCurrentRPM():F0}, V: {(double)body.GetLinearVelocity().Length() * 3.6:F1} km/h");
		renderer.DrawText3D(body.GetPosition(), status, Color.White, constraintSize);

		foreach (VehicleTrack t in Tracks)
		{
			WheelTV w = (WheelTV)_constraint.GetWheels()[(int)t.DrivenWheel];
			WheelSettings settings = w.GetSettings();

			// Calculate where the suspension attaches to the body in world space
			RVec3 wsPosition = body.GetCenterOfMassPosition() + body.GetRotation() * (settings.Position - body.GetShape().GetCenterOfMass());

			DebugRenderer.Instance.DrawText3D(wsPosition, string.Create(CultureInfo.InvariantCulture, $"W: {(double)t.AngularVelocity:F1}"), Color.White, constraintSize);
		}

		RMat44 bodyTransform = body.GetWorldTransform();

		foreach (Wheel wBase in _constraint.GetWheels())
		{
			WheelTV w = (WheelTV)wBase;
			WheelSettings settings = w.GetSettings();

			// Calculate where the suspension attaches to the body in world space
			RVec3 wsPosition = bodyTransform * settings.Position;
			Vec3 wsDirection = bodyTransform.Multiply3x3(settings.SuspensionDirection);

			// Draw suspension
			RVec3 minSuspensionPos = wsPosition + wsDirection * settings.SuspensionMinLength;
			RVec3 maxSuspensionPos = wsPosition + wsDirection * settings.SuspensionMaxLength;
			renderer.DrawLine(wsPosition, minSuspensionPos, Color.Red);
			renderer.DrawLine(minSuspensionPos, maxSuspensionPos, Color.Green);

			// Draw current length
			RVec3 wheelPos = wsPosition + wsDirection * w.GetSuspensionLength();
			renderer.DrawMarker(wheelPos, w.GetSuspensionLength() < settings.SuspensionMinLength ? Color.Red : Color.Green, constraintSize);

			// Draw wheel basis
			Vec3 wheelForward, wheelUp, wheelRight;
			_constraint.GetWheelLocalBasis(w, out wheelForward, out wheelUp, out wheelRight);
			wheelForward = bodyTransform.Multiply3x3(wheelForward);
			wheelUp = bodyTransform.Multiply3x3(wheelUp);
			wheelRight = bodyTransform.Multiply3x3(wheelRight);
			Vec3 steeringAxis = bodyTransform.Multiply3x3(settings.SteeringAxis);
			renderer.DrawLine(wheelPos, wheelPos + wheelForward, Color.Red);
			renderer.DrawLine(wheelPos, wheelPos + wheelUp, Color.Green);
			renderer.DrawLine(wheelPos, wheelPos + wheelRight, Color.Blue);
			renderer.DrawLine(wheelPos, wheelPos + steeringAxis, Color.Yellow);

			// Draw wheel
			RMat44 wheelTransform = new RMat44(new Vec4(wheelUp, 0.0f), new Vec4(wheelRight, 0.0f), new Vec4(wheelForward, 0.0f), wheelPos);
			wheelTransform.SetRotation(wheelTransform.GetRotation() * Mat44.RotationY(-w.GetRotationAngle()));
			renderer.DrawCylinder(wheelTransform, settings.Width * 0.5f, settings.Radius, w.GetSuspensionLength() <= settings.SuspensionMinLength ? Color.Red : Color.Green, DebugRenderer.CastShadow.Off, DebugRenderer.DrawMode.Wireframe);

			if (w.HasContact())
			{
				// Draw contact
				renderer.DrawLine(w.GetContactPosition(), w.GetContactPosition() + w.GetContactNormal(), Color.Yellow);
				renderer.DrawLine(w.GetContactPosition(), w.GetContactPosition() + w.GetContactLongitudinal(), Color.Red);
				renderer.DrawLine(w.GetContactPosition(), w.GetContactPosition() + w.GetContactLateral(), Color.Blue);

				DebugRenderer.Instance.DrawText3D(w.GetContactPosition(), string.Create(CultureInfo.InvariantCulture, $"S: {(double)w.GetSuspensionLength():F2}"), Color.White, constraintSize);
			}
		}
	}
#endif // JPH_DEBUG_RENDERER

	/// <summary>
	/// Engine state of the vehicle
	/// </summary>
	protected VehicleEngine Engine = new();

	/// <summary>
	/// Transmission state of the vehicle
	/// </summary>
	protected VehicleTransmission Transmission = new();

	/// <summary>
	/// Tracks of the vehicle
	/// </summary>
	protected VehicleTracks Tracks;

	/// <summary>
	/// Value between -1 and 1 for auto transmission and value between 0 and 1 indicating desired driving direction and amount the gas pedal is pressed
	/// </summary>
	protected float ForwardInput = 0.0f;

	/// <summary>
	/// Value between -1 and 1 indicating an extra multiplier to the rotation rate of the left track (used for steering)
	/// </summary>
	protected float LeftRatio = 1.0f;

	/// <summary>
	/// Value between -1 and 1 indicating an extra multiplier to the rotation rate of the right track (used for steering)
	/// </summary>
	protected float RightRatio = 1.0f;

	/// <summary>
	/// Value between 0 and 1 indicating how strong the brake pedal is pressed
	/// </summary>
	protected float BrakeInput = 0.0f;

#if JPH_DEBUG_RENDERER
	// Debug settings

	/// <summary>
	/// Position (in local space of the body) of the RPM meter when drawing the constraint
	/// </summary>
	protected Vec3 RPMMeterPosition = new Vec3(0, 1, 0);

	/// <summary>
	/// Size of the RPM meter when drawing the constraint
	/// </summary>
	protected float RPMMeterSize = 0.5f;
#endif // JPH_DEBUG_RENDERER
}
