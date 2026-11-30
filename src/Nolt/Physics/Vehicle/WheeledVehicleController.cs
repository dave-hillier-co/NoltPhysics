// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

//#define JPH_TRACE_VEHICLE_STATS

/// <summary>
/// WheelSettings object specifically for WheeledVehicleController
/// </summary>
public class WheelSettingsWV : WheelSettings
{
	/// <summary>
	/// Constructor
	/// </summary>
	public WheelSettingsWV()
	{
		mLongitudinalFriction.Reserve(3);
		mLongitudinalFriction.AddPoint(0.0f, 0.0f);
		mLongitudinalFriction.AddPoint(0.06f, 1.2f);
		mLongitudinalFriction.AddPoint(0.2f, 1.0f);

		mLateralFriction.Reserve(3);
		mLateralFriction.AddPoint(0.0f, 0.0f);
		mLateralFriction.AddPoint(3.0f, 1.2f);
		mLateralFriction.AddPoint(20.0f, 1.0f);
	}

	// See: WheelSettings
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(mInertia);
		stream.Write(mAngularDamping);
		stream.Write(mMaxSteerAngle);
		mLongitudinalFriction.SaveBinaryState(stream);
		mLateralFriction.SaveBinaryState(stream);
		stream.Write(mMaxBrakeTorque);
		stream.Write(mMaxHandBrakeTorque);
	}

	// See: WheelSettings
	public override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref mInertia);
		stream.Read(ref mAngularDamping);
		stream.Read(ref mMaxSteerAngle);
		mLongitudinalFriction.RestoreBinaryState(stream);
		mLateralFriction.RestoreBinaryState(stream);
		stream.Read(ref mMaxBrakeTorque);
		stream.Read(ref mMaxHandBrakeTorque);
	}

	/// <summary>
	/// Moment of inertia (kg m^2), for a cylinder this would be 0.5 * M * R^2 which is 0.9 for a wheel with a mass of 20 kg and radius 0.3 m
	/// </summary>
	[Serialize(0)]
	public float mInertia = 0.9f;

	/// <summary>
	/// Angular damping factor of the wheel: dw/dt = -c * w. Value should be zero or positive and is usually close to 0.
	/// </summary>
	[Serialize(1)]
	public float mAngularDamping = 0.2f;

	/// <summary>
	/// How much this wheel can steer (radians)
	/// </summary>
	[Serialize(2)]
	public float mMaxSteerAngle = DegreesToRadians(70.0f);

	/// <summary>
	/// On the Y-axis: friction in the forward direction of the tire. Friction is normally between 0 (no friction) and 1 (full friction) although friction can be a little bit higher than 1 because of the profile of a tire. On the X-axis: the slip ratio (fraction) defined as (omega_wheel * r_wheel - v_longitudinal) / |v_longitudinal|. You can see slip ratio as the amount the wheel is spinning relative to the floor: 0 means the wheel has full traction and is rolling perfectly in sync with the ground, 1 is for example when the wheel is locked and sliding over the ground.
	/// </summary>
	[Serialize(3)]
	public LinearCurve mLongitudinalFriction = new();

	/// <summary>
	/// On the Y-axis: friction in the sideways direction of the tire. Friction is normally between 0 (no friction) and 1 (full friction) although friction can be a little bit higher than 1 because of the profile of a tire. On the X-axis: the slip angle (degrees) defined as angle between relative contact velocity and tire direction.
	/// </summary>
	[Serialize(4)]
	public LinearCurve mLateralFriction = new();

	/// <summary>
	/// How much torque (Nm) the brakes can apply to this wheel
	/// </summary>
	[Serialize(5)]
	public float mMaxBrakeTorque = 1500.0f;

	/// <summary>
	/// How much torque (Nm) the hand brake can apply to this wheel (usually only applied to the rear wheels)
	/// </summary>
	[Serialize(6)]
	public float mMaxHandBrakeTorque = 4000.0f;
}

/// <summary>
/// Wheel object specifically for WheeledVehicleController
/// </summary>
public class WheelWV : Wheel
{
	/// <summary>
	/// Constructor
	/// </summary>
	public WheelWV(WheelSettingsWV settings) : base(settings)
	{
		JPH.Assert(settings.mInertia >= 0.0f);
		JPH.Assert(settings.mAngularDamping >= 0.0f);
		JPH.Assert(MathF.Abs(settings.mMaxSteerAngle) <= 0.5f * JPH_PI);
		JPH.Assert(settings.mMaxBrakeTorque >= 0.0f);
		JPH.Assert(settings.mMaxHandBrakeTorque >= 0.0f);
	}

	/// <summary>
	/// Override GetSettings and cast to the correct class
	/// </summary>
	public WheelSettingsWV GetSettings() => (WheelSettingsWV)mSettings;

	/// <summary>
	/// Apply a torque (N m) to the wheel for a particular delta time
	/// </summary>
	public void ApplyTorque(float torque, float deltaTime) => mAngularVelocity += torque * deltaTime / GetSettings().mInertia;

	/// <summary>
	/// Update the wheel rotation based on the current angular velocity
	/// </summary>
	public void Update(uint wheelIndex, float deltaTime, VehicleConstraint constraint)
	{
		WheelSettingsWV settings = GetSettings();

		// Angular damping: dw/dt = -c * w
		// Solution: w(t) = w(0) * e^(-c * t) or w2 = w1 * e^(-c * dt)
		// Taylor expansion of e^(-c * dt) = 1 - c * dt + ...
		// Since dt is usually in the order of 1/60 and c is a low number too this approximation is good enough
		mAngularVelocity *= (0.0f < 1.0f - settings.mAngularDamping * deltaTime ? 1.0f - settings.mAngularDamping * deltaTime : 0.0f);

		// Update rotation of wheel
		mAngle = (mAngle + mAngularVelocity * deltaTime) % (2.0f * JPH_PI);

		if (mContactBody != null)
		{
			Body body = constraint.GetVehicleBody();

			// Calculate relative velocity between wheel contact point and floor
			Vec3 relative_velocity = body.GetPointVelocity(mContactPosition) - mContactPointVelocity;

			// Cancel relative velocity in the normal plane
			relative_velocity -= mContactNormal.Dot(relative_velocity) * mContactNormal;
			float relative_longitudinal_velocity = relative_velocity.Dot(mContactLongitudinal);

			// Calculate longitudinal friction based on difference between velocity of rolling wheel and drive surface
			float relative_longitudinal_velocity_denom = Sign(relative_longitudinal_velocity) * (1.0e-3f < MathF.Abs(relative_longitudinal_velocity) ? MathF.Abs(relative_longitudinal_velocity) : 1.0e-3f); // Ensure we don't divide by zero
			mLongitudinalSlip = MathF.Abs((mAngularVelocity * settings.mRadius - relative_longitudinal_velocity) / relative_longitudinal_velocity_denom);
			float longitudinal_slip_friction = settings.mLongitudinalFriction.GetValue(mLongitudinalSlip);

			// Calculate lateral friction based on slip angle
			float relative_velocity_len = relative_velocity.Length();
			mLateralSlip = relative_velocity_len < 1.0e-3f ? 0.0f : ACos(MathF.Abs(relative_longitudinal_velocity) / relative_velocity_len);
			float lateral_slip_angle = RadiansToDegrees(mLateralSlip);
			float lateral_slip_friction = settings.mLateralFriction.GetValue(lateral_slip_angle);

			// Tire friction
			VehicleConstraint.CombineFunction combine_friction = constraint.GetCombineFriction();
			mCombinedLongitudinalFriction = longitudinal_slip_friction;
			mCombinedLateralFriction = lateral_slip_friction;
			combine_friction(wheelIndex, ref mCombinedLongitudinalFriction, ref mCombinedLateralFriction, mContactBody, in mContactSubShapeID);
		}
		else
		{
			// No collision
			mLongitudinalSlip = 0.0f;
			mLateralSlip = 0.0f;
			mCombinedLongitudinalFriction = mCombinedLateralFriction = 0.0f;
		}
	}

	/// <summary>
	/// Velocity difference between ground and wheel relative to ground velocity
	/// </summary>
	public float mLongitudinalSlip = 0.0f;

	/// <summary>
	/// Angular difference (in radians) between ground and wheel relative to ground velocity
	/// </summary>
	public float mLateralSlip = 0.0f;

	/// <summary>
	/// Combined friction coefficient in longitudinal direction (combines terrain and tires)
	/// </summary>
	public float mCombinedLongitudinalFriction = 0.0f;

	/// <summary>
	/// Combined friction coefficient in lateral direction (combines terrain and tires)
	/// </summary>
	public float mCombinedLateralFriction = 0.0f;

	/// <summary>
	/// Amount of impulse that the brakes can apply to the floor (excluding friction)
	/// </summary>
	public float mBrakeImpulse = 0.0f;
}

/// <summary>
/// Settings of a vehicle with regular wheels
///
/// The properties in this controller are largely based on "Car Physics for Games" by Marco Monster.
/// See: https://www.asawicki.info/Mirror/Car%20Physics%20for%20Games/Car%20Physics%20for%20Games.html
/// </summary>
public class WheeledVehicleControllerSettings : VehicleControllerSettings
{
	// See: VehicleControllerSettings
	public override VehicleController ConstructController(VehicleConstraint constraint) => new WheeledVehicleController(this, constraint);

	// See: VehicleControllerSettings
	public override void SaveBinaryState(StreamOut stream)
	{
		mEngine.SaveBinaryState(stream);

		mTransmission.SaveBinaryState(stream);

		uint32 num_differentials = (uint32)mDifferentials.Count;
		stream.Write(num_differentials);
		foreach (VehicleDifferentialSettings d in mDifferentials)
			d.SaveBinaryState(stream);

		stream.Write(mDifferentialLimitedSlipRatio);
	}

	// See: VehicleControllerSettings
	public override void RestoreBinaryState(StreamIn stream)
	{
		mEngine.RestoreBinaryState(stream);

		mTransmission.RestoreBinaryState(stream);

		uint32 num_differentials = 0;
		stream.Read(ref num_differentials);
		mDifferentials.Resize((int)num_differentials);
		foreach (ref VehicleDifferentialSettings d in CollectionsMarshal.AsSpan(mDifferentials))
			d.RestoreBinaryState(stream);

		stream.Read(ref mDifferentialLimitedSlipRatio);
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
	/// List of differentials and their properties
	/// </summary>
	[Serialize(2)]
	public List<VehicleDifferentialSettings> mDifferentials = new();

	/// <summary>
	/// Ratio max / min average wheel speed of each differential (measured at the clutch). When the ratio is exceeded all torque gets distributed to the differential with the minimal average velocity. This allows implementing a limited slip differential between differentials. Set to FLT_MAX for an open differential. Value should be &gt; 1.
	/// </summary>
	[Serialize(3)]
	public float mDifferentialLimitedSlipRatio = 1.4f;
}

/// <summary>
/// Runtime controller class
/// </summary>
public class WheeledVehicleController : VehicleController
{
	/// <summary>
	/// Constructor
	/// </summary>
	public WheeledVehicleController(WheeledVehicleControllerSettings settings, VehicleConstraint constraint) : base(constraint)
	{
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
		JPH.Assert(settings.mTransmission.mClutchStrength > 0.0f);

		// Copy differential settings
		mDifferentials.Resize(settings.mDifferentials.Count);
		for (uint i = 0; i < (uint)mDifferentials.Count; ++i)
		{
			ref readonly VehicleDifferentialSettings d = ref CollectionsMarshal.AsSpan(settings.mDifferentials)[(int)i];
			mDifferentials[(int)i] = d;
			JPH.Assert(d.mDifferentialRatio > 0.0f);
			JPH.Assert(d.mLeftRightSplit >= 0.0f && d.mLeftRightSplit <= 1.0f);
			JPH.Assert(d.mEngineTorqueRatio >= 0.0f);
			JPH.Assert(d.mLimitedSlipRatio > 1.0f);
		}

		mDifferentialLimitedSlipRatio = settings.mDifferentialLimitedSlipRatio;
		JPH.Assert(mDifferentialLimitedSlipRatio > 1.0f);
	}

	/// <summary>
	/// Set input from driver
	/// </summary>
	/// <param name="forward">Value between -1 and 1 for auto transmission and value between 0 and 1 indicating desired driving direction and amount the gas pedal is pressed</param>
	/// <param name="right">Value between -1 and 1 indicating desired steering angle (1 = right)</param>
	/// <param name="brake">Value between 0 and 1 indicating how strong the brake pedal is pressed</param>
	/// <param name="handBrake">Value between 0 and 1 indicating how strong the hand brake is pulled</param>
	public void SetDriverInput(float forward, float right, float brake, float handBrake) { mForwardInput = forward; mRightInput = right; mBrakeInput = brake; mHandBrakeInput = handBrake; }

	/// <summary>
	/// Value between -1 and 1 for auto transmission and value between 0 and 1 indicating desired driving direction and amount the gas pedal is pressed
	/// </summary>
	public void SetForwardInput(float forward) => mForwardInput = forward;

	public float GetForwardInput() => mForwardInput;

	/// <summary>
	/// Value between -1 and 1 indicating desired steering angle (1 = right)
	/// </summary>
	public void SetRightInput(float right) => mRightInput = right;

	public float GetRightInput() => mRightInput;

	/// <summary>
	/// Value between 0 and 1 indicating how strong the brake pedal is pressed
	/// </summary>
	public void SetBrakeInput(float brake) => mBrakeInput = brake;

	public float GetBrakeInput() => mBrakeInput;

	/// <summary>
	/// Value between 0 and 1 indicating how strong the hand brake is pulled
	/// </summary>
	public void SetHandBrakeInput(float handBrake) => mHandBrakeInput = handBrake;

	public float GetHandBrakeInput() => mHandBrakeInput;

	/// <summary>
	/// Get current engine state
	/// </summary>
	// const overload of GetEngine(): same C# signature, not declared
	// const VehicleEngine & GetEngine() const { return mEngine; }

	/// <summary>
	/// Get current engine state (writable interface, allows you to make changes to the configuration which will take effect the next time step)
	/// </summary>
	public VehicleEngine GetEngine() => mEngine;

	/// <summary>
	/// Get current transmission state
	/// </summary>
	// const overload of GetTransmission(): same C# signature, not declared
	// const VehicleTransmission & GetTransmission() const { return mTransmission; }

	/// <summary>
	/// Get current transmission state (writable interface, allows you to make changes to the configuration which will take effect the next time step)
	/// </summary>
	public VehicleTransmission GetTransmission() => mTransmission;

	/// <summary>
	/// Get the differentials this vehicle has
	/// </summary>
	// const overload of GetDifferentials(): same C# signature, not declared
	// const Differentials & GetDifferentials() const { return mDifferentials; }

	/// <summary>
	/// Get the differentials this vehicle has (writable interface, allows you to make changes to the configuration which will take effect the next time step)
	/// </summary>
	public List<VehicleDifferentialSettings> GetDifferentials() => mDifferentials;

	/// <summary>
	/// Ratio max / min average wheel speed of each differential (measured at the clutch).
	/// </summary>
	public float GetDifferentialLimitedSlipRatio() => mDifferentialLimitedSlipRatio;

	public void SetDifferentialLimitedSlipRatio(float v) => mDifferentialLimitedSlipRatio = v;

	/// <summary>
	/// Get the average wheel speed of all driven wheels (measured at the clutch)
	/// </summary>
	public float GetWheelSpeedAtClutch()
	{
		float wheel_speed_at_clutch = 0.0f;
		int num_driven_wheels = 0;
		foreach (VehicleDifferentialSettings d in mDifferentials)
		{
			int[] wheels = [d.mLeftWheel, d.mRightWheel];
			foreach (int w in wheels)
				if (w >= 0)
				{
					wheel_speed_at_clutch += mConstraint.GetWheel((uint)w).GetAngularVelocity() * d.mDifferentialRatio;
					num_driven_wheels++;
				}
		}
		return wheel_speed_at_clutch / (float)num_driven_wheels * VehicleEngine.cAngularVelocityToRPM * mTransmission.GetCurrentRatio();
	}

	/// <summary>
	/// Calculate max tire impulses by combining friction, slip, and suspension impulse. Note that the actual applied impulse may be lower (e.g. when the vehicle is stationary on a horizontal surface the actual impulse applied will be 0).
	/// </summary>
	// C++ alias TireMaxImpulseCallback is std::function with float & parameters, which has no System.Action form
	// using TireMaxImpulseCallback = function<void(uint inWheelIndex, float &outLongitudinalImpulse, float &outLateralImpulse, float inSuspensionImpulse, float inLongitudinalFriction, float inLateralFriction, float inLongitudinalSlip, float inLateralSlip, float inDeltaTime)>;
	public delegate void TireMaxImpulseCallback(uint wheelIndex, out float longitudinalImpulse, out float lateralImpulse, float suspensionImpulse, float longitudinalFriction, float lateralFriction, float longitudinalSlip, float lateralSlip, float deltaTime);

	public TireMaxImpulseCallback GetTireMaxImpulseCallback() => mTireMaxImpulseCallback;

	public void SetTireMaxImpulseCallback(TireMaxImpulseCallback tireMaxImpulseCallback) => mTireMaxImpulseCallback = tireMaxImpulseCallback;

#if JPH_DEBUG_RENDERER
	/// <summary>
	/// Debug drawing of RPM meter
	/// </summary>
	public void SetRPMMeter(Vec3Arg position, float size) { mRPMMeterPosition = position; mRPMMeterSize = size; }
#endif // JPH_DEBUG_RENDERER

	// See: VehicleController
	public override VehicleControllerSettings GetSettings()
	{
		WheeledVehicleControllerSettings settings = new();
		ToSettings(settings);
		return settings;
	}

	/// <summary>
	/// Convert controller back to settings
	/// </summary>
	protected void ToSettings(WheeledVehicleControllerSettings settings)
	{
		settings.mEngine = new VehicleEngineSettings(mEngine);
		settings.mTransmission = new VehicleTransmissionSettings(mTransmission);
		settings.mDifferentials = new List<VehicleDifferentialSettings>(mDifferentials);
		settings.mDifferentialLimitedSlipRatio = mDifferentialLimitedSlipRatio;
	}

	// See: VehicleController
	internal override Wheel ConstructWheel(WheelSettings wheel)
	{
		JPH.Assert(wheel is WheelSettingsWV);
		return new WheelWV((WheelSettingsWV)wheel);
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
		foreach (Wheel w_base in mConstraint.GetWheels())
		{
			WheelWV w = (WheelWV)w_base;

			// Set steering angle
			w.SetSteerAngle(-mRightInput * w.GetSettings().mMaxSteerAngle);
		}
	}

	/// <summary>
	/// Struct that contains information about driven differentials (i.e. that have wheels connected)
	/// </summary>
	private struct PostCollide_DrivenDifferential
	{
		// Holds a copy of the list element; the source holds a pointer to it. Nothing writes mDifferentials between collection and use in PostCollide.
		public VehicleDifferentialSettings mDifferential;
		public float mAngularVelocity;
		public float mClutchToDifferentialTorqueRatio;
		public float mTempTorqueFactor;
	}

	/// <summary>
	/// Struct that collects information about the wheels that connect to the engine
	/// </summary>
	private struct PostCollide_DrivenWheel
	{
		public WheelWV mWheel;
		public float mClutchToWheelRatio;
		public float mClutchToWheelTorqueRatio;
		public float mEstimatedAngularImpulse;
	}

	// See: VehicleController
	internal override void PostCollide(float deltaTime, PhysicsSystem physicsSystem)
	{
		// Remember old RPM so we can detect if we're increasing or decreasing
		float old_engine_rpm = mEngine.GetCurrentRPM();

		Wheels wheels = mConstraint.GetWheels();

		// Update wheel angle, do this before applying torque to the wheels (as friction will slow them down again)
		for (uint wheel_index = 0, num_wheels = (uint)wheels.Count; wheel_index < num_wheels; ++wheel_index)
		{
			WheelWV w = (WheelWV)wheels[(int)wheel_index];
			w.Update(wheel_index, deltaTime, mConstraint);
		}

		// In auto transmission mode, don't accelerate the engine when switching gears
		float forward_input = MathF.Abs(mForwardInput);
		if (mTransmission.mMode == ETransmissionMode.Auto)
			forward_input *= mTransmission.GetClutchFriction();

		// Apply engine damping
		mEngine.ApplyDamping(deltaTime);

		// Calculate engine torque
		float engine_torque = mEngine.GetTorque(forward_input);

		// Collect driven differentials and their speeds
		List<PostCollide_DrivenDifferential> driven_differentials = new();
		driven_differentials.EnsureCapacity(mDifferentials.Count);
		float differential_omega_min = FLT_MAX, differential_omega_max = 0.0f;
		foreach (VehicleDifferentialSettings d in mDifferentials)
		{
			float avg_omega = 0.0f;
			int avg_omega_denom = 0;
			int[] indices = [d.mLeftWheel, d.mRightWheel];
			foreach (int idx in indices)
				if (idx != -1)
				{
					avg_omega += wheels[idx].GetAngularVelocity();
					avg_omega_denom++;
				}

			if (avg_omega_denom > 0)
			{
				avg_omega = MathF.Abs(avg_omega * d.mDifferentialRatio / (float)avg_omega_denom); // ignoring that the differentials may be rotating in different directions
				driven_differentials.Add(new PostCollide_DrivenDifferential { mDifferential = d, mAngularVelocity = avg_omega, mClutchToDifferentialTorqueRatio = d.mEngineTorqueRatio, mTempTorqueFactor = 0 });

				// Remember min and max velocity
				differential_omega_min = (avg_omega < differential_omega_min ? avg_omega : differential_omega_min);
				differential_omega_max = (differential_omega_max < avg_omega ? avg_omega : differential_omega_max);
			}
		}

		if (mDifferentialLimitedSlipRatio < FLT_MAX                 // Limited slip differential needs to be turned on
			&& differential_omega_max > differential_omega_min)     // There needs to be a velocity difference
		{
			// Calculate factor based on relative speed of a differential
			float sum_factor = 0.0f;
			foreach (ref PostCollide_DrivenDifferential d in CollectionsMarshal.AsSpan(driven_differentials))
			{
				// Differential with max velocity gets factor 0, differential with min velocity 1
				d.mTempTorqueFactor = (differential_omega_max - d.mAngularVelocity) / (differential_omega_max - differential_omega_min);
				sum_factor += d.mTempTorqueFactor;
			}

			// Normalize the result
			foreach (ref PostCollide_DrivenDifferential d in CollectionsMarshal.AsSpan(driven_differentials))
				d.mTempTorqueFactor /= sum_factor;

			// Prevent div by zero
			differential_omega_min = (1.0e-3f < differential_omega_min ? differential_omega_min : 1.0e-3f);
			differential_omega_max = (1.0e-3f < differential_omega_max ? differential_omega_max : 1.0e-3f);

			// Map into a value that is 0 when the wheels are turning at an equal rate and 1 when the wheels are turning at mDifferentialLimitedSlipRatio
			float alpha = (1.0f < (differential_omega_max / differential_omega_min - 1.0f) / (mDifferentialLimitedSlipRatio - 1.0f) ? 1.0f : (differential_omega_max / differential_omega_min - 1.0f) / (mDifferentialLimitedSlipRatio - 1.0f));
			JPH.Assert(alpha >= 0.0f);
			float one_min_alpha = 1.0f - alpha;

			// Update torque ratio for all differentials
			foreach (ref PostCollide_DrivenDifferential d in CollectionsMarshal.AsSpan(driven_differentials))
				d.mClutchToDifferentialTorqueRatio = one_min_alpha * d.mClutchToDifferentialTorqueRatio + alpha * d.mTempTorqueFactor;
		}

#if JPH_ENABLE_ASSERTS
		// Assert the values add up to 1
		float sum_torque_factors = 0.0f;
		foreach (ref PostCollide_DrivenDifferential d in CollectionsMarshal.AsSpan(driven_differentials))
			sum_torque_factors += d.mClutchToDifferentialTorqueRatio;
		JPH.Assert(MathF.Abs(sum_torque_factors - 1.0f) < 1.0e-6f);
#endif // JPH_ENABLE_ASSERTS

		List<PostCollide_DrivenWheel> driven_wheels = new();
		driven_wheels.EnsureCapacity(wheels.Count);

		// Collect driven wheels
		float transmission_ratio = mTransmission.GetCurrentRatio();
		foreach (PostCollide_DrivenDifferential dd in driven_differentials)
		{
			VehicleDifferentialSettings d = dd.mDifferential;

			WheelWV wl = d.mLeftWheel != -1 ? (WheelWV)wheels[d.mLeftWheel] : null;
			WheelWV wr = d.mRightWheel != -1 ? (WheelWV)wheels[d.mRightWheel] : null;

			float clutch_to_wheel_ratio = transmission_ratio * d.mDifferentialRatio;

			if (wl != null && wr != null)
			{
				// Calculate torque ratio
				float ratio_l, ratio_r;
				d.CalculateTorqueRatio(wl.GetAngularVelocity(), wr.GetAngularVelocity(), out ratio_l, out ratio_r);

				// Add both wheels
				driven_wheels.Add(new PostCollide_DrivenWheel { mWheel = wl, mClutchToWheelRatio = clutch_to_wheel_ratio, mClutchToWheelTorqueRatio = dd.mClutchToDifferentialTorqueRatio * ratio_l, mEstimatedAngularImpulse = 0.0f });
				driven_wheels.Add(new PostCollide_DrivenWheel { mWheel = wr, mClutchToWheelRatio = clutch_to_wheel_ratio, mClutchToWheelTorqueRatio = dd.mClutchToDifferentialTorqueRatio * ratio_r, mEstimatedAngularImpulse = 0.0f });
			}
			else if (wl != null)
			{
				// Only left wheel, all power to left
				driven_wheels.Add(new PostCollide_DrivenWheel { mWheel = wl, mClutchToWheelRatio = clutch_to_wheel_ratio, mClutchToWheelTorqueRatio = dd.mClutchToDifferentialTorqueRatio, mEstimatedAngularImpulse = 0.0f });
			}
			else if (wr != null)
			{
				// Only right wheel, all power to right
				driven_wheels.Add(new PostCollide_DrivenWheel { mWheel = wr, mClutchToWheelRatio = clutch_to_wheel_ratio, mClutchToWheelTorqueRatio = dd.mClutchToDifferentialTorqueRatio, mEstimatedAngularImpulse = 0.0f });
			}
		}

		bool solved = false;
		if (driven_wheels.Count != 0)
		{
			// Define the torque at the clutch at time t as:
			//
			// tc(t):=S*(we(t)-sum(R(j)*ww(j,t),j,1,N)/N)
			//
			// Where:
			// S is the total strength of clutch (= friction * strength)
			// we(t) is the engine angular velocity at time t
			// R(j) is the total gear ratio of clutch to wheel for wheel j
			// ww(j,t) is the angular velocity of wheel j at time t
			// N is the amount of wheels
			//
			// The torque that increases the engine angular velocity at time t is:
			//
			// te(t):=TE-tc(t)
			//
			// Where:
			// TE is the torque delivered by the engine
			//
			// The torque that increases the wheel angular velocity for wheel i at time t is:
			//
			// tw(i,t):=TW(i)+R(i)*F(i)*tc(t)
			//
			// Where:
			// TW(i) is the torque applied to the wheel outside of the engine (brake + torque due to friction with the ground)
			// F(i) is the fraction of the engine torque applied from engine to wheel i
			//
			// Because the angular acceleration and torque are connected through: Torque = I * dw/dt
			//
			// We have the angular acceleration of the engine at time t:
			//
			// ddt_we(t):=te(t)/Ie
			//
			// Where:
			// Ie is the inertia of the engine
			//
			// We have the angular acceleration of wheel i at time t:
			//
			// ddt_ww(i,t):=tw(i,t)/Iw(i)
			//
			// Where:
			// Iw(i) is the inertia of wheel i
			//
			// We could take a simple Euler step to calculate the resulting accelerations but because the system is very stiff this turns out to be unstable, so we need to use implicit Euler instead:
			//
			// we(t+dt)=we(t)+dt*ddt_we(t+dt)
			//
			// and:
			//
			// ww(i,t+dt)=ww(i,t)+dt*ddt_ww(i,t+dt)
			//
			// Expanding both equations (the equations above are in wxMaxima format and this can easily be done by expand(%)):
			//
			// For wheel:
			//
			// ww(i,t+dt) + (S*dt*F(i)*R(i)*sum(R(j)*ww(j,t+dt),j,1,N))/(N*Iw(i)) - (S*dt*F(i)*R(i)*we(t+dt))/Iw(i) = ww(i,t)+(dt*TW(i))/Iw(i)
			//
			// For engine:
			//
			// we(t+dt) + (S*dt*we(t+dt))/Ie - (S*dt*sum(R(j)*ww(j,t+dt),j,1,N))/(Ie*N) = we(t)+(TE*dt)/Ie
			//
			// Defining a vector w(t) = (ww(1, t), ww(2, t), ..., ww(N, t), we(t)) we can write both equations as a matrix multiplication:
			//
			// a * w(t + dt) = b
			//
			// We then invert the matrix to get the new angular velocities.

			// Dimension of matrix is N + 1
			int n = (int)driven_wheels.Count + 1;

			// Last column of w is for the engine angular velocity
			int engine = n - 1;

			// Define a and b
			DynMatrix a = new((uint)n, (uint)n);
			DynMatrix b = new((uint)n, 1);

			// Get number of driven wheels as a float
			float num_driven_wheels_float = (float)driven_wheels.Count;

			// Angular velocity of engine
			float w_engine = mEngine.GetAngularVelocity();

			// Calculate the total strength of the clutch
			float clutch_strength = transmission_ratio != 0.0f ? mTransmission.GetClutchFriction() * mTransmission.mClutchStrength : 0.0f;

			// dt / Ie
			float dt_div_ie = deltaTime / mEngine.mInertia;

			// Calculate scale factor for impulses based on previous delta time
			float impulse_scale = mPreviousDeltaTime > 0.0f ? deltaTime / mPreviousDeltaTime : 0.0f;

			// Iterate the rows for the wheels
			for (int i = 0; i < (int)driven_wheels.Count; ++i)
			{
				ref PostCollide_DrivenWheel w_i = ref CollectionsMarshal.AsSpan(driven_wheels)[i];
				WheelSettingsWV settings = w_i.mWheel.GetSettings();

				// Get wheel inertia
				float inertia = settings.mInertia;

				// S * R(i)
				float s_r = clutch_strength * w_i.mClutchToWheelRatio;

				// dt * S * R(i) * F(i) / Iw
				float dt_s_r_f_div_iw = deltaTime * s_r * w_i.mClutchToWheelTorqueRatio / inertia;

				// Fill in the columns of a for wheel j
				for (int j = 0; j < (int)driven_wheels.Count; ++j)
				{
					ref readonly PostCollide_DrivenWheel w_j = ref CollectionsMarshal.AsSpan(driven_wheels)[j];
					a[(uint)i, (uint)j] = dt_s_r_f_div_iw * w_j.mClutchToWheelRatio / num_driven_wheels_float;
				}

				// Add ww(i, t+dt)
				a[(uint)i, (uint)i] += 1.0f;

				// Add the column for the engine
				a[(uint)i, (uint)engine] = -dt_s_r_f_div_iw;

				// Calculate external angular impulse operating on the wheel: TW(i) * dt
				float dt_tw = 0.0f;

				// Combine brake with hand brake torque
				float brake_torque = mBrakeInput * settings.mMaxBrakeTorque + mHandBrakeInput * settings.mMaxHandBrakeTorque;
				if (brake_torque > 0.0f)
				{
					// We're braking
					// Calculate brake angular impulse
					float sign;
					if (w_i.mWheel.GetAngularVelocity() != 0.0f)
						sign = Sign(w_i.mWheel.GetAngularVelocity());
					else
						sign = Sign(mTransmission.GetCurrentRatio()); // When wheels have locked up use the transmission ratio to determine the sign
					dt_tw = sign * deltaTime * brake_torque;
				}

				if (w_i.mWheel.HasContact())
				{
					// We have wheel contact with the floor
					// Note that we don't know the torque due to the ground contact yet, so we use the impulse applied from the last frame to estimate it
					// Wheel torque TW = force * radius = lambda / dt * radius
					dt_tw += impulse_scale * w_i.mWheel.GetLongitudinalLambda() * settings.mRadius;
				}

				w_i.mEstimatedAngularImpulse = dt_tw;

				// Fill in the constant b = ww(i,t)+(dt*TW(i))/Iw(i)
				b[(uint)i, 0] = w_i.mWheel.GetAngularVelocity() - dt_tw / inertia;

				// To avoid looping over the wheels again, we also fill in the wheel columns of the engine row here
				a[(uint)engine, (uint)i] = -dt_div_ie * s_r / num_driven_wheels_float;
			}

			// Finalize the engine row
			a[(uint)engine, (uint)engine] = (1.0f + dt_div_ie * clutch_strength);
			b[(uint)engine, 0] = w_engine + dt_div_ie * engine_torque;

			// Solve the linear equation
			if (GaussianElimination(ref a, ref b))
			{
				// Update the angular velocities for the wheels
				for (int i = 0; i < (int)driven_wheels.Count; ++i)
				{
					ref PostCollide_DrivenWheel w_i = ref CollectionsMarshal.AsSpan(driven_wheels)[i];
					WheelSettingsWV settings = w_i.mWheel.GetSettings();

					// Get solved wheel angular velocity
					float angular_velocity = b[(uint)i, 0];

					// We estimated TW and applied it in the equation above, but we haven't actually applied this torque yet so we undo it here.
					// It will be applied when we solve the actual braking / the constraints with the floor.
					angular_velocity += w_i.mEstimatedAngularImpulse / settings.mInertia;

					// Update angular velocity
					w_i.mWheel.SetAngularVelocity(angular_velocity);
				}

				// Update the engine RPM
				mEngine.SetCurrentRPM(b[(uint)engine, 0] * VehicleEngine.cAngularVelocityToRPM);

				// The speeds have been solved
				solved = true;
			}
			else
			{
				JPH.Assert(false, "New engine/wheel speeds could not be calculated!");
			}
		}

		if (!solved)
		{
			// Engine not connected to wheels, apply all torque to engine rotation
			mEngine.ApplyTorque(engine_torque, deltaTime);
		}

		// Calculate if any of the wheels are slipping, this is used to prevent gear switching
		bool wheels_slipping = false;
		foreach (PostCollide_DrivenWheel w in driven_wheels)
			wheels_slipping |= w.mClutchToWheelTorqueRatio > 0.0f && (!w.mWheel.HasContact() || w.mWheel.mLongitudinalSlip > 0.1f);

		// Only allow shifting up when we're not slipping and we're increasing our RPM.
		// After a jump, we have a very high engine RPM but once we hit the ground the RPM should be decreasing and we don't want to shift up
		// during that time.
		bool can_shift_up = !wheels_slipping && mEngine.GetCurrentRPM() >= old_engine_rpm;

		// Update transmission
		mTransmission.Update(deltaTime, mEngine.GetCurrentRPM(), mForwardInput, can_shift_up);

		// Braking
		foreach (Wheel w_base in wheels)
		{
			WheelWV w = (WheelWV)w_base;
			WheelSettingsWV settings = w.GetSettings();

			// Combine brake with hand brake torque
			float brake_torque = mBrakeInput * settings.mMaxBrakeTorque + mHandBrakeInput * settings.mMaxHandBrakeTorque;
			if (brake_torque > 0.0f)
			{
				// Calculate how much torque is needed to stop the wheels from rotating in this time step
				float brake_torque_to_lock_wheels = MathF.Abs(w.GetAngularVelocity()) * settings.mInertia / deltaTime;
				if (brake_torque > brake_torque_to_lock_wheels)
				{
					// Wheels are locked
					w.SetAngularVelocity(0.0f);
					w.mBrakeImpulse = (brake_torque - brake_torque_to_lock_wheels) * deltaTime / settings.mRadius;
				}
				else
				{
					// Slow down the wheels
					w.ApplyTorque(-Sign(w.GetAngularVelocity()) * brake_torque, deltaTime);
					w.mBrakeImpulse = 0.0f;
				}
			}
			else
			{
				// Not braking
				w.mBrakeImpulse = 0.0f;
			}
		}

		// Remember previous delta time so we can scale the impulses correctly
		mPreviousDeltaTime = deltaTime;
	}

	// See: VehicleController
	internal override bool SolveLongitudinalAndLateralConstraints(float deltaTime)
	{
		bool impulse = false;

		Span<float> max_lateral_friction_impulse = stackalloc float[mConstraint.GetWheels().Count];

		uint wheel_index = 0;
		foreach (Wheel w_base in mConstraint.GetWheels())
		{
			if (w_base.HasContact())
			{
				WheelWV w = (WheelWV)w_base;
				WheelSettingsWV settings = w.GetSettings();

				// Calculate max impulse that we can apply on the ground
				float max_longitudinal_friction_impulse;
				mTireMaxImpulseCallback(wheel_index,
					out max_longitudinal_friction_impulse, out max_lateral_friction_impulse[(int)wheel_index], w.GetSuspensionLambda(),
					w.mCombinedLongitudinalFriction, w.mCombinedLateralFriction, w.mLongitudinalSlip, w.mLateralSlip, deltaTime);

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
					// Assume we want to apply an angular impulse that makes the delta velocity between wheel and ground zero in one time step, calculate the amount of linear impulse needed to do that
					float desired_angular_velocity = relative_longitudinal_velocity / settings.mRadius;
					float linear_impulse = (w.GetAngularVelocity() - desired_angular_velocity) * settings.mInertia / settings.mRadius;

					// Limit the impulse by max tire friction
					float prev_lambda = w.GetLongitudinalLambda();
					min_longitudinal_impulse = max_longitudinal_impulse = Clamp(prev_lambda + linear_impulse, -max_longitudinal_friction_impulse, max_longitudinal_friction_impulse);

					// Longitudinal impulse
					impulse |= w.SolveLongitudinalConstraintPart(mConstraint, min_longitudinal_impulse, max_longitudinal_impulse);

					// Update the angular velocity of the wheels according to the lambda that was applied
					w.SetAngularVelocity(w.GetAngularVelocity() - (w.GetLongitudinalLambda() - prev_lambda) * settings.mRadius / settings.mInertia);
				}
			}
			++wheel_index;
		}

		wheel_index = 0;
		foreach (Wheel w_base in mConstraint.GetWheels())
		{
			if (w_base.HasContact())
			{
				WheelWV w = (WheelWV)w_base;

				// Lateral friction
				float max_lateral_impulse = max_lateral_friction_impulse[(int)wheel_index];
				impulse |= w.SolveLateralConstraintPart(mConstraint, -max_lateral_impulse, max_lateral_impulse);
			}
			++wheel_index;
		}

		return impulse;
	}

#if JPH_DEBUG_RENDERER
	// See: VehicleController
	internal override void Draw(DebugRenderer renderer)
	{
		float constraint_size = mConstraint.GetDrawConstraintSize();

		// Draw RPM
		Body body = mConstraint.GetVehicleBody();
		Vec3 rpm_meter_up = body.GetRotation() * mConstraint.GetLocalUp();
		RVec3 rpm_meter_pos = body.GetPosition() + body.GetRotation() * mRPMMeterPosition;
		Vec3 rpm_meter_fwd = body.GetRotation() * mConstraint.GetLocalForward();
		mEngine.DrawRPM(renderer, rpm_meter_pos, rpm_meter_fwd, rpm_meter_up, mRPMMeterSize, mTransmission.mShiftDownRPM, mTransmission.mShiftUpRPM);

		if (mTransmission.GetCurrentRatio() != 0.0f)
		{
			// Calculate average wheel speed at clutch
			float wheel_speed_at_clutch = GetWheelSpeedAtClutch();

			// Draw the average wheel speed measured at clutch to compare engine RPM with wheel RPM
			renderer.DrawLine(rpm_meter_pos, rpm_meter_pos + Quat.sRotation(rpm_meter_fwd, mEngine.ConvertRPMToAngle(wheel_speed_at_clutch)) * (rpm_meter_up * 1.1f * mRPMMeterSize), Color.sYellow);
		}

		// Draw current vehicle state
		string status = string.Create(CultureInfo.InvariantCulture, $"Forward: {(double)mForwardInput:F1}, Right: {(double)mRightInput:F1}\nBrake: {(double)mBrakeInput:F1}, HandBrake: {(double)mHandBrakeInput:F1}\nGear: {mTransmission.GetCurrentGear()}, Clutch: {(double)mTransmission.GetClutchFriction():F1}\nEngineRPM: {(double)mEngine.GetCurrentRPM():F0}, V: {(double)body.GetLinearVelocity().Length() * 3.6:F1} km/h");
		renderer.DrawText3D(body.GetPosition(), status, Color.sWhite, constraint_size);

		RMat44 body_transform = body.GetWorldTransform();

		foreach (Wheel w_base in mConstraint.GetWheels())
		{
			WheelWV w = (WheelWV)w_base;
			WheelSettings settings = w.GetSettings();

			// Calculate where the suspension attaches to the body in world space
			RVec3 ws_position = body_transform * settings.mPosition;
			Vec3 ws_direction = body_transform.Multiply3x3(settings.mSuspensionDirection);

			// Draw suspension
			RVec3 min_suspension_pos = ws_position + ws_direction * settings.mSuspensionMinLength;
			RVec3 max_suspension_pos = ws_position + ws_direction * settings.mSuspensionMaxLength;
			renderer.DrawLine(ws_position, min_suspension_pos, Color.sRed);
			renderer.DrawLine(min_suspension_pos, max_suspension_pos, Color.sGreen);

			// Draw current length
			RVec3 wheel_pos = ws_position + ws_direction * w.GetSuspensionLength();
			renderer.DrawMarker(wheel_pos, w.GetSuspensionLength() < settings.mSuspensionMinLength ? Color.sRed : Color.sGreen, constraint_size);

			// Draw wheel basis
			Vec3 wheel_forward, wheel_up, wheel_right;
			mConstraint.GetWheelLocalBasis(w, out wheel_forward, out wheel_up, out wheel_right);
			wheel_forward = body_transform.Multiply3x3(wheel_forward);
			wheel_up = body_transform.Multiply3x3(wheel_up);
			wheel_right = body_transform.Multiply3x3(wheel_right);
			Vec3 steering_axis = body_transform.Multiply3x3(settings.mSteeringAxis);
			renderer.DrawLine(wheel_pos, wheel_pos + wheel_forward, Color.sRed);
			renderer.DrawLine(wheel_pos, wheel_pos + wheel_up, Color.sGreen);
			renderer.DrawLine(wheel_pos, wheel_pos + wheel_right, Color.sBlue);
			renderer.DrawLine(wheel_pos, wheel_pos + steering_axis, Color.sYellow);

			// Draw wheel
			RMat44 wheel_transform = new RMat44(new Vec4(wheel_up, 0.0f), new Vec4(wheel_right, 0.0f), new Vec4(wheel_forward, 0.0f), wheel_pos);
			wheel_transform.SetRotation(wheel_transform.GetRotation() * Mat44.sRotationY(-w.GetRotationAngle()));
			renderer.DrawCylinder(wheel_transform, settings.mWidth * 0.5f, settings.mRadius, w.GetSuspensionLength() <= settings.mSuspensionMinLength ? Color.sRed : Color.sGreen, DebugRenderer.ECastShadow.Off, DebugRenderer.EDrawMode.Wireframe);

			if (w.HasContact())
			{
				// Draw contact
				renderer.DrawLine(w.GetContactPosition(), w.GetContactPosition() + w.GetContactNormal(), Color.sYellow);
				renderer.DrawLine(w.GetContactPosition(), w.GetContactPosition() + w.GetContactLongitudinal(), Color.sRed);
				renderer.DrawLine(w.GetContactPosition(), w.GetContactPosition() + w.GetContactLateral(), Color.sBlue);

				DebugRenderer.sInstance.DrawText3D(wheel_pos, string.Create(CultureInfo.InvariantCulture, $"W: {(double)w.GetAngularVelocity():F1}, S: {(double)w.GetSuspensionLength():F2}\nSlipLateral: {(double)RadiansToDegrees(w.mLateralSlip):F1}, SlipLong: {(double)w.mLongitudinalSlip:F2}\nFrLateral: {(double)w.mCombinedLateralFriction:F1}, FrLong: {(double)w.mCombinedLongitudinalFriction:F1}"), Color.sWhite, constraint_size);
			}
			else
			{
				// Draw 'no hit'
				DebugRenderer.sInstance.DrawText3D(wheel_pos, string.Create(CultureInfo.InvariantCulture, $"W: {(double)w.GetAngularVelocity():F1}"), Color.sRed, constraint_size);
			}
		}
	}
#endif // JPH_DEBUG_RENDERER

	// See: VehicleController
	internal override void SaveState(StateRecorder stream)
	{
		stream.Write(mForwardInput);
		stream.Write(mRightInput);
		stream.Write(mBrakeInput);
		stream.Write(mHandBrakeInput);
		stream.Write(mPreviousDeltaTime);

		mEngine.SaveState(stream);
		mTransmission.SaveState(stream);
	}

	// See: VehicleController
	internal override void RestoreState(StateRecorder stream)
	{
		stream.Read(ref mForwardInput);
		stream.Read(ref mRightInput);
		stream.Read(ref mBrakeInput);
		stream.Read(ref mHandBrakeInput);
		stream.Read(ref mPreviousDeltaTime);

		mEngine.RestoreState(stream);
		mTransmission.RestoreState(stream);
	}

	// Control information
	/// <summary>
	/// Value between -1 and 1 for auto transmission and value between 0 and 1 indicating desired driving direction and amount the gas pedal is pressed
	/// </summary>
	protected float mForwardInput = 0.0f;

	/// <summary>
	/// Value between -1 and 1 indicating desired steering angle
	/// </summary>
	protected float mRightInput = 0.0f;

	/// <summary>
	/// Value between 0 and 1 indicating how strong the brake pedal is pressed
	/// </summary>
	protected float mBrakeInput = 0.0f;

	/// <summary>
	/// Value between 0 and 1 indicating how strong the hand brake is pulled
	/// </summary>
	protected float mHandBrakeInput = 0.0f;

	// Simulation information
	/// <summary>
	/// Engine state of the vehicle
	/// </summary>
	protected VehicleEngine mEngine = new();

	/// <summary>
	/// Transmission state of the vehicle
	/// </summary>
	protected VehicleTransmission mTransmission = new();

	/// <summary>
	/// Differential states of the vehicle
	/// </summary>
	protected List<VehicleDifferentialSettings> mDifferentials = new();

	/// <summary>
	/// Ratio max / min average wheel speed of each differential (measured at the clutch).
	/// </summary>
	protected float mDifferentialLimitedSlipRatio;

	/// <summary>
	/// Delta time of the last step
	/// </summary>
	protected float mPreviousDeltaTime = 0.0f;

	// Callback that calculates the max impulse that the tire can apply to the ground
	protected TireMaxImpulseCallback mTireMaxImpulseCallback =
		(uint _, out float longitudinalImpulse, out float lateralImpulse, float suspensionImpulse, float longitudinalFriction, float lateralFriction, float _, float _, float _) =>
		{
			longitudinalImpulse = longitudinalFriction * suspensionImpulse;
			lateralImpulse = lateralFriction * suspensionImpulse;
		};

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
