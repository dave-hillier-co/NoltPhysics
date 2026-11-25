// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Settings of a two wheeled motorcycle (adds a spring to balance the motorcycle)
/// Note: The motor cycle controller is still in development and may need a lot of tweaks/hacks to work properly!
/// </summary>
public class MotorcycleControllerSettings : WheeledVehicleControllerSettings
{
	// See: VehicleControllerSettings
	public override VehicleController ConstructController(VehicleConstraint inConstraint)
	{
		return new MotorcycleController(this, inConstraint);
	}

	public override void SaveBinaryState(StreamOut inStream)
	{
		base.SaveBinaryState(inStream);

		inStream.Write(mMaxLeanAngle);
		inStream.Write(mLeanSpringConstant);
		inStream.Write(mLeanSpringDamping);
		inStream.Write(mLeanSpringIntegrationCoefficient);
		inStream.Write(mLeanSpringIntegrationCoefficientDecay);
		inStream.Write(mLeanSmoothingFactor);
	}

	public override void RestoreBinaryState(StreamIn inStream)
	{
		base.RestoreBinaryState(inStream);

		inStream.Read(ref mMaxLeanAngle);
		inStream.Read(ref mLeanSpringConstant);
		inStream.Read(ref mLeanSpringDamping);
		inStream.Read(ref mLeanSpringIntegrationCoefficient);
		inStream.Read(ref mLeanSpringIntegrationCoefficientDecay);
		inStream.Read(ref mLeanSmoothingFactor);
	}

	/// <summary>
	/// How far we're willing to make the bike lean over in turns (in radians)
	/// </summary>
	[Serialize(0)]
	public float mMaxLeanAngle = DegreesToRadians(45.0f);

	/// <summary>
	/// Spring constant for the lean spring
	/// </summary>
	[Serialize(1)]
	public float mLeanSpringConstant = 5000.0f;

	/// <summary>
	/// Spring damping constant for the lean spring
	/// </summary>
	[Serialize(2)]
	public float mLeanSpringDamping = 1000.0f;

	/// <summary>
	/// The lean spring applies an additional force equal to this coefficient * Integral(delta angle, 0, t), this effectively makes the lean spring a PID controller
	/// </summary>
	[Serialize(3)]
	public float mLeanSpringIntegrationCoefficient = 0.0f;

	/// <summary>
	/// How much to decay the angle integral when the wheels are not touching the floor: new_value = e^(-decay * t) * initial_value
	/// </summary>
	[Serialize(4)]
	public float mLeanSpringIntegrationCoefficientDecay = 4.0f;

	/// <summary>
	/// How much to smooth the lean angle (0 = no smoothing, 1 = lean angle never changes)
	/// Note that this is frame rate dependent because the formula is: smoothing_factor * previous + (1 - smoothing_factor) * current
	/// </summary>
	[Serialize(5)]
	public float mLeanSmoothingFactor = 0.8f;
}

/// <summary>
/// Runtime controller class
/// </summary>
public class MotorcycleController : WheeledVehicleController
{
	/// <summary>
	/// Constructor
	/// </summary>
	public MotorcycleController(MotorcycleControllerSettings inSettings, VehicleConstraint inConstraint) : base(inSettings, inConstraint)
	{
		mMaxLeanAngle = inSettings.mMaxLeanAngle;
		mLeanSpringConstant = inSettings.mLeanSpringConstant;
		mLeanSpringDamping = inSettings.mLeanSpringDamping;
		mLeanSpringIntegrationCoefficient = inSettings.mLeanSpringIntegrationCoefficient;
		mLeanSpringIntegrationCoefficientDecay = inSettings.mLeanSpringIntegrationCoefficientDecay;
		mLeanSmoothingFactor = inSettings.mLeanSmoothingFactor;
	}

	/// <summary>
	/// Get the distance between the front and back wheels
	/// </summary>
	public float GetWheelBase()
	{
		float low = FLT_MAX;
		float high = -FLT_MAX;

		foreach (Wheel w in mConstraint.GetWheels())
		{
			WheelSettings s = w.GetSettings();

			// Measure distance along the forward axis by looking at the fully extended suspension.
			// If the suspension force point is active, use that instead.
			Vec3 force_point = s.mEnableSuspensionForcePoint ? s.mSuspensionForcePoint : s.mPosition + s.mSuspensionDirection * s.mSuspensionMaxLength;
			float value = force_point.Dot(mConstraint.GetLocalForward());

			// Update min and max
			low = (value < low ? value : low);
			high = (high < value ? value : high);
		}

		return high - low;
	}

	/// <summary>
	/// Enable or disable the lean spring. This allows you to temporarily disable the lean spring to allow the motorcycle to fall over.
	/// </summary>
	public void EnableLeanController(bool inEnable)
	{
		mEnableLeanController = inEnable;
	}

	/// <summary>
	/// Check if the lean spring is enabled.
	/// </summary>
	public bool IsLeanControllerEnabled()
	{
		return mEnableLeanController;
	}

	/// <summary>
	/// Enable or disable the lean steering limit. When enabled (default) the steering angle is limited based on the vehicle speed to prevent steering that would cause an inertial force that causes the motorcycle to topple over.
	/// </summary>
	public void EnableLeanSteeringLimit(bool inEnable)
	{
		mEnableLeanSteeringLimit = inEnable;
	}

	public bool IsLeanSteeringLimitEnabled()
	{
		return mEnableLeanSteeringLimit;
	}

	/// <summary>
	/// Spring constant for the lean spring
	/// </summary>
	public void SetLeanSpringConstant(float inConstant)
	{
		mLeanSpringConstant = inConstant;
	}

	public float GetLeanSpringConstant()
	{
		return mLeanSpringConstant;
	}

	/// <summary>
	/// Spring damping constant for the lean spring
	/// </summary>
	public void SetLeanSpringDamping(float inDamping)
	{
		mLeanSpringDamping = inDamping;
	}

	public float GetLeanSpringDamping()
	{
		return mLeanSpringDamping;
	}

	/// <summary>
	/// The lean spring applies an additional force equal to this coefficient * Integral(delta angle, 0, t), this effectively makes the lean spring a PID controller
	/// </summary>
	public void SetLeanSpringIntegrationCoefficient(float inCoefficient)
	{
		mLeanSpringIntegrationCoefficient = inCoefficient;
	}

	public float GetLeanSpringIntegrationCoefficient()
	{
		return mLeanSpringIntegrationCoefficient;
	}

	/// <summary>
	/// How much to decay the angle integral when the wheels are not touching the floor: new_value = e^(-decay * t) * initial_value
	/// </summary>
	public void SetLeanSpringIntegrationCoefficientDecay(float inDecay)
	{
		mLeanSpringIntegrationCoefficientDecay = inDecay;
	}

	public float GetLeanSpringIntegrationCoefficientDecay()
	{
		return mLeanSpringIntegrationCoefficientDecay;
	}

	/// <summary>
	/// How much to smooth the lean angle (0 = no smoothing, 1 = lean angle never changes)
	/// Note that this is frame rate dependent because the formula is: smoothing_factor * previous + (1 - smoothing_factor) * current
	/// </summary>
	public void SetLeanSmoothingFactor(float inFactor)
	{
		mLeanSmoothingFactor = inFactor;
	}

	public float GetLeanSmoothingFactor()
	{
		return mLeanSmoothingFactor;
	}

	// See: VehicleController
	public override VehicleControllerSettings GetSettings()
	{
		MotorcycleControllerSettings settings = new MotorcycleControllerSettings();
		ToSettings(settings);
		settings.mMaxLeanAngle = mMaxLeanAngle;
		settings.mLeanSpringConstant = mLeanSpringConstant;
		settings.mLeanSpringDamping = settings.mLeanSpringDamping;
		settings.mLeanSpringIntegrationCoefficient = mLeanSpringIntegrationCoefficient;
		settings.mLeanSpringIntegrationCoefficientDecay = mLeanSpringIntegrationCoefficientDecay;
		settings.mLeanSmoothingFactor = mLeanSmoothingFactor;
		return settings;
	}

	// See: VehicleController
	internal override void PreCollide(float inDeltaTime, PhysicsSystem inPhysicsSystem)
	{
		base.PreCollide(inDeltaTime, inPhysicsSystem);

		Body body = mConstraint.GetVehicleBody();
		Vec3 forward = body.GetRotation() * mConstraint.GetLocalForward();
		float wheel_base = GetWheelBase();
		Vec3 world_up = mConstraint.GetWorldUp();

		if (mEnableLeanController)
		{
			// Calculate the target lean vector, this is in the direction of the total applied impulse by the ground on the wheels
			Vec3 target_lean = Vec3.sZero();
			foreach (Wheel w in mConstraint.GetWheels())
				if (w.HasContact())
					target_lean += w.GetContactNormal() * w.GetSuspensionLambda() + w.GetContactLateral() * w.GetLateralLambda();

			// Normalize the impulse
			target_lean = target_lean.NormalizedOr(world_up);

			// Smooth the impulse to avoid jittery behavior
			mTargetLean = mLeanSmoothingFactor * mTargetLean + (1.0f - mLeanSmoothingFactor) * target_lean;

			// Remove forward component, we can only lean sideways
			mTargetLean -= forward * mTargetLean.Dot(forward);
			mTargetLean = mTargetLean.NormalizedOr(world_up);

			// Clamp the target lean against the max lean angle
			Vec3 adjusted_world_up = world_up - forward * world_up.Dot(forward);
			adjusted_world_up = adjusted_world_up.NormalizedOr(world_up);
			float w_angle = -Sign(mTargetLean.Cross(adjusted_world_up).Dot(forward)) * ACos(mTargetLean.Dot(adjusted_world_up));
			if (MathF.Abs(w_angle) > mMaxLeanAngle)
				mTargetLean = Quat.sRotation(forward, Sign(w_angle) * mMaxLeanAngle) * adjusted_world_up;

			// Integrate the delta angle
			Vec3 up = body.GetRotation() * mConstraint.GetLocalUp();
			float d_angle = -Sign(mTargetLean.Cross(up).Dot(forward)) * ACos(mTargetLean.Dot(up));
			mLeanSpringIntegratedDeltaAngle += d_angle * inDeltaTime;
		}
		else
		{
			// Controller not enabled, reset target lean
			mTargetLean = world_up;

			// Reset integrated delta angle
			mLeanSpringIntegratedDeltaAngle = 0;
		}

		// Calculate max steering angle based on the max lean angle we're willing to take
		// See: https://en.wikipedia.org/wiki/Bicycle_and_motorcycle_dynamics#Leaning
		// LeanAngle = Atan(Velocity^2 / (Gravity * TurnRadius))
		// And: https://en.wikipedia.org/wiki/Turning_radius (we're ignoring the tire width)
		// The CasterAngle is the added according to https://en.wikipedia.org/wiki/Bicycle_and_motorcycle_dynamics#Turning (this is the same formula but without small angle approximation)
		// TurnRadius = WheelBase / (Sin(SteerAngle) * Cos(CasterAngle))
		// => SteerAngle = ASin(WheelBase * Tan(LeanAngle) * Gravity / (Velocity^2 * Cos(CasterAngle))
		// The caster angle is different for each wheel so we can only calculate part of the equation here
		float max_steer_angle_factor = wheel_base * Tan(mMaxLeanAngle) * (mConstraint.IsGravityOverridden() ? mConstraint.GetGravityOverride() : inPhysicsSystem.GetGravity()).Length();

		// Calculate forward velocity
		float velocity = body.GetLinearVelocity().Dot(forward);
		float velocity_sq = Square(velocity);

		// Decompose steering into sign and direction
		float steer_strength = MathF.Abs(mRightInput);
		float steer_sign = -Sign(mRightInput);

		foreach (Wheel w_base in mConstraint.GetWheels())
		{
			WheelWV w = (WheelWV)w_base;
			WheelSettingsWV s = w.GetSettings();

			// Check if this wheel can steer
			if (s.mMaxSteerAngle != 0.0f)
			{
				// Calculate cos(caster angle), the angle between the steering axis and the up vector
				float cos_caster_angle = s.mSteeringAxis.Dot(mConstraint.GetLocalUp());

				// Calculate steer angle
				float steer_angle = steer_strength * w.GetSettings().mMaxSteerAngle;

				// Clamp to max steering angle
				if (mEnableLeanSteeringLimit
					&& velocity_sq > 1.0e-6f && cos_caster_angle > 1.0e-6f)
				{
					float max_steer_angle = ASin(max_steer_angle_factor / (velocity_sq * cos_caster_angle));
					steer_angle = (max_steer_angle < steer_angle ? max_steer_angle : steer_angle);
				}

				// Set steering angle
				w.SetSteerAngle(steer_sign * steer_angle);
			}
		}

		// Reset applied impulse
		mAppliedImpulse = 0;
	}

	internal override bool SolveLongitudinalAndLateralConstraints(float inDeltaTime)
	{
		bool impulse = base.SolveLongitudinalAndLateralConstraints(inDeltaTime);

		if (mEnableLeanController)
		{
			// Only apply a lean impulse if all wheels are in contact, otherwise we can easily spin out
			bool all_in_contact = true;
			foreach (Wheel w in mConstraint.GetWheels())
				if (!w.HasContact() || w.GetSuspensionLambda() <= 0.0f)
				{
					all_in_contact = false;
					break;
				}

			if (all_in_contact)
			{
				Body body = mConstraint.GetVehicleBody();
				MotionProperties mp = body.GetMotionProperties();

				Vec3 forward = body.GetRotation() * mConstraint.GetLocalForward();
				Vec3 up = body.GetRotation() * mConstraint.GetLocalUp();

				// Calculate delta to target angle and derivative
				float d_angle = -Sign(mTargetLean.Cross(up).Dot(forward)) * ACos(mTargetLean.Dot(up));
				float ddt_angle = body.GetAngularVelocity().Dot(forward);

				// Calculate impulse to apply to get to target lean angle
				float total_impulse = (mLeanSpringConstant * d_angle - mLeanSpringDamping * ddt_angle + mLeanSpringIntegrationCoefficient * mLeanSpringIntegratedDeltaAngle) * inDeltaTime;

				// Remember angular velocity pre angular impulse
				Vec3 old_w = mp.GetAngularVelocity();

				// Apply impulse taking into account the impulse we've applied earlier
				float delta_impulse = total_impulse - mAppliedImpulse;
				body.AddAngularImpulse(delta_impulse * forward);
				mAppliedImpulse = total_impulse;

				// Calculate delta angular velocity due to angular impulse
				Vec3 dw = mp.GetAngularVelocity() - old_w;
				Vec3 linear_acceleration = Vec3.sZero();
				float total_lambda = 0.0f;
				foreach (Wheel w_base in mConstraint.GetWheels())
				{
					WheelWV w = (WheelWV)w_base;

					// We weigh the importance of each contact point according to the contact force
					float lambda = w.GetSuspensionLambda();
					total_lambda += lambda;

					// Linear acceleration of contact point is dw x com_to_contact
					Vec3 r = (Vec3)(w.GetContactPosition() - body.GetCenterOfMassPosition());
					linear_acceleration += lambda * dw.Cross(r);
				}

				// Apply linear impulse to COM to cancel the average velocity change on the wheels due to the angular impulse
				Vec3 linear_impulse = -linear_acceleration / (total_lambda * mp.GetInverseMass());
				body.AddImpulse(linear_impulse);

				// Return true if we applied an impulse
				impulse |= delta_impulse != 0.0f;
			}
			else
			{
				// Decay the integrated angle because we won't be applying a torque this frame
				// Uses 1st order Taylor approximation of e^(-decay * dt) = 1 - decay * dt
				mLeanSpringIntegratedDeltaAngle *= (0.0f < (1.0f - mLeanSpringIntegrationCoefficientDecay * inDeltaTime) ? (1.0f - mLeanSpringIntegrationCoefficientDecay * inDeltaTime) : 0.0f);
			}
		}

		return impulse;
	}

	internal override void SaveState(StateRecorder inStream)
	{
		base.SaveState(inStream);

		inStream.Write(mTargetLean);
	}

	internal override void RestoreState(StateRecorder inStream)
	{
		base.RestoreState(inStream);

		inStream.Read(ref mTargetLean);
	}

#if JPH_DEBUG_RENDERER
	internal override void Draw(DebugRenderer inRenderer)
	{
		base.Draw(inRenderer);

		// Draw current and desired lean angle
		Body body = mConstraint.GetVehicleBody();
		RVec3 center_of_mass = body.GetCenterOfMassPosition();
		Vec3 up = body.GetRotation() * mConstraint.GetLocalUp();
		inRenderer.DrawArrow(center_of_mass, center_of_mass + up, Color.sYellow, 0.1f);
		inRenderer.DrawArrow(center_of_mass, center_of_mass + mTargetLean, Color.sRed, 0.1f);
	}
#endif // JPH_DEBUG_RENDERER

	// Configuration properties
	protected bool mEnableLeanController = true;
	protected bool mEnableLeanSteeringLimit = true;
	protected float mMaxLeanAngle;
	protected float mLeanSpringConstant;
	protected float mLeanSpringDamping;
	protected float mLeanSpringIntegrationCoefficient;
	protected float mLeanSpringIntegrationCoefficientDecay;
	protected float mLeanSmoothingFactor;

	// Run-time calculated target lean vector
	protected Vec3 mTargetLean = Vec3.sZero();

	// Integrated error for the lean spring
	protected float mLeanSpringIntegratedDeltaAngle = 0.0f;

	// Run-time total angular impulse applied to turn the cycle towards the target lean angle
	protected float mAppliedImpulse = 0.0f;
}
