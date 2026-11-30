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
	public override VehicleController ConstructController(VehicleConstraint constraint) => new MotorcycleController(this, constraint);

	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(MaxLeanAngle);
		stream.Write(LeanSpringConstant);
		stream.Write(LeanSpringDamping);
		stream.Write(LeanSpringIntegrationCoefficient);
		stream.Write(LeanSpringIntegrationCoefficientDecay);
		stream.Write(LeanSmoothingFactor);
	}

	public override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref MaxLeanAngle);
		stream.Read(ref LeanSpringConstant);
		stream.Read(ref LeanSpringDamping);
		stream.Read(ref LeanSpringIntegrationCoefficient);
		stream.Read(ref LeanSpringIntegrationCoefficientDecay);
		stream.Read(ref LeanSmoothingFactor);
	}

	/// <summary>
	/// How far we're willing to make the bike lean over in turns (in radians)
	/// </summary>
	[Serialize(0, "mMaxLeanAngle")]
	public float MaxLeanAngle = DegreesToRadians(45.0f);

	/// <summary>
	/// Spring constant for the lean spring
	/// </summary>
	[Serialize(1, "mLeanSpringConstant")]
	public float LeanSpringConstant = 5000.0f;

	/// <summary>
	/// Spring damping constant for the lean spring
	/// </summary>
	[Serialize(2, "mLeanSpringDamping")]
	public float LeanSpringDamping = 1000.0f;

	/// <summary>
	/// The lean spring applies an additional force equal to this coefficient * Integral(delta angle, 0, t), this effectively makes the lean spring a PID controller
	/// </summary>
	[Serialize(3, "mLeanSpringIntegrationCoefficient")]
	public float LeanSpringIntegrationCoefficient = 0.0f;

	/// <summary>
	/// How much to decay the angle integral when the wheels are not touching the floor: new_value = e^(-decay * t) * initial_value
	/// </summary>
	[Serialize(4, "mLeanSpringIntegrationCoefficientDecay")]
	public float LeanSpringIntegrationCoefficientDecay = 4.0f;

	/// <summary>
	/// How much to smooth the lean angle (0 = no smoothing, 1 = lean angle never changes)
	/// Note that this is frame rate dependent because the formula is: smoothing_factor * previous + (1 - smoothing_factor) * current
	/// </summary>
	[Serialize(5, "mLeanSmoothingFactor")]
	public float LeanSmoothingFactor = 0.8f;
}

/// <summary>
/// Runtime controller class
/// </summary>
public class MotorcycleController : WheeledVehicleController
{
	/// <summary>
	/// Constructor
	/// </summary>
	public MotorcycleController(MotorcycleControllerSettings settings, VehicleConstraint constraint) : base(settings, constraint)
	{
		MaxLeanAngle = settings.MaxLeanAngle;
		LeanSpringConstant = settings.LeanSpringConstant;
		LeanSpringDamping = settings.LeanSpringDamping;
		LeanSpringIntegrationCoefficient = settings.LeanSpringIntegrationCoefficient;
		LeanSpringIntegrationCoefficientDecay = settings.LeanSpringIntegrationCoefficientDecay;
		LeanSmoothingFactor = settings.LeanSmoothingFactor;
	}

	/// <summary>
	/// Get the distance between the front and back wheels
	/// </summary>
	public float GetWheelBase()
	{
		float low = FLT_MAX;
		float high = -FLT_MAX;

		foreach (Wheel w in _constraint.GetWheels())
		{
			WheelSettings s = w.GetSettings();

			// Measure distance along the forward axis by looking at the fully extended suspension.
			// If the suspension force point is active, use that instead.
			Vec3 forcePoint = s.EnableSuspensionForcePoint ? s.SuspensionForcePoint : s.Position + s.SuspensionDirection * s.SuspensionMaxLength;
			float value = forcePoint.Dot(_constraint.GetLocalForward());

			// Update min and max
			low = (value < low ? value : low);
			high = (high < value ? value : high);
		}

		return high - low;
	}

	/// <summary>
	/// Enable or disable the lean spring. This allows you to temporarily disable the lean spring to allow the motorcycle to fall over.
	/// </summary>
	public void EnableLeanController(bool enable) => mEnableLeanController = enable;

	/// <summary>
	/// Check if the lean spring is enabled.
	/// </summary>
	public bool IsLeanControllerEnabled() => mEnableLeanController;

	/// <summary>
	/// Enable or disable the lean steering limit. When enabled (default) the steering angle is limited based on the vehicle speed to prevent steering that would cause an inertial force that causes the motorcycle to topple over.
	/// </summary>
	public void EnableLeanSteeringLimit(bool enable) => mEnableLeanSteeringLimit = enable;

	public bool IsLeanSteeringLimitEnabled() => mEnableLeanSteeringLimit;

	/// <summary>
	/// Spring constant for the lean spring
	/// </summary>
	public void SetLeanSpringConstant(float constant) => LeanSpringConstant = constant;

	public float GetLeanSpringConstant() => LeanSpringConstant;

	/// <summary>
	/// Spring damping constant for the lean spring
	/// </summary>
	public void SetLeanSpringDamping(float damping) => LeanSpringDamping = damping;

	public float GetLeanSpringDamping() => LeanSpringDamping;

	/// <summary>
	/// The lean spring applies an additional force equal to this coefficient * Integral(delta angle, 0, t), this effectively makes the lean spring a PID controller
	/// </summary>
	public void SetLeanSpringIntegrationCoefficient(float coefficient) => LeanSpringIntegrationCoefficient = coefficient;

	public float GetLeanSpringIntegrationCoefficient() => LeanSpringIntegrationCoefficient;

	/// <summary>
	/// How much to decay the angle integral when the wheels are not touching the floor: new_value = e^(-decay * t) * initial_value
	/// </summary>
	public void SetLeanSpringIntegrationCoefficientDecay(float decay) => LeanSpringIntegrationCoefficientDecay = decay;

	public float GetLeanSpringIntegrationCoefficientDecay() => LeanSpringIntegrationCoefficientDecay;

	/// <summary>
	/// How much to smooth the lean angle (0 = no smoothing, 1 = lean angle never changes)
	/// Note that this is frame rate dependent because the formula is: smoothing_factor * previous + (1 - smoothing_factor) * current
	/// </summary>
	public void SetLeanSmoothingFactor(float factor) => LeanSmoothingFactor = factor;

	public float GetLeanSmoothingFactor() => LeanSmoothingFactor;

	// See: VehicleController
	public override VehicleControllerSettings GetSettings()
	{
		MotorcycleControllerSettings settings = new();
		ToSettings(settings);
		settings.MaxLeanAngle = MaxLeanAngle;
		settings.LeanSpringConstant = LeanSpringConstant;
		settings.LeanSpringDamping = settings.LeanSpringDamping;
		settings.LeanSpringIntegrationCoefficient = LeanSpringIntegrationCoefficient;
		settings.LeanSpringIntegrationCoefficientDecay = LeanSpringIntegrationCoefficientDecay;
		settings.LeanSmoothingFactor = LeanSmoothingFactor;
		return settings;
	}

	// See: VehicleController
	internal override void PreCollide(float deltaTime, PhysicsSystem physicsSystem)
	{
		base.PreCollide(deltaTime, physicsSystem);

		Body body = _constraint.GetVehicleBody();
		Vec3 forward = body.GetRotation() * _constraint.GetLocalForward();
		float wheelBase = GetWheelBase();
		Vec3 worldUp = _constraint.GetWorldUp();

		if (mEnableLeanController)
		{
			// Calculate the target lean vector, this is in the direction of the total applied impulse by the ground on the wheels
			Vec3 targetLean = Vec3.Zero();
			foreach (Wheel w in _constraint.GetWheels())
				if (w.HasContact())
					targetLean += w.GetContactNormal() * w.GetSuspensionLambda() + w.GetContactLateral() * w.GetLateralLambda();

			// Normalize the impulse
			targetLean = targetLean.NormalizedOr(worldUp);

			// Smooth the impulse to avoid jittery behavior
			TargetLean = LeanSmoothingFactor * TargetLean + (1.0f - LeanSmoothingFactor) * targetLean;

			// Remove forward component, we can only lean sideways
			TargetLean -= forward * TargetLean.Dot(forward);
			TargetLean = TargetLean.NormalizedOr(worldUp);

			// Clamp the target lean against the max lean angle
			Vec3 adjustedWorldUp = worldUp - forward * worldUp.Dot(forward);
			adjustedWorldUp = adjustedWorldUp.NormalizedOr(worldUp);
			float wAngle = -Sign(TargetLean.Cross(adjustedWorldUp).Dot(forward)) * ACos(TargetLean.Dot(adjustedWorldUp));
			if (MathF.Abs(wAngle) > MaxLeanAngle)
				TargetLean = Quat.Rotation(forward, Sign(wAngle) * MaxLeanAngle) * adjustedWorldUp;

			// Integrate the delta angle
			Vec3 up = body.GetRotation() * _constraint.GetLocalUp();
			float dAngle = -Sign(TargetLean.Cross(up).Dot(forward)) * ACos(TargetLean.Dot(up));
			LeanSpringIntegratedDeltaAngle += dAngle * deltaTime;
		}
		else
		{
			// Controller not enabled, reset target lean
			TargetLean = worldUp;

			// Reset integrated delta angle
			LeanSpringIntegratedDeltaAngle = 0;
		}

		// Calculate max steering angle based on the max lean angle we're willing to take
		// See: https://en.wikipedia.org/wiki/Bicycle_and_motorcycle_dynamics#Leaning
		// LeanAngle = Atan(Velocity^2 / (Gravity * TurnRadius))
		// And: https://en.wikipedia.org/wiki/Turning_radius (we're ignoring the tire width)
		// The CasterAngle is the added according to https://en.wikipedia.org/wiki/Bicycle_and_motorcycle_dynamics#Turning (this is the same formula but without small angle approximation)
		// TurnRadius = WheelBase / (Sin(SteerAngle) * Cos(CasterAngle))
		// => SteerAngle = ASin(WheelBase * Tan(LeanAngle) * Gravity / (Velocity^2 * Cos(CasterAngle))
		// The caster angle is different for each wheel so we can only calculate part of the equation here
		float maxSteerAngleFactor = wheelBase * Tan(MaxLeanAngle) * (_constraint.IsGravityOverridden() ? _constraint.GetGravityOverride() : physicsSystem.GetGravity()).Length();

		// Calculate forward velocity
		float velocity = body.GetLinearVelocity().Dot(forward);
		float velocitySq = Square(velocity);

		// Decompose steering into sign and direction
		float steerStrength = MathF.Abs(RightInput);
		float steerSign = -Sign(RightInput);

		foreach (Wheel wBase in _constraint.GetWheels())
		{
			WheelWV w = (WheelWV)wBase;
			WheelSettingsWV s = w.GetSettings();

			// Check if this wheel can steer
			if (s.MaxSteerAngle != 0.0f)
			{
				// Calculate cos(caster angle), the angle between the steering axis and the up vector
				float cosCasterAngle = s.SteeringAxis.Dot(_constraint.GetLocalUp());

				// Calculate steer angle
				float steerAngle = steerStrength * w.GetSettings().MaxSteerAngle;

				// Clamp to max steering angle
				if (mEnableLeanSteeringLimit
					&& velocitySq > 1.0e-6f && cosCasterAngle > 1.0e-6f)
				{
					float maxSteerAngle = ASin(maxSteerAngleFactor / (velocitySq * cosCasterAngle));
					steerAngle = (maxSteerAngle < steerAngle ? maxSteerAngle : steerAngle);
				}

				// Set steering angle
				w.SetSteerAngle(steerSign * steerAngle);
			}
		}

		// Reset applied impulse
		AppliedImpulse = 0;
	}

	internal override bool SolveLongitudinalAndLateralConstraints(float deltaTime)
	{
		bool impulse = base.SolveLongitudinalAndLateralConstraints(deltaTime);

		if (mEnableLeanController)
		{
			// Only apply a lean impulse if all wheels are in contact, otherwise we can easily spin out
			bool allInContact = true;
			foreach (Wheel w in _constraint.GetWheels())
				if (!w.HasContact() || w.GetSuspensionLambda() <= 0.0f)
				{
					allInContact = false;
					break;
				}

			if (allInContact)
			{
				Body body = _constraint.GetVehicleBody();
				MotionProperties mp = body.GetMotionProperties();

				Vec3 forward = body.GetRotation() * _constraint.GetLocalForward();
				Vec3 up = body.GetRotation() * _constraint.GetLocalUp();

				// Calculate delta to target angle and derivative
				float dAngle = -Sign(TargetLean.Cross(up).Dot(forward)) * ACos(TargetLean.Dot(up));
				float ddtAngle = body.GetAngularVelocity().Dot(forward);

				// Calculate impulse to apply to get to target lean angle
				float totalImpulse = (LeanSpringConstant * dAngle - LeanSpringDamping * ddtAngle + LeanSpringIntegrationCoefficient * LeanSpringIntegratedDeltaAngle) * deltaTime;

				// Remember angular velocity pre angular impulse
				Vec3 oldW = mp.GetAngularVelocity();

				// Apply impulse taking into account the impulse we've applied earlier
				float deltaImpulse = totalImpulse - AppliedImpulse;
				body.AddAngularImpulse(deltaImpulse * forward);
				AppliedImpulse = totalImpulse;

				// Calculate delta angular velocity due to angular impulse
				Vec3 dw = mp.GetAngularVelocity() - oldW;
				Vec3 linearAcceleration = Vec3.Zero();
				float totalLambda = 0.0f;
				foreach (Wheel wBase in _constraint.GetWheels())
				{
					WheelWV w = (WheelWV)wBase;

					// We weigh the importance of each contact point according to the contact force
					float lambda = w.GetSuspensionLambda();
					totalLambda += lambda;

					// Linear acceleration of contact point is dw x com_to_contact
					Vec3 r = (Vec3)(w.GetContactPosition() - body.GetCenterOfMassPosition());
					linearAcceleration += lambda * dw.Cross(r);
				}

				// Apply linear impulse to COM to cancel the average velocity change on the wheels due to the angular impulse
				Vec3 linearImpulse = -linearAcceleration / (totalLambda * mp.GetInverseMass());
				body.AddImpulse(linearImpulse);

				// Return true if we applied an impulse
				impulse |= deltaImpulse != 0.0f;
			}
			else
			{
				// Decay the integrated angle because we won't be applying a torque this frame
				// Uses 1st order Taylor approximation of e^(-decay * dt) = 1 - decay * dt
				LeanSpringIntegratedDeltaAngle *= (0.0f < (1.0f - LeanSpringIntegrationCoefficientDecay * deltaTime) ? (1.0f - LeanSpringIntegrationCoefficientDecay * deltaTime) : 0.0f);
			}
		}

		return impulse;
	}

	internal override void SaveState(StateRecorder stream)
	{
		base.SaveState(stream);

		stream.Write(TargetLean);
	}

	internal override void RestoreState(StateRecorder stream)
	{
		base.RestoreState(stream);

		stream.Read(ref TargetLean);
	}

#if JPH_DEBUG_RENDERER
	internal override void Draw(DebugRenderer renderer)
	{
		base.Draw(renderer);

		// Draw current and desired lean angle
		Body body = _constraint.GetVehicleBody();
		RVec3 centerOfMass = body.GetCenterOfMassPosition();
		Vec3 up = body.GetRotation() * _constraint.GetLocalUp();
		renderer.DrawArrow(centerOfMass, centerOfMass + up, Color.Yellow, 0.1f);
		renderer.DrawArrow(centerOfMass, centerOfMass + TargetLean, Color.Red, 0.1f);
	}
#endif // JPH_DEBUG_RENDERER

	// Configuration properties
	protected bool mEnableLeanController = true;
	protected bool mEnableLeanSteeringLimit = true;
	protected float MaxLeanAngle;
	protected float LeanSpringConstant;
	protected float LeanSpringDamping;
	protected float LeanSpringIntegrationCoefficient;
	protected float LeanSpringIntegrationCoefficientDecay;
	protected float LeanSmoothingFactor;

	// Run-time calculated target lean vector
	protected Vec3 TargetLean = Vec3.Zero();

	// Integrated error for the lean spring
	protected float LeanSpringIntegratedDeltaAngle = 0.0f;

	// Run-time total angular impulse applied to turn the cycle towards the target lean angle
	protected float AppliedImpulse = 0.0f;
}
