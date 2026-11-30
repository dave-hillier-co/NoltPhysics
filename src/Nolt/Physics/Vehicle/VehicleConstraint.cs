// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// class PhysicsSystem;

/// <summary>
/// Configuration for constraint that simulates a wheeled vehicle.
///
/// The properties in this constraint are largely based on "Car Physics for Games" by Marco Monster.
/// See: https://www.asawicki.info/Mirror/Car%20Physics%20for%20Games/Car%20Physics%20for%20Games.html
/// </summary>
public class VehicleConstraintSettings : ConstraintSettings
{
	/// <summary>
	/// Saves the contents of the constraint settings in binary form to inStream.
	/// </summary>
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(mUp);
		stream.Write(mForward);
		stream.Write(mMaxPitchRollAngle);

		uint32 numAntiRollbars = (uint32)mAntiRollBars.Count;
		stream.Write(numAntiRollbars);
		foreach (VehicleAntiRollBar r in mAntiRollBars)
			r.SaveBinaryState(stream);

		uint32 numWheels = (uint32)mWheels.Count;
		stream.Write(numWheels);
		foreach (WheelSettings w in mWheels)
			w.SaveBinaryState(stream);

		stream.Write(PortRTTI.GetHash(mController.GetType()));
		mController.SaveBinaryState(stream);
	}

	/// <summary>
	/// Vector indicating the up direction of the vehicle (in local space to the body)
	/// </summary>
	[Serialize(0)]
	public Vec3 mUp = new(0, 1, 0);

	/// <summary>
	/// Vector indicating forward direction of the vehicle (in local space to the body)
	/// </summary>
	[Serialize(1)]
	public Vec3 mForward = new(0, 0, 1);

	/// <summary>
	/// Defines the maximum pitch/roll angle (rad), can be used to avoid the car from getting upside down. The vehicle up direction will stay within a cone centered around the up axis with half top angle mMaxPitchRollAngle, set to pi to turn off.
	/// </summary>
	[Serialize(2)]
	public float mMaxPitchRollAngle = JPH_PI;

	/// <summary>
	/// List of wheels and their properties
	/// </summary>
	[Serialize(3)]
	public List<WheelSettings> mWheels = new();

	/// <summary>
	/// List of anti rollbars and their properties
	/// </summary>
	[Serialize(4)]
	public VehicleAntiRollBars mAntiRollBars = new();

	/// <summary>
	/// Defines how the vehicle can accelerate / decelerate
	/// </summary>
	[Serialize(5)]
	public VehicleControllerSettings mController;

	/// <summary>
	/// This function should not be called directly, it is used by sRestoreFromBinaryState.
	/// </summary>
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref mUp);
		stream.Read(ref mForward);
		stream.Read(ref mMaxPitchRollAngle);

		uint32 numAntiRollbars = 0;
		stream.Read(ref numAntiRollbars);
		mAntiRollBars.Resize((int)numAntiRollbars);
		foreach (ref VehicleAntiRollBar r in CollectionsMarshal.AsSpan(mAntiRollBars))
			r.RestoreBinaryState(stream);

		uint32 numWheels = 0;
		stream.Read(ref numWheels);
		mWheels.Resize((int)numWheels);
		foreach (WheelSettings w in mWheels)
			w.RestoreBinaryState(stream);

		uint32 hash = 0;
		stream.Read(ref hash);
		System.Type rtti = Factory.sInstance.Find(hash);
		mController = (VehicleControllerSettings)PortRTTI.CreateObject(rtti);
		mController.RestoreBinaryState(stream);
	}
}

/// <summary>
/// Constraint that simulates a vehicle
/// Note: Don't forget to register the constraint as a StepListener with the PhysicsSystem!
///
/// When the vehicle drives over very light objects (rubble) you may see the car body dip down. This is a known issue and is an artifact of the iterative solver that Jolt is using.
/// Basically if a light object is sandwiched between two heavy objects (the static floor and the car body), the light object is not able to transfer enough force from the ground to
/// the car body to keep the car body up. You can see this effect in the HeavyOnLightTest sample, the boxes on the right have a lot of penetration because they're on top of light objects.
///
/// There are a couple of ways to improve this:
///
/// 1. You can increase the number of velocity steps (global settings PhysicsSettings::mNumVelocitySteps or if you only want to increase it on
/// the vehicle you can use VehicleConstraintSettings::mNumVelocityStepsOverride). E.g. going from 10 to 30 steps in the HeavyOnLightTest sample makes the penetration a lot less.
/// The number of position steps can also be increased (the first prevents the body from going down, the second corrects it if the problem did
/// occur which inevitably happens due to numerical drift). This solution costs CPU cycles.
///
/// 2. You can reduce the mass difference between the vehicle body and the rubble on the floor (by making the rubble heavier or the car lighter).
///
/// 3. You could filter out collisions between the vehicle collision test and the rubble completely. This would make the wheels ignore the rubble but would cause the vehicle to drive
/// through it as if nothing happened. You could create fake wheels (keyframed bodies) that move along with the vehicle and that only collide with rubble (and not the vehicle or the ground).
/// This would cause the vehicle to push away the rubble without the rubble being able to affect the vehicle (unless it hits the main body of course).
///
/// Note that when driving over rubble, you may see the wheel jump up and down quite quickly because one frame a collision is found and the next frame not.
/// To alleviate this, it may be needed to smooth the motion of the visual mesh for the wheel.
/// </summary>
public class VehicleConstraint : Constraint, IDisposable
{
	/// <summary>
	/// The PhysicsStepListener face of this constraint (C# has single class inheritance); register this with PhysicsSystem.AddStepListener
	/// </summary>
	public PhysicsStepListener GetStepListener() => _stepListener ??= new StepListener(this);

	private sealed class StepListener : PhysicsStepListener
	{
		public StepListener(VehicleConstraint vehicle)
		{
			_vehicle = vehicle;
		}

		public void OnStep(in PhysicsStepListenerContext context) => _vehicle.OnStep(context);

		private readonly VehicleConstraint _vehicle;
	}

	private StepListener _stepListener;

	/// <summary>
	/// Constructor / destructor
	/// </summary>
	public VehicleConstraint(Body vehicleBody, VehicleConstraintSettings settings) : base(settings)
	{
		_body = vehicleBody;
		_forward = settings.mForward;
		_up = settings.mUp;
		_worldUp = settings.mUp;
		_antiRollBars = new VehicleAntiRollBars(settings.mAntiRollBars);

		// Check sanity of incoming settings
		JPH.Assert(settings.mUp.IsNormalized());
		JPH.Assert(settings.mForward.IsNormalized());
		JPH.Assert(settings.mWheels.Count != 0);

		// Store max pitch/roll angle
		SetMaxPitchRollAngle(settings.mMaxPitchRollAngle);

		// Construct our controller class
		_controller = settings.mController.ConstructController(this);

		// Create wheels
		_wheels.Resize(settings.mWheels.Count);
		for (uint i = 0; i < _wheels.Count; ++i)
			_wheels[(int)i] = _controller.ConstructWheel(settings.mWheels[(int)i]);

		// Use the body ID as a seed for the step counter so that not all vehicles will update at the same time
		_currentStep = (uint32)Hash64(vehicleBody.GetID().GetIndex());
	}

	public void Dispose()
	{
		// Destroy controller

		// Destroy our wheels
	}

	/// <summary>
	/// Get the type of a constraint
	/// </summary>
	public override EConstraintSubType GetSubType() => EConstraintSubType.Vehicle;

	/// <summary>
	/// Defines the maximum pitch/roll angle (rad), can be used to avoid the car from getting upside down. The vehicle up direction will stay within a cone centered around the up axis with half top angle mMaxPitchRollAngle, set to pi to turn off.
	/// </summary>
	public void SetMaxPitchRollAngle(float maxPitchRollAngle) => _cosMaxPitchRollAngle = Cos(maxPitchRollAngle);

	public float GetMaxPitchRollAngle() => ACos(_cosMaxPitchRollAngle);

	/// <summary>
	/// Set the interface that tests collision between wheel and ground
	/// </summary>
	public void SetVehicleCollisionTester(VehicleCollisionTester tester) => _vehicleCollisionTester = tester;

	public VehicleCollisionTester GetVehicleCollisionTester() => _vehicleCollisionTester;

	/// <summary>
	/// Callback function to combine the friction of a tire with the friction of the body it is colliding with.
	/// On input ioLongitudinalFriction and ioLateralFriction contain the friction of the tire, on output they should contain the combined friction with inBody2.
	/// </summary>
	public delegate void CombineFunction(uint wheelIndex, ref float longitudinalFriction, ref float lateralFriction, Body body2, in SubShapeID subShapeID2);
	// using CombineFunction = function<void(uint inWheelIndex, float &ioLongitudinalFriction, float &ioLateralFriction, const Body &inBody2, const SubShapeID &inSubShapeID2)>;

	/// <summary>
	/// Set the function that combines the friction of two bodies and returns it
	/// Default method is the geometric mean: sqrt(friction1 * friction2).
	/// </summary>
	public void SetCombineFriction(CombineFunction combineFriction) => _combineFriction = combineFriction;

	public CombineFunction GetCombineFriction() => _combineFriction;

	/// <summary>
	/// Callback function to notify of current stage in PhysicsStepListener::OnStep.
	/// </summary>
	// using StepCallback = function<void(VehicleConstraint &inVehicle, const PhysicsStepListenerContext &inContext)>;

	/// <summary>
	/// Callback function to notify that PhysicsStepListener::OnStep has started for this vehicle. Default is to do nothing.
	/// Can be used to allow higher-level code to e.g. control steering. This is the last moment that the position/orientation of the vehicle can be changed.
	/// Wheel collision checks have not been performed yet.
	/// </summary>
	public Action<VehicleConstraint, PhysicsStepListenerContext> GetPreStepCallback() => _preStepCallback;

	public void SetPreStepCallback(Action<VehicleConstraint, PhysicsStepListenerContext> preStepCallback) => _preStepCallback = preStepCallback;

	/// <summary>
	/// Callback function to notify that PhysicsStepListener::OnStep has just completed wheel collision checks. Default is to do nothing.
	/// Can be used to allow higher-level code to e.g. detect tire contact or to modify the velocity of the vehicle based on the wheel contacts.
	/// You should not change the position of the vehicle in this callback as the wheel collision checks have already been performed.
	/// </summary>
	public Action<VehicleConstraint, PhysicsStepListenerContext> GetPostCollideCallback() => _postCollideCallback;

	public void SetPostCollideCallback(Action<VehicleConstraint, PhysicsStepListenerContext> postCollideCallback) => _postCollideCallback = postCollideCallback;

	/// <summary>
	/// Callback function to notify that PhysicsStepListener::OnStep has completed for this vehicle. Default is to do nothing.
	/// Can be used to allow higher-level code to e.g. control the vehicle in the air.
	/// You should not change the position of the vehicle in this callback as the wheel collision checks have already been performed.
	/// </summary>
	public Action<VehicleConstraint, PhysicsStepListenerContext> GetPostStepCallback() => _postStepCallback;

	public void SetPostStepCallback(Action<VehicleConstraint, PhysicsStepListenerContext> postStepCallback) => _postStepCallback = postStepCallback;

	/// <summary>
	/// Override gravity for this vehicle. Note that overriding gravity will set the gravity factor of the vehicle body to 0 and apply gravity in the PhysicsStepListener instead.
	/// </summary>
	public void OverrideGravity(Vec3Arg gravity)
	{
		_gravityOverride = gravity;
		_isGravityOverridden = true;
	}

	public bool IsGravityOverridden() => _isGravityOverridden;

	public Vec3 GetGravityOverride() => _gravityOverride;

	public void ResetGravityOverride() // Note that resetting the gravity override will restore the gravity factor of the vehicle body to 1.
	{
		_isGravityOverridden = false;
		_body.GetMotionProperties().SetGravityFactor(1.0f);
	}

	/// <summary>
	/// Get the local space forward vector of the vehicle
	/// </summary>
	public Vec3 GetLocalForward() => _forward;

	/// <summary>
	/// Get the local space up vector of the vehicle
	/// </summary>
	public Vec3 GetLocalUp() => _up;

	/// <summary>
	/// Vector indicating the world space up direction (used to limit vehicle pitch/roll), calculated every frame by inverting gravity
	/// </summary>
	public Vec3 GetWorldUp() => _worldUp;

	/// <summary>
	/// Access to the vehicle body
	/// </summary>
	public Body GetVehicleBody() => _body;

	// const overload: const is dropped, see the non-const method below
	// public const VehicleController GetController() const { return mController; }

	/// <summary>
	/// Access to the vehicle controller interface (determines acceleration / deceleration)
	/// </summary>
	public VehicleController GetController() => _controller;

	// const overload: const is dropped, see the non-const method below
	// public const Wheels GetWheels() const { return mWheels; }

	/// <summary>
	/// Get the state of a wheels (writable interface, allows you to make changes to the configuration which will take effect the next time step)
	/// </summary>
	public Wheels GetWheels() => _wheels;

	// const overload: const is dropped, see the non-const method below
	// public const Wheel GetWheel(uint inIdx) const { return mWheels[inIdx]; }

	/// <summary>
	/// Get the state of a wheel
	/// </summary>
	public Wheel GetWheel(uint idx) => _wheels[(int)idx];

	/// <summary>
	/// Get the basis vectors for the wheel in local space to the vehicle body (note: basis does not rotate when the wheel rotates around its axis)
	/// </summary>
	/// <param name="wheel">Wheel to fetch basis for</param>
	/// <param name="forward">Forward vector for the wheel</param>
	/// <param name="up">Up vector for the wheel</param>
	/// <param name="right">Right vector for the wheel</param>
	public void GetWheelLocalBasis(Wheel wheel, out Vec3 forward, out Vec3 up, out Vec3 right)
	{
		WheelSettings settings = wheel._settings;

		Quat steerRotation = Quat.sRotation(settings.mSteeringAxis, wheel._steerAngle);
		up = steerRotation * settings.mWheelUp;
		forward = steerRotation * settings.mWheelForward;
		right = forward.Cross(up).Normalized();
		forward = up.Cross(right).Normalized();
	}

	/// <summary>
	/// Get the transform of a wheel in local space to the vehicle body, returns a matrix that transforms a cylinder aligned with the Y axis in body space (not COM space)
	/// </summary>
	/// <param name="wheelIndex">Index of the wheel to fetch</param>
	/// <param name="wheelRight">Unit vector that indicates right in model space of the wheel (so if you only have 1 wheel model, you probably want to specify the opposite direction for the left and right wheels)</param>
	/// <param name="wheelUp">Unit vector that indicates up in model space of the wheel</param>
	public Mat44 GetWheelLocalTransform(uint wheelIndex, Vec3Arg wheelRight, Vec3Arg wheelUp)
	{
		JPH.Assert(wheelIndex < _wheels.Count);

		Wheel wheel = _wheels[(int)wheelIndex];
		WheelSettings settings = wheel._settings;

		// Use the two vectors provided to calculate a matrix that takes us from wheel model space to X = right, Y = up, Z = forward (the space where we will rotate the wheel)
		Mat44 wheelToRotational = new Mat44(new Vec4(wheelRight, 0), new Vec4(wheelUp, 0), new Vec4(wheelUp.Cross(wheelRight), 0), new Vec4(0, 0, 0, 1)).Transposed();

		// Calculate the matrix that takes us from the rotational space to vehicle local space
		Vec3 localForward, localUp, localRight;
		GetWheelLocalBasis(wheel, out localForward, out localUp, out localRight);
		Vec3 localWheelPos = settings.mPosition + settings.mSuspensionDirection * wheel._suspensionLength;
		Mat44 rotationalToLocal = new(new Vec4(localRight, 0), new Vec4(localUp, 0), new Vec4(localForward, 0), new Vec4(localWheelPos, 1));

		// Calculate transform of rotated wheel
		return rotationalToLocal * Mat44.sRotationX(wheel._angle) * wheelToRotational;
	}

	/// <summary>
	/// Get the transform of a wheel in world space, returns a matrix that transforms a cylinder aligned with the Y axis in world space
	/// </summary>
	/// <param name="wheelIndex">Index of the wheel to fetch</param>
	/// <param name="wheelRight">Unit vector that indicates right in model space of the wheel (so if you only have 1 wheel model, you probably want to specify the opposite direction for the left and right wheels)</param>
	/// <param name="wheelUp">Unit vector that indicates up in model space of the wheel</param>
	public RMat44 GetWheelWorldTransform(uint wheelIndex, Vec3Arg wheelRight, Vec3Arg wheelUp) => _body.GetWorldTransform() * GetWheelLocalTransform(wheelIndex, wheelRight, wheelUp);

	// const overload: const is dropped, see the non-const method below
	// public const VehicleAntiRollBars GetAntiRollBars() const { return mAntiRollBars; }

	/// <summary>
	/// Access to the vehicle's anti roll bars
	/// </summary>
	public VehicleAntiRollBars GetAntiRollBars() => _antiRollBars;

	/// <summary>
	/// Number of simulation steps between wheel collision tests when the vehicle is active. Default is 1. 0 = never, 1 = every step, 2 = every other step, etc.
	/// Note that if a vehicle has multiple wheels and the number of steps > 1, the wheels will be tested in a round robin fashion.
	/// If there are multiple vehicles, the tests will be spread out based on the BodyID of the vehicle.
	/// If you set this to test less than every step, you may see simulation artifacts. This setting can be used to reduce the cost of simulating vehicles in the distance.
	/// </summary>
	public void SetNumStepsBetweenCollisionTestActive(uint steps) => _numStepsBetweenCollisionTestActive = steps;

	public uint GetNumStepsBetweenCollisionTestActive() => _numStepsBetweenCollisionTestActive;

	/// <summary>
	/// Number of simulation steps between wheel collision tests when the vehicle is inactive. Default is 1. 0 = never, 1 = every step, 2 = every other step, etc.
	/// Note that if a vehicle has multiple wheels and the number of steps > 1, the wheels will be tested in a round robin fashion.
	/// If there are multiple vehicles, the tests will be spread out based on the BodyID of the vehicle.
	/// This number can be lower than the number of steps when the vehicle is active as the only purpose of this test is
	/// to allow the vehicle to wake up in response to bodies moving into the wheels but not touching the body of the vehicle.
	/// </summary>
	public void SetNumStepsBetweenCollisionTestInactive(uint steps) => _numStepsBetweenCollisionTestInactive = steps;

	public uint GetNumStepsBetweenCollisionTestInactive() => _numStepsBetweenCollisionTestInactive;

	// Generic interface of a constraint
	public override bool IsActive() => _isActive && _body.IsInBroadPhase() && base.IsActive();

	public override void NotifyShapeChanged(in BodyID bodyID, Vec3Arg deltaCOM)
	{
		/* Do nothing */
	}

	public override void SetupVelocityConstraint(float deltaTime)
	{
		RMat44 bodyTransform = _body.GetWorldTransform();

		foreach (Wheel w in _wheels)
			if (w._contactBody != null)
			{
				WheelSettings settings = w._settings;

				Vec3 negContactNormal = -w._contactNormal;

				Vec3 r1PlusU, r2;
				CalculateSuspensionForcePoint(w, out r1PlusU, out r2);

				// Suspension spring
				if (settings.mSuspensionMaxLength > settings.mSuspensionMinLength)
				{
					float stiffness, damping;
					ESpringMode mode = settings.mSuspensionSpring.mMode;
					if (mode == ESpringMode.FrequencyAndDamping || mode == ESpringMode.MassNormalizedStiffnessAndDamping)
					{
						// Calculate effective mass based on vehicle configuration (the stiffness of the spring should not be affected by the dynamics of the vehicle): K = 1 / (J M^-1 J^T)
						// Note that if no suspension force point is supplied we don't know where the force is applied so we assume it is applied at average suspension length
						Vec3 forcePoint = settings.mEnableSuspensionForcePoint ? settings.mSuspensionForcePoint : settings.mPosition + 0.5f * (settings.mSuspensionMinLength + settings.mSuspensionMaxLength) * settings.mSuspensionDirection;
						Vec3 forcePointXNegUp = forcePoint.Cross(-_up);
						MotionProperties mp = _body.GetMotionProperties();
						float effectiveMass = 1.0f / (mp.GetInverseMass() + forcePointXNegUp.Dot(mp.GetLocalSpaceInverseInertia().Multiply3x3(forcePointXNegUp)));

						if (mode == ESpringMode.FrequencyAndDamping)
						{
							// Convert frequency and damping to stiffness and damping
							float omega = 2.0f * JPH_PI * settings.mSuspensionSpring.mFrequency;
							stiffness = effectiveMass * Square(omega);
							damping = 2.0f * effectiveMass * settings.mSuspensionSpring.mDamping * omega;
						}
						else
						{
							// Multiply only by effective mass
							stiffness = effectiveMass * settings.mSuspensionSpring.mStiffness;
							damping = effectiveMass * settings.mSuspensionSpring.mDamping;
						}
					}
					else
					{
						// In this case we can simply copy the properties
						stiffness = settings.mSuspensionSpring.mStiffness;
						damping = settings.mSuspensionSpring.mDamping;
					}

					// Calculate the damping and frequency of the suspension spring given the angle between the suspension direction and the contact normal
					// If the angle between the suspension direction and the inverse of the contact normal is alpha then the force on the spring relates to the force along the contact normal as:
					//
					// Fspring = Fnormal * cos(alpha)
					//
					// The spring force is:
					//
					// Fspring = -k * x
					//
					// where k is the spring constant and x is the displacement of the spring. So we have:
					//
					// Fnormal * cos(alpha) = -k * x <=> Fnormal = -k / cos(alpha) * x
					//
					// So we can see this as a spring with spring constant:
					//
					// k' = k / cos(alpha)
					//
					// In the same way the velocity relates like:
					//
					// Vspring = Vnormal * cos(alpha)
					//
					// Which results in the modified damping constant c:
					//
					// c' = c / cos(alpha)
					//
					// Note that we clamp 1 / cos(alpha) to the range [0.1, 1] in order not to increase the stiffness / damping by too much.
					Vec3 wsDirection = bodyTransform.Multiply3x3(settings.mSuspensionDirection);
					float cosAngle = (0.1f < wsDirection.Dot(negContactNormal) ? wsDirection.Dot(negContactNormal) : 0.1f);
					stiffness /= cosAngle;
					damping /= cosAngle;

					// Get the value of the constraint equation
					float c = w._suspensionLength - settings.mSuspensionMaxLength - settings.mSuspensionPreloadLength;

					w._suspensionPart.CalculateConstraintPropertiesWithStiffnessAndDamping(deltaTime, _body, r1PlusU, w._contactBody, r2, negContactNormal, w._antiRollBarImpulse, c, stiffness, damping);
				}
				else
					w._suspensionPart.Deactivate();

				// Check if we reached the 'max up' position and if so add a hard velocity constraint that stops any further movement in the normal direction
				if (w._suspensionLength < settings.mSuspensionMinLength)
					w._suspensionMaxUpPart.CalculateConstraintProperties(_body, r1PlusU, w._contactBody, r2, negContactNormal);
				else
					w._suspensionMaxUpPart.Deactivate();

				// Friction and propulsion
				w._longitudinalPart.CalculateConstraintProperties(_body, r1PlusU, w._contactBody, r2, -w._contactLongitudinal);
				w._lateralPart.CalculateConstraintProperties(_body, r1PlusU, w._contactBody, r2, -w._contactLateral);
			}
			else
			{
				// No contact -> disable everything
				w._suspensionPart.Deactivate();
				w._suspensionMaxUpPart.Deactivate();
				w._longitudinalPart.Deactivate();
				w._lateralPart.Deactivate();
			}

		CalculatePitchRollConstraintProperties(bodyTransform);
	}

	public override void ResetWarmStart()
	{
		foreach (Wheel w in _wheels)
		{
			w._suspensionPart.Deactivate();
			w._suspensionMaxUpPart.Deactivate();
			w._longitudinalPart.Deactivate();
			w._lateralPart.Deactivate();
		}

		_pitchRollPart.Deactivate();
	}

	public override void WarmStartVelocityConstraint(float warmStartImpulseRatio)
	{
		foreach (Wheel w in _wheels)
			if (w._contactBody != null)
			{
				Vec3 negContactNormal = -w._contactNormal;

				w._suspensionPart.WarmStart(_body, w._contactBody, negContactNormal, warmStartImpulseRatio);
				w._suspensionMaxUpPart.WarmStart(_body, w._contactBody, negContactNormal, warmStartImpulseRatio);
				w._longitudinalPart.WarmStart(_body, w._contactBody, -w._contactLongitudinal, 0.0f); // Don't warm start the longitudinal part (the engine/brake force, we don't want to preserve anything from the last frame)
				w._lateralPart.WarmStart(_body, w._contactBody, -w._contactLateral, warmStartImpulseRatio);
			}

		_pitchRollPart.WarmStart(_body, Body.sFixedToWorld, warmStartImpulseRatio);
	}

	public override bool SolveVelocityConstraint(float deltaTime)
	{
		bool impulse = false;

		// Solve suspension
		foreach (Wheel w in _wheels)
			if (w._contactBody != null)
			{
				Vec3 negContactNormal = -w._contactNormal;

				// Suspension spring, note that it can only push and not pull
				if (w._suspensionPart.IsActive())
					impulse |= w._suspensionPart.SolveVelocityConstraint(_body, w._contactBody, negContactNormal, 0.0f, FLT_MAX);

				// When reaching the minimal suspension length only allow forces pushing the bodies away
				if (w._suspensionMaxUpPart.IsActive())
					impulse |= w._suspensionMaxUpPart.SolveVelocityConstraint(_body, w._contactBody, negContactNormal, 0.0f, FLT_MAX);
			}

		// Solve the horizontal movement of the vehicle
		impulse |= _controller.SolveLongitudinalAndLateralConstraints(deltaTime);

		// Apply the pitch / roll constraint to avoid the vehicle from toppling over
		if (_pitchRollPart.IsActive())
			impulse |= _pitchRollPart.SolveVelocityConstraint(_body, Body.sFixedToWorld, _pitchRollRotationAxis, 0, FLT_MAX);

		return impulse;
	}

	public override bool SolvePositionConstraint(float deltaTime, float baumgarte)
	{
		bool impulse = false;

		RMat44 bodyTransform = _body.GetWorldTransform();

		foreach (Wheel w in _wheels)
			if (w._contactBody != null)
			{
				WheelSettings settings = w._settings;

				// Check if we reached the 'max up' position now that the body has possibly moved
				// We do this by calculating the axle position at minimum suspension length and making sure it does not go through the
				// plane defined by the contact normal and the axle position when the contact happened
				// TODO: This assumes that only the vehicle moved and not the ground as we kept the axle contact plane in world space
				Vec3 wsDirection = bodyTransform.Multiply3x3(settings.mSuspensionDirection);
				RVec3 wsPosition = bodyTransform * settings.mPosition;
				RVec3 minSuspensionPos = wsPosition + settings.mSuspensionMinLength * wsDirection;
				float maxUpError = (float)(((RVec3)w._contactNormal).Dot(minSuspensionPos) - w._axlePlaneConstant);
				if (maxUpError < 0.0f)
				{
					Vec3 negContactNormal = -w._contactNormal;

					// Recalculate constraint properties since the body may have moved
					Vec3 r1PlusU, r2;
					CalculateSuspensionForcePoint(w, out r1PlusU, out r2);
					w._suspensionMaxUpPart.CalculateConstraintProperties(_body, r1PlusU, w._contactBody, r2, negContactNormal);

					impulse |= w._suspensionMaxUpPart.SolvePositionConstraint(_body, w._contactBody, negContactNormal, maxUpError, baumgarte);
				}
			}

		// Apply the pitch / roll constraint to avoid the vehicle from toppling over
		CalculatePitchRollConstraintProperties(bodyTransform);
		if (_pitchRollPart.IsActive())
			impulse |= _pitchRollPart.SolvePositionConstraint(_body, Body.sFixedToWorld, _cosPitchRollAngle - _cosMaxPitchRollAngle, baumgarte);

		return impulse;
	}

	public override void BuildIslands(uint32 constraintIndex, ref IslandBuilder builder, BodyManager bodyManager)
	{
		// Find dynamic bodies that our wheels are touching
		Span<BodyID> bodyIds = stackalloc BodyID[_wheels.Count + 1];
		int numBodies = 0;
		bool needsToActivate = false;
		foreach (Wheel w in _wheels)
			if (w._contactBody != null)
			{
				// Avoid adding duplicates
				bool duplicate = false;
				BodyID id = w._contactBody.GetID();
				for (int i = 0; i < numBodies; ++i)
					if (bodyIds[i] == id)
					{
						duplicate = true;
						break;
					}
				if (duplicate)
					continue;

				if (w._contactBody.IsDynamic())
				{
					bodyIds[numBodies++] = id;
					needsToActivate |= !w._contactBody.IsActive();
				}
			}

		// Activate bodies, note that if we get here we have already told the system that we're active so that means our main body needs to be active too
		if (!_body.IsActive())
		{
			// Our main body is not active, activate it too
			bodyIds[numBodies] = _body.GetID();
			bodyManager.ActivateBodies(bodyIds.Slice(0, numBodies + 1));
		}
		else if (needsToActivate)
		{
			// Only activate bodies the wheels are touching
			bodyManager.ActivateBodies(bodyIds.Slice(0, numBodies));
		}

		// Link dynamic bodies into the same island as the vehicle
		for (int i = 0; i < numBodies; ++i)
		{
			Body body = bodyManager.GetBody(bodyIds[i]);
			if (body.IsDynamic())
				builder.LinkBodies(_body.GetIndexInActiveBodiesInternal(), body.GetIndexInActiveBodiesInternal());
		}

		// Link the vehicle constraint to the car body
		builder.LinkConstraint(constraintIndex, _body.GetIndexInActiveBodiesInternal());
	}

	public override uint BuildIslandSplits(LargeIslandSplitter splitter) => splitter.AssignToNonParallelSplit(_body);

#if JPH_DEBUG_RENDERER
	public override void DrawConstraint(DebugRenderer renderer)
	{
		_controller.Draw(renderer);
	}

	public override void DrawConstraintLimits(DebugRenderer renderer)
	{
	}
#endif // JPH_DEBUG_RENDERER

	public override void SaveState(StateRecorder stream)
	{
		base.SaveState(stream);

		_controller.SaveState(stream);

		foreach (Wheel w in _wheels)
		{
			stream.Write(w._angularVelocity);
			stream.Write(w._angle);
			stream.Write(w._contactBodyID); // Used by MotorcycleController::PreCollide
			stream.Write(w._contactPosition); // Used by VehicleCollisionTester::PredictContactProperties
			stream.Write(w._contactNormal); // Used by MotorcycleController::PreCollide
			stream.Write(w._contactLateral); // Used by MotorcycleController::PreCollide
			stream.Write(w._suspensionLength); // Used by VehicleCollisionTester::PredictContactProperties

			w._suspensionPart.SaveState(stream);
			w._suspensionMaxUpPart.SaveState(stream);
			w._longitudinalPart.SaveState(stream);
			w._lateralPart.SaveState(stream);
		}

		stream.Write(_pitchRollRotationAxis); // When rotation is too small we use last frame so we need to store it
		_pitchRollPart.SaveState(stream);
		stream.Write(_currentStep);
	}

	public override void RestoreState(StateRecorder stream)
	{
		base.RestoreState(stream);

		_controller.RestoreState(stream);

		foreach (Wheel w in _wheels)
		{
			stream.Read(ref w._angularVelocity);
			stream.Read(ref w._angle);
			stream.Read(ref w._contactBodyID);
			stream.Read(ref w._contactPosition);
			stream.Read(ref w._contactNormal);
			stream.Read(ref w._contactLateral);
			stream.Read(ref w._suspensionLength);
			w._contactBody = null; // No longer valid

			w._suspensionPart.RestoreState(stream);
			w._suspensionMaxUpPart.RestoreState(stream);
			w._longitudinalPart.RestoreState(stream);
			w._lateralPart.RestoreState(stream);
		}

		stream.Read(ref _pitchRollRotationAxis);
		_pitchRollPart.RestoreState(stream);
		stream.Read(ref _currentStep);
	}

	public override ConstraintSettings GetConstraintSettings()
	{
		VehicleConstraintSettings settings = new();
		ToConstraintSettings(settings);
		settings.mUp = _up;
		settings.mForward = _forward;
		settings.mMaxPitchRollAngle = ACos(_cosMaxPitchRollAngle);
		settings.mWheels.Resize(_wheels.Count);
		for (int w = 0; w < _wheels.Count; ++w)
			settings.mWheels[w] = _wheels[w]._settings;
		settings.mAntiRollBars = new VehicleAntiRollBars(_antiRollBars);
		settings.mController = _controller.GetSettings();
		return settings;
	}

	// See: PhysicsStepListener
	public void OnStep(in PhysicsStepListenerContext context)
	{
		// Step only if we're in the broadphase
		if (!_body.IsInBroadPhase())
			return;

		// Callback to higher-level systems. We do it before PreCollide, in case steering changes.
		if (_preStepCallback != null)
			_preStepCallback(this, context);

		if (_isGravityOverridden)
		{
			// If gravity is overridden, we replace the normal gravity calculations
			if (_body.IsActive())
			{
				MotionProperties mp = _body.GetMotionProperties();
				mp.SetGravityFactor(0.0f);
				_body.AddForce(_gravityOverride / mp.GetInverseMass());
			}

			// And we calculate the world up using the custom gravity
			_worldUp = (-_gravityOverride).NormalizedOr(_worldUp);
		}
		else
		{
			// Calculate new world up vector by inverting gravity
			_worldUp = (-context.mPhysicsSystem.GetGravity()).NormalizedOr(_worldUp);
		}

		// Callback on our controller
		_controller.PreCollide(context.mDeltaTime, context.mPhysicsSystem);

		// Calculate if this constraint is active by checking if our main vehicle body is active or any of the bodies we touch are active
		_isActive = _body.IsActive();

		// Test how often we need to update the wheels
		uint numStepsBetweenCollisions = _isActive ? _numStepsBetweenCollisionTestActive : _numStepsBetweenCollisionTestInactive;

		RMat44 bodyTransform = _body.GetWorldTransform();

		// Test collision for wheels
		for (uint wheelIndex = 0; wheelIndex < _wheels.Count; ++wheelIndex)
		{
			Wheel w = _wheels[(int)wheelIndex];
			WheelSettings settings = w._settings;

			// Calculate suspension origin and direction
			RVec3 wsOrigin = bodyTransform * settings.mPosition;
			Vec3 wsDirection = bodyTransform.Multiply3x3(settings.mSuspensionDirection);

			// Test if we need to update this wheel
			if (numStepsBetweenCollisions == 0
				|| (_currentStep + wheelIndex) % numStepsBetweenCollisions != 0)
			{
				// Simplified wheel contact test
				if (!w._contactBodyID.IsInvalid())
				{
					// Test if the body is still valid
					w._contactBody = context.mPhysicsSystem.GetBodyLockInterfaceNoLock().TryGetBody(w._contactBodyID);
					if (w._contactBody == null)
					{
						// It's not, forget the contact
						w._contactBodyID = new BodyID();
						w._contactSubShapeID = new SubShapeID();
						w._suspensionLength = settings.mSuspensionMaxLength;
					}
					else
					{
						// Extrapolate the wheel contact properties
						_vehicleCollisionTester.PredictContactProperties(context.mPhysicsSystem, this, wheelIndex, wsOrigin, wsDirection, _body.GetID(), ref w._contactBody, ref w._contactSubShapeID, ref w._contactPosition, ref w._contactNormal, ref w._suspensionLength);
					}
				}
			}
			else
			{
				// Full wheel contact test, start by resetting the contact data
				w._contactBodyID = new BodyID();
				w._contactBody = null;
				w._contactSubShapeID = new SubShapeID();
				w._suspensionLength = settings.mSuspensionMaxLength;

				// Test collision to find the floor
				if (_vehicleCollisionTester.Collide(context.mPhysicsSystem, this, wheelIndex, wsOrigin, wsDirection, _body.GetID(), out w._contactBody, out w._contactSubShapeID, out w._contactPosition, out w._contactNormal, out w._suspensionLength))
				{
					// Store ID (pointer is not valid outside of the simulation step)
					w._contactBodyID = w._contactBody.GetID();
				}
			}

			if (w._contactBody != null)
			{
				// Store contact velocity, cache this as the contact body may be removed
				w._contactPointVelocity = w._contactBody.GetPointVelocity(w._contactPosition);

				// Determine plane constant for axle contact plane
				w._axlePlaneConstant = ((RVec3)w._contactNormal).Dot(wsOrigin + w._suspensionLength * wsDirection);

				// Check if body is active, if so the entire vehicle should be active
				_isActive |= w._contactBody.IsActive();

				// Determine world space forward using steering angle and body rotation
				Vec3 forward, up, right;
				GetWheelLocalBasis(w, out forward, out up, out right);
				forward = bodyTransform.Multiply3x3(forward);
				right = bodyTransform.Multiply3x3(right);

				// The longitudinal axis is in the up/forward plane
				w._contactLongitudinal = w._contactNormal.Cross(right);

				// Make sure that the longitudinal axis is aligned with the forward axis
				if (w._contactLongitudinal.Dot(forward) < 0.0f)
					w._contactLongitudinal = -w._contactLongitudinal;

				// Normalize it
				w._contactLongitudinal = w._contactLongitudinal.NormalizedOr(w._contactNormal.GetNormalizedPerpendicular());

				// The lateral axis is perpendicular to contact normal and longitudinal axis
				w._contactLateral = w._contactLongitudinal.Cross(w._contactNormal).Normalized();
			}
		}

		// Callback to higher-level systems. We do it immediately after wheel collision.
		if (_postCollideCallback != null)
			_postCollideCallback(this, context);

		// Calculate anti-rollbar impulses
		foreach (VehicleAntiRollBar r in _antiRollBars)
		{
			JPH.Assert(r.mStiffness >= 0.0f);

			Wheel lw = _wheels[(int)r.mLeftWheel];
			Wheel rw = _wheels[(int)r.mRightWheel];

			if (lw._contactBody != null && rw._contactBody != null)
			{
				// Calculate the impulse to apply based on the difference in suspension length
				float difference = rw._suspensionLength - lw._suspensionLength;
				float impulse = difference * r.mStiffness * context.mDeltaTime;
				lw._antiRollBarImpulse = -impulse;
				rw._antiRollBarImpulse = impulse;
			}
			else
			{
				// When one of the wheels is not on the ground we don't apply any impulses
				lw._antiRollBarImpulse = rw._antiRollBarImpulse = 0.0f;
			}
		}

		// Callback on our controller
		_controller.PostCollide(context.mDeltaTime, context.mPhysicsSystem);

		// Callback to higher-level systems. We do it before the sleep section, in case velocities change.
		if (_postStepCallback != null)
			_postStepCallback(this, context);

		// If the wheels are rotating, we don't want to go to sleep yet
		if (_body.GetAllowSleeping())
		{
			bool allowSleep = _controller.AllowSleep();
			if (allowSleep)
				foreach (Wheel w in _wheels)
					if (MathF.Abs(w._angularVelocity) > DegreesToRadians(10.0f))
					{
						allowSleep = false;
						break;
					}
			if (!allowSleep)
				_body.ResetSleepTimer();
		}

		// Increment step counter
		++_currentStep;
	}

	// Calculate the position where the suspension and traction forces should be applied in world space, relative to the center of mass of both bodies
	private void CalculateSuspensionForcePoint(Wheel wheel, out Vec3 r1PlusU, out Vec3 r2)
	{
		// Determine point to apply force to
		RVec3 forcePoint;
		if (wheel._settings.mEnableSuspensionForcePoint)
			forcePoint = _body.GetWorldTransform() * wheel._settings.mSuspensionForcePoint;
		else
			forcePoint = wheel._contactPosition;

		// Calculate r1 + u and r2
		r1PlusU = (Vec3)(forcePoint - _body.GetCenterOfMassPosition());
		r2 = (Vec3)(forcePoint - wheel._contactBody.GetCenterOfMassPosition());
	}

	// Calculate the constraint properties for mPitchRollPart
	private void CalculatePitchRollConstraintProperties(RMat44Arg bodyTransform)
	{
		// Check if a limit was specified
		if (_cosMaxPitchRollAngle > -1.0f)
		{
			// Calculate cos of angle between world up vector and vehicle up vector
			Vec3 vehicleUp = bodyTransform.Multiply3x3(_up);
			_cosPitchRollAngle = _worldUp.Dot(vehicleUp);
			if (_cosPitchRollAngle < _cosMaxPitchRollAngle)
			{
				// Calculate rotation axis to rotate vehicle towards up
				Vec3 rotationAxis = _worldUp.Cross(vehicleUp);
				float len = rotationAxis.Length();
				if (len > 0.0f)
					_pitchRollRotationAxis = rotationAxis / len;

				_pitchRollPart.CalculateConstraintProperties(_body, Body.sFixedToWorld, _pitchRollRotationAxis);
			}
			else
				_pitchRollPart.Deactivate();
		}
		else
			_pitchRollPart.Deactivate();
	}

	// Gravity override
	/// <summary>
	/// If the gravity is currently overridden
	/// </summary>
	private bool _isGravityOverridden = false;

	/// <summary>
	/// Gravity override value, replaces PhysicsSystem::GetGravity() when mIsGravityOverridden is true
	/// </summary>
	private Vec3 _gravityOverride = Vec3.sZero();

	// Simulation information
	/// <summary>
	/// Body of the vehicle
	/// </summary>
	private readonly Body _body;

	/// <summary>
	/// Local space forward vector for the vehicle
	/// </summary>
	private Vec3 _forward;

	/// <summary>
	/// Local space up vector for the vehicle
	/// </summary>
	private Vec3 _up;

	/// <summary>
	/// Vector indicating the world space up direction (used to limit vehicle pitch/roll)
	/// </summary>
	private Vec3 _worldUp;

	/// <summary>
	/// Wheel states of the vehicle
	/// </summary>
	private readonly Wheels _wheels = new();

	/// <summary>
	/// Anti rollbars of the vehicle
	/// </summary>
	private readonly VehicleAntiRollBars _antiRollBars;

	/// <summary>
	/// Controls the acceleration / deceleration of the vehicle
	/// </summary>
	private readonly VehicleController _controller;

	/// <summary>
	/// If this constraint is active
	/// </summary>
	private bool _isActive = false;

	/// <summary>
	/// Number of simulation steps between wheel collision tests when the vehicle is active
	/// </summary>
	private uint _numStepsBetweenCollisionTestActive = 1;

	/// <summary>
	/// Number of simulation steps between wheel collision tests when the vehicle is inactive
	/// </summary>
	private uint _numStepsBetweenCollisionTestInactive = 1;

	/// <summary>
	/// Current step number, used to determine when to test a wheel
	/// </summary>
	private uint _currentStep = 0;

	// Prevent vehicle from toppling over
	/// <summary>
	/// Cos of the max pitch/roll angle
	/// </summary>
	private float _cosMaxPitchRollAngle;

	/// <summary>
	/// Cos of the current pitch/roll angle
	/// </summary>
	private float _cosPitchRollAngle;

	/// <summary>
	/// Current axis along which to apply torque to prevent the car from toppling over
	/// </summary>
	private Vec3 _pitchRollRotationAxis = new(0, 1, 0);

	/// <summary>
	/// Constraint part that prevents the car from toppling over
	/// </summary>
	private AngleConstraintPart _pitchRollPart = new();

	// Interfaces
	/// <summary>
	/// Class that performs testing of collision for the wheels
	/// </summary>
	private VehicleCollisionTester _vehicleCollisionTester;

	private CombineFunction _combineFriction = (uint _, ref float longitudinalFriction, ref float lateralFriction, Body body2, in SubShapeID _) =>
	{
		float bodyFriction = body2.GetFriction();

		longitudinalFriction = Sqrt(longitudinalFriction * bodyFriction);
		lateralFriction = Sqrt(lateralFriction * bodyFriction);
	};

	// Callbacks
	private Action<VehicleConstraint, PhysicsStepListenerContext> _preStepCallback;
	private Action<VehicleConstraint, PhysicsStepListenerContext> _postCollideCallback;
	private Action<VehicleConstraint, PhysicsStepListenerContext> _postStepCallback;
}
