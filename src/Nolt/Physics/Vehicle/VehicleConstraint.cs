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
	public PhysicsStepListener GetStepListener() => mStepListener ??= new StepListener(this);

	private sealed class StepListener : PhysicsStepListener
	{
		public StepListener(VehicleConstraint vehicle)
		{
			mVehicle = vehicle;
		}

		public void OnStep(in PhysicsStepListenerContext context) => mVehicle.OnStep(context);

		private readonly VehicleConstraint mVehicle;
	}

	private StepListener mStepListener;

	/// <summary>
	/// Constructor / destructor
	/// </summary>
	public VehicleConstraint(Body vehicleBody, VehicleConstraintSettings settings) : base(settings)
	{
		mBody = vehicleBody;
		mForward = settings.mForward;
		mUp = settings.mUp;
		mWorldUp = settings.mUp;
		mAntiRollBars = new VehicleAntiRollBars(settings.mAntiRollBars);

		// Check sanity of incoming settings
		JPH.Assert(settings.mUp.IsNormalized());
		JPH.Assert(settings.mForward.IsNormalized());
		JPH.Assert(settings.mWheels.Count != 0);

		// Store max pitch/roll angle
		SetMaxPitchRollAngle(settings.mMaxPitchRollAngle);

		// Construct our controller class
		mController = settings.mController.ConstructController(this);

		// Create wheels
		mWheels.Resize(settings.mWheels.Count);
		for (uint i = 0; i < mWheels.Count; ++i)
			mWheels[(int)i] = mController.ConstructWheel(settings.mWheels[(int)i]);

		// Use the body ID as a seed for the step counter so that not all vehicles will update at the same time
		mCurrentStep = (uint32)Hash64(vehicleBody.GetID().GetIndex());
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
	public void SetMaxPitchRollAngle(float maxPitchRollAngle) => mCosMaxPitchRollAngle = Cos(maxPitchRollAngle);

	public float GetMaxPitchRollAngle() => ACos(mCosMaxPitchRollAngle);

	/// <summary>
	/// Set the interface that tests collision between wheel and ground
	/// </summary>
	public void SetVehicleCollisionTester(VehicleCollisionTester tester) => mVehicleCollisionTester = tester;

	public VehicleCollisionTester GetVehicleCollisionTester() => mVehicleCollisionTester;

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
	public void SetCombineFriction(CombineFunction combineFriction) => mCombineFriction = combineFriction;

	public CombineFunction GetCombineFriction() => mCombineFriction;

	/// <summary>
	/// Callback function to notify of current stage in PhysicsStepListener::OnStep.
	/// </summary>
	// using StepCallback = function<void(VehicleConstraint &inVehicle, const PhysicsStepListenerContext &inContext)>;

	/// <summary>
	/// Callback function to notify that PhysicsStepListener::OnStep has started for this vehicle. Default is to do nothing.
	/// Can be used to allow higher-level code to e.g. control steering. This is the last moment that the position/orientation of the vehicle can be changed.
	/// Wheel collision checks have not been performed yet.
	/// </summary>
	public Action<VehicleConstraint, PhysicsStepListenerContext> GetPreStepCallback() => mPreStepCallback;

	public void SetPreStepCallback(Action<VehicleConstraint, PhysicsStepListenerContext> preStepCallback) => mPreStepCallback = preStepCallback;

	/// <summary>
	/// Callback function to notify that PhysicsStepListener::OnStep has just completed wheel collision checks. Default is to do nothing.
	/// Can be used to allow higher-level code to e.g. detect tire contact or to modify the velocity of the vehicle based on the wheel contacts.
	/// You should not change the position of the vehicle in this callback as the wheel collision checks have already been performed.
	/// </summary>
	public Action<VehicleConstraint, PhysicsStepListenerContext> GetPostCollideCallback() => mPostCollideCallback;

	public void SetPostCollideCallback(Action<VehicleConstraint, PhysicsStepListenerContext> postCollideCallback) => mPostCollideCallback = postCollideCallback;

	/// <summary>
	/// Callback function to notify that PhysicsStepListener::OnStep has completed for this vehicle. Default is to do nothing.
	/// Can be used to allow higher-level code to e.g. control the vehicle in the air.
	/// You should not change the position of the vehicle in this callback as the wheel collision checks have already been performed.
	/// </summary>
	public Action<VehicleConstraint, PhysicsStepListenerContext> GetPostStepCallback() => mPostStepCallback;

	public void SetPostStepCallback(Action<VehicleConstraint, PhysicsStepListenerContext> postStepCallback) => mPostStepCallback = postStepCallback;

	/// <summary>
	/// Override gravity for this vehicle. Note that overriding gravity will set the gravity factor of the vehicle body to 0 and apply gravity in the PhysicsStepListener instead.
	/// </summary>
	public void OverrideGravity(Vec3Arg gravity)
	{
		mGravityOverride = gravity;
		mIsGravityOverridden = true;
	}

	public bool IsGravityOverridden() => mIsGravityOverridden;

	public Vec3 GetGravityOverride() => mGravityOverride;

	public void ResetGravityOverride() // Note that resetting the gravity override will restore the gravity factor of the vehicle body to 1.
	{
		mIsGravityOverridden = false;
		mBody.GetMotionProperties().SetGravityFactor(1.0f);
	}

	/// <summary>
	/// Get the local space forward vector of the vehicle
	/// </summary>
	public Vec3 GetLocalForward() => mForward;

	/// <summary>
	/// Get the local space up vector of the vehicle
	/// </summary>
	public Vec3 GetLocalUp() => mUp;

	/// <summary>
	/// Vector indicating the world space up direction (used to limit vehicle pitch/roll), calculated every frame by inverting gravity
	/// </summary>
	public Vec3 GetWorldUp() => mWorldUp;

	/// <summary>
	/// Access to the vehicle body
	/// </summary>
	public Body GetVehicleBody() => mBody;

	// const overload: const is dropped, see the non-const method below
	// public const VehicleController GetController() const { return mController; }

	/// <summary>
	/// Access to the vehicle controller interface (determines acceleration / deceleration)
	/// </summary>
	public VehicleController GetController() => mController;

	// const overload: const is dropped, see the non-const method below
	// public const Wheels GetWheels() const { return mWheels; }

	/// <summary>
	/// Get the state of a wheels (writable interface, allows you to make changes to the configuration which will take effect the next time step)
	/// </summary>
	public Wheels GetWheels() => mWheels;

	// const overload: const is dropped, see the non-const method below
	// public const Wheel GetWheel(uint inIdx) const { return mWheels[inIdx]; }

	/// <summary>
	/// Get the state of a wheel
	/// </summary>
	public Wheel GetWheel(uint idx) => mWheels[(int)idx];

	/// <summary>
	/// Get the basis vectors for the wheel in local space to the vehicle body (note: basis does not rotate when the wheel rotates around its axis)
	/// </summary>
	/// <param name="wheel">Wheel to fetch basis for</param>
	/// <param name="forward">Forward vector for the wheel</param>
	/// <param name="up">Up vector for the wheel</param>
	/// <param name="right">Right vector for the wheel</param>
	public void GetWheelLocalBasis(Wheel wheel, out Vec3 forward, out Vec3 up, out Vec3 right)
	{
		WheelSettings settings = wheel.mSettings;

		Quat steerRotation = Quat.sRotation(settings.mSteeringAxis, wheel.mSteerAngle);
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
		JPH.Assert(wheelIndex < mWheels.Count);

		Wheel wheel = mWheels[(int)wheelIndex];
		WheelSettings settings = wheel.mSettings;

		// Use the two vectors provided to calculate a matrix that takes us from wheel model space to X = right, Y = up, Z = forward (the space where we will rotate the wheel)
		Mat44 wheelToRotational = new Mat44(new Vec4(wheelRight, 0), new Vec4(wheelUp, 0), new Vec4(wheelUp.Cross(wheelRight), 0), new Vec4(0, 0, 0, 1)).Transposed();

		// Calculate the matrix that takes us from the rotational space to vehicle local space
		Vec3 localForward, localUp, localRight;
		GetWheelLocalBasis(wheel, out localForward, out localUp, out localRight);
		Vec3 localWheelPos = settings.mPosition + settings.mSuspensionDirection * wheel.mSuspensionLength;
		Mat44 rotationalToLocal = new(new Vec4(localRight, 0), new Vec4(localUp, 0), new Vec4(localForward, 0), new Vec4(localWheelPos, 1));

		// Calculate transform of rotated wheel
		return rotationalToLocal * Mat44.sRotationX(wheel.mAngle) * wheelToRotational;
	}

	/// <summary>
	/// Get the transform of a wheel in world space, returns a matrix that transforms a cylinder aligned with the Y axis in world space
	/// </summary>
	/// <param name="wheelIndex">Index of the wheel to fetch</param>
	/// <param name="wheelRight">Unit vector that indicates right in model space of the wheel (so if you only have 1 wheel model, you probably want to specify the opposite direction for the left and right wheels)</param>
	/// <param name="wheelUp">Unit vector that indicates up in model space of the wheel</param>
	public RMat44 GetWheelWorldTransform(uint wheelIndex, Vec3Arg wheelRight, Vec3Arg wheelUp) => mBody.GetWorldTransform() * GetWheelLocalTransform(wheelIndex, wheelRight, wheelUp);

	// const overload: const is dropped, see the non-const method below
	// public const VehicleAntiRollBars GetAntiRollBars() const { return mAntiRollBars; }

	/// <summary>
	/// Access to the vehicle's anti roll bars
	/// </summary>
	public VehicleAntiRollBars GetAntiRollBars() => mAntiRollBars;

	/// <summary>
	/// Number of simulation steps between wheel collision tests when the vehicle is active. Default is 1. 0 = never, 1 = every step, 2 = every other step, etc.
	/// Note that if a vehicle has multiple wheels and the number of steps > 1, the wheels will be tested in a round robin fashion.
	/// If there are multiple vehicles, the tests will be spread out based on the BodyID of the vehicle.
	/// If you set this to test less than every step, you may see simulation artifacts. This setting can be used to reduce the cost of simulating vehicles in the distance.
	/// </summary>
	public void SetNumStepsBetweenCollisionTestActive(uint steps) => mNumStepsBetweenCollisionTestActive = steps;

	public uint GetNumStepsBetweenCollisionTestActive() => mNumStepsBetweenCollisionTestActive;

	/// <summary>
	/// Number of simulation steps between wheel collision tests when the vehicle is inactive. Default is 1. 0 = never, 1 = every step, 2 = every other step, etc.
	/// Note that if a vehicle has multiple wheels and the number of steps > 1, the wheels will be tested in a round robin fashion.
	/// If there are multiple vehicles, the tests will be spread out based on the BodyID of the vehicle.
	/// This number can be lower than the number of steps when the vehicle is active as the only purpose of this test is
	/// to allow the vehicle to wake up in response to bodies moving into the wheels but not touching the body of the vehicle.
	/// </summary>
	public void SetNumStepsBetweenCollisionTestInactive(uint steps) => mNumStepsBetweenCollisionTestInactive = steps;

	public uint GetNumStepsBetweenCollisionTestInactive() => mNumStepsBetweenCollisionTestInactive;

	// Generic interface of a constraint
	public override bool IsActive() => mIsActive && mBody.IsInBroadPhase() && base.IsActive();

	public override void NotifyShapeChanged(in BodyID bodyID, Vec3Arg deltaCOM)
	{
		/* Do nothing */
	}

	public override void SetupVelocityConstraint(float deltaTime)
	{
		RMat44 bodyTransform = mBody.GetWorldTransform();

		foreach (Wheel w in mWheels)
			if (w.mContactBody != null)
			{
				WheelSettings settings = w.mSettings;

				Vec3 negContactNormal = -w.mContactNormal;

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
						Vec3 forcePointXNegUp = forcePoint.Cross(-mUp);
						MotionProperties mp = mBody.GetMotionProperties();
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
					float c = w.mSuspensionLength - settings.mSuspensionMaxLength - settings.mSuspensionPreloadLength;

					w.mSuspensionPart.CalculateConstraintPropertiesWithStiffnessAndDamping(deltaTime, mBody, r1PlusU, w.mContactBody, r2, negContactNormal, w.mAntiRollBarImpulse, c, stiffness, damping);
				}
				else
					w.mSuspensionPart.Deactivate();

				// Check if we reached the 'max up' position and if so add a hard velocity constraint that stops any further movement in the normal direction
				if (w.mSuspensionLength < settings.mSuspensionMinLength)
					w.mSuspensionMaxUpPart.CalculateConstraintProperties(mBody, r1PlusU, w.mContactBody, r2, negContactNormal);
				else
					w.mSuspensionMaxUpPart.Deactivate();

				// Friction and propulsion
				w.mLongitudinalPart.CalculateConstraintProperties(mBody, r1PlusU, w.mContactBody, r2, -w.mContactLongitudinal);
				w.mLateralPart.CalculateConstraintProperties(mBody, r1PlusU, w.mContactBody, r2, -w.mContactLateral);
			}
			else
			{
				// No contact -> disable everything
				w.mSuspensionPart.Deactivate();
				w.mSuspensionMaxUpPart.Deactivate();
				w.mLongitudinalPart.Deactivate();
				w.mLateralPart.Deactivate();
			}

		CalculatePitchRollConstraintProperties(bodyTransform);
	}

	public override void ResetWarmStart()
	{
		foreach (Wheel w in mWheels)
		{
			w.mSuspensionPart.Deactivate();
			w.mSuspensionMaxUpPart.Deactivate();
			w.mLongitudinalPart.Deactivate();
			w.mLateralPart.Deactivate();
		}

		mPitchRollPart.Deactivate();
	}

	public override void WarmStartVelocityConstraint(float warmStartImpulseRatio)
	{
		foreach (Wheel w in mWheels)
			if (w.mContactBody != null)
			{
				Vec3 negContactNormal = -w.mContactNormal;

				w.mSuspensionPart.WarmStart(mBody, w.mContactBody, negContactNormal, warmStartImpulseRatio);
				w.mSuspensionMaxUpPart.WarmStart(mBody, w.mContactBody, negContactNormal, warmStartImpulseRatio);
				w.mLongitudinalPart.WarmStart(mBody, w.mContactBody, -w.mContactLongitudinal, 0.0f); // Don't warm start the longitudinal part (the engine/brake force, we don't want to preserve anything from the last frame)
				w.mLateralPart.WarmStart(mBody, w.mContactBody, -w.mContactLateral, warmStartImpulseRatio);
			}

		mPitchRollPart.WarmStart(mBody, Body.sFixedToWorld, warmStartImpulseRatio);
	}

	public override bool SolveVelocityConstraint(float deltaTime)
	{
		bool impulse = false;

		// Solve suspension
		foreach (Wheel w in mWheels)
			if (w.mContactBody != null)
			{
				Vec3 negContactNormal = -w.mContactNormal;

				// Suspension spring, note that it can only push and not pull
				if (w.mSuspensionPart.IsActive())
					impulse |= w.mSuspensionPart.SolveVelocityConstraint(mBody, w.mContactBody, negContactNormal, 0.0f, FLT_MAX);

				// When reaching the minimal suspension length only allow forces pushing the bodies away
				if (w.mSuspensionMaxUpPart.IsActive())
					impulse |= w.mSuspensionMaxUpPart.SolveVelocityConstraint(mBody, w.mContactBody, negContactNormal, 0.0f, FLT_MAX);
			}

		// Solve the horizontal movement of the vehicle
		impulse |= mController.SolveLongitudinalAndLateralConstraints(deltaTime);

		// Apply the pitch / roll constraint to avoid the vehicle from toppling over
		if (mPitchRollPart.IsActive())
			impulse |= mPitchRollPart.SolveVelocityConstraint(mBody, Body.sFixedToWorld, mPitchRollRotationAxis, 0, FLT_MAX);

		return impulse;
	}

	public override bool SolvePositionConstraint(float deltaTime, float baumgarte)
	{
		bool impulse = false;

		RMat44 bodyTransform = mBody.GetWorldTransform();

		foreach (Wheel w in mWheels)
			if (w.mContactBody != null)
			{
				WheelSettings settings = w.mSettings;

				// Check if we reached the 'max up' position now that the body has possibly moved
				// We do this by calculating the axle position at minimum suspension length and making sure it does not go through the
				// plane defined by the contact normal and the axle position when the contact happened
				// TODO: This assumes that only the vehicle moved and not the ground as we kept the axle contact plane in world space
				Vec3 wsDirection = bodyTransform.Multiply3x3(settings.mSuspensionDirection);
				RVec3 wsPosition = bodyTransform * settings.mPosition;
				RVec3 minSuspensionPos = wsPosition + settings.mSuspensionMinLength * wsDirection;
				float maxUpError = (float)(((RVec3)w.mContactNormal).Dot(minSuspensionPos) - w.mAxlePlaneConstant);
				if (maxUpError < 0.0f)
				{
					Vec3 negContactNormal = -w.mContactNormal;

					// Recalculate constraint properties since the body may have moved
					Vec3 r1PlusU, r2;
					CalculateSuspensionForcePoint(w, out r1PlusU, out r2);
					w.mSuspensionMaxUpPart.CalculateConstraintProperties(mBody, r1PlusU, w.mContactBody, r2, negContactNormal);

					impulse |= w.mSuspensionMaxUpPart.SolvePositionConstraint(mBody, w.mContactBody, negContactNormal, maxUpError, baumgarte);
				}
			}

		// Apply the pitch / roll constraint to avoid the vehicle from toppling over
		CalculatePitchRollConstraintProperties(bodyTransform);
		if (mPitchRollPart.IsActive())
			impulse |= mPitchRollPart.SolvePositionConstraint(mBody, Body.sFixedToWorld, mCosPitchRollAngle - mCosMaxPitchRollAngle, baumgarte);

		return impulse;
	}

	public override void BuildIslands(uint32 constraintIndex, ref IslandBuilder builder, BodyManager bodyManager)
	{
		// Find dynamic bodies that our wheels are touching
		Span<BodyID> bodyIds = stackalloc BodyID[mWheels.Count + 1];
		int numBodies = 0;
		bool needsToActivate = false;
		foreach (Wheel w in mWheels)
			if (w.mContactBody != null)
			{
				// Avoid adding duplicates
				bool duplicate = false;
				BodyID id = w.mContactBody.GetID();
				for (int i = 0; i < numBodies; ++i)
					if (bodyIds[i] == id)
					{
						duplicate = true;
						break;
					}
				if (duplicate)
					continue;

				if (w.mContactBody.IsDynamic())
				{
					bodyIds[numBodies++] = id;
					needsToActivate |= !w.mContactBody.IsActive();
				}
			}

		// Activate bodies, note that if we get here we have already told the system that we're active so that means our main body needs to be active too
		if (!mBody.IsActive())
		{
			// Our main body is not active, activate it too
			bodyIds[numBodies] = mBody.GetID();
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
				builder.LinkBodies(mBody.GetIndexInActiveBodiesInternal(), body.GetIndexInActiveBodiesInternal());
		}

		// Link the vehicle constraint to the car body
		builder.LinkConstraint(constraintIndex, mBody.GetIndexInActiveBodiesInternal());
	}

	public override uint BuildIslandSplits(LargeIslandSplitter splitter) => splitter.AssignToNonParallelSplit(mBody);

#if JPH_DEBUG_RENDERER
	public override void DrawConstraint(DebugRenderer renderer)
	{
		mController.Draw(renderer);
	}

	public override void DrawConstraintLimits(DebugRenderer renderer)
	{
	}
#endif // JPH_DEBUG_RENDERER

	public override void SaveState(StateRecorder stream)
	{
		base.SaveState(stream);

		mController.SaveState(stream);

		foreach (Wheel w in mWheels)
		{
			stream.Write(w.mAngularVelocity);
			stream.Write(w.mAngle);
			stream.Write(w.mContactBodyID); // Used by MotorcycleController::PreCollide
			stream.Write(w.mContactPosition); // Used by VehicleCollisionTester::PredictContactProperties
			stream.Write(w.mContactNormal); // Used by MotorcycleController::PreCollide
			stream.Write(w.mContactLateral); // Used by MotorcycleController::PreCollide
			stream.Write(w.mSuspensionLength); // Used by VehicleCollisionTester::PredictContactProperties

			w.mSuspensionPart.SaveState(stream);
			w.mSuspensionMaxUpPart.SaveState(stream);
			w.mLongitudinalPart.SaveState(stream);
			w.mLateralPart.SaveState(stream);
		}

		stream.Write(mPitchRollRotationAxis); // When rotation is too small we use last frame so we need to store it
		mPitchRollPart.SaveState(stream);
		stream.Write(mCurrentStep);
	}

	public override void RestoreState(StateRecorder stream)
	{
		base.RestoreState(stream);

		mController.RestoreState(stream);

		foreach (Wheel w in mWheels)
		{
			stream.Read(ref w.mAngularVelocity);
			stream.Read(ref w.mAngle);
			stream.Read(ref w.mContactBodyID);
			stream.Read(ref w.mContactPosition);
			stream.Read(ref w.mContactNormal);
			stream.Read(ref w.mContactLateral);
			stream.Read(ref w.mSuspensionLength);
			w.mContactBody = null; // No longer valid

			w.mSuspensionPart.RestoreState(stream);
			w.mSuspensionMaxUpPart.RestoreState(stream);
			w.mLongitudinalPart.RestoreState(stream);
			w.mLateralPart.RestoreState(stream);
		}

		stream.Read(ref mPitchRollRotationAxis);
		mPitchRollPart.RestoreState(stream);
		stream.Read(ref mCurrentStep);
	}

	public override ConstraintSettings GetConstraintSettings()
	{
		VehicleConstraintSettings settings = new();
		ToConstraintSettings(settings);
		settings.mUp = mUp;
		settings.mForward = mForward;
		settings.mMaxPitchRollAngle = ACos(mCosMaxPitchRollAngle);
		settings.mWheels.Resize(mWheels.Count);
		for (int w = 0; w < mWheels.Count; ++w)
			settings.mWheels[w] = mWheels[w].mSettings;
		settings.mAntiRollBars = new VehicleAntiRollBars(mAntiRollBars);
		settings.mController = mController.GetSettings();
		return settings;
	}

	// See: PhysicsStepListener
	public void OnStep(in PhysicsStepListenerContext context)
	{
		// Step only if we're in the broadphase
		if (!mBody.IsInBroadPhase())
			return;

		// Callback to higher-level systems. We do it before PreCollide, in case steering changes.
		if (mPreStepCallback != null)
			mPreStepCallback(this, context);

		if (mIsGravityOverridden)
		{
			// If gravity is overridden, we replace the normal gravity calculations
			if (mBody.IsActive())
			{
				MotionProperties mp = mBody.GetMotionProperties();
				mp.SetGravityFactor(0.0f);
				mBody.AddForce(mGravityOverride / mp.GetInverseMass());
			}

			// And we calculate the world up using the custom gravity
			mWorldUp = (-mGravityOverride).NormalizedOr(mWorldUp);
		}
		else
		{
			// Calculate new world up vector by inverting gravity
			mWorldUp = (-context.mPhysicsSystem.GetGravity()).NormalizedOr(mWorldUp);
		}

		// Callback on our controller
		mController.PreCollide(context.mDeltaTime, context.mPhysicsSystem);

		// Calculate if this constraint is active by checking if our main vehicle body is active or any of the bodies we touch are active
		mIsActive = mBody.IsActive();

		// Test how often we need to update the wheels
		uint numStepsBetweenCollisions = mIsActive ? mNumStepsBetweenCollisionTestActive : mNumStepsBetweenCollisionTestInactive;

		RMat44 bodyTransform = mBody.GetWorldTransform();

		// Test collision for wheels
		for (uint wheelIndex = 0; wheelIndex < mWheels.Count; ++wheelIndex)
		{
			Wheel w = mWheels[(int)wheelIndex];
			WheelSettings settings = w.mSettings;

			// Calculate suspension origin and direction
			RVec3 wsOrigin = bodyTransform * settings.mPosition;
			Vec3 wsDirection = bodyTransform.Multiply3x3(settings.mSuspensionDirection);

			// Test if we need to update this wheel
			if (numStepsBetweenCollisions == 0
				|| (mCurrentStep + wheelIndex) % numStepsBetweenCollisions != 0)
			{
				// Simplified wheel contact test
				if (!w.mContactBodyID.IsInvalid())
				{
					// Test if the body is still valid
					w.mContactBody = context.mPhysicsSystem.GetBodyLockInterfaceNoLock().TryGetBody(w.mContactBodyID);
					if (w.mContactBody == null)
					{
						// It's not, forget the contact
						w.mContactBodyID = new BodyID();
						w.mContactSubShapeID = new SubShapeID();
						w.mSuspensionLength = settings.mSuspensionMaxLength;
					}
					else
					{
						// Extrapolate the wheel contact properties
						mVehicleCollisionTester.PredictContactProperties(context.mPhysicsSystem, this, wheelIndex, wsOrigin, wsDirection, mBody.GetID(), ref w.mContactBody, ref w.mContactSubShapeID, ref w.mContactPosition, ref w.mContactNormal, ref w.mSuspensionLength);
					}
				}
			}
			else
			{
				// Full wheel contact test, start by resetting the contact data
				w.mContactBodyID = new BodyID();
				w.mContactBody = null;
				w.mContactSubShapeID = new SubShapeID();
				w.mSuspensionLength = settings.mSuspensionMaxLength;

				// Test collision to find the floor
				if (mVehicleCollisionTester.Collide(context.mPhysicsSystem, this, wheelIndex, wsOrigin, wsDirection, mBody.GetID(), out w.mContactBody, out w.mContactSubShapeID, out w.mContactPosition, out w.mContactNormal, out w.mSuspensionLength))
				{
					// Store ID (pointer is not valid outside of the simulation step)
					w.mContactBodyID = w.mContactBody.GetID();
				}
			}

			if (w.mContactBody != null)
			{
				// Store contact velocity, cache this as the contact body may be removed
				w.mContactPointVelocity = w.mContactBody.GetPointVelocity(w.mContactPosition);

				// Determine plane constant for axle contact plane
				w.mAxlePlaneConstant = ((RVec3)w.mContactNormal).Dot(wsOrigin + w.mSuspensionLength * wsDirection);

				// Check if body is active, if so the entire vehicle should be active
				mIsActive |= w.mContactBody.IsActive();

				// Determine world space forward using steering angle and body rotation
				Vec3 forward, up, right;
				GetWheelLocalBasis(w, out forward, out up, out right);
				forward = bodyTransform.Multiply3x3(forward);
				right = bodyTransform.Multiply3x3(right);

				// The longitudinal axis is in the up/forward plane
				w.mContactLongitudinal = w.mContactNormal.Cross(right);

				// Make sure that the longitudinal axis is aligned with the forward axis
				if (w.mContactLongitudinal.Dot(forward) < 0.0f)
					w.mContactLongitudinal = -w.mContactLongitudinal;

				// Normalize it
				w.mContactLongitudinal = w.mContactLongitudinal.NormalizedOr(w.mContactNormal.GetNormalizedPerpendicular());

				// The lateral axis is perpendicular to contact normal and longitudinal axis
				w.mContactLateral = w.mContactLongitudinal.Cross(w.mContactNormal).Normalized();
			}
		}

		// Callback to higher-level systems. We do it immediately after wheel collision.
		if (mPostCollideCallback != null)
			mPostCollideCallback(this, context);

		// Calculate anti-rollbar impulses
		foreach (VehicleAntiRollBar r in mAntiRollBars)
		{
			JPH.Assert(r.mStiffness >= 0.0f);

			Wheel lw = mWheels[(int)r.mLeftWheel];
			Wheel rw = mWheels[(int)r.mRightWheel];

			if (lw.mContactBody != null && rw.mContactBody != null)
			{
				// Calculate the impulse to apply based on the difference in suspension length
				float difference = rw.mSuspensionLength - lw.mSuspensionLength;
				float impulse = difference * r.mStiffness * context.mDeltaTime;
				lw.mAntiRollBarImpulse = -impulse;
				rw.mAntiRollBarImpulse = impulse;
			}
			else
			{
				// When one of the wheels is not on the ground we don't apply any impulses
				lw.mAntiRollBarImpulse = rw.mAntiRollBarImpulse = 0.0f;
			}
		}

		// Callback on our controller
		mController.PostCollide(context.mDeltaTime, context.mPhysicsSystem);

		// Callback to higher-level systems. We do it before the sleep section, in case velocities change.
		if (mPostStepCallback != null)
			mPostStepCallback(this, context);

		// If the wheels are rotating, we don't want to go to sleep yet
		if (mBody.GetAllowSleeping())
		{
			bool allowSleep = mController.AllowSleep();
			if (allowSleep)
				foreach (Wheel w in mWheels)
					if (MathF.Abs(w.mAngularVelocity) > DegreesToRadians(10.0f))
					{
						allowSleep = false;
						break;
					}
			if (!allowSleep)
				mBody.ResetSleepTimer();
		}

		// Increment step counter
		++mCurrentStep;
	}

	// Calculate the position where the suspension and traction forces should be applied in world space, relative to the center of mass of both bodies
	private void CalculateSuspensionForcePoint(Wheel wheel, out Vec3 r1PlusU, out Vec3 r2)
	{
		// Determine point to apply force to
		RVec3 forcePoint;
		if (wheel.mSettings.mEnableSuspensionForcePoint)
			forcePoint = mBody.GetWorldTransform() * wheel.mSettings.mSuspensionForcePoint;
		else
			forcePoint = wheel.mContactPosition;

		// Calculate r1 + u and r2
		r1PlusU = (Vec3)(forcePoint - mBody.GetCenterOfMassPosition());
		r2 = (Vec3)(forcePoint - wheel.mContactBody.GetCenterOfMassPosition());
	}

	// Calculate the constraint properties for mPitchRollPart
	private void CalculatePitchRollConstraintProperties(RMat44Arg bodyTransform)
	{
		// Check if a limit was specified
		if (mCosMaxPitchRollAngle > -1.0f)
		{
			// Calculate cos of angle between world up vector and vehicle up vector
			Vec3 vehicleUp = bodyTransform.Multiply3x3(mUp);
			mCosPitchRollAngle = mWorldUp.Dot(vehicleUp);
			if (mCosPitchRollAngle < mCosMaxPitchRollAngle)
			{
				// Calculate rotation axis to rotate vehicle towards up
				Vec3 rotationAxis = mWorldUp.Cross(vehicleUp);
				float len = rotationAxis.Length();
				if (len > 0.0f)
					mPitchRollRotationAxis = rotationAxis / len;

				mPitchRollPart.CalculateConstraintProperties(mBody, Body.sFixedToWorld, mPitchRollRotationAxis);
			}
			else
				mPitchRollPart.Deactivate();
		}
		else
			mPitchRollPart.Deactivate();
	}

	// Gravity override
	/// <summary>
	/// If the gravity is currently overridden
	/// </summary>
	private bool mIsGravityOverridden = false;

	/// <summary>
	/// Gravity override value, replaces PhysicsSystem::GetGravity() when mIsGravityOverridden is true
	/// </summary>
	private Vec3 mGravityOverride = Vec3.sZero();

	// Simulation information
	/// <summary>
	/// Body of the vehicle
	/// </summary>
	private readonly Body mBody;

	/// <summary>
	/// Local space forward vector for the vehicle
	/// </summary>
	private Vec3 mForward;

	/// <summary>
	/// Local space up vector for the vehicle
	/// </summary>
	private Vec3 mUp;

	/// <summary>
	/// Vector indicating the world space up direction (used to limit vehicle pitch/roll)
	/// </summary>
	private Vec3 mWorldUp;

	/// <summary>
	/// Wheel states of the vehicle
	/// </summary>
	private readonly Wheels mWheels = new();

	/// <summary>
	/// Anti rollbars of the vehicle
	/// </summary>
	private readonly VehicleAntiRollBars mAntiRollBars;

	/// <summary>
	/// Controls the acceleration / deceleration of the vehicle
	/// </summary>
	private readonly VehicleController mController;

	/// <summary>
	/// If this constraint is active
	/// </summary>
	private bool mIsActive = false;

	/// <summary>
	/// Number of simulation steps between wheel collision tests when the vehicle is active
	/// </summary>
	private uint mNumStepsBetweenCollisionTestActive = 1;

	/// <summary>
	/// Number of simulation steps between wheel collision tests when the vehicle is inactive
	/// </summary>
	private uint mNumStepsBetweenCollisionTestInactive = 1;

	/// <summary>
	/// Current step number, used to determine when to test a wheel
	/// </summary>
	private uint mCurrentStep = 0;

	// Prevent vehicle from toppling over
	/// <summary>
	/// Cos of the max pitch/roll angle
	/// </summary>
	private float mCosMaxPitchRollAngle;

	/// <summary>
	/// Cos of the current pitch/roll angle
	/// </summary>
	private float mCosPitchRollAngle;

	/// <summary>
	/// Current axis along which to apply torque to prevent the car from toppling over
	/// </summary>
	private Vec3 mPitchRollRotationAxis = new(0, 1, 0);

	/// <summary>
	/// Constraint part that prevents the car from toppling over
	/// </summary>
	private AngleConstraintPart mPitchRollPart = new();

	// Interfaces
	/// <summary>
	/// Class that performs testing of collision for the wheels
	/// </summary>
	private VehicleCollisionTester mVehicleCollisionTester;

	private CombineFunction mCombineFriction = (uint _, ref float longitudinalFriction, ref float lateralFriction, Body body2, in SubShapeID _) =>
	{
		float bodyFriction = body2.GetFriction();

		longitudinalFriction = Sqrt(longitudinalFriction * bodyFriction);
		lateralFriction = Sqrt(lateralFriction * bodyFriction);
	};

	// Callbacks
	private Action<VehicleConstraint, PhysicsStepListenerContext> mPreStepCallback;
	private Action<VehicleConstraint, PhysicsStepListenerContext> mPostCollideCallback;
	private Action<VehicleConstraint, PhysicsStepListenerContext> mPostStepCallback;
}
