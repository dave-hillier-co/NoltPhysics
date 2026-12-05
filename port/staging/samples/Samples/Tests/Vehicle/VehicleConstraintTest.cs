// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class VehicleConstraintTest : VehicleTest, IDisposable
{
	// Description of the test
	public override string GetDescription()
	{
		return	"Shows how a car could be made with a vehicle constraint.\n" +
				"Use the arrow keys to drive. Z for hand brake.";
	}

	// Destructor
	// PORT-TODO(destructor): the destructor removes the step listener, so the owner must call Dispose
	public void Dispose()
	{
		mPhysicsSystem.RemoveStepListener(mVehicleConstraint);
	}

	// See: Test
	public override void Initialize()
	{
		base.Initialize();

		const float wheel_radius = 0.3f;
		const float wheel_width = 0.1f;
		const float half_vehicle_length = 2.0f;
		const float half_vehicle_width = 0.9f;
		const float half_vehicle_height = 0.2f;

		// Create collision testers
		mTesters[0] = new VehicleCollisionTesterRay(Layers.MOVING);
		mTesters[1] = new VehicleCollisionTesterCastSphere(Layers.MOVING, 0.5f * wheel_width);
		mTesters[2] = new VehicleCollisionTesterCastCylinder(Layers.MOVING);

		// Create vehicle body
		RVec3 position = new RVec3(0, 2, 0);
		Shape car_shape = new OffsetCenterOfMassShapeSettings(new Vec3(0, -half_vehicle_height, 0), new BoxShape(new Vec3(half_vehicle_width, half_vehicle_height, half_vehicle_length))).Create().Get();
		BodyCreationSettings car_body_settings = new BodyCreationSettings(car_shape, position, Quat.sRotation(Vec3.sAxisZ(), sInitialRollAngle), EMotionType.Dynamic, Layers.MOVING);
		car_body_settings.mOverrideMassProperties = EOverrideMassProperties.CalculateInertia;
		car_body_settings.mMassPropertiesOverride.mMass = 1500.0f;
		mCarBody = mBodyInterface.CreateBody(car_body_settings);
		mBodyInterface.AddBody(mCarBody.GetID(), EActivation.Activate);

		// Create vehicle constraint
		VehicleConstraintSettings vehicle = new VehicleConstraintSettings();
		vehicle.mDrawConstraintSize = 0.1f;
		vehicle.mMaxPitchRollAngle = sMaxRollAngle;

		// Suspension direction
		Vec3 front_suspension_dir = new Vec3(Tan(sFrontSuspensionSidewaysAngle), -1, Tan(sFrontSuspensionForwardAngle)).Normalized();
		Vec3 front_steering_axis = new Vec3(-Tan(sFrontKingPinAngle), 1, -Tan(sFrontCasterAngle)).Normalized();
		Vec3 front_wheel_up = new Vec3(Sin(sFrontCamber), Cos(sFrontCamber), 0);
		Vec3 front_wheel_forward = new Vec3(-Sin(sFrontToe), 0, Cos(sFrontToe));
		Vec3 rear_suspension_dir = new Vec3(Tan(sRearSuspensionSidewaysAngle), -1, Tan(sRearSuspensionForwardAngle)).Normalized();
		Vec3 rear_steering_axis = new Vec3(-Tan(sRearKingPinAngle), 1, -Tan(sRearCasterAngle)).Normalized();
		Vec3 rear_wheel_up = new Vec3(Sin(sRearCamber), Cos(sRearCamber), 0);
		Vec3 rear_wheel_forward = new Vec3(-Sin(sRearToe), 0, Cos(sRearToe));
		Vec3 flip_x = new Vec3(-1, 1, 1);

		// Wheels, left front
		WheelSettingsWV w1 = new WheelSettingsWV();
		w1.mPosition = new Vec3(half_vehicle_width, -0.9f * half_vehicle_height, half_vehicle_length - 2.0f * wheel_radius);
		w1.mSuspensionDirection = front_suspension_dir;
		w1.mSteeringAxis = front_steering_axis;
		w1.mWheelUp = front_wheel_up;
		w1.mWheelForward = front_wheel_forward;
		w1.mSuspensionMinLength = sFrontSuspensionMinLength;
		w1.mSuspensionMaxLength = sFrontSuspensionMaxLength;
		w1.mSuspensionSpring.mFrequency = sFrontSuspensionFrequency;
		w1.mSuspensionSpring.mDamping = sFrontSuspensionDamping;
		w1.mMaxSteerAngle = sMaxSteeringAngle;
		w1.mMaxHandBrakeTorque = 0.0f; // Front wheel doesn't have hand brake

		// Right front
		WheelSettingsWV w2 = new WheelSettingsWV();
		w2.mPosition = new Vec3(-half_vehicle_width, -0.9f * half_vehicle_height, half_vehicle_length - 2.0f * wheel_radius);
		w2.mSuspensionDirection = flip_x * front_suspension_dir;
		w2.mSteeringAxis = flip_x * front_steering_axis;
		w2.mWheelUp = flip_x * front_wheel_up;
		w2.mWheelForward = flip_x * front_wheel_forward;
		w2.mSuspensionMinLength = sFrontSuspensionMinLength;
		w2.mSuspensionMaxLength = sFrontSuspensionMaxLength;
		w2.mSuspensionSpring.mFrequency = sFrontSuspensionFrequency;
		w2.mSuspensionSpring.mDamping = sFrontSuspensionDamping;
		w2.mMaxSteerAngle = sMaxSteeringAngle;
		w2.mMaxHandBrakeTorque = 0.0f; // Front wheel doesn't have hand brake

		// Left rear
		WheelSettingsWV w3 = new WheelSettingsWV();
		w3.mPosition = new Vec3(half_vehicle_width, -0.9f * half_vehicle_height, -half_vehicle_length + 2.0f * wheel_radius);
		w3.mSuspensionDirection = rear_suspension_dir;
		w3.mSteeringAxis = rear_steering_axis;
		w3.mWheelUp = rear_wheel_up;
		w3.mWheelForward = rear_wheel_forward;
		w3.mSuspensionMinLength = sRearSuspensionMinLength;
		w3.mSuspensionMaxLength = sRearSuspensionMaxLength;
		w3.mSuspensionSpring.mFrequency = sRearSuspensionFrequency;
		w3.mSuspensionSpring.mDamping = sRearSuspensionDamping;
		w3.mMaxSteerAngle = 0.0f;

		// Right rear
		WheelSettingsWV w4 = new WheelSettingsWV();
		w4.mPosition = new Vec3(-half_vehicle_width, -0.9f * half_vehicle_height, -half_vehicle_length + 2.0f * wheel_radius);
		w4.mSuspensionDirection = flip_x * rear_suspension_dir;
		w4.mSteeringAxis = flip_x * rear_steering_axis;
		w4.mWheelUp = flip_x * rear_wheel_up;
		w4.mWheelForward = flip_x * rear_wheel_forward;
		w4.mSuspensionMinLength = sRearSuspensionMinLength;
		w4.mSuspensionMaxLength = sRearSuspensionMaxLength;
		w4.mSuspensionSpring.mFrequency = sRearSuspensionFrequency;
		w4.mSuspensionSpring.mDamping = sRearSuspensionDamping;
		w4.mMaxSteerAngle = 0.0f;

		vehicle.mWheels = [w1, w2, w3, w4];

		foreach (WheelSettings w in vehicle.mWheels)
		{
			w.mRadius = wheel_radius;
			w.mWidth = wheel_width;
		}

		WheeledVehicleControllerSettings controller = new WheeledVehicleControllerSettings();
		vehicle.mController = controller;

		// Differential
		// PORT-TODO(type): Array<T>::resize has no List<T> counterpart in the brief
		controller.mDifferentials.resize(sFourWheelDrive ? 2 : 1);
		controller.mDifferentials[0].mLeftWheel = 0;
		controller.mDifferentials[0].mRightWheel = 1;
		if (sFourWheelDrive)
		{
			controller.mDifferentials[1].mLeftWheel = 2;
			controller.mDifferentials[1].mRightWheel = 3;

			// Split engine torque
			controller.mDifferentials[0].mEngineTorqueRatio = controller.mDifferentials[1].mEngineTorqueRatio = 0.5f;
		}

		// Anti rollbars
		if (sAntiRollbar)
		{
			// PORT-TODO(type): Array<T>::resize has no List<T> counterpart in the brief
			vehicle.mAntiRollBars.resize(2);
			vehicle.mAntiRollBars[0].mLeftWheel = 0;
			vehicle.mAntiRollBars[0].mRightWheel = 1;
			vehicle.mAntiRollBars[1].mLeftWheel = 2;
			vehicle.mAntiRollBars[1].mRightWheel = 3;
		}

		mVehicleConstraint = new VehicleConstraint(mCarBody, vehicle);

		// The vehicle settings were tweaked with a buggy implementation of the longitudinal tire impulses, this meant that PhysicsSettings::mNumVelocitySteps times more impulse
		// could be applied than intended. To keep the behavior of the vehicle the same we increase the max longitudinal impulse by the same factor. In a future version the vehicle
		// will be retweaked.
		((WheeledVehicleController)mVehicleConstraint.GetController()).SetTireMaxImpulseCallback(
			(uint _, out float outLongitudinalImpulse, out float outLateralImpulse, float inSuspensionImpulse, float inLongitudinalFriction, float inLateralFriction, float _, float _, float _) =>
			{
				outLongitudinalImpulse = 10.0f * inLongitudinalFriction * inSuspensionImpulse;
				outLateralImpulse = inLateralFriction * inSuspensionImpulse;
			});

		mPhysicsSystem.AddConstraint(mVehicleConstraint);
		mPhysicsSystem.AddStepListener(mVehicleConstraint);

		UpdateCameraPivot();
	}

	public override void ProcessInput(in ProcessInputParams inParams)
	{
		// Determine acceleration and brake
		mForward = 0.0f;
		if (inParams.mKeyboard.IsKeyPressed(EKey.Up))
			mForward = 1.0f;
		else if (inParams.mKeyboard.IsKeyPressed(EKey.Down))
			mForward = -1.0f;

		// Check if we're reversing direction
		mBrake = 0.0f;
		if (mPreviousForward * mForward < 0.0f)
		{
			// Get vehicle velocity in local space to the body of the vehicle
			float velocity = (mCarBody.GetRotation().Conjugated() * mCarBody.GetLinearVelocity()).GetZ();
			if ((mForward > 0.0f && velocity < -0.1f) || (mForward < 0.0f && velocity > 0.1f))
			{
				// Brake while we've not stopped yet
				mForward = 0.0f;
				mBrake = 1.0f;
			}
			else
			{
				// When we've come to a stop, accept the new direction
				mPreviousForward = mForward;
			}
		}

		// Hand brake will cancel gas pedal
		mHandBrake = 0.0f;
		if (inParams.mKeyboard.IsKeyPressed(EKey.Z))
		{
			mForward = 0.0f;
			mHandBrake = 1.0f;
		}

		// Steering
		mRight = 0.0f;
		if (inParams.mKeyboard.IsKeyPressed(EKey.Left))
			mRight = -1.0f;
		else if (inParams.mKeyboard.IsKeyPressed(EKey.Right))
			mRight = 1.0f;
	}

	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		base.PrePhysicsUpdate(inParams);

		UpdateCameraPivot();

		// On user input, assure that the car is active
		if (mRight != 0.0f || mForward != 0.0f || mBrake != 0.0f || mHandBrake != 0.0f)
			mBodyInterface.ActivateBody(mCarBody.GetID());

		WheeledVehicleController controller = (WheeledVehicleController)mVehicleConstraint.GetController();

		// Update vehicle statistics
		controller.GetEngine().mMaxTorque = sMaxEngineTorque;
		controller.GetTransmission().mClutchStrength = sClutchStrength;

		// Set slip ratios to the same for everything
		float limited_slip_ratio = sLimitedSlipDifferentials ? 1.4f : FLT_MAX;
		controller.SetDifferentialLimitedSlipRatio(limited_slip_ratio);
		foreach (ref VehicleDifferentialSettings d in controller.GetDifferentials())
			d.mLimitedSlipRatio = limited_slip_ratio;

		// Pass the input on to the constraint
		controller.SetDriverInput(mForward, mRight, mBrake, mHandBrake);

		// Set the collision tester
		mVehicleConstraint.SetVehicleCollisionTester(mTesters[sCollisionMode]);

		if (sOverrideGravity)
		{
			// When overriding gravity is requested, we cast a sphere downwards (opposite to the previous up position) and use the contact normal as the new gravity direction
			SphereShape sphere = new SphereShape(0.5f);
			RShapeCast shape_cast = new RShapeCast(sphere, Vec3.sOne(), RMat44.sTranslation(mCarBody.GetPosition()), -3.0f * mVehicleConstraint.GetWorldUp());
			ShapeCastSettings settings = new ShapeCastSettings();
			ClosestHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> collector = new ClosestHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>();
			mPhysicsSystem.GetNarrowPhaseQuery().CastShape(shape_cast, settings, mCarBody.GetPosition(), collector, new SpecifiedBroadPhaseLayerFilter(BroadPhaseLayers.NON_MOVING), new SpecifiedObjectLayerFilter(Layers.NON_MOVING));
			if (collector.HadHit())
				mVehicleConstraint.OverrideGravity(9.81f * collector.mHit.mPenetrationAxis.Normalized());
			else
				mVehicleConstraint.ResetGravityOverride();
		}

		// Draw our wheels (this needs to be done in the pre update since we draw the bodies too in the state before the step)
		for (uint w = 0; w < 4; ++w)
		{
			WheelSettings settings = mVehicleConstraint.GetWheels()[(int)w].GetSettings();
			RMat44 wheel_transform = mVehicleConstraint.GetWheelWorldTransform(w, Vec3.sAxisY(), Vec3.sAxisX()); // The cylinder we draw is aligned with Y so we specify that as rotational axis
			mDebugRenderer.DrawCylinder(wheel_transform, 0.5f * settings.mWidth, settings.mRadius, Color.sGreen);
		}
	}

	public override void SaveInputState(StateRecorder inStream)
	{
		inStream.Write(mForward);
		inStream.Write(mPreviousForward);
		inStream.Write(mRight);
		inStream.Write(mBrake);
		inStream.Write(mHandBrake);
	}

	public override void RestoreInputState(StateRecorder inStream)
	{
		inStream.Read(mForward);
		inStream.Read(mPreviousForward);
		inStream.Read(mRight);
		inStream.Read(mBrake);
		inStream.Read(mHandBrake);
	}

	public override void GetInitialCamera(ref CameraState ioState)
	{
		// Position camera behind car
		RVec3 cam_tgt = new RVec3(0, 0, 5);
		ioState.mPos = new RVec3(0, 2.5f, -5);
		ioState.mForward = ((Vec3)(cam_tgt - ioState.mPos)).Normalized();
	}

	public override RMat44 GetCameraPivot(float inCameraHeading, float inCameraPitch)
	{
		return mCameraPivot;
	}

	public override void CreateSettingsMenu(ref DebugUI inUI, UIElement inSubMenu)
	{
		base.CreateSettingsMenu(inUI, inSubMenu);

		inUI.CreateSlider(inSubMenu, "Initial Roll Angle", RadiansToDegrees(sInitialRollAngle), 0.0f, 90.0f, 1.0f, (float inValue) => { sInitialRollAngle = DegreesToRadians(inValue); });
		inUI.CreateSlider(inSubMenu, "Max Roll Angle", RadiansToDegrees(sMaxRollAngle), 0.0f, 90.0f, 1.0f, (float inValue) => { sMaxRollAngle = DegreesToRadians(inValue); });
		inUI.CreateSlider(inSubMenu, "Max Steering Angle", RadiansToDegrees(sMaxSteeringAngle), 0.0f, 90.0f, 1.0f, (float inValue) => { sMaxSteeringAngle = DegreesToRadians(inValue); });
		inUI.CreateComboBox(inSubMenu, "Collision Mode", ["Ray", "Cast Sphere", "Cast Cylinder"], sCollisionMode, (int inItem) => { sCollisionMode = inItem; });
		inUI.CreateCheckBox(inSubMenu, "4 Wheel Drive", sFourWheelDrive, (UICheckBox.EState inState) => { sFourWheelDrive = inState == UICheckBox.STATE_CHECKED; });
		inUI.CreateCheckBox(inSubMenu, "Anti Rollbars", sAntiRollbar, (UICheckBox.EState inState) => { sAntiRollbar = inState == UICheckBox.STATE_CHECKED; });
		inUI.CreateCheckBox(inSubMenu, "Limited Slip Differentials", sLimitedSlipDifferentials, (UICheckBox.EState inState) => { sLimitedSlipDifferentials = inState == UICheckBox.STATE_CHECKED; });
		inUI.CreateCheckBox(inSubMenu, "Override Gravity", sOverrideGravity, (UICheckBox.EState inState) => { sOverrideGravity = inState == UICheckBox.STATE_CHECKED; });
		inUI.CreateSlider(inSubMenu, "Max Engine Torque", (float)sMaxEngineTorque, 100.0f, 2000.0f, 10.0f, (float inValue) => { sMaxEngineTorque = inValue; });
		inUI.CreateSlider(inSubMenu, "Clutch Strength", (float)sClutchStrength, 1.0f, 40.0f, 1.0f, (float inValue) => { sClutchStrength = inValue; });
		inUI.CreateSlider(inSubMenu, "Front Caster Angle", RadiansToDegrees(sFrontCasterAngle), -89.0f, 89.0f, 1.0f, (float inValue) => { sFrontCasterAngle = DegreesToRadians(inValue); });
		inUI.CreateSlider(inSubMenu, "Front King Pin Angle", RadiansToDegrees(sFrontKingPinAngle), -89.0f, 89.0f, 1.0f, (float inValue) => { sFrontKingPinAngle = DegreesToRadians(inValue); });
		inUI.CreateSlider(inSubMenu, "Front Camber", RadiansToDegrees(sFrontCamber), -89.0f, 89.0f, 1.0f, (float inValue) => { sFrontCamber = DegreesToRadians(inValue); });
		inUI.CreateSlider(inSubMenu, "Front Toe", RadiansToDegrees(sFrontToe), -89.0f, 89.0f, 1.0f, (float inValue) => { sFrontToe = DegreesToRadians(inValue); });
		inUI.CreateSlider(inSubMenu, "Front Suspension Forward Angle", RadiansToDegrees(sFrontSuspensionForwardAngle), -89.0f, 89.0f, 1.0f, (float inValue) => { sFrontSuspensionForwardAngle = DegreesToRadians(inValue); });
		inUI.CreateSlider(inSubMenu, "Front Suspension Sideways Angle", RadiansToDegrees(sFrontSuspensionSidewaysAngle), -89.0f, 89.0f, 1.0f, (float inValue) => { sFrontSuspensionSidewaysAngle = DegreesToRadians(inValue); });
		inUI.CreateSlider(inSubMenu, "Front Suspension Min Length", sFrontSuspensionMinLength, 0.0f, 3.0f, 0.01f, (float inValue) => { sFrontSuspensionMinLength = inValue; });
		inUI.CreateSlider(inSubMenu, "Front Suspension Max Length", sFrontSuspensionMaxLength, 0.0f, 3.0f, 0.01f, (float inValue) => { sFrontSuspensionMaxLength = inValue; });
		inUI.CreateSlider(inSubMenu, "Front Suspension Frequency", sFrontSuspensionFrequency, 0.1f, 5.0f, 0.01f, (float inValue) => { sFrontSuspensionFrequency = inValue; });
		inUI.CreateSlider(inSubMenu, "Front Suspension Damping", sFrontSuspensionDamping, 0.0f, 2.0f, 0.01f, (float inValue) => { sFrontSuspensionDamping = inValue; });
		inUI.CreateSlider(inSubMenu, "Rear Caster Angle", RadiansToDegrees(sRearCasterAngle), -89.0f, 89.0f, 1.0f, (float inValue) => { sRearCasterAngle = DegreesToRadians(inValue); });
		inUI.CreateSlider(inSubMenu, "Rear King Pin Angle", RadiansToDegrees(sRearKingPinAngle), -89.0f, 89.0f, 1.0f, (float inValue) => { sRearKingPinAngle = DegreesToRadians(inValue); });
		inUI.CreateSlider(inSubMenu, "Rear Camber", RadiansToDegrees(sRearCamber), -89.0f, 89.0f, 1.0f, (float inValue) => { sRearCamber = DegreesToRadians(inValue); });
		inUI.CreateSlider(inSubMenu, "Rear Toe", RadiansToDegrees(sRearToe), -89.0f, 89.0f, 1.0f, (float inValue) => { sRearToe = DegreesToRadians(inValue); });
		inUI.CreateSlider(inSubMenu, "Rear Suspension Forward Angle", RadiansToDegrees(sRearSuspensionForwardAngle), -89.0f, 89.0f, 1.0f, (float inValue) => { sRearSuspensionForwardAngle = DegreesToRadians(inValue); });
		inUI.CreateSlider(inSubMenu, "Rear Suspension Sideways Angle", RadiansToDegrees(sRearSuspensionSidewaysAngle), -89.0f, 89.0f, 1.0f, (float inValue) => { sRearSuspensionSidewaysAngle = DegreesToRadians(inValue); });
		inUI.CreateSlider(inSubMenu, "Rear Suspension Min Length", sRearSuspensionMinLength, 0.0f, 3.0f, 0.01f, (float inValue) => { sRearSuspensionMinLength = inValue; });
		inUI.CreateSlider(inSubMenu, "Rear Suspension Max Length", sRearSuspensionMaxLength, 0.0f, 3.0f, 0.01f, (float inValue) => { sRearSuspensionMaxLength = inValue; });
		inUI.CreateSlider(inSubMenu, "Rear Suspension Frequency", sRearSuspensionFrequency, 0.1f, 5.0f, 0.01f, (float inValue) => { sRearSuspensionFrequency = inValue; });
		inUI.CreateSlider(inSubMenu, "Rear Suspension Damping", sRearSuspensionDamping, 0.0f, 2.0f, 0.01f, (float inValue) => { sRearSuspensionDamping = inValue; });
		inUI.CreateTextButton(inSubMenu, "Accept", () => { RestartTest(); });
	}

	private void UpdateCameraPivot()
	{
		// Pivot is center of car and rotates with car around Y axis only
		Vec3 fwd = mCarBody.GetRotation().RotateAxisZ();
		fwd.SetY(0.0f);
		float len = fwd.Length();
		if (len != 0.0f)
			fwd /= len;
		else
			fwd = Vec3.sAxisZ();
		Vec3 up = Vec3.sAxisY();
		Vec3 right = up.Cross(fwd);
		mCameraPivot = new RMat44(new Vec4(right, 0), new Vec4(up, 0), new Vec4(fwd, 0), mCarBody.GetPosition());
	}

	private static float sInitialRollAngle = 0;
	private static float sMaxRollAngle = DegreesToRadians(60.0f);
	private static float sMaxSteeringAngle = DegreesToRadians(30.0f);
	private static int sCollisionMode = 2;
	private static bool sFourWheelDrive = false;
	private static bool sAntiRollbar = true;
	private static bool sLimitedSlipDifferentials = true;
	/// <summary>
	/// If true, gravity is overridden to always oppose the ground normal
	/// </summary>
	private static bool sOverrideGravity = false;
	private static float sMaxEngineTorque = 500.0f;
	private static float sClutchStrength = 10.0f;
	private static float sFrontCasterAngle = 0.0f;
	private static float sFrontKingPinAngle = 0.0f;
	private static float sFrontCamber = 0.0f;
	private static float sFrontToe = 0.0f;
	private static float sFrontSuspensionForwardAngle = 0.0f;
	private static float sFrontSuspensionSidewaysAngle = 0.0f;
	private static float sFrontSuspensionMinLength = 0.3f;
	private static float sFrontSuspensionMaxLength = 0.5f;
	private static float sFrontSuspensionFrequency = 1.5f;
	private static float sFrontSuspensionDamping = 0.5f;
	private static float sRearSuspensionForwardAngle = 0.0f;
	private static float sRearSuspensionSidewaysAngle = 0.0f;
	private static float sRearCasterAngle = 0.0f;
	private static float sRearKingPinAngle = 0.0f;
	private static float sRearCamber = 0.0f;
	private static float sRearToe = 0.0f;
	private static float sRearSuspensionMinLength = 0.3f;
	private static float sRearSuspensionMaxLength = 0.5f;
	private static float sRearSuspensionFrequency = 1.5f;
	private static float sRearSuspensionDamping = 0.5f;

	/// <summary>
	/// The vehicle
	/// </summary>
	private Body mCarBody;
	/// <summary>
	/// The vehicle constraint
	/// </summary>
	private VehicleConstraint mVehicleConstraint;
	/// <summary>
	/// Collision testers for the wheel
	/// </summary>
	private VehicleCollisionTester[] mTesters = new VehicleCollisionTester[3];
	/// <summary>
	/// The camera pivot, recorded before the physics update to align with the drawn world
	/// </summary>
	private RMat44 mCameraPivot = RMat44.sIdentity();

	// Player input
	private float mForward = 0.0f;
	/// <summary>
	/// Keeps track of last car direction so we know when to brake and when to accelerate
	/// </summary>
	private float mPreviousForward = 1.0f;
	private float mRight = 0.0f;
	private float mBrake = 0.0f;
	private float mHandBrake = 0.0f;
}
