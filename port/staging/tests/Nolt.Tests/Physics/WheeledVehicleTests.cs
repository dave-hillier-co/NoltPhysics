// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2022 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class WheeledVehicleTests
{
	public const int FL_WHEEL = 0;
	public const int FR_WHEEL = 1;
	public const int BL_WHEEL = 2;
	public const int BR_WHEEL = 3;

	// Simplified vehicle settings
	private struct VehicleSettings
	{
		public RVec3 mPosition = new RVec3(0, 2, 0);
		public bool mUseCastSphere = true;
		public float mWheelRadius = 0.3f;
		public float mWheelWidth = 0.1f;
		public float mHalfVehicleLength = 2.0f;
		public float mHalfVehicleWidth = 0.9f;
		public float mHalfVehicleHeight = 0.2f;
		public float mWheelOffsetHorizontal = 1.4f;
		public float mWheelOffsetVertical = 0.18f;
		public float mSuspensionMinLength = 0.3f;
		public float mSuspensionMaxLength = 0.5f;
		public float mMaxSteeringAngle = DegreesToRadians(30);
		public bool mFourWheelDrive = false;
		public float mFrontBackLimitedSlipRatio = 1.4f;
		public float mLeftRightLimitedSlipRatio = 1.4f;
		public bool mAntiRollbar = true;

		public VehicleSettings() { }
	}

	private struct TestLSDifferential_Test
	{
		public RVec3 mBlockPosition;      // Location of the box under the vehicle
		public bool mFourWheelDrive;      // 4WD or not
		public float mFBLSRatio;          // Limited slip ratio front-back
		public float mLRLSRatio;          // Limited slip ratio left-right
		public bool mFLHasContactPre;     // Which wheels should be in contact with the ground prior to the test
		public bool mFRHasContactPre;
		public bool mBLHasContactPre;
		public bool mBRHasContactPre;
		public bool mShouldMove;          // If the vehicle should be able to drive off the block
	}

	// Helper function to create a vehicle
	private static VehicleConstraint AddVehicle(ref PhysicsTestContext inContext, ref VehicleSettings inSettings)
	{
		// Create vehicle body
		// PORT-TODO(type): Ref<T> call chain Create().Get() on a Result type is not in the brief
		Shape car_shape = new OffsetCenterOfMassShapeSettings(new Vec3(0, -inSettings.mHalfVehicleHeight, 0), new BoxShape(new Vec3(inSettings.mHalfVehicleWidth, inSettings.mHalfVehicleHeight, inSettings.mHalfVehicleLength))).Create().Get();
		BodyCreationSettings car_body_settings = new BodyCreationSettings(car_shape, inSettings.mPosition, Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
		car_body_settings.mOverrideMassProperties = EOverrideMassProperties.CalculateInertia;
		car_body_settings.mMassPropertiesOverride.mMass = 1500.0f;
		Body car_body = inContext.GetBodyInterface().CreateBody(car_body_settings);
		inContext.GetBodyInterface().AddBody(car_body.GetID(), EActivation.Activate);

		// Create vehicle constraint
		VehicleConstraintSettings vehicle = new VehicleConstraintSettings();
		vehicle.mDrawConstraintSize = 0.1f;
		vehicle.mMaxPitchRollAngle = DegreesToRadians(60.0f);

		// Wheels
		WheelSettingsWV fl = new WheelSettingsWV();
		fl.mPosition = new Vec3(inSettings.mHalfVehicleWidth, -inSettings.mWheelOffsetVertical, inSettings.mWheelOffsetHorizontal);
		fl.mMaxSteerAngle = inSettings.mMaxSteeringAngle;
		fl.mMaxHandBrakeTorque = 0.0f; // Front wheel doesn't have hand brake

		WheelSettingsWV fr = new WheelSettingsWV();
		fr.mPosition = new Vec3(-inSettings.mHalfVehicleWidth, -inSettings.mWheelOffsetVertical, inSettings.mWheelOffsetHorizontal);
		fr.mMaxSteerAngle = inSettings.mMaxSteeringAngle;
		fr.mMaxHandBrakeTorque = 0.0f; // Front wheel doesn't have hand brake

		WheelSettingsWV bl = new WheelSettingsWV();
		bl.mPosition = new Vec3(inSettings.mHalfVehicleWidth, -inSettings.mWheelOffsetVertical, -inSettings.mWheelOffsetHorizontal);
		bl.mMaxSteerAngle = 0.0f;

		WheelSettingsWV br = new WheelSettingsWV();
		br.mPosition = new Vec3(-inSettings.mHalfVehicleWidth, -inSettings.mWheelOffsetVertical, -inSettings.mWheelOffsetHorizontal);
		br.mMaxSteerAngle = 0.0f;

		// PORT-TODO(type): Array<T>.resize has no mapping in this brief
		vehicle.mWheels.resize(4);
		vehicle.mWheels[FL_WHEEL] = fl;
		vehicle.mWheels[FR_WHEEL] = fr;
		vehicle.mWheels[BL_WHEEL] = bl;
		vehicle.mWheels[BR_WHEEL] = br;

		foreach (WheelSettings w in vehicle.mWheels)
		{
			w.mRadius = inSettings.mWheelRadius;
			w.mWidth = inSettings.mWheelWidth;
			w.mSuspensionMinLength = inSettings.mSuspensionMinLength;
			w.mSuspensionMaxLength = inSettings.mSuspensionMaxLength;
		}

		WheeledVehicleControllerSettings controller = new WheeledVehicleControllerSettings();
		vehicle.mController = controller;

		// Differential
		// PORT-TODO(type): Array<T>.resize has no mapping in this brief
		controller.mDifferentials.resize(inSettings.mFourWheelDrive ? 2 : 1);
		controller.mDifferentials[0].mLeftWheel = FL_WHEEL;
		controller.mDifferentials[0].mRightWheel = FR_WHEEL;
		controller.mDifferentials[0].mLimitedSlipRatio = inSettings.mLeftRightLimitedSlipRatio;
		controller.mDifferentialLimitedSlipRatio = inSettings.mFrontBackLimitedSlipRatio;
		if (inSettings.mFourWheelDrive)
		{
			controller.mDifferentials[1].mLeftWheel = BL_WHEEL;
			controller.mDifferentials[1].mRightWheel = BR_WHEEL;
			controller.mDifferentials[1].mLimitedSlipRatio = inSettings.mLeftRightLimitedSlipRatio;

			// Split engine torque
			controller.mDifferentials[0].mEngineTorqueRatio = controller.mDifferentials[1].mEngineTorqueRatio = 0.5f;
		}

		// Anti rollbars
		if (inSettings.mAntiRollbar)
		{
			// PORT-TODO(type): Array<T>.resize has no mapping in this brief
			vehicle.mAntiRollBars.resize(2);
			vehicle.mAntiRollBars[0].mLeftWheel = FL_WHEEL;
			vehicle.mAntiRollBars[0].mRightWheel = FR_WHEEL;
			vehicle.mAntiRollBars[1].mLeftWheel = BL_WHEEL;
			vehicle.mAntiRollBars[1].mRightWheel = BR_WHEEL;
		}

		// Create the constraint
		VehicleConstraint constraint = new VehicleConstraint(car_body, vehicle);

		// Create collision tester
		VehicleCollisionTester tester;
		if (inSettings.mUseCastSphere)
			tester = new VehicleCollisionTesterCastSphere(Layers.MOVING, 0.5f * inSettings.mWheelWidth);
		else
			tester = new VehicleCollisionTesterRay(Layers.MOVING);
		constraint.SetVehicleCollisionTester(tester);

		// Add to the world
		inContext.GetSystem().AddConstraint(constraint);
		inContext.GetSystem().AddStepListener(constraint);
		return constraint;
	}

	private static void CheckOnGround(VehicleConstraint inConstraint, in VehicleSettings inSettings, in BodyID inGroundID)
	{
		// Between min and max suspension length
		RVec3 pos = inConstraint.GetVehicleBody().GetPosition();
		CHECK(pos.GetY() > inSettings.mSuspensionMinLength + inSettings.mWheelOffsetVertical + inSettings.mHalfVehicleHeight);
		CHECK(pos.GetY() < inSettings.mSuspensionMaxLength + inSettings.mWheelOffsetVertical + inSettings.mHalfVehicleHeight);

		// Wheels touching ground
		foreach (Wheel w in inConstraint.GetWheels())
			CHECK(w.GetContactBodyID() == inGroundID);
	}

	[Fact]
	public void TestBasicWheeledVehicle()
	{
		PhysicsTestContext c = new PhysicsTestContext();
		BodyID floor_id = c.CreateFloor().GetID();

		VehicleSettings settings = new VehicleSettings();
		VehicleConstraint constraint = AddVehicle(ref c, ref settings);
		Body body = constraint.GetVehicleBody();
		WheeledVehicleController controller = (WheeledVehicleController)constraint.GetController();

		// Should start at specified position
		CHECK_APPROX_EQUAL(body.GetPosition(), settings.mPosition);

		// After 1 step we should not be at ground yet
		c.SimulateSingleStep();
		foreach (Wheel w in constraint.GetWheels())
			CHECK(w.GetContactBodyID().IsInvalid());
		CHECK(controller.GetTransmission().GetCurrentGear() == 0);

		// After 1 second we should be on ground but not moving horizontally
		c.Simulate(1.0f);
		CheckOnGround(constraint, settings, floor_id);
		RVec3 pos1 = body.GetPosition();
		CHECK_APPROX_EQUAL(pos1.GetX(), 0); // Not moving horizontally
		CHECK_APPROX_EQUAL(pos1.GetZ(), 0);
		CHECK(controller.GetTransmission().GetCurrentGear() == 0);

		// Start driving forward
		controller.SetDriverInput(1.0f, 0.0f, 0.0f, 0.0f);
		c.GetBodyInterface().ActivateBody(body.GetID());
		c.Simulate(2.0f);
		CheckOnGround(constraint, settings, floor_id);
		RVec3 pos2 = body.GetPosition();
		// PORT-TODO(type): _r real literal suffix has no C# form
		CHECK_APPROX_EQUAL(pos2.GetX(), 0, 1.0e-2_r); // Not moving left/right
		CHECK(pos2.GetZ() > pos1.GetZ() + 1.0f); // Moving in Z direction
		Vec3 vel = body.GetLinearVelocity();
		CHECK_APPROX_EQUAL(vel.GetX(), 0, 2.0e-2f); // Not moving left/right
		CHECK(vel.GetZ() > 1.0f); // Moving in Z direction
		CHECK(controller.GetTransmission().GetCurrentGear() > 0);

		// Brake
		controller.SetDriverInput(0.0f, 0.0f, 1.0f, 0.0f);
		c.GetBodyInterface().ActivateBody(body.GetID());
		c.Simulate(5.0f);
		CheckOnGround(constraint, settings, floor_id);
		CHECK(!body.IsActive()); // Car should have gone to sleep
		RVec3 pos3 = body.GetPosition();
		// PORT-TODO(type): _r real literal suffix has no C# form
		CHECK_APPROX_EQUAL(pos3.GetX(), 0, 2.0e-2_r); // Not moving left/right
		CHECK(pos3.GetZ() > pos2.GetZ() + 1.0f); // Moving in Z direction while braking
		vel = body.GetLinearVelocity();
		CHECK_APPROX_EQUAL(vel, Vec3.sZero(), 1.0e-3f); // Not moving

		// Start driving backwards
		controller.SetDriverInput(-1.0f, 0.0f, 0.0f, 0.0f);
		c.GetBodyInterface().ActivateBody(body.GetID());
		c.Simulate(2.0f);
		CheckOnGround(constraint, settings, floor_id);
		RVec3 pos4 = body.GetPosition();
		// PORT-TODO(type): _r real literal suffix has no C# form
		CHECK_APPROX_EQUAL(pos4.GetX(), 0, 3.0e-2_r); // Not moving left/right
		CHECK(pos4.GetZ() < pos3.GetZ() - 1.0f); // Moving in -Z direction
		vel = body.GetLinearVelocity();
		CHECK_APPROX_EQUAL(vel.GetX(), 0, 5.0e-2f); // Not moving left/right
		CHECK(vel.GetZ() < -1.0f); // Moving in -Z direction
		CHECK(controller.GetTransmission().GetCurrentGear() < 0);

		// Brake
		controller.SetDriverInput(0.0f, 0.0f, 1.0f, 0.0f);
		c.GetBodyInterface().ActivateBody(body.GetID());
		c.Simulate(5.0f);
		CheckOnGround(constraint, settings, floor_id);
		CHECK(!body.IsActive()); // Car should have gone to sleep
		RVec3 pos5 = body.GetPosition();
		// PORT-TODO(type): _r real literal suffix has no C# form
		CHECK_APPROX_EQUAL(pos5.GetX(), 0, 7.0e-2_r); // Not moving left/right
		CHECK(pos5.GetZ() < pos4.GetZ() - 1.0f); // Moving in -Z direction while braking
		vel = body.GetLinearVelocity();
		CHECK_APPROX_EQUAL(vel, Vec3.sZero(), 1.0e-3f); // Not moving

		// Turn right
		controller.SetDriverInput(1.0f, 1.0f, 0.0f, 0.0f);
		c.GetBodyInterface().ActivateBody(body.GetID());
		c.Simulate(2.0f);
		CheckOnGround(constraint, settings, floor_id);
		Vec3 omega = body.GetAngularVelocity();
		CHECK(omega.GetY() < -0.4f); // Rotating right
		CHECK(controller.GetTransmission().GetCurrentGear() > 0);

		// Hand brake
		controller.SetDriverInput(0.0f, 0.0f, 0.0f, 1.0f);
		c.GetBodyInterface().ActivateBody(body.GetID());
		c.Simulate(7.0f);
		CheckOnGround(constraint, settings, floor_id);
		CHECK(!body.IsActive()); // Car should have gone to sleep
		vel = body.GetLinearVelocity();
		CHECK_APPROX_EQUAL(vel, Vec3.sZero(), 1.0e-3f); // Not moving

		// Turn left
		controller.SetDriverInput(1.0f, -1.0f, 0.0f, 0.0f);
		c.GetBodyInterface().ActivateBody(body.GetID());
		c.Simulate(2.0f);
		CheckOnGround(constraint, settings, floor_id);
		omega = body.GetAngularVelocity();
		CHECK(omega.GetY() > 0.4f); // Rotating left
		CHECK(controller.GetTransmission().GetCurrentGear() > 0);
	}

	// Test case local struct, hoisted to a private nested type
	[Fact]
	public void TestLSDifferential()
	{
		TestLSDifferential_Test[] tests = {
			// Block Position,			4WD,	FBSlip,		LRSlip		FLPre,	FRPre,	BLPre,	BRPre,	ShouldMove
			new TestLSDifferential_Test { mBlockPosition = new RVec3(1, 0.5f, 0), mFourWheelDrive = true, mFBLSRatio = FLT_MAX, mLRLSRatio = FLT_MAX, mFLHasContactPre = false, mFRHasContactPre = true, mBLHasContactPre = false, mBRHasContactPre = true, mShouldMove = false },		// Block left, no limited slip -> vehicle can't move
			new TestLSDifferential_Test { mBlockPosition = new RVec3(1, 0.5f, 0), mFourWheelDrive = true, mFBLSRatio = 1.4f, mLRLSRatio = FLT_MAX, mFLHasContactPre = false, mFRHasContactPre = true, mBLHasContactPre = false, mBRHasContactPre = true, mShouldMove = false },		// Block left, only FB limited slip -> vehicle can't move
			new TestLSDifferential_Test { mBlockPosition = new RVec3(1, 0.5f, 0), mFourWheelDrive = true, mFBLSRatio = 1.4f, mLRLSRatio = 1.4f, mFLHasContactPre = false, mFRHasContactPre = true, mBLHasContactPre = false, mBRHasContactPre = true, mShouldMove = true },		// Block left, limited slip -> vehicle drives off
			new TestLSDifferential_Test { mBlockPosition = new RVec3(-1, 0.5f, 0), mFourWheelDrive = true, mFBLSRatio = FLT_MAX, mLRLSRatio = FLT_MAX, mFLHasContactPre = true, mFRHasContactPre = false, mBLHasContactPre = true, mBRHasContactPre = false, mShouldMove = false },		// Block right, no limited slip -> vehicle can't move
			new TestLSDifferential_Test { mBlockPosition = new RVec3(-1, 0.5f, 0), mFourWheelDrive = true, mFBLSRatio = 1.4f, mLRLSRatio = FLT_MAX, mFLHasContactPre = true, mFRHasContactPre = false, mBLHasContactPre = true, mBRHasContactPre = false, mShouldMove = false },		// Block right, only FB limited slip -> vehicle can't move
			new TestLSDifferential_Test { mBlockPosition = new RVec3(-1, 0.5f, 0), mFourWheelDrive = true, mFBLSRatio = 1.4f, mLRLSRatio = 1.4f, mFLHasContactPre = true, mFRHasContactPre = false, mBLHasContactPre = true, mBRHasContactPre = false, mShouldMove = true },		// Block right, limited slip -> vehicle drives off
			new TestLSDifferential_Test { mBlockPosition = new RVec3(0, 0.5f, 1.5f), mFourWheelDrive = true, mFBLSRatio = FLT_MAX, mLRLSRatio = FLT_MAX, mFLHasContactPre = false, mFRHasContactPre = false, mBLHasContactPre = true, mBRHasContactPre = true, mShouldMove = false },		// Block front, no limited slip -> vehicle can't move
			new TestLSDifferential_Test { mBlockPosition = new RVec3(0, 0.5f, 1.5f), mFourWheelDrive = true, mFBLSRatio = 1.4f, mLRLSRatio = FLT_MAX, mFLHasContactPre = false, mFRHasContactPre = false, mBLHasContactPre = true, mBRHasContactPre = true, mShouldMove = true },		// Block front, only FB limited slip -> vehicle drives off
			new TestLSDifferential_Test { mBlockPosition = new RVec3(0, 0.5f, 1.5f), mFourWheelDrive = true, mFBLSRatio = 1.4f, mLRLSRatio = 1.4f, mFLHasContactPre = false, mFRHasContactPre = false, mBLHasContactPre = true, mBRHasContactPre = true, mShouldMove = true },		// Block front, limited slip -> vehicle drives off
			new TestLSDifferential_Test { mBlockPosition = new RVec3(0, 0.5f, 1.5f), mFourWheelDrive = false, mFBLSRatio = 1.4f, mLRLSRatio = 1.4f, mFLHasContactPre = false, mFRHasContactPre = false, mBLHasContactPre = true, mBRHasContactPre = true, mShouldMove = false },		// Block front, limited slip, 2WD -> vehicle can't move
			new TestLSDifferential_Test { mBlockPosition = new RVec3(0, 0.5f, -1.5f), mFourWheelDrive = true, mFBLSRatio = FLT_MAX, mLRLSRatio = FLT_MAX, mFLHasContactPre = true, mFRHasContactPre = true, mBLHasContactPre = false, mBRHasContactPre = false, mShouldMove = false },		// Block back, no limited slip -> vehicle can't move
			new TestLSDifferential_Test { mBlockPosition = new RVec3(0, 0.5f, -1.5f), mFourWheelDrive = true, mFBLSRatio = 1.4f, mLRLSRatio = FLT_MAX, mFLHasContactPre = true, mFRHasContactPre = true, mBLHasContactPre = false, mBRHasContactPre = false, mShouldMove = true },		// Block back, only FB limited slip -> vehicle drives off
			new TestLSDifferential_Test { mBlockPosition = new RVec3(0, 0.5f, -1.5f), mFourWheelDrive = true, mFBLSRatio = 1.4f, mLRLSRatio = 1.4f, mFLHasContactPre = true, mFRHasContactPre = true, mBLHasContactPre = false, mBRHasContactPre = false, mShouldMove = true },		// Block back, limited slip -> vehicle drives off
			new TestLSDifferential_Test { mBlockPosition = new RVec3(0, 0.5f, -1.5f), mFourWheelDrive = false, mFBLSRatio = 1.4f, mLRLSRatio = 1.4f, mFLHasContactPre = true, mFRHasContactPre = true, mBLHasContactPre = false, mBRHasContactPre = false, mShouldMove = true },		// Block back, limited slip, 2WD -> vehicle drives off
		};

		foreach (TestLSDifferential_Test t in tests)
		{
			PhysicsTestContext c = new PhysicsTestContext();
			BodyID floor_id = c.CreateFloor().GetID();

			// Box under left side of the vehicle, left wheels won't be touching the ground
			Body box = c.CreateBox(t.mBlockPosition, Quat.sIdentity(), EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, Vec3.sReplicate(0.5f));
			box.SetFriction(1.0f);

			// Create vehicle
			VehicleSettings settings = new VehicleSettings();
			settings.mFourWheelDrive = t.mFourWheelDrive;
			settings.mFrontBackLimitedSlipRatio = t.mFBLSRatio;
			settings.mLeftRightLimitedSlipRatio = t.mLRLSRatio;

			VehicleConstraint constraint = AddVehicle(ref c, ref settings);
			Body body = constraint.GetVehicleBody();
			WheeledVehicleController controller = (WheeledVehicleController)constraint.GetController();

			// Give the wheels extra grip
			controller.SetTireMaxImpulseCallback(
				(uint _, out float outLongitudinalImpulse, out float outLateralImpulse, float inSuspensionImpulse, float inLongitudinalFriction, float inLateralFriction, float _, float _, float _) =>
				{
					outLongitudinalImpulse = 10.0f * inLongitudinalFriction * inSuspensionImpulse;
					outLateralImpulse = inLateralFriction * inSuspensionImpulse;
				});

			// Simulate till vehicle rests on block
			bool vehicle_on_floor = false;
			for (float time = 0; time < 2.0f; time += c.GetDeltaTime())
			{
				c.SimulateSingleStep();

				// Check pre condition
				if ((constraint.GetWheel(FL_WHEEL).GetContactBodyID() == (t.mFLHasContactPre ? floor_id : new BodyID()))
					&& (constraint.GetWheel(FR_WHEEL).GetContactBodyID() == (t.mFRHasContactPre ? floor_id : new BodyID()))
					&& (constraint.GetWheel(BL_WHEEL).GetContactBodyID() == (t.mBLHasContactPre ? floor_id : new BodyID()))
					&& (constraint.GetWheel(BR_WHEEL).GetContactBodyID() == (t.mBRHasContactPre ? floor_id : new BodyID())))
				{
					vehicle_on_floor = true;
					break;
				}
			}
			CHECK(vehicle_on_floor);
			// PORT-TODO(type): _r real literal suffix has no C# form
			CHECK_APPROX_EQUAL(body.GetPosition().GetZ(), 0, 0.03_r);

			// Start driving
			controller.SetDriverInput(1.0f, 0, 0, 0);
			c.GetBodyInterface().ActivateBody(body.GetID());
			c.Simulate(2.0f);

			// Check if vehicle had traction
			if (t.mShouldMove)
				CHECK(body.GetPosition().GetZ() > 0.5f);
			else
				// PORT-TODO(type): _r real literal suffix has no C# form
				CHECK_APPROX_EQUAL(body.GetPosition().GetZ(), 0, 0.06_r);
		}
	}
}
