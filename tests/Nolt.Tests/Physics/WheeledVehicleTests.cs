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
		public RVec3 Position = new(0, 2, 0);
		public bool UseCastSphere = true;
		public float WheelRadius = 0.3f;
		public float WheelWidth = 0.1f;
		public float HalfVehicleLength = 2.0f;
		public float HalfVehicleWidth = 0.9f;
		public float HalfVehicleHeight = 0.2f;
		public float WheelOffsetHorizontal = 1.4f;
		public float WheelOffsetVertical = 0.18f;
		public float SuspensionMinLength = 0.3f;
		public float SuspensionMaxLength = 0.5f;
		public float MaxSteeringAngle = DegreesToRadians(30);
		public bool FourWheelDrive = false;
		public float FrontBackLimitedSlipRatio = 1.4f;
		public float LeftRightLimitedSlipRatio = 1.4f;
		public bool AntiRollbar = true;

		public VehicleSettings() { }
	}

	private struct TestLSDifferential_Test
	{
		public RVec3 BlockPosition;      // Location of the box under the vehicle
		public bool FourWheelDrive;      // 4WD or not
		public float FBLSRatio;          // Limited slip ratio front-back
		public float LRLSRatio;          // Limited slip ratio left-right
		public bool FLHasContactPre;     // Which wheels should be in contact with the ground prior to the test
		public bool FRHasContactPre;
		public bool BLHasContactPre;
		public bool BRHasContactPre;
		public bool ShouldMove;          // If the vehicle should be able to drive off the block
	}

	// Helper function to create a vehicle
	private static VehicleConstraint AddVehicle(ref PhysicsTestContext context, ref VehicleSettings settings)
	{
		// Create vehicle body
		Shape carShape = new OffsetCenterOfMassShapeSettings(new Vec3(0, -settings.HalfVehicleHeight, 0), new BoxShape(new Vec3(settings.HalfVehicleWidth, settings.HalfVehicleHeight, settings.HalfVehicleLength))).Create().Get();
		BodyCreationSettings carBodySettings = new(carShape, settings.Position, Quat.Identity(), MotionType.Dynamic, Layers.MOVING);
		carBodySettings.OverrideMassProperties = OverrideMassProperties.CalculateInertia;
		carBodySettings.MassPropertiesOverride.Mass = 1500.0f;
		Body carBody = context.GetBodyInterface().CreateBody(carBodySettings);
		context.GetBodyInterface().AddBody(carBody.GetID(), Activation.Activate);

		// Create vehicle constraint
		VehicleConstraintSettings vehicle = new();
		vehicle.DrawConstraintSize = 0.1f;
		vehicle.MaxPitchRollAngle = DegreesToRadians(60.0f);

		// Wheels
		WheelSettingsWV fl = new();
		fl.Position = new Vec3(settings.HalfVehicleWidth, -settings.WheelOffsetVertical, settings.WheelOffsetHorizontal);
		fl.MaxSteerAngle = settings.MaxSteeringAngle;
		fl.MaxHandBrakeTorque = 0.0f; // Front wheel doesn't have hand brake

		WheelSettingsWV fr = new();
		fr.Position = new Vec3(-settings.HalfVehicleWidth, -settings.WheelOffsetVertical, settings.WheelOffsetHorizontal);
		fr.MaxSteerAngle = settings.MaxSteeringAngle;
		fr.MaxHandBrakeTorque = 0.0f; // Front wheel doesn't have hand brake

		WheelSettingsWV bl = new();
		bl.Position = new Vec3(settings.HalfVehicleWidth, -settings.WheelOffsetVertical, -settings.WheelOffsetHorizontal);
		bl.MaxSteerAngle = 0.0f;

		WheelSettingsWV br = new();
		br.Position = new Vec3(-settings.HalfVehicleWidth, -settings.WheelOffsetVertical, -settings.WheelOffsetHorizontal);
		br.MaxSteerAngle = 0.0f;

		vehicle.Wheels.Resize(4);
		vehicle.Wheels[FL_WHEEL] = fl;
		vehicle.Wheels[FR_WHEEL] = fr;
		vehicle.Wheels[BL_WHEEL] = bl;
		vehicle.Wheels[BR_WHEEL] = br;

		foreach (WheelSettings w in vehicle.Wheels)
		{
			w.Radius = settings.WheelRadius;
			w.Width = settings.WheelWidth;
			w.SuspensionMinLength = settings.SuspensionMinLength;
			w.SuspensionMaxLength = settings.SuspensionMaxLength;
		}

		WheeledVehicleControllerSettings controller = new();
		vehicle.Controller = controller;

		// Differential
		controller.Differentials.Resize(settings.FourWheelDrive ? 2 : 1, new VehicleDifferentialSettings());
		VehicleDifferentialSettings differential0 = controller.Differentials[0];
		differential0.LeftWheel = FL_WHEEL;
		differential0.RightWheel = FR_WHEEL;
		differential0.LimitedSlipRatio = settings.LeftRightLimitedSlipRatio;
		controller.Differentials[0] = differential0;
		controller.DifferentialLimitedSlipRatio = settings.FrontBackLimitedSlipRatio;
		if (settings.FourWheelDrive)
		{
			VehicleDifferentialSettings differential1 = controller.Differentials[1];
			differential1.LeftWheel = BL_WHEEL;
			differential1.RightWheel = BR_WHEEL;
			differential1.LimitedSlipRatio = settings.LeftRightLimitedSlipRatio;

			// Split engine torque
			differential0.EngineTorqueRatio = differential1.EngineTorqueRatio = 0.5f;
			controller.Differentials[0] = differential0;
			controller.Differentials[1] = differential1;
		}

		// Anti rollbars
		if (settings.AntiRollbar)
		{
			vehicle.AntiRollBars.Resize(2);
			VehicleAntiRollBar antiRollBar0 = vehicle.AntiRollBars[0];
			antiRollBar0.LeftWheel = FL_WHEEL;
			antiRollBar0.RightWheel = FR_WHEEL;
			vehicle.AntiRollBars[0] = antiRollBar0;
			VehicleAntiRollBar antiRollBar1 = vehicle.AntiRollBars[1];
			antiRollBar1.LeftWheel = BL_WHEEL;
			antiRollBar1.RightWheel = BR_WHEEL;
			vehicle.AntiRollBars[1] = antiRollBar1;
		}

		// Create the constraint
		VehicleConstraint constraint = new(carBody, vehicle);

		// Create collision tester
		VehicleCollisionTester tester;
		if (settings.UseCastSphere)
			tester = new VehicleCollisionTesterCastSphere(Layers.MOVING, 0.5f * settings.WheelWidth);
		else
			tester = new VehicleCollisionTesterRay(Layers.MOVING);
		constraint.SetVehicleCollisionTester(tester);

		// Add to the world
		context.GetSystem().AddConstraint(constraint);
		context.GetSystem().AddStepListener(constraint.GetStepListener());
		return constraint;
	}

	private static void CheckOnGround(VehicleConstraint constraint, in VehicleSettings settings, in BodyID groundID)
	{
		// Between min and max suspension length
		RVec3 pos = constraint.GetVehicleBody().GetPosition();
		CHECK(pos.GetY() > settings.SuspensionMinLength + settings.WheelOffsetVertical + settings.HalfVehicleHeight);
		CHECK(pos.GetY() < settings.SuspensionMaxLength + settings.WheelOffsetVertical + settings.HalfVehicleHeight);

		// Wheels touching ground
		foreach (Wheel w in constraint.GetWheels())
			CHECK(w.GetContactBodyID() == groundID);
	}

	[Fact]
	public void TestBasicWheeledVehicle()
	{
		PhysicsTestContext c = new();
		BodyID floorId = c.CreateFloor().GetID();

		VehicleSettings settings = new();
		VehicleConstraint constraint = AddVehicle(ref c, ref settings);
		Body body = constraint.GetVehicleBody();
		WheeledVehicleController controller = (WheeledVehicleController)constraint.GetController();

		// Should start at specified position
		CHECK_APPROX_EQUAL(body.GetPosition(), settings.Position);

		// After 1 step we should not be at ground yet
		c.SimulateSingleStep();
		foreach (Wheel w in constraint.GetWheels())
			CHECK(w.GetContactBodyID().IsInvalid());
		CHECK(controller.GetTransmission().GetCurrentGear() == 0);

		// After 1 second we should be on ground but not moving horizontally
		c.Simulate(1.0f);
		CheckOnGround(constraint, settings, floorId);
		RVec3 pos1 = body.GetPosition();
		CHECK_APPROX_EQUAL(pos1.GetX(), 0); // Not moving horizontally
		CHECK_APPROX_EQUAL(pos1.GetZ(), 0);
		CHECK(controller.GetTransmission().GetCurrentGear() == 0);

		// Start driving forward
		controller.SetDriverInput(1.0f, 0.0f, 0.0f, 0.0f);
		c.GetBodyInterface().ActivateBody(body.GetID());
		c.Simulate(2.0f);
		CheckOnGround(constraint, settings, floorId);
		RVec3 pos2 = body.GetPosition();
		CHECK_APPROX_EQUAL(pos2.GetX(), 0, (Real)1.0e-2); // Not moving left/right
		CHECK(pos2.GetZ() > pos1.GetZ() + 1.0f); // Moving in Z direction
		Vec3 vel = body.GetLinearVelocity();
		CHECK_APPROX_EQUAL(vel.GetX(), 0, 2.0e-2f); // Not moving left/right
		CHECK(vel.GetZ() > 1.0f); // Moving in Z direction
		CHECK(controller.GetTransmission().GetCurrentGear() > 0);

		// Brake
		controller.SetDriverInput(0.0f, 0.0f, 1.0f, 0.0f);
		c.GetBodyInterface().ActivateBody(body.GetID());
		c.Simulate(5.0f);
		CheckOnGround(constraint, settings, floorId);
		CHECK(!body.IsActive()); // Car should have gone to sleep
		RVec3 pos3 = body.GetPosition();
		CHECK_APPROX_EQUAL(pos3.GetX(), 0, (Real)2.0e-2); // Not moving left/right
		CHECK(pos3.GetZ() > pos2.GetZ() + 1.0f); // Moving in Z direction while braking
		vel = body.GetLinearVelocity();
		CHECK_APPROX_EQUAL(vel, Vec3.Zero(), 1.0e-3f); // Not moving

		// Start driving backwards
		controller.SetDriverInput(-1.0f, 0.0f, 0.0f, 0.0f);
		c.GetBodyInterface().ActivateBody(body.GetID());
		c.Simulate(2.0f);
		CheckOnGround(constraint, settings, floorId);
		RVec3 pos4 = body.GetPosition();
		CHECK_APPROX_EQUAL(pos4.GetX(), 0, (Real)3.0e-2); // Not moving left/right
		CHECK(pos4.GetZ() < pos3.GetZ() - 1.0f); // Moving in -Z direction
		vel = body.GetLinearVelocity();
		CHECK_APPROX_EQUAL(vel.GetX(), 0, 5.0e-2f); // Not moving left/right
		CHECK(vel.GetZ() < -1.0f); // Moving in -Z direction
		CHECK(controller.GetTransmission().GetCurrentGear() < 0);

		// Brake
		controller.SetDriverInput(0.0f, 0.0f, 1.0f, 0.0f);
		c.GetBodyInterface().ActivateBody(body.GetID());
		c.Simulate(5.0f);
		CheckOnGround(constraint, settings, floorId);
		CHECK(!body.IsActive()); // Car should have gone to sleep
		RVec3 pos5 = body.GetPosition();
		CHECK_APPROX_EQUAL(pos5.GetX(), 0, (Real)7.0e-2); // Not moving left/right
		CHECK(pos5.GetZ() < pos4.GetZ() - 1.0f); // Moving in -Z direction while braking
		vel = body.GetLinearVelocity();
		CHECK_APPROX_EQUAL(vel, Vec3.Zero(), 1.0e-3f); // Not moving

		// Turn right
		controller.SetDriverInput(1.0f, 1.0f, 0.0f, 0.0f);
		c.GetBodyInterface().ActivateBody(body.GetID());
		c.Simulate(2.0f);
		CheckOnGround(constraint, settings, floorId);
		Vec3 omega = body.GetAngularVelocity();
		CHECK(omega.GetY() < -0.4f); // Rotating right
		CHECK(controller.GetTransmission().GetCurrentGear() > 0);

		// Hand brake
		controller.SetDriverInput(0.0f, 0.0f, 0.0f, 1.0f);
		c.GetBodyInterface().ActivateBody(body.GetID());
		c.Simulate(7.0f);
		CheckOnGround(constraint, settings, floorId);
		CHECK(!body.IsActive()); // Car should have gone to sleep
		vel = body.GetLinearVelocity();
		CHECK_APPROX_EQUAL(vel, Vec3.Zero(), 1.0e-3f); // Not moving

		// Turn left
		controller.SetDriverInput(1.0f, -1.0f, 0.0f, 0.0f);
		c.GetBodyInterface().ActivateBody(body.GetID());
		c.Simulate(2.0f);
		CheckOnGround(constraint, settings, floorId);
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
			new() { BlockPosition = new RVec3(1, 0.5f, 0), FourWheelDrive = true, FBLSRatio = FLT_MAX, LRLSRatio = FLT_MAX, FLHasContactPre = false, FRHasContactPre = true, BLHasContactPre = false, BRHasContactPre = true, ShouldMove = false },		// Block left, no limited slip -> vehicle can't move
			new() { BlockPosition = new RVec3(1, 0.5f, 0), FourWheelDrive = true, FBLSRatio = 1.4f, LRLSRatio = FLT_MAX, FLHasContactPre = false, FRHasContactPre = true, BLHasContactPre = false, BRHasContactPre = true, ShouldMove = false },		// Block left, only FB limited slip -> vehicle can't move
			new() { BlockPosition = new RVec3(1, 0.5f, 0), FourWheelDrive = true, FBLSRatio = 1.4f, LRLSRatio = 1.4f, FLHasContactPre = false, FRHasContactPre = true, BLHasContactPre = false, BRHasContactPre = true, ShouldMove = true },		// Block left, limited slip -> vehicle drives off
			new() { BlockPosition = new RVec3(-1, 0.5f, 0), FourWheelDrive = true, FBLSRatio = FLT_MAX, LRLSRatio = FLT_MAX, FLHasContactPre = true, FRHasContactPre = false, BLHasContactPre = true, BRHasContactPre = false, ShouldMove = false },		// Block right, no limited slip -> vehicle can't move
			new() { BlockPosition = new RVec3(-1, 0.5f, 0), FourWheelDrive = true, FBLSRatio = 1.4f, LRLSRatio = FLT_MAX, FLHasContactPre = true, FRHasContactPre = false, BLHasContactPre = true, BRHasContactPre = false, ShouldMove = false },		// Block right, only FB limited slip -> vehicle can't move
			new() { BlockPosition = new RVec3(-1, 0.5f, 0), FourWheelDrive = true, FBLSRatio = 1.4f, LRLSRatio = 1.4f, FLHasContactPre = true, FRHasContactPre = false, BLHasContactPre = true, BRHasContactPre = false, ShouldMove = true },		// Block right, limited slip -> vehicle drives off
			new() { BlockPosition = new RVec3(0, 0.5f, 1.5f), FourWheelDrive = true, FBLSRatio = FLT_MAX, LRLSRatio = FLT_MAX, FLHasContactPre = false, FRHasContactPre = false, BLHasContactPre = true, BRHasContactPre = true, ShouldMove = false },		// Block front, no limited slip -> vehicle can't move
			new() { BlockPosition = new RVec3(0, 0.5f, 1.5f), FourWheelDrive = true, FBLSRatio = 1.4f, LRLSRatio = FLT_MAX, FLHasContactPre = false, FRHasContactPre = false, BLHasContactPre = true, BRHasContactPre = true, ShouldMove = true },		// Block front, only FB limited slip -> vehicle drives off
			new() { BlockPosition = new RVec3(0, 0.5f, 1.5f), FourWheelDrive = true, FBLSRatio = 1.4f, LRLSRatio = 1.4f, FLHasContactPre = false, FRHasContactPre = false, BLHasContactPre = true, BRHasContactPre = true, ShouldMove = true },		// Block front, limited slip -> vehicle drives off
			new() { BlockPosition = new RVec3(0, 0.5f, 1.5f), FourWheelDrive = false, FBLSRatio = 1.4f, LRLSRatio = 1.4f, FLHasContactPre = false, FRHasContactPre = false, BLHasContactPre = true, BRHasContactPre = true, ShouldMove = false },		// Block front, limited slip, 2WD -> vehicle can't move
			new() { BlockPosition = new RVec3(0, 0.5f, -1.5f), FourWheelDrive = true, FBLSRatio = FLT_MAX, LRLSRatio = FLT_MAX, FLHasContactPre = true, FRHasContactPre = true, BLHasContactPre = false, BRHasContactPre = false, ShouldMove = false },		// Block back, no limited slip -> vehicle can't move
			new() { BlockPosition = new RVec3(0, 0.5f, -1.5f), FourWheelDrive = true, FBLSRatio = 1.4f, LRLSRatio = FLT_MAX, FLHasContactPre = true, FRHasContactPre = true, BLHasContactPre = false, BRHasContactPre = false, ShouldMove = true },		// Block back, only FB limited slip -> vehicle drives off
			new() { BlockPosition = new RVec3(0, 0.5f, -1.5f), FourWheelDrive = true, FBLSRatio = 1.4f, LRLSRatio = 1.4f, FLHasContactPre = true, FRHasContactPre = true, BLHasContactPre = false, BRHasContactPre = false, ShouldMove = true },		// Block back, limited slip -> vehicle drives off
			new() { BlockPosition = new RVec3(0, 0.5f, -1.5f), FourWheelDrive = false, FBLSRatio = 1.4f, LRLSRatio = 1.4f, FLHasContactPre = true, FRHasContactPre = true, BLHasContactPre = false, BRHasContactPre = false, ShouldMove = true },		// Block back, limited slip, 2WD -> vehicle drives off
		};

		foreach (TestLSDifferential_Test t in tests)
		{
			PhysicsTestContext c = new();
			BodyID floorId = c.CreateFloor().GetID();

			// Box under left side of the vehicle, left wheels won't be touching the ground
			Body box = c.CreateBox(t.BlockPosition, Quat.Identity(), MotionType.Static, MotionQuality.Discrete, Layers.NON_MOVING, Vec3.Replicate(0.5f));
			box.SetFriction(1.0f);

			// Create vehicle
			VehicleSettings settings = new();
			settings.FourWheelDrive = t.FourWheelDrive;
			settings.FrontBackLimitedSlipRatio = t.FBLSRatio;
			settings.LeftRightLimitedSlipRatio = t.LRLSRatio;

			VehicleConstraint constraint = AddVehicle(ref c, ref settings);
			Body body = constraint.GetVehicleBody();
			WheeledVehicleController controller = (WheeledVehicleController)constraint.GetController();

			// Give the wheels extra grip
			controller.SetTireMaxImpulseCallback(
				(uint _, out float longitudinalImpulse, out float lateralImpulse, float suspensionImpulse, float longitudinalFriction, float lateralFriction, float _, float _, float _) =>
				{
					longitudinalImpulse = 10.0f * longitudinalFriction * suspensionImpulse;
					lateralImpulse = lateralFriction * suspensionImpulse;
				});

			// Simulate till vehicle rests on block
			bool vehicleOnFloor = false;
			for (float time = 0; time < 2.0f; time += c.GetDeltaTime())
			{
				c.SimulateSingleStep();

				// Check pre condition
				if ((constraint.GetWheel(FL_WHEEL).GetContactBodyID() == (t.FLHasContactPre ? floorId : new BodyID()))
					&& (constraint.GetWheel(FR_WHEEL).GetContactBodyID() == (t.FRHasContactPre ? floorId : new BodyID()))
					&& (constraint.GetWheel(BL_WHEEL).GetContactBodyID() == (t.BLHasContactPre ? floorId : new BodyID()))
					&& (constraint.GetWheel(BR_WHEEL).GetContactBodyID() == (t.BRHasContactPre ? floorId : new BodyID())))
				{
					vehicleOnFloor = true;
					break;
				}
			}
			CHECK(vehicleOnFloor);
			CHECK_APPROX_EQUAL(body.GetPosition().GetZ(), 0, (Real)0.03);

			// Start driving
			controller.SetDriverInput(1.0f, 0, 0, 0);
			c.GetBodyInterface().ActivateBody(body.GetID());
			c.Simulate(2.0f);

			// Check if vehicle had traction
			if (t.ShouldMove)
				CHECK(body.GetPosition().GetZ() > 0.5f);
			else
				CHECK_APPROX_EQUAL(body.GetPosition().GetZ(), 0, (Real)0.06);
		}
	}
}
