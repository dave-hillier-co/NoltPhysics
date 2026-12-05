// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// PORT-TODO(other): the header declares the base as Test, but the source file's JPH_ADD_BASE_CLASS names VehicleTest and the methods call CreateMeshTerrain, which is a VehicleTest member; the base must be confirmed
public class VehicleStressTest : Test, IDisposable
{
	// Description of the test
	public override string GetDescription()
	{
		return "This test simulates a large number of vehicles to test performance.";
	}

	// Destructor
	// PORT-TODO(destructor): the destructor removes the step listeners; it becomes Dispose() on IDisposable and the test owner must call it
	public void Dispose()
	{
		foreach (VehicleConstraint c in mVehicles)
			mPhysicsSystem.RemoveStepListener(c);
	}

	// See: Test
	public override void Initialize()
	{
		CreateMeshTerrain();

		// Create walls so the vehicles don't fall off
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(50.0f, 5.0f, 0.5f)), new RVec3(0, 0, -50), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(50.0f, 5.0f, 0.5f)), new RVec3(0, 0, 50), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(0.5f, 5.0f, 50.0f)), new RVec3(-50, 0, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(0.5f, 5.0f, 50.0f)), new RVec3(50, 0, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		const float wheel_radius = 0.3f;
		const float wheel_width = 0.1f;
		const float half_vehicle_length = 2.0f;
		const float half_vehicle_width = 0.9f;
		const float half_vehicle_height = 0.2f;
		float max_steering_angle = DegreesToRadians(30.0f);

		// Create vehicle body
		Shape car_shape = new BoxShape(new Vec3(half_vehicle_width, half_vehicle_height, half_vehicle_length));
		BodyCreationSettings car_body_settings = new BodyCreationSettings(car_shape, RVec3.sZero(), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
		car_body_settings.mOverrideMassProperties = EOverrideMassProperties.CalculateInertia;
		car_body_settings.mMassPropertiesOverride.mMass = 1500.0f;

		// Create vehicle constraint
		VehicleConstraintSettings vehicle = new VehicleConstraintSettings();

		// Wheels, left front
		WheelSettingsWV w1 = new WheelSettingsWV();
		w1.mPosition = new Vec3(half_vehicle_width, -0.9f * half_vehicle_height, half_vehicle_length - 2.0f * wheel_radius);
		w1.mMaxSteerAngle = max_steering_angle;
		w1.mMaxHandBrakeTorque = 0.0f; // Front wheel doesn't have hand brake

		// Right front
		WheelSettingsWV w2 = new WheelSettingsWV();
		w2.mPosition = new Vec3(-half_vehicle_width, -0.9f * half_vehicle_height, half_vehicle_length - 2.0f * wheel_radius);
		w2.mMaxSteerAngle = max_steering_angle;
		w2.mMaxHandBrakeTorque = 0.0f; // Front wheel doesn't have hand brake

		// Left rear
		WheelSettingsWV w3 = new WheelSettingsWV();
		w3.mPosition = new Vec3(half_vehicle_width, -0.9f * half_vehicle_height, -half_vehicle_length + 2.0f * wheel_radius);
		w3.mMaxSteerAngle = 0.0f;

		// Right rear
		WheelSettingsWV w4 = new WheelSettingsWV();
		w4.mPosition = new Vec3(-half_vehicle_width, -0.9f * half_vehicle_height, -half_vehicle_length + 2.0f * wheel_radius);
		w4.mMaxSteerAngle = 0.0f;

		vehicle.mWheels = [w1, w2, w3, w4];

		foreach (WheelSettings w in vehicle.mWheels)
		{
			w.mRadius = wheel_radius;
			w.mWidth = wheel_width;
		}

		// Controller
		WheeledVehicleControllerSettings controller = new WheeledVehicleControllerSettings();
		vehicle.mController = controller;
		vehicle.mMaxPitchRollAngle = DegreesToRadians(60.0f);

		// Differential
		controller.mDifferentials.Resize(1);
		CollectionsMarshal.AsSpan(controller.mDifferentials)[0].mLeftWheel = 0;
		CollectionsMarshal.AsSpan(controller.mDifferentials)[0].mRightWheel = 1;

		for (int x = 0; x < 15; ++x)
			for (int y = 0; y < 15; ++y)
			{
				// Create body
				car_body_settings.mPosition = new RVec3(-28.0f + x * 4.0f, 2.0f, -35.0f + y * 5.0f);
				Body car_body = mBodyInterface.CreateBody(car_body_settings);
				mBodyInterface.AddBody(car_body.GetID(), EActivation.Activate);

				// Create constraint
				VehicleConstraint c = new VehicleConstraint(car_body, vehicle);
				c.SetNumStepsBetweenCollisionTestActive(2); // Only test collision every other step to speed up simulation
				c.SetNumStepsBetweenCollisionTestInactive(0); // Disable collision testing when inactive

				// Set the collision tester
				VehicleCollisionTester tester = new VehicleCollisionTesterRay(Layers.MOVING);
				c.SetVehicleCollisionTester(tester);

				// Add the vehicle
				mPhysicsSystem.AddConstraint(c);
				mPhysicsSystem.AddStepListener(c);
				mVehicles.Add(c);
			}
	}

	public override void ProcessInput(in ProcessInputParams inParams)
	{
		// Determine acceleration and brake
		mForward = 0.0f;
		if (inParams.mKeyboard.IsKeyPressed(EKey.Up))
			mForward = 1.0f;
		else if (inParams.mKeyboard.IsKeyPressed(EKey.Down))
			mForward = -1.0f;

		// Steering
		mRight = 0.0f;
		if (inParams.mKeyboard.IsKeyPressed(EKey.Left))
			mRight = -1.0f;
		else if (inParams.mKeyboard.IsKeyPressed(EKey.Right))
			mRight = 1.0f;

		// Hand brake will cancel gas pedal
		mHandBrake = 0.0f;
		if (inParams.mKeyboard.IsKeyPressed(EKey.Z))
		{
			mForward = 0.0f;
			mHandBrake = 1.0f;
		}
	}

	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		foreach (VehicleConstraint c in mVehicles)
		{
			// On user input, assure that the car is active
			if (mRight != 0.0f || mForward != 0.0f)
				mBodyInterface.ActivateBody(c.GetVehicleBody().GetID());

			// Pass the input on to the constraint
			WheeledVehicleController controller = (WheeledVehicleController)c.GetController();
			controller.SetDriverInput(mForward, mRight, 0.0f, mHandBrake);

			// Draw our wheels (this needs to be done in the pre update since we draw the bodies too in the state before the step)
			for (uint w = 0; w < 4; ++w)
			{
				WheelSettings settings = c.GetWheels()[(int)w].GetSettings();
				RMat44 wheel_transform = c.GetWheelWorldTransform(w, Vec3.sAxisY(), Vec3.sAxisX()); // The cylinder we draw is aligned with Y so we specify that as rotational axis
				mDebugRenderer.DrawCylinder(wheel_transform, 0.5f * settings.mWidth, settings.mRadius, Color.sGreen);
			}
		}
	}

	public override void SaveInputState(StateRecorder inStream)
	{
		inStream.Write(mForward);
		inStream.Write(mRight);
		inStream.Write(mHandBrake);
	}

	public override void RestoreInputState(StateRecorder inStream)
	{
		inStream.Read(ref mForward);
		inStream.Read(ref mRight);
		inStream.Read(ref mHandBrake);
	}

	/// <summary>
	/// The vehicle constraints
	/// </summary>
	private List<VehicleConstraint> mVehicles = new();

	// Player input
	private float mForward = 0.0f;
	private float mRight = 0.0f;
	private float mHandBrake = 0.0f;
}
