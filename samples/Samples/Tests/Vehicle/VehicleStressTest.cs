// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class VehicleStressTest : Test, IDisposable
{
	// Description of the test
	public override string GetDescription()
	{
		return "This test simulates a large number of vehicles to test performance.";
	}

	// Destructor
	public override void Dispose()
	{
		foreach (VehicleConstraint c in mVehicles)
			mPhysicsSystem.RemoveStepListener(c.GetStepListener());
	}

	// See: Test
	public override void Initialize()
	{
		CreateMeshTerrain();

		// Create walls so the vehicles don't fall off
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(50.0f, 5.0f, 0.5f)), new RVec3(0, 0, -50), Quat.Identity(), MotionType.Static, Layers.NON_MOVING), Activation.DontActivate);
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(50.0f, 5.0f, 0.5f)), new RVec3(0, 0, 50), Quat.Identity(), MotionType.Static, Layers.NON_MOVING), Activation.DontActivate);
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(0.5f, 5.0f, 50.0f)), new RVec3(-50, 0, 0), Quat.Identity(), MotionType.Static, Layers.NON_MOVING), Activation.DontActivate);
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(0.5f, 5.0f, 50.0f)), new RVec3(50, 0, 0), Quat.Identity(), MotionType.Static, Layers.NON_MOVING), Activation.DontActivate);

		const float wheel_radius = 0.3f;
		const float wheel_width = 0.1f;
		const float half_vehicle_length = 2.0f;
		const float half_vehicle_width = 0.9f;
		const float half_vehicle_height = 0.2f;
		float max_steering_angle = DegreesToRadians(30.0f);

		// Create vehicle body
		Shape car_shape = new BoxShape(new Vec3(half_vehicle_width, half_vehicle_height, half_vehicle_length));
		BodyCreationSettings car_body_settings = new BodyCreationSettings(car_shape, RVec3.Zero(), Quat.Identity(), MotionType.Dynamic, Layers.MOVING);
		car_body_settings.OverrideMassProperties = OverrideMassProperties.CalculateInertia;
		car_body_settings.MassPropertiesOverride.Mass = 1500.0f;

		// Create vehicle constraint
		VehicleConstraintSettings vehicle = new VehicleConstraintSettings();

		// Wheels, left front
		WheelSettingsWV w1 = new WheelSettingsWV();
		w1.Position = new Vec3(half_vehicle_width, -0.9f * half_vehicle_height, half_vehicle_length - 2.0f * wheel_radius);
		w1.MaxSteerAngle = max_steering_angle;
		w1.MaxHandBrakeTorque = 0.0f; // Front wheel doesn't have hand brake

		// Right front
		WheelSettingsWV w2 = new WheelSettingsWV();
		w2.Position = new Vec3(-half_vehicle_width, -0.9f * half_vehicle_height, half_vehicle_length - 2.0f * wheel_radius);
		w2.MaxSteerAngle = max_steering_angle;
		w2.MaxHandBrakeTorque = 0.0f; // Front wheel doesn't have hand brake

		// Left rear
		WheelSettingsWV w3 = new WheelSettingsWV();
		w3.Position = new Vec3(half_vehicle_width, -0.9f * half_vehicle_height, -half_vehicle_length + 2.0f * wheel_radius);
		w3.MaxSteerAngle = 0.0f;

		// Right rear
		WheelSettingsWV w4 = new WheelSettingsWV();
		w4.Position = new Vec3(-half_vehicle_width, -0.9f * half_vehicle_height, -half_vehicle_length + 2.0f * wheel_radius);
		w4.MaxSteerAngle = 0.0f;

		vehicle.Wheels = [w1, w2, w3, w4];

		foreach (WheelSettings w in vehicle.Wheels)
		{
			w.Radius = wheel_radius;
			w.Width = wheel_width;
		}

		// Controller
		WheeledVehicleControllerSettings controller = new WheeledVehicleControllerSettings();
		vehicle.Controller = controller;
		vehicle.MaxPitchRollAngle = DegreesToRadians(60.0f);

		// Differential
		controller.Differentials.Resize(1);
		CollectionsMarshal.AsSpan(controller.Differentials)[0].LeftWheel = 0;
		CollectionsMarshal.AsSpan(controller.Differentials)[0].RightWheel = 1;

		for (int x = 0; x < 15; ++x)
			for (int y = 0; y < 15; ++y)
			{
				// Create body
				car_body_settings.Position = new RVec3(-28.0f + x * 4.0f, 2.0f, -35.0f + y * 5.0f);
				Body car_body = mBodyInterface.CreateBody(car_body_settings);
				mBodyInterface.AddBody(car_body.ID, Activation.Activate);

				// Create constraint
				VehicleConstraint c = new VehicleConstraint(car_body, vehicle);
				c.NumStepsBetweenCollisionTestActive = 2; // Only test collision every other step to speed up simulation
				c.NumStepsBetweenCollisionTestInactive = 0; // Disable collision testing when inactive

				// Set the collision tester
				VehicleCollisionTester tester = new VehicleCollisionTesterRay(Layers.MOVING);
				c.SetVehicleCollisionTester(tester);

				// Add the vehicle
				mPhysicsSystem.AddConstraint(c);
				mPhysicsSystem.AddStepListener(c.GetStepListener());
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
				mBodyInterface.ActivateBody(c.VehicleBody.ID);

			// Pass the input on to the constraint
			WheeledVehicleController controller = (WheeledVehicleController)c.Controller;
			controller.SetDriverInput(mForward, mRight, 0.0f, mHandBrake);

			// Draw our wheels (this needs to be done in the pre update since we draw the bodies too in the state before the step)
			for (uint w = 0; w < 4; ++w)
			{
				WheelSettings settings = c.GetWheels()[(int)w].Settings;
				RMat44 wheel_transform = c.GetWheelWorldTransform(w, Vec3.AxisY(), Vec3.AxisX()); // The cylinder we draw is aligned with Y so we specify that as rotational axis
				mDebugRenderer.DrawCylinder(wheel_transform, 0.5f * settings.Width, settings.Radius, Color.Green);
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
