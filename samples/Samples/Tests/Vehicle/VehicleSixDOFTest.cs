// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class VehicleSixDOFTest : VehicleTest
{
	// Description of the test
	public override string GetDescription()
	{
		return	"Shows how a car could be made with a SixDOFConstraint.\n" +
				"Use the arrow keys to drive.";
	}

	// See: Test
	public override void Initialize()
	{
		base.Initialize();

		const float half_vehicle_length = 2.0f;
		const float half_vehicle_width = 0.9f;
		const float half_vehicle_height = 0.2f;

		const float half_wheel_height = 0.3f;
		const float half_wheel_width = 0.05f;
		const float half_wheel_travel = 0.5f;

		Span<Vec3> wheel_position = stackalloc Vec3[]
		{
			new Vec3(-half_vehicle_width, -half_vehicle_height, half_vehicle_length - 2.0f * half_wheel_height),
			new Vec3(half_vehicle_width, -half_vehicle_height, half_vehicle_length - 2.0f * half_wheel_height),
			new Vec3(-half_vehicle_width, -half_vehicle_height, -half_vehicle_length + 2.0f * half_wheel_height),
			new Vec3(half_vehicle_width, -half_vehicle_height, -half_vehicle_length + 2.0f * half_wheel_height),
		};

		RVec3 position = new RVec3(0, 2, 0);

		Shape body_shape = new BoxShape(new Vec3(half_vehicle_width, half_vehicle_height, half_vehicle_length));

		CylinderShape wheel_shape = new CylinderShape(half_wheel_width, half_wheel_height);
		wheel_shape.SetDensity(1.0e4f);

		// Create group filter
		GroupFilterTable group_filter = new GroupFilterTable();

		// Create vehicle body
		mCarBody = mBodyInterface.CreateBody(new BodyCreationSettings(body_shape, position, Quat.Identity(), MotionType.Dynamic, Layers.MOVING));
		mCarBody.SetCollisionGroup(new CollisionGroup(group_filter, 0, 0));
		mBodyInterface.AddBody(mCarBody.ID, Activation.Activate);

		// Create wheels
		for (int i = 0; i < (int)EWheel.Num; ++i)
		{
			bool is_front = sIsFrontWheel((EWheel)i);
			bool is_left = sIsLeftWheel((EWheel)i);

			RVec3 wheel_pos1 = position + wheel_position[i];
			RVec3 wheel_pos2 = wheel_pos1 - new Vec3(0, half_wheel_travel, 0);

			// Create body
			Body wheel = mBodyInterface.CreateBody(new BodyCreationSettings(wheel_shape, wheel_pos2, Quat.Rotation(Vec3.AxisZ(), 0.5f * JPH_PI), MotionType.Dynamic, Layers.MOVING));
			wheel.SetFriction(1.0f);
			wheel.SetCollisionGroup(new CollisionGroup(group_filter, 0, 0));
			mBodyInterface.AddBody(wheel.ID, Activation.Activate);

			// Create constraint
			SixDOFConstraintSettings settings = new SixDOFConstraintSettings();
			settings.Position1 = wheel_pos1;
			settings.Position2 = wheel_pos2;
			settings.AxisX1 = settings.AxisX2 = is_left ? -Vec3.AxisX() : Vec3.AxisX();
			settings.AxisY1 = settings.AxisY2 = Vec3.AxisY();

			// The suspension works in the Y translation axis only
			settings.MakeFixedAxis(SixDOFConstraintSettings.Axis.TranslationX);
			settings.SetLimitedAxis(SixDOFConstraintSettings.Axis.TranslationY, -half_wheel_travel, half_wheel_travel);
			settings.MakeFixedAxis(SixDOFConstraintSettings.Axis.TranslationZ);
			settings.mMotorSettings[(int)SixDOFConstraintSettings.Axis.TranslationY] = new MotorSettings(2.0f, 1.0f, 1.0e5f, 0.0f);

			// Front wheel can rotate around the Y axis
			if (is_front)
				settings.SetLimitedAxis(SixDOFConstraintSettings.Axis.RotationY, -cMaxSteeringAngle, cMaxSteeringAngle);
			else
				settings.MakeFixedAxis(SixDOFConstraintSettings.Axis.RotationY);

			// The Z axis is static
			settings.MakeFixedAxis(SixDOFConstraintSettings.Axis.RotationZ);

			// The main engine drives the X axis
			settings.MakeFreeAxis(SixDOFConstraintSettings.Axis.RotationX);
			settings.mMotorSettings[(int)SixDOFConstraintSettings.Axis.RotationX] = new MotorSettings(2.0f, 1.0f, 0.0f, 0.5e4f);

			// The front wheel needs to be able to steer around the Y axis
			// However the motors work in the constraint space of the wheel, and since this rotates around the
			// X axis we need to drive both the Y and Z to steer
			if (is_front)
				settings.mMotorSettings[(int)SixDOFConstraintSettings.Axis.RotationY] = settings.mMotorSettings[(int)SixDOFConstraintSettings.Axis.RotationZ] = new MotorSettings(10.0f, 1.0f, 0.0f, 1.0e6f);

			SixDOFConstraint wheel_constraint = (SixDOFConstraint)settings.Create(mCarBody, wheel);
			mPhysicsSystem.AddConstraint(wheel_constraint);
			mWheels[i] = wheel_constraint;

			// Drive the suspension
			wheel_constraint.TargetPositionCS = new Vec3(0, -half_wheel_travel, 0);
			wheel_constraint.SetMotorState(SixDOFConstraintSettings.Axis.TranslationY, MotorState.Position);

			// The front wheels steer around the Y axis, but in constraint space of the wheel this means we need to drive
			// both Y and Z (see comment above)
			if (is_front)
			{
				wheel_constraint.SetTargetOrientationCS(Quat.Identity());
				wheel_constraint.SetMotorState(SixDOFConstraintSettings.Axis.RotationY, MotorState.Position);
				wheel_constraint.SetMotorState(SixDOFConstraintSettings.Axis.RotationZ, MotorState.Position);
			}
		}

		UpdateCameraPivot();
	}

	public override void ProcessInput(in ProcessInputParams inParams)
	{
		const float max_rotation_speed = 10.0f * JPH_PI;

		// Determine steering and speed
		mSteeringAngle = 0.0f;
		mSpeed = 0.0f;
		if (inParams.mKeyboard.IsKeyPressed(EKey.Left))	mSteeringAngle = cMaxSteeringAngle;
		if (inParams.mKeyboard.IsKeyPressed(EKey.Right))	mSteeringAngle = -cMaxSteeringAngle;
		if (inParams.mKeyboard.IsKeyPressed(EKey.Up))		mSpeed = max_rotation_speed;
		if (inParams.mKeyboard.IsKeyPressed(EKey.Down))	mSpeed = -max_rotation_speed;
	}

	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		base.PrePhysicsUpdate(inParams);

		UpdateCameraPivot();

		// On user input, assure that the car is active
		if (mSteeringAngle != 0.0f || mSpeed != 0.0f)
			mBodyInterface.ActivateBody(mCarBody.ID);

		// Brake if current velocity is in the opposite direction of the desired velocity
		float car_speed = mCarBody.GetLinearVelocity().Dot(mCarBody.GetRotation().RotateAxisZ());
		bool brake = mSpeed != 0.0f && car_speed != 0.0f && Sign(mSpeed) != Sign(car_speed);

		// Front wheels
		Span<EWheel> front_wheels = stackalloc EWheel[] { EWheel.LeftFront, EWheel.RightFront };
		foreach (EWheel w in front_wheels)
		{
			SixDOFConstraint wheel_constraint = mWheels[(int)w];
			if (wheel_constraint == null)
				continue;

			// Steer front wheels
			Quat steering_rotation = Quat.Rotation(Vec3.AxisY(), mSteeringAngle);
			wheel_constraint.SetTargetOrientationCS(steering_rotation);

			if (brake)
			{
				// Brake on front wheels
				wheel_constraint.TargetAngularVelocityCS = Vec3.Zero();
				wheel_constraint.SetMotorState(SixDOFConstraintSettings.Axis.RotationX, MotorState.Velocity);
			}
			else if (mSpeed != 0.0f)
			{
				// Front wheel drive, since the motors are applied in the constraint space of the wheel
				// it is always applied on the X axis
				wheel_constraint.TargetAngularVelocityCS = new Vec3(sIsLeftWheel(w) ? -mSpeed : mSpeed, 0, 0);
				wheel_constraint.SetMotorState(SixDOFConstraintSettings.Axis.RotationX, MotorState.Velocity);
			}
			else
			{
				// Free spin
				wheel_constraint.SetMotorState(SixDOFConstraintSettings.Axis.RotationX, MotorState.Off);
			}
		}

		// Rear wheels
		Span<EWheel> rear_wheels = stackalloc EWheel[] { EWheel.LeftRear, EWheel.RightRear };
		foreach (EWheel w in rear_wheels)
		{
			SixDOFConstraint wheel_constraint = mWheels[(int)w];
			if (wheel_constraint == null)
				continue;

			if (brake)
			{
				// Brake on rear wheels
				wheel_constraint.TargetAngularVelocityCS = Vec3.Zero();
				wheel_constraint.SetMotorState(SixDOFConstraintSettings.Axis.RotationX, MotorState.Velocity);
			}
			else
			{
				// Free spin
				wheel_constraint.SetMotorState(SixDOFConstraintSettings.Axis.RotationX, MotorState.Off);
			}
		}
	}

	public override void GetInitialCamera(ref CameraState ioState)
	{
		// Position camera behind car
		RVec3 cam_tgt = new RVec3(0, 0, 5);
		ioState.mPos = new RVec3(0, (Real)2.5, -5);
		ioState.mForward = ((Vec3)(cam_tgt - ioState.mPos)).Normalized();
	}

	public override RMat44 GetCameraPivot(float inCameraHeading, float inCameraPitch)
	{
		return mCameraPivot;
	}

	private static readonly float cMaxSteeringAngle = DegreesToRadians(30);

	// using EAxis = SixDOFConstraintSettings::EAxis;

	private void UpdateCameraPivot()
	{
		// Pivot is center of car and rotates with car around Y axis only
		Vec3 fwd = mCarBody.GetRotation().RotateAxisZ();
		fwd.SetY(0.0f);
		float len = fwd.Length();
		if (len != 0.0f)
			fwd /= len;
		else
			fwd = Vec3.AxisZ();
		Vec3 up = Vec3.AxisY();
		Vec3 right = up.Cross(fwd);
		mCameraPivot = new RMat44(new Vec4(right, 0), new Vec4(up, 0), new Vec4(fwd, 0), mCarBody.GetPosition());
	}

	public override void SaveInputState(StateRecorder inStream)
	{
		inStream.Write(mSteeringAngle);
		inStream.Write(mSpeed);
	}

	public override void RestoreInputState(StateRecorder inStream)
	{
		inStream.Read(ref mSteeringAngle);
		inStream.Read(ref mSpeed);
	}

	private enum EWheel : int
	{
		LeftFront,
		RightFront,
		LeftRear,
		RightRear,
		Num,
	}

	private static bool sIsFrontWheel(EWheel inWheel) { return inWheel == EWheel.LeftFront || inWheel == EWheel.RightFront; }
	private static bool sIsLeftWheel(EWheel inWheel) { return inWheel == EWheel.LeftFront || inWheel == EWheel.LeftRear; }

	private Body mCarBody;

	[InlineArray((int)EWheel.Num)]
	private struct WheelConstraintArray
	{
		private SixDOFConstraint mElement;
	}

	private WheelConstraintArray mWheels;

	/// <summary>
	/// The camera pivot, recorded before the physics update to align with the drawn world
	/// </summary>
	private RMat44 mCameraPivot = RMat44.Identity();

	// Player input
	private float mSteeringAngle = 0.0f;
	private float mSpeed = 0.0f;
}
