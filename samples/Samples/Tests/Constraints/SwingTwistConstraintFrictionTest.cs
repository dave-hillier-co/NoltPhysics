// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class SwingTwistConstraintFrictionTest : Test
{
	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// Create group filter
		GroupFilterTable group_filter = new GroupFilterTable();

		float half_cylinder_height = 1.5f;
		Shape capsule = new CapsuleShape(half_cylinder_height, 0.5f);

		RVec3 body1_position = new RVec3(0, 10, 0);
		Body body1 = mBodyInterface.CreateBody(new BodyCreationSettings(capsule, body1_position, Quat.Identity(), MotionType.Static, Layers.NON_MOVING));
		body1.SetCollisionGroup(new CollisionGroup(group_filter, 0, 0));
		mBodyInterface.AddBody(body1.ID, Activation.DontActivate);

		RVec3 body2_position = body1_position + new Vec3(0, -2.0f * half_cylinder_height, 0);
		Body body2 = mBodyInterface.CreateBody(new BodyCreationSettings(capsule, body2_position, Quat.Identity(), MotionType.Dynamic, Layers.MOVING));
		body2.SetCollisionGroup(new CollisionGroup(group_filter, 0, 0));
		body2.GetMotionProperties().SetLinearDamping(0.0f);
		body2.GetMotionProperties().SetAngularDamping(0.0f);
		body2.SetAllowSleeping(false);
		mBodyInterface.AddBody(body2.ID, Activation.Activate);

		SwingTwistConstraintSettings settings = new SwingTwistConstraintSettings();
		settings.Position1 = settings.Position2 = body1_position + new Vec3(0, -half_cylinder_height, 0);
		settings.TwistAxis1 = settings.TwistAxis2 = new Vec3(0, -1, 0);
		settings.PlaneAxis1 = settings.PlaneAxis2 = Vec3.AxisX();
		settings.NormalHalfConeAngle = DegreesToRadians(90);
		settings.PlaneHalfConeAngle = DegreesToRadians(90);
		settings.TwistMinAngle = -JPH_PI;
		settings.TwistMaxAngle = JPH_PI;

		float body2_inertia = (body2.GetMotionProperties().GetLocalSpaceInverseInertia().Inversed3x3() * Vec3.AxisY()).Length();
		float max_angular_acceleration = DegreesToRadians(90.0f); // rad/s^2
		settings.MaxFrictionTorque = body2_inertia * max_angular_acceleration;

		settings.TwistMotorSettings = settings.SwingMotorSettings = new MotorSettings(10.0f, 2.0f);

		mConstraint = (SwingTwistConstraint)settings.Create(body1, body2);
		mPhysicsSystem.AddConstraint(mConstraint);
	}

	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		mTime += inParams.mDeltaTime;

		bool pause = mTime % 5.0f > 2.5f;

		if (pause)
		{
			mConstraint.SetSwingMotorState(MotorState.Off);
			mConstraint.SetTwistMotorState(MotorState.Off);
		}
		else
		{
			mConstraint.SetSwingMotorState(MotorState.Velocity);
			mConstraint.SetTwistMotorState(MotorState.Velocity);
			mConstraint.TargetAngularVelocityCS = new Vec3(DegreesToRadians(180.0f), 0, 0);
		}
	}

	public override void SaveState(StateRecorder inStream)
	{
		inStream.Write(mTime);
	}

	public override void RestoreState(StateRecorder inStream)
	{
		inStream.Read(ref mTime);
	}

	private float mTime = 0.0f;
	private SwingTwistConstraint? mConstraint = null;
}
