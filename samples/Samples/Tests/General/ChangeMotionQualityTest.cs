// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

internal class ChangeMotionQualityTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return	"Switches a body's motion quality from linear to discrete.\n" +
				"After the switch, the high speed body passes through the wall.";
	}

	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// Single shape that has 4 walls to surround fast moving sphere
		BodyCreationSettings enclosing_settings = new BodyCreationSettings();
		BoxShapeSettings box_shape = new BoxShapeSettings(new Vec3(5.0f, 1.0f, 0.1f));
		StaticCompoundShapeSettings enclosing_shape = new StaticCompoundShapeSettings();
		enclosing_shape.AddShape(new Vec3(0, 0, 5), Quat.Identity(), box_shape);
		enclosing_shape.AddShape(new Vec3(0, 0, -5), Quat.Identity(), box_shape);
		enclosing_shape.AddShape(new Vec3(5, 0, 0), Quat.Rotation(Vec3.AxisY(), 0.5f * JPH_PI), box_shape);
		enclosing_shape.AddShape(new Vec3(-5, 0, 0), Quat.Rotation(Vec3.AxisY(), 0.5f * JPH_PI), box_shape);
		enclosing_settings.SetShapeSettings(enclosing_shape);
		enclosing_settings.MotionType = MotionType.Kinematic;
		enclosing_settings.mObjectLayer = Layers.MOVING;
		enclosing_settings.Position = new RVec3(0, 1, 0);
		mBodyInterface.CreateAndAddBody(enclosing_settings, Activation.Activate);

		// Create high speed sphere inside
		BodyCreationSettings settings = new BodyCreationSettings();
		settings.SetShape(new SphereShape(1.0f));
		settings.Position = new RVec3(0, 0.5f, 0);
		settings.MotionType = MotionType.Dynamic;
		settings.LinearVelocity = new Vec3(-240, 0, -120);
		settings.Friction = 0.0f;
		settings.Restitution = 1.0f;
		settings.mObjectLayer = Layers.MOVING;
		mBody = mBodyInterface.CreateBody(settings);
		mBodyInterface.AddBody(mBody.ID, Activation.Activate);

		UpdateMotionQuality();
	}

	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		// Increment time
		mTime += inParams.mDeltaTime;

		UpdateMotionQuality();
	}

	public override void SaveState(StateRecorder inStream)
	{
		inStream.Write(mTime);
	}

	public override void RestoreState(StateRecorder inStream)
	{
		inStream.Read(ref mTime);

		UpdateMotionQuality();
	}

	private static MotionQuality[] UpdateMotionQuality_qualities = { MotionQuality.LinearCast, MotionQuality.Discrete };
	private static string[] UpdateMotionQuality_labels = { "LinearCast", "Discrete" };

	private void UpdateMotionQuality()
	{
		// Calculate desired motion quality
		int idx = (int)mTime & 1;
		mBodyInterface.SetMotionQuality(mBody.ID, UpdateMotionQuality_qualities[idx]);
		SetBodyLabel(mBody.ID, UpdateMotionQuality_labels[idx]);
	}

	private Body mBody = null;
	private float mTime = 0.0f;
}
