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
		enclosing_shape.AddShape(new Vec3(0, 0, 5), Quat.sIdentity(), box_shape);
		enclosing_shape.AddShape(new Vec3(0, 0, -5), Quat.sIdentity(), box_shape);
		enclosing_shape.AddShape(new Vec3(5, 0, 0), Quat.sRotation(Vec3.sAxisY(), 0.5f * JPH_PI), box_shape);
		enclosing_shape.AddShape(new Vec3(-5, 0, 0), Quat.sRotation(Vec3.sAxisY(), 0.5f * JPH_PI), box_shape);
		enclosing_settings.SetShapeSettings(enclosing_shape);
		enclosing_settings.mMotionType = EMotionType.Kinematic;
		enclosing_settings.mObjectLayer = Layers.MOVING;
		enclosing_settings.mPosition = new RVec3(0, 1, 0);
		mBodyInterface.CreateAndAddBody(enclosing_settings, EActivation.Activate);

		// Create high speed sphere inside
		BodyCreationSettings settings = new BodyCreationSettings();
		settings.SetShape(new SphereShape(1.0f));
		settings.mPosition = new RVec3(0, 0.5f, 0);
		settings.mMotionType = EMotionType.Dynamic;
		settings.mLinearVelocity = new Vec3(-240, 0, -120);
		settings.mFriction = 0.0f;
		settings.mRestitution = 1.0f;
		settings.mObjectLayer = Layers.MOVING;
		mBody = mBodyInterface.CreateBody(settings);
		mBodyInterface.AddBody(mBody.GetID(), EActivation.Activate);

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
		inStream.Read(mTime);

		UpdateMotionQuality();
	}

	private static EMotionQuality[] UpdateMotionQuality_qualities = { EMotionQuality.LinearCast, EMotionQuality.Discrete };
	private static string[] UpdateMotionQuality_labels = { "LinearCast", "Discrete" };

	private void UpdateMotionQuality()
	{
		// Calculate desired motion quality
		int idx = (int)mTime & 1;
		mBodyInterface.SetMotionQuality(mBody.GetID(), UpdateMotionQuality_qualities[idx]);
		SetBodyLabel(mBody.GetID(), UpdateMotionQuality_labels[idx]);
	}

	private Body mBody = null;
	private float mTime = 0.0f;
}
