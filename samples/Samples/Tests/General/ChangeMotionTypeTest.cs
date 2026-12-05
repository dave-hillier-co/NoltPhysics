// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class ChangeMotionTypeTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Switches a body's motion type between static, kinematic and dynamic.";
	}

	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// Create body as static, but allow to become dynamic
		BodyCreationSettings settings = new BodyCreationSettings();
		settings.SetShape(new BoxShape(new Vec3(0.5f, 1.0f, 2.0f)));
		settings.Position = new RVec3(0, 10, 0);
		settings.MotionType = MotionType.Static;
		settings.mObjectLayer = Layers.MOVING; // Put in moving layer, this will result in some overhead when the body is static
		settings.AllowDynamicOrKinematic = true;
		mBody = mBodyInterface.CreateBody(settings);
		mBodyInterface.AddBody(mBody.ID, Activation.Activate);

		UpdateMotionType();
	}

	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		// Increment time
		mTime += inParams.mDeltaTime;

		UpdateMotionType();

		// Provide kinematic body a target
		if (mBody.IsKinematic)
			mBody.MoveKinematic(new RVec3(Sin(mTime), 10, 0), Quat.Rotation(Vec3.AxisX(), Cos(mTime)), inParams.mDeltaTime);
	}

	public override void SaveState(StateRecorder inStream)
	{
		inStream.Write(mTime);
	}

	public override void RestoreState(StateRecorder inStream)
	{
		inStream.Read(ref mTime);

		UpdateMotionType();
	}

	private static readonly MotionType[] UpdateMotionType_cycle = { MotionType.Dynamic, MotionType.Kinematic, MotionType.Static, MotionType.Kinematic, MotionType.Dynamic, MotionType.Static };
	private static readonly string[] UpdateMotionType_label = { "Dynamic", "Kinematic", "Static", "Kinematic", "Dynamic", "Static" };

	private void UpdateMotionType()
	{
		// Calculate desired motion type
		int idx = (int)((int)mTime % UpdateMotionType_cycle.Length);
		MotionType motion_type = UpdateMotionType_cycle[idx];

		// Update motion type and reactivate the body
		if (motion_type != mBody.GetMotionType())
		{
			mBodyInterface.SetMotionType(mBody.ID, motion_type, Activation.Activate);
			SetBodyLabel(mBody.ID, UpdateMotionType_label[idx]);
		}
	}

	private Body? mBody = null;
	private float mTime = 0.0f;
}
