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
		settings.mPosition = new RVec3(0, 10, 0);
		settings.mMotionType = EMotionType.Static;
		settings.mObjectLayer = Layers.MOVING; // Put in moving layer, this will result in some overhead when the body is static
		settings.mAllowDynamicOrKinematic = true;
		mBody = mBodyInterface.CreateBody(settings);
		mBodyInterface.AddBody(mBody.GetID(), EActivation.Activate);

		UpdateMotionType();
	}

	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		// Increment time
		mTime += inParams.mDeltaTime;

		UpdateMotionType();

		// Provide kinematic body a target
		if (mBody.IsKinematic())
			mBody.MoveKinematic(new RVec3(Sin(mTime), 10, 0), Quat.sRotation(Vec3.sAxisX(), Cos(mTime)), inParams.mDeltaTime);
	}

	public override void SaveState(StateRecorder inStream)
	{
		inStream.Write(mTime);
	}

	public override void RestoreState(StateRecorder inStream)
	{
		inStream.Read(mTime);

		UpdateMotionType();
	}

	private static readonly EMotionType[] UpdateMotionType_cycle = { EMotionType.Dynamic, EMotionType.Kinematic, EMotionType.Static, EMotionType.Kinematic, EMotionType.Dynamic, EMotionType.Static };
	private static readonly string[] UpdateMotionType_label = { "Dynamic", "Kinematic", "Static", "Kinematic", "Dynamic", "Static" };

	private void UpdateMotionType()
	{
		// Calculate desired motion type
		int idx = (int)((int)mTime % size(UpdateMotionType_cycle));
		EMotionType motion_type = UpdateMotionType_cycle[idx];

		// Update motion type and reactivate the body
		if (motion_type != mBody.GetMotionType())
		{
			mBodyInterface.SetMotionType(mBody.GetID(), motion_type, EActivation.Activate);
			SetBodyLabel(mBody.GetID(), UpdateMotionType_label[idx]);
		}
	}

	private Body? mBody = null;
	private float mTime = 0.0f;
}
