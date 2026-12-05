// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

internal class SoftBodyForceTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Shows how to apply a global force to a soft body.";
	}

	private const uint Initialize_cGridSize = 30;

	// See: Test
	public override void Initialize()
	{
		CreateFloor();

		// Create hanging cloth
		Func<uint, uint, float> inv_mass = (uint inX, uint inZ) =>
		{
			return (inX == 0 && inZ == 0)
				|| (inX == Initialize_cGridSize - 1 && inZ == 0)? 0.0f : 1.0f;
		};
		SoftBodyCreationSettings cloth = new SoftBodyCreationSettings(SoftBodyCreator.CreateCloth(Initialize_cGridSize, Initialize_cGridSize, 0.75f, inv_mass, (uint inX, uint inZ) => Vec3.Zero(), SoftBodySharedSettings.BendType.None, new SoftBodySharedSettings.VertexAttributes(1.0e-5f, 1.0e-5f, 1.0e-5f)), new RVec3(0, 15.0f, 0), Quat.Rotation(Vec3.AxisX(), 0.5f * JPH_PI), Layers.MOVING);
		mBodyID = mBodyInterface.CreateAndAddSoftBody(cloth, Activation.Activate);
	}

	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		mTime += inParams.mDeltaTime;

		// Apply a fluctuating force
		float cMaxForce = 10000.0f;
		float cMaxAngle = DegreesToRadians(90.0f);
		Vec3 force = new Vec3(0, 0, 0.5f * cMaxForce * (1.0f + PerlinNoise3(0, 0, mTime / 2.0f, 256, 256, 256)));
		force = Mat44.RotationY(cMaxAngle * PerlinNoise3(mTime / 10.0f, 0, 0, 256, 256, 256)) * force;
		mBodyInterface.AddForce(mBodyID, force);

		// Draw the force
		RVec3 offset = new RVec3(0, 10, 0);
		DebugRenderer.Instance.DrawArrow(offset, offset + 10.0f * force.Normalized(), Color.Green, 0.1f);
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
	private BodyID mBodyID = new BodyID();
}
