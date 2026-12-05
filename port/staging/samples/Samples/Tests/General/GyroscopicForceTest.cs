// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class GyroscopicForceTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		// See: https://en.wikipedia.org/wiki/Tennis_racket_theorem
		return "Shows how to enable gyroscopic forces to create the Dzhanibekov effect.";
	}

	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		StaticCompoundShapeSettings compound = new StaticCompoundShapeSettings();
		compound.AddShape(Vec3.sZero(), Quat.sIdentity(), new BoxShape(new Vec3(0.5f, 5.0f, 0.5f)));
		compound.AddShape(new Vec3(1.5f, 0, 0), Quat.sIdentity(), new BoxShape(new Vec3(1.0f, 0.5f, 0.5f)));
		compound.SetEmbedded();

		// One body without gyroscopic force
		BodyCreationSettings bcs = new BodyCreationSettings(compound, new RVec3(0, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
		bcs.mLinearDamping = 0.0f;
		bcs.mAngularDamping = 0.0f;
		bcs.mAngularVelocity = new Vec3(10, 1, 0);
		bcs.mGravityFactor = 0.0f;
		BodyID id = mBodyInterface.CreateAndAddBody(bcs, EActivation.Activate);
		SetBodyLabel(id, "Gyroscopic force off");

		// One body with gyroscopic force
		bcs.mPosition += new RVec3(10, 0, 0);
		bcs.mApplyGyroscopicForce = true;
		id = mBodyInterface.CreateAndAddBody(bcs, EActivation.Activate);
		SetBodyLabel(id, "Gyroscopic force on");
	}
}
