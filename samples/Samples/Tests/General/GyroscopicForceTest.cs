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
		compound.AddShape(Vec3.Zero(), Quat.Identity(), new BoxShape(new Vec3(0.5f, 5.0f, 0.5f)));
		compound.AddShape(new Vec3(1.5f, 0, 0), Quat.Identity(), new BoxShape(new Vec3(1.0f, 0.5f, 0.5f)));
		// compound.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)

		// One body without gyroscopic force
		BodyCreationSettings bcs = new BodyCreationSettings(compound, new RVec3(0, 10, 0), Quat.Identity(), MotionType.Dynamic, Layers.MOVING);
		bcs.LinearDamping = 0.0f;
		bcs.AngularDamping = 0.0f;
		bcs.AngularVelocity = new Vec3(10, 1, 0);
		bcs.GravityFactor = 0.0f;
		BodyID id = mBodyInterface.CreateAndAddBody(bcs, Activation.Activate);
		SetBodyLabel(id, "Gyroscopic force off");

		// One body with gyroscopic force
		bcs.Position += new RVec3(10, 0, 0);
		bcs.ApplyGyroscopicForce = true;
		id = mBodyInterface.CreateAndAddBody(bcs, Activation.Activate);
		SetBodyLabel(id, "Gyroscopic force on");
	}
}
