// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

internal class CenterOfMassTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Spawns various shapes with the center of mass not in the center of the object.";
	}

	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// Compound shape with center of mass offset
		StaticCompoundShapeSettings compound_shape1 = new StaticCompoundShapeSettings();
		compound_shape1.AddShape(new Vec3(10, 0, 0), Quat.sIdentity(), new SphereShape(2));
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(compound_shape1, new RVec3(0, 10.0f, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

		// Create box with center of mass offset
		List<Vec3> box = new List<Vec3>();
		box.Add(new Vec3(10, 10, 10));
		box.Add(new Vec3(5, 10, 10));
		box.Add(new Vec3(10, 5, 10));
		box.Add(new Vec3(5, 5, 10));
		box.Add(new Vec3(10, 10, 5));
		box.Add(new Vec3(5, 10, 5));
		box.Add(new Vec3(10, 5, 5));
		box.Add(new Vec3(5, 5, 5));
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ConvexHullShapeSettings(box), new RVec3(0, 10.0f, 20.0f), Quat.sRotation(Vec3.sAxisX(), 0.25f * JPH_PI), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

		// Compound
		StaticCompoundShapeSettings compound_shape2 = new StaticCompoundShapeSettings();
		Quat rotation = Quat.sRotation(Vec3.sAxisX(), 0.25f * JPH_PI);
		compound_shape2.AddShape(new Vec3(10, 0, 0), rotation, new CapsuleShape(5, 1));
		compound_shape2.AddShape(rotation * new Vec3(10, -5, 0), Quat.sIdentity(), new SphereShape(4));
		compound_shape2.AddShape(rotation * new Vec3(10, 5, 0), Quat.sIdentity(), new SphereShape(2));
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(compound_shape2, new RVec3(0, 10.0f, 40.0f), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);
	}
}
