// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

internal class SoftBodyShapesTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Shows interaction between various collision shapes and soft bodies.";
	}

	// See: Test
	public override void Initialize()
	{
		Quat cCubeOrientation = Quat.Rotation(Vec3.Replicate(Sqrt(1.0f / 3.0f)), DegreesToRadians(45.0f));

		// Floor
		CreateMeshTerrain();

		// Create cloth that's fixated at the corners
		SoftBodyCreationSettings cloth = new SoftBodyCreationSettings(SoftBodyCreator.CreateClothWithFixatedCorners(), new RVec3(0, 10.0f, 0), Quat.Rotation(Vec3.AxisY(), 0.25f * JPH_PI), Layers.MOVING);
		cloth.UpdatePosition = false; // Don't update the position of the cloth as it is fixed to the world
		cloth.MakeRotationIdentity = false; // Test explicitly checks if soft bodies with a rotation collide with shapes properly
		mBodyInterface.CreateAndAddSoftBody(cloth, Activation.Activate);

		// Create cube
		SoftBodyCreationSettings cube = new SoftBodyCreationSettings(SoftBodySharedSettings.CreateCube(5, 0.5f), new RVec3(20.0f, 10.0f, 0.0f), cCubeOrientation, Layers.MOVING);
		cube.Restitution = 0.0f;
		mBodyInterface.CreateAndAddSoftBody(cube, Activation.Activate);

		// Create pressurized sphere
		SoftBodyCreationSettings sphere = new SoftBodyCreationSettings(SoftBodyCreator.CreateSphere(), new RVec3(15.0f, 10.0f, 15.0f), Quat.Identity(), Layers.MOVING);
		sphere.Pressure = 2000.0f;
		mBodyInterface.CreateAndAddSoftBody(sphere, Activation.Activate);

		// Sphere below pressurized sphere
		Shape sphere_shape = new SphereShape(1.0f);
		BodyCreationSettings bcs = new BodyCreationSettings(sphere_shape, new RVec3(15.5f, 7.0f, 15.0f), Quat.Identity(), MotionType.Dynamic, Layers.MOVING);
		bcs.OverrideMassProperties = OverrideMassProperties.CalculateInertia;
		bcs.MassPropertiesOverride.Mass = 100.0f;
		mBodyInterface.CreateAndAddBody(bcs, Activation.Activate);

		// Various shapes above cloth
		ConvexHullShapeSettings tetrahedron = new ConvexHullShapeSettings(new Vec3[] { new Vec3(-2, -2, -2), new Vec3(0, -2, 2), new Vec3(2, -2, -2), new Vec3(0, 2, 0) });

		StaticCompoundShapeSettings compound_shape = new StaticCompoundShapeSettings();
		Quat rotate_x = Quat.Rotation(Vec3.AxisX(), 0.5f * JPH_PI);
		compound_shape.AddShape(Vec3.Zero(), rotate_x, new CapsuleShape(2, 0.5f));
		compound_shape.AddShape(new Vec3(0, 0, -2), Quat.Identity(), new SphereShape(1));
		compound_shape.AddShape(new Vec3(0, 0, 2), Quat.Identity(), new SphereShape(1));

		Shape[] shapes = {
			sphere_shape,
			new BoxShape(new Vec3(0.75f, 1.0f, 1.25f)),
			new RotatedTranslatedShape(Vec3.Zero(), rotate_x, new CapsuleShape(1, 0.5f)),
			new RotatedTranslatedShape(Vec3.Zero(), rotate_x, new TaperedCapsuleShapeSettings(1.0f, 1.0f, 0.5f).Create().Get()),
			new RotatedTranslatedShape(Vec3.Zero(), rotate_x, new CylinderShape(1, 0.5f)),
			new RotatedTranslatedShape(Vec3.Zero(), rotate_x, new TaperedCylinderShapeSettings(1, 0.5f, 1.0f).Create().Get()),
			tetrahedron.Create().Get(),
			compound_shape.Create().Get(),
		};
		int num_shapes = (int)shapes.Length;

		for (int i = 0; i < num_shapes; ++i)
		{
			bcs.SetShape(shapes[i % num_shapes]);
			bcs.Position = new RVec3(-(float)num_shapes + 2.0f * i, 15.0f, 0);
			mBodyInterface.CreateAndAddBody(bcs, Activation.Activate);
		}
	}
}
