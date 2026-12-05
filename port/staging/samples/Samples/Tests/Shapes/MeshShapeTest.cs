// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class MeshShapeTest : Test
{
	// See: Test
	public override void Initialize()
	{
		// Create regular grid of triangles
		uint32 max_material_index = 0;
		TriangleList triangles = new TriangleList();
		for (int x = -10; x < 10; ++x)
			for (int z = -10; z < 10; ++z)
			{
				float x1 = 10.0f * x;
				float z1 = 10.0f * z;
				float x2 = x1 + 10.0f;
				float z2 = z1 + 10.0f;

				Float3 v1 = new Float3(x1, 0, z1);
				Float3 v2 = new Float3(x2, 0, z1);
				Float3 v3 = new Float3(x1, 0, z2);
				Float3 v4 = new Float3(x2, 0, z2);

				uint32 material_index = (uint32)((new Vec3(v1) + new Vec3(v2) + new Vec3(v3) + new Vec3(v4)).Length() / 40.0f);
				max_material_index = (max_material_index < material_index ? material_index : max_material_index);
				triangles.push_back(new Triangle(v1, v3, v4, material_index));
				triangles.push_back(new Triangle(v1, v4, v2, material_index));
			}

		// Create materials
		PhysicsMaterialList materials = new PhysicsMaterialList();
		for (uint i = 0; i <= max_material_index; ++i)
			materials.push_back(new PhysicsMaterialSimple("Material " + ConvertToString(i), Color.sGetDistinctColor(i)));

		// Floor
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new MeshShapeSettings(triangles, materials), RVec3.sZero(), Quat.sRotation(Vec3.sAxisX(), 0.25f * JPH_PI), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// 1 body with zero friction to test active edge detection
		BoxShape box_shape = new BoxShape(new Vec3(2.0f, 2.0f, 2.0f), cDefaultConvexRadius, new PhysicsMaterialSimple("Box Material", Color.sYellow));
		Body body = mBodyInterface.CreateBody(new BodyCreationSettings(box_shape, new RVec3(0, 55.0f, -50.0f), Quat.sRotation(Vec3.sAxisX(), 0.25f * JPH_PI), EMotionType.Dynamic, Layers.MOVING));
		body.SetFriction(0.0f);
		mBodyInterface.AddBody(body.GetID(), EActivation.Activate);
	}
}
