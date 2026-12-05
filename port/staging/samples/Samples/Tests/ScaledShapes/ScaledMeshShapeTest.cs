// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

internal class ScaledMeshShapeTest : Test
{
	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		const int n = 10;
		const float cell_size = 2.0f;
		const float max_height = 4.0f;

		// Create heights
		Span<float> heights = stackalloc float[(n + 1) * (n + 1)];
		for (int x = 0; x <= n; ++x)
			for (int z = 0; z <= n; ++z)
				heights[x * (n + 1) + z] = max_height * PerlinNoise3((float)x / n, 0, (float)z / n, 256, 256, 256);

		// Create 'wall' around grid
		for (int x = 0; x <= n; ++x)
		{
			heights[x * (n + 1) + 0] += 2.0f;
			heights[x * (n + 1) + n] += 2.0f;
		}

		for (int y = 1; y < n; ++y)
		{
			heights[0 * (n + 1) + y] += 2.0f;
			heights[n * (n + 1) + y] += 2.0f;
		}

		// Create regular grid of triangles
		TriangleList triangles = new TriangleList();
		for (int x = 0; x < n; ++x)
			for (int z = 0; z < n; ++z)
			{
				float center = n * cell_size / 2;

				float x1 = cell_size * x - center;
				float z1 = cell_size * z - center;
				float x2 = x1 + cell_size;
				float z2 = z1 + cell_size;

				Float3 v1 = new Float3(x1, heights[x * (n + 1) + z], z1);
				Float3 v2 = new Float3(x2, heights[(x + 1) * (n + 1) + z], z1);
				Float3 v3 = new Float3(x1, heights[x * (n + 1) + z + 1], z2);
				Float3 v4 = new Float3(x2, heights[(x + 1) * (n + 1) + z + 1], z2);

				triangles.push_back(new Triangle(v1, v3, v4));
				triangles.push_back(new Triangle(v1, v4, v2));
			}

		ShapeSettings mesh_shape = new MeshShapeSettings(triangles);

		// Original shape
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(mesh_shape, new RVec3(-60, 10, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Uniformly scaled shape < 1
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShapeSettings(mesh_shape, Vec3.sReplicate(0.5f)), new RVec3(-40, 10, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Uniformly scaled shape > 1
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShapeSettings(mesh_shape, Vec3.sReplicate(1.5f)), new RVec3(-20, 10, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Non-uniform scaled shape
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShapeSettings(mesh_shape, new Vec3(0.5f, 1.0f, 1.5f)), new RVec3(0, 10, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Flipped in 2 axis
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShapeSettings(mesh_shape, new Vec3(-0.5f, 1.0f, -1.5f)), new RVec3(20, 10, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Inside out
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShapeSettings(mesh_shape, new Vec3(-0.5f, 1.0f, 1.5f)), new RVec3(40, 10, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Upside down
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShapeSettings(mesh_shape, new Vec3(0.5f, -1.0f, 1.5f)), new RVec3(60, 10, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Create a number of balls above the meshes
		Shape sphere_shape = new SphereShape(0.2f);
		Shape box_shape = new BoxShape(new Vec3(0.2f, 0.2f, 0.4f), 0.01f);
		for (int i = 0; i < 7; ++i)
			for (int j = 0; j < 5; ++j)
				mBodyInterface.CreateAndAddBody(new BodyCreationSettings(((j & 1) != 0) ? box_shape : sphere_shape, new RVec3(-60.0f + 20.0f * i, 10.0f + max_height + 0.5f * j, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);
	}
}
