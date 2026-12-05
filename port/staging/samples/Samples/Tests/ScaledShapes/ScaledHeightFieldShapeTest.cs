// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

internal class ScaledHeightFieldShapeTest : Test
{
	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		const int n = 64;
		const float cell_size = 0.25f;
		const float max_height = 4.0f;

		// Create height samples
		Span<float> heights = stackalloc float[n * n];
		for (int y = 0; y < n; ++y)
			for (int x = 0; x < n; ++x)
				heights[y * n + x] = max_height * PerlinNoise3((float)x * 2.0f / n, 0, (float)y * 2.0f / n, 256, 256, 256);

		// Create 'wall' around height field
		for (int x = 0; x < n; ++x)
		{
			heights[x] += 2.0f;
			heights[x + n * (n - 1)] += 2.0f;
		}

		for (int y = 1; y < n - 1; ++y)
		{
			heights[n * y] += 2.0f;
			heights[n - 1 + n * y] += 2.0f;
		}

		// Create height field
		// PORT-TODO(other): HeightFieldShapeSettings takes a C array and a sample count; the pointer rule would drop the count, confirm the callee's signature before passing n
		ShapeSettings height_field = new HeightFieldShapeSettings(heights, new Vec3(-0.5f * cell_size * n, 0.0f, -0.5f * cell_size * n), new Vec3(cell_size, 1.0f, cell_size), n);

		// Original shape
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(height_field, new RVec3(-60, 10, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Uniformly scaled shape < 1
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShapeSettings(height_field, Vec3.sReplicate(0.5f)), new RVec3(-40, 10, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Uniformly scaled shape > 1
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShapeSettings(height_field, Vec3.sReplicate(1.5f)), new RVec3(-20, 10, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Non-uniform scaled shape
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShapeSettings(height_field, new Vec3(0.5f, 1.0f, 1.5f)), new RVec3(0, 10, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Flipped in 2 axis
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShapeSettings(height_field, new Vec3(-0.5f, 1.0f, -1.5f)), new RVec3(20, 10, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Inside out
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShapeSettings(height_field, new Vec3(-0.5f, 1.0f, 1.5f)), new RVec3(40, 10, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Upside down
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new ScaledShapeSettings(height_field, new Vec3(0.5f, -1.0f, 1.5f)), new RVec3(60, 10, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Create a number of balls above the height fields
		Shape sphere_shape = new SphereShape(0.2f);
		Shape box_shape = new BoxShape(new Vec3(0.2f, 0.2f, 0.4f), 0.01f);
		for (int i = 0; i < 7; ++i)
			for (int j = 0; j < 5; ++j)
				mBodyInterface.CreateAndAddBody(new BodyCreationSettings(((j & 1) != 0) ? box_shape : sphere_shape, new RVec3(-60.0f + 20.0f * i, 10.0f + max_height + 0.5f * j, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);
	}
}
