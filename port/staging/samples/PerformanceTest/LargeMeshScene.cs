// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Jolt includes
// Local includes

// A scene that first finds the largest possible mesh and then simulates some objects on it
public class LargeMeshScene : PerformanceTestScene
{
	public override string GetName()
	{
		return "LargeMeshScene";
	}

	public override bool Load(string inAssetPath)
	{
		// Create mesh shape creation settings
		mMeshCreationSettings.mMotionType = EMotionType.Static;
		mMeshCreationSettings.mObjectLayer = Layers.NON_MOVING;
		mMeshCreationSettings.mPosition = RVec3.sZero();
		mMeshCreationSettings.mFriction = 0.5f;
		mMeshCreationSettings.mRestitution = 0.6f;

		Trace("Finding the largest possible mesh, this will take some time!");
		Trace("N, Num Triangles, Mesh Size, Size / Triangle, SubShapeID Bits, Time");
		for (int i = 1; ; ++i)
		{
			int n = 500 * i;
			const float cell_size = 1.0f;
			const float max_height = 50.0f;

			// Create heights
			MeshShapeSettings settings = new MeshShapeSettings();
			float center = n * cell_size / 2;
			// PORT-TODO(type): Array<T>::reserve has no type map entry in this unit
			settings.mTriangleVertices.reserve((n + 1)*(n + 1));
			for (int x = 0; x <= n; ++x)
				for (int z = 0; z <= n; ++z)
					// PORT-TODO(type): Array<T>::push_back has no type map entry in this unit
					settings.mTriangleVertices.push_back(new Float3(cell_size * x - center, max_height * Sin((float)x * 50.0f / n) * Cos((float)z * 50.0f / n), cell_size * z - center));

			// Create regular grid of triangles
			// PORT-TODO(type): Array<T>::reserve has no type map entry in this unit
			settings.mIndexedTriangles.reserve(2 * n * n);
			for (int x = 0; x < n; ++x)
				for (int z = 0; z < n; ++z)
				{
					// PORT-TODO(type): Array<T>::push_back has no type map entry in this unit
					settings.mIndexedTriangles.push_back(new IndexedTriangle(x + z * (n + 1), x + 1 + z * (n + 1), x + (z + 1)*(n + 1)));
					// PORT-TODO(type): Array<T>::push_back has no type map entry in this unit
					settings.mIndexedTriangles.push_back(new IndexedTriangle(x + 1 + z * (n + 1), x + 1 + (z + 1)*(n + 1), x + (z + 1)*(n + 1)));
				}

			// Start measuring
			// PORT-TODO(type): chrono is not in the type map for this unit; the expression is kept as written
			chrono.high_resolution_clock.time_point clock_start = chrono.high_resolution_clock.now();

			// Create the mesh shape
			ShapeSettings.ShapeResult result = settings.Create();

			// Stop measuring
			// PORT-TODO(type): chrono is not in the type map for this unit; the expression is kept as written
			chrono.high_resolution_clock.time_point clock_end = chrono.high_resolution_clock.now();
			// PORT-TODO(type): chrono is not in the type map for this unit; the expression is kept as written
			chrono.nanoseconds duration = chrono.duration_cast<chrono.nanoseconds>(clock_end - clock_start);

			if (result.HasError())
			{
				// Break when we get an error
				Trace("Mesh creation failed with error: %s", result.GetError());
				break;
			}
			else
			{
				// Trace stats
				Shape shape = result.Get();
				Shape.Stats stats = shape.GetStats();
				Trace("%u, %u, %llu, %.1f, %d, %.3f", n, stats.mNumTriangles, (uint64)stats.mSizeBytes, (double)stats.mSizeBytes / (double)stats.mNumTriangles, shape.GetSubShapeIDBitsRecursive(), 1.0e-9 * (double)duration.count());

				// Set this shape as the best shape so far
				mMeshCreationSettings.SetShape(shape);
			}
		}

		return true;
	}

	public override void StartTest(PhysicsSystem inPhysicsSystem, EMotionQuality inMotionQuality)
	{
		// Create background
		BodyInterface bi = inPhysicsSystem.GetBodyInterface();
		bi.CreateAndAddBody(mMeshCreationSettings, EActivation.DontActivate);

		// Construct bodies
		BodyCreationSettings creation_settings = new BodyCreationSettings();
		creation_settings.mMotionType = EMotionType.Dynamic;
		creation_settings.mMotionQuality = inMotionQuality;
		creation_settings.mObjectLayer = Layers.MOVING;
		creation_settings.mFriction = 0.5f;
		creation_settings.mRestitution = 0.6f;
		creation_settings.SetShape(new BoxShape(new Vec3(0.5f, 0.75f, 1.0f)));
		for (int x = -10; x <= 10; ++x)
			for (int y = 0; y < 10; ++y)
				for (int z = -10; z <= 10; ++z)
				{
					creation_settings.mPosition = new RVec3((Real)7.5 * x, (Real)55.0 + (Real)2.0 * y, (Real)7.5 * z);
					bi.CreateAndAddBody(creation_settings, EActivation.Activate);
				}
	}

	private BodyCreationSettings mMeshCreationSettings = new BodyCreationSettings();
}
