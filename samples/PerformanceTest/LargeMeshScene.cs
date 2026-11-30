// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

// Jolt includes
// Local includes

// A scene that first finds the largest possible mesh and then simulates some objects on it
public class LargeMeshScene : PerformanceTestScene
{
	public override string GetName() => "LargeMeshScene";

	public override bool Load(string assetPath)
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
			const float CellSize = 1.0f;
			const float MaxHeight = 50.0f;

			// Create heights
			MeshShapeSettings settings = new();
			float center = n * CellSize / 2;
			settings.mTriangleVertices.EnsureCapacity((n + 1)*(n + 1));
			for (int x = 0; x <= n; ++x)
				for (int z = 0; z <= n; ++z)
					settings.mTriangleVertices.Add(new Float3(CellSize * x - center, MaxHeight * Sin((float)x * 50.0f / n) * Cos((float)z * 50.0f / n), CellSize * z - center));

			// Create regular grid of triangles
			settings.mIndexedTriangles.EnsureCapacity(2 * n * n);
			for (int x = 0; x < n; ++x)
				for (int z = 0; z < n; ++z)
				{
					settings.mIndexedTriangles.Add(new IndexedTriangle((uint)(x + z * (n + 1)), (uint)(x + 1 + z * (n + 1)), (uint)(x + (z + 1)*(n + 1))));
					settings.mIndexedTriangles.Add(new IndexedTriangle((uint)(x + 1 + z * (n + 1)), (uint)(x + 1 + (z + 1)*(n + 1)), (uint)(x + (z + 1)*(n + 1))));
				}

			// Start measuring
			long clockStart = System.Diagnostics.Stopwatch.GetTimestamp();

			// Create the mesh shape
			Result<Shape> result = settings.Create();

			// Stop measuring
			long clockEnd = System.Diagnostics.Stopwatch.GetTimestamp();
			TimeSpan duration = System.Diagnostics.Stopwatch.GetElapsedTime(clockStart, clockEnd);

			if (result.HasError())
			{
				// Break when we get an error
				Trace($"Mesh creation failed with error: {result.GetError()}");
				break;
			}
			else
			{
				// Trace stats
				Shape shape = result.Get();
				Shape.Stats stats = shape.GetStats();
				Trace(string.Create(CultureInfo.InvariantCulture, $"{n}, {stats.mNumTriangles}, {(uint64)stats.mSizeBytes}, {(double)stats.mSizeBytes / (double)stats.mNumTriangles:F1}, {shape.GetSubShapeIDBitsRecursive()}, {1.0e-9 * (double)(long)duration.TotalNanoseconds:F3}"));

				// Set this shape as the best shape so far
				mMeshCreationSettings.SetShape(shape);
			}
		}

		return true;
	}

	public override void StartTest(PhysicsSystem physicsSystem, EMotionQuality motionQuality)
	{
		// Create background
		BodyInterface bi = physicsSystem.GetBodyInterface();
		bi.CreateAndAddBody(mMeshCreationSettings, EActivation.DontActivate);

		// Construct bodies
		BodyCreationSettings creationSettings = new();
		creationSettings.mMotionType = EMotionType.Dynamic;
		creationSettings.mMotionQuality = motionQuality;
		creationSettings.mObjectLayer = Layers.MOVING;
		creationSettings.mFriction = 0.5f;
		creationSettings.mRestitution = 0.6f;
		creationSettings.SetShape(new BoxShape(new Vec3(0.5f, 0.75f, 1.0f)));
		for (int x = -10; x <= 10; ++x)
			for (int y = 0; y < 10; ++y)
				for (int z = -10; z <= 10; ++z)
				{
					creationSettings.mPosition = new RVec3((Real)7.5 * x, (Real)55.0 + (Real)2.0 * y, (Real)7.5 * z);
					bi.CreateAndAddBody(creationSettings, EActivation.Activate);
				}
	}

	private readonly BodyCreationSettings mMeshCreationSettings = new();
}
