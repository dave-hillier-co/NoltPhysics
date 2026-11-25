// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Jolt includes
// Local includes

// A scene that drops a number of convex shapes on a sloping terrain made out of a mesh shape
public class ConvexVsMeshScene : PerformanceTestScene
{
	public override string GetName()
	{
		return "ConvexVsMesh";
	}

	public override bool Load(string inAssetPath)
	{
		const int n = 100;
		const float cell_size = 3.0f;
		const float max_height = 5.0f;
		float center = n * cell_size / 2;

		// Create vertices
		const int num_vertices = (n + 1) * (n + 1);
		VertexList vertices = new VertexList();
		vertices.Resize(num_vertices);
		for (int x = 0; x <= n; ++x)
			for (int z = 0; z <= n; ++z)
			{
				float height = Sin((float)x * 50.0f / n) * Cos((float)z * 50.0f / n);
				vertices[z * (n + 1) + x] = new Float3(cell_size * x, max_height * height, cell_size * z);
			}

		// Create regular grid of triangles
		const int num_triangles = n * n * 2;
		IndexedTriangleList indices = new IndexedTriangleList();
		indices.Resize(num_triangles);
		Span<IndexedTriangle> next = CollectionsMarshal.AsSpan(indices);
		for (int x = 0; x < n; ++x)
			for (int z = 0; z < n; ++z)
			{
				int start = (n + 1) * z + x;

				next[0].mIdx[0] = (uint32)start;
				next[0].mIdx[1] = (uint32)(start + n + 1);
				next[0].mIdx[2] = (uint32)(start + 1);
				next = next[1..];

				next[0].mIdx[0] = (uint32)(start + 1);
				next[0].mIdx[1] = (uint32)(start + n + 1);
				next[0].mIdx[2] = (uint32)(start + n + 2);
				next = next[1..];
			}

		// Create mesh shape settings
		MeshShapeSettings mesh_shape_settings = new MeshShapeSettings(vertices, indices);
		mesh_shape_settings.mMaxTrianglesPerLeaf = 4;

		// Create mesh shape creation settings
		mMeshSettings.mMotionType = EMotionType.Static;
		mMeshSettings.mObjectLayer = Layers.NON_MOVING;
		mMeshSettings.mPosition = new RVec3((Real)(-center), (Real)max_height, (Real)(-center));
		mMeshSettings.mFriction = 0.5f;
		mMeshSettings.mRestitution = 0.6f;
		mMeshSettings.SetShapeSettings(mesh_shape_settings);

		// Create other shapes
		mShapes =
		[
			new BoxShape(new Vec3(0.5f, 0.75f, 1.0f)),
			new SphereShape(0.5f),
			new CapsuleShape(0.75f, 0.5f),
			new ConvexHullShapeSettings((List<Vec3>)[new Vec3(0, 1, 0), new Vec3(1, 0, 0), new Vec3(-1, 0, 0), new Vec3(0, 0, 1), new Vec3(0, 0, -1)]).Create().Get(),
		];

		return true;
	}

	public override void StartTest(PhysicsSystem inPhysicsSystem, EMotionQuality inMotionQuality)
	{
		// Reduce the solver iteration count, the scene doesn't have any constraints so we don't need the default amount of iterations
		PhysicsSettings settings = inPhysicsSystem.GetPhysicsSettings();
		settings.mNumVelocitySteps = 4;
		settings.mNumPositionSteps = 1;
		inPhysicsSystem.SetPhysicsSettings(settings);

		// Create background
		BodyInterface bi = inPhysicsSystem.GetBodyInterface();
		bi.CreateAndAddBody(mMeshSettings, EActivation.DontActivate);

		// Construct bodies
		for (int x = -10; x <= 10; ++x)
			for (int y = 0; y < (int)mShapes.Count; ++y)
				for (int z = -10; z <= 10; ++z)
				{
					BodyCreationSettings creation_settings = new BodyCreationSettings();
					creation_settings.mMotionType = EMotionType.Dynamic;
					creation_settings.mMotionQuality = inMotionQuality;
					creation_settings.mObjectLayer = Layers.MOVING;
					creation_settings.mPosition = new RVec3((Real)7.5 * x, (Real)15.0 + (Real)2.0 * y, (Real)7.5 * z);
					creation_settings.mFriction = 0.5f;
					creation_settings.mRestitution = 0.6f;
					creation_settings.SetShape(mShapes[y]);
					bi.CreateAndAddBody(creation_settings, EActivation.Activate);
				}
	}

	private BodyCreationSettings mMeshSettings = new BodyCreationSettings();
	private List<Shape> mShapes = new List<Shape>();
}
