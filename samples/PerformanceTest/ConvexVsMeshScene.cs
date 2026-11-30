// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Jolt includes
// Local includes

// A scene that drops a number of convex shapes on a sloping terrain made out of a mesh shape
public class ConvexVsMeshScene : PerformanceTestScene
{
	public override string GetName() => "ConvexVsMesh";

	public override bool Load(string assetPath)
	{
		const int n = 100;
		const float CellSize = 3.0f;
		const float MaxHeight = 5.0f;
		float center = n * CellSize / 2;

		// Create vertices
		const int NumVertices = (n + 1) * (n + 1);
		VertexList vertices = new();
		vertices.Resize(NumVertices);
		for (int x = 0; x <= n; ++x)
			for (int z = 0; z <= n; ++z)
			{
				float height = Sin((float)x * 50.0f / n) * Cos((float)z * 50.0f / n);
				vertices[z * (n + 1) + x] = new Float3(CellSize * x, MaxHeight * height, CellSize * z);
			}

		// Create regular grid of triangles
		const int NumTriangles = n * n * 2;
		IndexedTriangleList indices = new();
		indices.Resize(NumTriangles);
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
		MeshShapeSettings meshShapeSettings = new(vertices, indices);
		meshShapeSettings.mMaxTrianglesPerLeaf = 4;

		// Create mesh shape creation settings
		_meshSettings.mMotionType = EMotionType.Static;
		_meshSettings.mObjectLayer = Layers.NON_MOVING;
		_meshSettings.mPosition = new RVec3((Real)(-center), (Real)MaxHeight, (Real)(-center));
		_meshSettings.mFriction = 0.5f;
		_meshSettings.mRestitution = 0.6f;
		_meshSettings.SetShapeSettings(meshShapeSettings);

		// Create other shapes
		_shapes =
		[
			new BoxShape(new Vec3(0.5f, 0.75f, 1.0f)),
			new SphereShape(0.5f),
			new CapsuleShape(0.75f, 0.5f),
			new ConvexHullShapeSettings((List<Vec3>)[new Vec3(0, 1, 0), new Vec3(1, 0, 0), new Vec3(-1, 0, 0), new Vec3(0, 0, 1), new Vec3(0, 0, -1)]).Create().Get(),
		];

		return true;
	}

	public override void StartTest(PhysicsSystem physicsSystem, EMotionQuality motionQuality)
	{
		// Reduce the solver iteration count, the scene doesn't have any constraints so we don't need the default amount of iterations
		PhysicsSettings settings = physicsSystem.GetPhysicsSettings();
		settings.mNumVelocitySteps = 4;
		settings.mNumPositionSteps = 1;
		physicsSystem.SetPhysicsSettings(settings);

		// Create background
		BodyInterface bi = physicsSystem.GetBodyInterface();
		bi.CreateAndAddBody(_meshSettings, EActivation.DontActivate);

		// Construct bodies
		for (int x = -10; x <= 10; ++x)
			for (int y = 0; y < (int)_shapes.Count; ++y)
				for (int z = -10; z <= 10; ++z)
				{
					BodyCreationSettings creationSettings = new();
					creationSettings.mMotionType = EMotionType.Dynamic;
					creationSettings.mMotionQuality = motionQuality;
					creationSettings.mObjectLayer = Layers.MOVING;
					creationSettings.mPosition = new RVec3((Real)7.5 * x, (Real)15.0 + (Real)2.0 * y, (Real)7.5 * z);
					creationSettings.mFriction = 0.5f;
					creationSettings.mRestitution = 0.6f;
					creationSettings.SetShape(_shapes[y]);
					bi.CreateAndAddBody(creationSettings, EActivation.Activate);
				}
	}

	private readonly BodyCreationSettings _meshSettings = new();
	private List<Shape> _shapes = new();
}
