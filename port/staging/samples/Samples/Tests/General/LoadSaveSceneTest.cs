// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Text;

namespace Nolt;

internal class LoadSaveSceneTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Tests the object stream serialization system by creating a number of shapes, storing them, loading them and then simulating them.";
	}

	// See: Test
	public override void Initialize()
	{
		PhysicsScene scene = sCreateScene();

		// PORT-TODO(type): stringstream is written and then read back; StringBuilder has no reader and the stream wrappers take TextWriter and TextReader
		StringBuilder data = new StringBuilder();

		// Write scene
		if (!ObjectStreamOut.sWriteObject(data, ObjectStream.EStreamType.Text, scene))
			FatalError("Failed to save scene");

		// Clear scene
		scene = null;

		// Read scene back in
		if (!ObjectStreamIn.sReadObject(data, scene))
			FatalError("Failed to load scene");

		// Ensure that the soft body shared settings have been optimized (this is not saved to a text file)
		foreach (ref SoftBodyCreationSettings soft_body in CollectionsMarshal.AsSpan(scene.GetSoftBodies()))
			soft_body.mSettings.Optimize();

		// Instantiate scene
		scene.CreateBodies(mPhysicsSystem);
	}

	// Create a test scene
	public static PhysicsScene sCreateScene()
	{
		int color = 0;
		Func<Color> next_color = () => { return Color.sGetDistinctColor(color++); };
		RVec3 pos = new RVec3(0, cMaxHeight, 0);
		Func<RVec3> next_pos = () => { pos += new RVec3(0, 1.0f, 0); return pos; };

		// Create scene
		PhysicsScene scene = new PhysicsScene();

		// A scaled mesh floor
		scene.AddBody(new BodyCreationSettings(new ScaledShapeSettings(sCreateMesh(), new Vec3(2.5f, 1.0f, 1.5f)), new RVec3(0, 0, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING));

		// A heightfield floor
		scene.AddBody(new BodyCreationSettings(sCreateHeightField(), new RVec3(50, 0, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING));

		// Some simple primitives
		scene.AddBody(new BodyCreationSettings(new TriangleShapeSettings(new Vec3(-2, 0, 0), new Vec3(0, 1, 0), new Vec3(2, 0, 0), 0.0f, new PhysicsMaterialSimple("Triangle Material", next_color())), next_pos(), Quat.sRotation(Vec3.sAxisX(), 0.5f * JPH_PI), EMotionType.Static, Layers.NON_MOVING));
		scene.AddBody(new BodyCreationSettings(new SphereShapeSettings(0.2f, new PhysicsMaterialSimple("Sphere Material", next_color())), next_pos(), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING));
		scene.AddBody(new BodyCreationSettings(new BoxShapeSettings(new Vec3(0.2f, 0.2f, 0.4f), 0.01f, new PhysicsMaterialSimple("Box Material", next_color())), next_pos(), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING));
		scene.AddBody(new BodyCreationSettings(new CapsuleShapeSettings(1.5f, 0.2f, new PhysicsMaterialSimple("Capsule Material", next_color())), next_pos(), Quat.sRotation(Vec3.sAxisX(), 0.5f * JPH_PI), EMotionType.Dynamic, Layers.MOVING));
		scene.AddBody(new BodyCreationSettings(new TaperedCapsuleShapeSettings(0.5f, 0.1f, 0.2f, new PhysicsMaterialSimple("Tapered Capsule Material", next_color())), next_pos(), Quat.sRotation(Vec3.sAxisZ(), 0.5f * JPH_PI), EMotionType.Dynamic, Layers.MOVING));
		scene.AddBody(new BodyCreationSettings(new CylinderShapeSettings(0.5f, 0.2f, cDefaultConvexRadius, new PhysicsMaterialSimple("Cylinder Material", next_color())), next_pos(), Quat.sRotation(Vec3.sAxisX(), 0.5f * JPH_PI), EMotionType.Dynamic, Layers.MOVING));
		scene.AddBody(new BodyCreationSettings(new TaperedCylinderShapeSettings(0.5f, 0.2f, 0.4f, cDefaultConvexRadius, new PhysicsMaterialSimple("Tapered Cylinder Material", next_color())), next_pos(), Quat.sRotation(Vec3.sAxisX(), 0.5f * JPH_PI), EMotionType.Dynamic, Layers.MOVING));
		scene.AddBody(new BodyCreationSettings(new TaperedCylinderShapeSettings(0.5f, 0.4f, 0.0f, 0.0f, new PhysicsMaterialSimple("Cone Material", next_color())), next_pos(), Quat.sRotation(Vec3.sAxisX(), 0.5f * JPH_PI), EMotionType.Dynamic, Layers.MOVING));
		scene.AddBody(new BodyCreationSettings(new EmptyShapeSettings(), next_pos(), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING));

		// Compound with sub compound and rotation
		StaticCompoundShapeSettings sub_compound = new StaticCompoundShapeSettings();
		sub_compound.AddShape(new Vec3(0, 0.5f, 0), Quat.sRotation(Vec3.sAxisZ(), 0.5f * JPH_PI), new BoxShapeSettings(new Vec3(0.5f, 0.1f, 0.2f), cDefaultConvexRadius, new PhysicsMaterialSimple("Compound Box Material", next_color())));
		sub_compound.AddShape(new Vec3(0.5f, 0, 0), Quat.sRotation(Vec3.sAxisZ(), 0.5f * JPH_PI), new CylinderShapeSettings(0.5f, 0.2f, cDefaultConvexRadius, new PhysicsMaterialSimple("Compound Cylinder Material", next_color())));
		sub_compound.AddShape(new Vec3(0, 0, 0.5f), Quat.sRotation(Vec3.sAxisX(), 0.5f * JPH_PI), new TaperedCapsuleShapeSettings(0.5f, 0.1f, 0.2f, new PhysicsMaterialSimple("Compound Tapered Capsule Material", next_color())));
		StaticCompoundShapeSettings compound_shape = new StaticCompoundShapeSettings();
		compound_shape.AddShape(new Vec3(0, 0, 0), Quat.sRotation(Vec3.sAxisX(), -0.25f * JPH_PI) * Quat.sRotation(Vec3.sAxisZ(), 0.25f * JPH_PI), sub_compound);
		compound_shape.AddShape(new Vec3(0, -0.1f, 0), Quat.sRotation(Vec3.sAxisX(), 0.25f * JPH_PI) * Quat.sRotation(Vec3.sAxisZ(), -0.75f * JPH_PI), sub_compound);
		scene.AddBody(new BodyCreationSettings(compound_shape, next_pos(), Quat.sRotation(Vec3.sAxisZ(), 0.5f * JPH_PI), EMotionType.Dynamic, Layers.MOVING));

		// Convex hull shape
		List<Vec3> tetrahedron = new List<Vec3>();
		tetrahedron.Add(new Vec3(-0.5f, 0, -0.5f));
		tetrahedron.Add(new Vec3(0, 0, 0.5f));
		tetrahedron.Add(new Vec3(0.5f, 0, -0.5f));
		tetrahedron.Add(new Vec3(0, -0.5f, 0));
		ConvexHullShapeSettings convex_hull = new ConvexHullShapeSettings(tetrahedron, cDefaultConvexRadius, new PhysicsMaterialSimple("Convex Hull Material", next_color()));
		scene.AddBody(new BodyCreationSettings(convex_hull, next_pos(), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING));

		// Rotated convex hull
		scene.AddBody(new BodyCreationSettings(new RotatedTranslatedShapeSettings(Vec3.sReplicate(0.5f), Quat.sRotation(Vec3.sAxisZ(), 0.25f * JPH_PI), convex_hull), next_pos(), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING));

		// Mutable compound
		MutableCompoundShapeSettings mutable_compound = new MutableCompoundShapeSettings();
		mutable_compound.AddShape(new Vec3(0, 0.5f, 0), Quat.sRotation(Vec3.sAxisZ(), 0.5f * JPH_PI), new BoxShapeSettings(new Vec3(0.5f, 0.1f, 0.2f), cDefaultConvexRadius, new PhysicsMaterialSimple("MutableCompound Box Material", next_color())));
		mutable_compound.AddShape(new Vec3(0.5f, 0, 0), Quat.sRotation(Vec3.sAxisZ(), 0.5f * JPH_PI), new CapsuleShapeSettings(0.5f, 0.1f, new PhysicsMaterialSimple("MutableCompound Capsule Material", next_color())));
		mutable_compound.AddShape(new Vec3(0, 0, 0.5f), Quat.sRotation(Vec3.sAxisX(), 0.5f * JPH_PI), new TaperedCapsuleShapeSettings(0.5f, 0.2f, 0.1f, new PhysicsMaterialSimple("MutableCompound Tapered Capsule Material", next_color())));
		scene.AddBody(new BodyCreationSettings(mutable_compound, next_pos(), Quat.sRotation(Vec3.sAxisZ(), 0.5f * JPH_PI), EMotionType.Dynamic, Layers.MOVING));

		// Connect the first two dynamic bodies with a distance constraint
		DistanceConstraintSettings dist_constraint = new DistanceConstraintSettings();
		dist_constraint.mSpace = EConstraintSpace.LocalToBodyCOM;
		scene.AddConstraint(dist_constraint, 3, 4);

		// Add soft body cube
		SoftBodySharedSettings sb_cube_settings = SoftBodySharedSettings.sCreateCube(5, 0.2f);
		sb_cube_settings.mMaterials = [new PhysicsMaterialSimple("Soft Body Cube Material", next_color())];
		SoftBodyCreationSettings sb_cube = new SoftBodyCreationSettings(sb_cube_settings, next_pos(), Quat.sIdentity(), Layers.MOVING);
		scene.AddSoftBody(sb_cube);

		// Add the same shape again to test sharing
		sb_cube.mPosition = next_pos();
		scene.AddSoftBody(sb_cube);

		// Add soft body sphere
		SoftBodySharedSettings sb_sphere_settings = SoftBodyCreator.CreateSphere(0.5f);
		sb_sphere_settings.mMaterials = [new PhysicsMaterialSimple("Soft Body Sphere Material", next_color())];
		SoftBodyCreationSettings sb_sphere = new SoftBodyCreationSettings(sb_sphere_settings, next_pos(), Quat.sIdentity(), Layers.MOVING);
		sb_sphere.mPressure = 2000.0f;
		scene.AddSoftBody(sb_sphere);

		return scene;
	}

	private const float cMaxHeight = 4.0f;

	private static MeshShapeSettings sCreateMesh()
	{
		const int n = 10;
		const float cell_size = 2.0f;

		// Create heights
		Span<float> heights = stackalloc float[(n + 1) * (n + 1)];
		for (int x = 0; x <= n; ++x)
			for (int z = 0; z <= n; ++z)
				heights[x * (n + 1) + z] = cMaxHeight * PerlinNoise3((float)x / n, 0, (float)z / n, 256, 256, 256);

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
		uint32 max_material_index = 0;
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

				uint32 material_index = (uint32)((new Vec3(v1) + new Vec3(v2) + new Vec3(v3) + new Vec3(v4)).Length() / 4.0f / cell_size);
				max_material_index = (max_material_index < material_index ? material_index : max_material_index);
				triangles.Add(new Triangle(v1, v3, v4, material_index));
				triangles.Add(new Triangle(v1, v4, v2, material_index));
			}

		// Create materials
		PhysicsMaterialList materials = new PhysicsMaterialList();
		for (uint i = 0; i <= max_material_index; ++i)
			materials.Add(new PhysicsMaterialSimple("Mesh Material " + ConvertToString(i), Color.sGetDistinctColor(i)));

		return new MeshShapeSettings(triangles, materials);
	}

	private static HeightFieldShapeSettings sCreateHeightField()
	{
		const int n = 32;
		const float cell_size = 1.0f;

		// Create height samples
		Span<float> heights = stackalloc float[n * n];
		for (int y = 0; y < n; ++y)
			for (int x = 0; x < n; ++x)
				heights[y * n + x] = cMaxHeight * PerlinNoise3((float)x / n, 0, (float)y / n, 256, 256, 256);

		// Make a hole
		heights[2 * n + 2] = HeightFieldShapeConstants.cNoCollisionValue;

		// Make material indices
		uint8 max_material_index = 0;
		Span<uint8> material_indices = stackalloc uint8[Square(n - 1)];
		for (int y = 0; y < n - 1; ++y)
			for (int x = 0; x < n - 1; ++x)
			{
				uint8 material_index = (uint8)MathF.Round((new Vec3(x * cell_size, 0, y * cell_size) - new Vec3(n * cell_size / 2, 0, n * cell_size / 2)).Length() / 10.0f, MidpointRounding.AwayFromZero);
				max_material_index = (max_material_index < material_index ? material_index : max_material_index);
				material_indices[y * (n - 1) + x] = material_index;
			}

		// Create materials
		PhysicsMaterialList materials = new PhysicsMaterialList();
		for (uint8 i = 0; i <= max_material_index; ++i)
			materials.Add(new PhysicsMaterialSimple("HeightField Material " + ConvertToString((uint)i), Color.sGetDistinctColor(i)));

		// Create height field
		return new HeightFieldShapeSettings(heights, new Vec3(-0.5f * cell_size * n, 0.0f, -0.5f * cell_size * n), new Vec3(cell_size, 1.0f, cell_size), n, material_indices, materials);
	}
}
