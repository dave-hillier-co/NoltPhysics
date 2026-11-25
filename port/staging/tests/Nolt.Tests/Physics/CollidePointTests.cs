// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class CollidePointTests
{
	// Probe directions in the direction of the faces
	private static Vec3[] cube_probes = new Vec3[] {
		new Vec3(-1.0f, 0, 0),
		new Vec3(1.0f, 0, 0),
		new Vec3(0, -1.0f, 0),
		new Vec3(0, 1.0f, 0),
		new Vec3(0, 0, -1.0f),
		new Vec3(0, 0, 1.0f)
	};

	// Probe directions in the direction of the faces
	private static Vec3[] cube_and_zero_probes = new Vec3[] {
		new Vec3(0, 0, 0),
		new Vec3(-1.0f, 0, 0),
		new Vec3(1.0f, 0, 0),
		new Vec3(0, -1.0f, 0),
		new Vec3(0, 1.0f, 0),
		new Vec3(0, 0, -1.0f),
		new Vec3(0, 0, 1.0f)
	};

	// Probes in the xy-plane
	private static Vec3[] xy_probes = new Vec3[] {
		new Vec3(-1.0f, 0, 0),
		new Vec3(1.0f, 0, 0),
		new Vec3(0, 0, -1.0f),
		new Vec3(0, 0, 1.0f)
	};

	// Probes in the xy-plane and zero
	private static Vec3[] xy_and_zero_probes = new Vec3[] {
		new Vec3(0, 0, 0),
		new Vec3(-1.0f, 0, 0),
		new Vec3(1.0f, 0, 0),
		new Vec3(0, 0, -1.0f),
		new Vec3(0, 0, 1.0f)
	};

	// Vertices of a cube
	private static Vec3[] cube_vertices = new Vec3[] {
		new Vec3(-1.0f, -1.0f, -1.0f),
		new Vec3( 1.0f, -1.0f, -1.0f),
		new Vec3(-1.0f, -1.0f,  1.0f),
		new Vec3( 1.0f, -1.0f,  1.0f),
		new Vec3(-1.0f,  1.0f, -1.0f),
		new Vec3( 1.0f,  1.0f, -1.0f),
		new Vec3(-1.0f,  1.0f,  1.0f),
		new Vec3( 1.0f,  1.0f,  1.0f)
	};

	private static void sTestHit(Shape inShape, Vec3Arg inPosition)
	{
		AllHitCollisionCollector<CollidePointCollector> collector = new AllHitCollisionCollector<CollidePointCollector>();
		inShape.CollidePoint(inPosition - inShape.GetCenterOfMass(), new SubShapeIDCreator(), collector);
		// PORT-TODO(type): Array<T> size() is not in this brief's type map; mapped to List<T>.Count
		CHECK(collector.mHits.Count == 1);
	}

	private static void sTestHit(NarrowPhaseQuery inNarrowPhase, RVec3Arg inPosition, in BodyID inBodyID)
	{
		AllHitCollisionCollector<CollidePointCollector> collector = new AllHitCollisionCollector<CollidePointCollector>();
		inNarrowPhase.CollidePoint(inPosition, collector);
		// PORT-TODO(type): Array<T> size() is not in this brief's type map; mapped to List<T>.Count
		CHECK(collector.mHits.Count == 1);
		CHECK(collector.mHits[0].mBodyID == inBodyID);
	}

	private static void sTestMiss(Shape inShape, Vec3Arg inPosition)
	{
		AllHitCollisionCollector<CollidePointCollector> collector = new AllHitCollisionCollector<CollidePointCollector>();
		inShape.CollidePoint(inPosition - inShape.GetCenterOfMass(), new SubShapeIDCreator(), collector);
		// PORT-TODO(type): Array<T> empty() is not in this brief's type map; mapped to List<T>.Count == 0
		CHECK(collector.mHits.Count == 0);
	}

	private static void sTestMiss(NarrowPhaseQuery inNarrowPhase, RVec3Arg inPosition)
	{
		AllHitCollisionCollector<CollidePointCollector> collector = new AllHitCollisionCollector<CollidePointCollector>();
		inNarrowPhase.CollidePoint(inPosition, collector);
		// PORT-TODO(type): Array<T> empty() is not in this brief's type map; mapped to List<T>.Count == 0
		CHECK(collector.mHits.Count == 0);
	}

	[Fact]
	public void TestCollidePointVsBox()
	{
		Vec3 half_box_size = new Vec3(0.1f, 0.2f, 0.3f);
		ShapeRefC shape = new BoxShape(half_box_size);

		// Hits
		foreach (Vec3 probe in cube_and_zero_probes)
			sTestHit(shape, 0.99f * half_box_size * probe);

		// Misses
		foreach (Vec3 probe in cube_probes)
			sTestMiss(shape, 1.01f * half_box_size * probe);
	}

	[Fact]
	public void TestCollidePointVsSphere()
	{
		const float radius = 0.1f;
		ShapeRefC shape = new SphereShape(radius);

		// Hits
		foreach (Vec3 probe in cube_and_zero_probes)
			sTestHit(shape, 0.99f * Vec3.sReplicate(radius) * probe);

		// Misses
		foreach (Vec3 probe in cube_probes)
			sTestMiss(shape, 1.01f * Vec3.sReplicate(radius) * probe);
	}

	[Fact]
	public void TestCollidePointVsCapsule()
	{
		const float half_height = 0.2f;
		const float radius = 0.1f;
		ShapeRefC shape = new CapsuleShape(half_height, radius);

		// Top hits
		foreach (Vec3 probe in xy_and_zero_probes)
			sTestHit(shape, 0.99f * radius * probe + new Vec3(0, half_height, 0));

		// Center hit
		sTestHit(shape, Vec3.sZero());

		// Bottom hits
		foreach (Vec3 probe in xy_and_zero_probes)
			sTestHit(shape, 0.99f * radius * probe + new Vec3(0, -half_height, 0));

		// Misses
		foreach (Vec3 probe in cube_probes)
			sTestMiss(shape, 1.01f * new Vec3(radius, half_height + radius, radius) * probe);
	}

	[Fact]
	public void TestCollidePointVsTaperedCapsule()
	{
		const float half_height = 0.4f;
		const float top_radius = 0.1f;
		const float bottom_radius = 0.2f;
		TaperedCapsuleShapeSettings settings = new TaperedCapsuleShapeSettings(half_height, top_radius, bottom_radius);
		ShapeRefC shape = settings.Create().Get();

		// Top hits
		foreach (Vec3 probe in xy_and_zero_probes)
			sTestHit(shape, 0.99f * top_radius * probe + new Vec3(0, half_height, 0));

		// Center hit
		sTestHit(shape, Vec3.sZero());

		// Bottom hits
		foreach (Vec3 probe in xy_and_zero_probes)
			sTestHit(shape, 0.99f * bottom_radius * probe + new Vec3(0, -half_height, 0));

		// Top misses
		sTestMiss(shape, new Vec3(0, half_height + top_radius + 0.01f, 0));
		foreach (Vec3 probe in xy_probes)
			sTestMiss(shape, 1.01f * top_radius * probe + new Vec3(0, half_height, 0));

		// Bottom misses
		sTestMiss(shape, new Vec3(0, -half_height - bottom_radius - 0.01f, 0));
		foreach (Vec3 probe in xy_probes)
			sTestMiss(shape, 1.01f * bottom_radius * probe + new Vec3(0, -half_height, 0));
	}

	[Fact]
	public void TestCollidePointVsCylinder()
	{
		const float half_height = 0.2f;
		const float radius = 0.1f;
		ShapeRefC shape = new CylinderShape(half_height, radius);

		// Top hits
		foreach (Vec3 probe in xy_and_zero_probes)
			sTestHit(shape, 0.99f * (radius * probe + new Vec3(0, half_height, 0)));

		// Center hit
		sTestHit(shape, Vec3.sZero());

		// Bottom hits
		foreach (Vec3 probe in xy_and_zero_probes)
			sTestHit(shape, 0.99f * (radius * probe + new Vec3(0, -half_height, 0)));

		// Misses
		foreach (Vec3 probe in cube_probes)
			sTestMiss(shape, 1.01f * new Vec3(radius, half_height, radius) * probe);
	}

	[Fact]
	public void TestCollidePointVsConvexHull()
	{
		Vec3 half_box_size = new Vec3(0.1f, 0.2f, 0.3f);
		Vec3 offset = new Vec3(10.0f, 11.0f, 12.0f);

		ConvexHullShapeSettings settings = new ConvexHullShapeSettings();
		for (uint i = 0; i < cube_vertices.Length; ++i)
			// PORT-TODO(type): Array<T> push_back() is not in this brief's type map; mapped to List<T>.Add
			settings.mPoints.Add(offset + cube_vertices[i] * half_box_size);
		ShapeRefC shape = settings.Create().Get();

		// Hits
		foreach (Vec3 probe in cube_and_zero_probes)
			sTestHit(shape, offset + 0.99f * half_box_size * probe);

		// Misses
		foreach (Vec3 probe in cube_probes)
			sTestMiss(shape, offset + 1.01f * half_box_size * probe);
	}

	[Fact]
	public void TestCollidePointVsRotatedTranslated()
	{
		Vec3 translation = new Vec3(10.0f, 11.0f, 12.0f);
		Quat rotation = Quat.sRotation(new Vec3(1, 2, 3).Normalized(), 0.3f * JPH_PI);
		Mat44 transform = Mat44.sRotationTranslation(rotation, translation);

		Vec3 half_box_size = new Vec3(0.1f, 0.2f, 0.3f);
		RotatedTranslatedShapeSettings settings = new RotatedTranslatedShapeSettings(translation, rotation, new BoxShape(half_box_size));
		ShapeRefC shape = settings.Create().Get();

		// Hits
		foreach (Vec3 probe in cube_and_zero_probes)
			sTestHit(shape, transform * (0.99f * half_box_size * probe));

		// Misses
		foreach (Vec3 probe in cube_probes)
			sTestMiss(shape, transform * (1.01f * half_box_size * probe));
	}

	[Fact]
	public void TestCollidePointVsScaled()
	{
		Vec3 scale = new Vec3(2.0f, 3.0f, -4.0f);
		Vec3 half_box_size = new Vec3(0.1f, 0.2f, 0.3f);
		ShapeRefC shape = new ScaledShape(new BoxShape(half_box_size), scale);

		// Hits
		foreach (Vec3 probe in cube_and_zero_probes)
			sTestHit(shape, scale * (0.99f * half_box_size * probe));

		// Misses
		foreach (Vec3 probe in cube_probes)
			sTestMiss(shape, scale * (1.01f * half_box_size * probe));
	}

	[Fact]
	public void TestCollidePointVsOffsetCenterOfMass()
	{
		Vec3 offset = new Vec3(10.0f, 11.0f, 12.0f);
		Vec3 half_box_size = new Vec3(0.1f, 0.2f, 0.3f);
		OffsetCenterOfMassShapeSettings settings = new OffsetCenterOfMassShapeSettings(offset, new BoxShape(half_box_size));
		ShapeRefC shape = settings.Create().Get();

		// Hits
		foreach (Vec3 probe in cube_and_zero_probes)
			sTestHit(shape, 0.99f * half_box_size * probe);

		// Misses
		foreach (Vec3 probe in cube_probes)
			sTestMiss(shape, 1.01f * half_box_size * probe);
	}

	[Fact]
	public void TestCollidePointVsStaticCompound()
	{
		Vec3 translation1 = new Vec3(10.0f, 11.0f, 12.0f);
		Quat rotation1 = Quat.sRotation(new Vec3(1, 2, 3).Normalized(), 0.3f * JPH_PI);
		Mat44 transform1 = Mat44.sRotationTranslation(rotation1, translation1);

		Vec3 translation2 = new Vec3(-1.0f, -2.0f, -3.0f);
		Quat rotation2 = Quat.sRotation(new Vec3(4, 5, 6).Normalized(), 0.2f * JPH_PI);
		Mat44 transform2 = Mat44.sRotationTranslation(rotation2, translation2);

		Vec3 half_box_size = new Vec3(0.1f, 0.2f, 0.3f);
		ShapeRefC box = new BoxShape(half_box_size);

		StaticCompoundShapeSettings settings = new StaticCompoundShapeSettings();
		settings.AddShape(translation1, rotation1, box);
		settings.AddShape(translation2, rotation2, box);
		ShapeRefC shape = settings.Create().Get();

		// Hits
		foreach (Vec3 probe in cube_and_zero_probes)
		{
			Vec3 point = 0.99f * half_box_size * probe;
			sTestHit(shape, transform1 * point);
			sTestHit(shape, transform2 * point);
		}

		// Misses
		foreach (Vec3 probe in cube_probes)
		{
			Vec3 point = 1.01f * half_box_size * probe;
			sTestMiss(shape, transform1 * point);
			sTestMiss(shape, transform2 * point);
		}
	}

	[Fact]
	public void TestCollidePointVsMutableCompound()
	{
		Vec3 translation1 = new Vec3(10.0f, 11.0f, 12.0f);
		Quat rotation1 = Quat.sRotation(new Vec3(1, 2, 3).Normalized(), 0.3f * JPH_PI);
		Mat44 transform1 = Mat44.sRotationTranslation(rotation1, translation1);

		Vec3 translation2 = new Vec3(-1.0f, -2.0f, -3.0f);
		Quat rotation2 = Quat.sRotation(new Vec3(4, 5, 6).Normalized(), 0.2f * JPH_PI);
		Mat44 transform2 = Mat44.sRotationTranslation(rotation2, translation2);

		Vec3 half_box_size = new Vec3(0.1f, 0.2f, 0.3f);
		ShapeRefC box = new BoxShape(half_box_size);

		MutableCompoundShapeSettings settings = new MutableCompoundShapeSettings();
		settings.AddShape(translation1, rotation1, box);
		settings.AddShape(translation2, rotation2, box);
		ShapeRefC shape = settings.Create().Get();

		// Hits
		foreach (Vec3 probe in cube_and_zero_probes)
		{
			Vec3 point = 0.99f * half_box_size * probe;
			sTestHit(shape, transform1 * point);
			sTestHit(shape, transform2 * point);
		}

		// Misses
		foreach (Vec3 probe in cube_probes)
		{
			Vec3 point = 1.01f * half_box_size * probe;
			sTestMiss(shape, transform1 * point);
			sTestMiss(shape, transform2 * point);
		}
	}

	[Fact]
	public void TestCollidePointVsMesh()
	{
		// Face indices of a cube
		int[][] indices = new int[][] {
			new int[] { 0, 1, 3 },
			new int[] { 0, 3, 2 },
			new int[] { 4, 7, 5 },
			new int[] { 4, 6, 7 },
			new int[] { 2, 3, 6 },
			new int[] { 3, 7, 6 },
			new int[] { 1, 0, 4 },
			new int[] { 1, 4, 5 },
			new int[] { 1, 7, 3 },
			new int[] { 1, 5, 7 },
			new int[] { 0, 2, 6 },
			new int[] { 0, 6, 4 }
		};

		const int grid_size = 2;

		UnitTestRandom random = new UnitTestRandom();
		UniformRealDistribution<float> range = new UniformRealDistribution<float>(0.1f, 0.3f);

		// Create a grid of closed shapes
		MeshShapeSettings settings = new MeshShapeSettings();
		settings.SetEmbedded();
		int num_cubes = Cubed(2 * grid_size + 1);
		// PORT-TODO(type): Array<T> reserve() is not in this brief's type map; mapped to List<T>.EnsureCapacity
		settings.mTriangleVertices.EnsureCapacity(num_cubes * cube_vertices.Length);
		// PORT-TODO(type): Array<T> reserve() is not in this brief's type map; mapped to List<T>.EnsureCapacity
		settings.mIndexedTriangles.EnsureCapacity(num_cubes * indices.Length);
		for (int x = -grid_size; x <= grid_size; ++x)
			for (int y = -grid_size; y <= grid_size; ++y)
				for (int z = -grid_size; z <= grid_size; ++z)
				{
					Vec3 center = new Vec3((float)x, (float)y, (float)z);

					// Create vertices with randomness
					uint vtx = (uint)settings.mTriangleVertices.Count; // PORT-TODO(type): Array<T> size() is not in this brief's type map; mapped to List<T>.Count
					// PORT-TODO(type): Array<T> resize() is not in this brief's type map; mapped to CollectionsMarshal.SetCount
					CollectionsMarshal.SetCount(settings.mTriangleVertices, (int)(vtx + cube_vertices.Length));
					for (uint i = 0; i < cube_vertices.Length; ++i)
					{
						Vec3 vertex = new Vec3(center + cube_vertices[i] * new Vec3(range.Invoke(random), range.Invoke(random), range.Invoke(random)));
						// PORT-TODO(type): address of a List<T> element is mapped to a span element; the gate adds ref
						vertex.StoreFloat3(CollectionsMarshal.AsSpan(settings.mTriangleVertices)[(int)(vtx + i)]);
					}

					// Flip inside out? (inside out shapes should act the same as normal shapes for CollidePoint)
					bool flip = (y & 1) == 0;

					// Create face indices
					uint idx = (uint)settings.mIndexedTriangles.Count; // PORT-TODO(type): Array<T> size() is not in this brief's type map; mapped to List<T>.Count
					// PORT-TODO(type): Array<T> resize() is not in this brief's type map; mapped to CollectionsMarshal.SetCount
					CollectionsMarshal.SetCount(settings.mIndexedTriangles, (int)(idx + indices.Length));
					for (uint i = 0; i < indices.Length; ++i)
						settings.mIndexedTriangles[(int)(idx + i)] = new IndexedTriangle(vtx + (uint)indices[i][0], vtx + (uint)indices[i][flip? 2 : 1], vtx + (uint)indices[i][flip? 1 : 2]);
				}

		// Create body with random orientation
		PhysicsTestContext context = new PhysicsTestContext();
		Body mesh_body = context.CreateBody(settings, new RVec3(Vec3.sRandom(random)), Quat.sRandom(random), EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, EActivation.DontActivate);

		// Get the shape
		ShapeRefC mesh_shape = mesh_body.GetShape();

		// Get narrow phase
		NarrowPhaseQuery narrow_phase = context.GetSystem().GetNarrowPhaseQuery();

		// Get transform
		RMat44 body_transform = mesh_body.GetWorldTransform();
		CHECK(body_transform != RMat44.sIdentity());

		// Test points
		for (int x = -grid_size; x <= grid_size; ++x)
			for (int y = -grid_size; y <= grid_size; ++y)
				for (int z = -grid_size; z <= grid_size; ++z)
				{
					Vec3 center = new Vec3((float)x, (float)y, (float)z);

					// The center point should hit
					sTestHit(mesh_shape, center);
					sTestHit(narrow_phase, body_transform * center, mesh_body.GetID());

					// Points outside the hull should not hit
					foreach (Vec3 probe in cube_probes)
					{
						Vec3 point = center + 0.4f * probe;
						sTestMiss(mesh_shape, point);
						sTestMiss(narrow_phase, body_transform * point);
					}
				}
	}
}
