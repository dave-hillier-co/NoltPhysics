// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class ConvexHullShapeTests
{
	// Create a convex hull of a box centered around the origin
	private static ConvexHullShape sCreateBoxHull(Vec3Arg inHalfExtent, float inConvexRadius)
	{
		List<Vec3> points = new List<Vec3>();
		for (int i = 0; i < 8; ++i)
			points.Add(inHalfExtent * new Vec3((i & 1) != 0 ? 1.0f : -1.0f, (i & 2) != 0 ? 1.0f : -1.0f, (i & 4) != 0 ? 1.0f : -1.0f));
		ConvexHullShapeSettings settings = new ConvexHullShapeSettings(points, inConvexRadius);
		ShapeSettings.ShapeResult result = settings.Create();
		CHECK(result.IsValid());
		return (ConvexHullShape)result.Get();
	}

	// Create a convex hull that approximates a sphere
	private static ConvexHullShape sCreateSphereHull(float inRadius)
	{
		List<Vec3> points = new List<Vec3>();
		int cNumTheta = 8;
		int cNumPhi = 12;
		points.Add(new Vec3(0, inRadius, 0));
		points.Add(new Vec3(0, -inRadius, 0));
		for (int t = 1; t < cNumTheta; ++t)
			for (int p = 0; p < cNumPhi; ++p)
				points.Add(Vec3.sUnitSpherical(JPH_PI * t / cNumTheta, 2.0f * JPH_PI * p / cNumPhi) * inRadius);
		ConvexHullShapeSettings settings = new ConvexHullShapeSettings(points);
		ShapeSettings.ShapeResult result = settings.Create();
		CHECK(result.IsValid());
		return (ConvexHullShape)result.Get();
	}

	[Fact]
	public void TestConvexHullShapeInvalid()
	{
		List<Vec3> box = [new Vec3(-1, -1, -1), new Vec3(1, -1, -1), new Vec3(-1, 1, -1), new Vec3(1, 1, -1), new Vec3(-1, -1, 1), new Vec3(1, -1, 1), new Vec3(-1, 1, 1), new Vec3(1, 1, 1)];

		// Negative convex radius
		{
			ConvexHullShapeSettings settings = new ConvexHullShapeSettings(box, -1.0f);
			ShapeSettings.ShapeResult result = settings.Create();
			CHECK(result.HasError());
		}

		// Not enough points to build a hull
		{
			ConvexHullShapeSettings settings = new ConvexHullShapeSettings([new Vec3(0, 0, 0), new Vec3(1, 0, 0)]);
			ShapeSettings.ShapeResult result = settings.Create();
			CHECK(result.HasError());
		}

		// Valid hull
		{
			ConvexHullShapeSettings settings = new ConvexHullShapeSettings(box);
			ShapeSettings.ShapeResult result = settings.Create();
			CHECK(result.IsValid());
		}
	}

	[Fact]
	public void TestConvexHullShapeSurfaceNormal()
	{
		ConvexHullShape hull = sCreateBoxHull(new Vec3(1, 2, 3), 0.0f);

		CHECK_APPROX_EQUAL(hull.GetSurfaceNormal(new SubShapeID(), new Vec3(1, 0.5f, 0.5f)), Vec3.sAxisX());
		CHECK_APPROX_EQUAL(hull.GetSurfaceNormal(new SubShapeID(), new Vec3(-1, 0.5f, 0.5f)), -Vec3.sAxisX());
		CHECK_APPROX_EQUAL(hull.GetSurfaceNormal(new SubShapeID(), new Vec3(0.5f, 2, 0.5f)), Vec3.sAxisY());
		CHECK_APPROX_EQUAL(hull.GetSurfaceNormal(new SubShapeID(), new Vec3(0.5f, -2, 0.5f)), -Vec3.sAxisY());
		CHECK_APPROX_EQUAL(hull.GetSurfaceNormal(new SubShapeID(), new Vec3(0.5f, 0.5f, 3)), Vec3.sAxisZ());
		CHECK_APPROX_EQUAL(hull.GetSurfaceNormal(new SubShapeID(), new Vec3(0.5f, 0.5f, -3)), -Vec3.sAxisZ());
	}

	[Fact]
	public void TestConvexHullShapeSupportFunction()
	{
		Vec3 cHalfExtent = new Vec3(1, 2, 3);
		Vec3 cDirection = new Vec3(1, 1, 1);

		foreach (float convex_radius in new float[] { 0.0f, 0.05f })
		{
			ConvexHullShape hull = sCreateBoxHull(cHalfExtent, convex_radius);
			CHECK_APPROX_EQUAL(hull.GetConvexRadius(), convex_radius);

			foreach (Vec3 scale in new Vec3[] { Vec3.sOne(), new Vec3(2, 3, 0.5f), new Vec3(-2, 3, 0.5f) })
			{
				Vec3 scaled_half_extent = scale.Abs() * cHalfExtent;
				float scaled_convex_radius = ScaleHelpers.ScaleConvexRadius(hull.GetConvexRadius(), scale);

				// Including the convex radius we should get the original box
				foreach (ConvexShape.ESupportMode mode in new ConvexShape.ESupportMode[] { ConvexShape.ESupportMode.IncludeConvexRadius, ConvexShape.ESupportMode.Default })
				{
					ConvexShape.SupportBuffer buffer = new ConvexShape.SupportBuffer();
					ConvexShape.Support support = hull.GetSupportFunction(mode, buffer, scale);
					CHECK(support.GetConvexRadius() == 0.0f);
					CHECK_APPROX_EQUAL(support.GetSupport(cDirection), scaled_half_extent, 1.0e-5f);
					CHECK_APPROX_EQUAL(support.GetSupport(-cDirection), -scaled_half_extent, 1.0e-5f);
				}

				// Excluding the convex radius we should get a shrunk box + the convex radius
				{
					ConvexShape.SupportBuffer buffer = new ConvexShape.SupportBuffer();
					ConvexShape.Support support = hull.GetSupportFunction(ConvexShape.ESupportMode.ExcludeConvexRadius, buffer, scale);
					CHECK_APPROX_EQUAL(support.GetConvexRadius(), scaled_convex_radius);
					Vec3 shrunk_half_extent = scaled_half_extent - Vec3.sReplicate(scaled_convex_radius);
					CHECK_APPROX_EQUAL(support.GetSupport(cDirection), shrunk_half_extent, 1.0e-5f);
					CHECK_APPROX_EQUAL(support.GetSupport(-cDirection), -shrunk_half_extent, 1.0e-5f);
				}
			}
		}
	}

	[Fact]
	public void TestConvexHullShapeSupportingFace()
	{
		Vec3 cHalfExtent = new Vec3(1, 2, 3);
		ConvexHullShape hull = sCreateBoxHull(cHalfExtent, 0.0f);
		BoxShape box = new BoxShape(cHalfExtent, 0.0f);
		Mat44 cTransform = Mat44.sRotationTranslation(Quat.sRotation(Vec3.sAxisY(), 0.1f * JPH_PI), new Vec3(1, 2, 3));

		foreach (Vec3 scale in new Vec3[] { Vec3.sOne(), new Vec3(2, 3, 0.5f), new Vec3(-2, 3, 0.5f) })
			foreach (Vec3 direction in new Vec3[] { Vec3.sAxisX(), -Vec3.sAxisX(), Vec3.sAxisY(), -Vec3.sAxisY(), new Vec3(0.1f, 0.2f, 1.0f), new Vec3(0.1f, 0.2f, -1.0f) })
			{
				StaticArray<Vec3, 32> hull_face = new StaticArray<Vec3, 32>();
				StaticArray<Vec3, 32> box_face = new StaticArray<Vec3, 32>();
				hull.GetSupportingFace(new SubShapeID(), direction, scale, cTransform, ref hull_face);
				box.GetSupportingFace(new SubShapeID(), direction, scale, cTransform, ref box_face);

				// Faces should contain the same vertices
				CHECK(hull_face.Count == 4);
				CHECK(hull_face.Count == box_face.Count);
				foreach (Vec3 v in hull_face)
				{
					bool found = false;
					foreach (Vec3 v2 in box_face)
						if (v.IsClose(v2, 1.0e-8f))
						{
							found = true;
							break;
						}
					CHECK(found);
				}

				// Faces should have the same winding order
				Vec3 hull_normal = (hull_face[1] - hull_face[0]).Cross(hull_face[2] - hull_face[0]);
				Vec3 box_normal = (box_face[1] - box_face[0]).Cross(box_face[2] - box_face[0]);
				CHECK(hull_normal.Dot(box_normal) > 0.0f);
			}
	}

	[Fact]
	public void TestConvexHullShapeSubmergedVolume()
	{
		Vec3 cHalfExtent = new Vec3(1, 2, 3);
		ConvexHullShape hull = sCreateBoxHull(cHalfExtent, 0.0f);
		BoxShape box = new BoxShape(cHalfExtent, 0.0f);
		Mat44 cTransform = Mat44.sRotationTranslation(Quat.sRotation(Vec3.sAxisZ(), 0.1f * JPH_PI), new Vec3(0, 1, 0));

		foreach (Vec3 scale in new Vec3[] { Vec3.sOne(), new Vec3(2, 3, 0.5f), new Vec3(-2, 3, 0.5f) })
			foreach (float surface_height in new float[] { -10.0f, 0.0f, 1.0f, 2.0f, 10.0f })
			{
				Plane surface = Plane.sFromPointAndNormal(new Vec3(0, surface_height, 0), Vec3.sAxisY());

				float hull_total_volume, hull_submerged_volume;
				Vec3 hull_center_of_buoyancy;
				hull.GetSubmergedVolume(cTransform, scale, surface, hull_total_volume, hull_submerged_volume, hull_center_of_buoyancy
#if JPH_DEBUG_RENDERER
					, RVec3.sZero()
#endif
					);

				float box_total_volume, box_submerged_volume;
				Vec3 box_center_of_buoyancy;
				box.GetSubmergedVolume(cTransform, scale, surface, box_total_volume, box_submerged_volume, box_center_of_buoyancy
#if JPH_DEBUG_RENDERER
					, RVec3.sZero()
#endif
					);

				CHECK_APPROX_EQUAL(hull_total_volume, box_total_volume, 1.0e-5f * box_total_volume);
				CHECK_APPROX_EQUAL(hull_submerged_volume, box_submerged_volume, 1.0e-5f * box_total_volume);
				if (box_submerged_volume > 0.0f)
					CHECK_APPROX_EQUAL(hull_center_of_buoyancy, box_center_of_buoyancy, 1.0e-3f);
			}
	}

	[Fact]
	public void TestConvexHullShapeFlatRayCast()
	{
		// Create a flat hull in the XZ plane
		List<Vec3> points = [new Vec3(-1, 0, -1), new Vec3(1, 0, -1), new Vec3(1, 0, 1), new Vec3(-1, 0, 1)];
		ConvexHullShapeSettings settings = new ConvexHullShapeSettings(points, 0.0f);
		ShapeSettings.ShapeResult result = settings.Create();
		CHECK(result.IsValid());
		ConvexHullShape hull = (ConvexHullShape)result.Get();
		CHECK(hull.GetNumFaces() == 2);

		// Hit from above and below
		foreach (float y in new float[] { 1.0f, -1.0f })
			foreach (Vec3 xz in new Vec3[] { new Vec3(0, 0, 0), new Vec3(0.9f, 0, 0), new Vec3(-0.9f, 0, 0), new Vec3(0, 0, 0.9f), new Vec3(0, 0, -0.9f), new Vec3(0.9f, 0, 0.9f), new Vec3(-0.9f, 0, -0.9f) })
			{
				RayCastResult hit = new RayCastResult();
				CHECK(hull.CastRay(new RayCast(xz + new Vec3(0, y, 0), new Vec3(0, -2.0f * y, 0)), new SubShapeIDCreator(), hit));
				CHECK_APPROX_EQUAL(hit.mFraction, 0.5f);
			}

		// Miss because the ray is outside of the polygon
		foreach (Vec3 xz in new Vec3[] { new Vec3(1.1f, 0, 0), new Vec3(-1.1f, 0, 0), new Vec3(0, 0, 1.1f), new Vec3(0, 0, -1.1f), new Vec3(1.1f, 0, 1.1f), new Vec3(-1.1f, 0, -1.1f) })
		{
			RayCastResult hit = new RayCastResult();
			CHECK(!hull.CastRay(new RayCast(xz + new Vec3(0, 1, 0), new Vec3(0, -2, 0)), new SubShapeIDCreator(), hit));
		}

		// Miss because the ray doesn't reach the plane
		{
			RayCastResult hit = new RayCastResult();
			CHECK(!hull.CastRay(new RayCast(new Vec3(0, 1, 0), new Vec3(0, -0.5f, 0)), new SubShapeIDCreator(), hit));
			CHECK(!hull.CastRay(new RayCast(new Vec3(0, 1, 0), new Vec3(0, 2, 0)), new SubShapeIDCreator(), hit));
		}

		// Miss because the ray is parallel to the plane
		{
			RayCastResult hit = new RayCastResult();
			CHECK(!hull.CastRay(new RayCast(new Vec3(-2, 0, 0), new Vec3(4, 0, 0)), new SubShapeIDCreator(), hit));
		}
	}

	[Fact]
	public void TestConvexHullShapeGetTriangles()
	{
		Vec3 cHalfExtent = new Vec3(1, 2, 3);
		foreach (ConvexHullShape hull in new ConvexHullShape[] { sCreateBoxHull(cHalfExtent, 0.0f), sCreateSphereHull(2.0f) })
		{
			Shape.Stats stats = hull.GetStats();
			CHECK(stats.mSizeBytes > (size_t)Unsafe.SizeOf<ConvexHullShape>());

			foreach (Vec3 scale in new Vec3[] { Vec3.sOne(), new Vec3(2, 3, 0.5f), new Vec3(-2, 3, 0.5f) })
			{
				Vec3 cPosition = new Vec3(1, 2, 3);
				Quat cRotation = Quat.sRotation(Vec3.sAxisY(), 0.1f * JPH_PI);

				Shape.GetTrianglesContext context = new Shape.GetTrianglesContext();
				hull.GetTrianglesStart(context, AABox.sBiggest(), cPosition, cRotation, scale);

				uint total_triangles = 0;
				float total_area = 0.0f;
				int cMaxTriangles = Shape.cGetTrianglesMinTrianglesRequested;
				Span<Float3> vertices = stackalloc Float3[cMaxTriangles * 3];
				for (;;)
				{
					PhysicsMaterial[] materials = new PhysicsMaterial[cMaxTriangles];
					int count = hull.GetTrianglesNext(context, cMaxTriangles, vertices, materials);
					if (count == 0)
						break;
					CHECK(count <= cMaxTriangles);

					for (int t = 0; t < count; ++t)
					{
						CHECK(materials[t] == PhysicsMaterial.sDefault);

						// Check that the triangle is facing outwards
						Vec3 v1 = new Vec3(vertices[3 * t]), v2 = new Vec3(vertices[3 * t + 1]), v3 = new Vec3(vertices[3 * t + 2]);
						Vec3 normal = (v2 - v1).Cross(v3 - v1);
						CHECK(normal.Dot((v1 + v2 + v3) / 3.0f - cPosition) > 0.0f);
						total_area += 0.5f * normal.Length();
					}
					total_triangles += (uint)count;
				}

				// Check that we got all triangles
				CHECK(total_triangles == stats.mNumTriangles);

				// Compare the area against the box area
				if (hull.GetNumPoints() == 8)
				{
					Vec3 size = 2.0f * scale.Abs() * cHalfExtent;
					float expected_area = 2.0f * (size.GetX() * size.GetY() + size.GetY() * size.GetZ() + size.GetZ() * size.GetX());
					CHECK_APPROX_EQUAL(total_area, expected_area, 1.0e-3f * expected_area);
				}
			}
		}
	}

	[Fact]
	public void TestConvexHullShapeGetPartialTriangles()
	{
		Vec3 cHalfExtent = new Vec3(1, 2, 3);
		for (int num_points = 3; num_points < ConvexHullShape.cMaxPointsInHull; ++num_points)
		{
			// Create a simple disc with num_point vertices
			List<Vec3> points = new List<Vec3>();
			for (int i = 0; i < num_points; ++i)
			{
				float angle = (float)i / num_points * 2.0f * JPH_PI;
				points.Add(new Vec3(Sin(angle), 0, Cos(angle)));
			}
			ConvexHullShapeSettings settings = new ConvexHullShapeSettings(points);
			settings.mHullTolerance = 0; // Ensure we get all points
			ShapeSettings.ShapeResult result = settings.Create();
			CHECK(result.IsValid());
			ConvexHullShape hull = (ConvexHullShape)result.Get();

			// Check basic properties of the hull, we expect that all points made it in the final hull
			Shape.Stats stats = hull.GetStats();
			int triangles_per_face = num_points - 2;
			int num_triangles = 2 * triangles_per_face;
			CHECK(stats.mNumTriangles == num_triangles);
			CHECK(hull.GetNumFaces() == 2);
			CHECK(hull.GetNumPoints() == num_points);
			for (uint i = 0; i < hull.GetNumFaces(); ++i)
				CHECK(hull.GetNumVerticesInFace(i) == num_points);

			// Try various batch sizes to see if we can correctly collect partial faces
			List<Float3> vertices = new List<Float3>();
			int max_triangles_to_test = num_triangles + 8;
			vertices.Resize(3 * max_triangles_to_test);
			foreach (int triangles_per_batch in new int[] { Shape.cGetTrianglesMinTrianglesRequested, Shape.cGetTrianglesMinTrianglesRequested + 1, triangles_per_face - 1, triangles_per_face, triangles_per_face + 1, num_triangles - 1, num_triangles, num_triangles + 1 })
				if (triangles_per_batch >= Shape.cGetTrianglesMinTrianglesRequested)
				{
					Shape.GetTrianglesContext context = new Shape.GetTrianglesContext();
					hull.GetTrianglesStart(context, AABox.sBiggest(), Vec3.sZero(), Quat.sIdentity(), Vec3.sOne());

					// Loop until we have all triangles
					uint total_triangles = 0;
					for (;;)
					{
						int count = hull.GetTrianglesNext(context, triangles_per_batch, CollectionsMarshal.AsSpan(vertices));
						CHECK(count <= triangles_per_batch);
						if (count == 0)
							break;
						total_triangles += (uint)count;
					}

					// Check that we got all triangles
					CHECK(total_triangles == num_triangles);
				}
		}
	}

	private const uint TestConvexHullShapeSaveRestore_cMaxVertices = 256;

	[Fact]
	public void TestConvexHullShapeSaveRestore()
	{
		ConvexHullShape hull = sCreateSphereHull(2.0f);

		// PORT-TODO(other): stringstream is read back from its start after writing; the MemoryStream position must be rewound before StreamInWrapper reads it
		MemoryStream data = new MemoryStream();

		// Write the shape
		StreamOutWrapper stream_out = new StreamOutWrapper(data);
		hull.SaveBinaryState(stream_out);

		// Read it back
		StreamInWrapper stream_in = new StreamInWrapper(data);
		ShapeSettings.ShapeResult result = Shape.sRestoreFromBinaryState(stream_in);
		CHECK(result.IsValid());
		ConvexHullShape restored = (ConvexHullShape)result.Get();

		// Check that the properties are the same
		CHECK(restored.GetCenterOfMass() == hull.GetCenterOfMass());
		CHECK(restored.GetLocalBounds() == hull.GetLocalBounds());
		CHECK(restored.GetConvexRadius() == hull.GetConvexRadius());
		CHECK(restored.GetVolume() == hull.GetVolume());
		CHECK(restored.GetInnerRadius() == hull.GetInnerRadius());
		CHECK(restored.GetMassProperties().mInertia == hull.GetMassProperties().mInertia);
		CHECK(restored.GetPlanes().Count == hull.GetPlanes().Count);
		CHECK(restored.GetNumPoints() == hull.GetNumPoints());
		for (uint p = 0; p < hull.GetNumPoints(); ++p)
			CHECK(restored.GetPoint(p) == hull.GetPoint(p));
		CHECK(restored.GetNumFaces() == hull.GetNumFaces());
		// Buffers for face vertices, hoisted out of the face loop
		Span<uint> v1 = stackalloc uint[TestConvexHullShapeSaveRestore_cMaxVertices];
		Span<uint> v2 = stackalloc uint[TestConvexHullShapeSaveRestore_cMaxVertices];
		for (uint f = 0; f < hull.GetNumFaces(); ++f)
		{
			CHECK(restored.GetPlanes()[(int)f].GetNormal() == hull.GetPlanes()[(int)f].GetNormal());
			CHECK(restored.GetPlanes()[(int)f].GetConstant() == hull.GetPlanes()[(int)f].GetConstant());
			uint num_vertices = hull.GetNumVerticesInFace(f);
			CHECK(restored.GetNumVerticesInFace(f) == num_vertices);
			CHECK(num_vertices <= TestConvexHullShapeSaveRestore_cMaxVertices);
			hull.GetFaceVertices(f, TestConvexHullShapeSaveRestore_cMaxVertices, v1);
			restored.GetFaceVertices(f, TestConvexHullShapeSaveRestore_cMaxVertices, v2);
			for (uint v = 0; v < num_vertices; ++v)
				CHECK(v1[(int)v] == v2[(int)v]);
		}
	}
}
