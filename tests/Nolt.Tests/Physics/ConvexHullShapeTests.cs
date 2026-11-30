// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class ConvexHullShapeTests
{
	// Create a convex hull of a box centered around the origin
	private static ConvexHullShape sCreateBoxHull(Vec3Arg halfExtent, float convexRadius)
	{
		List<Vec3> points = new();
		for (int i = 0; i < 8; ++i)
			points.Add(halfExtent * new Vec3((i & 1) != 0 ? 1.0f : -1.0f, (i & 2) != 0 ? 1.0f : -1.0f, (i & 4) != 0 ? 1.0f : -1.0f));
		ConvexHullShapeSettings settings = new(points, convexRadius);
		Result<Shape> result = settings.Create();
		CHECK(result.IsValid());
		return (ConvexHullShape)result.Get();
	}

	// Create a convex hull that approximates a sphere
	private static ConvexHullShape sCreateSphereHull(float radius)
	{
		List<Vec3> points = new();
		int numTheta = 8;
		int numPhi = 12;
		points.Add(new Vec3(0, radius, 0));
		points.Add(new Vec3(0, -radius, 0));
		for (int t = 1; t < numTheta; ++t)
			for (int p = 0; p < numPhi; ++p)
				points.Add(Vec3.sUnitSpherical(JPH_PI * t / numTheta, 2.0f * JPH_PI * p / numPhi) * radius);
		ConvexHullShapeSettings settings = new(points);
		Result<Shape> result = settings.Create();
		CHECK(result.IsValid());
		return (ConvexHullShape)result.Get();
	}

	[Fact]
	public void TestConvexHullShapeInvalid()
	{
		List<Vec3> box = [new Vec3(-1, -1, -1), new Vec3(1, -1, -1), new Vec3(-1, 1, -1), new Vec3(1, 1, -1), new Vec3(-1, -1, 1), new Vec3(1, -1, 1), new Vec3(-1, 1, 1), new Vec3(1, 1, 1)];

		// Negative convex radius
		{
			ConvexHullShapeSettings settings = new(box, -1.0f);
			Result<Shape> result = settings.Create();
			CHECK(result.HasError());
		}

		// Not enough points to build a hull
		{
			ConvexHullShapeSettings settings = new(new List<Vec3> { new(0, 0, 0), new(1, 0, 0) });
			Result<Shape> result = settings.Create();
			CHECK(result.HasError());
		}

		// Valid hull
		{
			ConvexHullShapeSettings settings = new(box);
			Result<Shape> result = settings.Create();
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
		Vec3 halfExtent = new(1, 2, 3);
		Vec3 direction = new(1, 1, 1);

		foreach (float convexRadius in new float[] { 0.0f, 0.05f })
		{
			ConvexHullShape hull = sCreateBoxHull(halfExtent, convexRadius);
			CHECK_APPROX_EQUAL(hull.GetConvexRadius(), convexRadius);

			foreach (Vec3 scale in new Vec3[] { Vec3.sOne(), new(2, 3, 0.5f), new(-2, 3, 0.5f) })
			{
				Vec3 scaledHalfExtent = scale.Abs() * halfExtent;
				float scaledConvexRadius = ScaleHelpers.ScaleConvexRadius(hull.GetConvexRadius(), scale);

				// Including the convex radius we should get the original box
				foreach (ConvexShape.ESupportMode mode in new ConvexShape.ESupportMode[] { ConvexShape.ESupportMode.IncludeConvexRadius, ConvexShape.ESupportMode.Default })
				{
					ConvexShape.SupportBuffer buffer = new();
					ConvexShape.Support support = hull.GetSupportFunction(mode, ref buffer, scale);
					CHECK(support.GetConvexRadius() == 0.0f);
					CHECK_APPROX_EQUAL(support.GetSupport(direction), scaledHalfExtent, 1.0e-5f);
					CHECK_APPROX_EQUAL(support.GetSupport(-direction), -scaledHalfExtent, 1.0e-5f);
				}

				// Excluding the convex radius we should get a shrunk box + the convex radius
				{
					ConvexShape.SupportBuffer buffer = new();
					ConvexShape.Support support = hull.GetSupportFunction(ConvexShape.ESupportMode.ExcludeConvexRadius, ref buffer, scale);
					CHECK_APPROX_EQUAL(support.GetConvexRadius(), scaledConvexRadius);
					Vec3 shrunkHalfExtent = scaledHalfExtent - Vec3.sReplicate(scaledConvexRadius);
					CHECK_APPROX_EQUAL(support.GetSupport(direction), shrunkHalfExtent, 1.0e-5f);
					CHECK_APPROX_EQUAL(support.GetSupport(-direction), -shrunkHalfExtent, 1.0e-5f);
				}
			}
		}
	}

	[Fact]
	public void TestConvexHullShapeSupportingFace()
	{
		Vec3 halfExtent = new(1, 2, 3);
		ConvexHullShape hull = sCreateBoxHull(halfExtent, 0.0f);
		BoxShape box = new(halfExtent, 0.0f);
		Mat44 transform = Mat44.sRotationTranslation(Quat.sRotation(Vec3.sAxisY(), 0.1f * JPH_PI), new Vec3(1, 2, 3));

		foreach (Vec3 scale in new Vec3[] { Vec3.sOne(), new(2, 3, 0.5f), new(-2, 3, 0.5f) })
			foreach (Vec3 direction in new Vec3[] { Vec3.sAxisX(), -Vec3.sAxisX(), Vec3.sAxisY(), -Vec3.sAxisY(), new(0.1f, 0.2f, 1.0f), new(0.1f, 0.2f, -1.0f) })
			{
				StaticArray<Vec3, Storage_32<Vec3>> hullFace = new();
				StaticArray<Vec3, Storage_32<Vec3>> boxFace = new();
				hull.GetSupportingFace(new SubShapeID(), direction, scale, transform, ref hullFace);
				box.GetSupportingFace(new SubShapeID(), direction, scale, transform, ref boxFace);

				// Faces should contain the same vertices
				CHECK(hullFace.Count == 4);
				CHECK(hullFace.Count == boxFace.Count);
				foreach (Vec3 v in hullFace)
				{
					bool found = false;
					foreach (Vec3 v2 in boxFace)
						if (v.IsClose(v2, 1.0e-8f))
						{
							found = true;
							break;
						}
					CHECK(found);
				}

				// Faces should have the same winding order
				Vec3 hullNormal = (hullFace[1] - hullFace[0]).Cross(hullFace[2] - hullFace[0]);
				Vec3 boxNormal = (boxFace[1] - boxFace[0]).Cross(boxFace[2] - boxFace[0]);
				CHECK(hullNormal.Dot(boxNormal) > 0.0f);
			}
	}

	[Fact]
	public void TestConvexHullShapeSubmergedVolume()
	{
		Vec3 halfExtent = new(1, 2, 3);
		ConvexHullShape hull = sCreateBoxHull(halfExtent, 0.0f);
		BoxShape box = new(halfExtent, 0.0f);
		Mat44 transform = Mat44.sRotationTranslation(Quat.sRotation(Vec3.sAxisZ(), 0.1f * JPH_PI), new Vec3(0, 1, 0));

		foreach (Vec3 scale in new Vec3[] { Vec3.sOne(), new(2, 3, 0.5f), new(-2, 3, 0.5f) })
			foreach (float surfaceHeight in new float[] { -10.0f, 0.0f, 1.0f, 2.0f, 10.0f })
			{
				Plane surface = Plane.sFromPointAndNormal(new Vec3(0, surfaceHeight, 0), Vec3.sAxisY());

				float hullTotalVolume, hullSubmergedVolume;
				Vec3 hullCenterOfBuoyancy;
				hull.GetSubmergedVolume(transform, scale, surface, out hullTotalVolume, out hullSubmergedVolume, out hullCenterOfBuoyancy
#if JPH_DEBUG_RENDERER
					, RVec3.sZero()
#endif
					);

				float boxTotalVolume, boxSubmergedVolume;
				Vec3 boxCenterOfBuoyancy;
				box.GetSubmergedVolume(transform, scale, surface, out boxTotalVolume, out boxSubmergedVolume, out boxCenterOfBuoyancy
#if JPH_DEBUG_RENDERER
					, RVec3.sZero()
#endif
					);

				CHECK_APPROX_EQUAL(hullTotalVolume, boxTotalVolume, 1.0e-5f * boxTotalVolume);
				CHECK_APPROX_EQUAL(hullSubmergedVolume, boxSubmergedVolume, 1.0e-5f * boxTotalVolume);
				if (boxSubmergedVolume > 0.0f)
					CHECK_APPROX_EQUAL(hullCenterOfBuoyancy, boxCenterOfBuoyancy, 1.0e-3f);
			}
	}

	[Fact]
	public void TestConvexHullShapeFlatRayCast()
	{
		// Create a flat hull in the XZ plane
		List<Vec3> points = [new Vec3(-1, 0, -1), new Vec3(1, 0, -1), new Vec3(1, 0, 1), new Vec3(-1, 0, 1)];
		ConvexHullShapeSettings settings = new(points, 0.0f);
		Result<Shape> result = settings.Create();
		CHECK(result.IsValid());
		ConvexHullShape hull = (ConvexHullShape)result.Get();
		CHECK(hull.GetNumFaces() == 2);

		// Hit from above and below
		foreach (float y in new float[] { 1.0f, -1.0f })
			foreach (Vec3 xz in new Vec3[] { new(0, 0, 0), new(0.9f, 0, 0), new(-0.9f, 0, 0), new(0, 0, 0.9f), new(0, 0, -0.9f), new(0.9f, 0, 0.9f), new(-0.9f, 0, -0.9f) })
			{
				RayCastResult hit = new();
				CHECK(hull.CastRay(new RayCast(xz + new Vec3(0, y, 0), new Vec3(0, -2.0f * y, 0)), new SubShapeIDCreator(), ref hit));
				CHECK_APPROX_EQUAL(hit.mFraction, 0.5f);
			}

		// Miss because the ray is outside of the polygon
		foreach (Vec3 xz in new Vec3[] { new(1.1f, 0, 0), new(-1.1f, 0, 0), new(0, 0, 1.1f), new(0, 0, -1.1f), new(1.1f, 0, 1.1f), new(-1.1f, 0, -1.1f) })
		{
			RayCastResult hit = new();
			CHECK(!hull.CastRay(new RayCast(xz + new Vec3(0, 1, 0), new Vec3(0, -2, 0)), new SubShapeIDCreator(), ref hit));
		}

		// Miss because the ray doesn't reach the plane
		{
			RayCastResult hit = new();
			CHECK(!hull.CastRay(new RayCast(new Vec3(0, 1, 0), new Vec3(0, -0.5f, 0)), new SubShapeIDCreator(), ref hit));
			CHECK(!hull.CastRay(new RayCast(new Vec3(0, 1, 0), new Vec3(0, 2, 0)), new SubShapeIDCreator(), ref hit));
		}

		// Miss because the ray is parallel to the plane
		{
			RayCastResult hit = new();
			CHECK(!hull.CastRay(new RayCast(new Vec3(-2, 0, 0), new Vec3(4, 0, 0)), new SubShapeIDCreator(), ref hit));
		}
	}

	[Fact]
	public void TestConvexHullShapeGetTriangles()
	{
		Vec3 halfExtent = new(1, 2, 3);
		foreach (ConvexHullShape hull in new ConvexHullShape[] { sCreateBoxHull(halfExtent, 0.0f), sCreateSphereHull(2.0f) })
		{
			Shape.Stats stats = hull.GetStats();
			CHECK(stats.mSizeBytes > (size_t)Unsafe.SizeOf<ConvexHullShape>());

			foreach (Vec3 scale in new Vec3[] { Vec3.sOne(), new(2, 3, 0.5f), new(-2, 3, 0.5f) })
			{
				Vec3 position = new(1, 2, 3);
				Quat rotation = Quat.sRotation(Vec3.sAxisY(), 0.1f * JPH_PI);

				Shape.GetTrianglesContext context = new();
				hull.GetTrianglesStart(ref context, AABox.sBiggest(), position, rotation, scale);

				uint totalTriangles = 0;
				float totalArea = 0.0f;
				int maxTriangles = Shape.cGetTrianglesMinTrianglesRequested;
				Span<Float3> vertices = stackalloc Float3[maxTriangles * 3];
				for (;;)
				{
					PhysicsMaterial[] materials = new PhysicsMaterial[maxTriangles];
					int count = hull.GetTrianglesNext(ref context, maxTriangles, vertices, materials);
					if (count == 0)
						break;
					CHECK(count <= maxTriangles);

					for (int t = 0; t < count; ++t)
					{
						CHECK(materials[t] == PhysicsMaterial.sDefault);

						// Check that the triangle is facing outwards
						Vec3 v1 = new(vertices[3 * t]), v2 = new(vertices[3 * t + 1]), v3 = new(vertices[3 * t + 2]);
						Vec3 normal = (v2 - v1).Cross(v3 - v1);
						CHECK(normal.Dot((v1 + v2 + v3) / 3.0f - position) > 0.0f);
						totalArea += 0.5f * normal.Length();
					}
					totalTriangles += (uint)count;
				}

				// Check that we got all triangles
				CHECK(totalTriangles == stats.mNumTriangles);

				// Compare the area against the box area
				if (hull.GetNumPoints() == 8)
				{
					Vec3 size = 2.0f * scale.Abs() * halfExtent;
					float expectedArea = 2.0f * (size.GetX() * size.GetY() + size.GetY() * size.GetZ() + size.GetZ() * size.GetX());
					CHECK_APPROX_EQUAL(totalArea, expectedArea, 1.0e-3f * expectedArea);
				}
			}
		}
	}

	[Fact]
	public void TestConvexHullShapeGetPartialTriangles()
	{
		Vec3 halfExtent = new(1, 2, 3);
		for (int numPoints = 3; numPoints < ConvexHullShape.cMaxPointsInHull; ++numPoints)
		{
			// Create a simple disc with num_point vertices
			List<Vec3> points = new();
			for (int i = 0; i < numPoints; ++i)
			{
				float angle = (float)i / numPoints * 2.0f * JPH_PI;
				points.Add(new Vec3(Sin(angle), 0, Cos(angle)));
			}
			ConvexHullShapeSettings settings = new(points);
			settings.mHullTolerance = 0; // Ensure we get all points
			Result<Shape> result = settings.Create();
			CHECK(result.IsValid());
			ConvexHullShape hull = (ConvexHullShape)result.Get();

			// Check basic properties of the hull, we expect that all points made it in the final hull
			Shape.Stats stats = hull.GetStats();
			int trianglesPerFace = numPoints - 2;
			int numTriangles = 2 * trianglesPerFace;
			CHECK(stats.mNumTriangles == numTriangles);
			CHECK(hull.GetNumFaces() == 2);
			CHECK(hull.GetNumPoints() == numPoints);
			for (uint i = 0; i < hull.GetNumFaces(); ++i)
				CHECK(hull.GetNumVerticesInFace(i) == numPoints);

			// Try various batch sizes to see if we can correctly collect partial faces
			List<Float3> vertices = new();
			int maxTrianglesToTest = numTriangles + 8;
			vertices.Resize(3 * maxTrianglesToTest);
			foreach (int trianglesPerBatch in new int[] { Shape.cGetTrianglesMinTrianglesRequested, Shape.cGetTrianglesMinTrianglesRequested + 1, trianglesPerFace - 1, trianglesPerFace, trianglesPerFace + 1, numTriangles - 1, numTriangles, numTriangles + 1 })
				if (trianglesPerBatch >= Shape.cGetTrianglesMinTrianglesRequested)
				{
					Shape.GetTrianglesContext context = new();
					hull.GetTrianglesStart(ref context, AABox.sBiggest(), Vec3.sZero(), Quat.sIdentity(), Vec3.sOne());

					// Loop until we have all triangles
					uint totalTriangles = 0;
					for (;;)
					{
						int count = hull.GetTrianglesNext(ref context, trianglesPerBatch, CollectionsMarshal.AsSpan(vertices));
						CHECK(count <= trianglesPerBatch);
						if (count == 0)
							break;
						totalTriangles += (uint)count;
					}

					// Check that we got all triangles
					CHECK(totalTriangles == numTriangles);
				}
		}
	}

	private const uint TestConvexHullShapeSaveRestore_cMaxVertices = 256;

	[Fact]
	public void TestConvexHullShapeSaveRestore()
	{
		ConvexHullShape hull = sCreateSphereHull(2.0f);

		MemoryStream data = new();

		// Write the shape
		StreamOutWrapper streamOut = new(data);
		hull.SaveBinaryState(streamOut);

		// Read it back
		data.Position = 0;
		StreamInWrapper streamIn = new(data);
		Result<Shape> result = Shape.sRestoreFromBinaryState(streamIn);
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
		Span<uint> v1 = stackalloc uint[(int)TestConvexHullShapeSaveRestore_cMaxVertices];
		Span<uint> v2 = stackalloc uint[(int)TestConvexHullShapeSaveRestore_cMaxVertices];
		for (uint f = 0; f < hull.GetNumFaces(); ++f)
		{
			CHECK(restored.GetPlanes()[(int)f].GetNormal() == hull.GetPlanes()[(int)f].GetNormal());
			CHECK(restored.GetPlanes()[(int)f].GetConstant() == hull.GetPlanes()[(int)f].GetConstant());
			uint numVertices = hull.GetNumVerticesInFace(f);
			CHECK(restored.GetNumVerticesInFace(f) == numVertices);
			CHECK(numVertices <= TestConvexHullShapeSaveRestore_cMaxVertices);
			hull.GetFaceVertices(f, TestConvexHullShapeSaveRestore_cMaxVertices, v1);
			restored.GetFaceVertices(f, TestConvexHullShapeSaveRestore_cMaxVertices, v2);
			for (uint v = 0; v < numVertices; ++v)
				CHECK(v1[(int)v] == v2[(int)v]);
		}
	}
}
