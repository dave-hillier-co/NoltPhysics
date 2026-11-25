// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Enable to trace accuracy of EPA algorithm
//#define EPA_TESTS_TRACE(...) printf(__VA_ARGS__)

public class EPATests
{
	/// <summary>
	/// Helper function to return the angle between two vectors in degrees
	/// </summary>
	private static float AngleBetweenVectors(Vec3Arg inV1, Vec3Arg inV2)
	{
		float dot = inV1.Dot(inV2);
		float len = inV1.Length() * inV2.Length();
		return RadiansToDegrees(ACos(dot / len));
	}

	/// <summary>
	/// Test box versus sphere and compare analytical solution with that of the EPA algorithm
	/// @return If a collision was detected
	/// </summary>
	private static bool CollideBoxSphere(Mat44Arg inMatrix, in AABox inBox, in Sphere inSphere)
	{
		TransformedConvexObject<AABox> transformed_box = new TransformedConvexObject<AABox>(inMatrix, inBox);
		TransformedConvexObject<Sphere> transformed_sphere = new TransformedConvexObject<Sphere>(inMatrix, inSphere);

		// Use EPA algorithm. Don't use convex radius to avoid EPA being skipped because the inner hulls are not touching.
		EPAPenetrationDepth epa = new EPAPenetrationDepth();
		Vec3 v1 = Vec3.sAxisX();
		Vec3 pa1;
		Vec3 pb1;
		bool intersect1 = epa.GetPenetrationDepth(ref transformed_box, ref transformed_box, 0.0f, ref transformed_sphere, ref transformed_sphere, 0.0f, 1.0e-2f, FLT_EPSILON, ref v1, out pa1, out pb1);

		// Analytical solution
		Vec3 pa2 = inBox.GetClosestPoint(inSphere.GetCenter());
		Vec3 v2 = inSphere.GetCenter() - pa2;
		bool intersect2 = v2.LengthSq() <= Square(inSphere.GetRadius());

		CHECK(intersect1 == intersect2);
		if (intersect1 && intersect2)
		{
			// Analytical solution of contact on B
			Vec3 pb2 = inSphere.GetCenter() - inSphere.GetRadius() * v2.NormalizedOr(Vec3.sZero());

			// Transform analytical solution
			v2 = inMatrix.Multiply3x3(v2);
			pa2 = inMatrix * pa2;
			pb2 = inMatrix * pb2;

			// Check angle between v1 and v2
			float angle = AngleBetweenVectors(v1, v2);
			CHECK(angle < 0.1f);

			// Check delta between contact on A
			Vec3 dpa = pa2 - pa1;
			CHECK(dpa.Length() < 9.0e-4f);

			// Check delta between contact on B
			Vec3 dpb = pb2 - pb1;
			CHECK(dpb.Length() < 9.0e-4f);
		}

		return intersect1;
	}

	/// <summary>
	/// Test multiple boxes against spheres and transform both with inMatrix
	/// </summary>
	private static void CollideBoxesWithSpheres(Mat44Arg inMatrix)
	{
		{
			// Sphere just missing face of box
			AABox box = new AABox(new Vec3(-2, -3, -4), new Vec3(2, 3, 4));
			Sphere sphere = new Sphere(new Vec3(4, 0, 0), 1.99f);
			CHECK(!CollideBoxSphere(inMatrix, box, sphere));
		}

		{
			// Sphere just touching face of box
			AABox box = new AABox(new Vec3(-2, -3, -4), new Vec3(2, 3, 4));
			Sphere sphere = new Sphere(new Vec3(4, 0, 0), 2.01f);
			CHECK(CollideBoxSphere(inMatrix, box, sphere));
		}

		{
			// Sphere deeply penetrating box on face
			AABox box = new AABox(new Vec3(-2, -3, -4), new Vec3(2, 3, 4));
			Sphere sphere = new Sphere(new Vec3(3, 0, 0), 2);
			CHECK(CollideBoxSphere(inMatrix, box, sphere));
		}

		{
			// Sphere just missing box on edge
			AABox box = new AABox(new Vec3(1, 1, -2), new Vec3(2, 2, 2));
			Sphere sphere = new Sphere(new Vec3(4, 4, 0), Sqrt(8.0f) - 0.01f);
			CHECK(!CollideBoxSphere(inMatrix, box, sphere));
		}

		{
			// Sphere just penetrating box on edge
			AABox box = new AABox(new Vec3(1, 1, -2), new Vec3(2, 2, 2));
			Sphere sphere = new Sphere(new Vec3(4, 4, 0), Sqrt(8.0f) + 0.01f);
			CHECK(CollideBoxSphere(inMatrix, box, sphere));
		}

		{
			// Sphere just missing box on vertex
			AABox box = new AABox(new Vec3(1, 1, 1), new Vec3(2, 2, 2));
			Sphere sphere = new Sphere(new Vec3(4, 4, 4), Sqrt(12.0f) - 0.01f);
			CHECK(!CollideBoxSphere(inMatrix, box, sphere));
		}

		{
			// Sphere just penetrating box on vertex
			AABox box = new AABox(new Vec3(1, 1, 1), new Vec3(2, 2, 2));
			Sphere sphere = new Sphere(new Vec3(4, 4, 4), Sqrt(12.0f) + 0.01f);
			CHECK(CollideBoxSphere(inMatrix, box, sphere));
		}
	}

	[Fact]
	public void TestEPASphereBox()
	{
		// Test identity transform
		CollideBoxesWithSpheres(Mat44.sIdentity());

		// Test some random rotations/translations
		UnitTestRandom random = new UnitTestRandom();
		for (int i = 0; i < 10; ++i)
			CollideBoxesWithSpheres(Mat44.sRotationTranslation(Quat.sRandom(random), Vec3.sRandom(random)));
	}

	[Fact]
	public void TestEPASphereSphereOverlapping()
	{
		// Worst case: Two spheres exactly overlapping
		// In this case the Minkowski sum is a sphere which means the EPA algorithm will be building a convex hull of a full sphere and run out of triangles resulting in a pretty bad approximation
		Sphere sphere = new Sphere(new Vec3(1, 2, 3), 2.0f);
		EPAPenetrationDepth epa = new EPAPenetrationDepth();
		Vec3 v = Vec3.sAxisX();
		Vec3 pa;
		Vec3 pb;
		CHECK(epa.GetPenetrationDepth(ref sphere, ref sphere, 0.0f, ref sphere, ref sphere, 0.0f, 1.0e-4f, FLT_EPSILON, ref v, out pa, out pb));
		float delta_a = (pa - sphere.GetCenter()).Length() - sphere.GetRadius();
		CHECK(MathF.Abs(delta_a) < 0.07f);
		float delta_b = (pb - sphere.GetCenter()).Length() - sphere.GetRadius();
		CHECK(MathF.Abs(delta_b) < 0.07f);
		float delta_penetration = (pa - pb).Length() - 2.0f * sphere.GetRadius();
		CHECK(MathF.Abs(delta_penetration) < 0.14f);
		float angle = AngleBetweenVectors(v, pa - pb);
		CHECK(angle < 0.02f);
	}

	[Fact]
	public void TestEPASphereSphereNearOverlapping()
	{
		// Near worst case: Two spheres almost exactly overlapping
		// Still limited by amount of triangles in the hull but more precise
		Sphere sphere1 = new Sphere(new Vec3(1, 2, 3), 2.0f);
		Sphere sphere2 = new Sphere(new Vec3(1.1f, 2, 3), 1.8f);
		EPAPenetrationDepth epa = new EPAPenetrationDepth();
		Vec3 v = Vec3.sAxisX();
		Vec3 pa;
		Vec3 pb;
		CHECK(epa.GetPenetrationDepth(ref sphere1, ref sphere1, 0.0f, ref sphere2, ref sphere2, 0.0f, 1.0e-4f, FLT_EPSILON, ref v, out pa, out pb));
		float delta_a = (pa - sphere1.GetCenter()).Length() - sphere1.GetRadius();
		CHECK(MathF.Abs(delta_a) < 0.05f);
		float delta_b = (pb - sphere2.GetCenter()).Length() - sphere2.GetRadius();
		CHECK(MathF.Abs(delta_b) < 0.05f);
		float delta_penetration = (pa - pb).Length() - (sphere1.GetRadius() + sphere2.GetRadius() - (sphere1.GetCenter() - sphere2.GetCenter()).Length());
		CHECK(MathF.Abs(delta_penetration) < 0.06f);
		float angle = AngleBetweenVectors(v, pa - pb);
		CHECK(angle < 0.02f);
	}

	[Fact]
	public void TestEPACastSphereSphereMiss()
	{
		Sphere sphere = new Sphere(new Vec3(0, 0, 0), 1.0f);
		EPAPenetrationDepth epa = new EPAPenetrationDepth();
		float lambda = 1.0f + FLT_EPSILON;
		Vec3 invalid = new Vec3(-999, -999, -999);
		Vec3 pa = invalid;
		Vec3 pb = invalid;
		Vec3 normal = invalid;
		CHECK(!epa.CastShape(Mat44.sTranslation(new Vec3(-10, 2.1f, 0)), new Vec3(20, 0, 0), 1.0e-4f, 1.0e-4f, ref sphere, ref sphere, 0.0f, 0.0f, true, ref lambda, ref pa, ref pb, ref normal));
		CHECK(lambda == 1.0f + FLT_EPSILON); // Check input values didn't change
		CHECK(pa == invalid);
		CHECK(pb == invalid);
		CHECK(normal == invalid);
	}

	[Fact]
	public void TestEPACastSphereSphereInitialOverlap()
	{
		Sphere sphere = new Sphere(new Vec3(0, 0, 0), 1.0f);
		EPAPenetrationDepth epa = new EPAPenetrationDepth();
		float lambda = 1.0f + FLT_EPSILON;
		Vec3 invalid = new Vec3(-999, -999, -999);
		Vec3 pa = invalid;
		Vec3 pb = invalid;
		Vec3 normal = invalid;
		CHECK(epa.CastShape(Mat44.sTranslation(new Vec3(-1, 0, 0)), new Vec3(10, 0, 0), 1.0e-4f, 1.0e-4f, ref sphere, ref sphere, 0.0f, 0.0f, true, ref lambda, ref pa, ref pb, ref normal));
		CHECK(lambda == 0.0f);
		CHECK_APPROX_EQUAL(pa, Vec3.sZero(), 5.0e-3f);
		CHECK_APPROX_EQUAL(pb, new Vec3(-1, 0, 0), 5.0e-3f);
		CHECK_APPROX_EQUAL(normal.NormalizedOr(Vec3.sZero()), new Vec3(1, 0, 0), 1.0e-2f);
	}

	[Fact]
	public void TestEPACastSphereSphereHit()
	{
		Sphere sphere = new Sphere(new Vec3(0, 0, 0), 1.0f);
		EPAPenetrationDepth epa = new EPAPenetrationDepth();
		float lambda = 1.0f + FLT_EPSILON;
		Vec3 invalid = new Vec3(-999, -999, -999);
		Vec3 pa = invalid;
		Vec3 pb = invalid;
		Vec3 normal = invalid;
		CHECK(epa.CastShape(Mat44.sTranslation(new Vec3(-10, 0, 0)), new Vec3(20, 0, 0), 1.0e-4f, 1.0e-4f, ref sphere, ref sphere, 0.0f, 0.0f, true, ref lambda, ref pa, ref pb, ref normal));
		CHECK_APPROX_EQUAL(lambda, 8.0f / 20.0f);
		CHECK_APPROX_EQUAL(pa, new Vec3(-1, 0, 0));
		CHECK_APPROX_EQUAL(pb, new Vec3(-1, 0, 0));
		CHECK_APPROX_EQUAL(normal.NormalizedOr(Vec3.sZero()), new Vec3(1, 0, 0));
	}
}
