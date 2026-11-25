// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class GJKTests
{
	[Fact]
	public void TestGJKIntersectSphere()
	{
		GJKClosestPoint gjk = new GJKClosestPoint();

		// Sphere 1 is centered around the origin
		Sphere s1 = new Sphere(Vec3.sZero(), 1.0f);

		// Shere 2 is far away from s1
		Vec3 c2 = new Vec3(10.0f, 10.0f, 10.0f);
		Sphere s2 = new Sphere(c2, 1.0f);

		// Sphere 3 is exactly 2 away from s1
		float l = 2.0f / Sqrt(3.0f);
		Vec3 c3 = new Vec3(l, l, l);
		Sphere s3 = new Sphere(c3, 1.0f);

		{
			// Test sphere s1 and s2, they should not collide
			Vec3 v = Vec3.sZero();
			CHECK_FALSE(gjk.Intersects(ref s1, ref s2, 1.0e-4f, v));
		}

		{
			// Test sphere s1 and s3, they should touch exactly
			Vec3 v = Vec3.sZero();
			CHECK(gjk.Intersects(ref s1, ref s3, 1.0e-4f, v));
		}

		{
			// Test sphere s1 and s2, they should not collide, verify their closest points
			Vec3 pa, pb, v = Vec3.sZero();
			float d = Sqrt(gjk.GetClosestPoints(ref s1, ref s2, 1.0e-4f, cLargeFloat, v, pa, pb));
			CHECK_APPROX_EQUAL(c2.Length() - 2.0f, d, 1.0e-4f);
			CHECK_APPROX_EQUAL(c2.Normalized(), pa, 1.0e-4f);
			CHECK_APPROX_EQUAL(c2 - c2.Normalized(), pb, 1.0e-4f);
		}

		{
			// Test sphere s1 and s3, they should touch exactly, verify their closest points
			Vec3 pa, pb, v = Vec3.sZero();
			float d = Sqrt(gjk.GetClosestPoints(ref s1, ref s3, 1.0e-4f, cLargeFloat, v, pa, pb));
			CHECK_APPROX_EQUAL(0.0f, d, 1.0e-4f);
			CHECK_APPROX_EQUAL(c2.Normalized(), pa, 1.0e-4f);
			CHECK_APPROX_EQUAL(c2.Normalized(), pb, 1.0e-4f);
		}
	}

	// PORT-TODO(template): TestIntersect's callback parameters have no contract in the brief; delegates are used
	private static void TestIntersect<A, B>(
		Func<UnitTestRandom, A> inCreateFuncA,
		Func<UnitTestRandom, B> inCreateFuncB,
		Func<A, B, bool, float, bool> inCompareFunc)
		where A : ISupport, allows ref struct
		where B : ISupport, allows ref struct
	{
		UnitTestRandom random = new UnitTestRandom(12345);

		const int count = 10000;

		int hits = 0;

		GJKClosestPoint gjk = new GJKClosestPoint();

		for (int i = 0; i < count; ++i)
		{
			A shape1 = inCreateFuncA(random);
			B shape2 = inCreateFuncB(random);

			// Use GJK to test for intersection
			Vec3 v = Vec3.sZero();
			const float cTolerance = 1.0e-4f;
			bool result_gjk = gjk.Intersects(ref shape1, ref shape2, cTolerance, v);

			// Compare with reference function and increase tolerance a bit to account for floating point imprecision
			CHECK(inCompareFunc(shape1, shape2, result_gjk, 2.0f * cTolerance));

			if (result_gjk)
				++hits;
		}

		// Check that there were enough hits so that the test is representative
		float hit_rate = 100.0f * hits / count;
		CHECK(hit_rate > 30.0f);
		CHECK(hit_rate < 70.0f);
	}

	[Fact]
	public void TestGJKSphereVsSphereIntersect()
	{
		Func<UnitTestRandom, Sphere> sphere_creator = (UnitTestRandom inRandom) => {
				UniformRealDistribution<float> pos = new UniformRealDistribution<float>(-2.0f, 2.0f);
				UniformRealDistribution<float> rad = new UniformRealDistribution<float>(0.5f, 2.0f);
				return new Sphere(new Vec3(pos.Invoke(inRandom), pos.Invoke(inRandom), pos.Invoke(inRandom)), rad.Invoke(inRandom));
			};

		TestIntersect<Sphere, Sphere>(
			sphere_creator,
			sphere_creator,
			(Sphere inSphereA, Sphere inSphereB, bool inIsIntersecting, float inTolerance) => {

				// Test without and with tolerance if the results are equal
				return inSphereA.Overlaps(inSphereB) == inIsIntersecting
					|| new Sphere(inSphereA.GetCenter(), inSphereA.GetRadius() + inTolerance).Overlaps(inSphereB) == inIsIntersecting;
			});
	}

	[Fact]
	public void TestGJKSphereVsBoxIntersect()
	{
		Func<UnitTestRandom, Sphere> sphere_creator = (UnitTestRandom inRandom) => {
				UniformRealDistribution<float> pos = new UniformRealDistribution<float>(-2.0f, 2.0f);
				UniformRealDistribution<float> rad = new UniformRealDistribution<float>(0.5f, 2.0f);
				return new Sphere(new Vec3(pos.Invoke(inRandom), pos.Invoke(inRandom), pos.Invoke(inRandom)), rad.Invoke(inRandom));
			};

		Func<UnitTestRandom, AABox> box_creator = (UnitTestRandom inRandom) => {
				UniformRealDistribution<float> pos = new UniformRealDistribution<float>(-2.0f, 2.0f);
				Vec3 p1 = new Vec3(pos.Invoke(inRandom), pos.Invoke(inRandom), pos.Invoke(inRandom));
				Vec3 p2 = new Vec3(pos.Invoke(inRandom), pos.Invoke(inRandom), pos.Invoke(inRandom));
				return AABox.sFromTwoPoints(p1, p2);
			};

		TestIntersect<Sphere, AABox>(
			sphere_creator,
			box_creator,
			(Sphere inSphereA, AABox inBoxB, bool inIsIntersecting, float inTolerance) => {

				// Test without and with tolerance if the results are equal
				return inSphereA.Overlaps(inBoxB) == inIsIntersecting
					|| new Sphere(inSphereA.GetCenter(), inSphereA.GetRadius() + inTolerance).Overlaps(inBoxB) == inIsIntersecting;
			});
	}

	// PORT-TODO(template): TestRay's callback parameter has no contract in the brief; a delegate is used
	private static void TestRay<A, Context>(in A inA, in Context inContext, Func<Context, Vec3Arg, Vec3Arg, float> inCompareFunc)
		where A : ISupport, allows ref struct
	{
		UnitTestRandom random = new UnitTestRandom(12345);
		UniformRealDistribution<float> random_scale = new UniformRealDistribution<float>(-2.0f, 2.0f);

		const int count = 1000;

		for (int i = 0; i < count; ++i)
		{
			Vec3 from = new Vec3(random_scale.Invoke(random), random_scale.Invoke(random), random_scale.Invoke(random));
			Vec3 to = new Vec3(random_scale.Invoke(random), random_scale.Invoke(random), random_scale.Invoke(random));
			Vec3 direction = to - from;

			// Use GJK to cast a ray
			float fraction1 = 1.0f + FLT_EPSILON;
			GJKClosestPoint gjk = new GJKClosestPoint();
			// PORT-TODO(readonly): inA is an in parameter and CastRay takes its A by ref
			if (!gjk.CastRay(from, direction, 1.0e-4f, inA, fraction1))
				fraction1 = FLT_MAX;

			// Use the comparison function
			float fraction2 = inCompareFunc(inContext, from, direction);

			// The comparison functions work with infinite rays, so a fraction > 1 means a miss
			if (fraction2 > 1.0f)
				fraction2 = FLT_MAX;

			CHECK_APPROX_EQUAL(fraction1, fraction2, 0.01f);
		}
	}

	[Fact]
	public void TestGJKRaySphere()
	{
		Sphere sphere = new Sphere(new Vec3(0.1f, 0.2f, 0.3f), 1.1f);
		TestRay<Sphere, Sphere>(sphere, sphere, (Sphere inSphere, Vec3Arg inRayOrigin, Vec3Arg inRayDirection) => {
			return RaySphere(inRayOrigin, inRayDirection, inSphere.GetCenter(), inSphere.GetRadius());
		});
	}

	[Fact]
	public void TestGJKRaySphereShape()
	{
		SphereShape sphere_shape = new SphereShape(1.1f);
		ConvexShape.SupportBuffer buffer = new ConvexShape.SupportBuffer();
		ConvexShape.Support support = sphere_shape.GetSupportFunction(ConvexShape.ESupportMode.IncludeConvexRadius, buffer, Vec3.sOne());
		TestRay<ConvexShape.Support, SphereShape>(support, sphere_shape, (SphereShape inSphere, Vec3Arg inRayOrigin, Vec3Arg inRayDirection) => {
			return RaySphere(inRayOrigin, inRayDirection, Vec3.sZero(), inSphere.GetRadius());
		});
	}

	[Fact]
	public void TestGJKRayBox()
	{
		AABox box = new AABox(new Vec3(-0.9f, -1.0f, -1.1f), new Vec3(0.8f, 0.9f, 1.0f));
		TestRay<AABox, AABox>(box, box, (AABox inBox, Vec3Arg inRayOrigin, Vec3Arg inRayDirection) => {
			float fraction = RayAABox(inRayOrigin, new RayInvDirection(inRayDirection), inBox.mMin, inBox.mMax);
			return (fraction < 0.0f ? 0.0f : fraction);
		});
	}

	[Fact]
	public void TestGJKRayBoxShape()
	{
		BoxShape box_shape = new BoxShape(new Vec3(0.9f, 1.0f, 1.1f), 0.0f);
		ConvexShape.SupportBuffer buffer = new ConvexShape.SupportBuffer();
		ConvexShape.Support support = box_shape.GetSupportFunction(ConvexShape.ESupportMode.IncludeConvexRadius, buffer, Vec3.sOne());
		TestRay<ConvexShape.Support, BoxShape>(support, box_shape, (BoxShape inBox, Vec3Arg inRayOrigin, Vec3Arg inRayDirection) => {
			float fraction = RayAABox(inRayOrigin, new RayInvDirection(inRayDirection), -inBox.GetHalfExtent(), inBox.GetHalfExtent());
			return (fraction < 0.0f ? 0.0f : fraction);
		});
	}

	[Fact]
	public void TestGJKRayCapsuleShape()
	{
		CapsuleShape capsule_shape = new CapsuleShape(1.1f, 0.6f);
		ConvexShape.SupportBuffer buffer = new ConvexShape.SupportBuffer();
		ConvexShape.Support support = capsule_shape.GetSupportFunction(ConvexShape.ESupportMode.IncludeConvexRadius, buffer, Vec3.sOne());
		TestRay<ConvexShape.Support, CapsuleShape>(support, capsule_shape, (CapsuleShape inCapsule, Vec3Arg inRayOrigin, Vec3Arg inRayDirection) => {
			return RayCapsule(inRayOrigin, inRayDirection, inCapsule.GetHalfHeightOfCylinder(), inCapsule.GetRadius());
		});
	}

	[Fact]
	public void TestGJKRayCylinderShape()
	{
		CylinderShape cylinder_shape = new CylinderShape(1.5f, 0.6f, 0.0f);
		ConvexShape.SupportBuffer buffer = new ConvexShape.SupportBuffer();
		ConvexShape.Support support = cylinder_shape.GetSupportFunction(ConvexShape.ESupportMode.IncludeConvexRadius, buffer, Vec3.sOne());
		TestRay<ConvexShape.Support, CylinderShape>(support, cylinder_shape, (CylinderShape inCylinder, Vec3Arg inRayOrigin, Vec3Arg inRayDirection) => {
			return RayCylinder(inRayOrigin, inRayDirection, inCylinder.GetHalfHeight(), inCylinder.GetRadius());
		});
	}

	[Fact]
	public void TestGJKRayTriangle()
	{
		TriangleConvexSupport triangle = new TriangleConvexSupport(new Vec3(0.1f, 0.9f, 0.3f), new Vec3(-0.9f, -0.5f, 0.2f), new Vec3(0.7f, -0.3f, -0.1f));
		TestRay<TriangleConvexSupport, TriangleConvexSupport>(triangle, triangle, (TriangleConvexSupport inTriangle, Vec3Arg inRayOrigin, Vec3Arg inRayDirection) => {
			return RayTriangle(inRayOrigin, inRayDirection, inTriangle.mV1, inTriangle.mV2, inTriangle.mV3);
		});
	}
}
