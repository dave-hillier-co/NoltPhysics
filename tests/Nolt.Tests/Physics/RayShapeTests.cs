// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class RayShapeTests
{
	// Function that does the actual ray cast test, inExpectedFraction1/2 should be FLT_MAX if no hit expected
	// using TestFunction = function<void(const RayCast &inRay, float inExpectedFraction1, float inExpectedFraction2)>;

	// Test ray against inShape with lines going through inHitA and inHitB (which should be surface positions of the shape)
	private static void TestRayHelperInternal(Vec3Arg hitA, Vec3Arg hitB, Action<RayCast, float, float> testFunction)
	{
		// Determine points before and after the surface on both sides
		Vec3 delta = hitB - hitA;
		Vec3 l1 = hitA - 2.0f * delta;
		Vec3 l2 = hitA - 0.1f * delta;
		Vec3 i1 = hitA + 0.1f * delta;
		Vec3 i2 = hitB - 0.1f * delta;
		Vec3 r1 = hitB + 0.1f * delta;
		Vec3 r2 = hitB + 2.0f * delta;

		// -O---->-|--------|--------
		testFunction(new RayCast(l1, l2 - l1), FLT_MAX, FLT_MAX);

		// -----O>-|--------|--------
		testFunction(new RayCast(l2, Vec3.sZero()), FLT_MAX, FLT_MAX);

		// ------O-|->------|--------
		testFunction(new RayCast(l2, i1 - l2), 0.5f, FLT_MAX);

		// ------O-|--------|->------
		testFunction(new RayCast(l2, r1 - l2), 0.1f / 1.2f, 1.1f / 1.2f);

		// --------|-----O>-|--------
		testFunction(new RayCast(i2, Vec3.sZero()), 0.0f, FLT_MAX);

		// --------|------O-|->------
		testFunction(new RayCast(i2, r1 - i2), 0.0f, 0.5f);

		// --------|--------|-O---->-
		testFunction(new RayCast(r1, r2 - l1), FLT_MAX, FLT_MAX);
	}

	private static void TestRayHelper(Shape shape, Vec3Arg hitA, Vec3Arg hitB)
	{
		//////////////////////////////////////////////////////////////////////////////////////////////////
		// Test function that directly tests against a shape
		//////////////////////////////////////////////////////////////////////////////////////////////////
		Action<RayCast, float, float> TestShapeRay = (RayCast inRay, float expectedFraction1, float expectedFraction2) =>
		{
			// CastRay works relative to center of mass, so transform the ray
			RayCast ray = inRay;
			ray.mOrigin -= shape.GetCenterOfMass();

			RayCastResult hit = new();
			SubShapeIDCreator id_creator = new();
			if (expectedFraction1 != FLT_MAX)
			{
				CHECK(shape.CastRay(ray, id_creator, ref hit));
				CHECK_APPROX_EQUAL(hit.mFraction, expectedFraction1, 1.0e-5f);
			}
			else
			{
				CHECK_FALSE(shape.CastRay(ray, id_creator, ref hit));
			}
		};

		// Test normal ray
		TestRayHelperInternal(hitA, hitB, TestShapeRay);

		// Test inverse ray
		TestRayHelperInternal(hitB, hitA, TestShapeRay);


		//////////////////////////////////////////////////////////////////////////////////////////////////
		// Test function that directly tests against a shape allowing multiple hits but no back facing hits, treating convex objects as solids
		//////////////////////////////////////////////////////////////////////////////////////////////////
		Action<RayCast, float, float> TestShapeRayMultiHitIgnoreBackFace = (RayCast inRay, float expectedFraction1, float expectedFraction2) =>
		{
			// CastRay works relative to center of mass, so transform the ray
			RayCast ray = inRay;
			ray.mOrigin -= shape.GetCenterOfMass();

			// Ray cast settings
			RayCastSettings settings = new();
			settings.SetBackFaceMode(EBackFaceMode.IgnoreBackFaces);
			settings.mTreatConvexAsSolid = true;

			AllHitCollisionCollector<RayCastResult, CollisionCollectorTraitsCastRay> collector = new();
			SubShapeIDCreator id_creator = new();
			shape.CastRay(ray, settings, id_creator, collector);

			if (expectedFraction1 != FLT_MAX)
			{
				CHECK(collector.mHits.Count == 1);
				CHECK_APPROX_EQUAL(collector.mHits[0].mFraction, expectedFraction1, 1.0e-5f);
			}
			else
			{
				CHECK(collector.mHits.Count == 0);
			}
		};

		// Test normal ray
		TestRayHelperInternal(hitA, hitB, TestShapeRayMultiHitIgnoreBackFace);

		// Test inverse ray
		TestRayHelperInternal(hitB, hitA, TestShapeRayMultiHitIgnoreBackFace);


		//////////////////////////////////////////////////////////////////////////////////////////////////
		// Test function that directly tests against a shape allowing multiple hits and back facing hits, treating convex objects as solids
		//////////////////////////////////////////////////////////////////////////////////////////////////
		Action<RayCast, float, float> TestShapeRayMultiHitWithBackFace = (RayCast inRay, float expectedFraction1, float expectedFraction2) =>
		{
			// CastRay works relative to center of mass, so transform the ray
			RayCast ray = inRay;
			ray.mOrigin -= shape.GetCenterOfMass();

			// Ray cast settings
			RayCastSettings settings = new();
			settings.SetBackFaceMode(EBackFaceMode.CollideWithBackFaces);
			settings.mTreatConvexAsSolid = true;

			AllHitCollisionCollector<RayCastResult, CollisionCollectorTraitsCastRay> collector = new();
			SubShapeIDCreator id_creator = new();
			shape.CastRay(ray, settings, id_creator, collector);

			if (expectedFraction1 != FLT_MAX)
			{
				CHECK(collector.mHits.Count >= 1);
				CHECK_APPROX_EQUAL(collector.mHits[0].mFraction, expectedFraction1, 1.0e-5f);
			}
			else
			{
				JPH.Assert(expectedFraction2 == FLT_MAX);
				CHECK(collector.mHits.Count == 0);
			}

			if (expectedFraction2 != FLT_MAX)
			{
				CHECK(collector.mHits.Count >= 2);
				CHECK_APPROX_EQUAL(collector.mHits[1].mFraction, expectedFraction2, 1.0e-5f);
			}
			else
			{
				CHECK(collector.mHits.Count < 2);
			}
		};

		// Test normal ray
		TestRayHelperInternal(hitA, hitB, TestShapeRayMultiHitWithBackFace);

		// Test inverse ray
		TestRayHelperInternal(hitB, hitA, TestShapeRayMultiHitWithBackFace);


		//////////////////////////////////////////////////////////////////////////////////////////////////
		// Test function that directly tests against a shape allowing multiple hits but no back facing hits, treating convex object as non-solids
		//////////////////////////////////////////////////////////////////////////////////////////////////
		Action<RayCast, float, float> TestShapeRayMultiHitIgnoreBackFaceNonSolid = (RayCast inRay, float expectedFraction1, float expectedFraction2) =>
		{
			// CastRay works relative to center of mass, so transform the ray
			RayCast ray = inRay;
			ray.mOrigin -= shape.GetCenterOfMass();

			// Ray cast settings
			RayCastSettings settings = new();
			settings.SetBackFaceMode(EBackFaceMode.IgnoreBackFaces);
			settings.mTreatConvexAsSolid = false;

			AllHitCollisionCollector<RayCastResult, CollisionCollectorTraitsCastRay> collector = new();
			SubShapeIDCreator id_creator = new();
			shape.CastRay(ray, settings, id_creator, collector);

			// A fraction of 0 means that the ray starts in solid, we treat this as a non-hit
			if (expectedFraction1 != 0.0f && expectedFraction1 != FLT_MAX)
			{
				CHECK(collector.mHits.Count == 1);
				CHECK_APPROX_EQUAL(collector.mHits[0].mFraction, expectedFraction1, 1.0e-5f);
			}
			else
			{
				CHECK(collector.mHits.Count == 0);
			}
		};

		// Test normal ray
		TestRayHelperInternal(hitA, hitB, TestShapeRayMultiHitIgnoreBackFaceNonSolid);

		// Test inverse ray
		TestRayHelperInternal(hitB, hitA, TestShapeRayMultiHitIgnoreBackFaceNonSolid);


		//////////////////////////////////////////////////////////////////////////////////////////////////
		// Test function that directly tests against a shape allowing multiple hits and back facing hits, treating convex object as non-solids
		//////////////////////////////////////////////////////////////////////////////////////////////////
		Action<RayCast, float, float> TestShapeRayMultiHitWithBackFaceNonSolid = (RayCast inRay, float expectedFraction1, float expectedFraction2) =>
		{
			// CastRay works relative to center of mass, so transform the ray
			RayCast ray = inRay;
			ray.mOrigin -= shape.GetCenterOfMass();

			// Ray cast settings
			RayCastSettings settings = new();
			settings.SetBackFaceMode(EBackFaceMode.CollideWithBackFaces);
			settings.mTreatConvexAsSolid = false;

			AllHitCollisionCollector<RayCastResult, CollisionCollectorTraitsCastRay> collector = new();
			SubShapeIDCreator id_creator = new();
			shape.CastRay(ray, settings, id_creator, collector);

			// A fraction of 0 means that the ray starts in solid, we treat this as a non-hit
			if (expectedFraction1 == 0.0f)
			{
				expectedFraction1 = expectedFraction2;
				expectedFraction2 = FLT_MAX;
			}

			if (expectedFraction1 != FLT_MAX)
			{
				CHECK(collector.mHits.Count >= 1);
				CHECK_APPROX_EQUAL(collector.mHits[0].mFraction, expectedFraction1, 1.0e-5f);
			}
			else
			{
				JPH.Assert(expectedFraction2 == FLT_MAX);
				CHECK(collector.mHits.Count == 0);
			}

			if (expectedFraction2 != FLT_MAX)
			{
				CHECK(collector.mHits.Count >= 2);
				CHECK_APPROX_EQUAL(collector.mHits[1].mFraction, expectedFraction2, 1.0e-5f);
			}
			else
			{
				CHECK(collector.mHits.Count < 2);
			}
		};

		// Test normal ray
		TestRayHelperInternal(hitA, hitB, TestShapeRayMultiHitWithBackFaceNonSolid);

		// Test inverse ray
		TestRayHelperInternal(hitB, hitA, TestShapeRayMultiHitWithBackFaceNonSolid);


		//////////////////////////////////////////////////////////////////////////////////////////////////
		// Insert the shape into the world
		//////////////////////////////////////////////////////////////////////////////////////////////////

		// A non-zero test position for the shape
		Vec3 cShapePosition = new(2, 3, 4);
		Quat cShapeRotation = Quat.sRotation(Vec3.sAxisX(), 0.25f * JPH_PI);
		Mat44 cShapeMatrix = Mat44.sRotationTranslation(cShapeRotation, cShapePosition);

		// Make the shape part of a body and insert it into the physics system
		BPLayerInterfaceImpl broad_phase_layer_interface = new();
		ObjectVsBroadPhaseLayerFilter object_vs_broadphase_layer_filter = new();
		ObjectLayerPairFilter object_vs_object_layer_filter = new();
		PhysicsSystem system = new();
		system.Init(1, 0, 4, 4, broad_phase_layer_interface, object_vs_broadphase_layer_filter, object_vs_object_layer_filter);
		system.GetBodyInterface().CreateAndAddBody(new BodyCreationSettings(shape, (RVec3)cShapePosition, cShapeRotation, EMotionType.Static, 0), EActivation.DontActivate);


		//////////////////////////////////////////////////////////////////////////////////////////////////
		// Test a ray against a shape through a physics system
		//////////////////////////////////////////////////////////////////////////////////////////////////
		Action<RayCast, float, float> TestSystemRay = (RayCast inRay, float expectedFraction1, float expectedFraction2) =>
		{
			// inRay is relative to shape, transform it into world space
			RayCast ray = inRay.Transformed(cShapeMatrix);

			RayCastResult hit = new();
			if (expectedFraction1 != FLT_MAX)
			{
				CHECK(system.GetNarrowPhaseQuery().CastRay(new RRayCast(ray), ref hit));
				CHECK_APPROX_EQUAL(hit.mFraction, expectedFraction1, 2.5e-5f);
			}
			else
			{
				CHECK_FALSE(system.GetNarrowPhaseQuery().CastRay(new RRayCast(ray), ref hit));
			}
		};

		// Test normal ray
		TestRayHelperInternal(hitA, hitB, TestSystemRay);

		// Test inverse ray
		TestRayHelperInternal(hitB, hitA, TestSystemRay);


		//////////////////////////////////////////////////////////////////////////////////////////////////
		// Test a ray against a shape through a physics system allowing multiple hits but no back facing hits
		//////////////////////////////////////////////////////////////////////////////////////////////////
		Action<RayCast, float, float> TestSystemRayMultiHitIgnoreBackFace = (RayCast inRay, float expectedFraction1, float expectedFraction2) =>
		{
			// inRay is relative to shape, transform it into world space
			RayCast ray = inRay.Transformed(cShapeMatrix);

			// Ray cast settings
			RayCastSettings settings = new();
			settings.SetBackFaceMode(EBackFaceMode.IgnoreBackFaces);
			settings.mTreatConvexAsSolid = true;

			AllHitCollisionCollector<RayCastResult, CollisionCollectorTraitsCastRay> collector = new();
			system.GetNarrowPhaseQuery().CastRay(new RRayCast(ray), settings, collector);

			if (expectedFraction1 != FLT_MAX)
			{
				CHECK(collector.mHits.Count == 1);
				CHECK_APPROX_EQUAL(collector.mHits[0].mFraction, expectedFraction1, 2.5e-5f);
			}
			else
			{
				CHECK(collector.mHits.Count == 0);
			}
		};

		// Test normal ray
		TestRayHelperInternal(hitA, hitB, TestSystemRayMultiHitIgnoreBackFace);

		// Test inverse ray
		TestRayHelperInternal(hitB, hitA, TestSystemRayMultiHitIgnoreBackFace);


		//////////////////////////////////////////////////////////////////////////////////////////////////
		// Test a ray against a shape through a physics system allowing multiple hits and back facing hits
		//////////////////////////////////////////////////////////////////////////////////////////////////
		Action<RayCast, float, float> TestSystemRayMultiHitWithBackFace = (RayCast inRay, float expectedFraction1, float expectedFraction2) =>
		{
			// inRay is relative to shape, transform it into world space
			RayCast ray = inRay.Transformed(cShapeMatrix);

			// Ray cast settings
			RayCastSettings settings = new();
			settings.SetBackFaceMode(EBackFaceMode.CollideWithBackFaces);
			settings.mTreatConvexAsSolid = true;

			AllHitCollisionCollector<RayCastResult, CollisionCollectorTraitsCastRay> collector = new();
			system.GetNarrowPhaseQuery().CastRay(new RRayCast(ray), settings, collector);
			collector.Sort();

			if (expectedFraction1 != FLT_MAX)
			{
				CHECK(collector.mHits.Count >= 1);
				CHECK_APPROX_EQUAL(collector.mHits[0].mFraction, expectedFraction1, 2.5e-5f);
			}
			else
			{
				JPH.Assert(expectedFraction2 == FLT_MAX);
				CHECK(collector.mHits.Count == 0);
			}

			if (expectedFraction2 != FLT_MAX)
			{
				CHECK(collector.mHits.Count >= 2);
				CHECK_APPROX_EQUAL(collector.mHits[1].mFraction, expectedFraction2, 2.5e-5f);
			}
			else
			{
				CHECK(collector.mHits.Count < 2);
			}
		};

		// Test normal ray
		TestRayHelperInternal(hitA, hitB, TestSystemRayMultiHitWithBackFace);

		// Test inverse ray
		TestRayHelperInternal(hitB, hitA, TestSystemRayMultiHitWithBackFace);
	}

	/// <summary>
	/// Helper function to check that a ray misses a shape
	/// </summary>
	private static void TestRayMiss(Shape shape, Vec3Arg origin, Vec3Arg direction)
	{
		RayCastResult hit = new();
		CHECK(!shape.CastRay(new RayCast(origin - shape.GetCenterOfMass(), direction), new SubShapeIDCreator(), ref hit));
	}

	[Fact]
	public void TestBoxShapeRay()
	{
		// Create box shape
		BoxShape box = new(new Vec3(2, 3, 4)); // Allocate on the stack to test embedded refcounted structs
		// box.SetEmbedded();
		Shape shape = box; // Add a reference to see if we don't hit free() of a stack allocated struct

		TestRayHelper(shape, new Vec3(-2, 0, 0), new Vec3(2, 0, 0));
		TestRayHelper(shape, new Vec3(0, -3, 0), new Vec3(0, 3, 0));
		TestRayHelper(shape, new Vec3(0, 0, -4), new Vec3(0, 0, 4));
	}

	[Fact]
	public void TestSphereShapeRay()
	{
		// Create sphere shape
		Shape shape = new SphereShape(2);

		TestRayHelper(shape, new Vec3(-2, 0, 0), new Vec3(2, 0, 0));
		TestRayHelper(shape, new Vec3(0, -2, 0), new Vec3(0, 2, 0));
		TestRayHelper(shape, new Vec3(0, 0, -2), new Vec3(0, 0, 2));
	}

	[Fact]
	public void TestConvexHullShapeRay()
	{
		// Create convex hull shape of a box (off center so the center of mass is not zero)
		List<Vec3> box = new();
		box.Add(new Vec3(-2, -4, -6));
		box.Add(new Vec3(-2, -4, 7));
		box.Add(new Vec3(-2, 5, -6));
		box.Add(new Vec3(-2, 5, 7));
		box.Add(new Vec3(3, -4, -6));
		box.Add(new Vec3(3, -4, 7));
		box.Add(new Vec3(3, 5, -6));
		box.Add(new Vec3(3, 5, 7));
		Shape shape = new ConvexHullShapeSettings(box).Create().Get();

		TestRayHelper(shape, new Vec3(-2, 0, 0), new Vec3(3, 0, 0));
		TestRayHelper(shape, new Vec3(0, -4, 0), new Vec3(0, 5, 0));
		TestRayHelper(shape, new Vec3(0, 0, -6), new Vec3(0, 0, 7));

		TestRayMiss(shape, new Vec3(-3, -5, 0), new Vec3(0, 1, 0));
		TestRayMiss(shape, new Vec3(-3, 0, 0), new Vec3(0, 1, 0));
		TestRayMiss(shape, new Vec3(-3, 6, 0), new Vec3(0, 1, 0));
	}

	[Fact]
	public void TestCapsuleShapeRay()
	{
		// Create capsule shape
		Shape shape = new CapsuleShape(4, 2);

		TestRayHelper(shape, new Vec3(-2, 0, 0), new Vec3(2, 0, 0));
		TestRayHelper(shape, new Vec3(0, -6, 0), new Vec3(0, 6, 0));
		TestRayHelper(shape, new Vec3(0, 0, -2), new Vec3(0, 0, 2));
	}

	[Fact]
	public void TestTaperedCapsuleShapeRay()
	{
		// Create tapered capsule shape
		Shape shape = new TaperedCapsuleShapeSettings(3, 4, 2).Create().Get();

		TestRayHelper(shape, new Vec3(0, 7, 0), new Vec3(0, -5, 0)); // Top to bottom
		TestRayHelper(shape, new Vec3(-4, 3, 0), new Vec3(4, 3, 0)); // Top sphere
		TestRayHelper(shape, new Vec3(0, 3, -4), new Vec3(0, 3, 4)); // Top sphere
	}

	[Fact]
	public void TestCylinderShapeRay()
	{
		// Create cylinder shape
		Shape shape = new CylinderShape(4, 2);

		TestRayHelper(shape, new Vec3(-2, 0, 0), new Vec3(2, 0, 0));
		TestRayHelper(shape, new Vec3(0, -4, 0), new Vec3(0, 4, 0));
		TestRayHelper(shape, new Vec3(0, 0, -2), new Vec3(0, 0, 2));
	}

	[Fact]
	public void TestTaperedCylinderShapeRay()
	{
		// Create tapered cylinder shape
		Shape shape = new TaperedCylinderShapeSettings(4, 1, 3).Create().Get();

		// Ray through origin
		TestRayHelper(shape, new Vec3(-2, 0, 0), new Vec3(2, 0, 0));
		TestRayHelper(shape, new Vec3(0, -4, 0), new Vec3(0, 4, 0));
		TestRayHelper(shape, new Vec3(0, 0, -2), new Vec3(0, 0, 2));

		// Ray halfway to the top
		TestRayHelper(shape, new Vec3(-1.5f, 2, 0), new Vec3(1.5f, 2, 0));
		TestRayHelper(shape, new Vec3(0, 2, -1.5f), new Vec3(0, 2, 1.5f));

		// Ray halfway to the bottom
		TestRayHelper(shape, new Vec3(-2.5f, -2, 0), new Vec3(2.5f, -2, 0));
		TestRayHelper(shape, new Vec3(0, -2, -2.5f), new Vec3(0, -2, 2.5f));
	}

	[Fact]
	public void TestScaledShapeRay()
	{
		// Create convex hull shape of a box (off center so the center of mass is not zero)
		List<Vec3> box = new();
		box.Add(new Vec3(-2, -4, -6));
		box.Add(new Vec3(-2, -4, 7));
		box.Add(new Vec3(-2, 5, -6));
		box.Add(new Vec3(-2, 5, 7));
		box.Add(new Vec3(3, -4, -6));
		box.Add(new Vec3(3, -4, 7));
		box.Add(new Vec3(3, 5, -6));
		box.Add(new Vec3(3, 5, 7));
		Shape hull = new ConvexHullShapeSettings(box).Create().Get();

		// Scale the hull
		Shape shape1 = new ScaledShape(hull, new Vec3(2, 3, 4));

		TestRayHelper(shape1, new Vec3(-4, 0, 0), new Vec3(6, 0, 0));
		TestRayHelper(shape1, new Vec3(0, -12, 0), new Vec3(0, 15, 0));
		TestRayHelper(shape1, new Vec3(0, 0, -24), new Vec3(0, 0, 28));

		// Scale the hull (and flip it inside out)
		Shape shape2 = new ScaledShape(hull, new Vec3(-2, 3, 4));

		TestRayHelper(shape2, new Vec3(-6, 0, 0), new Vec3(4, 0, 0));
		TestRayHelper(shape2, new Vec3(0, -12, 0), new Vec3(0, 15, 0));
		TestRayHelper(shape2, new Vec3(0, 0, -24), new Vec3(0, 0, 28));
	}

	[Fact]
	public void TestStaticCompoundShapeRay()
	{
		// Create convex hull shape of a box (off center so the center of mass is not zero)
		List<Vec3> box = new();
		box.Add(new Vec3(-2, -4, -6));
		box.Add(new Vec3(-2, -4, 7));
		box.Add(new Vec3(-2, 5, -6));
		box.Add(new Vec3(-2, 5, 7));
		box.Add(new Vec3(3, -4, -6));
		box.Add(new Vec3(3, -4, 7));
		box.Add(new Vec3(3, 5, -6));
		box.Add(new Vec3(3, 5, 7));
		ShapeSettings hull = new ConvexHullShapeSettings(box);

		// Translate/rotate the shape through a compound (off center to force center of mass not zero)
		Vec3 cShape1Position = new(10, 20, 30);
		Quat cShape1Rotation = Quat.sRotation(Vec3.sAxisX(), 0.1f * JPH_PI) * Quat.sRotation(Vec3.sAxisY(), 0.2f * JPH_PI);
		Vec3 cShape2Position = new(40, 50, 60);
		Quat cShape2Rotation = Quat.sRotation(Vec3.sAxisZ(), 0.3f * JPH_PI);

		StaticCompoundShapeSettings compound_settings = new();
		compound_settings.AddShape(cShape1Position, cShape1Rotation, hull); // Shape 1
		compound_settings.AddShape(cShape2Position, cShape2Rotation, hull); // Shape 2
		Shape compound = compound_settings.Create().Get();

		// Hitting shape 1
		TestRayHelper(compound, cShape1Position + cShape1Rotation * new Vec3(-2, 0, 0), cShape1Position + cShape1Rotation * new Vec3(3, 0, 0));
		TestRayHelper(compound, cShape1Position + cShape1Rotation * new Vec3(0, -4, 0), cShape1Position + cShape1Rotation * new Vec3(0, 5, 0));
		TestRayHelper(compound, cShape1Position + cShape1Rotation * new Vec3(0, 0, -6), cShape1Position + cShape1Rotation * new Vec3(0, 0, 7));

		// Hitting shape 2
		TestRayHelper(compound, cShape2Position + cShape2Rotation * new Vec3(-2, 0, 0), cShape2Position + cShape2Rotation * new Vec3(3, 0, 0));
		TestRayHelper(compound, cShape2Position + cShape2Rotation * new Vec3(0, -4, 0), cShape2Position + cShape2Rotation * new Vec3(0, 5, 0));
		TestRayHelper(compound, cShape2Position + cShape2Rotation * new Vec3(0, 0, -6), cShape2Position + cShape2Rotation * new Vec3(0, 0, 7));
	}

	[Fact]
	public void TestMutableCompoundShapeRay()
	{
		// Create convex hull shape of a box (off center so the center of mass is not zero)
		List<Vec3> box = new();
		box.Add(new Vec3(-2, -4, -6));
		box.Add(new Vec3(-2, -4, 7));
		box.Add(new Vec3(-2, 5, -6));
		box.Add(new Vec3(-2, 5, 7));
		box.Add(new Vec3(3, -4, -6));
		box.Add(new Vec3(3, -4, 7));
		box.Add(new Vec3(3, 5, -6));
		box.Add(new Vec3(3, 5, 7));
		ShapeSettings hull = new ConvexHullShapeSettings(box);

		// Translate/rotate the shape through a compound (off center to force center of mass not zero)
		Vec3 cShape1Position = new(10, 20, 30);
		Quat cShape1Rotation = Quat.sRotation(Vec3.sAxisX(), 0.1f * JPH_PI) * Quat.sRotation(Vec3.sAxisY(), 0.2f * JPH_PI);
		Vec3 cShape2Position = new(40, 50, 60);
		Quat cShape2Rotation = Quat.sRotation(Vec3.sAxisZ(), 0.3f * JPH_PI);

		MutableCompoundShapeSettings compound_settings = new();
		compound_settings.AddShape(cShape1Position, cShape1Rotation, hull); // Shape 1
		compound_settings.AddShape(cShape2Position, cShape2Rotation, hull); // Shape 2
		Shape compound = compound_settings.Create().Get();

		// Hitting shape 1
		TestRayHelper(compound, cShape1Position + cShape1Rotation * new Vec3(-2, 0, 0), cShape1Position + cShape1Rotation * new Vec3(3, 0, 0));
		TestRayHelper(compound, cShape1Position + cShape1Rotation * new Vec3(0, -4, 0), cShape1Position + cShape1Rotation * new Vec3(0, 5, 0));
		TestRayHelper(compound, cShape1Position + cShape1Rotation * new Vec3(0, 0, -6), cShape1Position + cShape1Rotation * new Vec3(0, 0, 7));

		// Hitting shape 2
		TestRayHelper(compound, cShape2Position + cShape2Rotation * new Vec3(-2, 0, 0), cShape2Position + cShape2Rotation * new Vec3(3, 0, 0));
		TestRayHelper(compound, cShape2Position + cShape2Rotation * new Vec3(0, -4, 0), cShape2Position + cShape2Rotation * new Vec3(0, 5, 0));
		TestRayHelper(compound, cShape2Position + cShape2Rotation * new Vec3(0, 0, -6), cShape2Position + cShape2Rotation * new Vec3(0, 0, 7));
	}
}
