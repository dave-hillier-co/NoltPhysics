// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class ShapeTests
{
	private static float max(float a, float b) => a < b ? b : a;

	// Test convex hull shape
	[Fact]
	public void TestConvexHullShape()
	{
		const float cDensity = 1.5f;

		// Create convex hull shape of a box
		List<Vec3> box = new List<Vec3>();
		box.Add(new Vec3(5, 6, 7));
		box.Add(new Vec3(5, 6, 14));
		box.Add(new Vec3(5, 12, 7));
		box.Add(new Vec3(5, 12, 14));
		box.Add(new Vec3(10, 6, 7));
		box.Add(new Vec3(10, 6, 14));
		box.Add(new Vec3(10, 12, 7));
		box.Add(new Vec3(10, 12, 14));
		ConvexHullShapeSettings settings = new ConvexHullShapeSettings(box);
		settings.SetDensity(cDensity);
		Shape shape = settings.Create().Get();

		// Validate calculated center of mass
		Vec3 com = shape.GetCenterOfMass();
		CHECK_APPROX_EQUAL(new Vec3(7.5f, 9.0f, 10.5f), com, 1.0e-5f);

		// Calculate reference value of mass and inertia of a box
		MassProperties reference = new MassProperties();
		reference.SetMassAndInertiaOfSolidBox(new Vec3(5, 6, 7), cDensity);

		// Mass is easy to calculate, double check if SetMassAndInertiaOfSolidBox calculated it correctly
		CHECK_APPROX_EQUAL(5.0f * 6.0f * 7.0f * cDensity, reference.mMass, 1.0e-6f);

		// Get calculated inertia tensor
		MassProperties m = shape.GetMassProperties();
		CHECK_APPROX_EQUAL(reference.mMass, m.mMass, 1.0e-6f);
		CHECK_APPROX_EQUAL(reference.mInertia, m.mInertia, 1.0e-4f);

		// Check inner radius
		CHECK_APPROX_EQUAL(shape.GetInnerRadius(), 2.5f);
	}

	// Test that the supporting face of a convex hull contains the vertex that sticks out the most in the direction of the face
	[Fact]
	public void TestConvexHullShapeSupportingFace()
	{
		UnitTestRandom random = new UnitTestRandom();
		var coordinate = new UniformRealDistribution<float>(-1.0f, 1.0f);

		for (int hull = 0; hull < 10; ++hull)
		{
			// Hulls of random point clouds have sharp edges next to small faces
			List<Vec3> points = new List<Vec3>();
			for (int i = 0; i < 40; ++i)
				points.Add(new Vec3(0.15f * coordinate.Invoke(random), 0.05f * coordinate.Invoke(random), 0.075f * coordinate.Invoke(random)));
			ConvexHullShapeSettings shape_settings = new ConvexHullShapeSettings(points);
			shape_settings.mHullTolerance = 1.0e-5f; // Hull should closely match the points, otherwise we can't use the original points to check the supporting face
			ConvexHullShape shape = (ConvexHullShape)shape_settings.Create().Get();
			Vec3 center = shape.GetCenterOfMass();

			for (int i = 0; i < 100; ++i)
			{
				Vec3 direction = new Vec3(coordinate.Invoke(random), coordinate.Invoke(random), coordinate.Invoke(random)).NormalizedOr(Vec3.sAxisY());
				StaticArray<Vec3, Storage_32<Vec3>> face = new StaticArray<Vec3, Storage_32<Vec3>>();
				shape.GetSupportingFace(new SubShapeID(), direction, Vec3.sOne(), Mat44.sIdentity(), ref face);

				// The face should reach as far as the hull does
				float hull_max = -FLT_MAX;
				foreach (Vec3 v in points)
					hull_max = max(hull_max, -(v - center).Dot(direction));
				float face_max = -FLT_MAX;
				foreach (Vec3 v in face)
					face_max = max(face_max, -v.Dot(direction));
				CHECK_APPROX_EQUAL(face_max, hull_max, 1.0e-4f);
			}
		}
	}

	// Test inertia calculations for a capsule vs that of a convex hull of a capsule
	[Fact]
	public void TestCapsuleVsConvexHullInertia()
	{
		const float half_height = 5.0f;
		const float radius = 3.0f;

		// Create a capsule
		CapsuleShape capsule = new CapsuleShape(half_height, radius);
		capsule.SetDensity(7.0f);
		MassProperties mp_capsule = capsule.GetMassProperties();

		// Verify mass
		float mass_cylinder = 2.0f * half_height * JPH_PI * Square(radius) * capsule.GetDensity();
		float mass_sphere = 4.0f / 3.0f * JPH_PI * Cubed(radius) * capsule.GetDensity();
		CHECK_APPROX_EQUAL(mp_capsule.mMass, mass_cylinder + mass_sphere);

		// Extract support points
		ConvexShape.SupportBuffer buffer = new ConvexShape.SupportBuffer();
		ConvexShape.Support support = capsule.GetSupportFunction(ConvexShape.ESupportMode.IncludeConvexRadius, ref buffer, Vec3.sOne());
		List<Vec3> capsule_points = new List<Vec3>();
		capsule_points.EnsureCapacity(Vec3.sUnitSphere.Count);
		foreach (Vec3 v in Vec3.sUnitSphere)
			capsule_points.Add(support.GetSupport(v));

		// Create a convex hull using the support points
		ConvexHullShapeSettings capsule_hull = new ConvexHullShapeSettings(capsule_points);
		capsule_hull.SetDensity(capsule.GetDensity());
		Shape capsule_hull_shape = capsule_hull.Create().Get();
		MassProperties mp_capsule_hull = capsule_hull_shape.GetMassProperties();

		// Check that the mass and inertia of the convex hull match that of the capsule (within certain tolerance since the convex hull is an approximation)
		float mass_error = (mp_capsule_hull.mMass - mp_capsule.mMass) / mp_capsule.mMass;
		CHECK(mass_error > -0.05f);
		CHECK(mass_error < 0.0f); // Mass is smaller since the convex hull is smaller
		for (int i = 0; i < 3; ++i)
			for (int j = 0; j < 3; ++j)
			{
				if (i == j)
				{
					float inertia_error = (mp_capsule_hull.mInertia[(uint)i, (uint)j] - mp_capsule.mInertia[(uint)i, (uint)j]) / mp_capsule.mInertia[(uint)i, (uint)j];
					CHECK(inertia_error > -0.05f);
					CHECK(inertia_error < 0.0f); // Inertia is smaller since the convex hull is smaller
				}
				else
				{
					CHECK(mp_capsule.mInertia[(uint)i, (uint)j] == 0.0f);
					float scaled_inertia = mp_capsule_hull.mInertia[(uint)i, (uint)j] / mp_capsule_hull.mMass;
					CHECK_APPROX_EQUAL(scaled_inertia, 0.0f, 1.0e-3f);
				}
			}
	}

	// Test IsValidScale function
	[Fact]
	public void TestIsValidScale()
	{
		float cMinScaleToleranceSq = Square(1.0e-6f * ScaleHelpers.cMinScale);

		// Test simple shapes
		Shape sphere = new SphereShape(2.0f);
		CHECK(!sphere.IsValidScale(Vec3.sZero()));
		CHECK(sphere.IsValidScale(new Vec3(2, 2, 2)));
		CHECK(sphere.IsValidScale(new Vec3(-1, 1, -1)));
		CHECK(!sphere.IsValidScale(new Vec3(2, 1, 1)));
		CHECK(!sphere.IsValidScale(new Vec3(1, 2, 1)));
		CHECK(!sphere.IsValidScale(new Vec3(1, 1, 2)));
		CHECK(sphere.MakeScaleValid(Vec3.sZero()).IsClose(Vec3.sReplicate(ScaleHelpers.cMinScale), cMinScaleToleranceSq)); // Averaging can cause a slight error
		CHECK(sphere.MakeScaleValid(new Vec3(-2, 3, 4)) == new Vec3(-3, 3, 3));

		Shape capsule = new CapsuleShape(2.0f, 0.5f);
		CHECK(!capsule.IsValidScale(Vec3.sZero()));
		CHECK(!capsule.IsValidScale(new Vec3(0, 1, 0)));
		CHECK(!capsule.IsValidScale(new Vec3(1, 0, 1)));
		CHECK(capsule.IsValidScale(new Vec3(2, 2, 2)));
		CHECK(capsule.IsValidScale(new Vec3(-1, 1, -1)));
		CHECK(!capsule.IsValidScale(new Vec3(2, 1, 1)));
		CHECK(!capsule.IsValidScale(new Vec3(1, 2, 1)));
		CHECK(!capsule.IsValidScale(new Vec3(1, 1, 2)));
		CHECK(capsule.MakeScaleValid(Vec3.sZero()).IsClose(Vec3.sReplicate(ScaleHelpers.cMinScale), cMinScaleToleranceSq));
		CHECK(capsule.MakeScaleValid(new Vec3(-2, 3, 4)) == new Vec3(-3, 3, 3));

		Shape tapered_capsule = new TaperedCapsuleShapeSettings(2.0f, 0.5f, 0.7f).Create().Get();
		CHECK(!tapered_capsule.IsValidScale(Vec3.sZero()));
		CHECK(tapered_capsule.IsValidScale(new Vec3(2, 2, 2)));
		CHECK(tapered_capsule.IsValidScale(new Vec3(-1, 1, -1)));
		CHECK(!tapered_capsule.IsValidScale(new Vec3(2, 1, 1)));
		CHECK(!tapered_capsule.IsValidScale(new Vec3(1, 2, 1)));
		CHECK(!tapered_capsule.IsValidScale(new Vec3(1, 1, 2)));
		CHECK(tapered_capsule.MakeScaleValid(Vec3.sZero()).IsClose(Vec3.sReplicate(ScaleHelpers.cMinScale), cMinScaleToleranceSq));
		CHECK(tapered_capsule.MakeScaleValid(new Vec3(2, -3, 4)) == new Vec3(3, -3, 3));

		Shape cylinder = new CylinderShape(0.5f, 2.0f);
		CHECK(!cylinder.IsValidScale(Vec3.sZero()));
		CHECK(!cylinder.IsValidScale(new Vec3(0, 1, 0)));
		CHECK(!cylinder.IsValidScale(new Vec3(1, 0, 1)));
		CHECK(cylinder.IsValidScale(new Vec3(2, 2, 2)));
		CHECK(cylinder.IsValidScale(new Vec3(-1, 1, -1)));
		CHECK(!cylinder.IsValidScale(new Vec3(2, 1, 1)));
		CHECK(cylinder.IsValidScale(new Vec3(1, 2, 1)));
		CHECK(!cylinder.IsValidScale(new Vec3(1, 1, 2)));
		CHECK(cylinder.MakeScaleValid(Vec3.sZero()).IsClose(Vec3.sReplicate(ScaleHelpers.cMinScale), cMinScaleToleranceSq));
		CHECK(cylinder.MakeScaleValid(new Vec3(-1.0e-10f, 1, 1.0e-10f)) == new Vec3(-ScaleHelpers.cMinScale, 1, ScaleHelpers.cMinScale));
		CHECK(cylinder.MakeScaleValid(new Vec3(2, 5, -4)) == new Vec3(3, 5, -3));

		Shape tapered_cylinder = new TaperedCylinderShapeSettings(0.5f, 2.0f, 3.0f).Create().Get();
		CHECK(!tapered_cylinder.IsValidScale(Vec3.sZero()));
		CHECK(!tapered_cylinder.IsValidScale(new Vec3(0, 1, 0)));
		CHECK(!tapered_cylinder.IsValidScale(new Vec3(1, 0, 1)));
		CHECK(tapered_cylinder.IsValidScale(new Vec3(2, 2, 2)));
		CHECK(tapered_cylinder.IsValidScale(new Vec3(-1, 1, -1)));
		CHECK(!tapered_cylinder.IsValidScale(new Vec3(2, 1, 1)));
		CHECK(tapered_cylinder.IsValidScale(new Vec3(1, 2, 1)));
		CHECK(!tapered_cylinder.IsValidScale(new Vec3(1, 1, 2)));
		CHECK(tapered_cylinder.MakeScaleValid(Vec3.sZero()).IsClose(Vec3.sReplicate(ScaleHelpers.cMinScale), cMinScaleToleranceSq));
		CHECK(tapered_cylinder.MakeScaleValid(new Vec3(-1.0e-10f, 1, 1.0e-10f)) == new Vec3(-ScaleHelpers.cMinScale, 1, ScaleHelpers.cMinScale));
		CHECK(tapered_cylinder.MakeScaleValid(new Vec3(2, 5, -4)) == new Vec3(3, 5, -3));

		Shape triangle = new TriangleShape(new Vec3(1, 2, 3), new Vec3(4, 5, 6), new Vec3(7, 8, 9));
		CHECK(!triangle.IsValidScale(Vec3.sZero()));
		CHECK(!triangle.IsValidScale(Vec3.sAxisX()));
		CHECK(!triangle.IsValidScale(Vec3.sAxisY()));
		CHECK(!triangle.IsValidScale(Vec3.sAxisZ()));
		CHECK(triangle.IsValidScale(new Vec3(2, 2, 2)));
		CHECK(triangle.IsValidScale(new Vec3(-1, 1, -1)));
		CHECK(triangle.IsValidScale(new Vec3(2, 1, 1)));
		CHECK(triangle.IsValidScale(new Vec3(1, 2, 1)));
		CHECK(triangle.IsValidScale(new Vec3(1, 1, 2)));
		CHECK(triangle.MakeScaleValid(Vec3.sZero()).IsClose(Vec3.sReplicate(ScaleHelpers.cMinScale), cMinScaleToleranceSq));
		CHECK(triangle.MakeScaleValid(new Vec3(2, 5, -4)) == new Vec3(2, 5, -4));

		Shape triangle2 = new TriangleShape(new Vec3(1, 2, 3), new Vec3(4, 5, 6), new Vec3(7, 8, 9), 0.01f); // With convex radius
		CHECK(!triangle2.IsValidScale(Vec3.sZero()));
		CHECK(!triangle2.IsValidScale(Vec3.sAxisX()));
		CHECK(!triangle2.IsValidScale(Vec3.sAxisY()));
		CHECK(!triangle2.IsValidScale(Vec3.sAxisZ()));
		CHECK(triangle2.IsValidScale(new Vec3(2, 2, 2)));
		CHECK(triangle2.IsValidScale(new Vec3(-1, 1, -1)));
		CHECK(!triangle2.IsValidScale(new Vec3(2, 1, 1)));
		CHECK(!triangle2.IsValidScale(new Vec3(1, 2, 1)));
		CHECK(!triangle2.IsValidScale(new Vec3(1, 1, 2)));
		CHECK(triangle2.MakeScaleValid(Vec3.sZero()).IsClose(Vec3.sReplicate(ScaleHelpers.cMinScale), cMinScaleToleranceSq));
		CHECK(triangle2.MakeScaleValid(new Vec3(2, 6, -4)) == new Vec3(4, 4, -4));

		Shape scaled = new ScaledShape(sphere, new Vec3(1, 2, 1));
		CHECK(!scaled.IsValidScale(Vec3.sZero()));
		CHECK(!scaled.IsValidScale(new Vec3(1, 1, 1)));
		CHECK(scaled.IsValidScale(new Vec3(1, 0.5f, 1)));
		CHECK(scaled.IsValidScale(new Vec3(-1, 0.5f, 1)));
		CHECK(!scaled.IsValidScale(new Vec3(2, 1, 1)));
		CHECK(!scaled.IsValidScale(new Vec3(1, 2, 1)));
		CHECK(!scaled.IsValidScale(new Vec3(1, 1, 2)));
		CHECK(scaled.MakeScaleValid(new Vec3(3, 3, 3)) == new Vec3(4, 2, 4));
		CHECK(scaled.MakeScaleValid(new Vec3(4, 2, 4)) == new Vec3(4, 2, 4));

		Shape scaled2 = new ScaledShape(scaled, new Vec3(1, 0.5f, 1));
		CHECK(!scaled2.IsValidScale(Vec3.sZero()));
		CHECK(scaled2.IsValidScale(new Vec3(2, 2, 2)));
		CHECK(scaled2.IsValidScale(new Vec3(-1, 1, -1)));
		CHECK(!scaled2.IsValidScale(new Vec3(2, 1, 1)));
		CHECK(!scaled2.IsValidScale(new Vec3(1, 2, 1)));
		CHECK(!scaled2.IsValidScale(new Vec3(1, 1, 2)));
		CHECK(scaled2.MakeScaleValid(new Vec3(3, 3, 3)) == new Vec3(3, 3, 3));
		CHECK(scaled2.MakeScaleValid(new Vec3(5, 2, 5)) == new Vec3(4, 4, 4));

		// Test a compound with shapes that can only be scaled uniformly
		StaticCompoundShapeSettings compound_settings = new StaticCompoundShapeSettings();
		compound_settings.AddShape(new Vec3(1, 2, 3), Quat.sRotation(Vec3.sAxisX(), 0.1f * JPH_PI), sphere);
		compound_settings.AddShape(new Vec3(4, 5, 6), Quat.sRotation(Vec3.sAxisY(), 0.1f * JPH_PI), capsule);
		Shape compound = compound_settings.Create().Get();
		CHECK(!compound.IsValidScale(Vec3.sZero()));
		CHECK(compound.IsValidScale(new Vec3(1, 1, 1)));
		CHECK(compound.IsValidScale(new Vec3(2, 2, 2)));
		CHECK(!compound.IsValidScale(new Vec3(2, 1, 1)));
		CHECK(!compound.IsValidScale(new Vec3(1, 2, 1)));
		CHECK(!compound.IsValidScale(new Vec3(1, 1, 2)));

		// Test compound containing a triangle shape that can be scaled in any way
		StaticCompoundShapeSettings compound_settings2 = new StaticCompoundShapeSettings();
		compound_settings2.AddShape(new Vec3(1, 2, 3), Quat.sIdentity(), triangle);
		compound_settings2.AddShape(new Vec3(4, 5, 6), Quat.sIdentity(), new ScaledShape(triangle, new Vec3(10, 11, 12)));
		Shape compound2 = compound_settings2.Create().Get();
		CHECK(!compound2.IsValidScale(Vec3.sZero()));
		CHECK(compound2.IsValidScale(new Vec3(1, 1, 1)));
		CHECK(compound2.IsValidScale(new Vec3(2, 2, 2)));
		CHECK(compound2.IsValidScale(new Vec3(2, 1, 1)));
		CHECK(compound2.IsValidScale(new Vec3(1, 2, 1)));
		CHECK(compound2.IsValidScale(new Vec3(1, 1, 2)));

		// Test rotations inside the compound of 90 degrees
		StaticCompoundShapeSettings compound_settings3 = new StaticCompoundShapeSettings();
		compound_settings3.AddShape(new Vec3(1, 2, 3), Quat.sRotation(Vec3.sAxisZ(), -0.5f * JPH_PI), triangle);
		compound_settings3.AddShape(new Vec3(4, 5, 6), Quat.sRotation(Vec3.sAxisZ(), 0.5f * JPH_PI), new ScaledShape(triangle, new Vec3(10, 11, 12)));
		Shape compound3 = compound_settings3.Create().Get();
		CHECK(!compound3.IsValidScale(Vec3.sZero()));
		CHECK(compound3.IsValidScale(new Vec3(1, 1, 1)));
		CHECK(compound3.IsValidScale(new Vec3(2, 2, 2)));
		CHECK(compound3.IsValidScale(new Vec3(2, 1, 1)));
		CHECK(compound3.IsValidScale(new Vec3(1, 2, 1)));
		CHECK(compound3.IsValidScale(new Vec3(1, 1, 2)));

		// Test non-90 degree rotations, this would cause shearing so is not allowed (we can't express that by passing a diagonal scale vector)
		StaticCompoundShapeSettings compound_settings4 = new StaticCompoundShapeSettings();
		compound_settings4.AddShape(new Vec3(1, 2, 3), Quat.sRotation(Vec3.sAxisZ(), 0.25f * JPH_PI), triangle);
		compound_settings4.AddShape(new Vec3(1, 2, 3), Quat.sRotation(Vec3.sAxisZ(), -0.25f * JPH_PI), triangle);
		Shape compound4 = compound_settings4.Create().Get();
		CHECK(!compound4.IsValidScale(Vec3.sZero()));
		CHECK(compound4.IsValidScale(new Vec3(1, 1, 1)));
		CHECK(compound4.IsValidScale(new Vec3(2, 2, 2)));
		CHECK(!compound4.IsValidScale(new Vec3(2, 1, 1)));
		CHECK(!compound4.IsValidScale(new Vec3(1, 2, 1)));
		CHECK(compound4.IsValidScale(new Vec3(1, 1, 2))); // We're rotation around Z, so non-uniform in the Z direction is ok

		// Test a mutable compound with shapes that can only be scaled uniformly
		MutableCompoundShapeSettings mutable_compound_settings = new MutableCompoundShapeSettings();
		mutable_compound_settings.AddShape(new Vec3(1, 2, 3), Quat.sRotation(Vec3.sAxisX(), 0.1f * JPH_PI), sphere);
		mutable_compound_settings.AddShape(new Vec3(4, 5, 6), Quat.sRotation(Vec3.sAxisY(), 0.1f * JPH_PI), capsule);
		Shape mutable_compound = mutable_compound_settings.Create().Get();
		CHECK(!mutable_compound.IsValidScale(Vec3.sZero()));
		CHECK(mutable_compound.IsValidScale(new Vec3(1, 1, 1)));
		CHECK(mutable_compound.IsValidScale(new Vec3(2, 2, 2)));
		CHECK(!mutable_compound.IsValidScale(new Vec3(2, 1, 1)));
		CHECK(!mutable_compound.IsValidScale(new Vec3(1, 2, 1)));
		CHECK(!mutable_compound.IsValidScale(new Vec3(1, 1, 2)));

		// Test mutable compound containing a triangle shape that can be scaled in any way
		MutableCompoundShapeSettings mutable_compound_settings2 = new MutableCompoundShapeSettings();
		mutable_compound_settings2.AddShape(new Vec3(1, 2, 3), Quat.sIdentity(), triangle);
		mutable_compound_settings2.AddShape(new Vec3(4, 5, 6), Quat.sIdentity(), new ScaledShape(triangle, new Vec3(10, 11, 12)));
		Shape mutable_compound2 = mutable_compound_settings2.Create().Get();
		CHECK(!mutable_compound2.IsValidScale(Vec3.sZero()));
		CHECK(mutable_compound2.IsValidScale(new Vec3(1, 1, 1)));
		CHECK(mutable_compound2.IsValidScale(new Vec3(2, 2, 2)));
		CHECK(mutable_compound2.IsValidScale(new Vec3(2, 1, 1)));
		CHECK(mutable_compound2.IsValidScale(new Vec3(1, 2, 1)));
		CHECK(mutable_compound2.IsValidScale(new Vec3(1, 1, 2)));

		// Test rotations inside the mutable compound of 90 degrees
		MutableCompoundShapeSettings mutable_compound_settings3 = new MutableCompoundShapeSettings();
		mutable_compound_settings3.AddShape(new Vec3(1, 2, 3), Quat.sRotation(Vec3.sAxisZ(), -0.5f * JPH_PI), triangle);
		mutable_compound_settings3.AddShape(new Vec3(4, 5, 6), Quat.sRotation(Vec3.sAxisZ(), 0.5f * JPH_PI), new ScaledShape(triangle, new Vec3(10, 11, 12)));
		Shape mutable_compound3 = mutable_compound_settings3.Create().Get();
		CHECK(!mutable_compound3.IsValidScale(Vec3.sZero()));
		CHECK(mutable_compound3.IsValidScale(new Vec3(1, 1, 1)));
		CHECK(mutable_compound3.IsValidScale(new Vec3(2, 2, 2)));
		CHECK(mutable_compound3.IsValidScale(new Vec3(2, 1, 1)));
		CHECK(mutable_compound3.IsValidScale(new Vec3(1, 2, 1)));
		CHECK(mutable_compound3.IsValidScale(new Vec3(1, 1, 2)));

		// Test non-90 degree rotations, this would cause shearing so is not allowed (we can't express that by passing a diagonal scale vector)
		MutableCompoundShapeSettings mutable_compound_settings4 = new MutableCompoundShapeSettings();
		mutable_compound_settings4.AddShape(new Vec3(1, 2, 3), Quat.sRotation(Vec3.sAxisZ(), 0.25f * JPH_PI), triangle);
		mutable_compound_settings4.AddShape(new Vec3(1, 2, 3), Quat.sRotation(Vec3.sAxisZ(), -0.25f * JPH_PI), triangle);
		Shape mutable_compound4 = mutable_compound_settings4.Create().Get();
		CHECK(!mutable_compound4.IsValidScale(Vec3.sZero()));
		CHECK(mutable_compound4.IsValidScale(new Vec3(1, 1, 1)));
		CHECK(mutable_compound4.IsValidScale(new Vec3(2, 2, 2)));
		CHECK(!mutable_compound4.IsValidScale(new Vec3(2, 1, 1)));
		CHECK(!mutable_compound4.IsValidScale(new Vec3(1, 2, 1)));
		CHECK(mutable_compound4.IsValidScale(new Vec3(1, 1, 2))); // We're rotation around Z, so non-uniform in the Z direction is ok

		// Test a cylinder rotated by 90 degrees around Z rotating Y to X, meaning that Y and Z should be scaled uniformly
		MutableCompoundShapeSettings mutable_compound_settings5 = new MutableCompoundShapeSettings();
		mutable_compound_settings5.AddShape(new Vec3(1, 2, 3), Quat.sRotation(Vec3.sAxisZ(), -0.5f * JPH_PI), new CylinderShape(1.0f, 0.5f));
		Shape mutable_compound5 = mutable_compound_settings5.Create().Get();
		CHECK(mutable_compound5.IsValidScale(Vec3.sReplicate(2)));
		CHECK(mutable_compound5.IsValidScale(new Vec3(1, 2, 2)));
		CHECK(mutable_compound5.IsValidScale(new Vec3(1, 2, -2)));
		CHECK(!mutable_compound5.IsValidScale(new Vec3(2, 1, 2)));
		CHECK(!mutable_compound5.IsValidScale(new Vec3(2, 2, 1)));
		CHECK(mutable_compound5.MakeScaleValid(Vec3.sReplicate(2)).IsClose(Vec3.sReplicate(2)));
		CHECK(mutable_compound5.MakeScaleValid(Vec3.sReplicate(-2)).IsClose(Vec3.sReplicate(-2)));
		CHECK(mutable_compound5.MakeScaleValid(new Vec3(1, 2, 2)).IsClose(new Vec3(1, 2, 2)));
		CHECK(mutable_compound5.MakeScaleValid(new Vec3(1, 2, -2)).IsClose(new Vec3(1, 2, -2)));
		CHECK(mutable_compound5.MakeScaleValid(new Vec3(2, 1, 2)).IsClose(Vec3.sReplicate(5.0f / 3.0f))); // Not the best solution, but we don't have logic to average over YZ only
		CHECK(mutable_compound5.MakeScaleValid(new Vec3(2, 2, 1)).IsClose(Vec3.sReplicate(5.0f / 3.0f))); // Not the best solution, but we don't have logic to average over YZ only

		// Test a rotated translated shape that can only be scaled uniformly
		RotatedTranslatedShapeSettings rt_settings = new RotatedTranslatedShapeSettings(new Vec3(1, 2, 3), Quat.sRotation(Vec3.sAxisX(), 0.1f * JPH_PI), sphere);
		Shape rt_shape = rt_settings.Create().Get();
		CHECK(!rt_shape.IsValidScale(Vec3.sZero()));
		CHECK(rt_shape.IsValidScale(new Vec3(1, 1, 1)));
		CHECK(rt_shape.IsValidScale(new Vec3(2, 2, 2)));
		CHECK(!rt_shape.IsValidScale(new Vec3(2, 1, 1)));
		CHECK(!rt_shape.IsValidScale(new Vec3(1, 2, 1)));
		CHECK(!rt_shape.IsValidScale(new Vec3(1, 1, 2)));

		// Test rotated translated shape containing a triangle shape that can be scaled in any way
		RotatedTranslatedShapeSettings rt_settings2 = new RotatedTranslatedShapeSettings(new Vec3(4, 5, 6), Quat.sIdentity(), new ScaledShape(triangle, new Vec3(10, 11, 12)));
		Shape rt_shape2 = rt_settings2.Create().Get();
		CHECK(!rt_shape2.IsValidScale(Vec3.sZero()));
		CHECK(rt_shape2.IsValidScale(new Vec3(1, 1, 1)));
		CHECK(rt_shape2.IsValidScale(new Vec3(2, 2, 2)));
		CHECK(rt_shape2.IsValidScale(new Vec3(2, 1, 1)));
		CHECK(rt_shape2.IsValidScale(new Vec3(1, 2, 1)));
		CHECK(rt_shape2.IsValidScale(new Vec3(1, 1, 2)));

		// Test rotations inside the rotated translated of 90 degrees
		RotatedTranslatedShapeSettings rt_settings3 = new RotatedTranslatedShapeSettings(new Vec3(1, 2, 3), Quat.sRotation(Vec3.sAxisZ(), -0.5f * JPH_PI), triangle);
		Shape rt_shape3 = rt_settings3.Create().Get();
		CHECK(!rt_shape3.IsValidScale(Vec3.sZero()));
		CHECK(rt_shape3.IsValidScale(new Vec3(1, 1, 1)));
		CHECK(rt_shape3.IsValidScale(new Vec3(2, 2, 2)));
		CHECK(rt_shape3.IsValidScale(new Vec3(2, 1, 1)));
		CHECK(rt_shape3.IsValidScale(new Vec3(1, 2, 1)));
		CHECK(rt_shape3.IsValidScale(new Vec3(1, 1, 2)));

		// Test non-90 degree rotations, this would cause shearing so is not allowed (we can't express that by passing a diagonal scale vector)
		RotatedTranslatedShapeSettings rt_settings4 = new RotatedTranslatedShapeSettings(new Vec3(1, 2, 3), Quat.sRotation(Vec3.sAxisZ(), 0.25f * JPH_PI), triangle);
		Shape rt_shape4 = rt_settings4.Create().Get();
		CHECK(!rt_shape4.IsValidScale(Vec3.sZero()));
		CHECK(rt_shape4.IsValidScale(new Vec3(1, 1, 1)));
		CHECK(rt_shape4.IsValidScale(new Vec3(2, 2, 2)));
		CHECK(!rt_shape4.IsValidScale(new Vec3(2, 1, 1)));
		CHECK(!rt_shape4.IsValidScale(new Vec3(1, 2, 1)));
		CHECK(rt_shape4.IsValidScale(new Vec3(1, 1, 2))); // We're rotation around Z, so non-uniform in the Z direction is ok

		// Test a cylinder rotated by 90 degrees around Z rotating Y to X, meaning that Y and Z should be scaled uniformly
		RotatedTranslatedShapeSettings rt_settings5 = new RotatedTranslatedShapeSettings(new Vec3(1, 2, 3), Quat.sRotation(Vec3.sAxisZ(), -0.5f * JPH_PI), new CylinderShape(1.0f, 0.5f));
		Shape rt_shape5 = rt_settings5.Create().Get();
		CHECK(rt_shape5.IsValidScale(Vec3.sReplicate(2)));
		CHECK(rt_shape5.IsValidScale(new Vec3(1, 2, 2)));
		CHECK(rt_shape5.IsValidScale(new Vec3(1, 2, -2)));
		CHECK(!rt_shape5.IsValidScale(new Vec3(2, 1, 2)));
		CHECK(!rt_shape5.IsValidScale(new Vec3(2, 2, 1)));
		CHECK(rt_shape5.MakeScaleValid(Vec3.sReplicate(2)).IsClose(Vec3.sReplicate(2)));
		CHECK(rt_shape5.MakeScaleValid(Vec3.sReplicate(-2)).IsClose(Vec3.sReplicate(-2)));
		CHECK(rt_shape5.MakeScaleValid(new Vec3(1, 2, 2)).IsClose(new Vec3(1, 2, 2)));
		CHECK(rt_shape5.MakeScaleValid(new Vec3(1, 2, -2)).IsClose(new Vec3(1, 2, -2)));
		CHECK(rt_shape5.MakeScaleValid(new Vec3(2, 1, 2)).IsClose(new Vec3(2, 1.5f, 1.5f))); // YZ will be averaged here
		CHECK(rt_shape5.MakeScaleValid(new Vec3(2, 2, 1)).IsClose(new Vec3(2, 1.5f, 1.5f))); // YZ will be averaged here
	}

	// Test embedded shape
	[Fact]
	public void TestEmbeddedShape()
	{
		{
			// Test shape constructed on stack, where shape construction succeeds
			ConvexHullShapeSettings settings = new ConvexHullShapeSettings();
			settings.mPoints.Add(new Vec3(0, 0, 0));
			settings.mPoints.Add(new Vec3(1, 0, 0));
			settings.mPoints.Add(new Vec3(0, 1, 0));
			settings.mPoints.Add(new Vec3(0, 0, 1));
			Result<Shape> result = new Result<Shape>();
			ConvexHullShape shape = new ConvexHullShape(settings, ref result);
			CHECK(result.IsValid());
			result.Clear(); // Release the reference from the result

			// Test CollidePoint for this shape
			AllHitCollisionCollector<CollidePointResult, CollisionCollectorTraitsCollidePoint> collector = new AllHitCollisionCollector<CollidePointResult, CollisionCollectorTraitsCollidePoint>();
			shape.CollidePoint(Vec3.sReplicate(-0.1f) - shape.GetCenterOfMass(), new SubShapeIDCreator(), collector);
			CHECK(collector.mHits.Count == 0);
			shape.CollidePoint(Vec3.sReplicate(0.1f) - shape.GetCenterOfMass(), new SubShapeIDCreator(), collector);
			CHECK(collector.mHits.Count == 1);
		}

		{
			// Test shape constructed on stack, where shape construction fails
			ConvexHullShapeSettings settings = new ConvexHullShapeSettings();
			Result<Shape> result = new Result<Shape>();
			ConvexHullShape shape = new ConvexHullShape(settings, ref result);
			CHECK(!result.IsValid());
		}
	}

	// Test re-creating shape using the same settings object
	[Fact]
	public void TestClearCachedResult()
	{
		// Create a sphere and check radius
		SphereShapeSettings sphere_settings = new SphereShapeSettings(1.0f);
		SphereShape sphere1 = (SphereShape)sphere_settings.Create().Get();
		CHECK(sphere1.GetRadius() == 1.0f);

		// Modify radius and check that creating the shape again returns the cached result
		sphere_settings.mRadius = 2.0f;
		SphereShape sphere2 = (SphereShape)sphere_settings.Create().Get();
		CHECK(sphere2 == sphere1);

		sphere_settings.ClearCachedResult();
		SphereShape sphere3 = (SphereShape)sphere_settings.Create().Get();
		CHECK(sphere3.GetRadius() == 2.0f);
	}

	// Test submerged volume calculation
	[Fact]
	public void TestGetSubmergedVolume()
	{
		BoxShape box = new BoxShape(new Vec3(1, 2, 3));
		Vec3 scale = new Vec3(2, -3, 4);
		Mat44 translation = Mat44.sTranslation(new Vec3(0, 6, 0)); // Translate so we're on the y = 0 plane

		// Plane pointing positive Y
		// Entirely above the plane
		{
			float total_volume, submerged_volume;
			Vec3 center_of_buoyancy;
			box.GetSubmergedVolume(translation, scale, Plane.sFromPointAndNormal(new Vec3(0, -0.001f, 0), Vec3.sAxisY()), out total_volume, out submerged_volume, out center_of_buoyancy
#if JPH_DEBUG_RENDERER
				, RVec3.sZero()
#endif
			);
			CHECK_APPROX_EQUAL(total_volume, 4.0f * 12.0f * 24.0f);
			CHECK_APPROX_EQUAL(submerged_volume, 0.0f);
		}

		// Entirely below the plane
		{
			float total_volume, submerged_volume;
			Vec3 center_of_buoyancy;
			box.GetSubmergedVolume(translation, scale, Plane.sFromPointAndNormal(new Vec3(0, 12.001f, 0), Vec3.sAxisY()), out total_volume, out submerged_volume, out center_of_buoyancy
#if JPH_DEBUG_RENDERER
				, RVec3.sZero()
#endif
			);
			CHECK_APPROX_EQUAL(total_volume, 4.0f * 12.0f * 24.0f);
			CHECK_APPROX_EQUAL(submerged_volume, 4.0f * 12.0f * 24.0f);
			CHECK_APPROX_EQUAL(center_of_buoyancy, new Vec3(0, 6, 0));
		}

		// Halfway through
		{
			float total_volume, submerged_volume;
			Vec3 center_of_buoyancy;
			box.GetSubmergedVolume(translation, scale, Plane.sFromPointAndNormal(new Vec3(0, 6.0f, 0), Vec3.sAxisY()), out total_volume, out submerged_volume, out center_of_buoyancy
#if JPH_DEBUG_RENDERER
				, RVec3.sZero()
#endif
			);
			CHECK_APPROX_EQUAL(total_volume, 4.0f * 12.0f * 24.0f);
			CHECK_APPROX_EQUAL(submerged_volume, 4.0f * 6.0f * 24.0f);
			CHECK_APPROX_EQUAL(center_of_buoyancy, new Vec3(0, 3, 0));
		}

		// Plane pointing negative Y
		// Entirely above the plane
		{
			float total_volume, submerged_volume;
			Vec3 center_of_buoyancy;
			box.GetSubmergedVolume(translation, scale, Plane.sFromPointAndNormal(new Vec3(-4, 12.001f, 0), -Vec3.sAxisY()), out total_volume, out submerged_volume, out center_of_buoyancy
#if JPH_DEBUG_RENDERER
				, RVec3.sZero()
#endif
			);
			CHECK_APPROX_EQUAL(total_volume, 4.0f * 12.0f * 24.0f);
			CHECK_APPROX_EQUAL(submerged_volume, 0.0f);
		}

		// Entirely below the plane
		{
			float total_volume, submerged_volume;
			Vec3 center_of_buoyancy;
			box.GetSubmergedVolume(translation, scale, Plane.sFromPointAndNormal(new Vec3(0, -0.001f, 0), -Vec3.sAxisY()), out total_volume, out submerged_volume, out center_of_buoyancy
#if JPH_DEBUG_RENDERER
				, RVec3.sZero()
#endif
			);
			CHECK_APPROX_EQUAL(total_volume, 4.0f * 12.0f * 24.0f);
			CHECK_APPROX_EQUAL(submerged_volume, 4.0f * 12.0f * 24.0f);
			CHECK_APPROX_EQUAL(center_of_buoyancy, new Vec3(0, 6, 0));
		}

		// Halfway through
		{
			float total_volume, submerged_volume;
			Vec3 center_of_buoyancy;
			box.GetSubmergedVolume(translation, scale, Plane.sFromPointAndNormal(new Vec3(0, 6.0f, 0), -Vec3.sAxisY()), out total_volume, out submerged_volume, out center_of_buoyancy
#if JPH_DEBUG_RENDERER
				, RVec3.sZero()
#endif
			);
			CHECK_APPROX_EQUAL(total_volume, 4.0f * 12.0f * 24.0f);
			CHECK_APPROX_EQUAL(submerged_volume, 4.0f * 6.0f * 24.0f);
			CHECK_APPROX_EQUAL(center_of_buoyancy, new Vec3(0, 9, 0));
		}

		// Plane pointing positive X
		// Entirely above the plane
		{
			float total_volume, submerged_volume;
			Vec3 center_of_buoyancy;
			box.GetSubmergedVolume(translation, scale, Plane.sFromPointAndNormal(new Vec3(-2.001f, 0, 0), Vec3.sAxisX()), out total_volume, out submerged_volume, out center_of_buoyancy
#if JPH_DEBUG_RENDERER
				, RVec3.sZero()
#endif
			);
			CHECK_APPROX_EQUAL(total_volume, 4.0f * 12.0f * 24.0f);
			CHECK_APPROX_EQUAL(submerged_volume, 0.0f);
		}

		// Entirely below the plane
		{
			float total_volume, submerged_volume;
			Vec3 center_of_buoyancy;
			box.GetSubmergedVolume(translation, scale, Plane.sFromPointAndNormal(new Vec3(2.001f, 0, 0), Vec3.sAxisX()), out total_volume, out submerged_volume, out center_of_buoyancy
#if JPH_DEBUG_RENDERER
				, RVec3.sZero()
#endif
			);
			CHECK_APPROX_EQUAL(total_volume, 4.0f * 12.0f * 24.0f);
			CHECK_APPROX_EQUAL(submerged_volume, 4.0f * 12.0f * 24.0f);
			CHECK_APPROX_EQUAL(center_of_buoyancy, new Vec3(0, 6, 0));
		}

		// Halfway through
		{
			float total_volume, submerged_volume;
			Vec3 center_of_buoyancy;
			box.GetSubmergedVolume(translation, scale, Plane.sFromPointAndNormal(new Vec3(0, 0, 0), Vec3.sAxisX()), out total_volume, out submerged_volume, out center_of_buoyancy
#if JPH_DEBUG_RENDERER
				, RVec3.sZero()
#endif
			);
			CHECK_APPROX_EQUAL(total_volume, 4.0f * 12.0f * 24.0f);
			CHECK_APPROX_EQUAL(submerged_volume, 2.0f * 12.0f * 24.0f);
			CHECK_APPROX_EQUAL(center_of_buoyancy, new Vec3(-1, 6, 0));
		}

		// Plane pointing negative X
		// Entirely above the plane
		{
			float total_volume, submerged_volume;
			Vec3 center_of_buoyancy;
			box.GetSubmergedVolume(translation, scale, Plane.sFromPointAndNormal(new Vec3(2.001f, 0, 0), -Vec3.sAxisX()), out total_volume, out submerged_volume, out center_of_buoyancy
#if JPH_DEBUG_RENDERER
				, RVec3.sZero()
#endif
			);
			CHECK_APPROX_EQUAL(total_volume, 4.0f * 12.0f * 24.0f);
			CHECK_APPROX_EQUAL(submerged_volume, 0.0f);
		}

		// Entirely below the plane
		{
			float total_volume, submerged_volume;
			Vec3 center_of_buoyancy;
			box.GetSubmergedVolume(translation, scale, Plane.sFromPointAndNormal(new Vec3(-2.001f, 0, 0), -Vec3.sAxisX()), out total_volume, out submerged_volume, out center_of_buoyancy
#if JPH_DEBUG_RENDERER
				, RVec3.sZero()
#endif
			);
			CHECK_APPROX_EQUAL(total_volume, 4.0f * 12.0f * 24.0f);
			CHECK_APPROX_EQUAL(submerged_volume, 4.0f * 12.0f * 24.0f);
			CHECK_APPROX_EQUAL(center_of_buoyancy, new Vec3(0, 6, 0));
		}

		// Halfway through
		{
			float total_volume, submerged_volume;
			Vec3 center_of_buoyancy;
			box.GetSubmergedVolume(translation, scale, Plane.sFromPointAndNormal(new Vec3(0, 0, 0), -Vec3.sAxisX()), out total_volume, out submerged_volume, out center_of_buoyancy
#if JPH_DEBUG_RENDERER
				, RVec3.sZero()
#endif
			);
			CHECK_APPROX_EQUAL(total_volume, 4.0f * 12.0f * 24.0f);
			CHECK_APPROX_EQUAL(submerged_volume, 2.0f * 12.0f * 24.0f);
			CHECK_APPROX_EQUAL(center_of_buoyancy, new Vec3(1, 6, 0));
		}

		// Plane pointing positive Z
		// Entirely above the plane
		{
			float total_volume, submerged_volume;
			Vec3 center_of_buoyancy;
			box.GetSubmergedVolume(translation, scale, Plane.sFromPointAndNormal(new Vec3(0, 0, -12.001f), Vec3.sAxisZ()), out total_volume, out submerged_volume, out center_of_buoyancy
#if JPH_DEBUG_RENDERER
				, RVec3.sZero()
#endif
			);
			CHECK_APPROX_EQUAL(total_volume, 4.0f * 12.0f * 24.0f);
			CHECK_APPROX_EQUAL(submerged_volume, 0.0f);
		}

		// Entirely below the plane
		{
			float total_volume, submerged_volume;
			Vec3 center_of_buoyancy;
			box.GetSubmergedVolume(translation, scale, Plane.sFromPointAndNormal(new Vec3(0, 0, 12.001f), Vec3.sAxisZ()), out total_volume, out submerged_volume, out center_of_buoyancy
#if JPH_DEBUG_RENDERER
				, RVec3.sZero()
#endif
			);
			CHECK_APPROX_EQUAL(total_volume, 4.0f * 12.0f * 24.0f);
			CHECK_APPROX_EQUAL(submerged_volume, 4.0f * 12.0f * 24.0f);
			CHECK_APPROX_EQUAL(center_of_buoyancy, new Vec3(0, 6, 0));
		}

		// Halfway through
		{
			float total_volume, submerged_volume;
			Vec3 center_of_buoyancy;
			box.GetSubmergedVolume(translation, scale, Plane.sFromPointAndNormal(new Vec3(0, 0, 0), Vec3.sAxisZ()), out total_volume, out submerged_volume, out center_of_buoyancy
#if JPH_DEBUG_RENDERER
				, RVec3.sZero()
#endif
			);
			CHECK_APPROX_EQUAL(total_volume, 4.0f * 12.0f * 24.0f);
			CHECK_APPROX_EQUAL(submerged_volume, 4.0f * 12.0f * 12.0f);
			CHECK_APPROX_EQUAL(center_of_buoyancy, new Vec3(0, 6, -6));
		}

		// Plane pointing negative Z
		// Entirely above the plane
		{
			float total_volume, submerged_volume;
			Vec3 center_of_buoyancy;
			box.GetSubmergedVolume(translation, scale, Plane.sFromPointAndNormal(new Vec3(0, 0, 12.001f), -Vec3.sAxisZ()), out total_volume, out submerged_volume, out center_of_buoyancy
#if JPH_DEBUG_RENDERER
				, RVec3.sZero()
#endif
			);
			CHECK_APPROX_EQUAL(total_volume, 4.0f * 12.0f * 24.0f);
			CHECK_APPROX_EQUAL(submerged_volume, 0.0f);
		}

		// Entirely below the plane
		{
			float total_volume, submerged_volume;
			Vec3 center_of_buoyancy;
			box.GetSubmergedVolume(translation, scale, Plane.sFromPointAndNormal(new Vec3(0, 0, -12.001f), -Vec3.sAxisZ()), out total_volume, out submerged_volume, out center_of_buoyancy
#if JPH_DEBUG_RENDERER
				, RVec3.sZero()
#endif
			);
			CHECK_APPROX_EQUAL(total_volume, 4.0f * 12.0f * 24.0f);
			CHECK_APPROX_EQUAL(submerged_volume, 4.0f * 12.0f * 24.0f);
			CHECK_APPROX_EQUAL(center_of_buoyancy, new Vec3(0, 6, 0));
		}

		// Halfway through
		{
			float total_volume, submerged_volume;
			Vec3 center_of_buoyancy;
			box.GetSubmergedVolume(translation, scale, Plane.sFromPointAndNormal(new Vec3(0, 0, 0), -Vec3.sAxisZ()), out total_volume, out submerged_volume, out center_of_buoyancy
#if JPH_DEBUG_RENDERER
				, RVec3.sZero()
#endif
			);
			CHECK_APPROX_EQUAL(total_volume, 4.0f * 12.0f * 24.0f);
			CHECK_APPROX_EQUAL(submerged_volume, 4.0f * 12.0f * 12.0f);
			CHECK_APPROX_EQUAL(center_of_buoyancy, new Vec3(0, 6, 6));
		}
	}

	// Test setting user data on shapes
	[Fact]
	public void TestShapeUserData()
	{
		const float cRadius = 2.0f;

		// Create a sphere with user data
		SphereShapeSettings sphere_settings = new SphereShapeSettings(cRadius);
		sphere_settings.mUserData = 0x1234567887654321;
		Shape sphere = sphere_settings.Create().Get();
		CHECK(sphere.GetUserData() == 0x1234567887654321);

		// Change the user data
		sphere.SetUserData(0x5678123443218765);
		CHECK(sphere.GetUserData() == 0x5678123443218765);

		MemoryStream data = new MemoryStream();

		// Write sphere to a binary stream
		{
			StreamOutWrapper stream_out = new StreamOutWrapper(data);
			sphere.SaveBinaryState(stream_out);
		}

		// Destroy the sphere
		sphere = null;

		data.Position = 0; // The stringstream read position starts at the beginning

		// Read sphere from binary stream
		{
			StreamInWrapper stream_in = new StreamInWrapper(data);
			sphere = Shape.sRestoreFromBinaryState(stream_in).Get();
		}

		// Check that the sphere and its user data was preserved
		CHECK(sphere.GetType() == EShapeType.Convex);
		CHECK(sphere.GetSubType() == EShapeSubType.Sphere);
		CHECK(sphere.GetUserData() == 0x5678123443218765);
		CHECK(((SphereShape)sphere).GetRadius() == cRadius);
	}

	// Test setting user data on shapes
	[Fact]
	public void TestIsValidSubShapeID()
	{
		MutableCompoundShapeSettings shape1_settings = new MutableCompoundShapeSettings();
		CompoundShape shape1 = (CompoundShape)shape1_settings.Create().Get();

		MutableCompoundShapeSettings shape2_settings = new MutableCompoundShapeSettings();
		shape2_settings.AddShape(Vec3.sZero(), Quat.sIdentity(), new SphereShape(1.0f));
		shape2_settings.AddShape(Vec3.sZero(), Quat.sIdentity(), new SphereShape(1.0f));
		shape2_settings.AddShape(Vec3.sZero(), Quat.sIdentity(), new SphereShape(1.0f));
		CompoundShape shape2 = (CompoundShape)shape2_settings.Create().Get();

		// Get sub shape IDs of shape 2 and test if they're valid
		SubShapeID sub_shape1 = shape2.GetSubShapeIDFromIndex(0, new SubShapeIDCreator()).GetID();
		CHECK(shape2.IsSubShapeIDValid(sub_shape1));
		SubShapeID sub_shape2 = shape2.GetSubShapeIDFromIndex(1, new SubShapeIDCreator()).GetID();
		CHECK(shape2.IsSubShapeIDValid(sub_shape2));
		SubShapeID sub_shape3 = shape2.GetSubShapeIDFromIndex(2, new SubShapeIDCreator()).GetID();
		CHECK(shape2.IsSubShapeIDValid(sub_shape3));
		SubShapeID sub_shape4 = shape2.GetSubShapeIDFromIndex(3, new SubShapeIDCreator()).GetID(); // This one doesn't exist
		CHECK(!shape2.IsSubShapeIDValid(sub_shape4));

		// Shape 1 has no parts so these sub shape ID's should not be valid
		CHECK(!shape1.IsSubShapeIDValid(sub_shape1));
		CHECK(!shape1.IsSubShapeIDValid(sub_shape2));
		CHECK(!shape1.IsSubShapeIDValid(sub_shape3));
		CHECK(!shape1.IsSubShapeIDValid(sub_shape4));
	}

	private const uint32 TestOutOfSubShapeIDBits_cHeightFieldSamples = 1024;
	private const int TestOutOfSubShapeIDBits_cNumBitsPerCompound = 4;

	// Test that an error is reported when we run out of sub shape bits
	[Fact]
	public void TestOutOfSubShapeIDBits()
	{
		// Create a heightfield
		float[] samples = new float[TestOutOfSubShapeIDBits_cHeightFieldSamples * TestOutOfSubShapeIDBits_cHeightFieldSamples];
		new Span<float>(samples).Clear();
		Shape previous_shape = new HeightFieldShapeSettings(samples, Vec3.sZero(), Vec3.sOne(), TestOutOfSubShapeIDBits_cHeightFieldSamples).Create().Get();

		// Calculate the amount of bits needed to address all triangles in the heightfield
		uint num_bits = 32 - CountLeadingZeros((TestOutOfSubShapeIDBits_cHeightFieldSamples - 1) * (TestOutOfSubShapeIDBits_cHeightFieldSamples - 1) * 2);

		for (;;)
		{
			// Check that the total sub shape ID bits up to this point is correct
			CHECK(previous_shape.GetSubShapeIDBitsRecursive() == num_bits);

			// Create a compound with a number of sub shapes
			StaticCompoundShapeSettings compound_settings = new StaticCompoundShapeSettings();
			for (int i = 0; i < (1 << TestOutOfSubShapeIDBits_cNumBitsPerCompound) ; ++i)
				compound_settings.AddShape(new Vec3((float)i, 0, 0), Quat.sIdentity(), previous_shape);
			Result<Shape> result = compound_settings.Create();
			num_bits += TestOutOfSubShapeIDBits_cNumBitsPerCompound;

			if (num_bits < SubShapeID.MaxBits)
			{
				// Creation should have succeeded
				CHECK(result.IsValid());
				previous_shape = result.Get();
			}
			else
			{
				// Creation should have failed because we ran out of bits
				CHECK(!result.IsValid());
				break;
			}
		}
	}

	[Fact]
	public void TestEmptyMutableCompound()
	{
		// Create empty shape
		MutableCompoundShape mutable_compound = new MutableCompoundShape();

		// A non-identity rotation
		Quat rotation = Quat.sRotation(Vec3.sReplicate(1.0f / Sqrt(3.0f)), 0.1f * JPH_PI);

		// Check that local bounding box is a single point
		AABox bounds1 = mutable_compound.GetLocalBounds();
		CHECK(bounds1 == new AABox(Vec3.sZero(), Vec3.sZero()));

		// Check that get world space bounds returns a single point
		Vec3 vec3_pos = new Vec3(100, 200, 300);
		AABox bounds2 = mutable_compound.GetWorldSpaceBounds(Mat44.sRotationTranslation(rotation, vec3_pos), new Vec3(1, 2, 3));
		CHECK(bounds2 == new AABox(vec3_pos, vec3_pos));

		// Check that get world space bounds returns a single point for double precision parameters
		AABox bounds3 = mutable_compound.GetWorldSpaceBounds(DMat44.sRotationTranslation(rotation, new DVec3(vec3_pos)), new Vec3(1, 2, 3));
		CHECK(bounds3 == new AABox(vec3_pos, vec3_pos));

		// Add a shape
		mutable_compound.AddShape(Vec3.sZero(), Quat.sIdentity(), new BoxShape(Vec3.sReplicate(1.0f)));
		AABox bounds4 = mutable_compound.GetLocalBounds();
		CHECK(bounds4 == new AABox(Vec3.sReplicate(-1.0f), Vec3.sReplicate(1.0f)));

		// Remove it again
		mutable_compound.RemoveShape(0);

		// Check that the bounding box has zero size again
		AABox bounds5 = mutable_compound.GetLocalBounds();
		CHECK(bounds5 == new AABox(Vec3.sZero(), Vec3.sZero()));
	}

	[Fact]
	public void TestSaveMeshShape()
	{
		// Create an n x n grid of triangles
		const int n = 10;
		const float s = 0.1f;
		TriangleList triangles = new TriangleList();
		for (int z = 0; z < n; ++z)
			for (int x = 0; x < n; ++x)
			{
				float fx = s * x - s * n / 2, fz = s * z - s * n / 2;
				triangles.Add(new Triangle(new Vec3(fx, 0, fz), new Vec3(fx, 0, fz + s), new Vec3(fx + s, 0, fz + s)));
				triangles.Add(new Triangle(new Vec3(fx, 0, fz), new Vec3(fx + s, 0, fz + s), new Vec3(fx + s, 0, fz)));
			}
		MeshShapeSettings mesh_settings = new MeshShapeSettings(triangles);
		Shape shape = mesh_settings.Create().Get();

		// Calculate expected bounds
		AABox expected_bounds = new AABox();
		foreach (Triangle t in triangles)
			foreach (Float3 v in t.mV)
				expected_bounds.Encapsulate(new Vec3(v));

		MemoryStream stream = new MemoryStream();

		{
			// Write mesh to stream
			StreamOutWrapper wrapper = new StreamOutWrapper(stream);
			shape.SaveBinaryState(wrapper);
		}

		{
			stream.Position = 0; // The stringstream read position starts at the beginning

			// Read back mesh
			StreamInWrapper iwrapper = new StreamInWrapper(stream);
			Result<Shape> result = Shape.sRestoreFromBinaryState(iwrapper);
			CHECK(result.IsValid());
			MeshShape mesh_shape = (MeshShape)result.Get();

			// Test if it contains the same amount of triangles
			Shape.Stats stats = mesh_shape.GetStats();
			CHECK(stats.mNumTriangles == triangles.Count);

			// Check bounding box
			CHECK(mesh_shape.GetLocalBounds() == expected_bounds);

			// Check if we can hit it with a ray
			RayCastResult hit = new RayCastResult();
			RayCast ray = new RayCast(new Vec3(0.5f * s, 1, 0.25f * s), new Vec3(0, -2, 0)); // Hit in the center of a triangle
			CHECK(mesh_shape.CastRay(ray, new SubShapeIDCreator(), ref hit));
			CHECK(hit.mFraction == 0.5f);
			CHECK(mesh_shape.GetSurfaceNormal(hit.mSubShapeID2, ray.GetPointOnRay(hit.mFraction)) == Vec3.sAxisY());
		}
	}

	[Fact]
	public void TestMeshShapePerTriangleUserData()
	{
		UnitTestRandom random = new UnitTestRandom();

		// Create regular grid of triangles
		TriangleList[] triangles = [new TriangleList(), new TriangleList()];
		for (int x = 0; x < 20; ++x)
			for (int z = 0; z < 20; ++z)
			{
				float x1 = 10.0f * x;
				float z1 = 10.0f * z;
				float x2 = x1 + 10.0f;
				float z2 = z1 + 10.0f;

				Float3 v1 = new Float3(x1, 0, z1);
				Float3 v2 = new Float3(x2, 0, z1);
				Float3 v3 = new Float3(x1, 0, z2);
				Float3 v4 = new Float3(x2, 0, z2);

				uint32 user_data = (uint32)((x << 16) + z);
				triangles[random.Invoke() & 1].Add(new Triangle(v1, v3, v4, 0, user_data));
				triangles[random.Invoke() & 1].Add(new Triangle(v1, v4, v2, 0, user_data | 0x80000000));
			}

		// Create a compound with 2 meshes
		StaticCompoundShapeSettings compound_settings = new StaticCompoundShapeSettings();
		foreach (TriangleList t in triangles)
		{
			// Shuffle the triangles
			PortAlgorithms.Shuffle(t, random);

			// Create mesh
			MeshShapeSettings mesh_settings = new MeshShapeSettings(t);
			mesh_settings.mPerTriangleUserData = true;
			compound_settings.AddShape(Vec3.sZero(), Quat.sIdentity(), mesh_settings.Create().Get());
		}
		Shape compound = compound_settings.Create().Get();

		// Collide the compound with a box to get all triangles back
		Shape box = new BoxShape(Vec3.sReplicate(100.0f));
		AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>();
		CollideShapeSettings settings = new CollideShapeSettings();
		settings.mCollectFacesMode = ECollectFacesMode.CollectFaces;
		CollisionDispatch.sCollideShapeVsShape(box, compound, Vec3.sOne(), Vec3.sOne(), Mat44.sTranslation(new Vec3(100.0f, 0, 100.0f)), Mat44.sIdentity(), new SubShapeIDCreator(), new SubShapeIDCreator(), settings, collector);
		CHECK(collector.mHits.Count == triangles[0].Count + triangles[1].Count);
		foreach (CollideShapeResult r in collector.mHits)
		{
			// Get average vertex
			Vec3 avg = Vec3.sZero();
			foreach (Vec3 v in r.mShape2Face)
				avg += v;

			// Calculate the expected user data
			avg = avg / 30.0f;
			uint x = (uint)avg.GetX();
			uint z = (uint)avg.GetZ();
			uint32 expected_user_data = (x << 16) + z;
			if (avg.GetX() - (float)x > 0.5f)
				expected_user_data |= 0x80000000;

			// Get the leaf shape (mesh shape in this case)
			SubShapeID remainder = new SubShapeID();
			Shape shape = compound.GetLeafShape(r.mSubShapeID2, out remainder);
			JPH.Assert(shape.GetType() == EShapeType.Mesh);

			// Get user data from the triangle that was hit
			uint32 user_data = ((MeshShape)shape).GetTriangleUserData(remainder);

			CHECK(user_data == expected_user_data);
		}
	}

	[Fact]
	public void TestBoxShape()
	{
		{
			// Check half extents must be positive
			BoxShapeSettings box_settings = new BoxShapeSettings(new Vec3(-1, 1, 1));
			CHECK(box_settings.Create().HasError());
		}

		{
			// Check convex radius must be positive
			BoxShapeSettings box_settings = new BoxShapeSettings(Vec3.sReplicate(1.0f), -1.0f);
			CHECK(box_settings.Create().HasError());
		}

		{
			// Create zero sized box
			BoxShapeSettings box_settings = new BoxShapeSettings(Vec3.sZero(), 1.0f);
			BoxShape box = (BoxShape)box_settings.Create().Get();

			// Create another box by using a different constructor
			BoxShape box2 = new BoxShape(Vec3.sZero(), 1.0f);

			// Check convex radius is adjusted to zero
			CHECK(box.GetConvexRadius() == 0.0f);
			CHECK(box2.GetConvexRadius() == 0.0f);

			// Check that it successfully rests on a floor
			PhysicsTestContext c = new PhysicsTestContext();
			c.CreateFloor();

			// Override speculative contact distance and penetration slop to 0 so that we land exactly at (0, 0, 0)
			PhysicsSettings settings = new PhysicsSettings();
			settings.mSpeculativeContactDistance = 0.0f;
			settings.mPenetrationSlop = 0.0f;
			c.GetSystem().SetPhysicsSettings(settings);

			// Create bodies and check it lands on the floor
			BodyCreationSettings bcs = new BodyCreationSettings();
			bcs.SetShape(box);
			bcs.mOverrideMassProperties = EOverrideMassProperties.MassAndInertiaProvided;
			bcs.mMassPropertiesOverride.mMass = 1.0f;
			bcs.mMassPropertiesOverride.mInertia = Mat44.sIdentity();
			bcs.mPosition = new RVec3(0, 1, 0);
			bcs.mObjectLayer = Layers.MOVING;
			Body body1 = c.CreateBody(bcs, EActivation.Activate);
			bcs.mPosition = new RVec3(1, 1, 0);
			bcs.SetShape(box2);
			Body body2 = c.CreateBody(bcs, EActivation.Activate);
			c.Simulate(1.0f);
			CHECK_APPROX_EQUAL(body1.GetPosition(), RVec3.sZero());
			CHECK_APPROX_EQUAL(body2.GetPosition(), new RVec3(1, 0, 0));
		}
	}

	[Fact]
	public void TestCylinderShape()
	{
		{
			// Check half height must be positive
			CylinderShapeSettings cylinder_settings = new CylinderShapeSettings(-1.0f, 1.0f, 1.0f);
			CHECK(cylinder_settings.Create().HasError());
		}

		{
			// Check radius must be positive
			CylinderShapeSettings cylinder_settings = new CylinderShapeSettings(1.0f, -1.0f, 1.0f);
			CHECK(cylinder_settings.Create().HasError());
		}

		{
			// Check convex radius must be positive
			CylinderShapeSettings cylinder_settings = new CylinderShapeSettings(1.0f, 1.0f, -1.0f);
			CHECK(cylinder_settings.Create().HasError());
		}

		{
			// Create zero sized cylinder
			CylinderShapeSettings cylinder_settings = new CylinderShapeSettings(0.0f, 0.0f, 1.0f);
			CylinderShape cylinder = (CylinderShape)cylinder_settings.Create().Get();

			// Create another cylinder by using a different constructor
			CylinderShape cylinder2 = new CylinderShape(0.0f, 0.0f, 1.0f);

			// Check convex radius is adjusted to zero
			CHECK(cylinder.GetConvexRadius() == 0.0f);
			CHECK(cylinder2.GetConvexRadius() == 0.0f);

			// Check that it successfully rests on a floor
			PhysicsTestContext c = new PhysicsTestContext();
			c.CreateFloor();

			// Override speculative contact distance and penetration slop to 0 so that we land exactly at (0, 0, 0)
			PhysicsSettings settings = new PhysicsSettings();
			settings.mSpeculativeContactDistance = 0.0f;
			settings.mPenetrationSlop = 0.0f;
			c.GetSystem().SetPhysicsSettings(settings);

			// Create bodies and check it lands on the floor
			BodyCreationSettings bcs = new BodyCreationSettings();
			bcs.SetShape(cylinder);
			bcs.mOverrideMassProperties = EOverrideMassProperties.MassAndInertiaProvided;
			bcs.mMassPropertiesOverride.mMass = 1.0f;
			bcs.mMassPropertiesOverride.mInertia = Mat44.sIdentity();
			bcs.mPosition = new RVec3(0, 1, 0);
			bcs.mObjectLayer = Layers.MOVING;
			Body body1 = c.CreateBody(bcs, EActivation.Activate);
			bcs.mPosition = new RVec3(1, 1, 0);
			bcs.SetShape(cylinder2);
			Body body2 = c.CreateBody(bcs, EActivation.Activate);
			c.Simulate(1.0f);
			CHECK_APPROX_EQUAL(body1.GetPosition(), RVec3.sZero());
			CHECK_APPROX_EQUAL(body2.GetPosition(), new RVec3(1, 0, 0));
		}
	}

	[Fact]
	public void TestTaperedCylinderShape()
	{
		{
			// Check half height must be positive
			TaperedCylinderShapeSettings cylinder_settings = new TaperedCylinderShapeSettings(-1.0f, 1.0f, 0.1f, 1.0f); // Top != bottom or else we'll be creating a CylinderShape instead
			CHECK(cylinder_settings.Create().HasError());
		}

		{
			// Check top radius must be positive
			TaperedCylinderShapeSettings cylinder_settings = new TaperedCylinderShapeSettings(1.0f, -1.0f, 0.1f, 1.0f); // Top != bottom or else we'll be creating a CylinderShape instead
			CHECK(cylinder_settings.Create().HasError());
		}

		{
			// Check bottom radius must be positive
			TaperedCylinderShapeSettings cylinder_settings = new TaperedCylinderShapeSettings(1.0f, 1.0f, -0.1f, 1.0f); // Top != bottom or else we'll be creating a CylinderShape instead
			CHECK(cylinder_settings.Create().HasError());
		}

		{
			// Check convex radius must be positive
			TaperedCylinderShapeSettings cylinder_settings = new TaperedCylinderShapeSettings(1.0f, 1.0f, 0.1f, -1.0f); // Top != bottom or else we'll be creating a CylinderShape instead
			CHECK(cylinder_settings.Create().HasError());
		}

		{
			// Create zero sized cylinder
			TaperedCylinderShapeSettings cylinder_settings = new TaperedCylinderShapeSettings(1.0e-12f, 0.0f, 1.0e-12f, 1.0f); // Top != bottom or else we'll be creating a CylinderShape instead
			TaperedCylinderShape cylinder = (TaperedCylinderShape)cylinder_settings.Create().Get();

			// Check convex radius is adjusted to zero
			CHECK(cylinder.GetConvexRadius() == 0.0f);

			// Check that it successfully rests on a floor
			PhysicsTestContext c = new PhysicsTestContext();
			c.CreateFloor();

			// Override speculative contact distance and penetration slop to 0 so that we land exactly at (0, 0, 0)
			PhysicsSettings settings = new PhysicsSettings();
			settings.mSpeculativeContactDistance = 0.0f;
			settings.mPenetrationSlop = 0.0f;
			c.GetSystem().SetPhysicsSettings(settings);

			// Create bodies and check it lands on the floor
			BodyCreationSettings bcs = new BodyCreationSettings();
			bcs.SetShape(cylinder);
			bcs.mOverrideMassProperties = EOverrideMassProperties.MassAndInertiaProvided;
			bcs.mMassPropertiesOverride.mMass = 1.0f;
			bcs.mMassPropertiesOverride.mInertia = Mat44.sIdentity();
			bcs.mPosition = new RVec3(0, 1, 0);
			bcs.mObjectLayer = Layers.MOVING;
			Body body1 = c.CreateBody(bcs, EActivation.Activate);
			c.Simulate(1.0f);
			CHECK_APPROX_EQUAL(body1.GetPosition(), RVec3.sZero());
		}
	}

	// Test that the support function of a triangle with convex radius doesn't count the convex radius twice
	[Fact]
	public void TestTriangleShapeConvexRadius()
	{
		const float cRadius = 0.03f;
		Vec3 cUp = Vec3.sAxisY();

		// Triangle in the XZ plane
		TriangleShape triangle = (TriangleShape)new TriangleShapeSettings(new Vec3(-1, 0, -1), new Vec3(1, 0, -1), new Vec3(0, 0, 1), cRadius).Create().Get();
		CHECK(triangle.GetLocalBounds().mMax.GetY() == cRadius);

		foreach (float scale in new float[] { 1.0f, 2.0f, -2.0f })
		{
			Vec3 scale3 = Vec3.sReplicate(scale);
			float scaled_radius = MathF.Abs(scale) * cRadius;

			ConvexShape.SupportBuffer buffer = new ConvexShape.SupportBuffer();

			// Including the convex radius: support point should include the radius and convex radius should be 0
			ConvexShape.Support support = triangle.GetSupportFunction(ConvexShape.ESupportMode.IncludeConvexRadius, ref buffer, scale3);
			CHECK(support.GetConvexRadius() == 0.0f);
			CHECK_APPROX_EQUAL(support.GetSupport(cUp).Dot(cUp), scaled_radius);

			// Excluding the convex radius: support point should not include the radius and convex radius should be returned separately
			support = triangle.GetSupportFunction(ConvexShape.ESupportMode.ExcludeConvexRadius, ref buffer, scale3);
			CHECK_APPROX_EQUAL(support.GetConvexRadius(), scaled_radius);
			CHECK_APPROX_EQUAL(support.GetSupport(cUp).Dot(cUp), 0.0f);

			// Default: support point + convex radius should match the shape
			support = triangle.GetSupportFunction(ConvexShape.ESupportMode.Default, ref buffer, scale3);
			CHECK_APPROX_EQUAL(support.GetSupport(cUp).Dot(cUp) + support.GetConvexRadius(), scaled_radius);
		}

		// Collide against a horizontal plane at height inPlaneY (solid below)
		var collide_vs_plane = (float inPlaneY, out CollideShapeResult outHit) => {
			outHit = default;
			Shape plane = new PlaneShape(new Plane(Vec3.sAxisY(), -inPlaneY));
			CollideShapeSettings settings = new CollideShapeSettings();
			ClosestHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new ClosestHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>();
			CollisionDispatch.sCollideShapeVsShape(triangle, plane, Vec3.sOne(), Vec3.sOne(), Mat44.sIdentity(), Mat44.sIdentity(), new SubShapeIDCreator(), new SubShapeIDCreator(), settings, collector);
			if (collector.HadHit())
				outHit = collector.mHit;
			return collector.HadHit();
		};

		CollideShapeResult hit = new CollideShapeResult();

		// Plane is 0.03 below the inflated triangle, should not collide
		CHECK(!collide_vs_plane(-0.06f, out hit));

		// Plane is 0.01 above the lowest point of the inflated triangle
		CHECK(collide_vs_plane(-0.02f, out hit));
		CHECK_APPROX_EQUAL(hit.mPenetrationDepth, 0.01f);
		CHECK_APPROX_EQUAL(hit.mContactPointOn1.GetY(), -cRadius);
		CHECK_APPROX_EQUAL(hit.mContactPointOn2.GetY(), -0.02f);
	}

	// Test that a RotatedTranslatedShape correctly passes the scale to its inner shape when colliding with soft body vertices
	[Fact]
	public void TestRotatedTranslatedShapeCollideSoftBodyVertices()
	{
		const int cCollidingShapeIndex = 7;

		// Box rotated 90 degrees around Y, scaled non-uniformly so that it is 4 units wide along X
		Shape box = new BoxShape(Vec3.sOne(), 0.0f);
		Shape rt = new RotatedTranslatedShape(Vec3.sZero(), Quat.sRotation(Vec3.sAxisY(), 0.5f * JPH_PI), box);
		Vec3 cScale = new Vec3(2, 1, 1);
		AABox bounds = rt.GetWorldSpaceBounds(Mat44.sIdentity(), cScale);
		CHECK_APPROX_EQUAL(bounds.mMin, new Vec3(-2, -1, -1));
		CHECK_APPROX_EQUAL(bounds.mMax, new Vec3(2, 1, 1));

		// Vertex inside the scaled shape, 0.5 from the +X face
		SoftBodyVertex v = new SoftBodyVertex();
		v.mPreviousPosition = v.mPosition = new Vec3(1.5f, 0, 0);
		v.mVelocity = Vec3.sZero();
		v.mInvMass = 1.0f;
		v.ResetCollision();
		rt.CollideSoftBodyVertices(Mat44.sIdentity(), cScale, new CollideSoftBodyVertexIterator(ref v), 1, cCollidingShapeIndex);
		CHECK(v.mCollidingShapeIndex == cCollidingShapeIndex);
		CHECK_APPROX_EQUAL(v.mLargestPenetration, 0.5f);
		CHECK_APPROX_EQUAL(v.mCollisionPlane.GetNormal(), Vec3.sAxisX());
	}
}
