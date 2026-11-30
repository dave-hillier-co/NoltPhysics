// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class TaperedCylinderShapeTests
{
	[Fact]
	public void TestConstruction()
	{
		{
			// Regular tapered cylinder
			TaperedCylinderShapeSettings taperedSettings = new(2.0f, 1.0f, 3.0f, 0.01f);
			Result<Shape> result = taperedSettings.Create();
			CHECK(result.IsValid());
			Shape shape = result.Get();
			CHECK(shape.GetSubType() == EShapeSubType.TaperedCylinder);
			TaperedCylinderShape tapered = (TaperedCylinderShape)shape;
			CHECK(tapered.GetTopRadius() == 1.0f);
			CHECK(tapered.GetBottomRadius() == 3.0f);
			CHECK(tapered.GetHalfHeight() == 2.0f);
			CHECK(tapered.GetConvexRadius() == 0.01f);
		}

		{
			// Equal radii turns into a cylinder
			TaperedCylinderShapeSettings cylinderSettings = new(2.0f, 1.0f, 1.0f, 0.01f);
			Result<Shape> result = cylinderSettings.Create();
			CHECK(result.IsValid());
			CHECK(result.Get().GetSubType() == EShapeSubType.Cylinder);
			CylinderShape cylinder = (CylinderShape)result.Get();
			CHECK(cylinder.GetRadius() == 1.0f);
			CHECK(cylinder.GetHalfHeight() == 2.0f);
			CHECK(cylinder.GetConvexRadius() == 0.01f);
		}
	}

	[Fact]
	public void TestMassAndInertia()
	{
		const float Density = 3.0f;
		const float Radius = 5.0f;
		const float Height = 7.0f;

		TaperedCylinderShapeSettings settings1 = new(0.5f * Height, Radius, 0.0f, 0.0f);
		settings1.SetDensity(Density);

		TaperedCylinderShapeSettings settings2 = new(0.5f * Height, 0.0f, Radius, 0.0f);
		settings2.SetDensity(Density);

		TaperedCylinderShape cylinder1 = (TaperedCylinderShape)settings1.Create().Get();
		TaperedCylinderShape cylinder2 = (TaperedCylinderShape)settings2.Create().Get();

		// Check accessors
		CHECK(cylinder1.GetTopRadius() == Radius);
		CHECK(cylinder1.GetBottomRadius() == 0.0f);
		CHECK(cylinder1.GetConvexRadius() == 0.0f);
		CHECK_APPROX_EQUAL(cylinder1.GetHalfHeight(), 0.5f * Height);

		MassProperties m1 = cylinder1.GetMassProperties();
		MassProperties m2 = cylinder2.GetMassProperties();

		// Mass/inertia is the same for both shapes because they are mirrored versions (inertia is calculated from COM)
		CHECK_APPROX_EQUAL(m1.mMass, m2.mMass);
		CHECK_APPROX_EQUAL(m1.mInertia, m2.mInertia);

		// Center of mass for a cone is at 1/4 h (if cone runs from -h/2 to h/2)
		// See: https://www.miniphysics.com/uy1-centre-of-mass-of-a-cone.html
		Vec3 expectedCom1 = new(0, Height / 4.0f, 0);
		Vec3 expectedCom2 = -expectedCom1;
		CHECK_APPROX_EQUAL(cylinder1.GetCenterOfMass(), expectedCom1);
		CHECK_APPROX_EQUAL(cylinder2.GetCenterOfMass(), expectedCom2);

		// Mass of cone
		float expectedMass = Density * JPH_PI * Square(Radius) * Height / 3.0f;
		CHECK_APPROX_EQUAL(expectedMass, m1.mMass);

		// Inertia of cone (according to https://en.wikipedia.org/wiki/List_of_moments_of_inertia)
		float expectedInertiaXx = expectedMass * (3.0f / 20.0f * Square(Radius) + 3.0f / 80.0f * Square(Height));
		float expectedInertiaYy = expectedMass * (3.0f / 10.0f * Square(Radius));
		CHECK_APPROX_EQUAL(expectedInertiaXx, m1.mInertia[0, 0], 1.0e-3f);
		CHECK_APPROX_EQUAL(expectedInertiaYy, m1.mInertia[1, 1], 1.0e-3f);
		CHECK_APPROX_EQUAL(expectedInertiaXx, m1.mInertia[2, 2], 1.0e-3f);
	}

	[Fact]
	public void TestCollidePoint()
	{
		const float TopRadius = 3.0f;
		const float BottomRadius = 5.0f;
		const float HalfHeight = 3.5f;

		Shape shape = new TaperedCylinderShapeSettings(HalfHeight, TopRadius, BottomRadius).Create().Get();

		Action<Vec3Arg> testInside = (Vec3Arg point) =>
		{
			AllHitCollisionCollector<CollidePointResult, CollisionCollectorTraitsCollidePoint> collector = new();
			shape.CollidePoint(point - shape.GetCenterOfMass(), new SubShapeIDCreator(), collector);
			CHECK(collector.mHits.Count == 1);
		};

		Action<Vec3Arg> testOutside = (Vec3Arg point) =>
		{
			AllHitCollisionCollector<CollidePointResult, CollisionCollectorTraitsCollidePoint> collector = new();
			shape.CollidePoint(point - shape.GetCenterOfMass(), new SubShapeIDCreator(), collector);
			CHECK(collector.mHits.Count == 0);
		};

		float epsilon = 1.0e-3f;

		testInside(Vec3.sZero());

		// Top plane
		testInside(new Vec3(0, HalfHeight - epsilon, 0));
		testOutside(new Vec3(0, HalfHeight + epsilon, 0));

		// Bottom plane
		testInside(new Vec3(0, -HalfHeight + epsilon, 0));
		testOutside(new Vec3(0, -HalfHeight - epsilon, 0));

		// COM plane
		testInside(new Vec3(0.5f * (TopRadius + BottomRadius) - epsilon, 0, 0));
		testOutside(new Vec3(0.5f * (TopRadius + BottomRadius) + epsilon, 0, 0));

		// At quarter h above COM plane
		float h = 0.5f * HalfHeight;
		float r = BottomRadius + (TopRadius - BottomRadius) * (h + HalfHeight) / (2.0f * HalfHeight);
		testInside(new Vec3(0, h, r - epsilon));
		testOutside(new Vec3(0, h, r + epsilon));
	}
}
