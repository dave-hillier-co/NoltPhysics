// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class TaperedCapsuleShapeTests
{
	[Fact]
	public void TestConstruction()
	{
		{
			// Regular tapered capsule
			TaperedCapsuleShapeSettings tapered_settings = new TaperedCapsuleShapeSettings(2.0f, 1.0f, 3.0f);
			Result<Shape> result = tapered_settings.Create();
			CHECK(result.IsValid());
			Shape shape = result.Get();
			CHECK(shape.GetSubType() == EShapeSubType.TaperedCapsule);
			TaperedCapsuleShape tapered = (TaperedCapsuleShape)shape;
			CHECK(tapered.GetTopRadius() == 1.0f);
			CHECK(tapered.GetBottomRadius() == 3.0f);
			CHECK(tapered.GetHalfHeight() == 2.0f);
		}

		{
			// Equal radii turns into a capsule
			TaperedCapsuleShapeSettings capsule_settings = new TaperedCapsuleShapeSettings(2.0f, 1.0f, 1.0f);
			Result<Shape> result = capsule_settings.Create();
			CHECK(result.IsValid());
			CHECK(result.Get().GetSubType() == EShapeSubType.Capsule);
			CapsuleShape capsule = (CapsuleShape)result.Get();
			CHECK(capsule.GetRadius() == 1.0f);
			CHECK(capsule.GetHalfHeightOfCylinder() == 2.0f);
		}

		{
			// One sphere containing the other turns into a sphere
			TaperedCapsuleShapeSettings sphere_settings = new TaperedCapsuleShapeSettings(1.0f, 2.0f, 4.0f);
			Result<Shape> result = sphere_settings.Create();
			CHECK(result.IsValid());
			CHECK(result.Get().GetSubType() == EShapeSubType.RotatedTranslated);
			RotatedTranslatedShape rt_shape = (RotatedTranslatedShape)result.Get();
			CHECK(rt_shape.GetInnerShape().GetSubType() == EShapeSubType.Sphere);
			CHECK(rt_shape.GetPosition() == new Vec3(0, -1.0f, 0));
			SphereShape sphere = (SphereShape)rt_shape.GetInnerShape();
			CHECK(sphere.GetRadius() == 4.0f);
		}

		{
			// Sphere without offset
			TaperedCapsuleShapeSettings sphere_settings = new TaperedCapsuleShapeSettings(0.0f, 4.0f, 2.0f);
			Result<Shape> result = sphere_settings.Create();
			CHECK(result.IsValid());
			CHECK(result.Get().GetSubType() == EShapeSubType.Sphere);
			SphereShape sphere = (SphereShape)result.Get();
			CHECK(sphere.GetRadius() == 4.0f);
		}
	}
}
