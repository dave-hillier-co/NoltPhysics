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
			TaperedCapsuleShapeSettings taperedSettings = new(2.0f, 1.0f, 3.0f);
			Result<Shape> result = taperedSettings.Create();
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
			TaperedCapsuleShapeSettings capsuleSettings = new(2.0f, 1.0f, 1.0f);
			Result<Shape> result = capsuleSettings.Create();
			CHECK(result.IsValid());
			CHECK(result.Get().GetSubType() == EShapeSubType.Capsule);
			CapsuleShape capsule = (CapsuleShape)result.Get();
			CHECK(capsule.GetRadius() == 1.0f);
			CHECK(capsule.GetHalfHeightOfCylinder() == 2.0f);
		}

		{
			// One sphere containing the other turns into a sphere
			TaperedCapsuleShapeSettings sphereSettings = new(1.0f, 2.0f, 4.0f);
			Result<Shape> result = sphereSettings.Create();
			CHECK(result.IsValid());
			CHECK(result.Get().GetSubType() == EShapeSubType.RotatedTranslated);
			RotatedTranslatedShape rtShape = (RotatedTranslatedShape)result.Get();
			CHECK(rtShape.GetInnerShape().GetSubType() == EShapeSubType.Sphere);
			CHECK(rtShape.GetPosition() == new Vec3(0, -1.0f, 0));
			SphereShape sphere = (SphereShape)rtShape.GetInnerShape();
			CHECK(sphere.GetRadius() == 4.0f);
		}

		{
			// Sphere without offset
			TaperedCapsuleShapeSettings sphereSettings = new(0.0f, 4.0f, 2.0f);
			Result<Shape> result = sphereSettings.Create();
			CHECK(result.IsValid());
			CHECK(result.Get().GetSubType() == EShapeSubType.Sphere);
			SphereShape sphere = (SphereShape)result.Get();
			CHECK(sphere.GetRadius() == 4.0f);
		}
	}
}
