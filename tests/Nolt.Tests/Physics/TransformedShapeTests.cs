// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class TransformedShapeTests
{
	[Fact]
	public void TestTransformedShape()
	{
		Vec3 half_extents = new Vec3(0.5f, 1.0f, 1.5f);
		Vec3 scale = new Vec3(-2, 3, 4);
		Vec3 rtshape_translation = new Vec3(1, 3, 5);
		Quat rtshape_rotation = Quat.sRotation(new Vec3(1, 2, 3).Normalized(), 0.25f * JPH_PI);
		RVec3 translation = new RVec3(13, 9, 7);
		Quat rotation = Quat.sRotation(Vec3.sAxisY(), 0.5f * JPH_PI); // A rotation of 90 degrees in order to not shear the shape

		PhysicsMaterialSimple material = new PhysicsMaterialSimple("Test Material", Color.sRed);

		// Create a scaled, rotated and translated box
		BoxShapeSettings box_settings = new BoxShapeSettings(half_extents, 0.0f, material);
		// box_settings.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)
		ScaledShapeSettings scale_settings = new ScaledShapeSettings(box_settings, scale);
		// scale_settings.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)
		RotatedTranslatedShapeSettings rtshape_settings = new RotatedTranslatedShapeSettings(rtshape_translation, rtshape_rotation, scale_settings);
		// rtshape_settings.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)

		// Create a body with this shape
		PhysicsTestContext c = new PhysicsTestContext();
		Body body = c.CreateBody(rtshape_settings, translation, rotation, EMotionType.Static, EMotionQuality.Discrete, 0, EActivation.DontActivate);

		// Collect the leaf shape transform
		AllHitCollisionCollector<TransformedShape, CollisionCollectorTraitsCollideShape> collector = new AllHitCollisionCollector<TransformedShape, CollisionCollectorTraitsCollideShape>();
		c.GetSystem().GetNarrowPhaseQuery().CollectTransformedShapes(AABox.sBiggest(), collector);

		// Check that there is exactly 1 shape
		CHECK(collector.mHits.Count == 1);
		ref TransformedShape ts = ref CollectionsMarshal.AsSpan(collector.mHits)[0];

		// Check that we got the leaf shape: box
		CHECK(ts.mShape == box_settings.Create().Get());

		// Check that its transform matches the transform that we provided
		RMat44 calc_transform = RMat44.sRotationTranslation(rotation, translation) * Mat44.sRotationTranslation(rtshape_rotation, rtshape_translation) * RMat44.sScale(scale);
		CHECK_APPROX_EQUAL(calc_transform, ts.GetWorldTransform());

		// Check that all corner points are in the bounding box
		AABox aabox = ts.GetWorldSpaceBounds();
		Vec3[] corners = {
			new Vec3(-0.99f, -0.99f, -0.99f) * half_extents,
			new Vec3( 0.99f, -0.99f, -0.99f) * half_extents,
			new Vec3(-0.99f,  0.99f, -0.99f) * half_extents,
			new Vec3( 0.99f,  0.99f, -0.99f) * half_extents,
			new Vec3(-0.99f, -0.99f,  0.99f) * half_extents,
			new Vec3( 0.99f, -0.99f,  0.99f) * half_extents,
			new Vec3(-0.99f,  0.99f,  0.99f) * half_extents,
			new Vec3( 0.99f,  0.99f,  0.99f) * half_extents
		};
		foreach (Vec3 corner in corners)
		{
			CHECK(aabox.Contains(calc_transform * corner));
			CHECK(!aabox.Contains(calc_transform * (2 * corner))); // Check that points twice as far away are not in the box
		}

		// Now pick a point on the box near the edge in local space, determine a raycast that hits it
		Vec3 point_on_box = new Vec3(half_extents.GetX() - 0.01f, half_extents.GetY() - 0.01f, half_extents.GetZ());
		Vec3 normal_on_box = new Vec3(0, 0, 1);
		Vec3 ray_direction_local = new Vec3(1, 1, -1);

		// Transform to world space and do the raycast
		Vec3 ray_start_local = point_on_box - ray_direction_local;
		Vec3 ray_end_local = point_on_box + ray_direction_local;
		RVec3 ray_start_world = calc_transform * ray_start_local;
		RVec3 ray_end_world = calc_transform * ray_end_local;
		Vec3 ray_direction_world = ray_end_world - ray_start_world;
		RRayCast ray_in_world = new RRayCast(ray_start_world, ray_direction_world);
		RayCastResult hit = new RayCastResult();
		ts.CastRay(ray_in_world, ref hit);

		// Check the hit result
		CHECK_APPROX_EQUAL(hit.mFraction, 0.5f);
		CHECK(hit.mBodyID == body.GetID());
		CHECK(ts.GetMaterial(hit.mSubShapeID2) == material);
		Vec3 world_space_normal = ts.GetWorldSpaceSurfaceNormal(hit.mSubShapeID2, ray_in_world.GetPointOnRay(hit.mFraction));
		Vec3 expected_normal = (calc_transform.GetDirectionPreservingMatrix() * normal_on_box).Normalized();
		CHECK_APPROX_EQUAL(world_space_normal, expected_normal);

		// Reset the transform to identity and check that it worked
		ts.SetWorldTransform(RMat44.sIdentity());
		CHECK_APPROX_EQUAL(ts.GetWorldTransform(), RMat44.sIdentity());

		// Set the calculated world transform again to see if getting/setting a transform is symmetric
		ts.SetWorldTransform(calc_transform);
		CHECK_APPROX_EQUAL(calc_transform, ts.GetWorldTransform());
	}
}
