// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class TransformedShapeTests
{
	[Fact]
	public void TestTransformedShape()
	{
		Vec3 halfExtents = new(0.5f, 1.0f, 1.5f);
		Vec3 scale = new(-2, 3, 4);
		Vec3 rtshapeTranslation = new(1, 3, 5);
		Quat rtshapeRotation = Quat.sRotation(new Vec3(1, 2, 3).Normalized(), 0.25f * JPH_PI);
		RVec3 translation = new(13, 9, 7);
		Quat rotation = Quat.sRotation(Vec3.sAxisY(), 0.5f * JPH_PI); // A rotation of 90 degrees in order to not shear the shape

		PhysicsMaterialSimple material = new("Test Material", Color.sRed);

		// Create a scaled, rotated and translated box
		BoxShapeSettings boxSettings = new(halfExtents, 0.0f, material);
		// box_settings.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)
		ScaledShapeSettings scaleSettings = new(boxSettings, scale);
		// scale_settings.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)
		RotatedTranslatedShapeSettings rtshapeSettings = new(rtshapeTranslation, rtshapeRotation, scaleSettings);
		// rtshape_settings.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)

		// Create a body with this shape
		PhysicsTestContext c = new();
		Body body = c.CreateBody(rtshapeSettings, translation, rotation, EMotionType.Static, EMotionQuality.Discrete, 0, EActivation.DontActivate);

		// Collect the leaf shape transform
		AllHitCollisionCollector<TransformedShape, CollisionCollectorTraitsCollideShape> collector = new();
		c.GetSystem().GetNarrowPhaseQuery().CollectTransformedShapes(AABox.sBiggest(), collector);

		// Check that there is exactly 1 shape
		CHECK(collector.mHits.Count == 1);
		ref TransformedShape ts = ref CollectionsMarshal.AsSpan(collector.mHits)[0];

		// Check that we got the leaf shape: box
		CHECK(ts.mShape == boxSettings.Create().Get());

		// Check that its transform matches the transform that we provided
		RMat44 calcTransform = RMat44.sRotationTranslation(rotation, translation) * Mat44.sRotationTranslation(rtshapeRotation, rtshapeTranslation) * RMat44.sScale(scale);
		CHECK_APPROX_EQUAL(calcTransform, ts.GetWorldTransform());

		// Check that all corner points are in the bounding box
		AABox aabox = ts.GetWorldSpaceBounds();
		Vec3[] corners = {
			new Vec3(-0.99f, -0.99f, -0.99f) * halfExtents,
			new Vec3( 0.99f, -0.99f, -0.99f) * halfExtents,
			new Vec3(-0.99f,  0.99f, -0.99f) * halfExtents,
			new Vec3( 0.99f,  0.99f, -0.99f) * halfExtents,
			new Vec3(-0.99f, -0.99f,  0.99f) * halfExtents,
			new Vec3( 0.99f, -0.99f,  0.99f) * halfExtents,
			new Vec3(-0.99f,  0.99f,  0.99f) * halfExtents,
			new Vec3( 0.99f,  0.99f,  0.99f) * halfExtents
		};
		foreach (Vec3 corner in corners)
		{
			CHECK(aabox.Contains(calcTransform * corner));
			CHECK(!aabox.Contains(calcTransform * (2 * corner))); // Check that points twice as far away are not in the box
		}

		// Now pick a point on the box near the edge in local space, determine a raycast that hits it
		Vec3 pointOnBox = new(halfExtents.GetX() - 0.01f, halfExtents.GetY() - 0.01f, halfExtents.GetZ());
		Vec3 normalOnBox = new(0, 0, 1);
		Vec3 rayDirectionLocal = new(1, 1, -1);

		// Transform to world space and do the raycast
		Vec3 rayStartLocal = pointOnBox - rayDirectionLocal;
		Vec3 rayEndLocal = pointOnBox + rayDirectionLocal;
		RVec3 rayStartWorld = calcTransform * rayStartLocal;
		RVec3 rayEndWorld = calcTransform * rayEndLocal;
		Vec3 rayDirectionWorld = rayEndWorld - rayStartWorld;
		RRayCast rayInWorld = new(rayStartWorld, rayDirectionWorld);
		RayCastResult hit = new();
		ts.CastRay(rayInWorld, ref hit);

		// Check the hit result
		CHECK_APPROX_EQUAL(hit.mFraction, 0.5f);
		CHECK(hit.mBodyID == body.GetID());
		CHECK(ts.GetMaterial(hit.mSubShapeID2) == material);
		Vec3 worldSpaceNormal = ts.GetWorldSpaceSurfaceNormal(hit.mSubShapeID2, rayInWorld.GetPointOnRay(hit.mFraction));
		Vec3 expectedNormal = (calcTransform.GetDirectionPreservingMatrix() * normalOnBox).Normalized();
		CHECK_APPROX_EQUAL(worldSpaceNormal, expectedNormal);

		// Reset the transform to identity and check that it worked
		ts.SetWorldTransform(RMat44.sIdentity());
		CHECK_APPROX_EQUAL(ts.GetWorldTransform(), RMat44.sIdentity());

		// Set the calculated world transform again to see if getting/setting a transform is symmetric
		ts.SetWorldTransform(calcTransform);
		CHECK_APPROX_EQUAL(calcTransform, ts.GetWorldTransform());
	}
}
