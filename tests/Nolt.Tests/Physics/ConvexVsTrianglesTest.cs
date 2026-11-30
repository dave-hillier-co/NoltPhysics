// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class ConvexVsTrianglesTest
{
	public const float cEdgeLength = 4.0f;

	private interface ICollider<TSelf> where TSelf : ICollider<TSelf>
	{
		static abstract TSelf Create(SphereShape shape1, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg transform1, Mat44Arg transform2, in SubShapeID subShapeID1, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector);
		void Collide(Vec3Arg v0, Vec3Arg v1, Vec3Arg v2, uint8 activeEdges, in SubShapeID subShapeID2);
	}

	private struct CollideConvexVsTriangles_Adapter : ICollider<CollideConvexVsTriangles_Adapter>
	{
		private CollideConvexVsTriangles mCollider;

		public static CollideConvexVsTriangles_Adapter Create(SphereShape shape1, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg transform1, Mat44Arg transform2, in SubShapeID subShapeID1, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector)
		{
			CollideConvexVsTriangles_Adapter adapter = new();
			adapter.mCollider = new CollideConvexVsTriangles(shape1, scale1, scale2, transform1, transform2, subShapeID1, collideShapeSettings, collector);
			return adapter;
		}

		public void Collide(Vec3Arg v0, Vec3Arg v1, Vec3Arg v2, uint8 activeEdges, in SubShapeID subShapeID2) => mCollider.Collide(v0, v1, v2, activeEdges, subShapeID2);
	}

	private struct CollideSphereVsTriangles_Adapter : ICollider<CollideSphereVsTriangles_Adapter>
	{
		private CollideSphereVsTriangles mCollider;

		public static CollideSphereVsTriangles_Adapter Create(SphereShape shape1, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg transform1, Mat44Arg transform2, in SubShapeID subShapeID1, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector)
		{
			CollideSphereVsTriangles_Adapter adapter = new();
			adapter.mCollider = new CollideSphereVsTriangles(shape1, scale1, scale2, transform1, transform2, subShapeID1, collideShapeSettings, collector);
			return adapter;
		}

		public void Collide(Vec3Arg v0, Vec3Arg v1, Vec3Arg v2, uint8 activeEdges, in SubShapeID subShapeID2) => mCollider.Collide(v0, v1, v2, activeEdges, subShapeID2);
	}

	private static void sCheckCollisionNoHit<Collider>(in CollideShapeSettings settings, Vec3Arg center, float radius, uint8 activeEdges) where Collider : struct, ICollider<Collider>
	{
		// Our sphere
		SphereShape sphere = new(radius);

		// Our default triangle
		Vec3 v1 = new(0, 0, 0);
		Vec3 v2 = new(0, 0, cEdgeLength);
		Vec3 v3 = new(cEdgeLength, 0, 0);

		{
			// Collide sphere
			AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new();
			Collider collider = Collider.Create(sphere, Vec3.sOne(), Vec3.sOne(), Mat44.sTranslation(center), Mat44.sIdentity(), new SubShapeID(), settings, collector);
			collider.Collide(v1, v2, v3, activeEdges, new SubShapeID());
			CHECK(!collector.HadHit());
		}

		// A triangle shape has all edges active, so only test if all edges are active
		if (activeEdges == 0b111)
		{
			// Create the triangle shape
			PhysicsTestContext context = new();
			context.CreateBody(new TriangleShapeSettings(v1, v2, v3), RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, EActivation.DontActivate);

			// Collide sphere
			AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new();
			context.GetSystem().GetNarrowPhaseQuery().CollideShape(sphere, Vec3.sOne(), RMat44.sTranslation(center), settings, RVec3.sZero(), collector);
			CHECK(!collector.HadHit());
		}

		// A mesh shape with a single triangle has all edges active, so only test if all edges are active
		if (activeEdges == 0b111)
		{
			// Create a mesh with a single triangle
			TriangleList triangles = new();
			triangles.Add(new Triangle(v1, v2, v3));
			PhysicsTestContext context = new();
			context.CreateBody(new MeshShapeSettings(triangles), RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, EActivation.DontActivate);

			// Collide sphere
			AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new();
			context.GetSystem().GetNarrowPhaseQuery().CollideShape(sphere, Vec3.sOne(), RMat44.sTranslation(center), settings, RVec3.sZero(), collector);
			CHECK(!collector.HadHit());
		}
	}

	private static void sCheckCollision<Collider>(in CollideShapeSettings inSettings, Vec3Arg center, float radius, uint8 activeEdges, Vec3Arg expectedContactOn1, Vec3Arg expectedContactOn2, Vec3Arg expectedPenetrationAxis, float expectedPenetrationDepth) where Collider : struct, ICollider<Collider>
	{
		// Our sphere
		SphereShape sphere = new(radius);

		// Our default triangle
		Vec3 v1 = new(0, 0, 0);
		Vec3 v2 = new(0, 0, cEdgeLength);
		Vec3 v3 = new(cEdgeLength, 0, 0);

		// A semi random transform for the triangle
		Vec3 translation = new(1, 2, 3);
		Quat rotation = Quat.sRotation(Vec3.sAxisX(), 0.25f * JPH_PI);
		Mat44 transform = Mat44.sRotationTranslation(rotation, translation);
		Mat44 invTransform = transform.InversedRotationTranslation();

		// The transform for the sphere
		Mat44 sphereTransform = transform * Mat44.sTranslation(center);

		// Transform incoming settings
		CollideShapeSettings settings = inSettings;
		settings.mActiveEdgeMovementDirection = transform.Multiply3x3(inSettings.mActiveEdgeMovementDirection);

		// Test the specified collider
		{
			SubShapeID subShapeId1 = new(), subShapeId2 = new();
			subShapeId1.SetValue(123);
			subShapeId2.SetValue(456);

			// Collide sphere
			AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new();
			Collider collider = Collider.Create(sphere, Vec3.sOne(), Vec3.sOne(), sphereTransform, transform, subShapeId1, settings, collector);
			collider.Collide(v1, v2, v3, activeEdges, subShapeId2);

			// Test result
			CHECK(collector.mHits.Count == 1);
			CollideShapeResult hit = collector.mHits[0];
			CHECK(hit.mBodyID2 == new BodyID());
			CHECK(hit.mSubShapeID1.GetValue() == subShapeId1.GetValue());
			CHECK(hit.mSubShapeID2.GetValue() == subShapeId2.GetValue());
			Vec3 contact1 = invTransform * hit.mContactPointOn1;
			Vec3 contact2 = invTransform * hit.mContactPointOn2;
			Vec3 penAxis = transform.Multiply3x3Transposed(hit.mPenetrationAxis).Normalized();
			Vec3 expectedPenAxis = expectedPenetrationAxis.Normalized();
			CHECK_APPROX_EQUAL(contact1, expectedContactOn1, 1.0e-4f);
			CHECK_APPROX_EQUAL(contact2, expectedContactOn2, 1.0e-4f);
			CHECK_APPROX_EQUAL(penAxis, expectedPenAxis, 1.0e-4f);
			CHECK_APPROX_EQUAL(hit.mPenetrationDepth, expectedPenetrationDepth, 1.0e-4f);
		}

		// A triangle shape has all edges active, so only test if all edges are active
		if (activeEdges == 0b111)
		{
			// Create the triangle shape
			PhysicsTestContext context = new();
			Body body = context.CreateBody(new TriangleShapeSettings(v1, v2, v3), translation, rotation, EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, EActivation.DontActivate);

			// Collide sphere
			AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new();
			context.GetSystem().GetNarrowPhaseQuery().CollideShape(sphere, Vec3.sOne(), sphereTransform, settings, RVec3.sZero(), collector);

			// Test result
			CHECK(collector.mHits.Count == 1);
			CollideShapeResult hit = collector.mHits[0];
			CHECK(hit.mBodyID2 == body.GetID());
			CHECK(hit.mSubShapeID1.GetValue() == new SubShapeID().GetValue());
			CHECK(hit.mSubShapeID2.GetValue() == new SubShapeID().GetValue());
			Vec3 contact1 = invTransform * hit.mContactPointOn1;
			Vec3 contact2 = invTransform * hit.mContactPointOn2;
			Vec3 penAxis = transform.Multiply3x3Transposed(hit.mPenetrationAxis).Normalized();
			Vec3 expectedPenAxis = expectedPenetrationAxis.Normalized();
			CHECK_APPROX_EQUAL(contact1, expectedContactOn1, 1.0e-4f);
			CHECK_APPROX_EQUAL(contact2, expectedContactOn2, 1.0e-4f);
			CHECK_APPROX_EQUAL(penAxis, expectedPenAxis, 1.0e-4f);
			CHECK_APPROX_EQUAL(hit.mPenetrationDepth, expectedPenetrationDepth, 1.0e-4f);
		}

		// A mesh shape with a single triangle has all edges active, so only test if all edges are active
		if (activeEdges == 0b111)
		{
			// Create a mesh with a single triangle
			TriangleList triangles = new();
			triangles.Add(new Triangle(v1, v2, v3));
			PhysicsTestContext context = new();
			Body body = context.CreateBody(new MeshShapeSettings(triangles), translation, rotation, EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, EActivation.DontActivate);

			// Collide sphere
			AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new();
			context.GetSystem().GetNarrowPhaseQuery().CollideShape(sphere, Vec3.sOne(), sphereTransform, settings, RVec3.sZero(), collector);

			// Test result
			CHECK(collector.mHits.Count == 1);
			CollideShapeResult hit = collector.mHits[0];
			CHECK(hit.mBodyID2 == body.GetID());
			CHECK(hit.mSubShapeID1.GetValue() == new SubShapeID().GetValue());
			CHECK(hit.mSubShapeID2.GetValue() != new SubShapeID().GetValue()); // We don't really know what SubShapeID a triangle in the mesh will get, but it should not be invalid
			Vec3 contact1 = invTransform * hit.mContactPointOn1;
			Vec3 contact2 = invTransform * hit.mContactPointOn2;
			Vec3 penAxis = transform.Multiply3x3Transposed(hit.mPenetrationAxis).Normalized();
			Vec3 expectedPenAxis = expectedPenetrationAxis.Normalized();
			CHECK_APPROX_EQUAL(contact1, expectedContactOn1, 1.0e-4f);
			CHECK_APPROX_EQUAL(contact2, expectedContactOn2, 1.0e-4f);
			CHECK_APPROX_EQUAL(penAxis, expectedPenAxis, 1.0e-4f);
			CHECK_APPROX_EQUAL(hit.mPenetrationDepth, expectedPenetrationDepth, 1.0e-4f);
		}
	}

	// Compares CollideShapeResult for two spheres with given positions and radii
	private static void sTestConvexVsTriangles<Collider>() where Collider : struct, ICollider<Collider>
	{
		const float Radius = 0.5f;
		float radiusRS2 = Radius / Sqrt(2.0f);
		const float DistanceToTriangle = 0.1f;
		float distanceToTriangleRS2 = DistanceToTriangle / Sqrt(2.0f);
		const float Epsilon = 1.0e-6f; // A small epsilon to ensure we hit the front side
		const float MaxSeparationDistance = 0.5f;
		const float SeparationDistance = 0.1f;

		// Loop over all possible active edge combinations
		for (uint8 activeEdges = 0; activeEdges <= 0b111; ++activeEdges)
		{
			// Create settings
			CollideShapeSettings settings = new();
			settings.mBackFaceMode = EBackFaceMode.CollideWithBackFaces;

			// Settings with ignore back faces
			CollideShapeSettings settingsNoBf = new();
			settingsNoBf.mBackFaceMode = EBackFaceMode.IgnoreBackFaces;

			// Settings with max separation distance
			CollideShapeSettings settingsMaxDistance = new();
			settingsMaxDistance.mBackFaceMode = EBackFaceMode.CollideWithBackFaces;
			settingsMaxDistance.mMaxSeparationDistance = MaxSeparationDistance;

			{
				// There should be no hit in front of the triangle
				Vec3 sphereCenter = new(0.25f * cEdgeLength, Radius + SeparationDistance, 0.25f * cEdgeLength);
				sCheckCollisionNoHit<Collider>(settings, sphereCenter, Radius, activeEdges);

				// But if there's a max separation distance there should be
				Vec3 expected1 = sphereCenter + new Vec3(0, -Radius, 0);
				Vec3 expected2 = new(0.25f * cEdgeLength, 0, 0.25f * cEdgeLength);
				Vec3 penAxis = new(0, -1, 0);
				float penDepth = -SeparationDistance;
				sCheckCollision<Collider>(settingsMaxDistance, sphereCenter, Radius, activeEdges, expected1, expected2, penAxis, penDepth);
			}

			{
				// But if we go beyond the separation distance we should again have no hit
				Vec3 sphereCenter = new(0.25f * cEdgeLength, Radius + MaxSeparationDistance + SeparationDistance, 0.25f * cEdgeLength);
				sCheckCollisionNoHit<Collider>(settingsMaxDistance, sphereCenter, Radius, activeEdges);
			}

			{
				// There should be no hit in behind the triangle
				Vec3 sphereCenter = new(0.25f * cEdgeLength, -Radius - SeparationDistance, 0.25f * cEdgeLength);
				sCheckCollisionNoHit<Collider>(settings, sphereCenter, Radius, activeEdges);

				// But if there's a max separation distance there should be
				Vec3 expected1 = sphereCenter + new Vec3(0, Radius, 0);
				Vec3 expected2 = new(0.25f * cEdgeLength, 0, 0.25f * cEdgeLength);
				Vec3 penAxis = new(0, 1, 0);
				float penDepth = -SeparationDistance;
				sCheckCollision<Collider>(settingsMaxDistance, sphereCenter, Radius, activeEdges, expected1, expected2, penAxis, penDepth);
			}

			{
				// But if we go beyond the separation distance we should again have no hit
				Vec3 sphereCenter = new(0.25f * cEdgeLength, -Radius - MaxSeparationDistance - SeparationDistance, 0.25f * cEdgeLength);
				sCheckCollisionNoHit<Collider>(settingsMaxDistance, sphereCenter, Radius, activeEdges);
			}

			{
				// Hit interior from front side
				Vec3 expected2 = new(0.25f * cEdgeLength, 0, 0.25f * cEdgeLength);
				Vec3 sphereCenter = expected2 + new Vec3(0, DistanceToTriangle, 0);
				Vec3 expected1 = sphereCenter + new Vec3(0, -Radius, 0);
				Vec3 penAxis = new(0, -1, 0);
				float penDepth = Radius - DistanceToTriangle;
				sCheckCollision<Collider>(settings, sphereCenter, Radius, activeEdges, expected1, expected2, penAxis, penDepth);

				// Ignore back faces should not matter
				sCheckCollision<Collider>(settingsNoBf, sphereCenter, Radius, activeEdges, expected1, expected2, penAxis, penDepth);
			}

			{
				// Hit interior from back side
				Vec3 expected2 = new(0.25f * cEdgeLength, 0, 0.25f * cEdgeLength);
				Vec3 sphereCenter = expected2 + new Vec3(0, -DistanceToTriangle, 0);
				Vec3 expected1 = sphereCenter + new Vec3(0, Radius, 0);
				Vec3 penAxis = new(0, 1, 0);
				float penDepth = Radius - DistanceToTriangle;
				sCheckCollision<Collider>(settings, sphereCenter, Radius, activeEdges, expected1, expected2, penAxis, penDepth);

				// Back face hit should be filtered
				sCheckCollisionNoHit<Collider>(settingsNoBf, sphereCenter, Radius, activeEdges);
			}

			// Loop over possible active edge movement direction permutations
			for (int movementDirection = 0; movementDirection < 3; ++movementDirection)
			{
				switch (movementDirection)
				{
				case 0:
					// Disable the system
					settings.mActiveEdgeMovementDirection = Vec3.sZero();
					break;

				case 1:
					// Move into the triangle, this should always give us the normal from the edge
					settings.mActiveEdgeMovementDirection = new Vec3(0, -1, 0);
					break;

				case 2:
					// Move out of the triangle, we should always get the normal of the triangle
					settings.mActiveEdgeMovementDirection = new Vec3(0, 1, 0);
					break;
				}

				{
					// Hit edge 1
					Vec3 expected2 = new(0, 0, 0.5f * cEdgeLength);
					Vec3 sphereCenter = expected2 + new Vec3(-DistanceToTriangle, Epsilon, 0);
					Vec3 expected1 = sphereCenter + new Vec3(Radius, 0, 0);
					Vec3 penAxis = (activeEdges & 0b001) != 0 || movementDirection == 1 ? new Vec3(1, 0, 0) : new Vec3(0, -1, 0);
					float penDepth = Radius - DistanceToTriangle;
					sCheckCollision<Collider>(settings, sphereCenter, Radius, activeEdges, expected1, expected2, penAxis, penDepth);
				}

				{
					// Hit edge 2
					Vec3 expected2 = new(0.5f * cEdgeLength, 0, 0.5f * cEdgeLength);
					Vec3 sphereCenter = expected2 + new Vec3(distanceToTriangleRS2, Epsilon, distanceToTriangleRS2);
					Vec3 expected1 = sphereCenter - new Vec3(radiusRS2, 0, radiusRS2);
					Vec3 penAxis = (activeEdges & 0b010) != 0 || movementDirection == 1 ? new Vec3(-1, 0, -1) : new Vec3(0, -1, 0);
					float penDepth = Radius - DistanceToTriangle;
					sCheckCollision<Collider>(settings, sphereCenter, Radius, activeEdges, expected1, expected2, penAxis, penDepth);
				}

				{
					// Hit edge 3
					Vec3 expected2 = new(0.5f * cEdgeLength, 0, 0);
					Vec3 sphereCenter = expected2 + new Vec3(0, Epsilon, -DistanceToTriangle);
					Vec3 expected1 = sphereCenter + new Vec3(0, 0, Radius);
					Vec3 penAxis = (activeEdges & 0b100) != 0 || movementDirection == 1 ? new Vec3(0, 0, 1) : new Vec3(0, -1, 0);
					float penDepth = Radius - DistanceToTriangle;
					sCheckCollision<Collider>(settings, sphereCenter, Radius, activeEdges, expected1, expected2, penAxis, penDepth);
				}

				{
					// Hit vertex 1
					Vec3 expected2 = new(0, 0, 0);
					Vec3 sphereCenter = expected2 + new Vec3(-distanceToTriangleRS2, Epsilon, -distanceToTriangleRS2);
					Vec3 expected1 = sphereCenter + new Vec3(radiusRS2, 0, radiusRS2);
					Vec3 penAxis = (activeEdges & 0b101) != 0 || movementDirection == 1 ? new Vec3(1, 0, 1) : new Vec3(0, -1, 0);
					float penDepth = Radius - DistanceToTriangle;
					sCheckCollision<Collider>(settings, sphereCenter, Radius, activeEdges, expected1, expected2, penAxis, penDepth);
				}

				{
					// Hit vertex 2
					Vec3 expected2 = new(0, 0, cEdgeLength);
					Vec3 sphereCenter = expected2 + new Vec3(-distanceToTriangleRS2, Epsilon, distanceToTriangleRS2);
					Vec3 expected1 = sphereCenter + new Vec3(radiusRS2, 0, -radiusRS2);
					Vec3 penAxis = (activeEdges & 0b011) != 0 || movementDirection == 1 ? new Vec3(1, 0, -1) : new Vec3(0, -1, 0);
					float penDepth = Radius - DistanceToTriangle;
					sCheckCollision<Collider>(settings, sphereCenter, Radius, activeEdges, expected1, expected2, penAxis, penDepth);
				}

				{
					// Hit vertex 3
					Vec3 expected2 = new(cEdgeLength, 0, 0);
					Vec3 sphereCenter = expected2 + new Vec3(distanceToTriangleRS2, Epsilon, -distanceToTriangleRS2);
					Vec3 expected1 = sphereCenter + new Vec3(-radiusRS2, 0, radiusRS2);
					Vec3 penAxis = (activeEdges & 0b110) != 0 || movementDirection == 1 ? new Vec3(-1, 0, 1) : new Vec3(0, -1, 0);
					float penDepth = Radius - DistanceToTriangle;
					sCheckCollision<Collider>(settings, sphereCenter, Radius, activeEdges, expected1, expected2, penAxis, penDepth);
				}
			}
		}
	}

	[Fact]
	public void TestConvexVsTriangles() => sTestConvexVsTriangles<CollideConvexVsTriangles_Adapter>();

	[Fact]
	public void TestSphereVsTriangles() => sTestConvexVsTriangles<CollideSphereVsTriangles_Adapter>();

	// Regression test for EPA producing a degenerate contact when the mesh triangle has
	// a very long edge relative to the query shape. In production a ~200 m needle triangle
	// against a 0.3 m capsule caused EPA to converge to the wrong Minkowski polytope facet
	// (float32 precision loss in cross products of 200 m vectors) and report point2 ~100 m
	// from point1, failing a downstream sanity assert.
	[Fact]
	public void TestCapsuleVsNeedleTriangle()
	{
		CapsuleShape capsule = new(0.5f, 0.3f);

		Vec3 v0 = new(0.252283931f, -172.936920f, -0.093847394f);
		Vec3 v1 = new(0.242991686f, 27.608593f, -0.127187848f);
		Vec3 v2 = new(0.228017807f, 27.608591f, -0.140446782f);

		CollideShapeSettings settings = new();
		AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new();
		CollideConvexVsTriangles collider = new(capsule, Vec3.sOne(), Vec3.sOne(), Mat44.sIdentity(), Mat44.sIdentity(), new SubShapeID(), settings, collector);
		collider.Collide(v0, v1, v2, 0b11, new SubShapeID());

		CHECK(collector.mHits.Count == 1);

		// Without the fix, point2 snaps to a far triangle vertex ~100 m from point1,
		// giving mPenetrationDepth ~ -100 m. With the fix the contact must lie within
		// the radius of the capsule.
		CollideShapeResult hit = collector.mHits[0];
		CHECK(hit.mPenetrationDepth > 0.0f);
		CHECK(hit.mPenetrationDepth < capsule.GetRadius());

		// point2 must be close to point1, not 100 m away.
		float dist = (hit.mContactPointOn2 - hit.mContactPointOn1).Length();
		CHECK(dist < capsule.GetRadius());

		// The penetration axis must point from the capsule towards the triangle, i.e.
		// against the triangle's (v1-v0) x (v2-v0) normal (the capsule center sits on the
		// positive-normal side of the triangle plane). Guards the contact normal that
		// feeds collision response from coming out backwards.
		Vec3 triangleNormal = (v1 - v0).Cross(v2 - v0);
		CHECK(hit.mPenetrationAxis.Dot(triangleNormal) < 0.0f);
	}
}
