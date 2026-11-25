// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class ConvexVsTrianglesTest
{
	public const float cEdgeLength = 4.0f;

	private interface ICollider<TSelf> where TSelf : ICollider<TSelf>
	{
		static abstract TSelf Create(SphereShape inShape1, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inTransform1, Mat44Arg inTransform2, in SubShapeID inSubShapeID1, in CollideShapeSettings inCollideShapeSettings, CollideShapeCollector ioCollector);
		void Collide(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2, uint8 inActiveEdges, in SubShapeID inSubShapeID2);
	}

	private struct CollideConvexVsTriangles_Adapter : ICollider<CollideConvexVsTriangles_Adapter>
	{
		private CollideConvexVsTriangles mCollider;

		public static CollideConvexVsTriangles_Adapter Create(SphereShape inShape1, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inTransform1, Mat44Arg inTransform2, in SubShapeID inSubShapeID1, in CollideShapeSettings inCollideShapeSettings, CollideShapeCollector ioCollector)
		{
			CollideConvexVsTriangles_Adapter adapter = new CollideConvexVsTriangles_Adapter();
			adapter.mCollider = new CollideConvexVsTriangles(inShape1, inScale1, inScale2, inTransform1, inTransform2, inSubShapeID1, inCollideShapeSettings, ioCollector);
			return adapter;
		}

		public void Collide(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2, uint8 inActiveEdges, in SubShapeID inSubShapeID2)
		{
			mCollider.Collide(inV0, inV1, inV2, inActiveEdges, inSubShapeID2);
		}
	}

	private struct CollideSphereVsTriangles_Adapter : ICollider<CollideSphereVsTriangles_Adapter>
	{
		private CollideSphereVsTriangles mCollider;

		public static CollideSphereVsTriangles_Adapter Create(SphereShape inShape1, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inTransform1, Mat44Arg inTransform2, in SubShapeID inSubShapeID1, in CollideShapeSettings inCollideShapeSettings, CollideShapeCollector ioCollector)
		{
			CollideSphereVsTriangles_Adapter adapter = new CollideSphereVsTriangles_Adapter();
			adapter.mCollider = new CollideSphereVsTriangles(inShape1, inScale1, inScale2, inTransform1, inTransform2, inSubShapeID1, inCollideShapeSettings, ioCollector);
			return adapter;
		}

		public void Collide(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2, uint8 inActiveEdges, in SubShapeID inSubShapeID2)
		{
			mCollider.Collide(inV0, inV1, inV2, inActiveEdges, inSubShapeID2);
		}
	}

	private static void sCheckCollisionNoHit<Collider>(in CollideShapeSettings inSettings, Vec3Arg inCenter, float inRadius, uint8 inActiveEdges) where Collider : struct, ICollider<Collider>
	{
		// Our sphere
		SphereShape sphere = new SphereShape(inRadius);

		// Our default triangle
		Vec3 v1 = new Vec3(0, 0, 0);
		Vec3 v2 = new Vec3(0, 0, cEdgeLength);
		Vec3 v3 = new Vec3(cEdgeLength, 0, 0);

		{
			// Collide sphere
			AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>();
			Collider collider = Collider.Create(sphere, Vec3.sOne(), Vec3.sOne(), Mat44.sTranslation(inCenter), Mat44.sIdentity(), new SubShapeID(), inSettings, collector);
			collider.Collide(v1, v2, v3, inActiveEdges, new SubShapeID());
			CHECK(!collector.HadHit());
		}

		// A triangle shape has all edges active, so only test if all edges are active
		if (inActiveEdges == 0b111)
		{
			// Create the triangle shape
			PhysicsTestContext context = new PhysicsTestContext();
			context.CreateBody(new TriangleShapeSettings(v1, v2, v3), RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, EActivation.DontActivate);

			// Collide sphere
			AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>();
			context.GetSystem().GetNarrowPhaseQuery().CollideShape(sphere, Vec3.sOne(), RMat44.sTranslation(inCenter), inSettings, RVec3.sZero(), collector);
			CHECK(!collector.HadHit());
		}

		// A mesh shape with a single triangle has all edges active, so only test if all edges are active
		if (inActiveEdges == 0b111)
		{
			// Create a mesh with a single triangle
			TriangleList triangles = new TriangleList();
			triangles.Add(new Triangle(v1, v2, v3));
			PhysicsTestContext context = new PhysicsTestContext();
			context.CreateBody(new MeshShapeSettings(triangles), RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, EActivation.DontActivate);

			// Collide sphere
			AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>();
			context.GetSystem().GetNarrowPhaseQuery().CollideShape(sphere, Vec3.sOne(), RMat44.sTranslation(inCenter), inSettings, RVec3.sZero(), collector);
			CHECK(!collector.HadHit());
		}
	}

	private static void sCheckCollision<Collider>(in CollideShapeSettings inSettings, Vec3Arg inCenter, float inRadius, uint8 inActiveEdges, Vec3Arg inExpectedContactOn1, Vec3Arg inExpectedContactOn2, Vec3Arg inExpectedPenetrationAxis, float inExpectedPenetrationDepth) where Collider : struct, ICollider<Collider>
	{
		// Our sphere
		SphereShape sphere = new SphereShape(inRadius);

		// Our default triangle
		Vec3 v1 = new Vec3(0, 0, 0);
		Vec3 v2 = new Vec3(0, 0, cEdgeLength);
		Vec3 v3 = new Vec3(cEdgeLength, 0, 0);

		// A semi random transform for the triangle
		Vec3 translation = new Vec3(1, 2, 3);
		Quat rotation = Quat.sRotation(Vec3.sAxisX(), 0.25f * JPH_PI);
		Mat44 transform = Mat44.sRotationTranslation(rotation, translation);
		Mat44 inv_transform = transform.InversedRotationTranslation();

		// The transform for the sphere
		Mat44 sphere_transform = transform * Mat44.sTranslation(inCenter);

		// Transform incoming settings
		CollideShapeSettings settings = inSettings;
		settings.mActiveEdgeMovementDirection = transform.Multiply3x3(inSettings.mActiveEdgeMovementDirection);

		// Test the specified collider
		{
			SubShapeID sub_shape_id1 = new SubShapeID(), sub_shape_id2 = new SubShapeID();
			sub_shape_id1.SetValue(123);
			sub_shape_id2.SetValue(456);

			// Collide sphere
			AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>();
			Collider collider = Collider.Create(sphere, Vec3.sOne(), Vec3.sOne(), sphere_transform, transform, sub_shape_id1, settings, collector);
			collider.Collide(v1, v2, v3, inActiveEdges, sub_shape_id2);

			// Test result
			CHECK(collector.mHits.Count == 1);
			CollideShapeResult hit = collector.mHits[0];
			CHECK(hit.mBodyID2 == new BodyID());
			CHECK(hit.mSubShapeID1.GetValue() == sub_shape_id1.GetValue());
			CHECK(hit.mSubShapeID2.GetValue() == sub_shape_id2.GetValue());
			Vec3 contact1 = inv_transform * hit.mContactPointOn1;
			Vec3 contact2 = inv_transform * hit.mContactPointOn2;
			Vec3 pen_axis = transform.Multiply3x3Transposed(hit.mPenetrationAxis).Normalized();
			Vec3 expected_pen_axis = inExpectedPenetrationAxis.Normalized();
			CHECK_APPROX_EQUAL(contact1, inExpectedContactOn1, 1.0e-4f);
			CHECK_APPROX_EQUAL(contact2, inExpectedContactOn2, 1.0e-4f);
			CHECK_APPROX_EQUAL(pen_axis, expected_pen_axis, 1.0e-4f);
			CHECK_APPROX_EQUAL(hit.mPenetrationDepth, inExpectedPenetrationDepth, 1.0e-4f);
		}

		// A triangle shape has all edges active, so only test if all edges are active
		if (inActiveEdges == 0b111)
		{
			// Create the triangle shape
			PhysicsTestContext context = new PhysicsTestContext();
			Body body = context.CreateBody(new TriangleShapeSettings(v1, v2, v3), translation, rotation, EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, EActivation.DontActivate);

			// Collide sphere
			AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>();
			context.GetSystem().GetNarrowPhaseQuery().CollideShape(sphere, Vec3.sOne(), sphere_transform, settings, RVec3.sZero(), collector);

			// Test result
			CHECK(collector.mHits.Count == 1);
			CollideShapeResult hit = collector.mHits[0];
			CHECK(hit.mBodyID2 == body.GetID());
			CHECK(hit.mSubShapeID1.GetValue() == new SubShapeID().GetValue());
			CHECK(hit.mSubShapeID2.GetValue() == new SubShapeID().GetValue());
			Vec3 contact1 = inv_transform * hit.mContactPointOn1;
			Vec3 contact2 = inv_transform * hit.mContactPointOn2;
			Vec3 pen_axis = transform.Multiply3x3Transposed(hit.mPenetrationAxis).Normalized();
			Vec3 expected_pen_axis = inExpectedPenetrationAxis.Normalized();
			CHECK_APPROX_EQUAL(contact1, inExpectedContactOn1, 1.0e-4f);
			CHECK_APPROX_EQUAL(contact2, inExpectedContactOn2, 1.0e-4f);
			CHECK_APPROX_EQUAL(pen_axis, expected_pen_axis, 1.0e-4f);
			CHECK_APPROX_EQUAL(hit.mPenetrationDepth, inExpectedPenetrationDepth, 1.0e-4f);
		}

		// A mesh shape with a single triangle has all edges active, so only test if all edges are active
		if (inActiveEdges == 0b111)
		{
			// Create a mesh with a single triangle
			TriangleList triangles = new TriangleList();
			triangles.Add(new Triangle(v1, v2, v3));
			PhysicsTestContext context = new PhysicsTestContext();
			Body body = context.CreateBody(new MeshShapeSettings(triangles), translation, rotation, EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, EActivation.DontActivate);

			// Collide sphere
			AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>();
			context.GetSystem().GetNarrowPhaseQuery().CollideShape(sphere, Vec3.sOne(), sphere_transform, settings, RVec3.sZero(), collector);

			// Test result
			CHECK(collector.mHits.Count == 1);
			CollideShapeResult hit = collector.mHits[0];
			CHECK(hit.mBodyID2 == body.GetID());
			CHECK(hit.mSubShapeID1.GetValue() == new SubShapeID().GetValue());
			CHECK(hit.mSubShapeID2.GetValue() != new SubShapeID().GetValue()); // We don't really know what SubShapeID a triangle in the mesh will get, but it should not be invalid
			Vec3 contact1 = inv_transform * hit.mContactPointOn1;
			Vec3 contact2 = inv_transform * hit.mContactPointOn2;
			Vec3 pen_axis = transform.Multiply3x3Transposed(hit.mPenetrationAxis).Normalized();
			Vec3 expected_pen_axis = inExpectedPenetrationAxis.Normalized();
			CHECK_APPROX_EQUAL(contact1, inExpectedContactOn1, 1.0e-4f);
			CHECK_APPROX_EQUAL(contact2, inExpectedContactOn2, 1.0e-4f);
			CHECK_APPROX_EQUAL(pen_axis, expected_pen_axis, 1.0e-4f);
			CHECK_APPROX_EQUAL(hit.mPenetrationDepth, inExpectedPenetrationDepth, 1.0e-4f);
		}
	}

	// Compares CollideShapeResult for two spheres with given positions and radii
	private static void sTestConvexVsTriangles<Collider>() where Collider : struct, ICollider<Collider>
	{
		const float cRadius = 0.5f;
		float cRadiusRS2 = cRadius / Sqrt(2.0f);
		const float cDistanceToTriangle = 0.1f;
		float cDistanceToTriangleRS2 = cDistanceToTriangle / Sqrt(2.0f);
		const float cEpsilon = 1.0e-6f; // A small epsilon to ensure we hit the front side
		const float cMaxSeparationDistance = 0.5f;
		const float cSeparationDistance = 0.1f;

		// Loop over all possible active edge combinations
		for (uint8 active_edges = 0; active_edges <= 0b111; ++active_edges)
		{
			// Create settings
			CollideShapeSettings settings = new CollideShapeSettings();
			settings.mBackFaceMode = EBackFaceMode.CollideWithBackFaces;

			// Settings with ignore back faces
			CollideShapeSettings settings_no_bf = new CollideShapeSettings();
			settings_no_bf.mBackFaceMode = EBackFaceMode.IgnoreBackFaces;

			// Settings with max separation distance
			CollideShapeSettings settings_max_distance = new CollideShapeSettings();
			settings_max_distance.mBackFaceMode = EBackFaceMode.CollideWithBackFaces;
			settings_max_distance.mMaxSeparationDistance = cMaxSeparationDistance;

			{
				// There should be no hit in front of the triangle
				Vec3 sphere_center = new Vec3(0.25f * cEdgeLength, cRadius + cSeparationDistance, 0.25f * cEdgeLength);
				sCheckCollisionNoHit<Collider>(settings, sphere_center, cRadius, active_edges);

				// But if there's a max separation distance there should be
				Vec3 expected1 = sphere_center + new Vec3(0, -cRadius, 0);
				Vec3 expected2 = new Vec3(0.25f * cEdgeLength, 0, 0.25f * cEdgeLength);
				Vec3 pen_axis = new Vec3(0, -1, 0);
				float pen_depth = -cSeparationDistance;
				sCheckCollision<Collider>(settings_max_distance, sphere_center, cRadius, active_edges, expected1, expected2, pen_axis, pen_depth);
			}

			{
				// But if we go beyond the separation distance we should again have no hit
				Vec3 sphere_center = new Vec3(0.25f * cEdgeLength, cRadius + cMaxSeparationDistance + cSeparationDistance, 0.25f * cEdgeLength);
				sCheckCollisionNoHit<Collider>(settings_max_distance, sphere_center, cRadius, active_edges);
			}

			{
				// There should be no hit in behind the triangle
				Vec3 sphere_center = new Vec3(0.25f * cEdgeLength, -cRadius - cSeparationDistance, 0.25f * cEdgeLength);
				sCheckCollisionNoHit<Collider>(settings, sphere_center, cRadius, active_edges);

				// But if there's a max separation distance there should be
				Vec3 expected1 = sphere_center + new Vec3(0, cRadius, 0);
				Vec3 expected2 = new Vec3(0.25f * cEdgeLength, 0, 0.25f * cEdgeLength);
				Vec3 pen_axis = new Vec3(0, 1, 0);
				float pen_depth = -cSeparationDistance;
				sCheckCollision<Collider>(settings_max_distance, sphere_center, cRadius, active_edges, expected1, expected2, pen_axis, pen_depth);
			}

			{
				// But if we go beyond the separation distance we should again have no hit
				Vec3 sphere_center = new Vec3(0.25f * cEdgeLength, -cRadius - cMaxSeparationDistance - cSeparationDistance, 0.25f * cEdgeLength);
				sCheckCollisionNoHit<Collider>(settings_max_distance, sphere_center, cRadius, active_edges);
			}

			{
				// Hit interior from front side
				Vec3 expected2 = new Vec3(0.25f * cEdgeLength, 0, 0.25f * cEdgeLength);
				Vec3 sphere_center = expected2 + new Vec3(0, cDistanceToTriangle, 0);
				Vec3 expected1 = sphere_center + new Vec3(0, -cRadius, 0);
				Vec3 pen_axis = new Vec3(0, -1, 0);
				float pen_depth = cRadius - cDistanceToTriangle;
				sCheckCollision<Collider>(settings, sphere_center, cRadius, active_edges, expected1, expected2, pen_axis, pen_depth);

				// Ignore back faces should not matter
				sCheckCollision<Collider>(settings_no_bf, sphere_center, cRadius, active_edges, expected1, expected2, pen_axis, pen_depth);
			}

			{
				// Hit interior from back side
				Vec3 expected2 = new Vec3(0.25f * cEdgeLength, 0, 0.25f * cEdgeLength);
				Vec3 sphere_center = expected2 + new Vec3(0, -cDistanceToTriangle, 0);
				Vec3 expected1 = sphere_center + new Vec3(0, cRadius, 0);
				Vec3 pen_axis = new Vec3(0, 1, 0);
				float pen_depth = cRadius - cDistanceToTriangle;
				sCheckCollision<Collider>(settings, sphere_center, cRadius, active_edges, expected1, expected2, pen_axis, pen_depth);

				// Back face hit should be filtered
				sCheckCollisionNoHit<Collider>(settings_no_bf, sphere_center, cRadius, active_edges);
			}

			// Loop over possible active edge movement direction permutations
			for (int movement_direction = 0; movement_direction < 3; ++movement_direction)
			{
				switch (movement_direction)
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
					Vec3 expected2 = new Vec3(0, 0, 0.5f * cEdgeLength);
					Vec3 sphere_center = expected2 + new Vec3(-cDistanceToTriangle, cEpsilon, 0);
					Vec3 expected1 = sphere_center + new Vec3(cRadius, 0, 0);
					Vec3 pen_axis = (active_edges & 0b001) != 0 || movement_direction == 1 ? new Vec3(1, 0, 0) : new Vec3(0, -1, 0);
					float pen_depth = cRadius - cDistanceToTriangle;
					sCheckCollision<Collider>(settings, sphere_center, cRadius, active_edges, expected1, expected2, pen_axis, pen_depth);
				}

				{
					// Hit edge 2
					Vec3 expected2 = new Vec3(0.5f * cEdgeLength, 0, 0.5f * cEdgeLength);
					Vec3 sphere_center = expected2 + new Vec3(cDistanceToTriangleRS2, cEpsilon, cDistanceToTriangleRS2);
					Vec3 expected1 = sphere_center - new Vec3(cRadiusRS2, 0, cRadiusRS2);
					Vec3 pen_axis = (active_edges & 0b010) != 0 || movement_direction == 1 ? new Vec3(-1, 0, -1) : new Vec3(0, -1, 0);
					float pen_depth = cRadius - cDistanceToTriangle;
					sCheckCollision<Collider>(settings, sphere_center, cRadius, active_edges, expected1, expected2, pen_axis, pen_depth);
				}

				{
					// Hit edge 3
					Vec3 expected2 = new Vec3(0.5f * cEdgeLength, 0, 0);
					Vec3 sphere_center = expected2 + new Vec3(0, cEpsilon, -cDistanceToTriangle);
					Vec3 expected1 = sphere_center + new Vec3(0, 0, cRadius);
					Vec3 pen_axis = (active_edges & 0b100) != 0 || movement_direction == 1 ? new Vec3(0, 0, 1) : new Vec3(0, -1, 0);
					float pen_depth = cRadius - cDistanceToTriangle;
					sCheckCollision<Collider>(settings, sphere_center, cRadius, active_edges, expected1, expected2, pen_axis, pen_depth);
				}

				{
					// Hit vertex 1
					Vec3 expected2 = new Vec3(0, 0, 0);
					Vec3 sphere_center = expected2 + new Vec3(-cDistanceToTriangleRS2, cEpsilon, -cDistanceToTriangleRS2);
					Vec3 expected1 = sphere_center + new Vec3(cRadiusRS2, 0, cRadiusRS2);
					Vec3 pen_axis = (active_edges & 0b101) != 0 || movement_direction == 1 ? new Vec3(1, 0, 1) : new Vec3(0, -1, 0);
					float pen_depth = cRadius - cDistanceToTriangle;
					sCheckCollision<Collider>(settings, sphere_center, cRadius, active_edges, expected1, expected2, pen_axis, pen_depth);
				}

				{
					// Hit vertex 2
					Vec3 expected2 = new Vec3(0, 0, cEdgeLength);
					Vec3 sphere_center = expected2 + new Vec3(-cDistanceToTriangleRS2, cEpsilon, cDistanceToTriangleRS2);
					Vec3 expected1 = sphere_center + new Vec3(cRadiusRS2, 0, -cRadiusRS2);
					Vec3 pen_axis = (active_edges & 0b011) != 0 || movement_direction == 1 ? new Vec3(1, 0, -1) : new Vec3(0, -1, 0);
					float pen_depth = cRadius - cDistanceToTriangle;
					sCheckCollision<Collider>(settings, sphere_center, cRadius, active_edges, expected1, expected2, pen_axis, pen_depth);
				}

				{
					// Hit vertex 3
					Vec3 expected2 = new Vec3(cEdgeLength, 0, 0);
					Vec3 sphere_center = expected2 + new Vec3(cDistanceToTriangleRS2, cEpsilon, -cDistanceToTriangleRS2);
					Vec3 expected1 = sphere_center + new Vec3(-cRadiusRS2, 0, cRadiusRS2);
					Vec3 pen_axis = (active_edges & 0b110) != 0 || movement_direction == 1 ? new Vec3(-1, 0, 1) : new Vec3(0, -1, 0);
					float pen_depth = cRadius - cDistanceToTriangle;
					sCheckCollision<Collider>(settings, sphere_center, cRadius, active_edges, expected1, expected2, pen_axis, pen_depth);
				}
			}
		}
	}

	[Fact]
	public void TestConvexVsTriangles()
	{
		sTestConvexVsTriangles<CollideConvexVsTriangles_Adapter>();
	}

	[Fact]
	public void TestSphereVsTriangles()
	{
		sTestConvexVsTriangles<CollideSphereVsTriangles_Adapter>();
	}

	// Regression test for EPA producing a degenerate contact when the mesh triangle has
	// a very long edge relative to the query shape. In production a ~200 m needle triangle
	// against a 0.3 m capsule caused EPA to converge to the wrong Minkowski polytope facet
	// (float32 precision loss in cross products of 200 m vectors) and report point2 ~100 m
	// from point1, failing a downstream sanity assert.
	[Fact]
	public void TestCapsuleVsNeedleTriangle()
	{
		CapsuleShape capsule = new CapsuleShape(0.5f, 0.3f);

		Vec3 v0 = new Vec3(0.252283931f, -172.936920f, -0.093847394f);
		Vec3 v1 = new Vec3(0.242991686f, 27.608593f, -0.127187848f);
		Vec3 v2 = new Vec3(0.228017807f, 27.608591f, -0.140446782f);

		CollideShapeSettings settings = new CollideShapeSettings();
		AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>();
		CollideConvexVsTriangles collider = new CollideConvexVsTriangles(capsule, Vec3.sOne(), Vec3.sOne(), Mat44.sIdentity(), Mat44.sIdentity(), new SubShapeID(), settings, collector);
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
		Vec3 triangle_normal = (v1 - v0).Cross(v2 - v0);
		CHECK(hit.mPenetrationAxis.Dot(triangle_normal) < 0.0f);
	}
}
