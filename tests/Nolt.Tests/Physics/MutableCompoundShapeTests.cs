// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class MutableCompoundShapeTests
{
	[Fact]
	public void TestMutableCompoundShapeAddRemove()
	{
		MutableCompoundShapeSettings settings = new();
		Shape sphere1 = new SphereShape(1.0f);
		settings.AddShape(Vec3.Zero(), Quat.Identity(), sphere1);
		MutableCompoundShape shape = (MutableCompoundShape)settings.Create().Get();

		var checkShapeHit = (Vec3Arg position) =>
		{
			AllHitCollisionCollector<CollidePointResult, CollisionCollectorTraitsCollidePoint> collector = new();
			shape.CollidePoint(position - shape.GetCenterOfMass(), new SubShapeIDCreator(), collector, new ShapeFilter());
			SubShapeID remainder = new();
			CHECK(collector.mHits.Count <= 1);
			return collector.mHits.Count != 0 ? shape.GetSubShape(shape.GetSubShapeIndexFromID(collector.mHits[0].mSubShapeID2, out remainder)).mShape : null;
		};

		CHECK(shape.GetNumSubShapes() == 1);
		CHECK(shape.GetSubShape(0).mShape == sphere1);
		CHECK(shape.GetLocalBounds() == new AABox(new Vec3(-1, -1, -1), new Vec3(1, 1, 1)));
		CHECK(checkShapeHit(Vec3.Zero()) == sphere1);

		Shape sphere2 = new SphereShape(2.0f);
		shape.AddShape(new Vec3(10, 0, 0), Quat.Identity(), sphere2, 0, 0); // Insert at the start
		CHECK(shape.GetNumSubShapes() == 2);
		CHECK(shape.GetSubShape(0).mShape == sphere2);
		CHECK(shape.GetSubShape(1).mShape == sphere1);
		CHECK(shape.GetLocalBounds() == new AABox(new Vec3(-1, -2, -2), new Vec3(12, 2, 2)));
		CHECK(checkShapeHit(Vec3.Zero()) == sphere1);
		CHECK(checkShapeHit(new Vec3(10, 0, 0)) == sphere2);

		Shape sphere3 = new SphereShape(3.0f);
		shape.AddShape(new Vec3(20, 0, 0), Quat.Identity(), sphere3, 0, 2); // Insert at the end
		CHECK(shape.GetNumSubShapes() == 3);
		CHECK(shape.GetSubShape(0).mShape == sphere2);
		CHECK(shape.GetSubShape(1).mShape == sphere1);
		CHECK(shape.GetSubShape(2).mShape == sphere3);
		CHECK(shape.GetLocalBounds() == new AABox(new Vec3(-1, -3, -3), new Vec3(23, 3, 3)));
		CHECK(checkShapeHit(Vec3.Zero()) == sphere1);
		CHECK(checkShapeHit(new Vec3(10, 0, 0)) == sphere2);
		CHECK(checkShapeHit(new Vec3(20, 0, 0)) == sphere3);

		shape.RemoveShape(1);
		CHECK(shape.GetNumSubShapes() == 2);
		CHECK(shape.GetSubShape(0).mShape == sphere2);
		CHECK(shape.GetSubShape(1).mShape == sphere3);
		CHECK(shape.GetLocalBounds() == new AABox(new Vec3(8, -3, -3), new Vec3(23, 3, 3)));
		CHECK(checkShapeHit(new Vec3(0, 0, 0)) == null);
		CHECK(checkShapeHit(new Vec3(10, 0, 0)) == sphere2);
		CHECK(checkShapeHit(new Vec3(20, 0, 0)) == sphere3);

		Shape sphere4 = new SphereShape(4.0f);
		shape.AddShape(new Vec3(0, 0, 0), Quat.Identity(), sphere4, 0); // Insert at the end
		CHECK(shape.GetNumSubShapes() == 3);
		CHECK(shape.GetSubShape(0).mShape == sphere2);
		CHECK(shape.GetSubShape(1).mShape == sphere3);
		CHECK(shape.GetSubShape(2).mShape == sphere4);
		CHECK(shape.GetLocalBounds() == new AABox(new Vec3(-4, -4, -4), new Vec3(23, 4, 4)));
		CHECK(checkShapeHit(Vec3.Zero()) == sphere4);
		CHECK(checkShapeHit(new Vec3(10, 0, 0)) == sphere2);
		CHECK(checkShapeHit(new Vec3(20, 0, 0)) == sphere3);

		Shape sphere5 = new SphereShape(1.0f);
		shape.AddShape(new Vec3(15, 0, 0), Quat.Identity(), sphere5, 0, 1); // Insert in the middle
		CHECK(shape.GetNumSubShapes() == 4);
		CHECK(shape.GetSubShape(0).mShape == sphere2);
		CHECK(shape.GetSubShape(1).mShape == sphere5);
		CHECK(shape.GetSubShape(2).mShape == sphere3);
		CHECK(shape.GetSubShape(3).mShape == sphere4);
		CHECK(shape.GetLocalBounds() == new AABox(new Vec3(-4, -4, -4), new Vec3(23, 4, 4)));
		CHECK(checkShapeHit(Vec3.Zero()) == sphere4);
		CHECK(checkShapeHit(new Vec3(10, 0, 0)) == sphere2);
		CHECK(checkShapeHit(new Vec3(15, 0, 0)) == sphere5);
		CHECK(checkShapeHit(new Vec3(20, 0, 0)) == sphere3);

		shape.RemoveShape(3);
		CHECK(shape.GetNumSubShapes() == 3);
		CHECK(shape.GetSubShape(0).mShape == sphere2);
		CHECK(shape.GetSubShape(1).mShape == sphere5);
		CHECK(shape.GetSubShape(2).mShape == sphere3);
		CHECK(shape.GetLocalBounds() == new AABox(new Vec3(8, -3, -3), new Vec3(23, 3, 3)));
		CHECK(checkShapeHit(Vec3.Zero()) == null);
		CHECK(checkShapeHit(new Vec3(10, 0, 0)) == sphere2);
		CHECK(checkShapeHit(new Vec3(15, 0, 0)) == sphere5);
		CHECK(checkShapeHit(new Vec3(20, 0, 0)) == sphere3);

		shape.RemoveShape(1);
		CHECK(shape.GetNumSubShapes() == 2);
		CHECK(shape.GetSubShape(0).mShape == sphere2);
		CHECK(shape.GetSubShape(1).mShape == sphere3);
		CHECK(shape.GetLocalBounds() == new AABox(new Vec3(8, -3, -3), new Vec3(23, 3, 3)));
		CHECK(checkShapeHit(Vec3.Zero()) == null);
		CHECK(checkShapeHit(new Vec3(10, 0, 0)) == sphere2);
		CHECK(checkShapeHit(new Vec3(15, 0, 0)) == null);
		CHECK(checkShapeHit(new Vec3(20, 0, 0)) == sphere3);

		shape.RemoveShape(1);
		CHECK(shape.GetNumSubShapes() == 1);
		CHECK(shape.GetSubShape(0).mShape == sphere2);
		CHECK(shape.GetLocalBounds() == new AABox(new Vec3(8, -2, -2), new Vec3(12, 2, 2)));
		CHECK(checkShapeHit(Vec3.Zero()) == null);
		CHECK(checkShapeHit(new Vec3(10, 0, 0)) == sphere2);
		CHECK(checkShapeHit(new Vec3(15, 0, 0)) == null);
		CHECK(checkShapeHit(new Vec3(20, 0, 0)) == null);

		shape.RemoveShape(0);
		CHECK(shape.GetNumSubShapes() == 0);
		CHECK(shape.GetLocalBounds() == new AABox(Vec3.Zero(), Vec3.Zero()));
		CHECK(checkShapeHit(Vec3.Zero()) == null);
		CHECK(checkShapeHit(new Vec3(10, 0, 0)) == null);
		CHECK(checkShapeHit(new Vec3(15, 0, 0)) == null);
		CHECK(checkShapeHit(new Vec3(20, 0, 0)) == null);
	}

	[Fact]
	public void TestMutableCompoundShapeAdjustCenterOfMass()
	{
		// Start with a box at (-1 0 0)
		MutableCompoundShapeSettings settings = new();
		Shape boxShape1 = new BoxShape(Vec3.One());
		boxShape1.SetUserData(1);
		settings.AddShape(new Vec3(-1.0f, 0.0f, 0.0f), Quat.Identity(), boxShape1);
		MutableCompoundShape shape = (MutableCompoundShape)settings.Create().Get();
		CHECK(shape.GetCenterOfMass() == new Vec3(-1.0f, 0.0f, 0.0f));
		CHECK(shape.GetLocalBounds() == new AABox(Vec3.Replicate(-1.0f), Vec3.One()));

		// Check that we can hit the box
		AllHitCollisionCollector<CollidePointResult, CollisionCollectorTraitsCollidePoint> collector = new();
		shape.CollidePoint(new Vec3(-0.5f, 0.0f, 0.0f) - shape.GetCenterOfMass(), new SubShapeIDCreator(), collector, new ShapeFilter());
		CHECK((collector.mHits.Count == 1 && shape.GetSubShapeUserData(collector.mHits[0].mSubShapeID2) == 1));
		collector.Reset();
		CHECK(collector.mHits.Count == 0);

		// Now add another box at (1 0 0)
		Shape boxShape2 = new BoxShape(Vec3.One());
		boxShape2.SetUserData(2);
		shape.AddShape(new Vec3(1.0f, 0.0f, 0.0f), Quat.Identity(), boxShape2);
		CHECK(shape.GetCenterOfMass() == new Vec3(-1.0f, 0.0f, 0.0f));
		CHECK(shape.GetLocalBounds() == new AABox(new Vec3(-1.0f, -1.0f, -1.0f), new Vec3(3.0f, 1.0f, 1.0f)));

		// Check that we can hit both boxes
		shape.CollidePoint(new Vec3(-0.5f, 0.0f, 0.0f) - shape.GetCenterOfMass(), new SubShapeIDCreator(), collector, new ShapeFilter());
		CHECK((collector.mHits.Count == 1 && shape.GetSubShapeUserData(collector.mHits[0].mSubShapeID2) == 1));
		collector.Reset();
		shape.CollidePoint(new Vec3(0.5f, 0.0f, 0.0f) - shape.GetCenterOfMass(), new SubShapeIDCreator(), collector, new ShapeFilter());
		CHECK((collector.mHits.Count == 1 && shape.GetSubShapeUserData(collector.mHits[0].mSubShapeID2) == 2));
		collector.Reset();

		// Adjust the center of mass
		shape.AdjustCenterOfMass();
		CHECK(shape.GetCenterOfMass() == Vec3.Zero());
		CHECK(shape.GetLocalBounds() == new AABox(new Vec3(-2.0f, -1.0f, -1.0f), new Vec3(2.0f, 1.0f, 1.0f)));

		// Check that we can hit both boxes
		shape.CollidePoint(new Vec3(-0.5f, 0.0f, 0.0f) - shape.GetCenterOfMass(), new SubShapeIDCreator(), collector, new ShapeFilter());
		CHECK((collector.mHits.Count == 1 && shape.GetSubShapeUserData(collector.mHits[0].mSubShapeID2) == 1));
		collector.Reset();
		shape.CollidePoint(new Vec3(0.5f, 0.0f, 0.0f) - shape.GetCenterOfMass(), new SubShapeIDCreator(), collector, new ShapeFilter());
		CHECK((collector.mHits.Count == 1 && shape.GetSubShapeUserData(collector.mHits[0].mSubShapeID2) == 2));
		collector.Reset();
	}

	[Fact]
	public void TestEmptyMutableCompoundShape()
	{
		// Create an empty compound shape
		PhysicsTestContext c = new();
		MutableCompoundShapeSettings settings = new();
		MutableCompoundShape shape = (MutableCompoundShape)settings.Create().Get();
		BodyCreationSettings bcs = new(shape, RVec3.Zero(), Quat.Identity(), EMotionType.Dynamic, Layers.MOVING);
		bcs.mLinearDamping = 0.0f;
		bcs.mOverrideMassProperties = EOverrideMassProperties.MassAndInertiaProvided;
		bcs.mMassPropertiesOverride.mMass = 1.0f;
		bcs.mMassPropertiesOverride.mInertia = Mat44.Identity();
		BodyID bodyId = c.GetBodyInterface().CreateAndAddBody(bcs, EActivation.Activate);

		// Simulate with empty shape
		c.Simulate(1.0f);
		RVec3 expectedPos = c.PredictPosition(RVec3.Zero(), Vec3.Zero(), c.GetSystem().GetGravity(), 1.0f);
		CHECK_APPROX_EQUAL(c.GetBodyInterface().GetPosition(bodyId), expectedPos);

		// Check that we can't hit the shape
		Shape boxShape = new BoxShape(Vec3.Replicate(10000));
		AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new();
		c.GetSystem().GetNarrowPhaseQuery().CollideShape(boxShape, Vec3.One(), RMat44.Identity(), new CollideShapeSettings(), RVec3.Zero(), collector);
		CHECK(collector.mHits.Count == 0);

		// Add a box to the compound shape
		Vec3 com = shape.GetCenterOfMass();
		shape.AddShape(Vec3.Zero(), Quat.Identity(), new BoxShape(Vec3.One()));
		c.GetBodyInterface().NotifyShapeChanged(bodyId, com, false, EActivation.DontActivate);

		// Check that we can now hit the shape
		c.GetSystem().GetNarrowPhaseQuery().CollideShape(boxShape, Vec3.One(), RMat44.Identity(), new CollideShapeSettings(), RVec3.Zero(), collector);
		CHECK(collector.mHits.Count == 1);
		CHECK(collector.mHits[0].mBodyID2 == bodyId);
	}
}
