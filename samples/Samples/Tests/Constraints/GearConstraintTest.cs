// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// This test demonstrates the use of a gear constraint
public class GearConstraintTest : Test
{
	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		float cGearHalfWidth = 0.05f;

		float cGear1Radius = 0.5f;
		int cGear1NumTeeth = 100;

		float cGear2Radius = 2.0f;
		int cGear2NumTeeth = (int)(cGear1NumTeeth * cGear2Radius / cGear1Radius);

		float cToothThicknessBottom = 0.01f;
		float cToothThicknessTop = 0.005f;
		float cToothHeight = 0.02f;

		// Create a tooth
		List<Vec3> tooth_points = [
			new Vec3(0, cGearHalfWidth, cToothThicknessBottom),
			new Vec3(0, -cGearHalfWidth, cToothThicknessBottom),
			new Vec3(0, cGearHalfWidth, -cToothThicknessBottom),
			new Vec3(0, -cGearHalfWidth, -cToothThicknessBottom),
			new Vec3(cToothHeight, -cGearHalfWidth, cToothThicknessTop),
			new Vec3(cToothHeight, cGearHalfWidth, cToothThicknessTop),
			new Vec3(cToothHeight, -cGearHalfWidth, -cToothThicknessTop),
			new Vec3(cToothHeight, cGearHalfWidth, -cToothThicknessTop),
		];
		ConvexHullShapeSettings tooth_settings = new ConvexHullShapeSettings(tooth_points);

		// Create gear 1
		CylinderShapeSettings gear1_cylinder = new CylinderShapeSettings(cGearHalfWidth, cGear1Radius);

		StaticCompoundShapeSettings gear1_settings = new StaticCompoundShapeSettings();

		gear1_settings.AddShape(Vec3.Zero(), Quat.Identity(), gear1_cylinder);
		for (int i = 0; i < cGear1NumTeeth; ++i)
		{
			Quat rotation = Quat.Rotation(Vec3.AxisY(), 2.0f * JPH_PI * i / cGear1NumTeeth);
			gear1_settings.AddShape(rotation * new Vec3(cGear1Radius, 0, 0), rotation, tooth_settings);
		}

		RVec3 gear1_initial_p = new RVec3(0, 3.0f, 0);
		Quat gear1_initial_r = Quat.Rotation(Vec3.AxisX(), 0.5f * JPH_PI);
		Body gear1 = mBodyInterface.CreateBody(new BodyCreationSettings(gear1_settings, gear1_initial_p, gear1_initial_r, MotionType.Dynamic, Layers.MOVING));
		mBodyInterface.AddBody(gear1.ID, Activation.Activate);

		// Create gear 2
		CylinderShapeSettings gear2_cylinder = new CylinderShapeSettings(cGearHalfWidth, cGear2Radius);

		StaticCompoundShapeSettings gear2_settings = new StaticCompoundShapeSettings();

		gear2_settings.AddShape(Vec3.Zero(), Quat.Identity(), gear2_cylinder);
		for (int i = 0; i < cGear2NumTeeth; ++i)
		{
			Quat rotation = Quat.Rotation(Vec3.AxisY(), 2.0f * JPH_PI * (i + 0.5f) / cGear2NumTeeth);
			gear2_settings.AddShape(rotation * new Vec3(cGear2Radius, 0, 0), rotation, tooth_settings);
		}

		RVec3 gear2_initial_p = gear1_initial_p + new Vec3(cGear1Radius + cGear2Radius + cToothHeight, 0, 0);
		Quat gear2_initial_r = gear1_initial_r;
		Body gear2 = mBodyInterface.CreateBody(new BodyCreationSettings(gear2_settings, gear2_initial_p, gear2_initial_r, MotionType.Dynamic, Layers.MOVING));
		mBodyInterface.AddBody(gear2.ID, Activation.Activate);

		// Create a hinge for gear 1
		HingeConstraintSettings hinge1 = new HingeConstraintSettings();
		hinge1.Point1 = hinge1.Point2 = gear1_initial_p;
		hinge1.HingeAxis1 = hinge1.HingeAxis2 = Vec3.AxisZ();
		hinge1.NormalAxis1 = hinge1.NormalAxis2 = Vec3.AxisX();
		Constraint hinge1_constraint = hinge1.Create(Body.FixedToWorld, gear1);
		mPhysicsSystem.AddConstraint(hinge1_constraint);

		// Create a hinge for gear 1
		HingeConstraintSettings hinge2 = new HingeConstraintSettings();
		hinge2.Point1 = hinge2.Point2 = gear2_initial_p;
		hinge2.HingeAxis1 = hinge2.HingeAxis2 = Vec3.AxisZ();
		hinge2.NormalAxis1 = hinge2.NormalAxis2 = Vec3.AxisX();
		Constraint hinge2_constraint = hinge2.Create(Body.FixedToWorld, gear2);
		mPhysicsSystem.AddConstraint(hinge2_constraint);

		// Disable collision between gears
		GroupFilterTable group_filter = new GroupFilterTable(2);
		group_filter.DisableCollision(0, 1);
		gear1.SetCollisionGroup(new CollisionGroup(group_filter, 0, 0));
		gear2.SetCollisionGroup(new CollisionGroup(group_filter, 0, 1));

		// Create gear constraint to constrain the two bodies
		GearConstraintSettings gear = new GearConstraintSettings();
		gear.HingeAxis1 = hinge1.HingeAxis1;
		gear.HingeAxis2 = hinge2.HingeAxis1;
		gear.SetRatio(cGear1NumTeeth, cGear2NumTeeth);
		GearConstraint gear_constraint = (GearConstraint)gear.Create(gear1, gear2);
		gear_constraint.SetConstraints(hinge1_constraint, hinge2_constraint);
		mPhysicsSystem.AddConstraint(gear_constraint);

		// Give the gear a spin
		gear2.SetAngularVelocity(new Vec3(0, 0, 3.0f));
	}
}
