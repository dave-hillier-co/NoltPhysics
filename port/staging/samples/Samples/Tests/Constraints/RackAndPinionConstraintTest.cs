// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// This test demonstrates the use of a rack and pinion constraint
internal class RackAndPinionConstraintTest : Test
{
	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		float cGearRadius = 0.5f;
		float cGearHalfWidth = 0.05f;
		int cGearNumTeeth = 100;

		float cRackLength = 10.0f;
		float cRackHalfHeight = 0.1f;
		float cRackHalfWidth = 0.05f;
		int cRackNumTeeth = (int)(cRackLength * cGearNumTeeth / (2.0f * JPH_PI * cGearRadius));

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

		// Create gear
		CylinderShapeSettings gear_cylinder = new CylinderShapeSettings(cGearHalfWidth, cGearRadius);

		StaticCompoundShapeSettings gear_settings = new StaticCompoundShapeSettings();

		gear_settings.AddShape(Vec3.sZero(), Quat.sIdentity(), gear_cylinder);
		for (int i = 0; i < cGearNumTeeth; ++i)
		{
			Quat rotation = Quat.sRotation(Vec3.sAxisY(), (float)(2.0f * JPH_PI * i / cGearNumTeeth));
			gear_settings.AddShape(rotation * new Vec3(cGearRadius, 0, 0), rotation, tooth_settings);
		}

		RVec3 gear_initial_p = new RVec3(0, 2.0f, 0);
		Quat gear_initial_r = Quat.sRotation(Vec3.sAxisX(), (float)(0.5f * JPH_PI));
		Body gear = mBodyInterface.CreateBody(new BodyCreationSettings(gear_settings, gear_initial_p, gear_initial_r, EMotionType.Dynamic, Layers.MOVING));
		mBodyInterface.AddBody(gear.GetID(), EActivation.Activate);

		// Create rack
		BoxShapeSettings rack_box = new BoxShapeSettings(new Vec3(cRackHalfHeight, cRackHalfWidth, 0.5f * cRackLength), 0.0f);

		StaticCompoundShapeSettings rack_settings = new StaticCompoundShapeSettings();

		rack_settings.AddShape(Vec3.sZero(), Quat.sIdentity(), rack_box);
		for (int i = 0; i < cRackNumTeeth; ++i)
			rack_settings.AddShape(new Vec3(cRackHalfHeight, 0, -0.5f * cRackLength + (i + 0.5f) * cRackLength / cRackNumTeeth), Quat.sIdentity(), tooth_settings);

		RVec3 slider_initial_p = gear_initial_p - new Vec3(0, cGearRadius + cRackHalfHeight + cToothHeight, 0);
		Quat slider_initial_r = Quat.sRotation(Vec3.sAxisZ(), (float)(0.5f * JPH_PI)) * gear_initial_r;
		Body rack = mBodyInterface.CreateBody(new BodyCreationSettings(rack_settings, slider_initial_p, slider_initial_r, EMotionType.Dynamic, Layers.MOVING));
		mBodyInterface.AddBody(rack.GetID(), EActivation.Activate);

		// Create a hinge for the gear
		HingeConstraintSettings hinge = new HingeConstraintSettings();
		hinge.mPoint1 = hinge.mPoint2 = gear_initial_p;
		hinge.mHingeAxis1 = hinge.mHingeAxis2 = Vec3.sAxisZ();
		hinge.mNormalAxis1 = hinge.mNormalAxis2 = Vec3.sAxisX();
		Constraint hinge_constraint = hinge.Create(Body.sFixedToWorld, gear);
		mPhysicsSystem.AddConstraint(hinge_constraint);

		// Create a slider for the rack
		SliderConstraintSettings slider = new SliderConstraintSettings();
		slider.mPoint1 = slider.mPoint2 = gear_initial_p;
		slider.mSliderAxis1 = slider.mSliderAxis2 = Vec3.sAxisX();
		slider.mNormalAxis1 = slider.mNormalAxis2 = Vec3.sAxisZ();
		slider.mLimitsMin = -0.5f * cRackLength;
		slider.mLimitsMax = 0.5f * cRackLength;
		Constraint slider_constraint = slider.Create(Body.sFixedToWorld, rack);
		mPhysicsSystem.AddConstraint(slider_constraint);

		// Disable collision between rack and gear (we want the rack and pinion constraint to take care of the relative movement)
		GroupFilterTable group_filter = new GroupFilterTable(2);
		group_filter.DisableCollision(0, 1);
		gear.SetCollisionGroup(new CollisionGroup(group_filter, 0, 0));
		rack.SetCollisionGroup(new CollisionGroup(group_filter, 0, 1));

		// Create rack and pinion constraint to constrain the two bodies
		RackAndPinionConstraintSettings randp = new RackAndPinionConstraintSettings();
		randp.mHingeAxis = hinge.mHingeAxis1;
		randp.mSliderAxis = slider.mSliderAxis2;
		randp.SetRatio(cRackNumTeeth, cRackLength, cGearNumTeeth);
		RackAndPinionConstraint randp_constraint = (RackAndPinionConstraint)randp.Create(gear, rack);
		randp_constraint.SetConstraints(hinge_constraint, slider_constraint);
		mPhysicsSystem.AddConstraint(randp_constraint);

		// Give the gear a spin
		gear.SetAngularVelocity(new Vec3(0, 0, 6.0f));
	}
}
