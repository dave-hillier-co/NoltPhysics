// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class ScaledOffsetCenterOfMassShapeTest : Test
{
	// See: Test
	public override void Initialize()
	{
		// Floor
		Body floor = CreateFloor();
		floor.SetFriction(1.0f);

		ShapeSettings cylinder = new CylinderShapeSettings(1.0f, 0.1f);
		OffsetCenterOfMassShapeSettings top = new OffsetCenterOfMassShapeSettings(new Vec3(0, 1, 0), cylinder);
		OffsetCenterOfMassShapeSettings bottom = new OffsetCenterOfMassShapeSettings(new Vec3(0, -1, 0), cylinder);

		// Initial body rotation
		Quat rotation = Quat.sRotation(Vec3.sAxisZ(), 0.4f * JPH_PI);

		// Cylinder with center of mass moved to the top side
		Body body_top = mBodyInterface.CreateBody(new BodyCreationSettings(new ScaledShapeSettings(top, new Vec3(2.0f, 1.0f, 2.0f)), new RVec3(-5, 5, 0), rotation, EMotionType.Dynamic, Layers.MOVING));
		body_top.SetFriction(1.0f);
		mBodyInterface.AddBody(body_top.GetID(), EActivation.Activate);

		// Cylinder with center of mass centered
		Body body_center = mBodyInterface.CreateBody(new BodyCreationSettings(new ScaledShapeSettings(cylinder, new Vec3(2.0f, 1.0f, 2.0f)), new RVec3(0, 5, 0), rotation, EMotionType.Dynamic, Layers.MOVING));
		body_center.SetFriction(1.0f);
		mBodyInterface.AddBody(body_center.GetID(), EActivation.Activate);

		// Cylinder with center of mass moved to the bottom side
		Body body_bottom = mBodyInterface.CreateBody(new BodyCreationSettings(new ScaledShapeSettings(bottom, new Vec3(2.0f, 1.0f, 2.0f)), new RVec3(5, 5, 0), rotation, EMotionType.Dynamic, Layers.MOVING));
		body_bottom.SetFriction(1.0f);
		mBodyInterface.AddBody(body_bottom.GetID(), EActivation.Activate);

		// Shape that is scaled before the offset center of mass offset is applied
		ShapeRefC pre_scaled = new OffsetCenterOfMassShapeSettings(new Vec3(0, 0, 5.0f), new ScaledShape(new SphereShape(1.0f), Vec3.sReplicate(2.0f))).Create().Get();
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(pre_scaled, new RVec3(0, 5, -15), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

		// Shape that is scaled after the offset center of mass offset is applied
		ShapeRefC post_scaled = new ScaledShape(new OffsetCenterOfMassShapeSettings(new Vec3(0, 0, 5.0f), new SphereShape(1.0f)).Create().Get(), Vec3.sReplicate(2.0f));
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(post_scaled, new RVec3(5, 5, -15), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);
	}
}
