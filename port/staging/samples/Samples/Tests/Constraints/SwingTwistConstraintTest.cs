// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class SwingTwistConstraintTest : Test
{
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		float half_cylinder_height = 1.5f;

		const int cChainLength = 10;

		// Build a collision group filter that disables collision between adjacent bodies
		GroupFilterTable group_filter = new GroupFilterTable(cChainLength);
		for (uint32 i = 0; i < cChainLength - 1; ++i)
			group_filter.DisableCollision(i, i + 1);

		Body prev = null;
		Quat rotation = Quat.sRotation(Vec3.sAxisZ(), 0.5f * JPH_PI);
		RVec3 position = new RVec3(0, 25, 0);
		for (int i = 0; i < cChainLength; ++i)
		{
			position += new Vec3(2.0f * half_cylinder_height, 0, 0);

			Body segment = mBodyInterface.CreateBody(new BodyCreationSettings(new CapsuleShape(half_cylinder_height, 0.5f), position, Quat.sRotation(Vec3.sAxisX(), 0.25f * JPH_PI * i) * rotation, i == 0 ? EMotionType.Static : EMotionType.Dynamic, i == 0 ? Layers.NON_MOVING : Layers.MOVING));
			segment.SetCollisionGroup(new CollisionGroup(group_filter, 0, (uint32)i));
			mBodyInterface.AddBody(segment.GetID(), EActivation.Activate);
			if (i != 0)
				segment.SetAllowSleeping(false);

			if (prev != null)
			{
				SwingTwistConstraintSettings settings = new SwingTwistConstraintSettings();
				settings.mPosition1 = settings.mPosition2 = position + new Vec3(-half_cylinder_height, 0, 0);
				settings.mTwistAxis1 = settings.mTwistAxis2 = Vec3.sAxisX();
				settings.mPlaneAxis1 = settings.mPlaneAxis2 = Vec3.sAxisY();
				settings.mNormalHalfConeAngle = sNormalHalfConeAngle;
				settings.mPlaneHalfConeAngle = sPlaneHalfConeAngle;
				settings.mTwistMinAngle = sTwistMinAngle;
				settings.mTwistMaxAngle = sTwistMaxAngle;

				SwingTwistConstraint constraint = (SwingTwistConstraint)settings.Create(prev, segment);
				mPhysicsSystem.AddConstraint(constraint);
				mConstraints.Add(constraint);
			}

			prev = segment;
		}
	}

	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		foreach (SwingTwistConstraint c in mConstraints)
		{
			c.SetNormalHalfConeAngle(sNormalHalfConeAngle);
			c.SetPlaneHalfConeAngle(sPlaneHalfConeAngle);
			c.SetTwistMinAngle(sTwistMinAngle);
			c.SetTwistMaxAngle(sTwistMaxAngle);
		}
	}

	public override bool HasSettingsMenu() { return true; }

	public override void CreateSettingsMenu(ref DebugUI inUI, UIElement inSubMenu)
	{
		inUI.CreateSlider(inSubMenu, "Min Twist Angle (deg)", RadiansToDegrees(sTwistMinAngle), -180.0f, 180.0f, 1.0f, (float inValue) => { sTwistMinAngle = DegreesToRadians(inValue); });
		inUI.CreateSlider(inSubMenu, "Max Twist Angle (deg)", RadiansToDegrees(sTwistMaxAngle), -180.0f, 180.0f, 1.0f, (float inValue) => { sTwistMaxAngle = DegreesToRadians(inValue); });
		inUI.CreateSlider(inSubMenu, "Normal Half Cone Angle (deg)", RadiansToDegrees(sNormalHalfConeAngle), 0.0f, 180.0f, 1.0f, (float inValue) => { sNormalHalfConeAngle = DegreesToRadians(inValue); });
		inUI.CreateSlider(inSubMenu, "Plane Half Cone Angle (deg)", RadiansToDegrees(sPlaneHalfConeAngle), 0.0f, 180.0f, 1.0f, (float inValue) => { sPlaneHalfConeAngle = DegreesToRadians(inValue); });

		inUI.ShowMenu(inSubMenu);
	}

	private List<SwingTwistConstraint> mConstraints = new List<SwingTwistConstraint>();

	private static float sNormalHalfConeAngle = DegreesToRadians(60);
	private static float sPlaneHalfConeAngle = DegreesToRadians(20);
	private static float sTwistMinAngle = DegreesToRadians(-10);
	private static float sTwistMaxAngle = DegreesToRadians(20);
}
