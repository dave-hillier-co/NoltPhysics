// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// PORT-TODO(type): ConveyorBeltTest derives from both Test and ContactListener, which are both classes; C# has one base class
public class ConveyorBeltTest : Test, ContactListener
{
	// Description of the test
	public override string GetDescription()
	{
		return "Demonstrates how to use a contact listener to implement a conveyor belt.";
	}

	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// Create conveyor belts
		const float cBeltWidth = 10.0f;
		const float cBeltLength = 50.0f;
		BodyCreationSettings belt_settings = new BodyCreationSettings(new BoxShape(new Vec3(cBeltWidth, 0.1f, cBeltLength)), RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING);
		for (int i = 0; i < 4; ++i)
		{
			belt_settings.mFriction = 0.25f * (i + 1);
			belt_settings.mRotation = Quat.sRotation(Vec3.sAxisY(), 0.5f * JPH_PI * i) * Quat.sRotation(Vec3.sAxisX(), DegreesToRadians(1.0f));
			belt_settings.mPosition = (RVec3)(belt_settings.mRotation * new Vec3(cBeltLength, 6.0f, cBeltWidth));
			mLinearBelts.push_back(mBodyInterface.CreateAndAddBody(belt_settings, EActivation.DontActivate));
		}

		// Bodies with decreasing friction
		BodyCreationSettings cargo_settings = new BodyCreationSettings(new BoxShape(Vec3.sReplicate(2.0f)), RVec3.sZero(), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
		for (int i = 0; i <= 10; ++i)
		{
			cargo_settings.mPosition = new RVec3(-cBeltLength + i * 10.0f, 10.0f, -cBeltLength);
			cargo_settings.mFriction = (0.0f < (1.0f - 0.1f * i) ? (1.0f - 0.1f * i) : 0.0f);
			mBodyInterface.CreateAndAddBody(cargo_settings, EActivation.Activate);
		}

		// Create 2 cylinders
		BodyCreationSettings cylinder_settings = new BodyCreationSettings(new CylinderShape(6.0f, 1.0f), new RVec3(-25.0f, 1.0f, -20.0f), Quat.sRotation(Vec3.sAxisZ(), 0.5f * JPH_PI), EMotionType.Dynamic, Layers.MOVING);
		mBodyInterface.CreateAndAddBody(cylinder_settings, EActivation.Activate);
		cylinder_settings.mPosition.SetZ(20.0f);
		mBodyInterface.CreateAndAddBody(cylinder_settings, EActivation.Activate);

		// Let a dynamic belt rest on it
		BodyCreationSettings dynamic_belt = new BodyCreationSettings(new BoxShape(new Vec3(5.0f, 0.1f, 25.0f), 0.0f), new RVec3(-25.0f, 3.0f, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
		mLinearBelts.push_back(mBodyInterface.CreateAndAddBody(dynamic_belt, EActivation.Activate));

		// Create cargo on the dynamic belt
		cargo_settings.mPosition = new RVec3(-25.0f, 6.0f, 15.0f);
		cargo_settings.mFriction = 1.0f;
		mBodyInterface.CreateAndAddBody(cargo_settings, EActivation.Activate);

		// Create an angular belt
		BodyCreationSettings angular_belt = new BodyCreationSettings(new BoxShape(new Vec3(20.0f, 0.1f, 20.0f), 0.0f), new RVec3(10.0f, 3.0f, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING);
		mAngularBelt = mBodyInterface.CreateAndAddBody(angular_belt, EActivation.Activate);

		// Bodies with decreasing friction dropping on the angular belt
		for (int i = 0; i <= 6; ++i)
		{
			cargo_settings.mPosition = new RVec3(10.0f, 10.0f, -15.0f + 5.0f * i);
			cargo_settings.mFriction = (0.0f < (1.0f - 0.1f * i) ? (1.0f - 0.1f * i) : 0.0f);
			mBodyInterface.CreateAndAddBody(cargo_settings, EActivation.Activate);
		}
	}

	// If this test implements a contact listener, it should be returned here
	public override ContactListener GetContactListener()
	{
		return this;
	}

	// See: ContactListener
	public override void OnContactAdded(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
	{
		// Linear belts
		bool body1_linear_belt = mLinearBelts.IndexOf(inBody1.GetID()) != -1;
		bool body2_linear_belt = mLinearBelts.IndexOf(inBody2.GetID()) != -1;
		if (body1_linear_belt || body2_linear_belt)
		{
			// Determine the world space surface velocity of both bodies
			Vec3 cLocalSpaceVelocity = new Vec3(0, 0, -10.0f);
			Vec3 body1_linear_surface_velocity = body1_linear_belt ? inBody1.GetRotation() * cLocalSpaceVelocity : Vec3.sZero();
			Vec3 body2_linear_surface_velocity = body2_linear_belt ? inBody2.GetRotation() * cLocalSpaceVelocity : Vec3.sZero();

			// Calculate the relative surface velocity
			ioSettings.mRelativeLinearSurfaceVelocity = body2_linear_surface_velocity - body1_linear_surface_velocity;
		}

		// Angular belt
		bool body1_angular = inBody1.GetID() == mAngularBelt;
		bool body2_angular = inBody2.GetID() == mAngularBelt;
		if (body1_angular || body2_angular)
		{
			// Determine the world space angular surface velocity of both bodies
			Vec3 cLocalSpaceAngularVelocity = new Vec3(0, DegreesToRadians(10.0f), 0);
			Vec3 body1_angular_surface_velocity = body1_angular ? inBody1.GetRotation() * cLocalSpaceAngularVelocity : Vec3.sZero();
			Vec3 body2_angular_surface_velocity = body2_angular ? inBody2.GetRotation() * cLocalSpaceAngularVelocity : Vec3.sZero();

			// Note that the angular velocity is the angular velocity around body 1's center of mass, so we need to add the linear velocity of body 2's center of mass
			Vec3 body2_linear_surface_velocity = body2_angular ? body2_angular_surface_velocity.Cross((Vec3)(inBody1.GetCenterOfMassPosition() - inBody2.GetCenterOfMassPosition())) : Vec3.sZero();

			// Calculate the relative angular surface velocity
			ioSettings.mRelativeLinearSurfaceVelocity = body2_linear_surface_velocity;
			ioSettings.mRelativeAngularSurfaceVelocity = body2_angular_surface_velocity - body1_angular_surface_velocity;
		}
	}

	// See: ContactListener
	public override void OnContactPersisted(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
	{
		// Same behavior as contact added
		OnContactAdded(inBody1, inBody2, inManifold, ref ioSettings);
	}

	private BodyIDVector mLinearBelts = new BodyIDVector();
	private BodyID mAngularBelt = new BodyID();
}
