// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class SimShapeFilterTest : Test, IDisposable
{
	// Description of the test
	public override string GetDescription()
	{
		return	"Shows how to use a shape filter during the simulation to disable contacts between certain sub shapes.\n" +
				"The rod and sphere of the dynamic bodies only collide with the floor.";
	}

	// Destructor
	public override void Dispose()
	{
		// Unregister shape filter
		mPhysicsSystem.SetSimShapeFilter(null);
	}

	// See: Test
	public override void Initialize()
	{
		// Register shape filter
		mPhysicsSystem.SetSimShapeFilter(mShapeFilter);

		// Floor
		CreateFloor();

		// Platform
		mShapeFilter.mPlatformID = mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(5.0f, 0.5f, 5.0f)), new RVec3(0, 7.5f, 0), Quat.Rotation(Vec3.AxisX(), 0.25f * JPH_PI), MotionType.Static, Layers.NON_MOVING), Activation.DontActivate);

		// Compound shape
		Shape capsule = new CapsuleShape(2, 0.1f);
		capsule.UserData = 1; // Don't want the capsule to collide with the platform
		Shape sphere = new SphereShape(0.5f);
		sphere.UserData = 1; // Don't want the sphere to collide with the platform
		Shape box = new BoxShape(Vec3.Replicate(0.5f));
		StaticCompoundShapeSettings compound = new StaticCompoundShapeSettings();
		compound.AddShape(Vec3.Zero(), Quat.Identity(), capsule);
		compound.AddShape(new Vec3(0, -2, 0), Quat.Identity(), sphere);
		compound.AddShape(new Vec3(0, 2, 0), Quat.Identity(), box);

		// Create compound above the platform
		BodyCreationSettings compound_body = new BodyCreationSettings(compound, new RVec3(0, 15, 0), Quat.Identity(), MotionType.Dynamic, Layers.MOVING);
		mShapeFilter.mCompoundID[0] = mBodyInterface.CreateAndAddBody(compound_body, Activation.Activate);

		// Create cloth that's fixated at the corners
		SoftBodyCreationSettings cloth = new SoftBodyCreationSettings(SoftBodyCreator.CreateClothWithFixatedCorners(20, 20, 0.2f), new RVec3(10, 10.0f, 0), Quat.Identity(), Layers.MOVING);
		mShapeFilter.mClothID = mBodyInterface.CreateAndAddSoftBody(cloth, Activation.Activate);

		// Create compound above the cloth
		compound_body.Position = new RVec3(10, 15, 0);
		mShapeFilter.mCompoundID[1] = mBodyInterface.CreateAndAddBody(compound_body, Activation.Activate);
	}

	// A simulation shape filter
	private class Filter : SimShapeFilter
	{
		public override bool ShouldCollide(Body inBody1, Shape inShape1, in SubShapeID inSubShapeIDOfShape1, Body inBody2, Shape inShape2, in SubShapeID inSubShapeIDOfShape2)
		{
			// If the platform/cloth is colliding with the compound, filter out collisions where the shape has user data 1
			if (inBody1.ID == mPlatformID || inBody1.ID == mClothID)
			{
				for (int i = 0; i < 2; ++i)
					if (inBody2.ID == mCompoundID[i])
						return inShape2.UserData != 1;
			}
			else if (inBody2.ID == mPlatformID || inBody2.ID == mClothID)
			{
				for (int i = 0; i < 2; ++i)
					if (inBody1.ID == mCompoundID[i])
						return inShape1.UserData != 1;
			}
			return true;
		}

		public BodyID mPlatformID = new BodyID();
		public BodyID mClothID = new BodyID();
		public BodyID[] mCompoundID = [new BodyID(), new BodyID()];
	}

	private Filter mShapeFilter = new Filter();
}
