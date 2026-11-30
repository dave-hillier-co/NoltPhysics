// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

// Jolt includes
// Local includes

namespace Nolt;

// A scene that contains a large number of fast moving objects
public class HighSpeedScene : PerformanceTestScene
{
	public override string GetName() => "HighSpeed";

	public override bool Load(string assetPath)
	{
		const float ShapeSize = 0.5f;

		StaticCompoundShapeSettings compound = new();
		compound.AddShape(new Vec3(0, ShapeSize, 0), Quat.sIdentity(), new CapsuleShapeSettings(ShapeSize, 0.25f * ShapeSize));
		compound.AddShape(new Vec3(ShapeSize, 0, 0), Quat.sIdentity(), new BoxShapeSettings(new Vec3(ShapeSize, 0.25f * ShapeSize, 0.25f * ShapeSize)));

		_shapes = [
			new SphereShape(ShapeSize),
			new BoxShape(new Vec3(0.5f * ShapeSize, ShapeSize, 1.0f * ShapeSize)),
			compound.Create().Get()
		];

		return true;
	}

	public override void StartTest(PhysicsSystem physicsSystem, EMotionQuality motionQuality)
	{
		BodyInterface bi = physicsSystem.GetBodyInterface();

		const float speed = 250.0f;
		const float WallThickness = 0.2f;
		const float HalfBoxSize = 50.0f;
		const float PosRange = 0.9f * HalfBoxSize;

		// Create hollow box to enclose the objects
		BodyCreationSettings bodySettings = new(new BoxShape(new Vec3(HalfBoxSize, WallThickness, HalfBoxSize)), new RVec3(0, -(Real)HalfBoxSize, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING);
		bodySettings.mRestitution = 1.0f;
		bodySettings.mFriction = 1.0f;
		bi.CreateAndAddBody(bodySettings, EActivation.DontActivate);
		bodySettings.mPosition = new RVec3(0, (Real)HalfBoxSize, 0);
		bi.CreateAndAddBody(bodySettings, EActivation.DontActivate);
		bodySettings.mPosition = new RVec3(0, 0, -(Real)HalfBoxSize);
		bodySettings.mRotation = Quat.sRotation(Vec3.sAxisX(), 0.5f * JPH_PI);
		bi.CreateAndAddBody(bodySettings, EActivation.DontActivate);
		bodySettings.mPosition = new RVec3(0, 0, (Real)HalfBoxSize);
		bi.CreateAndAddBody(bodySettings, EActivation.DontActivate);
		bodySettings.mPosition = new RVec3(-(Real)HalfBoxSize, 0, 0);
		bodySettings.mRotation = Quat.sRotation(Vec3.sAxisZ(), 0.5f * JPH_PI);
		bi.CreateAndAddBody(bodySettings, EActivation.DontActivate);
		bodySettings.mPosition = new RVec3((Real)HalfBoxSize, 0, 0);
		bi.CreateAndAddBody(bodySettings, EActivation.DontActivate);

		// Create dynamic box
		BodyCreationSettings dynamicBodySettings = new(_shapes[0], RVec3.sZero(), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
		dynamicBodySettings.mMotionQuality = EMotionQuality.LinearCast;

		// Create many instances with high velocity (don't use std::uniform_real_distribution as that is not cross platform deterministic)
		Mt19937 rnd = new();
		var randomFloat = (Mt19937 inRnd, float min, float max) => min + (float)(inRnd.Invoke() - inRnd.min()) * (max - min) / (float)(inRnd.max() - inRnd.min());
		for (int i = 0; i < 5000; ++i)
		{
			// Note that we explicitly order x, y and z. Calling this in the constructor means they get called in a different order on different platforms. This breaks cross platform determinism.
			Real x = (Real)randomFloat(rnd, -PosRange, PosRange);
			Real y = (Real)randomFloat(rnd, -PosRange, PosRange);
			Real z = (Real)randomFloat(rnd, -PosRange, PosRange);

			dynamicBodySettings.SetShape(_shapes[i % _shapes.Count]);
			dynamicBodySettings.mPosition = new RVec3(x, y, z);
			dynamicBodySettings.mRotation = Quat.sRandom(rnd);
			dynamicBodySettings.mFriction = randomFloat(rnd, 0.5f, 1.0f);
			dynamicBodySettings.mRestitution = randomFloat(rnd, 0.9f, 1.0f);
			dynamicBodySettings.mLinearVelocity = speed * Vec3.sRandom(rnd);
			bi.CreateAndAddBody(dynamicBodySettings, EActivation.Activate);
		}
	}

	private List<Shape> _shapes;
}
