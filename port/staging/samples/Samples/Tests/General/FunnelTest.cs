// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class FunnelTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Spawns a lot of objects and drops them into a funnel to check for performance / stability issues.";
	}

	// See: Test
	public override void Initialize()
	{
		Shape box = new BoxShape(new Vec3(50, 1, 50), 0.0f);

		// Funnel
		for (int i = 0; i < 4; ++i)
		{
			Quat rotation = Quat.sRotation(Vec3.sAxisY(), 0.5f * JPH_PI * i);

			mBodyInterface.CreateAndAddBody(new BodyCreationSettings(box, (RVec3)(rotation * new Vec3(25, 25, 0)), rotation * Quat.sRotation(Vec3.sAxisZ(), 0.25f * JPH_PI), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);
		}

		var random = new Mt19937();
		var feature_size = new UniformRealDistribution<float>(0.1f, 2.0f);
		var position_variation = new UniformRealDistribution<float>(-40, 40);
		var scale_variation = new UniformRealDistribution<float>(-1.5f, 1.5f);

		// Random scale
		Vec3 scale = new Vec3(scale_variation.Invoke(random), scale_variation.Invoke(random), scale_variation.Invoke(random));

		// Make it minimally -0.5 or 0.5 depending on the sign
		scale += Vec3.sSelect(Vec3.sReplicate(-0.5f), Vec3.sReplicate(0.5f), Vec3.sGreaterOrEqual(scale, Vec3.sZero()));

		Shape shape = null;
		for (int i = 0; i < 1000; ++i)
		{
			switch (random.Invoke() % 10)
			{
			case 0:
				{
					shape = new SphereShape(feature_size.Invoke(random));
					scale = scale.Swizzle(SWIZZLE_X, SWIZZLE_X, SWIZZLE_X); // Only uniform scale supported
					break;
				}

			case 1:
				{
					shape = new BoxShape(new Vec3(feature_size.Invoke(random), feature_size.Invoke(random), feature_size.Invoke(random)));
					break;
				}

			case 2:
				{
					// Create random points
					List<Vec3> points = new List<Vec3>();
					for (int j = 0; j < 20; ++j)
						points.Add(feature_size.Invoke(random) * Vec3.sRandom(random));
					shape = new ConvexHullShapeSettings(points).Create().Get();
					break;
				}

			case 3:
				{
					shape = new CapsuleShape(0.5f * feature_size.Invoke(random), feature_size.Invoke(random));
					scale = scale.Swizzle(SWIZZLE_X, SWIZZLE_X, SWIZZLE_X); // Only uniform scale supported
					break;
				}

			case 4:
				{
					float top = feature_size.Invoke(random);
					float bottom = feature_size.Invoke(random);
					// PORT-TODO(other): max(a, b) is (a < b ? b : a) evaluated once per argument; a draws from the engine, so it is hoisted to a temporary
					float half_height_a = 0.5f * feature_size.Invoke(random);
					float half_height = (half_height_a < 0.5f * MathF.Abs(top - bottom) + 0.001f) ? 0.5f * MathF.Abs(top - bottom) + 0.001f : half_height_a;
					shape = new TaperedCapsuleShapeSettings(half_height, top, bottom).Create().Get();
					scale = scale.Swizzle(SWIZZLE_X, SWIZZLE_X, SWIZZLE_X); // Only uniform scale supported
					break;
				}

			case 5:
				{
					shape = new CylinderShape(0.5f * feature_size.Invoke(random), feature_size.Invoke(random));
					scale = scale.Swizzle(SWIZZLE_X, SWIZZLE_Y, SWIZZLE_X); // Scale X must be same as Z
					break;
				}

			case 6:
				{
					shape = new TaperedCylinderShapeSettings(0.5f * feature_size.Invoke(random), feature_size.Invoke(random), feature_size.Invoke(random)).Create().Get();
					scale = scale.Swizzle(SWIZZLE_X, SWIZZLE_Y, SWIZZLE_X); // Scale X must be same as Z
					break;
				}

			case 7:
				{
					shape = new TaperedCylinderShapeSettings(0.5f * feature_size.Invoke(random), 0.0f, feature_size.Invoke(random), 0.0f).Create().Get();
					scale = scale.Swizzle(SWIZZLE_X, SWIZZLE_Y, SWIZZLE_X); // Scale X must be same as Z
					break;
				}

			case 8:
				{
					// Simple compound
					StaticCompoundShapeSettings compound_shape_settings = new StaticCompoundShapeSettings();
					compound_shape_settings.AddShape(Vec3.sZero(), Quat.sIdentity(), new CapsuleShape(1, 0.1f));
					compound_shape_settings.AddShape(new Vec3(0, -1, 0), Quat.sIdentity(), new SphereShape(0.5f));
					compound_shape_settings.AddShape(new Vec3(0, 1, 0), Quat.sIdentity(), new SphereShape(0.5f));
					shape = compound_shape_settings.Create().Get();
					scale = scale.Swizzle(SWIZZLE_X, SWIZZLE_X, SWIZZLE_X); // Only uniform scale supported
					break;
				}

			case 9:
				{
					// Compound with sub compound and rotation
					StaticCompoundShapeSettings sub_compound = new StaticCompoundShapeSettings();
					sub_compound.AddShape(new Vec3(0, 0.75f, 0), Quat.sRotation(Vec3.sAxisZ(), 0.5f * JPH_PI), new BoxShape(new Vec3(0.75f, 0.25f, 0.2f)));
					sub_compound.AddShape(new Vec3(0.75f, 0, 0), Quat.sRotation(Vec3.sAxisZ(), 0.5f * JPH_PI), new CylinderShape(0.75f, 0.2f));
					sub_compound.AddShape(new Vec3(0, 0, 0.75f), Quat.sRotation(Vec3.sAxisX(), 0.5f * JPH_PI), new TaperedCapsuleShapeSettings(0.75f, 0.25f, 0.2f));
					StaticCompoundShapeSettings compound_shape_settings = new StaticCompoundShapeSettings();
					compound_shape_settings.AddShape(new Vec3(0, 0, 0), Quat.sRotation(Vec3.sAxisX(), -0.25f * JPH_PI) * Quat.sRotation(Vec3.sAxisZ(), 0.25f * JPH_PI), sub_compound);
					compound_shape_settings.AddShape(new Vec3(0, -0.1f, 0), Quat.sRotation(Vec3.sAxisX(), 0.25f * JPH_PI) * Quat.sRotation(Vec3.sAxisZ(), -0.75f * JPH_PI), sub_compound);
					shape = compound_shape_settings.Create().Get();
					scale = scale.Swizzle(SWIZZLE_X, SWIZZLE_X, SWIZZLE_X); // Only uniform scale supported
					break;
				}
			}

			// Scale the shape
			if ((random.Invoke() % 3) == 0)
				shape = new ScaledShape(shape, scale);

			RVec3 position = new RVec3(position_variation.Invoke(random), 100.0f + position_variation.Invoke(random), position_variation.Invoke(random));
			mBodyInterface.CreateAndAddBody(new BodyCreationSettings(shape, position, Quat.sRandom(random), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);
		}
	}

	public override void GetInitialCamera(ref CameraState ioState)
	{
		RVec3 cam_tgt = new RVec3(0, 50, 0);
		ioState.mPos = new RVec3(50, 100, 50);
		ioState.mForward = ((Vec3)(cam_tgt - ioState.mPos)).Normalized();
	}
}
