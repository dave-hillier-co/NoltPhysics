// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class HighSpeedTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Spawns a number of high speed objects to check that they don't tunnel through geometry.";
	}

	// See: Test
	public override void Initialize()
	{
		switch (sSelectedScene)
		{
		case 0:
			CreateSimpleScene();
			break;

		case 1:
			CreateConvexOnLargeTriangles();
			break;

		case 2:
			CreateConvexOnTerrain1();
			break;

		default:
			JPH.Assert(false);
			break;
		}
	}

	// Number used to scale the terrain and camera movement to the scene
	public override float GetWorldScale()
	{
		return sSelectedScene == 0 ? 1.0f : 0.2f;
	}

	// Optional settings menu
	public override bool HasSettingsMenu()
	{
		return true;
	}

	public override void CreateSettingsMenu(DebugUI inUI, UIElement inSubMenu)
	{
		inUI.CreateTextButton(inSubMenu, "Select Scene", () =>
		{
			UIElement scene_name = inUI.CreateMenu();
			for (uint i = 0; i < (uint)sScenes.Length; ++i)
			{
				uint scene_index = i;
				inUI.CreateTextButton(scene_name, sScenes[i], () => { sSelectedScene = (int)scene_index; RestartTest(); });
			}
			inUI.ShowMenu(scene_name);
		});
	}

	private void CreateDynamicObject(RVec3Arg inPosition, Vec3Arg inVelocity, Shape inShape, MotionQuality inMotionQuality = MotionQuality.LinearCast)
	{
		BodyCreationSettings creation_settings = new BodyCreationSettings();
		creation_settings.SetShape(inShape);
		creation_settings.Friction = 0.0f;
		creation_settings.Restitution = 1.0f;
		creation_settings.LinearDamping = 0.0f;
		creation_settings.AngularDamping = 0.0f;
		creation_settings.MotionQuality = inMotionQuality;
		creation_settings.mObjectLayer = Layers.MOVING;
		creation_settings.Position = inPosition;

		Body body = mBodyInterface.CreateBody(creation_settings);
		body.SetLinearVelocity(inVelocity);
		mBodyInterface.AddBody(body.ID, inVelocity.IsNearZero() ? Activation.DontActivate : Activation.Activate);
	}

	private void CreateDominoBlocks(RVec3Arg inOffset, int inNumWalls, float inDensity, float inRadius)
	{
		BodyCreationSettings box_settings = new BodyCreationSettings();
		BoxShape box_shape = new BoxShape(new Vec3(0.9f, 1.0f, 0.1f));
		box_shape.SetDensity(inDensity); // Make box more heavy so the bouncing ball keeps a higher velocity
		box_settings.SetShape(box_shape);
		box_settings.mObjectLayer = Layers.MOVING;

		// U shaped set of thin boxes
		for (int i = 0; i < inNumWalls; ++i)
		{
			box_settings.Position = inOffset + new Vec3(2.0f * i, 1, -1.1f - inRadius);
			mBodyInterface.CreateAndAddBody(box_settings, Activation.DontActivate);

			box_settings.Position = inOffset + new Vec3(2.0f * i, 1, +1.1f + inRadius);
			mBodyInterface.CreateAndAddBody(box_settings, Activation.DontActivate);
		}

		box_settings.Position = inOffset + new Vec3(-1.1f - inRadius, 1, 0);
		box_settings.Rotation = Quat.Rotation(Vec3.AxisY(), 0.5f * JPH_PI);
		mBodyInterface.CreateAndAddBody(box_settings, Activation.DontActivate);
	}

	[SkipLocalsInit]
	private void CreateFastSmallConvexObjects()
	{
		// Create small convex hull
		List<Vec3> vertices = [
			new Vec3(-0.044661f, 0.001230f, 0.003877f),
			new Vec3(-0.024743f, -0.042562f, 0.003877f),
			new Vec3(-0.012336f, -0.021073f, 0.048484f),
			new Vec3(0.016066f, 0.028121f, -0.049904f),
			new Vec3(-0.023734f, 0.043275f, -0.024153f),
			new Vec3(0.020812f, 0.036341f, -0.019530f),
			new Vec3(0.012495f, 0.021936f, 0.045288f),
			new Vec3(0.026750f, 0.001230f, 0.049273f),
			new Vec3(0.045495f, 0.001230f, -0.022077f),
			new Vec3(0.022193f, -0.036274f, -0.021126f),
			new Vec3(0.022781f, -0.037291f, 0.029558f),
			new Vec3(0.014691f, -0.023280f, 0.052897f),
			new Vec3(-0.012187f, -0.020815f, -0.040214f),
			new Vec3(0.000541f, 0.001230f, -0.056224f),
			new Vec3(-0.039882f, 0.001230f, -0.019461f),
			new Vec3(0.000541f, 0.001230f, 0.056022f),
			new Vec3(-0.020614f, -0.035411f, -0.020551f),
			new Vec3(-0.019485f, 0.035916f, 0.027001f),
			new Vec3(-0.023968f, 0.043680f, 0.003877f),
			new Vec3(-0.020051f, 0.001230f, 0.039543f),
			new Vec3(0.026213f, 0.001230f, -0.040589f),
			new Vec3(-0.010797f, 0.020868f, 0.043152f),
			new Vec3(-0.012378f, 0.023607f, -0.040876f)
		];
		ConvexHullShapeSettings convex_settings = new ConvexHullShapeSettings(vertices);
		// convex_settings.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)
		BodyCreationSettings body_settings = new BodyCreationSettings(convex_settings, RVec3.Zero(), Quat.Identity(), MotionType.Dynamic, Layers.MOVING);
		body_settings.MotionQuality = MotionQuality.LinearCast;

		// Create many instances with high velocity
		var rnd = new Mt19937();
		var restitution_distrib = new UniformRealDistribution<float>(0.0f, 0.1f);
		var velocity_distrib = new UniformRealDistribution<float>(-10.0f, 10.0f);
		for (int x = -25; x < 25; ++x)
			for (int y = -25 ; y < 25; ++y)
			{
				// Cast a ray to find the terrain
				RVec3 origin = new RVec3((Real)x, (Real)100.0, (Real)y);
				Vec3 direction = new Vec3(0, -100.0f, 0);
				RRayCast ray = new RRayCast(origin, direction);
				RayCastResult hit = new RayCastResult();
				if (mPhysicsSystem.GetNarrowPhaseQuery().CastRay(ray, ref hit, new SpecifiedBroadPhaseLayerFilter(BroadPhaseLayers.NON_MOVING), new SpecifiedObjectLayerFilter(Layers.NON_MOVING)))
				{
					// Place 10m above terrain
					body_settings.Position = ray.GetPointOnRay(hit.Fraction) + new RVec3(0, 10, 0);
					body_settings.Rotation = Quat.Random(rnd);
					body_settings.Restitution = restitution_distrib.Invoke(rnd);

					Body body = mPhysicsSystem.GetBodyInterface().CreateBody(body_settings);
					body.SetLinearVelocity(new Vec3(velocity_distrib.Invoke(rnd), -100.0f, velocity_distrib.Invoke(rnd)));
					mPhysicsSystem.GetBodyInterface().AddBody(body.ID, Activation.Activate);
				}
			}
	}

	private void CreateSimpleScene()
	{
		// Floor
		CreateFloor();

		const float radius = 0.1f;
		const int num_walls = 5;
		const float density = 2000.0f;
		const float speed = 240.0f;

		RVec3 offset = new RVec3(0, 0, -30);

		{
			// U shaped set of thin walls
			TriangleList triangles = new TriangleList();
			for (int i = 0; i < num_walls; ++i)
			{
				triangles.Add(new Triangle(new Float3(2.0f*i-1,0,-1-radius), new Float3(2.0f*i+1,0,-1-radius), new Float3(2.0f*i,2,-1-radius)));
				triangles.Add(new Triangle(new Float3(2.0f*i-1,0,1+radius), new Float3(2.0f*i,2,1+radius), new Float3(2.0f*i+1,0,1+radius)));
			}
			triangles.Add(new Triangle(new Float3(-1-radius,0,-1), new Float3(-1-radius,2,0), new Float3(-1-radius,0,1)));
			Body walls = mBodyInterface.CreateBody(new BodyCreationSettings(new MeshShapeSettings(triangles), offset, Quat.Identity(), MotionType.Static, Layers.NON_MOVING));
			walls.SetRestitution(1.0f);
			walls.SetFriction(0.0f);
			mBodyInterface.AddBody(walls.ID, Activation.DontActivate);

			// Fast moving sphere against mesh
			CreateDynamicObject(offset + new Vec3(2.0f * num_walls - 1, 1, 0), new Vec3(-speed, 0, -speed), new SphereShape(radius));
		}

		offset += new Vec3(0, 0, 5);

		{
			// Create wall of domino blocks
			CreateDominoBlocks(offset, num_walls, density, radius);

			// Fast moving sphere against domino blocks
			CreateDynamicObject(offset + new Vec3(2.0f * num_walls - 1, 1, 0), new Vec3(-speed, 0, -speed), new SphereShape(radius));
		}

		offset += new Vec3(0, 0, 5);

		{
			// Create wall of domino blocks
			CreateDominoBlocks(offset, num_walls, density, radius);

			// Fast moving scaled box against domino blocks
			CreateDynamicObject(offset + new Vec3(2.0f * num_walls - 1, 1, 0), new Vec3(-speed, 0, -speed), new ScaledShape(new BoxShape(Vec3.Replicate(0.5f * radius), 0.01f), Vec3.Replicate(2.0f)));
		}

		offset += new Vec3(0, 0, 5);

		{
			// Fast moving box stuck in ground moving, one moving up, one moving down
			CreateDynamicObject(offset + new Vec3(-1, 0, 0), new Vec3(0, speed, 0), new BoxShape(Vec3.Replicate(radius)));
			CreateDynamicObject(offset + new Vec3(1, 0, 0), new Vec3(0, -speed, 0), new BoxShape(Vec3.Replicate(radius)));
		}

		offset += new Vec3(0, 0, 5);

		{
			// Single shape that has 4 walls to surround fast moving sphere
			BodyCreationSettings enclosing_settings = new BodyCreationSettings();
			BoxShapeSettings box_shape = new BoxShapeSettings(new Vec3(1.0f, 1.0f, 0.1f));
			StaticCompoundShapeSettings enclosing_shape = new StaticCompoundShapeSettings();
			enclosing_shape.AddShape(new Vec3(0, 0, 1), Quat.Identity(), box_shape);
			enclosing_shape.AddShape(new Vec3(0, 0, -1), Quat.Identity(), box_shape);
			enclosing_shape.AddShape(new Vec3(1, 0, 0), Quat.Rotation(Vec3.AxisY(), 0.5f * JPH_PI), box_shape);
			enclosing_shape.AddShape(new Vec3(-1, 0, 0), Quat.Rotation(Vec3.AxisY(), 0.5f * JPH_PI), box_shape);
			enclosing_settings.SetShapeSettings(enclosing_shape);
			enclosing_settings.MotionType = MotionType.Kinematic;
			enclosing_settings.mObjectLayer = Layers.MOVING;
			enclosing_settings.Position = offset + new Vec3(0, 1, 0);
			mBodyInterface.CreateAndAddBody(enclosing_settings, Activation.Activate);

			// Fast moving sphere in box
			CreateDynamicObject(offset + new Vec3(0, 0.5f, 0), new Vec3(-speed, 0, -0.5f * speed), new SphereShape(radius));
		}

		offset += new Vec3(0, 0, 5);

		{
			// Two boxes on a collision course
			CreateDynamicObject(offset + new Vec3(1, 0.5f, 0), new Vec3(-speed, 0, 0), new BoxShape(Vec3.Replicate(radius)));
			CreateDynamicObject(offset + new Vec3(-1, 0.5f, 0), new Vec3(speed, 0, 0), new BoxShape(Vec3.Replicate(radius)));
		}

		offset += new Vec3(0, 0, 5);

		{
			// Two boxes on a collision course, off center
			CreateDynamicObject(offset + new Vec3(1, 0.5f, 0), new Vec3(-speed, 0, 0), new BoxShape(Vec3.Replicate(radius)));
			CreateDynamicObject(offset + new Vec3(-1, 0.5f, radius), new Vec3(speed, 0, 0), new BoxShape(Vec3.Replicate(radius)));
		}

		offset += new Vec3(0, 0, 5);

		{
			// Two boxes on a collision course, one discrete
			CreateDynamicObject(offset + new Vec3(1, 0.5f, 0), new Vec3(-speed, 0, 0), new BoxShape(Vec3.Replicate(radius)));
			CreateDynamicObject(offset + new Vec3(-1, 0.5f, 0), new Vec3(60.0f, 0, 0), new BoxShape(Vec3.Replicate(radius)), MotionQuality.Discrete);
		}

		offset += new Vec3(0, 0, 5);

		{
			// Two boxes on a collision course, one inactive
			CreateDynamicObject(offset + new Vec3(1, 0.5f, 0), new Vec3(-speed, 0, 0), new BoxShape(Vec3.Replicate(radius)));
			CreateDynamicObject(offset + new Vec3(0, 0.5f, 0), Vec3.Zero(), new BoxShape(Vec3.Replicate(radius)));
		}

		offset += new Vec3(0, 0, 5);

		{
			// Two boxes on a collision course, one inactive and discrete
			CreateDynamicObject(offset + new Vec3(1, 0.5f, 0), new Vec3(-speed, 0, 0), new BoxShape(Vec3.Replicate(radius)));
			CreateDynamicObject(offset + new Vec3(0, 0.5f, 0), Vec3.Zero(), new BoxShape(Vec3.Replicate(radius)), MotionQuality.Discrete);
		}

		offset += new Vec3(0, 0, 5);

		{
			// Create long thin shape
			BoxShapeSettings box_settings = new BoxShapeSettings(new Vec3(0.05f, 0.8f, 0.03f), 0.015f);
			// box_settings.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)
			BodyCreationSettings body_settings = new BodyCreationSettings(box_settings, offset + new Vec3(0, 1, 0), Quat.Rotation(Vec3.AxisX(), 0.5f * JPH_PI), MotionType.Dynamic, Layers.MOVING);
			body_settings.MotionQuality = MotionQuality.LinearCast;
			body_settings.Restitution = 0.0f;
			body_settings.Friction = 1.0f;

			Body body = mPhysicsSystem.GetBodyInterface().CreateBody(body_settings);
			body.SetLinearVelocity(new Vec3(0, -100.0f, 0));
			mPhysicsSystem.GetBodyInterface().AddBody(body.ID, Activation.Activate);
		}

		offset += new Vec3(0, 0, 5);

		{
			// Create long thin shape under 45 degrees
			BoxShapeSettings box_settings = new BoxShapeSettings(new Vec3(0.05f, 0.8f, 0.03f), 0.015f);
			// box_settings.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)
			BodyCreationSettings body_settings = new BodyCreationSettings(box_settings, offset + new Vec3(0, 1, 0), Quat.Rotation(Vec3.AxisX(), 0.25f * JPH_PI), MotionType.Dynamic, Layers.MOVING);
			body_settings.MotionQuality = MotionQuality.LinearCast;
			body_settings.Restitution = 0.0f;
			body_settings.Friction = 1.0f;

			Body body = mPhysicsSystem.GetBodyInterface().CreateBody(body_settings);
			body.SetLinearVelocity(new Vec3(0, -100.0f, 0));
			mPhysicsSystem.GetBodyInterface().AddBody(body.ID, Activation.Activate);
		}

		offset += new Vec3(0, 0, 5);

		{
			// Create long thin shape with restitution
			BoxShapeSettings box_settings = new BoxShapeSettings(new Vec3(0.05f, 0.8f, 0.03f), 0.015f);
			// box_settings.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)
			BodyCreationSettings body_settings = new BodyCreationSettings(box_settings, offset + new Vec3(0, 1, 0), Quat.Rotation(Vec3.AxisX(), 0.5f * JPH_PI), MotionType.Dynamic, Layers.MOVING);
			body_settings.MotionQuality = MotionQuality.LinearCast;
			body_settings.Restitution = 1.0f;
			body_settings.Friction = 1.0f;

			Body body = mPhysicsSystem.GetBodyInterface().CreateBody(body_settings);
			body.SetLinearVelocity(new Vec3(0, -100.0f, 0));
			mPhysicsSystem.GetBodyInterface().AddBody(body.ID, Activation.Activate);
		}

		offset += new Vec3(0, 0, 5);

		{
			// Create long thin shape under 45 degrees with restitution
			BoxShapeSettings box_settings = new BoxShapeSettings(new Vec3(0.05f, 0.8f, 0.03f), 0.015f);
			// box_settings.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)
			BodyCreationSettings body_settings = new BodyCreationSettings(box_settings, offset + new Vec3(0, 1, 0), Quat.Rotation(Vec3.AxisX(), 0.25f * JPH_PI), MotionType.Dynamic, Layers.MOVING);
			body_settings.MotionQuality = MotionQuality.LinearCast;
			body_settings.Restitution = 1.0f;
			body_settings.Friction = 1.0f;

			Body body = mPhysicsSystem.GetBodyInterface().CreateBody(body_settings);
			body.SetLinearVelocity(new Vec3(0, -100.0f, 0));
			mPhysicsSystem.GetBodyInterface().AddBody(body.ID, Activation.Activate);
		}
	}

	private void CreateConvexOnLargeTriangles()
	{
		// Create floor
		CreateLargeTriangleFloor();

		CreateFastSmallConvexObjects();
	}

	private void CreateConvexOnTerrain1()
	{
		// Load scene
		PhysicsScene scene = default;
		using var stream = new AssetStream("terrain1.bof");
		if (!ObjectStreamIn.sReadObject(stream.Get(), out scene))
			FatalError("Failed to load scene");
		foreach (BodyCreationSettings body in scene.Bodies)
			body.mObjectLayer = Layers.NON_MOVING;
		scene.FixInvalidScales();
		scene.CreateBodies(mPhysicsSystem);

		CreateFastSmallConvexObjects();
	}

	private static readonly string[] sScenes = [
		"Simple",
		"Convex Hull On Large Triangles",
		"Convex Hull On Terrain1",
	];

	private static int sSelectedScene = 0;
}
