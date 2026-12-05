// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2025 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// PORT-TODO(type): derives from Test and ContactListener, both listed as class in the brief, so neither can become the interface the base-class rule needs
public class SimCollideBodyVsBodyTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return	"Overrides the collide body vs body function on the simulation to reduce the number of contact points generated between sensors and other objects in the simulation.\n" +
				"This can be useful to improve performance if you don't need to know about all contact points and are only interested in an overlap/no-overlap result.\n" +
				"The static world consists of a single compound shape with many pyramid sub shapes.";
	}

	// See: Test
	public override void		Initialize()
	{
		// Create pyramid with flat top
		MeshShapeSettings pyramid = new MeshShapeSettings();
		pyramid.mTriangleVertices = new() { new Float3(1, 0, 1), new Float3(1, 0, -1), new Float3(-1, 0, -1), new Float3(-1, 0, 1), new Float3(0.1f, 1, 0.1f), new Float3(0.1f, 1, -0.1f), new Float3(-0.1f, 1, -0.1f), new Float3(-0.1f, 1, 0.1f) };
		pyramid.mIndexedTriangles = new() { new IndexedTriangle(0, 1, 4), new IndexedTriangle(4, 1, 5), new IndexedTriangle(1, 2, 5), new IndexedTriangle(2, 6, 5), new IndexedTriangle(2, 3, 6), new IndexedTriangle(3, 7, 6), new IndexedTriangle(3, 0, 7), new IndexedTriangle(0, 4, 7), new IndexedTriangle(4, 5, 6), new IndexedTriangle(4, 6, 7) };
		pyramid.SetEmbedded();

		// Create floor of many pyramids
		StaticCompoundShapeSettings compound = new StaticCompoundShapeSettings();
		for (int x = -10; x <= 10; ++x)
			for (int z = -10; z <= 10; ++z)
				compound.AddShape(new Vec3(x * 2.0f, 0, z * 2.0f), Quat.sIdentity(), pyramid);
		compound.SetEmbedded();

		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(compound, RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// A kinematic sensor that also detects static bodies
		BodyCreationSettings sensor_settings = new BodyCreationSettings(new BoxShape(Vec3.sReplicate(10.0f)), new RVec3(0, 5, 0), Quat.sIdentity(), EMotionType.Kinematic, Layers.MOVING); // Put in a layer that collides with static
		sensor_settings.mIsSensor = true;
		sensor_settings.mCollideKinematicVsNonDynamic = true;
		sensor_settings.mUseManifoldReduction = false;
		mSensorID = mBodyInterface.CreateAndAddBody(sensor_settings, EActivation.Activate);

		// Dynamic bodies
		for (int i = 0; i < 10; ++i)
			mBodyIDs.Add(mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(0.1f, 0.5f, 0.2f)), RVec3.sZero(), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate));
	}

	public override void		PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		// Update time
		mTime += inParams.mDeltaTime;

		string mode_string = null;
		int mode = (int)(mTime / 3.0f) % 5;
		switch (mode)
		{
		default:
			mode_string = "Sensor: Collect all contact points";
			mPhysicsSystem.SetSimCollideBodyVsBody(PhysicsSystem.sDefaultSimCollideBodyVsBody);
			break;

		case 1:
			mode_string = "Sensor: Collect any contact point per body";
			mPhysicsSystem.SetSimCollideBodyVsBody(sCollideBodyVsBodyPerBody<AnyHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>>);
			break;

		case 2:
			mode_string = "Sensor: Collect deepest contact point per body";
			mPhysicsSystem.SetSimCollideBodyVsBody(sCollideBodyVsBodyPerBody<ClosestHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>>);
			break;

		case 3:
			mode_string = "Sensor: Collect any contact point per leaf shape";
			mPhysicsSystem.SetSimCollideBodyVsBody(sCollideBodyVsBodyPerLeaf<AnyHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>>);
			break;

		case 4:
			mode_string = "Sensor: Collect deepest contact point per leaf shape";
			mPhysicsSystem.SetSimCollideBodyVsBody(sCollideBodyVsBodyPerLeaf<ClosestHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>>);
			break;
		}
		DebugRenderer.sInstance.DrawText3D(new RVec3(0, 5, 0), mode_string);

		// If the mode changes
		if (mode != mPrevMode)
		{
			// Start all bodies from the top
			for (int i = 0; i < (int)mBodyIDs.Count; ++i)
			{
				BodyID id = mBodyIDs[i];
				mBodyInterface.SetPositionRotationAndVelocity(id, new RVec3(-(Real)4.9 + i * (Real)1.0, (Real)5.0, 0), Quat.sIdentity(), Vec3.sZero(), Vec3.sZero());
				mBodyInterface.ActivateBody(id);
			}

			// Invalidate collisions with sensor to refresh contacts
			mBodyInterface.InvalidateContactCache(mSensorID);

			mPrevMode = mode;
		}
	}

	// If this test implements a contact listener, it should be returned here
	public override ContactListener GetContactListener()	{ return this; }

	// See: ContactListener
	public override void		OnContactAdded(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
	{
		if (!inBody1.IsSensor())
		{
			// PORT-TODO(other): DrawWirePolygon takes its vertex array by ref, but inManifold is an in parameter, so its field cannot be passed by ref
			mDebugRenderer.DrawWirePolygon(RMat44.sTranslation(inManifold.mBaseOffset), ref inManifold.mRelativeContactPointsOn1, Color.sGreen, 0.01f);
			Vec3 average = Vec3.sZero();
			foreach (Vec3 p in inManifold.mRelativeContactPointsOn1)
				average += p;
			average /= (float)inManifold.mRelativeContactPointsOn1.Count;
			mDebugRenderer.DrawArrow(inManifold.mBaseOffset + average, inManifold.mBaseOffset + average - inManifold.mWorldSpaceNormal, Color.sYellow, 0.1f);
		}
		if (!inBody2.IsSensor())
		{
			// PORT-TODO(other): DrawWirePolygon takes its vertex array by ref, but inManifold is an in parameter, so its field cannot be passed by ref
			mDebugRenderer.DrawWirePolygon(RMat44.sTranslation(inManifold.mBaseOffset), ref inManifold.mRelativeContactPointsOn2, Color.sGreen, 0.01f);
			Vec3 average = Vec3.sZero();
			foreach (Vec3 p in inManifold.mRelativeContactPointsOn2)
				average += p;
			average /= (float)inManifold.mRelativeContactPointsOn2.Count;
			mDebugRenderer.DrawArrow(inManifold.mBaseOffset + average, inManifold.mBaseOffset + average + inManifold.mWorldSpaceNormal, Color.sYellow, 0.1f);
		}
	}

	public override void		OnContactPersisted(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
	{
		OnContactAdded(inBody1, inBody2, inManifold, ref ioSettings);
	}

	// Saving / restoring state for replay
	public override void		SaveState(StateRecorder inStream)
	{
		inStream.Write(mPrevMode);
		inStream.Write(mTime);
	}

	public override void		RestoreState(StateRecorder inStream)
	{
		inStream.Read(mPrevMode);
		inStream.Read(mTime);
	}

	private int					mPrevMode = -1;						// Previous mode
	private float				mTime = 0.0f;						// Total elapsed time

	private BodyID				mSensorID = new BodyID();							// Body ID of the sensor
	private BodyIDVector		mBodyIDs = new BodyIDVector();							// List of dynamic bodies

	// PORT-TODO(template): LeafCollector is constructed, has HadHit and mHit called on it, and the brief gives no contract for it
	private static void sCollideBodyVsBodyPerBody<LeafCollector>(Body inBody1, Body inBody2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, ref CollideShapeSettings ioCollideShapeSettings, CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
		if (inBody1.IsSensor() || inBody2.IsSensor())
		{
			// A sensor will return max 1 hit per body pair
			LeafCollector collector = new LeafCollector();
			SubShapeIDCreator part1 = new SubShapeIDCreator(), part2 = new SubShapeIDCreator();
			CollisionDispatch.sCollideShapeVsShape(inBody1.GetShape(), inBody2.GetShape(), Vec3.sOne(), Vec3.sOne(), inCenterOfMassTransform1, inCenterOfMassTransform2, part1, part2, ioCollideShapeSettings, collector);
			if (collector.HadHit())
				ioCollector.AddHit(collector.mHit);
		}
		else
		{
			// If not a sensor: fall back to the default
			PhysicsSystem.sDefaultSimCollideBodyVsBody(inBody1, inBody2, inCenterOfMassTransform1, inCenterOfMassTransform2, ioCollideShapeSettings, ioCollector, inShapeFilter);
		}
	}

	// PORT-TODO(template): LeafCollector is constructed and passed to CollideShapeVsShapePerLeaf, and the brief gives no contract for it
	private static void sCollideBodyVsBodyPerLeaf<LeafCollector>(Body inBody1, Body inBody2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, ref CollideShapeSettings ioCollideShapeSettings, CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
		if (inBody1.IsSensor() || inBody2.IsSensor())
		{
			// A sensor will return 1 hit per leaf shape pair
			SubShapeIDCreator part1 = new SubShapeIDCreator(), part2 = new SubShapeIDCreator();
			CollideShapeVsShapePerLeaf<LeafCollector>(inBody1.GetShape(), inBody2.GetShape(), Vec3.sOne(), Vec3.sOne(), inCenterOfMassTransform1, inCenterOfMassTransform2, part1, part2, ioCollideShapeSettings, ioCollector, inShapeFilter);
		}
		else
		{
			// If not a sensor: fall back to the default
			PhysicsSystem.sDefaultSimCollideBodyVsBody(inBody1, inBody2, inCenterOfMassTransform1, inCenterOfMassTransform2, ioCollideShapeSettings, ioCollector, inShapeFilter);
		}
	}
}
