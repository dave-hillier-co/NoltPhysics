// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2025 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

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
		pyramid.TriangleVertices = new() { new Float3(1, 0, 1), new Float3(1, 0, -1), new Float3(-1, 0, -1), new Float3(-1, 0, 1), new Float3(0.1f, 1, 0.1f), new Float3(0.1f, 1, -0.1f), new Float3(-0.1f, 1, -0.1f), new Float3(-0.1f, 1, 0.1f) };
		pyramid.IndexedTriangles = new() { new IndexedTriangle(0, 1, 4), new IndexedTriangle(4, 1, 5), new IndexedTriangle(1, 2, 5), new IndexedTriangle(2, 6, 5), new IndexedTriangle(2, 3, 6), new IndexedTriangle(3, 7, 6), new IndexedTriangle(3, 0, 7), new IndexedTriangle(0, 4, 7), new IndexedTriangle(4, 5, 6), new IndexedTriangle(4, 6, 7) };
		// pyramid.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)

		// Create floor of many pyramids
		StaticCompoundShapeSettings compound = new StaticCompoundShapeSettings();
		for (int x = -10; x <= 10; ++x)
			for (int z = -10; z <= 10; ++z)
				compound.AddShape(new Vec3(x * 2.0f, 0, z * 2.0f), Quat.Identity(), pyramid);
		// compound.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)

		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(compound, RVec3.Zero(), Quat.Identity(), MotionType.Static, Layers.NON_MOVING), Activation.DontActivate);

		// A kinematic sensor that also detects static bodies
		BodyCreationSettings sensor_settings = new BodyCreationSettings(new BoxShape(Vec3.Replicate(10.0f)), new RVec3(0, 5, 0), Quat.Identity(), MotionType.Kinematic, Layers.MOVING); // Put in a layer that collides with static
		sensor_settings.IsSensor = true;
		sensor_settings.CollideKinematicVsNonDynamic = true;
		sensor_settings.UseManifoldReduction = false;
		mSensorID = mBodyInterface.CreateAndAddBody(sensor_settings, Activation.Activate);

		// Dynamic bodies
		for (int i = 0; i < 10; ++i)
			mBodyIDs.Add(mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(0.1f, 0.5f, 0.2f)), RVec3.Zero(), Quat.Identity(), MotionType.Dynamic, Layers.MOVING), Activation.Activate));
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
			mPhysicsSystem.SetSimCollideBodyVsBody(PhysicsSystem.DefaultSimCollideBodyVsBody);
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
		DebugRenderer.Instance.DrawText3D(new RVec3(0, 5, 0), mode_string);

		// If the mode changes
		if (mode != mPrevMode)
		{
			// Start all bodies from the top
			for (int i = 0; i < (int)mBodyIDs.Count; ++i)
			{
				BodyID id = mBodyIDs[i];
				mBodyInterface.SetPositionRotationAndVelocity(id, new RVec3(-(Real)4.9 + i * (Real)1.0, (Real)5.0, 0), Quat.Identity(), Vec3.Zero(), Vec3.Zero());
				mBodyInterface.ActivateBody(id);
			}

			// Invalidate collisions with sensor to refresh contacts
			mBodyInterface.InvalidateContactCache(mSensorID);

			mPrevMode = mode;
		}
	}

	// If this test implements a contact listener, it should be returned here
	public override ContactListener GetContactListener()	{ return mContactListener ??= new ContactListenerAdapter(this); }

	// See: ContactListener
	public void		OnContactAdded(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
	{
		if (!inBody1.IsSensor())
		{
			ContactPoints points1 = inManifold.RelativeContactPointsOn1;
			mDebugRenderer.DrawWirePolygon(RMat44.Translation(inManifold.BaseOffset), ref points1, Color.Green, 0.01f);
			Vec3 average = Vec3.Zero();
			foreach (Vec3 p in inManifold.RelativeContactPointsOn1)
				average += p;
			average /= (float)inManifold.RelativeContactPointsOn1.Count;
			mDebugRenderer.DrawArrow(inManifold.BaseOffset + average, inManifold.BaseOffset + average - inManifold.WorldSpaceNormal, Color.Yellow, 0.1f);
		}
		if (!inBody2.IsSensor())
		{
			ContactPoints points2 = inManifold.RelativeContactPointsOn2;
			mDebugRenderer.DrawWirePolygon(RMat44.Translation(inManifold.BaseOffset), ref points2, Color.Green, 0.01f);
			Vec3 average = Vec3.Zero();
			foreach (Vec3 p in inManifold.RelativeContactPointsOn2)
				average += p;
			average /= (float)inManifold.RelativeContactPointsOn2.Count;
			mDebugRenderer.DrawArrow(inManifold.BaseOffset + average, inManifold.BaseOffset + average + inManifold.WorldSpaceNormal, Color.Yellow, 0.1f);
		}
	}

	public void		OnContactPersisted(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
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
		inStream.Read(ref mPrevMode);
		inStream.Read(ref mTime);
	}

	// Deviation: C# has one base class, so the ContactListener base of the source is a nested adapter that forwards to the members above
	private sealed class ContactListenerAdapter : ContactListener
	{
		private readonly SimCollideBodyVsBodyTest mOwner;

		public ContactListenerAdapter(SimCollideBodyVsBodyTest inOwner) { mOwner = inOwner; }

		public override void OnContactAdded(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
		{
			mOwner.OnContactAdded(inBody1, inBody2, inManifold, ref ioSettings);
		}

		public override void OnContactPersisted(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
		{
			mOwner.OnContactPersisted(inBody1, inBody2, inManifold, ref ioSettings);
		}
	}

	private ContactListenerAdapter mContactListener;

	private int					mPrevMode = -1;						// Previous mode
	private float				mTime = 0.0f;						// Total elapsed time

	private BodyID				mSensorID = new BodyID();							// Body ID of the sensor
	private BodyIDVector		mBodyIDs = new BodyIDVector();							// List of dynamic bodies

	private static void sCollideBodyVsBodyPerBody<LeafCollector>(Body inBody1, Body inBody2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, ref CollideShapeSettings ioCollideShapeSettings, CollideShapeCollector ioCollector, ShapeFilter inShapeFilter) where LeafCollector : CollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>, new()
	{
		if (inBody1.IsSensor() || inBody2.IsSensor())
		{
			// A sensor will return max 1 hit per body pair
			LeafCollector collector = new LeafCollector();
			SubShapeIDCreator part1 = new SubShapeIDCreator(), part2 = new SubShapeIDCreator();
			CollisionDispatch.CollideShapeVsShape(inBody1.GetShape(), inBody2.GetShape(), Vec3.One(), Vec3.One(), inCenterOfMassTransform1, inCenterOfMassTransform2, part1, part2, ioCollideShapeSettings, collector);
			if (collector is AnyHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> anyHit)
			{
				if (anyHit.HadHit())
					ioCollector.AddHit(anyHit.Hit);
			}
			else if (collector is ClosestHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> closestHit)
			{
				if (closestHit.HadHit())
					ioCollector.AddHit(closestHit.Hit);
			}
		}
		else
		{
			// If not a sensor: fall back to the default
			PhysicsSystem.DefaultSimCollideBodyVsBody(inBody1, inBody2, inCenterOfMassTransform1, inCenterOfMassTransform2, ref ioCollideShapeSettings, ioCollector, inShapeFilter);
		}
	}

	private static void sCollideBodyVsBodyPerLeaf<LeafCollector>(Body inBody1, Body inBody2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, ref CollideShapeSettings ioCollideShapeSettings, CollideShapeCollector ioCollector, ShapeFilter inShapeFilter) where LeafCollector : CollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>, new()
	{
		if (inBody1.IsSensor() || inBody2.IsSensor())
		{
			// A sensor will return 1 hit per leaf shape pair
			SubShapeIDCreator part1 = new SubShapeIDCreator(), part2 = new SubShapeIDCreator();
			CollideShapeVsShapePerLeaf<LeafCollector>(inBody1.GetShape(), inBody2.GetShape(), Vec3.One(), Vec3.One(), inCenterOfMassTransform1, inCenterOfMassTransform2, part1, part2, ioCollideShapeSettings, ioCollector, inShapeFilter);
		}
		else
		{
			// If not a sensor: fall back to the default
			PhysicsSystem.DefaultSimCollideBodyVsBody(inBody1, inBody2, inCenterOfMassTransform1, inCenterOfMassTransform2, ref ioCollideShapeSettings, ioCollector, inShapeFilter);
		}
	}
}
