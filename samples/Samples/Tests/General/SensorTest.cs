// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class SensorTest : Test, IDisposable
{
	public SensorTest()
	{
		for (int i = 0; i < NumSensors; ++i)
		{
			mSensorID[i] = new BodyID();
			mBodiesInSensor[i] = new List<BodyAndCount>();
		}
	}

	public override void Dispose()
	{
		// Destroy the ragdoll
		mRagdoll.RemoveFromPhysicsSystem();
		mRagdoll = null;
	}

	// Description of the test
	public override string GetDescription()
	{
		return "Different types of sensors. See the description of each sensor.";
	}

	// Number used to scale the terrain and camera movement to the scene
	public override float GetWorldScale()
	{
		return 0.2f;
	}

	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateFloor(400.0f);

		{
			// A static sensor that attracts dynamic bodies that enter its area
			BodyCreationSettings sensor_settings = new BodyCreationSettings(new SphereShape(10.0f), new RVec3(0, 10, 0), Quat.Identity(), MotionType.Static, Layers.SENSOR);
			sensor_settings.IsSensor = true;
			mSensorID[StaticAttractor] = mBodyInterface.CreateAndAddBody(sensor_settings, Activation.DontActivate);
			SetBodyLabel(mSensorID[StaticAttractor], "Static sensor that attracts dynamic bodies");
		}

		{
			// A static sensor that only detects active bodies
			BodyCreationSettings sensor_settings = new BodyCreationSettings(new BoxShape(Vec3.Replicate(5.0f)), new RVec3(-10, 5.1f, 0), Quat.Identity(), MotionType.Static, Layers.SENSOR);
			sensor_settings.IsSensor = true;
			mSensorID[StaticSensor] = mBodyInterface.CreateAndAddBody(sensor_settings, Activation.DontActivate);
			SetBodyLabel(mSensorID[StaticSensor], "Static sensor that detects active dynamic bodies");
		}

		{
			// A kinematic sensor that also detects sleeping bodies
			BodyCreationSettings sensor_settings = new BodyCreationSettings(new BoxShape(Vec3.Replicate(5.0f)), new RVec3(10, 5.1f, 0), Quat.Identity(), MotionType.Kinematic, Layers.SENSOR);
			sensor_settings.IsSensor = true;
			mSensorID[KinematicSensor] = mBodyInterface.CreateAndAddBody(sensor_settings, Activation.Activate);
			SetBodyLabel(mSensorID[KinematicSensor], "Kinematic sensor that also detects sleeping bodies");
		}

		{
			// A kinematic sensor that also detects static bodies
			BodyCreationSettings sensor_settings = new BodyCreationSettings(new BoxShape(Vec3.Replicate(5.0f)), new RVec3(25, 5.1f, 0), Quat.Identity(), MotionType.Kinematic, Layers.MOVING); // Put in a layer that collides with static
			sensor_settings.IsSensor = true;
			sensor_settings.CollideKinematicVsNonDynamic = true;
			mSensorID[SensorDetectingStatic] = mBodyInterface.CreateAndAddBody(sensor_settings, Activation.Activate);
			SetBodyLabel(mSensorID[SensorDetectingStatic], "Kinematic sensor that also detects sleeping and static bodies");
		}

		// Dynamic bodies
		for (int i = 0; i < 15; ++i)
			mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(0.1f, 0.5f, 0.2f)), new RVec3(-15.0f + i * 3.0f, 25, 0), Quat.Identity(), MotionType.Dynamic, Layers.MOVING), Activation.Activate);

		// Static bodies
		Span<RVec3> static_positions = [new RVec3(-14, 1, 4), new RVec3(6, 1, 4), new RVec3(21, 1, 4)];
		foreach (RVec3 p in static_positions)
			mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(Vec3.Replicate(0.5f)), p, Quat.Identity(), MotionType.Static, Layers.NON_MOVING), Activation.Activate);

		// Load ragdoll
		RagdollSettings ragdoll_settings = RagdollLoader.sLoad("Human.tof", MotionType.Dynamic);
		if (ragdoll_settings == null)
			FatalError("Could not load ragdoll");

		// Create pose
		SkeletonPose ragdoll_pose = new SkeletonPose();
		ragdoll_pose.SetSkeleton(ragdoll_settings.GetSkeleton());
		{
			SkeletalAnimation animation = default;
			using var stream = new AssetStream("Human/dead_pose1.tof");
			if (!ObjectStreamIn.sReadObject(stream.Get(), out animation))
				FatalError("Could not open animation");
			animation.Sample(0.0f, ref ragdoll_pose);
		}
		ragdoll_pose.RootOffset = new RVec3(0, 30, 0);
		ragdoll_pose.CalculateJointMatrices();

		// Create ragdoll
		mRagdoll = ragdoll_settings.CreateRagdoll(1, 0, mPhysicsSystem);
		mRagdoll.SetPose(ragdoll_pose);
		mRagdoll.AddToPhysicsSystem(Activation.Activate);

		// Create kinematic body
		BodyCreationSettings kinematic_settings = new BodyCreationSettings(new BoxShape(new Vec3(0.25f, 0.5f, 1.0f)), new RVec3(-20, 10, 0), Quat.Identity(), MotionType.Kinematic, Layers.MOVING);
		Body kinematic = mBodyInterface.CreateBody(kinematic_settings);
		mKinematicBodyID = kinematic.ID;
		mBodyInterface.AddBody(kinematic.ID, Activation.Activate);
	}

	// See: Test
	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		// Update time
		mTime += inParams.mDeltaTime;

		// Move kinematic body
		RVec3 kinematic_pos = new RVec3(-20.0f * Cos(mTime), 10, 0);
		mBodyInterface.MoveKinematic(mKinematicBodyID, kinematic_pos, Quat.Identity(), inParams.mDeltaTime);

		// Draw if body is in sensor
		Span<Color> sensor_color = [Color.Red, Color.Green, Color.Blue, Color.Purple];
		for (int sensor = 0; sensor < NumSensors; ++sensor)
			foreach (BodyAndCount body_and_count in mBodiesInSensor[sensor])
			{
				AABox bounds = mBodyInterface.GetTransformedShape(body_and_count.mBodyID).GetWorldSpaceBounds();
				bounds.ExpandBy(Vec3.Replicate(0.01f * sensor));
				mDebugRenderer.DrawWireBox(bounds, sensor_color[sensor]);
			}

		// Apply forces to dynamic bodies in sensor
		using var @lock = mMutex.EnterScope();

		RVec3 center = new RVec3(0, 10, 0);
		float centrifugal_force = 10.0f;
		Vec3 gravity = mPhysicsSystem.Gravity;

		foreach (BodyAndCount body_and_count in mBodiesInSensor[StaticAttractor])
		{
			using var body_lock = new BodyLockWrite(mPhysicsSystem.BodyLockInterface, body_and_count.mBodyID);
			if (body_lock.Succeeded())
			{
				Body body = body_lock.GetBody();
				if (body.IsKinematic)
					continue;

				// Calculate centrifugal acceleration
				Vec3 acceleration = (Vec3)(center - body.GetPosition());
				float length = acceleration.Length();
				if (length > 0.0f)
					acceleration *= centrifugal_force / length;
				else
					acceleration = Vec3.Zero();

				// Draw acceleration
				mDebugRenderer.DrawArrow(body.GetPosition(), body.GetPosition() + acceleration, Color.Green, 0.1f);

				// Cancel gravity
				acceleration -= gravity;

				// Apply as force
				body.AddForce(acceleration / body.GetMotionProperties().GetInverseMass());
			}
		}
	}

	// If this test implements a contact listener, it should be returned here
	public override ContactListener GetContactListener()
	{
		return mContactListener ??= new ContactListenerAdapter(this);
	}

	// See: ContactListener
	public void OnContactAdded(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
	{
		for (int sensor = 0; sensor < NumSensors; ++sensor)
		{
			BodyID sensor_id = mSensorID[sensor];

			// Check which body is the sensor
			BodyID body_id;
			if (inBody1.ID == sensor_id)
				body_id = inBody2.ID;
			else if (inBody2.ID == sensor_id)
				body_id = inBody1.ID;
			else
				continue;

			using var @lock = mMutex.EnterScope();

			// Add to list and make sure that the list remains sorted for determinism (contacts can be added from multiple threads)
			BodyAndCount body_and_count = new BodyAndCount { mBodyID = body_id, mCount = 1 };
			List<BodyAndCount> bodies_in_sensor = mBodiesInSensor[sensor];
			int b = PortAlgorithms.LowerBound(bodies_in_sensor, body_and_count, (BodyAndCount element, BodyAndCount value) => element < value);
			if (b != bodies_in_sensor.Count && bodies_in_sensor[b].mBodyID == body_id)
			{
				// This is the right body, increment reference
				CollectionsMarshal.AsSpan(bodies_in_sensor)[b].mCount++;
				return;
			}
			bodies_in_sensor.Insert(b, body_and_count);
		}
	}

	public void OnContactRemoved(in SubShapeIDPair inSubShapePair)
	{
		for (int sensor = 0; sensor < NumSensors; ++sensor)
		{
			BodyID sensor_id = mSensorID[sensor];

			// Check which body is the sensor
			BodyID body_id;
			if (inSubShapePair.Body1ID == sensor_id)
				body_id = inSubShapePair.Body2ID;
			else if (inSubShapePair.Body2ID == sensor_id)
				body_id = inSubShapePair.Body1ID;
			else
				continue;

			using var @lock = mMutex.EnterScope();

			// Remove from list
			BodyAndCount body_and_count = new BodyAndCount { mBodyID = body_id, mCount = 1 };
			List<BodyAndCount> bodies_in_sensor = mBodiesInSensor[sensor];
			int b = PortAlgorithms.LowerBound(bodies_in_sensor, body_and_count, (BodyAndCount element, BodyAndCount value) => element < value);
			if (b != bodies_in_sensor.Count && bodies_in_sensor[b].mBodyID == body_id)
			{
				// This is the right body, increment reference
				JPH.Assert(bodies_in_sensor[b].mCount > 0);
				CollectionsMarshal.AsSpan(bodies_in_sensor)[b].mCount--;

				// When last reference remove from the list
				if (bodies_in_sensor[b].mCount == 0)
					bodies_in_sensor.RemoveAt(b);
				return;
			}
			JPH.Assert(false, "Body pair not found");
		}
	}

	// Saving / restoring state for replay
	public override void SaveState(StateRecorder inStream)
	{
		inStream.Write(mTime);
		foreach (List<BodyAndCount> b in mBodiesInSensor)
			inStream.Write(b);
	}

	public override void RestoreState(StateRecorder inStream)
	{
		inStream.Read(ref mTime);
		foreach (List<BodyAndCount> b_ in mBodiesInSensor)
		{
			List<BodyAndCount> b = b_;
			inStream.Read(ref b);
		}
	}

	// Deviation: C# has one base class, so the ContactListener base of the source is a nested adapter that forwards to the members above
	private sealed class ContactListenerAdapter : ContactListener
	{
		private readonly SensorTest mOwner;

		public ContactListenerAdapter(SensorTest inOwner) { mOwner = inOwner; }

		public override void OnContactAdded(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
		{
			mOwner.OnContactAdded(inBody1, inBody2, inManifold, ref ioSettings);
		}

		public override void OnContactRemoved(in SubShapeIDPair inSubShapePair)
		{
			mOwner.OnContactRemoved(inSubShapePair);
		}
	}

	private ContactListenerAdapter? mContactListener;

	private float mTime = 0.0f;						// Total elapsed time

	public const int StaticAttractor = 0;		// A static sensor that attracts dynamic bodies that enter its area
	public const int StaticSensor = 1;			// A static sensor that only detects active bodies
	public const int KinematicSensor = 2;		// A kinematic sensor that also detects sleeping bodies
	public const int SensorDetectingStatic = 3;	// A kinematic sensor that detects static bodies
	public const int NumSensors = 4;

	private BodyID[] mSensorID = new BodyID[NumSensors];				// Body ID of the various sensors

	private Ragdoll mRagdoll;							// Ragdoll that is falling into the sensor

	private BodyID mKinematicBodyID = new BodyID();					// Body ID of a kinematic body that is animating in and out of the sensor

	private Lock mMutex = new Lock();								// Mutex that protects mBodiesInSensor and mKinematicBodyInSensor

	// Structure that keeps track of how many contact point each body has with the sensor
	private struct BodyAndCount
	{
		public BodyAndCount() { }

		public BodyID mBodyID = new BodyID();
		public int mCount;

		public static bool operator <(BodyAndCount inLHS, in BodyAndCount inRHS)
		{
			return inLHS.mBodyID < inRHS.mBodyID;
		}

		// Required by C#: not in the source
		public static bool operator >(BodyAndCount inLHS, in BodyAndCount inRHS)
		{
			return inRHS.mBodyID < inLHS.mBodyID;
		}
	}

	// using BodiesInSensor = Array<BodyAndCount>;
	private List<BodyAndCount>[] mBodiesInSensor = new List<BodyAndCount>[NumSensors];	// Dynamic bodies that are currently inside the sensor
}
