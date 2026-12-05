// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// PORT-TODO(type): SensorTest derives from Test and ContactListener, and neither is an interface; C# has one base class
public class SensorTest : Test, ContactListener, IDisposable
{
	public SensorTest()
	{
		for (int i = 0; i < NumSensors; ++i)
		{
			mSensorID[i] = new BodyID();
			mBodiesInSensor[i] = new List<BodyAndCount>();
		}
	}

	// PORT-TODO(destructor): the destructor releases the ragdoll; Dispose must be called by the owner of the test
	public void Dispose()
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
			BodyCreationSettings sensor_settings = new BodyCreationSettings(new SphereShape(10.0f), new RVec3(0, 10, 0), Quat.sIdentity(), EMotionType.Static, Layers.SENSOR);
			sensor_settings.mIsSensor = true;
			mSensorID[StaticAttractor] = mBodyInterface.CreateAndAddBody(sensor_settings, EActivation.DontActivate);
			SetBodyLabel(mSensorID[StaticAttractor], "Static sensor that attracts dynamic bodies");
		}

		{
			// A static sensor that only detects active bodies
			BodyCreationSettings sensor_settings = new BodyCreationSettings(new BoxShape(Vec3.sReplicate(5.0f)), new RVec3(-10, 5.1f, 0), Quat.sIdentity(), EMotionType.Static, Layers.SENSOR);
			sensor_settings.mIsSensor = true;
			mSensorID[StaticSensor] = mBodyInterface.CreateAndAddBody(sensor_settings, EActivation.DontActivate);
			SetBodyLabel(mSensorID[StaticSensor], "Static sensor that detects active dynamic bodies");
		}

		{
			// A kinematic sensor that also detects sleeping bodies
			BodyCreationSettings sensor_settings = new BodyCreationSettings(new BoxShape(Vec3.sReplicate(5.0f)), new RVec3(10, 5.1f, 0), Quat.sIdentity(), EMotionType.Kinematic, Layers.SENSOR);
			sensor_settings.mIsSensor = true;
			mSensorID[KinematicSensor] = mBodyInterface.CreateAndAddBody(sensor_settings, EActivation.Activate);
			SetBodyLabel(mSensorID[KinematicSensor], "Kinematic sensor that also detects sleeping bodies");
		}

		{
			// A kinematic sensor that also detects static bodies
			BodyCreationSettings sensor_settings = new BodyCreationSettings(new BoxShape(Vec3.sReplicate(5.0f)), new RVec3(25, 5.1f, 0), Quat.sIdentity(), EMotionType.Kinematic, Layers.MOVING); // Put in a layer that collides with static
			sensor_settings.mIsSensor = true;
			sensor_settings.mCollideKinematicVsNonDynamic = true;
			mSensorID[SensorDetectingStatic] = mBodyInterface.CreateAndAddBody(sensor_settings, EActivation.Activate);
			SetBodyLabel(mSensorID[SensorDetectingStatic], "Kinematic sensor that also detects sleeping and static bodies");
		}

		// Dynamic bodies
		for (int i = 0; i < 15; ++i)
			mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(0.1f, 0.5f, 0.2f)), new RVec3(-15.0f + i * 3.0f, 25, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

		// Static bodies
		Span<RVec3> static_positions = [new RVec3(-14, 1, 4), new RVec3(6, 1, 4), new RVec3(21, 1, 4)];
		foreach (RVec3 p in static_positions)
			mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(Vec3.sReplicate(0.5f)), p, Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.Activate);

		// Load ragdoll
		RagdollSettings ragdoll_settings = RagdollLoader.sLoad("Human.tof", EMotionType.Dynamic);
		if (ragdoll_settings == null)
			FatalError("Could not load ragdoll");

		// Create pose
		SkeletonPose ragdoll_pose = new SkeletonPose();
		ragdoll_pose.SetSkeleton(ragdoll_settings.GetSkeleton());
		{
			SkeletalAnimation animation = default;
			using var stream = new AssetStream("Human/dead_pose1.tof");
			if (!ObjectStreamIn.sReadObject(stream.Get(), animation))
				FatalError("Could not open animation");
			animation.Sample(0.0f, ragdoll_pose);
		}
		ragdoll_pose.SetRootOffset(new RVec3(0, 30, 0));
		ragdoll_pose.CalculateJointMatrices();

		// Create ragdoll
		mRagdoll = ragdoll_settings.CreateRagdoll(1, 0, mPhysicsSystem);
		mRagdoll.SetPose(ragdoll_pose);
		mRagdoll.AddToPhysicsSystem(EActivation.Activate);

		// Create kinematic body
		BodyCreationSettings kinematic_settings = new BodyCreationSettings(new BoxShape(new Vec3(0.25f, 0.5f, 1.0f)), new RVec3(-20, 10, 0), Quat.sIdentity(), EMotionType.Kinematic, Layers.MOVING);
		Body kinematic = mBodyInterface.CreateBody(kinematic_settings);
		mKinematicBodyID = kinematic.GetID();
		mBodyInterface.AddBody(kinematic.GetID(), EActivation.Activate);
	}

	// See: Test
	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		// Update time
		mTime += inParams.mDeltaTime;

		// Move kinematic body
		RVec3 kinematic_pos = new RVec3(-20.0f * Cos(mTime), 10, 0);
		mBodyInterface.MoveKinematic(mKinematicBodyID, kinematic_pos, Quat.sIdentity(), inParams.mDeltaTime);

		// Draw if body is in sensor
		Span<Color> sensor_color = [Color.sRed, Color.sGreen, Color.sBlue, Color.sPurple];
		for (int sensor = 0; sensor < NumSensors; ++sensor)
			foreach (BodyAndCount body_and_count in mBodiesInSensor[sensor])
			{
				AABox bounds = mBodyInterface.GetTransformedShape(body_and_count.mBodyID).GetWorldSpaceBounds();
				bounds.ExpandBy(Vec3.sReplicate(0.01f * sensor));
				mDebugRenderer.DrawWireBox(bounds, sensor_color[sensor]);
			}

		// Apply forces to dynamic bodies in sensor
		using var @lock = mMutex.EnterScope();

		RVec3 center = new RVec3(0, 10, 0);
		float centrifugal_force = 10.0f;
		Vec3 gravity = mPhysicsSystem.GetGravity();

		foreach (BodyAndCount body_and_count in mBodiesInSensor[StaticAttractor])
		{
			using var body_lock = new BodyLockWrite(mPhysicsSystem.GetBodyLockInterface(), body_and_count.mBodyID);
			if (body_lock.Succeeded())
			{
				Body body = body_lock.GetBody();
				if (body.IsKinematic())
					continue;

				// Calculate centrifugal acceleration
				Vec3 acceleration = new Vec3(center - body.GetPosition());
				float length = acceleration.Length();
				if (length > 0.0f)
					acceleration *= centrifugal_force / length;
				else
					acceleration = Vec3.sZero();

				// Draw acceleration
				mDebugRenderer.DrawArrow(body.GetPosition(), body.GetPosition() + acceleration, Color.sGreen, 0.1f);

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
		return this;
	}

	// See: ContactListener
	public override void OnContactAdded(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
	{
		for (int sensor = 0; sensor < NumSensors; ++sensor)
		{
			BodyID sensor_id = mSensorID[sensor];

			// Check which body is the sensor
			BodyID body_id;
			if (inBody1.GetID() == sensor_id)
				body_id = inBody2.GetID();
			else if (inBody2.GetID() == sensor_id)
				body_id = inBody1.GetID();
			else
				continue;

			using var @lock = mMutex.EnterScope();

			// Add to list and make sure that the list remains sorted for determinism (contacts can be added from multiple threads)
			BodyAndCount body_and_count = new BodyAndCount { mBodyID = body_id, mCount = 1 };
			List<BodyAndCount> bodies_in_sensor = mBodiesInSensor[sensor];
			// PORT-TODO(other): lower_bound over an Array<T> has no rule in the brief; the iterator becomes an index
			int b = lower_bound(bodies_in_sensor, body_and_count);
			if (b != bodies_in_sensor.Count && bodies_in_sensor[b].mBodyID == body_id)
			{
				// This is the right body, increment reference
				CollectionsMarshal.AsSpan(bodies_in_sensor)[b].mCount++;
				return;
			}
			bodies_in_sensor.Insert(b, body_and_count);
		}
	}

	public override void OnContactRemoved(in SubShapeIDPair inSubShapePair)
	{
		for (int sensor = 0; sensor < NumSensors; ++sensor)
		{
			BodyID sensor_id = mSensorID[sensor];

			// Check which body is the sensor
			BodyID body_id;
			if (inSubShapePair.GetBody1ID() == sensor_id)
				body_id = inSubShapePair.GetBody2ID();
			else if (inSubShapePair.GetBody2ID() == sensor_id)
				body_id = inSubShapePair.GetBody1ID();
			else
				continue;

			using var @lock = mMutex.EnterScope();

			// Remove from list
			BodyAndCount body_and_count = new BodyAndCount { mBodyID = body_id, mCount = 1 };
			List<BodyAndCount> bodies_in_sensor = mBodiesInSensor[sensor];
			// PORT-TODO(other): lower_bound over an Array<T> has no rule in the brief; the iterator becomes an index
			int b = lower_bound(bodies_in_sensor, body_and_count);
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
		inStream.Read(mTime);
		foreach (List<BodyAndCount> b in mBodiesInSensor)
			inStream.Read(b);
	}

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
