// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class MultithreadedTest : Test, IDisposable
{
	// Description of the test
	public override string GetDescription()
	{
		return "This test spawns boxes and ragdolls and performs ray cast tests from threads / jobs to see if the simulation is thread safe.";
	}

	// Destructor
	// PORT-TODO(destructor): the C++ destructor joins the threads; it is now Dispose and the owner must call it
	public void Dispose()
	{
		// Quit the threads
		Volatile.Write(ref mIsQuitting, true);
		mBoxSpawnerThread.Join();
		mRagdollSpawnerThread.Join();
		mCasterThread.Join();
	}

	// Number used to scale the terrain and camera movement to the scene
	public override float GetWorldScale()
	{
		return 0.2f;
	}

	// Initialization
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// Start threads
		// PORT-TODO(other): std::thread starts on construction; the port must start the thread explicitly
		mBoxSpawnerThread = new Thread(() => BoxSpawner());
		mBoxSpawnerThread.Start();
		// PORT-TODO(other): std::thread starts on construction; the port must start the thread explicitly
		mRagdollSpawnerThread = new Thread(() => RagdollSpawner());
		mRagdollSpawnerThread.Start();
		// PORT-TODO(other): std::thread starts on construction; the port must start the thread explicitly
		mCasterThread = new Thread(() => CasterMain());
		mCasterThread.Start();
	}

	// Test will never be deterministic since various threads are trying to concurrently add / remove bodies
	public override bool IsDeterministic()
	{
		return false;
	}

	// Execute a lambda either on this thread or in a separate job
	private void Execute(Mt19937 ioRandom, string inName, Action inFunction)
	{
		var chance = new UniformRealDistribution<float>(0, 1);
		if (chance.Invoke(ioRandom) < 0.5f)
		{
			// Execute as a job and wait for it
			JobHandle handle = mJobSystem.CreateJob(inName, Color.sGreen, inFunction);
			while (!handle.IsDone())
				Thread.Sleep(1);
		}
		else
		{
			// Execute in this separate thread (not part of the job system)
			inFunction();
		}
	}

	// Thread main function that spawns boxes
	private void BoxSpawner()
	{
#if DEBUG
		const int cMaxObjects = 100;
#else
		const int cMaxObjects = 1000;
#endif

		var random = new Mt19937();

		List<BodyID> bodies = new List<BodyID>();

		while (!Volatile.Read(ref mIsQuitting))
		{
			// Ensure there are enough objects at all times
			if (bodies.Count < cMaxObjects)
			{
				BodyID body_id = new BodyID();
				Execute(random, "AddBody", () => {
					var from_y = new UniformRealDistribution<float>(0, 10);
					var from_xz = new UniformRealDistribution<float>(-5, 5);
					RVec3 position = new RVec3(from_xz.Invoke(random), 1.0f + from_y.Invoke(random), from_xz.Invoke(random));
					Quat orientation = Quat.sRandom(random);
					Vec3 velocity = Vec3.sRandom(random);
					Body body = mBodyInterface.CreateBody(new BodyCreationSettings(new BoxShape(new Vec3(0.5f, 0.2f, 0.3f)), position, orientation, EMotionType.Dynamic, Layers.MOVING));
					body.SetLinearVelocity(velocity);
					body_id = body.GetID();
					mBodyInterface.AddBody(body_id, EActivation.Activate);
				});

				Execute(random, "Remove/AddBody", () => {
					// Undo/redo add to trigger more race conditions
					mBodyInterface.RemoveBody(body_id);
					mBodyInterface.AddBody(body_id, EActivation.Activate);
				});

				bodies.Add(body_id);
			}

			var chance = new UniformRealDistribution<float>(0, 1);
			if (bodies.Count > 0 && chance.Invoke(random) < 0.5f)
			{
				// Pick random body
				var element = new UniformIntDistribution<size_t>(0, (size_t)bodies.Count - 1);
				size_t index = element.Invoke(random);
				BodyID body_id = bodies[(int)index];
				bodies.RemoveAt((int)index);

				Execute(random, "Remove/DestroyBody", () => {
					// Remove it
					mBodyInterface.RemoveBody(body_id);
					mBodyInterface.DestroyBody(body_id);
				});
			}

			Thread.Sleep(1);
		}
	}

	// Thread main function that spawns ragdolls
	private void RagdollSpawner()
	{
#if DEBUG
		const int cMaxRagdolls = 10;
#else
		const int cMaxRagdolls = 50;
#endif

		// Load ragdoll
		RagdollSettings ragdoll_settings = RagdollLoader.sLoad("Human.tof", EMotionType.Dynamic);
		if (ragdoll_settings == null)
			FatalError("Could not load ragdoll");

		// Create pose
		SkeletonPose ragdoll_pose = new SkeletonPose();
		ragdoll_pose.SetSkeleton(ragdoll_settings.GetSkeleton());
		{
			SkeletalAnimation animation = null;
			using var stream = new AssetStream("Human/dead_pose1.tof");
			if (!ObjectStreamIn.sReadObject(stream.Get(), animation))
				FatalError("Could not open animation");
			animation.Sample(0.0f, ragdoll_pose);
		}

		var random = new Mt19937();
		var from_y = new UniformRealDistribution<float>(0, 10);
		var from_xz = new UniformRealDistribution<float>(-5, 5);

		uint32 group_id = 1;

		List<Ragdoll> ragdolls = new List<Ragdoll>();

		while (!Volatile.Read(ref mIsQuitting))
		{
			// Ensure there are enough objects at all times
			if (ragdolls.Count < cMaxRagdolls)
			{
				// Create ragdoll
				Ragdoll ragdoll = ragdoll_settings.CreateRagdoll(group_id++, 0, mPhysicsSystem);

				// Override root
				ref SkeletalAnimation.JointState root = ref ragdoll_pose.GetJoint(0);
				root.mRotation = Quat.sRandom(random);
				ragdoll_pose.SetRootOffset(new RVec3(from_xz.Invoke(random), 1.0f + from_y.Invoke(random), from_xz.Invoke(random)));
				ragdoll_pose.CalculateJointMatrices();

				// Drive to pose
				ragdoll.SetPose(ragdoll_pose);
				ragdoll.DriveToPoseUsingMotors(ragdoll_pose);

				Execute(random, "Activate", () => {
					// Activate the ragdoll
					ragdoll.AddToPhysicsSystem(EActivation.Activate);
				});

				Execute(random, "Deactivate/Activate", () => {
					// Undo/redo add to trigger more race conditions
					ragdoll.RemoveFromPhysicsSystem();
					ragdoll.AddToPhysicsSystem(EActivation.Activate);
				});

				ragdolls.Add(ragdoll);
			}

			var chance = new UniformRealDistribution<float>(0, 1);
			if (ragdolls.Count > 0 && chance.Invoke(random) < 0.1f)
			{
				// Pick random body
				var element = new UniformIntDistribution<size_t>(0, (size_t)ragdolls.Count - 1);
				size_t index = element.Invoke(random);
				Ragdoll ragdoll = ragdolls[(int)index];
				ragdolls.RemoveAt((int)index);

				Execute(random, "Deactivate", () => {
					// Deactivate it
					ragdoll.RemoveFromPhysicsSystem();
				});
			}

			Thread.Sleep(1);
		}

		foreach (Ragdoll r in ragdolls)
			r.RemoveFromPhysicsSystem();
	}

	// Thread main function that casts rays
	private void CasterMain()
	{
		var random = new Mt19937();

		List<BodyID> bodies = new List<BodyID>();

		while (!Volatile.Read(ref mIsQuitting))
		{
			Execute(random, "CastRay", () => {
				// Cast a random ray
				var from_y = new UniformRealDistribution<float>(0, 10);
				var from_xz = new UniformRealDistribution<float>(-5, 5);
				RVec3 from = new RVec3(from_xz.Invoke(random), from_y.Invoke(random), from_xz.Invoke(random));
				RVec3 to = new RVec3(from_xz.Invoke(random), from_y.Invoke(random), from_xz.Invoke(random));
				// PORT-TODO(other): braced initialiser of RRayCast; its member names are not in the brief, so this calls the (origin, direction) constructor
				RRayCast ray = new RRayCast(from, new Vec3(to - from));
				RayCastResult hit = new RayCastResult();
				if (mPhysicsSystem.GetNarrowPhaseQuery().CastRay(ray, hit, new SpecifiedBroadPhaseLayerFilter(BroadPhaseLayers.MOVING), new SpecifiedObjectLayerFilter(Layers.MOVING)))
				{
					// Draw hit position
					RVec3 hit_position_world = ray.GetPointOnRay(hit.mFraction);
					mDebugRenderer.DrawMarker(hit_position_world, Color.sYellow, 0.2f);

					using var @lock = new BodyLockRead(mPhysicsSystem.GetBodyLockInterface(), hit.mBodyID);
					if (@lock.SucceededAndIsInBroadPhase())
					{
						// Draw normal
						Body hit_body = @lock.GetBody();
						RMat44 inv_com = hit_body.GetInverseCenterOfMassTransform();
						Vec3 normal = inv_com.Multiply3x3Transposed(hit_body.GetShape().GetSurfaceNormal(hit.mSubShapeID2, new Vec3(inv_com * hit_position_world))).Normalized();
						mDebugRenderer.DrawArrow(hit_position_world, hit_position_world + normal, Color.sGreen, 0.1f);
					}
				}
			});
		}
	}

	private Thread mBoxSpawnerThread;
	private Thread mRagdollSpawnerThread;
	private Thread mCasterThread;
	private bool mIsQuitting = false;
}
