// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Diagnostics;

namespace Nolt;

// Stress test that adds / removes bodies and ragdolls and does collision queries from multiple threads while the simulation is running.
// This test is mainly useful when running under ThreadSanitizer as it checks for race conditions. It mimics the MultithreadedTest sample.
public class MultithreadedTests
{
	// Ragdoll consisting of a vertical chain of capsules connected by hinges
	public const int cNumRagdollParts = 5;
	public const float cCapsuleHalfHeight = 0.2f;
	public const float cCapsuleRadius = 0.1f;
	public const float cCapsuleSpacing = 2.0f * (cCapsuleHalfHeight + cCapsuleRadius) + 0.1f; // Leave a small gap so that the capsules don't collide in the rest pose

#if DEBUG
	public const uint cMaxBoxes = 50;
	public const uint cMaxRagdolls = 5;
#else
	public const uint cMaxBoxes = 500;
	public const uint cMaxRagdolls = 25;
#endif

	private static RagdollSettings sCreateCapsuleChain()
	{
		Skeleton skeleton = new Skeleton();
		skeleton.AddJoint("Part0");
		for (int p = 1; p < cNumRagdollParts; ++p)
			skeleton.AddJoint("Part" + ConvertToString(p), p - 1);

		RagdollSettings settings = new RagdollSettings();
		settings.mSkeleton = skeleton;
		settings.mParts.Resize(cNumRagdollParts);
		for (int p = 0; p < cNumRagdollParts; ++p)
		{
			RagdollSettings.Part part = settings.mParts[p];
			part.SetShape(new CapsuleShape(cCapsuleHalfHeight, cCapsuleRadius));
			part.mPosition = new RVec3(0, p * cCapsuleSpacing, 0);
			part.mMotionType = EMotionType.Dynamic;
			part.mObjectLayer = Layers.MOVING;

			if (p > 0)
			{
				// Connect to the previous capsule with a hinge
				HingeConstraintSettings hinge = new HingeConstraintSettings();
				hinge.mPoint1 = hinge.mPoint2 = new RVec3(0, (p - 0.5f) * cCapsuleSpacing, 0);
				hinge.mHingeAxis1 = hinge.mHingeAxis2 = Vec3.sAxisZ();
				hinge.mNormalAxis1 = hinge.mNormalAxis2 = Vec3.sAxisX();
				hinge.mLimitsMin = -0.5f * JPH_PI;
				hinge.mLimitsMax = 0.5f * JPH_PI;
				part.mToParent = hinge;
			}
		}

		settings.Stabilize();
		settings.CalculateBodyIndexToConstraintIndex();
		settings.CalculateConstraintIndexToBodyIdxPair();

		return settings;
	}

	// Execute inFunction either as a job on the job system or directly on the calling thread
	private static void sExecute(JobSystem inJobSystem, ref UnitTestRandom ioRandom, string inName, Action inFunction)
	{
		var chance = new UniformRealDistribution<float>(0, 1);
		if (chance.Invoke(ioRandom) < 0.5f)
		{
			// Execute as a job and wait for it
			JobHandle handle = inJobSystem.CreateJob(inName, Color.sGreen, inFunction);
			while (!handle.IsDone())
				Thread.Sleep(TimeSpan.FromMilliseconds(1));
		}
		else
		{
			// Execute on this thread (not part of the job system)
			inFunction();
		}
	}

	private static void sBoxSpawner(ref PhysicsTestContext ioContext, ref bool inIsQuitting)
	{
		BodyInterface bi = ioContext.GetBodyInterface();
		JobSystem job_system = ioContext.GetJobSystem();
		var random = new UnitTestRandom(1);
		var from_y = new UniformRealDistribution<float>(0, 10);
		var from_xz = new UniformRealDistribution<float>(-5, 5);
		var chance = new UniformRealDistribution<float>(0, 1);

		List<BodyID> bodies = new List<BodyID>();

		while (!Volatile.Read(ref inIsQuitting))
		{
			// Ensure there are enough objects at all times
			if (bodies.Count < cMaxBoxes)
			{
				BodyID body_id = new BodyID();
				sExecute(job_system, ref random, "AddBody", () =>
				{
					RVec3 position = new RVec3(from_xz.Invoke(random), 1.0f + from_y.Invoke(random), from_xz.Invoke(random));
					Quat orientation = Quat.sRandom(random);
					Vec3 velocity = Vec3.sRandom(random);
					Body body = bi.CreateBody(new BodyCreationSettings(new BoxShape(new Vec3(0.5f, 0.2f, 0.3f)), position, orientation, EMotionType.Dynamic, Layers.MOVING));
					if (body != null)
					{
						body.SetLinearVelocity(velocity);
						body_id = body.GetID();
						bi.AddBody(body_id, EActivation.Activate);
					}
				});
				if (body_id.IsInvalid())
					break; // Out of bodies

				sExecute(job_system, ref random, "Remove/AddBody", () =>
				{
					// Undo/redo add to trigger more race conditions
					bi.RemoveBody(body_id);
					bi.AddBody(body_id, EActivation.Activate);
				});

				bodies.Add(body_id);
			}

			if (bodies.Count != 0 && chance.Invoke(random) < 0.5f)
			{
				// Pick random body
				var element = new UniformIntDistribution<size_t>(0, (size_t)(bodies.Count - 1));
				size_t index = element.Invoke(random);
				BodyID body_id = bodies[(int)index];
				bodies.RemoveAt((int)index);

				sExecute(job_system, ref random, "Remove/DestroyBody", () =>
				{
					bi.RemoveBody(body_id);
					bi.DestroyBody(body_id);
				});
			}

			Thread.Sleep(TimeSpan.FromMilliseconds(1));
		}

		// Clean up
		foreach (BodyID body_id in bodies)
		{
			bi.RemoveBody(body_id);
			bi.DestroyBody(body_id);
		}
	}

	private static void sRagdollSpawner(ref PhysicsTestContext ioContext, ref bool inIsQuitting)
	{
		PhysicsSystem system = ioContext.GetSystem();
		JobSystem job_system = ioContext.GetJobSystem();
		var random = new UnitTestRandom(2);
		var from_y = new UniformRealDistribution<float>(0, 10);
		var from_xz = new UniformRealDistribution<float>(-5, 5);
		var chance = new UniformRealDistribution<float>(0, 1);

		RagdollSettings ragdoll_settings = sCreateCapsuleChain();

		// Get the rest pose of the ragdoll
		SkeletonPose ragdoll_pose = new SkeletonPose();
		ragdoll_pose.SetSkeleton(ragdoll_settings.GetSkeleton());
		{
			Ragdoll temp_ragdoll = ragdoll_settings.CreateRagdoll(0, 0, system);
			temp_ragdoll.GetPose(ragdoll_pose);
			ragdoll_pose.CalculateJointStates();
		}

		uint32 group_id = 1;

		List<Ragdoll> ragdolls = new List<Ragdoll>();

		while (!Volatile.Read(ref inIsQuitting))
		{
			// Ensure there are enough ragdolls at all times
			if (ragdolls.Count < cMaxRagdolls)
			{
				Ragdoll ragdoll = ragdoll_settings.CreateRagdoll(group_id++, 0, system);
				if (ragdoll == null)
					break; // Out of bodies

				// Randomize root
				ref SkeletalAnimation.JointState root = ref ragdoll_pose.GetJoint(0);
				root.mRotation = Quat.sRandom(random);
				ragdoll_pose.SetRootOffset(new RVec3(from_xz.Invoke(random), 1.0f + from_y.Invoke(random), from_xz.Invoke(random)));
				ragdoll_pose.CalculateJointMatrices();

				// Drive to pose
				ragdoll.SetPose(ragdoll_pose);
				ragdoll.DriveToPoseUsingMotors(ragdoll_pose);

				sExecute(job_system, ref random, "Activate", () =>
				{
					ragdoll.AddToPhysicsSystem(EActivation.Activate);
				});

				sExecute(job_system, ref random, "Deactivate/Activate", () =>
				{
					// Undo/redo add to trigger more race conditions
					ragdoll.RemoveFromPhysicsSystem();
					ragdoll.AddToPhysicsSystem(EActivation.Activate);
				});

				ragdolls.Add(ragdoll);
			}

			if (ragdolls.Count != 0 && chance.Invoke(random) < 0.1f)
			{
				// Pick random ragdoll
				var element = new UniformIntDistribution<size_t>(0, (size_t)(ragdolls.Count - 1));
				size_t index = element.Invoke(random);
				Ragdoll ragdoll = ragdolls[(int)index];
				ragdolls.RemoveAt((int)index);

				sExecute(job_system, ref random, "Deactivate", () =>
				{
					ragdoll.RemoveFromPhysicsSystem();
				});
			}

			Thread.Sleep(TimeSpan.FromMilliseconds(1));
		}

		// Clean up
		foreach (Ragdoll r in ragdolls)
			r.RemoveFromPhysicsSystem();
	}

	private static void sCaster(ref PhysicsTestContext ioContext, ref bool inIsQuitting)
	{
		PhysicsSystem system = ioContext.GetSystem();
		JobSystem job_system = ioContext.GetJobSystem();
		var random = new UnitTestRandom(3);
		var from_y = new UniformRealDistribution<float>(0, 10);
		var from_xz = new UniformRealDistribution<float>(-5, 5);

		while (!Volatile.Read(ref inIsQuitting))
		{
			sExecute(job_system, ref random, "CastRay", () =>
			{
				// Cast a random ray
				RVec3 from = new RVec3(from_xz.Invoke(random), from_y.Invoke(random), from_xz.Invoke(random));
				RVec3 to = new RVec3(from_xz.Invoke(random), from_y.Invoke(random), from_xz.Invoke(random));
				RRayCast ray = new RRayCast(from, new Vec3(to - from));
				RayCastResult hit = new RayCastResult();
				if (system.GetNarrowPhaseQuery().CastRay(ray, hit, new SpecifiedBroadPhaseLayerFilter(BroadPhaseLayers.MOVING), new SpecifiedObjectLayerFilter(Layers.MOVING)))
				{
					// Get the surface normal at the hit
					RVec3 hit_position_world = ray.GetPointOnRay(hit.mFraction);
					using var @lock = new BodyLockRead(system.GetBodyLockInterface(), hit.mBodyID);
					if (@lock.SucceededAndIsInBroadPhase())
					{
						Body hit_body = @lock.GetBody();
						RMat44 inv_com = hit_body.GetInverseCenterOfMassTransform();
						Vec3 normal = inv_com.Multiply3x3Transposed(hit_body.GetShape().GetSurfaceNormal(hit.mSubShapeID2, new Vec3(inv_com * hit_position_world)));
						CHECK(normal.IsNormalized(1.0e-3f));
					}
				}
			});
		}
	}

	[Fact]
	public void TestMultithreadedAddRemoveAndQuery()
	{
		PhysicsTestContext c = new PhysicsTestContext(1.0f / 60.0f, 1, 4, 2048, 4096, 4096); // Note that we may run out of contact constraints, this is not a problem for this test
		c.CreateFloor();

		// Start threads that add / remove bodies and do queries
		bool is_quitting = false;
		// PORT-TODO(other): std::thread starts on construction; the C# Thread is started explicitly below
		Thread box_spawner = new Thread(() => { sBoxSpawner(ref c, ref is_quitting); });
		box_spawner.Start();
		Thread ragdoll_spawner = new Thread(() => { sRagdollSpawner(ref c, ref is_quitting); });
		ragdoll_spawner.Start();
		Thread caster = new Thread(() => { sCaster(ref c, ref is_quitting); });
		caster.Start();

		// Simulate for 2 seconds while the threads are running.
		// We step in real time (like the sample does), otherwise the simulation runs much faster than the threads can add objects.
		int cNumSteps = 120;
		// PORT-TODO(other): std::chrono time points and sleep_until have no direct C# form; the wait is the time remaining until each step's target
		var start = Stopwatch.StartNew();
		TimeSpan delta_time = TimeSpan.FromSeconds(c.GetDeltaTime());
		for (int step = 1; step <= cNumSteps; ++step)
		{
			c.SimulateSingleStep();
			TimeSpan remaining = delta_time * step - start.Elapsed;
			if (remaining > TimeSpan.Zero)
				Thread.Sleep(remaining);
		}

		// Stop the threads
		Volatile.Write(ref is_quitting, true);
		box_spawner.Join();
		ragdoll_spawner.Join();
		caster.Join();

		// Everything should have been cleaned up, only the floor should remain
		CHECK(c.GetSystem().GetNumBodies() == 1);
		CHECK(c.GetSystem().GetConstraints().Count == 0);
	}
}
