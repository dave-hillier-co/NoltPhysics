using System.Diagnostics;
using System.Globalization;
using System.Runtime.InteropServices;

namespace Nolt.WrapperBench;

// Benchmark of the port against the JoltPhysicsSharp wrapper, port side. The scenes, the listener work and the ray set match
// JoltSharp.WrapperBench/Program.cs line for line where the two APIs allow; keep the two in step.
public static class Program
{
	private const float cDeltaTime = 1.0f / 60.0f;

	public static int Main(string[] args)
	{
		string scene = "pyramid";
		int steps = 500;
		int rays = 1000;
		string jobs = "single";
		foreach (string arg in args)
		{
			if (arg.StartsWith("--scene=")) scene = arg.Substring(8);
			else if (arg.StartsWith("--steps=")) steps = int.Parse(arg.Substring(8), CultureInfo.InvariantCulture);
			else if (arg.StartsWith("--rays=")) rays = int.Parse(arg.Substring(7), CultureInfo.InvariantCulture);
			else if (arg.StartsWith("--jobs=")) jobs = arg.Substring(7);
			else
			{
				Console.Error.WriteLine("Usage: [--scene=pyramid|pyramid-listener|raycasts] [--steps=500] [--rays=1000] [--jobs=single|pool0]");
				return 1;
			}
		}
		if (scene != "pyramid" && scene != "pyramid-listener" && scene != "raycasts")
		{
			Console.Error.WriteLine("Unknown scene " + scene);
			return 1;
		}

		Factory.sInstance = new Factory();
		RegisterTypes();

		PerformanceTestScene test_scene = new PyramidScene();
		using var temp_allocator = new TempAllocatorImpl(test_scene.GetTempAllocatorSizeMB() * 1024 * 1024);

		// One thread of work: JobSystemSingleThreaded runs every job inline in the calling thread; pool0 is JobSystemThreadPool with no workers
		JobSystem job_system = jobs == "pool0"
			? new JobSystemThreadPool(cMaxPhysicsJobs, cMaxPhysicsBarriers, 0)
			: new JobSystemSingleThreaded(cMaxPhysicsJobs);

		BPLayerInterfaceImpl broad_phase_layer_interface = new BPLayerInterfaceImpl();
		ObjectVsBroadPhaseLayerFilterImpl object_vs_broadphase_layer_filter = new ObjectVsBroadPhaseLayerFilterImpl();
		ObjectLayerPairFilterImpl object_vs_object_layer_filter = new ObjectLayerPairFilterImpl();

		using var physics_system = new PhysicsSystem();
		physics_system.Init(test_scene.GetMaxBodies(), 0, test_scene.GetMaxBodyPairs(), test_scene.GetMaxContactConstraints(), broad_phase_layer_interface, object_vs_broadphase_layer_filter, object_vs_object_layer_filter);

		BenchListener listener = new BenchListener();
		if (scene == "pyramid-listener")
			physics_system.SetContactListener(listener);

		test_scene.StartTest(physics_system, EMotionQuality.Discrete);
		physics_system.OptimizeBroadPhase();

		RayHits ray_hits = new RayHits();
		NarrowPhaseQuery query = physics_system.GetNarrowPhaseQuery();
		RRayCast[] ray_set = scene == "raycasts" ? MakeRays(rays) : null;
		RayCastSettings ray_settings = new RayCastSettings();
		ray_settings.mBackFaceModeTriangles = EBackFaceMode.IgnoreBackFaces;
		ray_settings.mBackFaceModeConvex = EBackFaceMode.IgnoreBackFaces;
		ray_settings.mTreatConvexAsSolid = true;

		long start = Stopwatch.GetTimestamp();
		for (int step = 0; step < steps; ++step)
		{
			physics_system.Update(cDeltaTime, 1, temp_allocator, job_system);
			if (ray_set != null)
				for (int i = 0; i < ray_set.Length; ++i)
				{
					ray_hits.Reset();
					query.CastRay(ray_set[i], ray_settings, ray_hits);
				}
		}
		double seconds = Stopwatch.GetElapsedTime(start).TotalSeconds;

		Console.WriteLine("side=nolt scene=" + scene + " steps=" + steps + " seconds=" + F(seconds, "F6") + " steps_per_s=" + F(steps / seconds, "F2"));
		Console.WriteLine("hash=" + PerformanceTestHash(physics_system));
		Console.WriteLine("bodies=" + physics_system.GetNumBodies() + " active=" + physics_system.GetNumActiveBodies(EBodyType.RigidBody));
		if (scene == "pyramid-listener")
			Console.WriteLine("validate=" + listener.mValidate + " added=" + listener.mAdded + " persisted=" + listener.mPersisted + " removed=" + listener.mRemoved
				+ " depth_sum=" + F(listener.mDepthSum, "F4") + " point_sum=" + F(listener.mPointSum, "F2") + " checksum=" + listener.mChecksum);
		if (scene == "raycasts")
			Console.WriteLine("rays=" + (long)steps * rays + " hits=" + ray_hits.mTotalHits + " fraction_sum=" + F(ray_hits.mFractionSum, "F4") + " checksum=" + ray_hits.mChecksum);

		Factory.sInstance = null;
		return 0;
	}

	// The hash PerformanceTest prints (PerformanceTest.cpp): FNV-1a over the position (3 floats) then the rotation (x, y, z, w) of every
	// body in GetBodies order, seeded with the empty hash. The scene's own UpdateHash adds nothing for the pyramid.
	private static string PerformanceTestHash(PhysicsSystem inPhysicsSystem)
	{
		uint64 hash = HashBytes(ReadOnlySpan<byte>.Empty);
		BodyInterface bi = inPhysicsSystem.GetBodyInterfaceNoLock();
		BodyIDVector body_ids = new BodyIDVector();
		inPhysicsSystem.GetBodies(ref body_ids);
		foreach (BodyID id in body_ids)
		{
			RVec3 pos = bi.GetPosition(id);
			hash = HashBytes(MemoryMarshal.AsBytes(new Span<RVec3>(ref pos)).Slice(0, 3 * sizeof(Real)), hash);
			Quat rot = bi.GetRotation(id);
			hash = HashBytes(in rot, hash);
		}
		return "0x" + hash.ToString("x", CultureInfo.InvariantCulture);
	}

	private static string F(double value, string format) => value.ToString(format, CultureInfo.InvariantCulture);

	// Deterministic rays through the pyramid: a 40 x 25 grid on the plane z = -40, travelling along +z (80 long), a slight tilt per column
	private static RRayCast[] MakeRays(int count)
	{
		RRayCast[] result = new RRayCast[count];
		for (int n = 0; n < count; ++n)
		{
			int i = n % 40;
			int j = (n / 40) % 25;
			float x = -14.13f + 0.671f * i;
			float y = 0.37f + 1.463f * j;
			float tilt = 0.02f * ((i % 5) - 2);
			result[n] = new RRayCast(new RVec3(x, y, -40.0f), new Vec3(tilt, 0.0f, 80.0f));
		}
		return result;
	}

	// Contact listener doing a little real work per callback: counts, penetration depth, one contact point, a checksum
	private sealed class BenchListener : ContactListener
	{
		public long mValidate, mAdded, mPersisted, mRemoved;
		public double mDepthSum, mPointSum;
		public ulong mChecksum;

		public override ValidateResult OnContactValidate(Body inBody1, Body inBody2, RVec3Arg inBaseOffset, in CollideShapeResult inCollisionResult)
		{
			++mValidate;
			mDepthSum += inCollisionResult.mPenetrationDepth;
			mChecksum += (ulong)(uint)(inCollisionResult.mPenetrationDepth * 1000.0f) * 3;
			return ValidateResult.AcceptAllContactsForThisBodyPair;
		}

		public override void OnContactAdded(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
		{
			++mAdded;
			Work(inManifold, 5);
		}

		public override void OnContactPersisted(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
		{
			++mPersisted;
			Work(inManifold, 7);
		}

		public override void OnContactRemoved(in SubShapeIDPair inSubShapePair)
		{
			++mRemoved;
			mChecksum += (ulong)(inSubShapePair.GetBody1ID().GetIndex() + inSubShapePair.GetBody2ID().GetIndex()) * 11;
		}

		private void Work(in ContactManifold inManifold, ulong inSalt)
		{
			float depth = inManifold.mPenetrationDepth;
			RVec3 point = inManifold.GetWorldSpaceContactPointOn1(0);
			mDepthSum += depth;
			mPointSum += point.GetX() + point.GetY() + point.GetZ();
			mChecksum += (ulong)(uint)(depth * 1000.0f) * inSalt;
		}
	}

	// All-hits collector: AddHit is the managed callback for every hit of every ray
	private sealed class RayHits : CastRayCollector
	{
		public long mTotalHits;
		public double mFractionSum;
		public ulong mChecksum;

		public override void AddHit(in RayCastResult inResult)
		{
			++mTotalHits;
			mFractionSum += inResult.mFraction;
			mChecksum += (ulong)(uint)(inResult.mFraction * 1.0e6f);
		}
	}
}
