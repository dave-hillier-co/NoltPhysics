using System;
using System.Diagnostics;
using System.IO;
using System.Globalization;
using System.Numerics;
using System.Runtime.InteropServices;
using JoltPhysicsSharp;

namespace JoltSharp.WrapperBench;

// Benchmark of the JoltPhysicsSharp wrapper against the port, wrapper side. The scenes, the listener work and the ray set match
// Nolt.WrapperBench/Program.cs line for line where the two APIs allow; keep the two in step.
public static unsafe class Program
{
	private const float cDeltaTime = 1.0f / 60.0f;

	// Object layers, as samples/PerformanceTest/Layers.cs
	private const uint cNonMoving = 0;
	private const uint cMoving = 1;
	private const uint cNumLayers = 2;

	// Listener and collector state, read after the run
	private static long s_validate, s_added, s_persisted, s_removed;
	private static double s_depthSum, s_pointSum;
	private static ulong s_checksum;
	private static long s_totalHits;
	private static double s_fractionSum;
	private static ulong s_rayChecksum;

	public static int Main(string[] args)
	{
		string scene = "pyramid";
		int steps = 500;
		int rays = 1000;
		string jobs = "inline";
		foreach (string arg in args)
		{
			if (arg.StartsWith("--scene=")) scene = arg.Substring(8);
			else if (arg.StartsWith("--steps=")) steps = int.Parse(arg.Substring(8), CultureInfo.InvariantCulture);
			else if (arg.StartsWith("--rays=")) rays = int.Parse(arg.Substring(7), CultureInfo.InvariantCulture);
			else if (arg.StartsWith("--jobs=")) jobs = arg.Substring(7);
			else
			{
				Console.Error.WriteLine("Usage: [--scene=pyramid|pyramid-listener|raycasts] [--steps=500] [--rays=1000] [--jobs=inline|pool1]");
				return 1;
			}
		}
		if (scene != "pyramid" && scene != "pyramid-listener" && scene != "raycasts")
		{
			Console.Error.WriteLine("Unknown scene " + scene);
			return 1;
		}

		if (!Foundation.Init())
		{
			Console.Error.WriteLine("Foundation.Init failed");
			return 1;
		}

		// Layers: the same table as the port's Layers.cs (non moving collides with moving only, moving with everything), held natively by joltc
		ObjectLayerPairFilterTable object_vs_object_layer_filter = new ObjectLayerPairFilterTable(cNumLayers);
		object_vs_object_layer_filter.EnableCollision(cNonMoving, cMoving);
		object_vs_object_layer_filter.EnableCollision(cMoving, cMoving);
		BroadPhaseLayerInterfaceTable broad_phase_layer_interface = new BroadPhaseLayerInterfaceTable(cNumLayers, 2);
		broad_phase_layer_interface.MapObjectToBroadPhaseLayer(cNonMoving, 0);
		broad_phase_layer_interface.MapObjectToBroadPhaseLayer(cMoving, 1);
		ObjectVsBroadPhaseLayerFilterTable object_vs_broadphase_layer_filter = new ObjectVsBroadPhaseLayerFilterTable(broad_phase_layer_interface, 2, object_vs_object_layer_filter, cNumLayers);

		using TempAllocator temp_allocator = TempAllocator.CreateImpl(32 * 1024 * 1024);

		JobSystem job_system;
		if (jobs == "pool1")
			job_system = new JobSystemThreadPool(new JobSystemThreadPoolConfig { maxJobs = (uint)Foundation.MaxPhysicsJobs, maxBarriers = (uint)Foundation.MaxPhysicsBarriers, numThreads = 1 });
		else
			job_system = new InlineJobSystem(FindNativeLibrary());

		PhysicsSystemSettings settings = new PhysicsSystemSettings
		{
			MaxBodies = 10240,
			MaxBodyPairs = 65536,
			MaxContactConstraints = 20480,
			ObjectLayerPairFilter = object_vs_object_layer_filter,
			BroadPhaseLayerInterface = broad_phase_layer_interface,
			ObjectVsBroadPhaseLayerFilter = object_vs_broadphase_layer_filter,
		};
		using PhysicsSystem physics_system = new PhysicsSystem(settings);

		if (scene == "pyramid-listener")
		{
			physics_system.OnContactValidate += OnContactValidate;
			physics_system.OnContactAdded += OnContactAdded;
			physics_system.OnContactPersisted += OnContactPersisted;
			physics_system.OnContactRemoved += OnContactRemoved;
		}

		StartPyramid(physics_system);
		physics_system.OptimizeBroadPhase();

		NarrowPhaseQuery query = physics_system.NarrowPhaseQuery;
		Ray[] ray_set = scene == "raycasts" ? MakeRays(rays) : null;
		RayCastSettings ray_settings = new RayCastSettings
		{
			BackFaceModeTriangles = BackFaceMode.IgnoreBackFaces,
			BackFaceModeConvex = BackFaceMode.IgnoreBackFaces,
			TreatConvexAsSolid = true,
		};

		long start = Stopwatch.GetTimestamp();
		for (int step = 0; step < steps; ++step)
		{
			physics_system.Update(cDeltaTime, 1, temp_allocator, job_system);
			if (ray_set != null)
				for (int i = 0; i < ray_set.Length; ++i)
					query.CastRay(in ray_set[i], ray_settings, &OnRayHit);
		}
		double seconds = Stopwatch.GetElapsedTime(start).TotalSeconds;

		Console.WriteLine("side=joltsharp scene=" + scene + " steps=" + steps + " seconds=" + F(seconds, "F6") + " steps_per_s=" + F(steps / seconds, "F2"));
		Console.WriteLine("hash=" + PerformanceTestHash(physics_system));
		Console.WriteLine("bodies=" + physics_system.BodiesCount + " active=" + physics_system.GetNumActiveBodies(BodyType.Rigid) + " jobs_queued=" + InlineJobSystem.JobsQueued);
		if (scene == "pyramid-listener")
			Console.WriteLine("validate=" + s_validate + " added=" + s_added + " persisted=" + s_persisted + " removed=" + s_removed
				+ " depth_sum=" + F(s_depthSum, "F4") + " point_sum=" + F(s_pointSum, "F2") + " checksum=" + s_checksum);
		if (scene == "raycasts")
			Console.WriteLine("rays=" + (long)steps * rays + " hits=" + s_totalHits + " fraction_sum=" + F(s_fractionSum, "F4") + " checksum=" + s_rayChecksum);

		return 0;
	}

	// The hash PerformanceTest prints (PerformanceTest.cpp): FNV-1a (64 bit) over the position (3 floats) then the rotation (x, y, z, w)
	// of every body in GetBodies order, seeded with the empty hash. Reimplemented here, no reference to the port.
	private static string PerformanceTestHash(PhysicsSystem physics_system)
	{
		ulong hash = 0xcbf29ce484222325UL;
		BodyInterface bi = physics_system.BodyInterfaceNoLock;
		BodyID[] body_ids = new BodyID[physics_system.BodiesCount];
		fixed (BodyID* ids = body_ids)
			physics_system.GetBodies(ids, (uint)body_ids.Length);
		foreach (BodyID id in body_ids)
		{
			Vector3 pos = bi.GetPosition(id);
			hash = HashFloats(hash, pos.X, pos.Y, pos.Z);
			Quaternion rot = bi.GetRotation(id);
			hash = HashFloats(hash, rot.X, rot.Y, rot.Z, rot.W);
		}
		return "0x" + hash.ToString("x", CultureInfo.InvariantCulture);
	}

	private static ulong HashFloats(ulong hash, params float[] values)
	{
		foreach (float value in values)
		{
			uint bits = BitConverter.SingleToUInt32Bits(value);
			for (int i = 0; i < 4; ++i)
			{
				hash ^= (byte)(bits >> (8 * i)); // Little endian byte order, as the C++ reads the float's memory
				hash *= 0x100000001b3UL;
			}
		}
		return hash;
	}

	private static string F(double value, string format) => value.ToString(format, CultureInfo.InvariantCulture);

	// libjoltc sits next to the executable (published), or under runtimes/osx/native (build output)
	private static string FindNativeLibrary()
	{
		string name = OperatingSystem.IsWindows() ? "joltc.dll" : OperatingSystem.IsMacOS() ? "libjoltc.dylib" : "libjoltc.so";
		string rid = OperatingSystem.IsWindows() ? "win" : OperatingSystem.IsMacOS() ? "osx" : "linux";
		foreach (string candidate in new[] { Path.Combine(AppContext.BaseDirectory, name), Path.Combine(AppContext.BaseDirectory, "runtimes", rid, "native", name) })
			if (File.Exists(candidate))
				return candidate;
		throw new FileNotFoundException(name);
	}

	// The scene of samples/PerformanceTest/PyramidScene.cs
	private static void StartPyramid(PhysicsSystem physics_system)
	{
		BodyInterface bi = physics_system.BodyInterface;

		// Floor
		using BoxShape floor_shape = new BoxShape(new Vector3(50.0f, 1.0f, 50.0f), 0.0f);
		using (BodyCreationSettings floor = new BodyCreationSettings(floor_shape, new Vector3(0.0f, -1.0f, 0.0f), Quaternion.Identity, MotionType.Static, cNonMoving))
			bi.CreateAndAddBody(floor, Activation.DontActivate);

		const float cBoxSize = 2.0f;
		const float cBoxSeparation = 0.5f;
		const float cHalfBoxSize = 0.5f * cBoxSize;
		const int cPyramidHeight = 15;

		using BoxShape box_shape = new BoxShape(new Vector3(cHalfBoxSize), 0.0f); // No convex radius to force more collisions

		// Pyramid
		for (int i = 0; i < cPyramidHeight; ++i)
			for (int j = i / 2; j < cPyramidHeight - (i + 1) / 2; ++j)
				for (int k = i / 2; k < cPyramidHeight - (i + 1) / 2; ++k)
				{
					Vector3 position = new Vector3((float)(-cPyramidHeight + cBoxSize * j + ((i & 1) != 0 ? cHalfBoxSize : 0.0f)), (float)(1.0f + (cBoxSize + cBoxSeparation) * i), (float)(-cPyramidHeight + cBoxSize * k + ((i & 1) != 0 ? cHalfBoxSize : 0.0f)));
					using BodyCreationSettings body = new BodyCreationSettings(box_shape, position, Quaternion.Identity, MotionType.Dynamic, cMoving);
					body.AllowSleeping = false; // No sleeping to force the large island to stay awake
					bi.CreateAndAddBody(body, Activation.Activate);
				}
	}

	// Deterministic rays through the pyramid: a 40 x 25 grid on the plane z = -40, travelling along +z (80 long), a slight tilt per column
	private static Ray[] MakeRays(int count)
	{
		Ray[] result = new Ray[count];
		for (int n = 0; n < count; ++n)
		{
			int i = n % 40;
			int j = (n / 40) % 25;
			float x = -14.13f + 0.671f * i;
			float y = 0.37f + 1.463f * j;
			float tilt = 0.02f * ((i % 5) - 2);
			result[n] = new Ray(new Vector3(x, y, -40.0f), new Vector3(tilt, 0.0f, 80.0f));
		}
		return result;
	}

	// Contact listener doing a little real work per callback: counts, penetration depth, one contact point, a checksum
	private static ValidateResult OnContactValidate(PhysicsSystem system, in Body body1, in Body body2, RVector3 baseOffset, in CollideShapeResult collisionResult)
	{
		++s_validate;
		s_depthSum += collisionResult.PenetrationDepth;
		s_checksum += (ulong)(uint)(collisionResult.PenetrationDepth * 1000.0f) * 3;
		return ValidateResult.AcceptAllContactsForThisBodyPair;
	}

	private static void OnContactAdded(PhysicsSystem system, in Body body1, in Body body2, in ContactManifold manifold, ref ContactSettings settings)
	{
		++s_added;
		Work(manifold, 5);
	}

	private static void OnContactPersisted(PhysicsSystem system, in Body body1, in Body body2, in ContactManifold manifold, ref ContactSettings settings)
	{
		++s_persisted;
		Work(manifold, 7);
	}

	private static void OnContactRemoved(PhysicsSystem system, ref SubShapeIDPair subShapePair)
	{
		++s_removed;
		s_checksum += (ulong)(subShapePair.Body1ID.Index + subShapePair.Body2ID.Index) * 11;
	}

	private static void Work(in ContactManifold manifold, ulong salt)
	{
		float depth = manifold.PenetrationDepth;
		Vector3 point = manifold.GetWorldSpaceContactPointOn1(0);
		s_depthSum += depth;
		s_pointSum += point.X + point.Y + point.Z;
		s_checksum += (ulong)(uint)(depth * 1000.0f) * salt;
	}

	// All-hits collector: joltc calls this for every hit of every ray (one reverse P/Invoke each). The returned value becomes the
	// collector's early out fraction, so returning the initial fraction (1 + epsilon) keeps collecting all hits.
	[UnmanagedCallersOnly]
	private static float OnRayHit(nint userData, RayCastResult* result)
	{
		++s_totalHits;
		s_fractionSum += result->Fraction;
		s_rayChecksum += (ulong)(uint)(result->Fraction * 1.0e6f);
		return 1.0f + 1.192092896e-07f;
	}
}
