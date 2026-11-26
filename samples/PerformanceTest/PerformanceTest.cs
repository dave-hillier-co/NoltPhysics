// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Jolt includes

// STL includes

// Disable common warnings triggered by Jolt

// Local includes

public static class Program
{
	// Time step for physics
	private const float cDeltaTime = 1.0f / 60.0f;

	// C#: atoi has no counterpart in the port, so it is declared here with the C semantics (skip leading whitespace, optional sign, leading digits, 0 if none)
	private static int atoi(string inString)
	{
		int i = 0;
		while (i < inString.Length && char.IsWhiteSpace(inString[i]))
			++i;
		bool negative = false;
		if (i < inString.Length && (inString[i] == '-' || inString[i] == '+'))
		{
			negative = inString[i] == '-';
			++i;
		}
		int value = 0;
		while (i < inString.Length && inString[i] >= '0' && inString[i] <= '9')
		{
			value = unchecked(value * 10 + (inString[i] - '0'));
			++i;
		}
		return negative ? unchecked(-value) : value;
	}

	// C#: the port has no allocation hook (allocation is the CLR's), so the registration call is declared here as a no-op
	private static void RegisterDefaultAllocator()
	{
	}

	private static void TraceImpl(string inFMT, params object[] inArgs)
	{
		// Format the message
		string buffer = StringFormat(inFMT, inArgs);

		// Print to the TTY
		Console.WriteLine(buffer);
	}

	// Program entry point
	public static int Main(string[] args)
	{
		// Install callbacks
		Trace = TraceImpl;

		// Register allocation hook
		RegisterDefaultAllocator();

		// Helper function that creates the default scene
		Func<PerformanceTestScene> create_ragdoll_scene = () => new RagdollScene(4, 10, 0.6f);

		// Parse command line parameters
		int specified_quality = -1;
		int specified_threads = -1;
		uint max_iterations = 500;
		bool disable_sleep = false;
		bool enable_profiler = false;
#if JPH_DEBUG_RENDERER
		bool enable_debug_renderer = false;
#endif // JPH_DEBUG_RENDERER
		bool enable_per_frame_recording = false;
		bool record_state = false;
		bool validate_state = false;
		PerformanceTestScene? scene = null;
		string? validate_hash = null;
		int repeat = 1;
		int warmup = 0;
		int competing_work = 0;
		int idle_ms = 0;
		bool collect_after_run = false;
		string? json_path = null;
#if NOLT_MANAGED_JOBS
		string backend = "managed";
#else
		string backend = "ported";
#endif
		for (int argidx = 1; argidx < args.Length + 1; ++argidx)
		{
			string arg = args[argidx - 1];

			if (string.CompareOrdinal(arg, 0, "-s=", 0, 3) == 0)
			{
				// Parse scene
				if (string.CompareOrdinal(arg.Substring(3), "Ragdoll") == 0)
					scene = create_ragdoll_scene();
				else if (string.CompareOrdinal(arg.Substring(3), "RagdollSinglePile") == 0)
					scene = new RagdollScene(1, 160, 0.4f);
				else if (string.CompareOrdinal(arg.Substring(3), "ConvexVsMesh") == 0)
					scene = new ConvexVsMeshScene();
				else if (string.CompareOrdinal(arg.Substring(3), "ConvexHullPile") == 0)
					scene = new ConvexHullPileScene();
				else if (string.CompareOrdinal(arg.Substring(3), "Pyramid") == 0)
					scene = new PyramidScene();
				else if (string.CompareOrdinal(arg.Substring(3), "LargeMesh") == 0)
					scene = new LargeMeshScene();
				else if (string.CompareOrdinal(arg.Substring(3), "CharacterVirtual") == 0)
					scene = new CharacterVirtualScene();
				else if (string.CompareOrdinal(arg.Substring(3), "MaxBodies") == 0)
					scene = new MaxBodiesScene();
				else if (string.CompareOrdinal(arg.Substring(3), "HighSpeed") == 0)
					scene = new HighSpeedScene();
				else
				{
					Trace("Invalid scene");
					return 1;
				}
			}
			else if (string.CompareOrdinal(arg, 0, "-i=", 0, 3) == 0)
			{
				// Parse max iterations
				max_iterations = (uint)atoi(arg.Substring(3));
			}
			else if (string.CompareOrdinal(arg, 0, "-q=", 0, 3) == 0)
			{
				// Parse quality
				if (string.CompareOrdinal(arg.Substring(3), "Discrete") == 0)
					specified_quality = 0;
				else if (string.CompareOrdinal(arg.Substring(3), "LinearCast") == 0)
					specified_quality = 1;
				else
				{
					Trace("Invalid quality");
					return 1;
				}
			}
			else if (string.CompareOrdinal(arg, 0, "-t=max", 0, 6) == 0)
			{
				// Default to number of threads on the system
				specified_threads = (int)Environment.ProcessorCount;
			}
			else if (string.CompareOrdinal(arg, 0, "-t=", 0, 3) == 0)
			{
				// Parse threads
				specified_threads = atoi(arg.Substring(3));
			}
			else if (string.CompareOrdinal(arg, "-no_sleep") == 0)
			{
				disable_sleep = true;
			}
			else if (string.CompareOrdinal(arg, "-p") == 0)
			{
				enable_profiler = true;
			}
		#if JPH_DEBUG_RENDERER
			else if (string.CompareOrdinal(arg, "-r") == 0)
			{
				enable_debug_renderer = true;
			}
		#endif // JPH_DEBUG_RENDERER
			else if (string.CompareOrdinal(arg, "-f") == 0)
			{
				enable_per_frame_recording = true;
			}
			else if (string.CompareOrdinal(arg, "-rs") == 0)
			{
				record_state = true;
			}
			else if (string.CompareOrdinal(arg, "-vs") == 0)
			{
				validate_state = true;
			}
			else if (string.CompareOrdinal(arg, 0, "-validate_hash=", 0, 15) == 0)
			{
				validate_hash = arg.Substring(15);
			}
			else if (string.CompareOrdinal(arg, 0, "-repeat=", 0, 8) == 0)
			{
				// Parse repeat count
				repeat = atoi(arg.Substring(8));
			}
			else if (arg.StartsWith("-backend=", StringComparison.Ordinal))
				backend = arg.Substring(9).ToLowerInvariant();
			else if (arg.StartsWith("-warmup=", StringComparison.Ordinal))
				warmup = int.Parse(arg.AsSpan(8), System.Globalization.CultureInfo.InvariantCulture);
			else if (arg.StartsWith("-competing_work=", StringComparison.Ordinal))
				competing_work = int.Parse(arg.AsSpan(16), System.Globalization.CultureInfo.InvariantCulture);
			else if (arg.StartsWith("-idle_ms=", StringComparison.Ordinal))
				idle_ms = int.Parse(arg.AsSpan(9), System.Globalization.CultureInfo.InvariantCulture);
			else if (arg == "-collect_after_run")
				collect_after_run = true;
			else if (arg.StartsWith("-json=", StringComparison.Ordinal))
				json_path = arg.Substring(6);
			else if (string.CompareOrdinal(arg, "-h") == 0)
			{
				// Print usage
				Trace("Usage:\n" +
					  "-s=<scene>: Select scene (Ragdoll, RagdollSinglePile, ConvexVsMesh, Pyramid)\n" +
					  "-i=<num physics steps>: Number of physics steps to simulate (default 500)\n" +
					  "-q=<quality>: Test only with specified quality (Discrete, LinearCast)\n" +
					  "-t=<num threads>: Test only with N threads (default is to iterate over 1 .. num hardware threads)\n" +
					  "-t=max: Test with the number of threads available on the system\n" +
					  "-p: Write out profiles\n" +
					  "-r: Record debug renderer output for JoltViewer\n" +
					  "-f: Record per frame timings\n" +
					  "-no_sleep: Disable sleeping\n" +
					  "-rs: Record state\n" +
					  "-vs: Validate state\n" +
					  "-validate_hash=<hash>: Validate hash (return 0 if successful, 1 if failed)\n" +
					  "-repeat=<num>: Repeat all tests <num> times\n" +
					  "-backend=<ported|managed|dotnet>: Select scheduler available in this build profile\n" +
					  "-warmup=<steps>: Extra initial steps excluded from measurements (default 0)\n" +
					  "-competing_work=<count>: Competing CPU work on the shared .NET pool (default 0)\n" +
					  "-json=<path>: Write one JSON result per line, including runtime and GC information\n" +
					  "-idle_ms=<milliseconds>: Idle after each disposed world before sampling retained memory\n" +
					  "-collect_after_run: Collect after disposal, outside timing, to inspect retained memory");
				return 0;
			}
			else
			{
				Trace("Unknown argument: %s", arg);
				return 1;
			}
		}
		if (max_iterations == 0 || max_iterations > int.MaxValue || repeat < 1 || warmup < 0 ||
			competing_work < 0 || idle_ms < 0 || specified_threads == 0 || specified_threads < -1)
		{
			Trace("Iterations, repeats and thread count must be positive; warmup, competing work and idle time must be nonnegative.");
			return 1;
		}
		if (!BenchmarkMeasurements.SupportsBackend(backend))
		{
			Trace("Backend '%s' is unavailable in the %s build profile.", backend, BenchmarkMeasurements.BuildProfile);
			return 1;
		}
		using TextWriter? json_file = json_path == null ? null : new StreamWriter(json_path, false);

		// Create a factory
		Factory.sInstance = new Factory();

		// Register all Jolt physics types
		RegisterTypes();

		// Show used instruction sets
		Trace(GetConfigurationString());

		// If no scene was specified use the default scene
		if (scene == null)
			scene = create_ragdoll_scene();

		// Output scene we're running
		Trace("Running scene: %s", scene.GetName());
		Trace("Backend: %s; profile: %s; runtime: %s; processors: %d; warmup steps: %d", backend,
			BenchmarkMeasurements.BuildProfile, RuntimeInformation.FrameworkDescription, Environment.ProcessorCount, warmup);

		// Create temp allocator
		using var temp_allocator = new TempAllocatorImpl(scene.GetTempAllocatorSizeMB() * 1024 * 1024);

		// C#: not in the source: the environment variable JOLT_ASSETS, when set, names the Assets directory and replaces the search below,
		// because the Jolt assets need not be in a directory above the executable
		string? jolt_assets = Environment.GetEnvironmentVariable("JOLT_ASSETS");
		string asset_path;
		if (!string.IsNullOrEmpty(jolt_assets))
			asset_path = jolt_assets;
		else
		{
			// Find the asset path
			bool found = false;
			asset_path = Environment.ProcessPath;
			string root_path = Path.GetPathRoot(asset_path);
			while (asset_path != root_path)
			{
				asset_path = Path.GetDirectoryName(asset_path);
				if (Directory.Exists(Path.Combine(asset_path, "Assets")) || File.Exists(Path.Combine(asset_path, "Assets")))
				{
					found = true;
					break;
				}
			}
			if (!found) // Note that argv[0] can be a relative path like './PerformanceTest' so we also scan up using '..'
				for (int i = 0; i < 5; ++i)
				{
					asset_path = Path.Combine(asset_path, "..");
					if (Directory.Exists(Path.Combine(asset_path, "Assets")) || File.Exists(Path.Combine(asset_path, "Assets")))
					{
						found = true;
						break;
					}
				}
			if (!found)
				asset_path = "Assets";
			else
				asset_path = Path.Combine(asset_path, "Assets");
		}
		if (!Path.EndsInDirectorySeparator(asset_path))
			asset_path += Path.DirectorySeparatorChar;

		// Load the scene
		if (!scene.Load(asset_path))
			return 1;

		// Create mapping table from object layer to broadphase layer
		BPLayerInterfaceImpl broad_phase_layer_interface = new BPLayerInterfaceImpl();

		// Create class that filters object vs broadphase layers
		ObjectVsBroadPhaseLayerFilterImpl object_vs_broadphase_layer_filter = new ObjectVsBroadPhaseLayerFilterImpl();

		// Create class that filters object vs object layers
		ObjectLayerPairFilterImpl object_vs_object_layer_filter = new ObjectLayerPairFilterImpl();

		// Start profiling this program
#if JPH_PROFILE_ENABLED
		Profiler.sInstance = new Profiler();
		if (Profiler.sInstance != null) ProfileThread.sSetInstance(new ProfileThread("Main"));
#endif

		// Start the determinism log

		// Trace header
		Trace("Motion Quality, Thread Count, Steps / Second, Hash");

		// Repeat test
		for (int r = 0; r < repeat; ++r)
		{
			// Iterate motion qualities
			for (uint mq = 0; mq < 2; ++mq)
			{
				// Skip quality if another was specified
				if (specified_quality != -1 && mq != (uint)specified_quality)
					continue;

				// Determine motion quality
				EMotionQuality motion_quality = mq == 0 ? EMotionQuality.Discrete : EMotionQuality.LinearCast;
				string motion_quality_str = mq == 0 ? "Discrete" : "LinearCast";

				// Determine which thread counts to test
				List<uint> thread_permutations = new List<uint>();
				if (specified_threads > 0)
					thread_permutations.Add((uint)specified_threads - 1);
				else
					for (uint num_threads = 0; num_threads < (uint)Environment.ProcessorCount; ++num_threads)
						thread_permutations.Add(num_threads);

				// Test thread permutations
				foreach (uint num_threads in thread_permutations)
				{
					var measurements = new BenchmarkMeasurements((int)max_iterations);
					TimeSpan total_duration = TimeSpan.Zero;
					string hash_str;
					{
					// Create job system with desired number of threads
					using var job_system = BenchmarkMeasurements.CreateJobSystem(backend, (int)num_threads);

					// Create physics system
					using var physics_system = new PhysicsSystem();
					physics_system.Init(scene.GetMaxBodies(), 0, scene.GetMaxBodyPairs(), scene.GetMaxContactConstraints(), broad_phase_layer_interface, object_vs_broadphase_layer_filter, object_vs_object_layer_filter);

					// Start test scene
					scene.StartTest(physics_system, motion_quality);

					// Disable sleeping if requested
					if (disable_sleep)
					{
						BodyLockInterface bli = physics_system.GetBodyLockInterfaceNoLock();
						BodyIDVector body_ids = new BodyIDVector();
						physics_system.GetBodies(ref body_ids);
						foreach (BodyID id in body_ids)
						{
							using var @lock = new BodyLockWrite(bli, id);
							if (@lock.Succeeded())
							{
								Body body = @lock.GetBody();
								if (!body.IsStatic())
									body.SetAllowSleeping(false);
							}
						}
					}

					// Optimize the broadphase to prevent an expensive first frame
					physics_system.OptimizeBroadPhase();

					// A tag used to identify the test
					string tag = backend + "_" + ToLower(motion_quality_str) + "_th" + ConvertToString(num_threads + 1) + "_r" + ConvertToString(r + 1);

				#if JPH_DEBUG_RENDERER
					// Open renderer output
					using Stream? renderer_file = enable_debug_renderer ? File.Open("performance_test_" + tag + ".jor", FileMode.Create, FileAccess.Write) : null;
					StreamOutWrapper renderer_stream = new StreamOutWrapper(renderer_file);
					using DebugRendererRecorder renderer = new DebugRendererRecorder(renderer_stream);
				#endif // JPH_DEBUG_RENDERER

					// Open per frame timing output
					using TextWriter? per_frame_file = enable_per_frame_recording ? new StreamWriter("per_frame_" + tag + ".csv", false) : null;
					if (enable_per_frame_recording)
					{
						per_frame_file.WriteLine("Frame, Time (ms)");
					}

					using Stream? record_state_file = record_state ? File.Open("state_" + ToLower(motion_quality_str) + ".bin", FileMode.Create, FileAccess.Write) : null;
								using Stream? validate_state_file = !record_state && validate_state ? File.Open("state_" + ToLower(motion_quality_str) + ".bin", FileMode.Open, FileAccess.Read) : null;

					using var competition = new BenchmarkMeasurements.CompetingWork(competing_work);
					for (int warmup_step = 0; warmup_step < warmup; ++warmup_step)
					{
						scene.UpdateTest(physics_system, temp_allocator, cDeltaTime);
						physics_system.Update(cDeltaTime, 1, temp_allocator, job_system);
					}
					measurements.Start();

					// Step the world for a fixed amount of iterations
					for (uint iterations = 0; iterations < max_iterations; ++iterations)
					{
					#if JPH_PROFILE_ENABLED
						Profiler.sInstance.NextFrame();
					#endif

						// Start measuring
						long clock_start = System.Diagnostics.Stopwatch.GetTimestamp();

						// Update the test
						scene.UpdateTest(physics_system, temp_allocator, cDeltaTime);

						// Do a physics step
						physics_system.Update(cDeltaTime, 1, temp_allocator, job_system);

						// Stop measuring
						long clock_end = System.Diagnostics.Stopwatch.GetTimestamp();
						TimeSpan duration = System.Diagnostics.Stopwatch.GetElapsedTime(clock_start, clock_end);
						total_duration += duration;
						measurements.RecordFrame((int)iterations, duration.TotalMilliseconds);

					#if JPH_DEBUG_RENDERER
						if (enable_debug_renderer)
						{
							// Draw the state of the world
							BodyManager.DrawSettings settings = new BodyManager.DrawSettings();
							physics_system.DrawBodies(settings, renderer);

							// Mark end of frame
							renderer.EndFrame();
						}
					#endif // JPH_DEBUG_RENDERER

						// Record time taken this iteration
						if (enable_per_frame_recording)
							per_frame_file.WriteLine(iterations.ToString(System.Globalization.CultureInfo.InvariantCulture) + ", " + (1.0e-6 * (duration.Ticks * 100)).ToString(System.Globalization.CultureInfo.InvariantCulture));

						// Dump profile information every 100 iterations
						if (enable_profiler && iterations % 100 == 0)
						{
						#if JPH_PROFILE_ENABLED
							Profiler.sInstance.Dump(tag + "_it" + ConvertToString(iterations));
						#endif
						}

						if (record_state)
						{
							// Record state
							StateRecorderImpl recorder = new StateRecorderImpl();
							physics_system.SaveState(recorder);

							// Write to file
							string data = recorder.GetData();
							uint32 size = (uint32)data.Length;
							record_state_file.Write(MemoryMarshal.AsBytes(new Span<uint32>(ref size)));
							record_state_file.Write(System.Text.Encoding.Latin1.GetBytes(data));
						}
						else if (validate_state)
						{
							// Read state
							uint32 size = 0;
							validate_state_file.ReadExactly(MemoryMarshal.AsBytes(new Span<uint32>(ref size)));
							string data;
							// data.resize(size);
							byte[] data_bytes = new byte[size];
							validate_state_file.ReadExactly(data_bytes);
							data = System.Text.Encoding.Latin1.GetString(data_bytes);

							// Copy to validator
							StateRecorderImpl validator = new StateRecorderImpl();
							validator.WriteBytes(System.Text.Encoding.Latin1.GetBytes(data));

							// Validate state
							validator.SetValidating(true);
							physics_system.RestoreState(validator);
						}

					}

					measurements.Stop();
					competition.Dispose();

					// Calculate hash of all positions and rotations of the bodies
					uint64 hash = HashBytes(ReadOnlySpan<byte>.Empty); // Ensure we start with the proper seed
					BodyInterface bi = physics_system.GetBodyInterfaceNoLock();
					// C#: renamed, body_ids is already declared in a nested scope above
					BodyIDVector body_ids_2 = new BodyIDVector();
					physics_system.GetBodies(ref body_ids_2);
					foreach (BodyID id in body_ids_2)
					{
						RVec3 pos = bi.GetPosition(id);
						hash = HashBytes(MemoryMarshal.AsBytes(new Span<RVec3>(ref pos)).Slice(0, 3 * sizeof(Real)), hash);
						Quat rot = bi.GetRotation(id);
						hash = HashBytes(in rot, hash);
					}

					// Let the scene hash its own state
					scene.UpdateHash(ref hash);

					// Convert hash to string
					System.Text.StringBuilder hash_stream = new System.Text.StringBuilder();
					hash_stream.Append("0x").Append(hash.ToString("x", System.Globalization.CultureInfo.InvariantCulture));
					hash_str = hash_stream.ToString();

					// Stop test scene
					scene.StopTest(physics_system);

					// Trace stat line
					Trace("%s, %d, %f, %s", motion_quality_str, num_threads + 1, (double)max_iterations / (1.0e-9 * (total_duration.Ticks * 100)), hash_str);
					}
					if (idle_ms > 0)
						Thread.Sleep(idle_ms);
					measurements.SampleRetention(collect_after_run);
					measurements.Report(json_file, scene.GetName(), backend, motion_quality_str, (int)num_threads + 1,
						r + 1, warmup, competing_work, idle_ms, collect_after_run, disable_sleep, total_duration.TotalSeconds, hash_str);

					// Check hash code
					if (validate_hash != null && hash_str != validate_hash)
					{
						Trace("Fail hash validation. Was: %s, expected: %s", hash_str, validate_hash);
						return 1;
					}
				}
			}
		}


		// Unregisters all types with the factory and cleans up the default material
		UnregisterTypes();

		// Destroy the factory
		Factory.sInstance = null;

		// End the determinism log

		// End profiling this program
#if JPH_PROFILE_ENABLED
		ProfileThread.sSetInstance(null);
		Profiler.sInstance = null;
#endif

		return 0;
	}
}
