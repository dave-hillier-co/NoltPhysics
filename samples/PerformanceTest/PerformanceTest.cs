// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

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

	private static void TraceImpl(string message) =>
		// Print to the TTY
		Console.WriteLine(message);

	// Program entry point
	public static int Main(string[] args)
	{
		// Install callbacks
		Trace = TraceImpl;

		// Register allocation hook
		RegisterDefaultAllocator();

		// Helper function that creates the default scene
		Func<PerformanceTestScene> createRagdollScene = () => new RagdollScene(4, 10, 0.6f);

		// Parse command line parameters
		int specifiedQuality = -1;
		int specifiedThreads = -1;
		uint maxIterations = 500;
		bool disableSleep = false;
#if JPH_DEBUG_RENDERER
		bool enableDebugRenderer = false;
#endif // JPH_DEBUG_RENDERER
		bool enablePerFrameRecording = false;
		bool recordState = false;
		bool validateState = false;
		PerformanceTestScene? scene = null;
		string? validateHash = null;
		int repeat = 1;
		for (int argidx = 1; argidx < args.Length + 1; ++argidx)
		{
			string arg = args[argidx - 1];

			if (string.CompareOrdinal(arg, 0, "-s=", 0, 3) == 0)
			{
				// Parse scene
				if (string.CompareOrdinal(arg.Substring(3), "Ragdoll") == 0)
					scene = createRagdollScene();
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
				maxIterations = (uint)atoi(arg.Substring(3));
			}
			else if (string.CompareOrdinal(arg, 0, "-q=", 0, 3) == 0)
			{
				// Parse quality
				if (string.CompareOrdinal(arg.Substring(3), "Discrete") == 0)
					specifiedQuality = 0;
				else if (string.CompareOrdinal(arg.Substring(3), "LinearCast") == 0)
					specifiedQuality = 1;
				else
				{
					Trace("Invalid quality");
					return 1;
				}
			}
			else if (string.CompareOrdinal(arg, 0, "-t=max", 0, 6) == 0)
			{
				// Default to number of threads on the system
				specifiedThreads = (int)Environment.ProcessorCount;
			}
			else if (string.CompareOrdinal(arg, 0, "-t=", 0, 3) == 0)
			{
				// Parse threads
				specifiedThreads = atoi(arg.Substring(3));
			}
			else if (string.CompareOrdinal(arg, "-no_sleep") == 0)
			{
				disableSleep = true;
			}
		#if JPH_DEBUG_RENDERER
			else if (string.CompareOrdinal(arg, "-r") == 0)
			{
				enableDebugRenderer = true;
			}
		#endif // JPH_DEBUG_RENDERER
			else if (string.CompareOrdinal(arg, "-f") == 0)
			{
				enablePerFrameRecording = true;
			}
			else if (string.CompareOrdinal(arg, "-rs") == 0)
			{
				recordState = true;
			}
			else if (string.CompareOrdinal(arg, "-vs") == 0)
			{
				validateState = true;
			}
			else if (string.CompareOrdinal(arg, 0, "-validate_hash=", 0, 15) == 0)
			{
				validateHash = arg.Substring(15);
			}
			else if (string.CompareOrdinal(arg, 0, "-repeat=", 0, 8) == 0)
			{
				// Parse repeat count
				repeat = atoi(arg.Substring(8));
			}
			else if (string.CompareOrdinal(arg, "-h") == 0)
			{
				// Print usage
				Trace("Usage:\n" +
					  "-s=<scene>: Select scene (Ragdoll, RagdollSinglePile, ConvexVsMesh, Pyramid)\n" +
					  "-i=<num physics steps>: Number of physics steps to simulate (default 500)\n" +
					  "-q=<quality>: Test only with specified quality (Discrete, LinearCast)\n" +
					  "-t=<num threads>: Test only with N threads (default is to iterate over 1 .. num hardware threads)\n" +
					  "-t=max: Test with the number of threads available on the system\n" +
					  "-r: Record debug renderer output for JoltViewer\n" +
					  "-f: Record per frame timings\n" +
					  "-no_sleep: Disable sleeping\n" +
					  "-rs: Record state\n" +
					  "-vs: Validate state\n" +
					  "-validate_hash=<hash>: Validate hash (return 0 if successful, 1 if failed)\n" +
					  "-repeat=<num>: Repeat all tests <num> times");
				return 0;
			}
		}

		// Create a factory
		Factory.sInstance = new Factory();

		// Register all Jolt physics types
		RegisterTypes();

		// Show used instruction sets
		Trace(GetConfigurationString());

		// If no scene was specified use the default scene
		scene ??= createRagdollScene();

		// Output scene we're running
		Trace($"Running scene: {scene.GetName()}");

		// Create temp allocator
		using var tempAllocator = new TempAllocatorImpl(scene.GetTempAllocatorSizeMB() * 1024 * 1024);

		// C#: not in the source: the environment variable JOLT_ASSETS, when set, names the Assets directory and replaces the search below,
		// because the Jolt assets need not be in a directory above the executable
		string? joltAssets = Environment.GetEnvironmentVariable("JOLT_ASSETS");
		string assetPath;
		if (!string.IsNullOrEmpty(joltAssets))
			assetPath = joltAssets;
		else
		{
			// Find the asset path
			bool found = false;
			assetPath = Environment.ProcessPath;
			string rootPath = Path.GetPathRoot(assetPath);
			while (assetPath != rootPath)
			{
				assetPath = Path.GetDirectoryName(assetPath);
				if (Directory.Exists(Path.Combine(assetPath, "Assets")) || File.Exists(Path.Combine(assetPath, "Assets")))
				{
					found = true;
					break;
				}
			}
			if (!found) // Note that argv[0] can be a relative path like './PerformanceTest' so we also scan up using '..'
				for (int i = 0; i < 5; ++i)
				{
					assetPath = Path.Combine(assetPath, "..");
					if (Directory.Exists(Path.Combine(assetPath, "Assets")) || File.Exists(Path.Combine(assetPath, "Assets")))
					{
						found = true;
						break;
					}
				}
			if (!found)
				assetPath = "Assets";
			else
				assetPath = Path.Combine(assetPath, "Assets");
		}
		if (!Path.EndsInDirectorySeparator(assetPath))
			assetPath += Path.DirectorySeparatorChar;

		// Load the scene
		if (!scene.Load(assetPath))
			return 1;

		// Create mapping table from object layer to broadphase layer
		BPLayerInterfaceImpl broadPhaseLayerInterface = new();

		// Create class that filters object vs broadphase layers
		ObjectVsBroadPhaseLayerFilterImpl objectVsBroadphaseLayerFilter = new();

		// Create class that filters object vs object layers
		ObjectLayerPairFilterImpl objectVsObjectLayerFilter = new();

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
				if (specifiedQuality != -1 && mq != (uint)specifiedQuality)
					continue;

				// Determine motion quality
				EMotionQuality motionQuality = mq == 0 ? EMotionQuality.Discrete : EMotionQuality.LinearCast;
				string motionQualityStr = mq == 0 ? "Discrete" : "LinearCast";

				// Determine which thread counts to test
				List<uint> threadPermutations = new();
				if (specifiedThreads > 0)
					threadPermutations.Add((uint)specifiedThreads - 1);
				else
					for (uint numThreads = 0; numThreads < (uint)Environment.ProcessorCount; ++numThreads)
						threadPermutations.Add(numThreads);

				// Test thread permutations
				foreach (uint numThreads in threadPermutations)
				{
					// Create job system with desired number of threads
					using var jobSystem = new JobSystemThreadPool(cMaxPhysicsJobs, cMaxPhysicsBarriers, (int)numThreads);

					// Create physics system
					using var physicsSystem = new PhysicsSystem();
					physicsSystem.Init(scene.GetMaxBodies(), 0, scene.GetMaxBodyPairs(), scene.GetMaxContactConstraints(), broadPhaseLayerInterface, objectVsBroadphaseLayerFilter, objectVsObjectLayerFilter);

					// Start test scene
					scene.StartTest(physicsSystem, motionQuality);

					// Disable sleeping if requested
					if (disableSleep)
					{
						BodyLockInterface bli = physicsSystem.GetBodyLockInterfaceNoLock();
						BodyIDVector bodyIds = new();
						physicsSystem.GetBodies(ref bodyIds);
						foreach (BodyID id in bodyIds)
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
					physicsSystem.OptimizeBroadPhase();

					// A tag used to identify the test
					string tag = ToLower(motionQualityStr) + "_th" + ConvertToString(numThreads + 1);

				#if JPH_DEBUG_RENDERER
					// Open renderer output
					using Stream? rendererFile = enableDebugRenderer ? File.Open("performance_test_" + tag + ".jor", FileMode.Create, FileAccess.Write) : null;
					StreamOutWrapper rendererStream = new StreamOutWrapper(rendererFile);
					using DebugRendererRecorder renderer = new DebugRendererRecorder(rendererStream);
				#endif // JPH_DEBUG_RENDERER

					// Open per frame timing output
					using TextWriter? perFrameFile = enablePerFrameRecording ? new StreamWriter("per_frame_" + tag + ".csv", false) : null;
					if (enablePerFrameRecording)
					{
						perFrameFile.WriteLine("Frame, Time (ms)");
					}

					using Stream? recordStateFile = recordState ? File.Open("state_" + ToLower(motionQualityStr) + ".bin", FileMode.Create, FileAccess.Write) : null;
								using Stream? validateStateFile = !recordState && validateState ? File.Open("state_" + ToLower(motionQualityStr) + ".bin", FileMode.Open, FileAccess.Read) : null;

					TimeSpan totalDuration = TimeSpan.Zero;

					// Step the world for a fixed amount of iterations
					for (uint iterations = 0; iterations < maxIterations; ++iterations)
					{
						// Start measuring
						long clockStart = System.Diagnostics.Stopwatch.GetTimestamp();

						// Update the test
						scene.UpdateTest(physicsSystem, tempAllocator, cDeltaTime);

						// Do a physics step
						physicsSystem.Update(cDeltaTime, 1, tempAllocator, jobSystem);

						// Stop measuring
						long clockEnd = System.Diagnostics.Stopwatch.GetTimestamp();
						TimeSpan duration = System.Diagnostics.Stopwatch.GetElapsedTime(clockStart, clockEnd);
						totalDuration += duration;

					#if JPH_DEBUG_RENDERER
						if (enableDebugRenderer)
						{
							// Draw the state of the world
							BodyManager.DrawSettings settings = new BodyManager.DrawSettings();
							physicsSystem.DrawBodies(settings, renderer);

							// Mark end of frame
							renderer.EndFrame();
						}
					#endif // JPH_DEBUG_RENDERER

						// Record time taken this iteration
						if (enablePerFrameRecording)
							perFrameFile.WriteLine(iterations.ToString(System.Globalization.CultureInfo.InvariantCulture) + ", " + (1.0e-6 * (duration.Ticks * 100)).ToString(System.Globalization.CultureInfo.InvariantCulture));

						if (recordState)
						{
							// Record state
							StateRecorderImpl recorder = new();
							physicsSystem.SaveState(recorder);

							// Write to file
							string data = recorder.GetData();
							uint32 size = (uint32)data.Length;
							recordStateFile.Write(MemoryMarshal.AsBytes(new Span<uint32>(ref size)));
							recordStateFile.Write(System.Text.Encoding.Latin1.GetBytes(data));
						}
						else if (validateState)
						{
							// Read state
							uint32 size = 0;
							validateStateFile.ReadExactly(MemoryMarshal.AsBytes(new Span<uint32>(ref size)));
							string data;
							// data.resize(size);
							byte[] dataBytes = new byte[size];
							validateStateFile.ReadExactly(dataBytes);
							data = System.Text.Encoding.Latin1.GetString(dataBytes);

							// Copy to validator
							StateRecorderImpl validator = new();
							validator.WriteBytes(System.Text.Encoding.Latin1.GetBytes(data));

							// Validate state
							validator.SetValidating(true);
							physicsSystem.RestoreState(validator);
						}

					}

					// Calculate hash of all positions and rotations of the bodies
					uint64 hash = HashBytes(ReadOnlySpan<byte>.Empty); // Ensure we start with the proper seed
					BodyInterface bi = physicsSystem.GetBodyInterfaceNoLock();
					// C#: renamed, body_ids is already declared in a nested scope above
					BodyIDVector bodyIds2 = new();
					physicsSystem.GetBodies(ref bodyIds2);
					foreach (BodyID id in bodyIds2)
					{
						RVec3 pos = bi.GetPosition(id);
						hash = HashBytes(MemoryMarshal.AsBytes(new Span<RVec3>(ref pos)).Slice(0, 3 * sizeof(Real)), hash);
						Quat rot = bi.GetRotation(id);
						hash = HashBytes(in rot, hash);
					}

					// Let the scene hash its own state
					scene.UpdateHash(ref hash);

					// Convert hash to string
					System.Text.StringBuilder hashStream = new();
					hashStream.Append("0x").Append(hash.ToString("x", System.Globalization.CultureInfo.InvariantCulture));
					string hashStr = hashStream.ToString();

					// Stop test scene
					scene.StopTest(physicsSystem);

					// Trace stat line
					Trace(string.Create(CultureInfo.InvariantCulture, $"{motionQualityStr}, {numThreads + 1}, {(double)maxIterations / (1.0e-9 * (totalDuration.Ticks * 100)):F6}, {hashStr}"));

					// Check hash code
					if (validateHash != null && hashStr != validateHash)
					{
						Trace($"Fail hash validation. Was: {hashStr}, expected: {validateHash}");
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

		return 0;
	}
}
