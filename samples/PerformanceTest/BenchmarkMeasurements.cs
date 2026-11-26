// SPDX-License-Identifier: MIT
// Handwritten .NET benchmark instrumentation; deliberately separate from the translated scene code.

using System.Diagnostics;
using System.Globalization;
using System.Runtime;
using System.Text;
using System.Text.Json;

namespace Nolt;

internal sealed class BenchmarkMeasurements
{
#if NOLT_MANAGED_JOBS
	public const string BuildProfile = "Managed";
#else
	public const string BuildProfile = "Ported";
#endif

	public static bool SupportsBackend(string backend) =>
		backend == "managed" || backend == "dotnet" || (backend == "ported" && BuildProfile == "Ported");

	public static JobSystemWithBarrier CreateJobSystem(string backend, int workers) => backend switch
	{
		"managed" => new JobSystemManagedThreadPool(cMaxPhysicsJobs, cMaxPhysicsBarriers, workers),
		"dotnet" => new JobSystemDotNetThreadPool(cMaxPhysicsJobs, cMaxPhysicsBarriers, workers),
		"ported" when BuildProfile == "Ported" => new JobSystemThreadPool(cMaxPhysicsJobs, cMaxPhysicsBarriers, workers),
		_ => throw new ArgumentException("Backend is not available in this build profile.", nameof(backend))
	};

	private readonly double[] mFrames;
	private readonly int[] mCollections = new int[3];
	private long mAllocated;
	private long mHeapBefore;
	private long mHeapAfter;
	private long mRetainedHeap;
	private long mWorkingSet;
	private long mPrivateMemory;
	private TimeSpan mPause;
	private TimeSpan mCpu;
	private long mStart;
	private double mWallSeconds;
	private int mPoolThreads;
	private int mProcessThreads;
	private int mScratchThreadsBefore;
	private int mScratchThreadsAfter;

	public BenchmarkMeasurements(int frames) => mFrames = new double[frames];

	public void Start()
	{
		mScratchThreadsBefore = ScratchPoolDiagnostics.ObservedThreadCount;
		mHeapBefore = GC.GetTotalMemory(false);
		mPause = GC.GetTotalPauseDuration();
		using (Process process = Process.GetCurrentProcess())
			mCpu = process.TotalProcessorTime;
		for (int generation = 0; generation < mCollections.Length; ++generation)
			mCollections[generation] = GC.CollectionCount(generation);
		mAllocated = GC.GetTotalAllocatedBytes(true);
		mStart = Stopwatch.GetTimestamp();
	}

	public void RecordFrame(int frame, double milliseconds) => mFrames[frame] = milliseconds;

	public void Stop()
	{
		mWallSeconds = Stopwatch.GetElapsedTime(mStart).TotalSeconds;
		mAllocated = GC.GetTotalAllocatedBytes(true) - mAllocated;
		for (int generation = 0; generation < mCollections.Length; ++generation)
			mCollections[generation] = GC.CollectionCount(generation) - mCollections[generation];
		mPause = GC.GetTotalPauseDuration() - mPause;
		mHeapAfter = GC.GetTotalMemory(false);
		mPoolThreads = ThreadPool.ThreadCount;
		mScratchThreadsAfter = ScratchPoolDiagnostics.ObservedThreadCount;
		using Process process = Process.GetCurrentProcess();
		mCpu = process.TotalProcessorTime - mCpu;
		mProcessThreads = process.Threads.Count;
	}

	public void SampleRetention(bool collect)
	{
		if (collect)
		{
			GC.Collect();
			GC.WaitForPendingFinalizers();
			GC.Collect();
		}
		mRetainedHeap = GC.GetTotalMemory(false);
		using Process process = Process.GetCurrentProcess();
		mWorkingSet = process.WorkingSet64;
		mPrivateMemory = process.PrivateMemorySize64;
	}

	private double Percentile(double percentile)
	{
		double rank = percentile * (mFrames.Length - 1);
		int lower = (int)rank;
		int upper = Math.Min(lower + 1, mFrames.Length - 1);
		return mFrames[lower] + (mFrames[upper] - mFrames[lower]) * (rank - lower);
	}

	public void Report(TextWriter? output, string scene, string backend, string quality, int concurrency,
		int repetition, int warmup, int competingWork, int idleMs, bool collected, bool disableSleep, double seconds, string hash)
	{
		Array.Sort(mFrames);
		double median = Percentile(0.5), p95 = Percentile(0.95), p99 = Percentile(0.99);
		Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
			$"  {backend}/{BuildProfile} run {repetition}: median {median:F3} ms, p95 {p95:F3} ms, p99 {p99:F3} ms; " +
			$"allocated {mAllocated} bytes; GC {mCollections[0]}/{mCollections[1]}/{mCollections[2]}, pauses {mPause.TotalMilliseconds:F3} ms; retained heap {mRetainedHeap} bytes"));
		if (output == null)
			return;

		// Explicit writing supports Native AOT without reflection-based JSON serialization.
		using var stream = new MemoryStream();
		using (var json = new Utf8JsonWriter(stream))
		{
			json.WriteStartObject();
			json.WriteNumber("schemaVersion", 1);
			json.WriteString("scene", scene);
			json.WriteString("backend", backend);
			json.WriteString("profile", BuildProfile);
			json.WriteString("quality", quality);
			json.WriteNumber("concurrency", concurrency);
			json.WriteNumber("repetition", repetition);
			json.WriteNumber("steps", mFrames.Length);
			json.WriteNumber("warmupSteps", warmup);
			json.WriteNumber("timeStepSeconds", 1.0f / 60.0f);
			json.WriteNumber("competingWork", competingWork);
			json.WriteBoolean("sleepDisabled", disableSleep);
			json.WriteNumber("idleMilliseconds", idleMs);
			json.WriteBoolean("collectedAfterRun", collected);
			json.WriteString("hash", hash);
			json.WriteNumber("stepsPerSecond", mFrames.Length / seconds);
			json.WriteNumber("simulationSeconds", seconds);
			json.WriteNumber("wallSeconds", mWallSeconds);
			json.WriteNumber("cpuSeconds", mCpu.TotalSeconds);
			json.WriteNumber("medianFrameMilliseconds", median);
			json.WriteNumber("p95FrameMilliseconds", p95);
			json.WriteNumber("p99FrameMilliseconds", p99);
			json.WriteNumber("maxFrameMilliseconds", mFrames[^1]);
			json.WriteNumber("allocatedBytes", mAllocated);
			json.WriteNumber("allocatedBytesPerStep", (double)mAllocated / mFrames.Length);
			json.WriteNumber("allocatedBytesPerSecond", mAllocated / mWallSeconds);
			json.WriteStartArray("gcCollections");
			foreach (int count in mCollections)
				json.WriteNumberValue(count);
			json.WriteEndArray();
			json.WriteNumber("gcPauseMilliseconds", mPause.TotalMilliseconds);
			json.WriteNumber("heapBeforeBytes", mHeapBefore);
			json.WriteNumber("heapAfterBytes", mHeapAfter);
			json.WriteNumber("retainedHeapBytes", mRetainedHeap);
			json.WriteNumber("workingSetBytes", mWorkingSet);
			json.WriteNumber("privateMemoryBytes", mPrivateMemory);
			json.WriteNumber("poolThreads", mPoolThreads);
			json.WriteNumber("processThreads", mProcessThreads);
			json.WriteNumber("scratchThreadsObservedBefore", mScratchThreadsBefore);
			json.WriteNumber("scratchThreadsObservedAfter", mScratchThreadsAfter);
			json.WriteNumber("newScratchThreads", mScratchThreadsAfter - mScratchThreadsBefore);
			json.WriteBoolean("boundedScratchRetention", ScratchPoolDiagnostics.UsesBoundedRetention);
			json.WriteString("runtime", RuntimeInformation.FrameworkDescription);
			json.WriteString("runtimeVersion", Environment.Version.ToString());
			json.WriteString("os", RuntimeInformation.OSDescription);
			json.WriteString("architecture", RuntimeInformation.ProcessArchitecture.ToString());
			json.WriteNumber("processorCount", Environment.ProcessorCount);
			json.WriteBoolean("serverGc", GCSettings.IsServerGC);
			json.WriteString("gcLatencyMode", GCSettings.LatencyMode.ToString());
			json.WriteBoolean("dynamicCodeSupported", RuntimeFeature.IsDynamicCodeSupported);
			json.WriteString("configuration", GetConfigurationString());
#if JPH_ENABLE_ASSERTS
			json.WriteBoolean("assertions", true);
#else
			json.WriteBoolean("assertions", false);
#endif
#if JPH_DOUBLE_PRECISION
			json.WriteBoolean("doublePrecision", true);
#else
			json.WriteBoolean("doublePrecision", false);
#endif
			json.WriteEndObject();
		}
		output.WriteLine(Encoding.UTF8.GetString(stream.GetBuffer(), 0, (int)stream.Length));
		output.Flush();
	}

	/// <summary>Finite CPU work items resubmit while active; no shared pool thread is parked waiting for a permit.</summary>
	internal sealed class CompetingWork : IThreadPoolWorkItem, IDisposable
	{
		private readonly CountdownEvent mFinished;
		private int mStopped;
		private int mDisposed;

		public CompetingWork(int count)
		{
			mFinished = new CountdownEvent(count);
			for (int i = 0; i < count; ++i)
				ThreadPool.UnsafeQueueUserWorkItem(this, preferLocal: false);
		}

		public void Execute()
		{
			Thread.SpinWait(2000);
			if (Volatile.Read(ref mStopped) == 0)
				ThreadPool.UnsafeQueueUserWorkItem(this, preferLocal: false);
			else
				mFinished.Signal();
		}

		public void Dispose()
		{
			if (Interlocked.Exchange(ref mDisposed, 1) != 0)
				return;
			Volatile.Write(ref mStopped, 1);
			mFinished.Wait();
			mFinished.Dispose();
		}
	}
}
