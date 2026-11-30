using System;
using System.Runtime.InteropServices;
using JoltPhysicsSharp;

namespace JoltSharp.WrapperBench;

// JoltPhysicsSharp 2.30.0 only exposes JobSystemThreadPool, and joltc turns numThreads <= 0 into "all cores minus one", so the
// smallest pool the wrapper offers is one worker thread plus the calling thread. joltc also has JPH_JobSystemCallback_Create,
// a job system whose jobs are queued through a callback, which the wrapper declares internally but does not expose. This class
// calls it through its own function pointer and runs every job inline on the calling thread, which is what Jolt's own
// JobSystemSingleThreaded does and what Nolt's JobSystemSingleThreaded does. Each queued job costs one reverse P/Invoke.
internal sealed unsafe class InlineJobSystem : JobSystem
{
	[StructLayout(LayoutKind.Sequential)]
	private struct Config
	{
		public nint Context;
		public delegate* unmanaged<nint, delegate* unmanaged<nint, void>, nint, void> QueueJob;
		public delegate* unmanaged<nint, delegate* unmanaged<nint, void>, void**, uint, void> QueueJobs;
		public uint MaxConcurrency;
		public uint MaxBarriers;
	}

	public static long JobsQueued;

	public InlineJobSystem(string nativeLibraryPath)
		: base(Create(nativeLibraryPath))
	{
	}

	private static nint Create(string nativeLibraryPath)
	{
		nint library = NativeLibrary.Load(nativeLibraryPath);
		var create = (delegate* unmanaged<Config*, nint>)NativeLibrary.GetExport(library, "JPH_JobSystemCallback_Create");
		Config config = new Config
		{
			Context = 0,
			QueueJob = &QueueJobCallback,
			QueueJobs = &QueueJobsCallback,
			MaxConcurrency = 1,
			MaxBarriers = (uint)Foundation.MaxPhysicsBarriers,
		};
		return create(&config);
	}

	[UnmanagedCallersOnly]
	private static void QueueJobCallback(nint context, delegate* unmanaged<nint, void> job, nint arg)
	{
		++JobsQueued;
		job(arg);
	}

	[UnmanagedCallersOnly]
	private static void QueueJobsCallback(nint context, delegate* unmanaged<nint, void> job, void** args, uint count)
	{
		for (uint i = 0; i < count; ++i)
		{
			++JobsQueued;
			job((nint)args[i]);
		}
	}
}
