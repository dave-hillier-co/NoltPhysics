// Collector totals at exit: gen0/1/2 counts, pause, bytes allocated, heap, promoted, working set. Nothing runs during the steps.
// Not part of any project. Copy it into a scratch copy of samples/PerformanceTest (see port/perf-revisit.md).
using System.Runtime.CompilerServices;
internal static class GcStats
{
	[ModuleInitializer] internal static void Init()
	{
		AppDomain.CurrentDomain.ProcessExit += (_, _) =>
		{
			GCMemoryInfo info = GC.GetGCMemoryInfo(GCKind.Any);
			Console.Error.WriteLine(
				$"GCSTATS gen0={GC.CollectionCount(0)} gen1={GC.CollectionCount(1)} gen2={GC.CollectionCount(2)} " +
				$"pause_ms={GC.GetTotalPauseDuration().TotalMilliseconds:F1} alloc_mb={GC.GetTotalAllocatedBytes() / 1048576.0:F1} " +
				$"heap_mb={info.HeapSizeBytes / 1048576.0:F1} promoted_mb={info.PromotedBytes / 1048576.0:F2} " +
				$"ws_mb={Environment.WorkingSet / 1048576.0:F0}");
		};
	}
}
