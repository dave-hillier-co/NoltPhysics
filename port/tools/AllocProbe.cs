// Allocation probe: totals the runtime's sampled allocation events by type and prints the top ones at exit.
// Not part of any project. Copy it into a scratch copy of samples/PerformanceTest to use it (see port/performance.md).
using System.Diagnostics.Tracing;
using System.Runtime.CompilerServices;
internal sealed class AllocProbe : EventListener
{
	private static AllocProbe sInstance;
	private readonly System.Collections.Concurrent.ConcurrentDictionary<string, long> mBytes = new();
	[ModuleInitializer] internal static void Init()
	{
		sInstance = new AllocProbe();
		AppDomain.CurrentDomain.ProcessExit += (_, _) => sInstance.Report();
	}
	protected override void OnEventSourceCreated(EventSource source)
	{
		if (source.Name == "Microsoft-Windows-DotNETRuntime")
			EnableEvents(source, EventLevel.Verbose, (EventKeywords)0x1);
	}
	protected override void OnEventWritten(EventWrittenEventArgs e)
	{
		if (e.EventName == null || !e.EventName.StartsWith("GCAllocationTick")) return;
		string type = "?"; long amount = 0;
		for (int i = 0; i < e.PayloadNames.Count; ++i)
		{
			if (e.PayloadNames[i] == "TypeName") type = (string)e.Payload[i];
			else if (e.PayloadNames[i] == "AllocationAmount64") amount = Convert.ToInt64(e.Payload[i]);
		}
		mBytes.AddOrUpdate(type, amount, (_, v) => v + amount);
	}
	private void Report()
	{
		long total = 0; foreach (var kv in mBytes) total += kv.Value;
		Console.Error.WriteLine($"ALLOC total sampled {total / 1048576} MB, GC counts gen0 {GC.CollectionCount(0)} gen1 {GC.CollectionCount(1)} gen2 {GC.CollectionCount(2)}, pause {GC.GetTotalPauseDuration().TotalMilliseconds:F0} ms, total allocated {GC.GetTotalAllocatedBytes() / 1048576} MB");
		foreach (var kv in mBytes.OrderByDescending(k => k.Value).Take(18))
			Console.Error.WriteLine($"ALLOC {100.0 * kv.Value / total,5:F1}%  {kv.Value / 1048576,7} MB  {kv.Key}");
	}
}
