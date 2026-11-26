// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>Process-lifetime diagnostics for collision scratch storage, including external query callers.</summary>
public static class ScratchPoolDiagnostics
{
	[ThreadStatic] private static bool sObserved;
	private static int sObservedThreadCount;

	/// <summary>Distinct threads that have acquired support, EPA, or body-pair reduction scratch.</summary>
	public static int ObservedThreadCount => Volatile.Read(ref sObservedThreadCount);

	/// <summary>Whether collision scratch retention is bounded across the entire process.</summary>
	public static bool UsesBoundedRetention =>
#if NOLT_MANAGED_JOBS
		true;
#else
		false;
#endif

	internal static void ObserveThread()
	{
		if (!sObserved)
		{
			sObserved = true;
			Interlocked.Increment(ref sObservedThreadCount);
		}
	}
}
