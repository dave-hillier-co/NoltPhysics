// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Runtime.CompilerServices;
#if JPH_USE_SSE
using System.Runtime.Intrinsics.X86;
#endif

namespace Nolt;

public static partial class JPH
{
	/// <summary>
	/// Prefetch the given address to L1 cache. Can be used to avoid cache misses, but should be used with care as it can also cause cache pollution if used incorrectly.
	/// </summary>
	// Port: the source uses _mm_prefetch (SSE) or __builtin_prefetch, which is prfm on ARM64. .NET has Sse.Prefetch0 for the
	// first and no ARM64 prefetch without SVE, so the other branches load the first byte, which starts the cache line fill. The
	// compiler removes a load whose value is unused, so the byte is returned: callers add it into a local and hand that to
	// sKeepPrefetches once, after their loop.
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static unsafe uint PrefetchL1<T>(in T inAddress)
	{
#if JPH_USE_SSE
		Sse.Prefetch0(Unsafe.AsPointer(ref Unsafe.AsRef(in inAddress)));
		return 0;
#else
		return Unsafe.As<T, byte>(ref Unsafe.AsRef(in inAddress));
#endif
	}

	/// <summary>Port: keeps the loads of PrefetchL1 (see there); written once per loop, never read</summary>
	public static uint sKeepPrefetches;
}
