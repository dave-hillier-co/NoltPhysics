// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public static partial class JPH
{
	/// <summary>
	/// Prefetch the given address to L1 cache. Can be used to avoid cache misses, but should be used with care as it can also cause cache pollution if used incorrectly.
	/// No-op: managed references cannot be prefetched.
	/// </summary>
	public static void PrefetchL1<T>(in T inAddress)
	{
	}
}
