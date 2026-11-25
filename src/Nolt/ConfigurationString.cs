// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Runtime.Intrinsics.Arm;
using System.Runtime.Intrinsics.X86;

namespace Nolt;

public static partial class JPH
{
	/// <summary>
	/// Construct a string that lists the most important configuration settings
	/// </summary>
	public static string GetConfigurationString()
	{
		string result =
#if JPH_DOUBLE_PRECISION
			"Double"
#else
			"Single"
#endif
			+ " precision "
			+ "64-bit "
			+ "with instructions: ";
		if (AdvSimd.IsSupported)
			result += "NEON ";
		if (Sse.IsSupported)
			result += "SSE2 ";
		if (Sse41.IsSupported)
			result += "SSE4.1 ";
		if (Sse42.IsSupported)
			result += "SSE4.2 ";
		if (Avx.IsSupported)
			result += "AVX ";
		if (Avx2.IsSupported)
			result += "AVX2 ";
		if (Avx512F.VL.IsSupported && Avx512DQ.VL.IsSupported)
			result += "AVX512 ";
		// F16C is pinned off: .NET has no F16C intrinsics, so the scalar branch is used
		if (Lzcnt.IsSupported)
			result += "LZCNT ";
		if (Bmi1.IsSupported)
			result += "TZCNT ";
		result += "(Cross Platform Deterministic) ";
#if JPH_DEBUG_RENDERER
		result += "(Debug Renderer) ";
#endif
#if JPH_PROFILE_ENABLED
		result += "(Profile) ";
#endif
		result += "(16-bit ObjectLayer) ";
#if JPH_ENABLE_ASSERTS
		result += "(Assertions) ";
#endif
		result += "(ObjectStream) ";
#if DEBUG
		result += "(Debug) ";
#endif
		return result;
	}
}
