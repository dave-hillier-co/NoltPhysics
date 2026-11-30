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
#if JPH_USE_NEON
			result += "NEON ";
#endif
#if JPH_USE_SSE
			result += "SSE2 ";
#endif
#if JPH_USE_SSE4_1
			result += "SSE4.1 ";
#endif
#if JPH_USE_SSE4_2
			result += "SSE4.2 ";
#endif
#if JPH_USE_AVX
			result += "AVX ";
#endif
#if JPH_USE_AVX2
			result += "AVX2 ";
#endif
#if JPH_USE_AVX512
			result += "AVX512 ";
#endif
		// F16C is pinned off: .NET has no F16C intrinsics, so the scalar branch is used
#if JPH_USE_LZCNT
			result += "LZCNT ";
#endif
#if JPH_USE_TZCNT
			result += "TZCNT ";
#endif
#if JPH_USE_FMADD
			result += "FMADD ";
#endif
#if JPH_CROSS_PLATFORM_DETERMINISTIC
		result += "(Cross Platform Deterministic) ";
#endif
#if JPH_DEBUG_RENDERER
		result += "(Debug Renderer) ";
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
