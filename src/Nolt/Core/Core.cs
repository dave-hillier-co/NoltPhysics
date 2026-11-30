// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System;
using System.Diagnostics;
using System.Runtime.CompilerServices;

namespace Nolt;

public class AssertFailedException : Exception
{
	public string Expression { get; }
	public string File { get; }
	public int Line { get; }

	public AssertFailedException(string inExpression, string? inMessage, string inFile, int inLine)
		: base($"{inFile}:{inLine}: Assert failed: {inExpression}" + (inMessage != null ? $" ({inMessage})" : ""))
	{
		Expression = inExpression;
		File = inFile;
		Line = inLine;
	}
}

public static partial class JPH
{
	// The caller-info parameters of the one-argument Assert are ordered line, file, expression so that
	// Assert(cond, "message") binds only to the message overload instead of being ambiguous.
	public const float FLT_MAX = 3.402823466e+38f;
	public const float FLT_MIN = 1.175494351e-38f;
	public const float FLT_EPSILON = 1.192092896e-07f;
	public const double DBL_EPSILON = 2.2204460492503131e-016;
	public const int INT_MAX = int.MaxValue;
	public const uint UINT_MAX = uint.MaxValue;

	// Jolt library version
	public const int JPH_VERSION_MAJOR = 5;
	public const int JPH_VERSION_MINOR = 7;
	public const int JPH_VERSION_PATCH = 0;

	// Determine which features the library was compiled with
#if JPH_DOUBLE_PRECISION
	private const int JPH_VERSION_FEATURE_BIT_1 = 1;
#else
	private const int JPH_VERSION_FEATURE_BIT_1 = 0;
#endif
#if JPH_CROSS_PLATFORM_DETERMINISTIC
	private const int JPH_VERSION_FEATURE_BIT_2 = 1;
#else
	private const int JPH_VERSION_FEATURE_BIT_2 = 0;
#endif
	private const int JPH_VERSION_FEATURE_BIT_3 = 0;
	private const int JPH_VERSION_FEATURE_BIT_4 = 0;
	private const int JPH_VERSION_FEATURE_BIT_5 = 0;
#if JPH_DEBUG_RENDERER
	private const int JPH_VERSION_FEATURE_BIT_6 = 1;
#else
	private const int JPH_VERSION_FEATURE_BIT_6 = 0;
#endif
	private const int JPH_VERSION_FEATURE_BIT_7 = 0;
	private const int JPH_VERSION_FEATURE_BIT_8 = 1;
	private const int JPH_VERSION_FEATURE_BIT_9 = 0;
	private const int JPH_VERSION_FEATURE_BIT_10 = 0;
#if JPH_ENABLE_ASSERTS
	private const int JPH_VERSION_FEATURE_BIT_11 = 1;
#else
	private const int JPH_VERSION_FEATURE_BIT_11 = 0;
#endif
	private const int JPH_VERSION_FEATURE_BIT_12 = 1;
	public const uint64 JPH_VERSION_FEATURES = ((uint64)JPH_VERSION_FEATURE_BIT_1 | (JPH_VERSION_FEATURE_BIT_2 << 1) | (JPH_VERSION_FEATURE_BIT_3 << 2) | (JPH_VERSION_FEATURE_BIT_4 << 3) | (JPH_VERSION_FEATURE_BIT_5 << 4) | (JPH_VERSION_FEATURE_BIT_6 << 5) | (JPH_VERSION_FEATURE_BIT_7 << 6) | (JPH_VERSION_FEATURE_BIT_8 << 7) | (JPH_VERSION_FEATURE_BIT_9 << 8) | (JPH_VERSION_FEATURE_BIT_10 << 9) | (JPH_VERSION_FEATURE_BIT_11 << 10) | (JPH_VERSION_FEATURE_BIT_12 << 11));

	// Combine the version and features in a single ID
	public const uint64 JPH_VERSION_ID = ((JPH_VERSION_FEATURES << 24) | (JPH_VERSION_MAJOR << 16) | (JPH_VERSION_MINOR << 8) | JPH_VERSION_PATCH);

	// Default memory allocation alignment (macro rule: 16)
	public const int JPH_DEFAULT_ALLOCATE_ALIGNMENT = 16;

	// Cache line size (used for aligning to cache line)
	public const int JPH_CACHE_LINE_SIZE = 64;

	// Alignment of the vector types. Defined by Math/Real.h and Core.h in the source.
	public const int JPH_VECTOR_ALIGNMENT = 16;
	public const int JPH_DVECTOR_ALIGNMENT = 32;
#if JPH_DOUBLE_PRECISION
	public const int JPH_RVECTOR_ALIGNMENT = JPH_DVECTOR_ALIGNMENT;
#else
	public const int JPH_RVECTOR_ALIGNMENT = JPH_VECTOR_ALIGNMENT;
#endif

	// Port: the source does static_cast<const T *>(p), an unchecked downcast; a C# cast is a checked type test (a CheckCastClass call). Unsafe.As is the unchecked cast, the Assert keeps the check in assert builds
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static T sStaticCast<T>(object inObject) where T : class
	{
		Assert(inObject is T);
		return Unsafe.As<T>(inObject);
	}

	[Conditional("JPH_ENABLE_ASSERTS")]
	public static void Assert(bool inCondition,
		[CallerLineNumber] int inLine = 0,
		[CallerFilePath] string inFile = "",
		[CallerArgumentExpression(nameof(inCondition))] string inExpression = "")
	{
		if (!inCondition)
			AssertFailedHelper(inExpression, null, inFile, inLine);
	}

	[Conditional("JPH_ENABLE_ASSERTS")]
	public static void Assert(bool inCondition, string inMessage,
		[CallerArgumentExpression(nameof(inCondition))] string inExpression = "",
		[CallerFilePath] string inFile = "",
		[CallerLineNumber] int inLine = 0)
	{
		if (!inCondition)
			AssertFailedHelper(inExpression, inMessage, inFile, inLine);
	}
}
