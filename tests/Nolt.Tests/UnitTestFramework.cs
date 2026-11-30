// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System;
using System.Runtime.CompilerServices;
using System.Threading;
using XAssert = Xunit.Assert;

// The source runs its tests one at a time and ExpectAssert / Trace / AssertFailed are process wide
[assembly: Xunit.CollectionBehavior(DisableTestParallelization = true)]

namespace Nolt.Tests;

/// <summary>
/// The xUnit harness: the doctest macros of UnitTestFramework.h as static methods, reachable unqualified
/// through `global using static Nolt.Tests.UnitTestFramework;` in GlobalUsings.cs.
/// doctest's CHECK does not stop the test case; an xUnit assertion does, so the first failed check ends the test.
/// </summary>
public static partial class UnitTestFramework
{
	public static void CHECK(bool condition,
		[CallerArgumentExpression(nameof(condition))] string expression = "",
		[CallerFilePath] string file = "",
		[CallerLineNumber] int line = 0)
	{
		if (!condition)
			XAssert.Fail($"{file}:{line}: CHECK( {expression} ) is false");
	}

	public static void CHECK_FALSE(bool condition,
		[CallerArgumentExpression(nameof(condition))] string expression = "",
		[CallerFilePath] string file = "",
		[CallerLineNumber] int line = 0)
	{
		if (condition)
			XAssert.Fail($"{file}:{line}: CHECK_FALSE( {expression} ) is true");
	}

	public static void FAIL(string message,
		[CallerFilePath] string file = "",
		[CallerLineNumber] int line = 0) => XAssert.Fail($"{file}:{line}: FAIL: {message}");

	public static void CHECK_APPROX_EQUAL(float lhs, float rhs, float tolerance = 1.0e-6f,
		[CallerFilePath] string file = "",
		[CallerLineNumber] int line = 0)
	{
		float diff = MathF.Abs(rhs - lhs);
		if (!(diff <= tolerance))
			XAssert.Fail($"{file}:{line}: CHECK_APPROX_EQUAL failed: inLHS={lhs:R} inRHS={rhs:R} diff={diff:R} inTolerance={tolerance:R}");
	}

	public static void CHECK_APPROX_EQUAL(double lhs, double rhs, double tolerance = 1.0e-6,
		[CallerFilePath] string file = "",
		[CallerLineNumber] int line = 0)
	{
		double diff = Math.Abs(rhs - lhs);
		if (!(diff <= tolerance))
			XAssert.Fail($"{file}:{line}: CHECK_APPROX_EQUAL failed: inLHS={lhs:R} inRHS={rhs:R} diff={diff:R} inTolerance={tolerance:R}");
	}
}

/// <summary>
/// Define the exact random number generator we want to use across platforms for consistency (mt19937, 32 bit)
/// </summary>
public class UnitTestRandom : Mt19937
{
	public UnitTestRandom() : base()
	{
	}

	public UnitTestRandom(uint32 seed) : base(seed)
	{
	}

	public UnitTestRandom(UnitTestRandom rhs) : base(rhs)
	{
	}
}

#if JPH_ENABLE_ASSERTS

/// <summary>
/// Stack based object that tests for an assert: `using var expect_assert = new ExpectAssert(1);`
/// </summary>
public struct ExpectAssert : IDisposable
{
	// Keeps track of number of asserts that are expected
	private static int s_count = 0;

	// Previous assert function
	private readonly AssertFailedFunction _prevAssertFailed;

	/// <summary>Expect inCount asserts</summary>
	public ExpectAssert(int count)
	{
		CHECK(Volatile.Read(ref s_count) == 0);
		Volatile.Write(ref s_count, count);

		_prevAssertFailed = AssertFailed;
		AssertFailed = (string expression, string? message, string file, uint line) =>
		{
			Interlocked.Decrement(ref s_count);
			return false;
		};
	}

	/// <summary>Verifies that the expected number of asserts were triggered</summary>
	public readonly void Dispose()
	{
		AssertFailed = _prevAssertFailed;
		int count = Volatile.Read(ref s_count);
		Volatile.Write(ref s_count, 0);
		CHECK(count == 0);
	}
}

#endif // JPH_ENABLE_ASSERTS

/// <summary>
/// Replacement for the doctest entry point (main of UnitTestFramework.cpp): runs once per test process.
/// </summary>
public static class UnitTestFixture
{
	private static int s_initialised;

	[ModuleInitializer]
	public static void Initialize()
	{
		if (Interlocked.Exchange(ref s_initialised, 1) != 0)
			return;

		// Show used instruction sets
		Console.WriteLine(GetConfigurationString());

		// PORT-TODO(other): RegisterDefaultAllocator() once Jolt/Core/Memory exists

		// Install callbacks
		Trace = TraceImpl;
#if JPH_ENABLE_ASSERTS
		AssertFailed = AssertFailedImpl;
#endif

		// Enable floating point exceptions: no-op in .NET
		FPExceptionsEnable enableExceptions = new();
		_ = enableExceptions;

		// Create a factory
		Factory.Instance ??= new Factory();

		// Register physics types
		RegisterTypes();
	}

	/// <summary>
	/// doctest's CAPTURE(x) records a value to print if a later check in the scope fails. xUnit has no scoped
	/// message stack, so the value is written to the test output where a failing run shows it.
	/// </summary>
	public static void CAPTURE<T>(T value, [System.Runtime.CompilerServices.CallerArgumentExpression(nameof(value))] string expression = "") => t_captured = expression + " := " + value;

	[ThreadStatic] private static string? t_captured;

	// Callback for traces
	private static void TraceImpl(string message) => Console.WriteLine(message);

#if JPH_ENABLE_ASSERTS
	// Callback for asserts. doctest's FAIL_CHECK is non-fatal and continues; xUnit has no such thing, so fail loudly.
	private static bool AssertFailedImpl(string expression, string? message, string file, uint line) => throw new AssertFailedException(expression, message, file, (int)line);
#endif
}
