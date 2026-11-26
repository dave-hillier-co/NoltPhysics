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
	public static void CHECK(bool inCondition,
		[CallerArgumentExpression(nameof(inCondition))] string inExpression = "",
		[CallerFilePath] string inFile = "",
		[CallerLineNumber] int inLine = 0)
	{
		if (!inCondition)
			XAssert.Fail($"{inFile}:{inLine}: CHECK( {inExpression} ) is false");
	}

	public static void CHECK_FALSE(bool inCondition,
		[CallerArgumentExpression(nameof(inCondition))] string inExpression = "",
		[CallerFilePath] string inFile = "",
		[CallerLineNumber] int inLine = 0)
	{
		if (inCondition)
			XAssert.Fail($"{inFile}:{inLine}: CHECK_FALSE( {inExpression} ) is true");
	}

	public static void FAIL(string inMessage,
		[CallerFilePath] string inFile = "",
		[CallerLineNumber] int inLine = 0)
	{
		XAssert.Fail($"{inFile}:{inLine}: FAIL: {inMessage}");
	}

	public static void CHECK_APPROX_EQUAL(float inLHS, float inRHS, float inTolerance = 1.0e-6f,
		[CallerFilePath] string inFile = "",
		[CallerLineNumber] int inLine = 0)
	{
		float diff = MathF.Abs(inRHS - inLHS);
		if (!(diff <= inTolerance))
			XAssert.Fail($"{inFile}:{inLine}: CHECK_APPROX_EQUAL failed: inLHS={inLHS:R} inRHS={inRHS:R} diff={diff:R} inTolerance={inTolerance:R}");
	}

	public static void CHECK_APPROX_EQUAL(double inLHS, double inRHS, double inTolerance = 1.0e-6,
		[CallerFilePath] string inFile = "",
		[CallerLineNumber] int inLine = 0)
	{
		double diff = Math.Abs(inRHS - inLHS);
		if (!(diff <= inTolerance))
			XAssert.Fail($"{inFile}:{inLine}: CHECK_APPROX_EQUAL failed: inLHS={inLHS:R} inRHS={inRHS:R} diff={diff:R} inTolerance={inTolerance:R}");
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

	public UnitTestRandom(uint32 inSeed) : base(inSeed)
	{
	}

	public UnitTestRandom(UnitTestRandom inRHS) : base(inRHS)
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
	private static int sCount = 0;

	// Previous assert function
	private AssertFailedFunction mPrevAssertFailed;

	/// <summary>Expect inCount asserts</summary>
	public ExpectAssert(int inCount)
	{
		CHECK(Volatile.Read(ref sCount) == 0);
		Volatile.Write(ref sCount, inCount);

		mPrevAssertFailed = AssertFailed;
		AssertFailed = (string inExpression, string? inMessage, string inFile, uint inLine) =>
		{
			Interlocked.Decrement(ref sCount);
			return false;
		};
	}

	/// <summary>Verifies that the expected number of asserts were triggered</summary>
	public void Dispose()
	{
		AssertFailed = mPrevAssertFailed;
		int count = Volatile.Read(ref sCount);
		Volatile.Write(ref sCount, 0);
		CHECK(count == 0);
	}
}

#endif // JPH_ENABLE_ASSERTS

/// <summary>
/// Replacement for the doctest entry point (main of UnitTestFramework.cpp): runs once per test process.
/// </summary>
public static class UnitTestFixture
{
	private static int sInitialised;

	[ModuleInitializer]
	public static void Initialize()
	{
		if (Interlocked.Exchange(ref sInitialised, 1) != 0)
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
		FPExceptionsEnable enable_exceptions = new FPExceptionsEnable();
		_ = enable_exceptions;

		// Create a factory
		Factory.sInstance ??= new Factory();

		// Register physics types
		RegisterTypes();
	}

	/// <summary>
	/// doctest's CAPTURE(x) records a value to print if a later check in the scope fails. xUnit has no scoped
	/// message stack, so the value is written to the test output where a failing run shows it.
	/// </summary>
	public static void CAPTURE<T>(T inValue, [System.Runtime.CompilerServices.CallerArgumentExpression(nameof(inValue))] string inExpression = "")
	{
		sCaptured = inExpression + " := " + inValue;
	}

	[ThreadStatic] private static string? sCaptured;

	// Callback for traces
	private static void TraceImpl(string inFMT, params object[] inArgs)
	{
		Console.WriteLine(inArgs.Length == 0 ? inFMT : inFMT + " " + string.Join(", ", inArgs));
	}

#if JPH_ENABLE_ASSERTS
	// Callback for asserts. doctest's FAIL_CHECK is non-fatal and continues; xUnit has no such thing, so fail loudly.
	private static bool AssertFailedImpl(string inExpression, string? inMessage, string inFile, uint inLine)
	{
		throw new AssertFailedException(inExpression, inMessage, inFile, (int)inLine);
	}
#endif
}
