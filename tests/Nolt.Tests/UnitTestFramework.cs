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

		// PORT-TODO(other): Factory.sInstance = new Factory(); RegisterTypes(); (and UnregisterTypes() on process exit) once those units exist
		// Until Jolt/RegisterTypes is ported, do the collision dispatch part of RegisterTypes() (RegisterTypes.cpp:101-127)
		// for the shapes that exist, in the same order. Without sInit the dispatch tables hold null function pointers.
		// Create a factory, as the source's main does before registering types
		Factory.sInstance ??= new Factory();

		RegisterCollisionDispatch();
	}

	// The CollisionDispatch part of RegisterTypes(), restricted to the shape units ported so far
	private static void RegisterCollisionDispatch()
	{
		// When Jolt/RegisterTypes is ported it does all of this and more: call it and nothing else.
		System.Reflection.MethodInfo? register_types = typeof(Factory).Assembly.GetType("Nolt.JPH")?.GetMethod("RegisterTypes", Type.EmptyTypes);
		if (register_types != null)
		{
			Factory.sInstance ??= new Factory();
			register_types.Invoke(null, null);
			return;
		}

		// Initialize dispatcher
		CollisionDispatch.sInit();

		// The shapes in the order of RegisterTypes.cpp. Each is registered if its level of the port has landed, so
		// this list does not need editing as levels are gated. A dispatch table must never be called with null entries.
		string[] shapes =
		{
			// Register base classes first so that we can specialize them later
			"CompoundShape", "ConvexShape",
			// Register compounds before others so that we can specialize them later (register them in reverse order of collision complexity)
			"MutableCompoundShape", "StaticCompoundShape",
			// Leaf classes
			"TriangleShape", "PlaneShape", "SphereShape", "BoxShape", "CapsuleShape", "TaperedCapsuleShape", "CylinderShape",
			"TaperedCylinderShape", "MeshShape", "ConvexHullShape", "HeightFieldShape", "SoftBodyShape",
			// Register these last because their collision functions are simple so we want to execute them first (register them in reverse order of collision complexity)
			"RotatedTranslatedShape", "OffsetCenterOfMassShape", "ScaledShape", "EmptyShape",
		};
		foreach (string shape in shapes)
			typeof(Factory).Assembly.GetType("Nolt." + shape)?.GetMethod("sRegister", System.Reflection.BindingFlags.Static | System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.NonPublic, Type.EmptyTypes)?.Invoke(null, null);

		// The list of all types of RegisterTypes.cpp, registered with the factory by name for the ones that exist
		string[] types =
		{
			"SkeletalAnimation", "Skeleton", "CompoundShapeSettings", "StaticCompoundShapeSettings", "MutableCompoundShapeSettings",
			"TriangleShapeSettings", "PlaneShapeSettings", "SphereShapeSettings", "BoxShapeSettings", "CapsuleShapeSettings",
			"TaperedCapsuleShapeSettings", "CylinderShapeSettings", "TaperedCylinderShapeSettings", "ScaledShapeSettings", "MeshShapeSettings",
			"ConvexHullShapeSettings", "HeightFieldShapeSettings", "RotatedTranslatedShapeSettings", "OffsetCenterOfMassShapeSettings", "EmptyShapeSettings",
			"RagdollSettings", "PointConstraintSettings", "SixDOFConstraintSettings", "SliderConstraintSettings", "SwingTwistConstraintSettings",
			"DistanceConstraintSettings", "HingeConstraintSettings", "FixedConstraintSettings", "ConeConstraintSettings", "PathConstraintSettings",
			"VehicleConstraintSettings", "WheeledVehicleControllerSettings", "WheelSettingsWV", "TrackedVehicleControllerSettings", "WheelSettingsTV",
			"MotorcycleControllerSettings", "PathConstraintPath", "PathConstraintPathHermite", "RackAndPinionConstraintSettings", "GearConstraintSettings",
			"PulleyConstraintSettings", "MotorSettings", "PhysicsScene", "PhysicsMaterial", "PhysicsMaterialSimple",
			"GroupFilter", "GroupFilterTable", "BodyCreationSettings", "SoftBodyCreationSettings",
		};
		foreach (string type_name in types)
		{
			Type? type = typeof(Factory).Assembly.GetType("Nolt." + type_name);
			if (type != null)
				Factory.sInstance.Register(type);
		}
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
