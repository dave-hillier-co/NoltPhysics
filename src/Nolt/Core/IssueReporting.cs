// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Trace function, needs to be overridden by application. This should output a line of text to the log / TTY.
/// The format string is printf style, as in the source.
/// </summary>
public delegate void TraceFunction(string inFMT, params object[] inArgs);

#if JPH_ENABLE_ASSERTS
/// <summary>
/// Function called when an assertion fails. This function should return true if a breakpoint needs to be triggered
/// </summary>
public delegate bool AssertFailedFunction(string inExpression, string? inMessage, string inFile, uint inLine);
#endif

public static partial class JPH
{
	private static void DummyTrace(string inFMT, params object[] inArgs)
	{
		// Please override the 'Trace' function pointer with your own implementation so you can see the output of the physics system.
		// Triggering a breakpoint to make it obvious that this needs to be done.
		Assert(false, "Please override Trace");
	}

	public static TraceFunction Trace = DummyTrace;

#if JPH_ENABLE_ASSERTS
	private static bool DummyAssertFailed(string inExpression, string? inMessage, string inFile, uint inLine)
	{
		return true; // Trigger breakpoint
	}

	public static AssertFailedFunction AssertFailed = DummyAssertFailed;
#endif

	// Body of JPH_ASSERT once the condition has failed: calls AssertFailed and, if it asks for a breakpoint, breaks
	// into an attached debugger and throws AssertFailedException (the process does not continue past a breakpoint in the source)
	internal static void AssertFailedHelper(string inExpression, string? inMessage, string inFile, int inLine)
	{
#if JPH_ENABLE_ASSERTS
		if (AssertFailed(inExpression, inMessage, inFile, (uint)inLine))
		{
			if (System.Diagnostics.Debugger.IsAttached)
				System.Diagnostics.Debugger.Break();
			throw new AssertFailedException(inExpression, inMessage, inFile, inLine);
		}
#endif
	}
}
