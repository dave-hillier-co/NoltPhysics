// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Trace function, needs to be overridden by application. This should output a line of text to the log / TTY.
/// The message is already formatted.
/// </summary>
public delegate void TraceFunction(string message);

#if JPH_ENABLE_ASSERTS
/// <summary>
/// Function called when an assertion fails. This function should return true if a breakpoint needs to be triggered
/// </summary>
public delegate bool AssertFailedFunction(string expression, string? message, string file, uint line);
#endif

public static partial class JPH
{
	private static void DummyTrace(string message) =>
		// Please override the 'Trace' function pointer with your own implementation so you can see the output of the physics system.
		// Triggering a breakpoint to make it obvious that this needs to be done.
		Assert(false, "Please override Trace");

	public static TraceFunction Trace = DummyTrace;

#if JPH_ENABLE_ASSERTS
	private static bool DummyAssertFailed(string expression, string? message, string file, uint line) => true; // Trigger breakpoint

	public static AssertFailedFunction AssertFailed = DummyAssertFailed;
#endif

	// Body of JPH_ASSERT once the condition has failed: calls AssertFailed and, if it asks for a breakpoint, breaks
	// into an attached debugger and throws AssertFailedException (the process does not continue past a breakpoint in the source)
	internal static void AssertFailedHelper(string expression, string? message, string file, int line)
	{
#if JPH_ENABLE_ASSERTS
		if (AssertFailed(expression, message, file, (uint)line))
		{
			if (System.Diagnostics.Debugger.IsAttached)
				System.Diagnostics.Debugger.Break();
			throw new AssertFailedException(expression, message, file, line);
		}
#endif
	}
}
