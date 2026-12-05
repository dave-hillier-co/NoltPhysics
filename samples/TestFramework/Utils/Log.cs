// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

// Port: written by hand (dispositions: TestFramework/Utils/Log). The source formats printf-style; callers format with
// interpolation (type map defaults), so these take the finished message.

namespace Nolt;

public static partial class TestFrameworkGlobals
{
	/// <summary>Pop up an alert</summary>
	public static void Alert(string inMessage)
	{
		Trace($"Alert: {inMessage}");
	}

	/// <summary>Print an error message and terminate the application</summary>
	[DoesNotReturn]
	public static void FatalError(string inMessage)
	{
		Trace($"Fatal Error: {inMessage}");
		Environment.Exit(1);
		throw new InvalidOperationException(inMessage); // Not reached
	}

	/// <summary>Implementation of trace that traces to the TTY</summary>
	public static void TraceImpl(string inMessage)
	{
		Console.WriteLine(inMessage);
	}
}
