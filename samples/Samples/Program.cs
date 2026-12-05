// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

// Port: written by hand (dispositions: TestFramework/Application/EntryPoint). The source's ENTRY_POINT(SamplesApp,
// RegisterCustomMemoryHook) macro expands to this main. The memory hook is pinned off and the profiler maps to nothing
// (type map). Floating point exceptions cannot be enabled in .NET, so FPExceptionsEnable has no counterpart.

namespace Nolt;

public static class Program
{
	public static int Main(string[] args)
	{
		DeclareSamplesTypes();

		// Application::sCreateCommandLine: the program name followed by the arguments, separated by spaces
		string commandLine = string.Join(' ', [Environment.ProcessPath ?? "Samples", .. args]);

		using (SamplesApp app = new SamplesApp(commandLine))
			app.Run();

		return 0;
	}
}
