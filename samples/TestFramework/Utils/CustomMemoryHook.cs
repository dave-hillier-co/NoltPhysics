// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System;

namespace Nolt;

public static partial class TestFrameworkGlobals
{
	// Jolt/Core/Memory.h: inline void RegisterDefaultAllocator() { } (the port uses the .NET allocator: nothing to register)
	public static void RegisterDefaultAllocator()
	{
	}

	public static void RegisterCustomMemoryHook()
	{
		RegisterDefaultAllocator();
	}
}

/// <summary>
/// Struct that, when put on the stack, temporarily disables checking that all allocations go through the custom memory allocator
/// </summary>
public struct DisableCustomMemoryHook : IDisposable
{
	public DisableCustomMemoryHook()
	{
	}

	public void Dispose()
	{
	}
}
