// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public static partial class TestFrameworkGlobals
{
	public static void RegisterCustomMemoryHook()
	{
		RegisterDefaultAllocator();
	}
}

/// <summary>
/// Struct that, when put on the stack, temporarily disables checking that all allocations go through the custom memory allocator
/// </summary>
public struct DisableCustomMemoryHook
{
	public DisableCustomMemoryHook()
	{
	}
}
