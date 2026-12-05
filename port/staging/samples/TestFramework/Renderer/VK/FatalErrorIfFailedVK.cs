// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

public static partial class TestFrameworkGlobals
{
	/// <summary>
	/// Convert Vulkan error to readable text and alert
	/// </summary>
	public static void FatalErrorIfFailed(VkResult inVkResult)
	{
		if (inVkResult != VkResult.Success)
			FatalError(string.Create(CultureInfo.InvariantCulture, $"Vulkan error returned: {(int)inVkResult}"));
	}
}
