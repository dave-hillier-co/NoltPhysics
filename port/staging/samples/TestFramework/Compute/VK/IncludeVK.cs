// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2025 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

public static partial class TestFrameworkGlobals
{
	public static bool VKFailed(VkResult inResult)
	{
		if (inResult == VkResult.Success)
			return false;

		Trace(string.Create(CultureInfo.InvariantCulture, $"Vulkan call failed with error code: {(int)inResult}"));
		JPH.Assert(false);
		return true;
	}

	public static bool VKFailed<T>(VkResult inResult, ref Result<T> outResult)
	{
		if (inResult == VkResult.Success)
			return false;

		string error = string.Create(CultureInfo.InvariantCulture, $"Vulkan call failed with error code: {(int)inResult}");
		outResult.SetError(error);
		return true;
	}
}
