// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System;

namespace Nolt;

/// <summary>
/// Helper class that needs to be put on the stack to update the state of the floating point control word.
/// .NET does not expose the control word, so this is a no-op. The template arguments Value and Mask of the
/// source are not carried because nothing is written to the control word.
/// </summary>
public struct FPControlWord : IDisposable
{
	public FPControlWord()
	{
	}

	public readonly void Dispose()
	{
	}
}
