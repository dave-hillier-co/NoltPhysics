// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System;

namespace Nolt;

/// <summary>
/// Helper class that needs to be put on the stack to enable flushing denormals to zero.
/// No-op: .NET cannot change the floating point control word, so denormals are not flushed.
/// </summary>
public struct FPFlushDenormals : IDisposable
{
	public FPFlushDenormals()
	{
	}

	public readonly void Dispose()
	{
	}
}
