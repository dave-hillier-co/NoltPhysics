// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System;

namespace Nolt;

/// <summary>
/// Dummy implementations
/// </summary>
public struct FPExceptionsEnable : IDisposable
{
	public FPExceptionsEnable()
	{
	}

	public readonly void Dispose()
	{
	}
}

public struct FPExceptionDisableInvalid : IDisposable
{
	public FPExceptionDisableInvalid()
	{
	}

	public readonly void Dispose()
	{
	}
}

public struct FPExceptionDisableDivByZero : IDisposable
{
	public FPExceptionDisableDivByZero()
	{
	}

	public readonly void Dispose()
	{
	}
}

public struct FPExceptionDisableOverflow : IDisposable
{
	public FPExceptionDisableOverflow()
	{
	}

	public readonly void Dispose()
	{
	}
}
