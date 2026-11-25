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

	public void Dispose()
	{
	}
}

public struct FPExceptionDisableInvalid : IDisposable
{
	public FPExceptionDisableInvalid()
	{
	}

	public void Dispose()
	{
	}
}

public struct FPExceptionDisableDivByZero : IDisposable
{
	public FPExceptionDisableDivByZero()
	{
	}

	public void Dispose()
	{
	}
}

public struct FPExceptionDisableOverflow : IDisposable
{
	public FPExceptionDisableOverflow()
	{
	}

	public void Dispose()
	{
	}
}
