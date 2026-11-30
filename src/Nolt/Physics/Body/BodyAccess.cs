// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#if JPH_ENABLE_ASSERTS

using System;
using System.Diagnostics.CodeAnalysis;

namespace Nolt;

public struct BodyAccess
{
	/// <summary>
	/// Access rules, used to detect race conditions during simulation
	/// </summary>
	public enum EAccess : uint8
	{
		None		= 0,
		Read		= 1,
		ReadWrite	= 3,
	}

	/// <summary>
	/// Grant a scope specific access rights on the current thread
	/// </summary>
	public struct Grant : IDisposable
	{
		public Grant(EAccess inVelocity, EAccess inPosition)
		{
			ref EAccess velocity = ref sVelocityAccess();
			ref EAccess position = ref sPositionAccess();

			JPH.Assert(velocity == EAccess.ReadWrite);
			JPH.Assert(position == EAccess.ReadWrite);

			velocity = inVelocity;
			position = inPosition;
		}

		public readonly void Dispose()
		{
			sVelocityAccess() = EAccess.ReadWrite;
			sPositionAccess() = EAccess.ReadWrite;
		}
	}

	/// <summary>
	/// Check if we have permission
	/// </summary>
	public static bool sCheckRights(EAccess inRights, EAccess inDesiredRights)
	{
		return ((uint8)inRights & (uint8)inDesiredRights) == (uint8)inDesiredRights;
	}

	[ThreadStatic]
	private static bool sVelocityAccess_sInitialised;

	[ThreadStatic]
	private static EAccess sVelocityAccess_sAccess;

	/// <summary>
	/// Access to read/write velocities
	/// </summary>
	public static ref EAccess sVelocityAccess()
	{
		if (!sVelocityAccess_sInitialised)
		{
			sVelocityAccess_sAccess = EAccess.ReadWrite;
			sVelocityAccess_sInitialised = true;
		}
		return ref sVelocityAccess_sAccess;
	}

	[ThreadStatic]
	private static bool sPositionAccess_sInitialised;

	[ThreadStatic]
	private static EAccess sPositionAccess_sAccess;

	/// <summary>
	/// Access to read/write positions
	/// </summary>
	public static ref EAccess sPositionAccess()
	{
		if (!sPositionAccess_sInitialised)
		{
			sPositionAccess_sAccess = EAccess.ReadWrite;
			sPositionAccess_sInitialised = true;
		}
		return ref sPositionAccess_sAccess;
	}
}

#endif // JPH_ENABLE_ASSERTS
