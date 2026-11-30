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
	public static bool sCheckRights(EAccess rights, EAccess desiredRights) => ((uint8)rights & (uint8)desiredRights) == (uint8)desiredRights;

	[ThreadStatic]
	private static bool t_velocityAccess_sInitialised;

	[ThreadStatic]
	private static EAccess t_velocityAccess_sAccess;

	/// <summary>
	/// Access to read/write velocities
	/// </summary>
	public static ref EAccess sVelocityAccess()
	{
		if (!t_velocityAccess_sInitialised)
		{
			t_velocityAccess_sAccess = EAccess.ReadWrite;
			t_velocityAccess_sInitialised = true;
		}
		return ref t_velocityAccess_sAccess;
	}

	[ThreadStatic]
	private static bool t_positionAccess_sInitialised;

	[ThreadStatic]
	private static EAccess t_positionAccess_sAccess;

	/// <summary>
	/// Access to read/write positions
	/// </summary>
	public static ref EAccess sPositionAccess()
	{
		if (!t_positionAccess_sInitialised)
		{
			t_positionAccess_sAccess = EAccess.ReadWrite;
			t_positionAccess_sInitialised = true;
		}
		return ref t_positionAccess_sAccess;
	}
}

#endif // JPH_ENABLE_ASSERTS
