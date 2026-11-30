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
	public enum Access : uint8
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
		public Grant(Access inVelocity, Access inPosition)
		{
			ref Access velocity = ref VelocityAccess();
			ref Access position = ref PositionAccess();

			JPH.Assert(velocity == Access.ReadWrite);
			JPH.Assert(position == Access.ReadWrite);

			velocity = inVelocity;
			position = inPosition;
		}

		public readonly void Dispose()
		{
			VelocityAccess() = Access.ReadWrite;
			PositionAccess() = Access.ReadWrite;
		}
	}

	/// <summary>
	/// Check if we have permission
	/// </summary>
	public static bool CheckRights(Access rights, Access desiredRights) => ((uint8)rights & (uint8)desiredRights) == (uint8)desiredRights;

	[ThreadStatic]
	private static bool t_velocityAccess_sInitialised;

	[ThreadStatic]
	private static Access t_velocityAccess_sAccess;

	/// <summary>
	/// Access to read/write velocities
	/// </summary>
	public static ref Access VelocityAccess()
	{
		if (!t_velocityAccess_sInitialised)
		{
			t_velocityAccess_sAccess = Access.ReadWrite;
			t_velocityAccess_sInitialised = true;
		}
		return ref t_velocityAccess_sAccess;
	}

	[ThreadStatic]
	private static bool t_positionAccess_sInitialised;

	[ThreadStatic]
	private static Access t_positionAccess_sAccess;

	/// <summary>
	/// Access to read/write positions
	/// </summary>
	public static ref Access PositionAccess()
	{
		if (!t_positionAccess_sInitialised)
		{
			t_positionAccess_sAccess = Access.ReadWrite;
			t_positionAccess_sInitialised = true;
		}
		return ref t_positionAccess_sAccess;
	}
}

#endif // JPH_ENABLE_ASSERTS
