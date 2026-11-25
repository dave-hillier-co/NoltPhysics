// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#if JPH_ENABLE_ASSERTS

using System;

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

		// PORT-TODO(destructor): destructor with a body; C# runs it only when the caller invokes Dispose
		public void Dispose()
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

	// PORT-TODO(other): thread_local initialised to EAccess.ReadWrite; a thread-static field runs this initialiser on one thread only
	[ThreadStatic]
	private static EAccess sVelocityAccess_sAccess = EAccess.ReadWrite;

	/// <summary>
	/// Access to read/write velocities
	/// </summary>
	[UnscopedRef]
	public static ref EAccess sVelocityAccess()
	{
		return ref sVelocityAccess_sAccess;
	}

	// PORT-TODO(other): thread_local initialised to EAccess.ReadWrite; a thread-static field runs this initialiser on one thread only
	[ThreadStatic]
	private static EAccess sPositionAccess_sAccess = EAccess.ReadWrite;

	/// <summary>
	/// Access to read/write positions
	/// </summary>
	[UnscopedRef]
	public static ref EAccess sPositionAccess()
	{
		return ref sPositionAccess_sAccess;
	}
}

#endif // JPH_ENABLE_ASSERTS
