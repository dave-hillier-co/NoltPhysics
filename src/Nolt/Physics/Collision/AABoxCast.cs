// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Structure that holds AABox moving linearly through 3d space
/// </summary>
public struct AABoxCast
{
	public AABoxCast() { }

	/// <summary>
	/// Axis aligned box at starting location
	/// </summary>
	public AABox mBox = new AABox();

	/// <summary>
	/// Direction and length of the cast (anything beyond this length will not be reported as a hit)
	/// </summary>
	public Vec3 mDirection;
}
