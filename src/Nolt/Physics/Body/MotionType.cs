// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Motion type of a physics body
/// </summary>
public enum EMotionType : uint8
{
	/// <summary>
	/// Non movable
	/// </summary>
	Static,

	/// <summary>
	/// Movable using velocities only, does not respond to forces
	/// </summary>
	Kinematic,

	/// <summary>
	/// Responds to forces as a normal physics object
	/// </summary>
	Dynamic,
}
