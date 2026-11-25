// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Type of body
/// </summary>
public enum EBodyType : uint8
{
	/// <summary>
	/// Rigid body consisting of a rigid shape
	/// </summary>
	RigidBody,

	/// <summary>
	/// Soft body consisting of a deformable shape
	/// </summary>
	SoftBody,
}

public static partial class JPH
{
	/// <summary>
	/// How many types of bodies there are
	/// </summary>
	public const uint cBodyTypeCount = 2;
}
