// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// How collision detection functions will treat back facing triangles
/// </summary>
public enum EBackFaceMode : uint8
{
	/// <summary>
	/// Ignore collision with back facing surfaces/triangles
	/// </summary>
	IgnoreBackFaces,

	/// <summary>
	/// Collide with back facing surfaces/triangles
	/// </summary>
	CollideWithBackFaces,
}
