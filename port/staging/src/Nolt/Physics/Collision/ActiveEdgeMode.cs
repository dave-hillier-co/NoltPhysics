// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// How to treat active/inactive edges.
/// An active edge is an edge that either has no neighbouring edge or if the angle between the two connecting faces is too large, see: ActiveEdges
/// </summary>
public enum EActiveEdgeMode : uint8
{
	/// <summary>
	/// Do not collide with inactive edges. For physics simulation, this gives less ghost collisions.
	/// </summary>
	CollideOnlyWithActive,

	/// <summary>
	/// Collide with all edges. Use this when you're interested in all collisions.
	/// </summary>
	CollideWithAll,
}
