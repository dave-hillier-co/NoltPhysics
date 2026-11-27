// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Structure that holds the result of colliding a point against a shape
/// </summary>
public struct CollidePointResult : ICollisionCollectorResult
{
	public CollidePointResult() { }

	/// <summary>
	/// Function required by the CollisionCollector. A smaller fraction is considered to be a 'better hit'. For point queries there is no sensible return value.
	/// </summary>
	public readonly float GetEarlyOutFraction() { return 0.0f; }

	/// <summary>
	/// Body that was hit
	/// </summary>
	public BodyID mBodyID = new BodyID();

	/// <summary>
	/// Sub shape ID of shape that we collided against
	/// </summary>
	public SubShapeID mSubShapeID2;
}
