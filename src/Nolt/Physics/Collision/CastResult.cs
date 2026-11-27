// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Structure that holds a ray cast or other object cast hit
/// </summary>
public struct BroadPhaseCastResult : ICollisionCollectorResult
{
	public BroadPhaseCastResult() { }

	/// <summary>
	/// Function required by the CollisionCollector. A smaller fraction is considered to be a 'better hit'. For rays/cast shapes we can just use the collision fraction.
	/// </summary>
	public readonly float GetEarlyOutFraction() { return mFraction; }

	/// <summary>
	/// Reset this result so it can be reused for a new cast.
	/// </summary>
	public void Reset() { mBodyID = new BodyID(); mFraction = 1.0f + FLT_EPSILON; }

	/// <summary>
	/// Body that was hit
	/// </summary>
	public BodyID mBodyID = new BodyID();

	/// <summary>
	/// Hit fraction of the ray/object [0, 1], HitPoint = Start + mFraction * (End - Start)
	/// </summary>
	public float mFraction = 1.0f + FLT_EPSILON;
}

/// <summary>
/// Specialization of cast result against a shape
/// </summary>
public struct RayCastResult : ICollisionCollectorResult
{
	// Members of BroadPhaseCastResult
	/// <summary>
	/// Function required by the CollisionCollector. A smaller fraction is considered to be a 'better hit'. For rays/cast shapes we can just use the collision fraction.
	/// </summary>
	public readonly float GetEarlyOutFraction() { return mFraction; }

	/// <summary>
	/// Reset this result so it can be reused for a new cast.
	/// </summary>
	public void Reset() { mBodyID = new BodyID(); mFraction = 1.0f + FLT_EPSILON; }

	/// <summary>
	/// Body that was hit
	/// </summary>
	public BodyID mBodyID = new BodyID();

	/// <summary>
	/// Hit fraction of the ray/object [0, 1], HitPoint = Start + mFraction * (End - Start)
	/// </summary>
	public float mFraction = 1.0f + FLT_EPSILON;

	// Members of RayCastResult
	public RayCastResult() { }

	/// <summary>
	/// Sub shape ID of shape that we collided against
	/// </summary>
	public SubShapeID mSubShapeID2;

	/// <summary>
	/// Copies the members of BroadPhaseCastResult, as slicing does in the source
	/// </summary>
	public static implicit operator BroadPhaseCastResult(in RayCastResult inValue) => new BroadPhaseCastResult { mBodyID = inValue.mBodyID, mFraction = inValue.mFraction };
}
