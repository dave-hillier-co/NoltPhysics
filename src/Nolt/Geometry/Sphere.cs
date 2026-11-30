// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public struct Sphere : ISupport
{
	// Constructor
	// Sphere() = default: C# structs get a zeroed parameterless constructor

	public Sphere(in Float3 center, float radius)
	{
		mCenter = center;
		mRadius = radius;
	}

	public Sphere(Vec3Arg center, float radius)
	{
		mRadius = radius;
		center.StoreFloat3(out mCenter);
	}

	/// <summary>
	/// Calculate the support vector for this convex shape.
	/// </summary>
	public readonly Vec3 GetSupport(Vec3Arg direction)
	{
		float length = direction.Length();
		return length > 0.0f ? Vec3.sLoadFloat3Unsafe(mCenter) + (mRadius / length) * direction : Vec3.sLoadFloat3Unsafe(mCenter);
	}

	// Properties
	public readonly Vec3 GetCenter() => Vec3.sLoadFloat3Unsafe(mCenter);

	public readonly float GetRadius() => mRadius;

	/// <summary>
	/// Test if two spheres overlap
	/// </summary>
	public readonly bool Overlaps(in Sphere b) => (Vec3.sLoadFloat3Unsafe(mCenter) - Vec3.sLoadFloat3Unsafe(b.mCenter)).LengthSq() <= Square(mRadius + b.mRadius);

	/// <summary>
	/// Check if this sphere overlaps with a box
	/// </summary>
	public readonly bool Overlaps(in AABox other) => other.GetSqDistanceTo(GetCenter()) <= Square(mRadius);

	/// <summary>
	/// Create the minimal sphere that encapsulates this sphere and inPoint
	/// </summary>
	public void EncapsulatePoint(Vec3Arg point)
	{
		// Calculate distance between point and center
		Vec3 center = GetCenter();
		Vec3 d_vec = point - center;
		float d_sq = d_vec.LengthSq();
		if (d_sq > Square(mRadius))
		{
			// It is further away than radius, we need to widen the sphere
			// The diameter of the new sphere is radius + d, so the new radius is half of that
			float d = Sqrt(d_sq);
			float radius = 0.5f * (mRadius + d);

			// The center needs to shift by new radius - old radius in the direction of d
			center += (radius - mRadius) / d * d_vec;

			// Store new sphere
			center.StoreFloat3(out mCenter);
			mRadius = radius;
		}
	}

	private Float3 mCenter;
	private float mRadius;
}
