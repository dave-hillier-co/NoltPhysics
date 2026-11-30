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
		_center = center;
		_radius = radius;
	}

	public Sphere(Vec3Arg center, float radius)
	{
		_radius = radius;
		center.StoreFloat3(out _center);
	}

	/// <summary>
	/// Calculate the support vector for this convex shape.
	/// </summary>
	public readonly Vec3 GetSupport(Vec3Arg direction)
	{
		float length = direction.Length();
		return length > 0.0f ? Vec3.sLoadFloat3Unsafe(_center) + (_radius / length) * direction : Vec3.sLoadFloat3Unsafe(_center);
	}

	// Properties
	public readonly Vec3 GetCenter() => Vec3.sLoadFloat3Unsafe(_center);

	public readonly float GetRadius() => _radius;

	/// <summary>
	/// Test if two spheres overlap
	/// </summary>
	public readonly bool Overlaps(in Sphere b) => (Vec3.sLoadFloat3Unsafe(_center) - Vec3.sLoadFloat3Unsafe(b._center)).LengthSq() <= Square(_radius + b._radius);

	/// <summary>
	/// Check if this sphere overlaps with a box
	/// </summary>
	public readonly bool Overlaps(in AABox other) => other.GetSqDistanceTo(GetCenter()) <= Square(_radius);

	/// <summary>
	/// Create the minimal sphere that encapsulates this sphere and inPoint
	/// </summary>
	public void EncapsulatePoint(Vec3Arg point)
	{
		// Calculate distance between point and center
		Vec3 center = GetCenter();
		Vec3 dVec = point - center;
		float dSq = dVec.LengthSq();
		if (dSq > Square(_radius))
		{
			// It is further away than radius, we need to widen the sphere
			// The diameter of the new sphere is radius + d, so the new radius is half of that
			float d = Sqrt(dSq);
			float radius = 0.5f * (_radius + d);

			// The center needs to shift by new radius - old radius in the direction of d
			center += (radius - _radius) / d * dVec;

			// Store new sphere
			center.StoreFloat3(out _center);
			_radius = radius;
		}
	}

	private Float3 _center;
	private float _radius;
}
