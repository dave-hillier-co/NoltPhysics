// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Class that holds 3 doubles. Used as a storage class. Convert to DVec3 for calculations.
/// </summary>
public struct Double3 : IHashable
{
	// Intentionally not initialized for performance reasons

	public Double3(double inX, double inY, double inZ)
	{
		x = inX;
		y = inY;
		z = inZ;
	}

	public readonly double this[int coordinate]
	{
		get
		{
			JPH.Assert(coordinate < 3);
			// return *(&x + inCoordinate);
			return coordinate switch
			{
				0 => x,
				1 => y,
				_ => z,
			};
		}
	}

	public static bool operator ==(in Double3 lhs, in Double3 rhs) => lhs.x == rhs.x && lhs.y == rhs.y && lhs.z == rhs.z;

	public static bool operator !=(in Double3 lhs, in Double3 rhs) => lhs.x != rhs.x || lhs.y != rhs.y || lhs.z != rhs.z;

	public readonly override bool Equals(object? obj) => obj is Double3 other && this == other;

	public double x;
	public double y;
	public double z;

	public readonly uint64 GetHash() => HashCombineArgs(x, y, z);

	public readonly override int GetHashCode() => (int)GetHash();
}
