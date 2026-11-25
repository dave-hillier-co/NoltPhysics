// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Class that holds 3 doubles. Used as a storage class. Convert to DVec3 for calculations.
/// </summary>
public struct Double3
{
	// Intentionally not initialized for performance reasons

	public Double3(double inX, double inY, double inZ)
	{
		x = inX;
		y = inY;
		z = inZ;
	}

	public readonly double this[int inCoordinate]
	{
		get
		{
			JPH.Assert(inCoordinate < 3);
			// PORT-TODO(other): pointer arithmetic over fields (*(&x + inCoordinate)) has no C# form
			// return *(&x + inCoordinate);
			throw new NotImplementedException();
		}
	}

	public static bool operator ==(in Double3 inLHS, in Double3 inRHS)
	{
		return inLHS.x == inRHS.x && inLHS.y == inRHS.y && inLHS.z == inRHS.z;
	}

	public static bool operator !=(in Double3 inLHS, in Double3 inRHS)
	{
		return inLHS.x != inRHS.x || inLHS.y != inRHS.y || inLHS.z != inRHS.z;
	}

	public readonly override bool Equals(object? obj)
	{
		return obj is Double3 other && this == other;
	}

	public double x;
	public double y;
	public double z;

	public readonly uint64 GetHash()
	{
		return HashCombineArgs(x, y, z);
	}

	public readonly override int GetHashCode()
	{
		return (int)GetHash();
	}
}
