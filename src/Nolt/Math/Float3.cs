// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System;

namespace Nolt;

/// <summary>
/// Class that holds 3 floats. Used as a storage class. Convert to Vec3 for calculations.
/// </summary>
public struct Float3 : IHashable
{
	// Float3() = default; Intentionally not initialized for performance reasons
	// Float3(const Float3 &inRHS) = default;
	// Float3 &operator = (const Float3 &inRHS) = default;

	public Float3(float inX, float inY, float inZ)
	{
		x = inX;
		y = inY;
		z = inZ;
	}

	public readonly float this[int inCoordinate]
	{
		get
		{
			JPH.Assert(inCoordinate < 3);
			// return *(&x + inCoordinate);
			switch (inCoordinate)
			{
				case 0: return x;
				case 1: return y;
				case 2: return z;
				default: throw new IndexOutOfRangeException();
			}
		}
	}

	public static bool operator ==(in Float3 inLHS, in Float3 inRHS)
	{
		return inLHS.x == inRHS.x && inLHS.y == inRHS.y && inLHS.z == inRHS.z;
	}

	public static bool operator !=(in Float3 inLHS, in Float3 inRHS)
	{
		return inLHS.x != inRHS.x || inLHS.y != inRHS.y || inLHS.z != inRHS.z;
	}

	public override readonly bool Equals(object obj)
	{
		return obj is Float3 other && this == other;
	}

	public override readonly int GetHashCode()
	{
		return (int)GetHash();
	}

	public float x;
	public float y;
	public float z;

	// Create a std::hash/JPH::Hash for Float3
	public readonly uint64 GetHash()
	{
		return HashCombineArgs(x, y, z);
	}
}

// using VertexList = Array<Float3>;
