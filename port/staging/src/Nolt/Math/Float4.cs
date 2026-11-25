// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System;
using System.Runtime.CompilerServices;

namespace Nolt;

/// <summary>
/// Class that holds 4 float values. Convert to Vec4 to perform calculations.
/// </summary>
public struct Float4
{
	// Intentionally not initialized for performance reasons

	public Float4(float inX, float inY, float inZ, float inW)
	{
		x = inX;
		y = inY;
		z = inZ;
		w = inW;
	}

	public readonly float this[int inCoordinate]
	{
		get
		{
			JPH.Assert(inCoordinate < 4);
			// PORT-TODO(memory): pointer arithmetic over the fields (*(&x + inCoordinate)) has no direct C# form
			return Unsafe.Add(ref Unsafe.AsRef(in x), inCoordinate);
		}
	}

	public static bool operator ==(in Float4 inLHS, in Float4 inRHS)
	{
		return inLHS.x == inRHS.x && inLHS.y == inRHS.y && inLHS.z == inRHS.z && inLHS.w == inRHS.w;
	}

	public static bool operator !=(in Float4 inLHS, in Float4 inRHS)
	{
		return inLHS.x != inRHS.x || inLHS.y != inRHS.y || inLHS.z != inRHS.z || inLHS.w != inRHS.w;
	}

	public override bool Equals(object inObject)
	{
		return inObject is Float4 other && this == other;
	}

	public override int GetHashCode()
	{
		throw new NotSupportedException();
	}

	public float x;
	public float y;
	public float z;
	public float w;
}
