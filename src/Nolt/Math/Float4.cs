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

	public readonly float this[int coordinate]
	{
		get
		{
			JPH.Assert(coordinate < 4);
			return Unsafe.Add(ref Unsafe.AsRef(in x), coordinate);
		}
	}

	public static bool operator ==(in Float4 lhs, in Float4 rhs) => lhs.x == rhs.x && lhs.y == rhs.y && lhs.z == rhs.z && lhs.w == rhs.w;

	public static bool operator !=(in Float4 lhs, in Float4 rhs) => lhs.x != rhs.x || lhs.y != rhs.y || lhs.z != rhs.z || lhs.w != rhs.w;

	public override readonly bool Equals(object inObject) => inObject is Float4 other && this == other;

	public override int GetHashCode() => throw new NotSupportedException();

	public float x;
	public float y;
	public float z;
	public float w;
}
