// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System;
using System.Globalization;
using System.IO;

namespace Nolt;

// With /fp:fast Float2 is using SIMD instructions where the last 2 floats are undefined, this causes exceptions

/// <summary>
/// Class that holds 2 floats, used as a storage class mainly.
/// </summary>
public struct Float2
{
	// The parameterless constructor is the implicit one; it is intentionally not initialized for performance reasons

	public Float2(float inX, float inY)
	{
		x = inX;
		y = inY;
	}

	public static bool operator ==(in Float2 inLHS, in Float2 inRHS)
	{
		return inLHS.x == inRHS.x && inLHS.y == inRHS.y;
	}

	public static bool operator !=(in Float2 inLHS, in Float2 inRHS)
	{
		return inLHS.x != inRHS.x || inLHS.y != inRHS.y;
	}

	public readonly override bool Equals(object obj)
	{
		return obj is Float2 other && this == other;
	}

	public readonly override int GetHashCode()
	{
		throw new NotSupportedException();
	}

	// PORT-TODO(other): friend operator << (ostream, Float2) has no C# operator form, since C# requires a containing-type operand; the stream placement and the name WriteToStream are provisional
	/// <summary>
	/// To String
	/// </summary>
	public static TextWriter WriteToStream(TextWriter inStream, in Float2 inV)
	{
		inStream.Write(inV.x.ToString("R", CultureInfo.InvariantCulture));
		inStream.Write(", ");
		inStream.Write(inV.y.ToString("R", CultureInfo.InvariantCulture));
		return inStream;
	}

	public float x;
	public float y;
}

// static_assert(std::is_trivially_default_constructible<Float2>() && std::is_trivially_copyable<Float2>(), "Is supposed to be a trivial type!");
