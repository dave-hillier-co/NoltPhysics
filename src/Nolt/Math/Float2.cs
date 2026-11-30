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

	public static bool operator ==(in Float2 lhs, in Float2 rhs) => lhs.x == rhs.x && lhs.y == rhs.y;

	public static bool operator !=(in Float2 lhs, in Float2 rhs) => lhs.x != rhs.x || lhs.y != rhs.y;

	public readonly override bool Equals(object obj) => obj is Float2 other && this == other;

	public readonly override int GetHashCode() => throw new NotSupportedException();

	/// <summary>
	/// To String
	/// </summary>
	public static TextWriter WriteToStream(TextWriter stream, in Float2 v)
	{
		stream.Write(v.x.ToString("R", CultureInfo.InvariantCulture));
		stream.Write(", ");
		stream.Write(v.y.ToString("R", CultureInfo.InvariantCulture));
		return stream;
	}

	public float x;
	public float y;
}

// static_assert(std::is_trivially_default_constructible<Float2>() && std::is_trivially_copyable<Float2>(), "Is supposed to be a trivial type!");
