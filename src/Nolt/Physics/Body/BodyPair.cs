// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Structure that holds a body pair
/// </summary>
public struct BodyPair : IEquatable<BodyPair>, IHashable
{
	/// <summary>
	/// Constructor
	/// </summary>
	public BodyPair(BodyID inA, BodyID inB)
	{
		mBodyA = inA;
		mBodyB = inB;
	}

	/// <summary>
	/// Equals operator
	/// </summary>
	public static bool operator ==(in BodyPair inLHS, in BodyPair inRHS)
	{
		return Unsafe.As<BodyPair, uint64>(ref Unsafe.AsRef(in inLHS)) == Unsafe.As<BodyPair, uint64>(ref Unsafe.AsRef(in inRHS));
	}

	// Required by C#: not in the source
	public static bool operator !=(in BodyPair inLHS, in BodyPair inRHS)
	{
		return !(inLHS == inRHS);
	}

	// Required by C#: not in the source
	public override readonly bool Equals(object? obj)
	{
		return obj is BodyPair other && this == other;
	}

	// Required by C#: not in the source. LockFreeHashMap compares keys through EqualityComparer<Key>.Default, which boxes both keys per compare unless the key implements IEquatable<Key>
	public readonly bool Equals(BodyPair inRHS)
	{
		return this == inRHS;
	}

	// Required by C#: not in the source
	public override readonly int GetHashCode()
	{
		return (int)GetHash();
	}

	/// <summary>
	/// Smaller than operator, used for consistently ordering body pairs
	/// </summary>
	public static bool operator <(in BodyPair inLHS, in BodyPair inRHS)
	{
		return Unsafe.As<BodyPair, uint64>(ref Unsafe.AsRef(in inLHS)) < Unsafe.As<BodyPair, uint64>(ref Unsafe.AsRef(in inRHS));
	}

	// Required by C#: not in the source
	public static bool operator >(in BodyPair inLHS, in BodyPair inRHS)
	{
		return inRHS < inLHS;
	}

	/// <summary>
	/// Get the hash value of this object
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly uint64 GetHash()
	{
		return Hash64(Unsafe.As<BodyPair, uint64>(ref Unsafe.AsRef(in this)));
	}

	public BodyID mBodyA = new();
	public BodyID mBodyB = new();
}

// static_assert(sizeof(BodyPair) == sizeof(uint64), "Mismatch in class size");
